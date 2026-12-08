"""Tests of the layer that moves the cycle into a separate process (phase 19 Q1a).

Two sets, two different questions:

  The fast tests open no process. Since the queue is duck typed a plain
  `queue.Queue` stands in, and what is tested is the contract: which payload goes
  to which queue, what is returned on timeout, what happens to an unexpected
  message.

  The heavy test (`@pytest.mark.heavy`) measures the real claim of the move: the
  numbers of a round run in the child process must be identical to the in process
  `run_one_round`. The move is not a fix but a relocation; if a number moves, the
  move is wrong.
"""

from __future__ import annotations

import multiprocessing
import pickle
import queue

import numpy as np
import pytest

from app import screen
from common import factory, part_model, settings
from skills import cycle
from skills import guard as guard_module
from skills import summary as summary_module
from skills.cell import Cell
from skills.gate import ANSWER_STOP, ChannelGate, OperatorChannel, Question
from ui import cell_process

# --- channel contract ----------------------------------------------------


def _channel():
    """Channel + two queues. A plain queue instead of `multiprocessing.Queue`.

    The channel being duck typed is the rule in skills/gate.py and this test is its
    counterpart: what is tested is not the transport technology but the contract.
    """
    reply_queue: queue.Queue = queue.Queue()
    gate_queue: queue.Queue = queue.Queue()
    return (
        cell_process._QueueChannel(reply_queue, gate_queue),
        reply_queue,
        gate_queue,
    )


def test_channel_implements_operator_channel_contract() -> None:
    channel, _, _ = _channel()
    assert isinstance(channel, OperatorChannel)


def test_waiting_and_question_written_to_reply_queue() -> None:
    channel, reply_queue, gate_queue = _channel()

    channel.send_waiting(7, ("resume", "stop"))
    channel.send_question(8, "unreachable", "d3", ("skip", "stop"))
    channel.waiting_done(8, "skip")

    assert reply_queue.get_nowait() == (
        cell_process.MESSAGE_WAITING, 7, ("resume", "stop"),
    )
    assert reply_queue.get_nowait() == (
        cell_process.MESSAGE_QUESTION, 8, "unreachable", "d3", ("skip", "stop"),
    )
    assert reply_queue.get_nowait() == (cell_process.MESSAGE_ANSWERED, 8, "skip")
    # Questions go to the parent; the reply queue runs the other way and must stay clean.
    assert gate_queue.empty()


def test_receive_answer_returns_none_on_timeout() -> None:
    """A timeout is not a failure but a heartbeat.

    The gate makes this call in a loop and polls the stop flag on every turn (the
    second decision in skills/gate.py). If it raised instead of returning None, the
    gate would crash while the operator was thinking.
    """
    channel, _, _ = _channel()
    assert channel.receive_answer(0.001) is None


def test_receive_answer_decodes_token_and_choice() -> None:
    channel, _, gate_queue = _channel()
    gate_queue.put((cell_process.REQUEST_ANSWER, 3, "resume"))
    assert channel.receive_answer(0.1) == (3, "resume")


def test_unexpected_gate_message_not_swallowed(caplog) -> None:
    """A wrong message is dropped but logged.

    If it were passed over silently, an error in the parent would look like "the
    operator is not answering" and the gate would wait for ever: a freeze that cannot
    be diagnosed.
    """
    channel, _, gate_queue = _channel()
    gate_queue.put(("a_completely_different_message", 1, "resume"))

    with caplog.at_level("WARNING"):
        assert channel.receive_answer(0.1) is None

    assert "unexpected_gate_message" in caplog.text


def test_gate_receives_answer_over_two_queues() -> None:
    """`ChannelGate` + `_QueueChannel` together: the question goes, the answer returns.

    In Q2 the gate was written and tested but connected to no transport. This test
    closes that gap: the gate now runs on a real pair of queues.
    """
    channel, reply_queue, gate_queue = _channel()
    gate = ChannelGate(
        channel, is_stopped=lambda: False, poll_interval_s=0.001
    )

    # The answer is put first: the gate blocks inside `ask()`, and opening a second
    # thread in the test would drown what is being tested (token matching) in noise.
    gate_queue.put((cell_process.REQUEST_ANSWER, 1, "skip"))
    answer = gate.ask(Question(reason="unreachable", model_name="d3", options=("skip",)))

    assert answer.choice == "skip"
    assert reply_queue.get_nowait()[0] == cell_process.MESSAGE_QUESTION
    assert reply_queue.get_nowait() == (cell_process.MESSAGE_ANSWERED, 1, "skip")


def test_stale_answer_rejected_by_token() -> None:
    """An answer with a mismatching token does not consume the question.

    The fourth decision in skills/gate.py: without a token, an answer clicked for
    question 1 but arriving late would be consumed by question 2. Here a stale answer
    sits ready in the queue; the gate must drop it, stay in the loop and leave only
    through the stop flag.
    """
    channel, _, gate_queue = _channel()
    gate_queue.put((cell_process.REQUEST_ANSWER, 99, "skip"))

    class _StopsAtOnce:
        """Lets the first poll through (so the question is sent) and stops on the next."""

        def __init__(self) -> None:
            self.count = 0

        def __call__(self) -> bool:
            self.count += 1
            return self.count > 2

    gate = ChannelGate(channel, is_stopped=_StopsAtOnce(), poll_interval_s=0.001)
    answer = gate.ask(Question(reason="unreachable", model_name="d3", options=("skip",)))

    assert answer.choice == ANSWER_STOP, "a stale answer consumed the question"


# --- picklability of the packet ------------------------------------------


def test_round_packet_is_picklable() -> None:
    """The packet crosses the process boundary; if something unpicklable leaks in, the
    child dies silently and the window stays on the "running" screen.
    """
    packet = cell_process.RoundPacket(
        round_number=1,
        round_count=3,
        annotated_frame_bgr=np.zeros((4, 4, 3), dtype=np.uint8),
        panel_lines=[("round", "1 / 3")],
        status_lines=[("driver", "ready")],
        fatal=False,
        completed=True,
        reason="ok",
    )

    resolved = pickle.loads(pickle.dumps(packet))

    assert resolved.round_number == 1
    assert resolved.panel_lines == [("round", "1 / 3")]
    assert resolved.status_lines == [("driver", "ready")]
    assert resolved.annotated_frame_bgr.shape == (4, 4, 3)
    assert resolved.reason == "ok"


def test_packet_without_frame_is_picklable() -> None:
    """When the arm never reached the scan pose the frame is None: an ordinary case."""
    packet = cell_process.RoundPacket(
        round_number=1, round_count=1, annotated_frame_bgr=None,
        panel_lines=[], status_lines=[], fatal=True,
        completed=False, reason="driver_error",
    )
    assert pickle.loads(pickle.dumps(packet)).annotated_frame_bgr is None


# --- error path: the exception goes through the queue, it does not leak out ---


def test_broken_config_error_travels_through_queue() -> None:
    """Even with settings lacking the `log:` section `run()` does not raise, it puts an error.

    If it raised, the child process would die silently: the parent receives nothing
    from the queue and the window says "running" for ever. An error is a result too
    and goes through the queue.
    """
    reply_queue: queue.Queue = queue.Queue()

    cell_process.run(
        request_queue=queue.Queue(),
        gate_queue=queue.Queue(),
        reply_queue=reply_queue,
        stop_signal=multiprocessing.Event(),
        pause_signal=multiprocessing.Event(),
        robot_cfg={},
        cell_cfg={},          # no `log:` and `operator:` sections
        vision_cfg={},
        scenario_cfg={},
        part_cfg={},
    )

    message = reply_queue.get_nowait()
    assert message[0] == cell_process.MESSAGE_ERROR
    assert reply_queue.empty(), "no other message should be queued after an error"


def test_child_overrides_window_setting_at_its_boundary() -> None:
    """The `--gui` leak is closed here too; not a repeat of a measured error.

    `run()` copies the setting it is given and turns the window off; the caller's
    dictionary must not be polluted either, or the parent's own setting would change
    silently.
    """
    cell_cfg = {"simulation": {"gui": True, "real_time": True}}

    cell_process.run(
        request_queue=queue.Queue(),
        gate_queue=queue.Queue(),
        reply_queue=queue.Queue(),
        stop_signal=multiprocessing.Event(),
        pause_signal=multiprocessing.Event(),
        robot_cfg={},
        cell_cfg=cell_cfg,
        vision_cfg={},
        scenario_cfg={},
        part_cfg={},
    )

    assert cell_cfg["simulation"]["gui"] is True, "the caller's settings were modified"


# --- the real acceptance criterion: relocation does not move the numbers ---


_ROUND_COUNT = 1


def _settings():
    scenario_cfg = settings.load("scenarios/hole_tour.yaml")
    cell_cfg = settings.load("cell.yaml")
    cell_cfg["simulation"]["gui"] = False
    cell_cfg["simulation"]["real_time"] = False
    return {
        "robot_cfg": settings.load("robot.yaml"),
        "cell_cfg": cell_cfg,
        "vision_cfg": settings.load("vision.yaml"),
        "scenario_cfg": scenario_cfg,
        "part_cfg": settings.load(settings.get(scenario_cfg, "scenario.part")),
    }


def _in_process_round(cfgs):
    """Reference run: the round runs in process (the pattern of `tests/test_scenario.py`).

    Returns `(summary, scan, model, intrinsics)`: the reference for the lines the
    child produces is built from these.
    """
    arm = factory.make_robot_driver(cfgs["robot_cfg"], cfgs["cell_cfg"])
    arm.connect()
    try:
        camera = factory.make_camera(cfgs["cell_cfg"], arm)
        camera.connect()
        try:
            cell = Cell(
                arm=arm,
                camera=camera,
                detector=factory.make_detector(
                    cfgs["vision_cfg"], cfgs["part_cfg"], cfgs["cell_cfg"]
                ),
                model=part_model.load(cfgs["part_cfg"]),
                robot_cfg=cfgs["robot_cfg"],
                cell_cfg=cfgs["cell_cfg"],
                vision_cfg=cfgs["vision_cfg"],
            )
            part_scene = factory.make_part_scene(cfgs["cell_cfg"], arm)
            # One placement, fresh scene: sim/scene.py builds the generator once per
            # scene and the seed is fixed in config/parts/plate_small.yaml (20260817),
            # so both runs look at the same placement. Repeatability rests on this, not
            # on an assumption.
            if part_scene is not None:
                part_scene.place()
            outcome = cycle.run_one_round(cell, cfgs["scenario_cfg"])
            return (
                summary_module.summarize(outcome, guard_module.summary(cell.guard)),
                screen.scan_to_show(outcome),
            )
        finally:
            camera.disconnect()
    finally:
        arm.disconnect()


def _packet_from_child(cfgs) -> cell_process.RoundPacket:
    """Runs the same round in a real child process and brings back the packet.

    `spawn` on purpose: `multiprocessing.get_context("spawn")` is the context used in
    production (ui/worker.py) and re imports the target module; errors such as a Qt
    leak only show on this path.
    """
    context = multiprocessing.get_context("spawn")
    request_queue = context.Queue()
    gate_queue = context.Queue()
    reply_queue = context.Queue()
    stop_signal = context.Event()
    pause_signal = context.Event()

    process = context.Process(
        target=cell_process.run,
        args=(
            request_queue, gate_queue, reply_queue, stop_signal, pause_signal,
            dict(cfgs["robot_cfg"]), dict(cfgs["cell_cfg"]),
            dict(cfgs["vision_cfg"]), dict(cfgs["scenario_cfg"]),
            dict(cfgs["part_cfg"]),
        ),
        daemon=True,
    )
    process.start()
    try:
        request_queue.put((cell_process.REQUEST_ROUNDS, _ROUND_COUNT))
        packet = None
        while True:
            message = reply_queue.get(timeout=300)
            if message[0] == cell_process.MESSAGE_ERROR:
                raise AssertionError(f"the child process failed: {message[1]}")
            if message[0] == cell_process.MESSAGE_ROUND:
                packet = message[1]
            if message[0] == cell_process.MESSAGE_FINISHED:
                break
        assert packet is not None, "the round packet never arrived"
        request_queue.put((cell_process.REQUEST_SHUTDOWN,))
        return packet
    finally:
        process.join(timeout=30)
        if process.is_alive():
            process.terminate()
        # The queues are closed, and this is the fix of a measured noise: left
        # open, the feeder threads try to drain after the child is dead, and
        # somewhere later in the suite (measured: in the middle of
        # `test_teaching_ui.py`) a `BrokenPipeError` trace was printed, an error
        # with no clear owner written into another test's output. The rule is
        # already written in ui/worker.py.
        #
        # `cancel_join_thread` first: the round is over and the child is closed, so
        # any undrained data has nowhere to go. Dropping it is deliberate; calling
        # `join_thread` without it hangs waiting on a pipe with no reader.
        for queue_obj in (request_queue, gate_queue, reply_queue):
            queue_obj.cancel_join_thread()
            queue_obj.close()
            queue_obj.join_thread()


@pytest.mark.heavy
def test_child_round_matches_in_process_round() -> None:
    """The real claim of the move: relocation does not move the numbers.

    The same round runs twice, once in process (reference) and once in a real child
    process, and all the lines going to the operator must be exactly equal. List
    equality, not equality of hand picked fields: picking a subset would mean
    overlooking the field that moved. For this part the list carries more than thirty
    lines (numbers, skipped ones, reason histogram, diagnostics lines, elimination
    funnel).

    What repeatability rests on is measured, not assumed: the placement generator is
    built once per scene (sim/scene.py) and the seed is fixed in
    `config/parts/plate_small.yaml` (20260817), so a single `place()` on a fresh
    scene gives the same placement in both runs. That the simulation is deterministic
    across a process boundary was measured separately: the 243 raw lines of the §3
    dump come out identical in two separate processes.

    The limit of this comparison is named: the lines are formatted text and
    formatting rounds (`app/screen.py:_mm` 3 digits, durations 2). A shift born
    below those digits does not show here. The guard of raw precision is separate and
    was run in that PR too: the 17 digit dump of `app/measure_detection.py` (243
    lines), empty `diff` before and after.
    """
    cfgs = _settings()

    expected_summary, expected_scan = _in_process_round(cfgs)
    expected_lines = screen.panel_lines(
        expected_summary, expected_scan, 1, _ROUND_COUNT
    )

    packet = _packet_from_child(cfgs)

    assert packet.panel_lines == expected_lines, (
        "the lines of a round run in the child differ from those run in process; moving it is a "
        "relocation, not a fix, so a changed number means the move is wrong"
    )
    assert packet.completed == expected_summary.completed
    assert packet.reason == expected_summary.reason
    assert packet.fatal is False
    assert packet.round_number == 1
    assert packet.round_count == _ROUND_COUNT
    assert packet.annotated_frame_bgr is not None, "the child did not draw the frame"
    assert packet.annotated_frame_bgr.shape == expected_scan.frame.color.shape
    # The driver state is a line only the child can know: that process owns the
    # arm connection (phase 19 PR 6c-1).
    assert dict(packet.status_lines)["driver"], "driver status line is empty"
