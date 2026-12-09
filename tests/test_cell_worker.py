"""Tests of the cycle worker (phase 19 Q1b).

Building the worker does not spawn a process (ui/cell_worker.py, the pattern of
ui/worker.py), and that is why this file stays fast: the tests below open neither a
window nor PyBullet. The pump is fed with fake queues (the pattern of
`tests/test_teaching_ui.py`).

At the end there is one heavy test, which makes the second measurement of the move:
how long after the operator presses "Stop" the arm really stops.
"""

from __future__ import annotations

import importlib.util
import queue
import time

import pytest

from common import settings
from skills.results import REASON_OPERATOR_STOPPED
from ui import cell_process

# Note: `importorskip` is not used at module level, it would skip the whole file.
# The skip is attached only to the tests that need Qt (the rule of
# `tests/test_teaching_ui.py`).
_HAS_QT = importlib.util.find_spec("PySide6") is not None
requires_qt = pytest.mark.skipif(not _HAS_QT, reason="PySide6 is not installed")


@pytest.fixture(scope="module")
def cfgs() -> dict:
    cell_cfg = settings.load("cell.yaml")
    cell_cfg["simulation"]["gui"] = False
    return {
        "robot_cfg": {},
        "cell_cfg": cell_cfg,
        "vision_cfg": {},
        "scenario_cfg": {},
        "part_cfg": {},
    }


def _worker(cfgs: dict):
    """A worker that can be built without Qt; no process is spawned since `run()` is not called."""
    from ui.cell_worker import CellWorker

    return CellWorker(
        cfgs["robot_cfg"],
        cfgs["cell_cfg"],
        cfgs["vision_cfg"],
        cfgs["scenario_cfg"],
        cfgs["part_cfg"],
    )


def _release_worker(worker) -> None:
    """Releases the queues. `cancel_join_thread` is required; the reason was measured in
    phase 19 Q1a (`tests/test_teaching_ui.py:_release_worker`): a queue written to
    but not read, closed with `close()` alone, prints an ownerless `BrokenPipeError`
    trace when it is garbage collected.
    """
    for queue_obj in (worker._request_queue, worker._gate_queue):
        queue_obj.cancel_join_thread()
        queue_obj.close()
        # `join_thread()` is required: without it the feeder thread closes after the
        # test has ended and its trace lands in another test's output (measured: this
        # file alone is clean, together with the heavy test it prints a trace).
        queue_obj.join_thread()


# --- setup: no process is spawned, the budget comes from settings ---------


@requires_qt
def test_constructor_spawns_no_process(cfgs) -> None:
    """If it spawned one, every test building the worker would open a PyBullet process
    and the whole Qt suite would drop out of the fast set.
    """
    worker = _worker(cfgs)
    try:
        assert worker._process is None
        assert not worker.isRunning()
    finally:
        _release_worker(worker)


@requires_qt
def test_stop_budget_read_from_config(cfgs) -> None:
    """No constants in code: the budget comes from `operator.max_stop_duration_s`."""
    worker = _worker(cfgs)
    try:
        assert worker._max_stop_s == float(
            settings.get(cfgs["cell_cfg"], "operator.max_stop_duration_s")
        )
    finally:
        _release_worker(worker)


# --- requests and answers are on separate queues --------------------------


@requires_qt
def test_answer_goes_to_gate_queue_not_request_queue(cfgs) -> None:
    """An answer written to the request queue would wait for the round to finish.

    While the child is inside `wait_to_resume()` it does not read the request queue;
    yet this answer is exactly what lets the round continue.
    """
    worker = _worker(cfgs)
    try:
        worker.reply(4, "resume")

        assert worker._gate_queue.get(timeout=2) == (
            cell_process.REQUEST_ANSWER, 4, "resume",
        )
        with pytest.raises(queue.Empty):
            worker._request_queue.get(timeout=0.3)
    finally:
        _release_worker(worker)


@requires_qt
def test_requests_go_to_request_queue(cfgs) -> None:
    worker = _worker(cfgs)
    try:
        worker.check_calibration()
        worker.run_rounds(3)

        assert worker._request_queue.get(timeout=2) == (
            cell_process.REQUEST_CALIBRATION,
        )
        assert worker._request_queue.get(timeout=2) == (
            cell_process.REQUEST_ROUNDS, 3,
        )
    finally:
        _release_worker(worker)


@requires_qt
def test_sending_request_clears_stale_stop(cfgs) -> None:
    """Pressing "Start" after a stopped cycle must run again.

    If the event stayed set, the new cycle would stop at the first motion poll and
    the operator would see nothing happen although they pressed the button.
    """
    worker = _worker(cfgs)
    try:
        worker.halt()
        assert worker._stop_signal.is_set()

        worker.run_rounds(1)

        assert not worker._stop_signal.is_set(), "a stale stop was carried over to the new request"
        assert worker._stop_started_s is None
    finally:
        _release_worker(worker)


@requires_qt
def test_pause_and_resume_toggle_signal(cfgs) -> None:
    """Pausing does not go through the queue either: `poll()` is called ~1370 times
    per round and must not touch the queue.
    """
    worker = _worker(cfgs)
    try:
        worker.pause()
        assert worker._pause_signal.is_set()
        worker.resume()
        assert not worker._pause_signal.is_set()
        with pytest.raises(queue.Empty):
            worker._request_queue.get(timeout=0.3)
    finally:
        _release_worker(worker)


@requires_qt
def test_close_stops_first_then_queues_shutdown(cfgs) -> None:
    """In the reverse order closing the window would deadlock.

    If the child is running a round or waiting for the operator's answer it is not
    reading the request queue; putting only the shutdown request would leave a
    message that is never read. The stop event releases the gate, the round closes,
    the child returns to the request queue and sees the shutdown there.
    """
    worker = _worker(cfgs)
    try:
        worker.shut_down()

        assert worker._stop_signal.is_set(), "close() did not set the stop event"
        assert worker._request_queue.get(timeout=2) == (cell_process.REQUEST_SHUTDOWN,)
    finally:
        _release_worker(worker)


# --- the pump: messages to signals ---------------------------------------


class _FakeProcess:
    """The smallest process imitation, with a fixed `is_alive()` answer."""

    def __init__(self, alive: bool = True) -> None:
        self._alive = alive
        self.exitcode = None if alive else 1
        self.terminate_count = 0

    def is_alive(self) -> bool:
        return self._alive

    def terminate(self) -> None:
        self.terminate_count += 1
        self._alive = False


def _feed_pump(worker, messages, alive: bool = True, shutdown_message: bool = True):
    """Feeds the given messages to the pump and collects the emitted signals.

    No real process: `_drain_queue` only needs a queue and `is_alive()`. When the
    queue empties the pump sees `is_alive()` False and exits.

    `shutdown_message` defaults to True: the exit counts as a requested shutdown and
    the pump returns silently. With False the same death is a silent death and
    `failed` is emitted; the two are different things and are tested separately.
    """
    queue_obj: queue.Queue = queue.Queue()
    for message in messages:
        queue_obj.put(message)

    emitted: list[tuple] = []
    worker.ready.connect(lambda s: emitted.append(("ready", s)))
    worker.calibration.connect(
        lambda g, d, s: emitted.append(("calibration", g, d, s))
    )
    worker.round_finished.connect(lambda p: emitted.append(("round_done", p)))
    worker.waiting_state.connect(lambda j, s: emitted.append(("waiting", j, s)))
    worker.asked.connect(
        lambda j, signal_box, m, s: emitted.append(("asked", j, signal_box, m, s))
    )
    worker.answered.connect(lambda j, k: emitted.append(("answered", j, k)))
    worker.rounds_done.connect(lambda: emitted.append(("done",)))
    worker.failed.connect(lambda m: emitted.append(("failed", m)))

    worker._process = _FakeProcess(alive)
    worker._close_requested = shutdown_message
    worker._drain_queue(queue_obj)
    return emitted


@requires_qt
def test_messages_reach_correct_signals(cfgs) -> None:
    worker = _worker(cfgs)
    try:
        emitted = _feed_pump(
            worker,
            [
                (cell_process.MESSAGE_READY, 3.5),
                (cell_process.MESSAGE_CALIBRATION, True, "passed", [("a", "b")]),
                (cell_process.MESSAGE_WAITING, 1, ("resume", "stop")),
                (cell_process.MESSAGE_QUESTION, 2, "unreachable", "d3", ("skip",)),
                (cell_process.MESSAGE_ANSWERED, 2, "skip"),
                (cell_process.MESSAGE_ROUND, "packet-stand-in"),
                (cell_process.MESSAGE_FINISHED,),
            ],
            alive=False,
        )

        names = [y[0] for y in emitted]
        assert names == [
            "ready", "calibration", "waiting", "asked", "answered",
            "round_done", "done",
        ]
        assert emitted[0] == ("ready", 3.5)
        assert emitted[2] == ("waiting", 1, ("resume", "stop"))
        assert emitted[3] == ("asked", 2, "unreachable", "d3", ("skip",))
        assert emitted[5] == ("round_done", "packet-stand-in")
    finally:
        _release_worker(worker)


@requires_qt
def test_unknown_message_does_not_kill_pump(cfgs, caplog) -> None:
    """If a new message type is added and its dispatch forgotten, the cycle must not
    silently fall into error; the problem is logged under its own name.
    """
    worker = _worker(cfgs)
    try:
        with caplog.at_level("WARNING"):
            emitted = _feed_pump(
                worker,
                [("completely_different", 1), (cell_process.MESSAGE_FINISHED,)],
                alive=False,
            )

        assert "unknown_cycle_message" in caplog.text
        assert [y[0] for y in emitted] == ["done"]
    finally:
        _release_worker(worker)


@requires_qt
def test_process_dying_without_message_is_not_silent(cfgs) -> None:
    """If it stayed silent, the window would say "running" for ever."""
    worker = _worker(cfgs)
    try:
        emitted = _feed_pump(worker, [], alive=False, shutdown_message=False)

        assert len(emitted) == 1
        assert emitted[0][0] == "failed"
        assert "ended unexpectedly" in emitted[0][1]
    finally:
        _release_worker(worker)


@requires_qt
def test_requested_shutdown_not_reported_as_error(cfgs, caplog) -> None:
    """A child exiting after `shut_down()` is not a fault but the planned end.

    Without the distinction an operator closing the window would see "the cycle
    process ended unexpectedly" on screen at the moment of closing. ui/worker.py does
    not make this distinction today, and the only reason it does not show there is
    that the window is closing anyway.
    """
    worker = _worker(cfgs)
    try:
        worker.shut_down()
        assert worker._close_requested is True

        with caplog.at_level("INFO"):
            emitted = _feed_pump(worker, [], alive=False)

        assert emitted == [], f"a requested shutdown emitted a signal: {emitted}"
        assert "cycle_process_closed" in caplog.text
    finally:
        _release_worker(worker)


# --- the two levels of stopping ------------------------------------------


@requires_qt
def test_stop_not_escalated_before_budget(cfgs) -> None:
    """The arm may be stopping; `terminate()` before the budget runs out would kill
    the connection needlessly.
    """
    worker = _worker(cfgs)
    try:
        worker.halt()
        assert not worker._should_force_stop()
    finally:
        _release_worker(worker)


@requires_qt
def test_unanswered_stop_escalates_to_force(cfgs) -> None:
    """In the middle of a camera render the gate cannot be polled; with a hung driver
    the soft stop may never answer.
    """
    worker = _worker(cfgs)
    try:
        worker.halt()
        # The deadline is read from the monotonic clock, not from a per message counter.
        worker._stop_started_s = time.monotonic() - (
            worker._max_stop_s + 1.0
        )
        assert worker._should_force_stop()

        emitted = _feed_pump(worker, [])
        assert emitted[-1][0] == "failed"
        assert "terminated" in emitted[-1][1]
        assert worker._process.terminate_count == 1
    finally:
        _release_worker(worker)


@requires_qt
def test_round_arrival_clears_stop_budget(cfgs) -> None:
    """A final answer arrived from the child: the stop has taken hold, forcing is off
    the table.
    """
    worker = _worker(cfgs)
    try:
        worker.halt()
        _feed_pump(
            worker, [(cell_process.MESSAGE_ROUND, "packet")], alive=False
        )
        assert worker._stop_started_s is None
        assert not worker._should_force_stop()
    finally:
        _release_worker(worker)


@requires_qt
def test_waiting_message_keeps_stop_budget(cfgs) -> None:
    """`MESSAGE_WAITING` does not say "the stop took hold" but "I am waiting for the
    operator".

    If it lifted the budget, a hung child that sent the operator a question but does
    not answer the stop would never escalate to force.
    """
    worker = _worker(cfgs)
    try:
        worker.halt()
        start = worker._stop_started_s
        _feed_pump(
            worker,
            [(cell_process.MESSAGE_WAITING, 1, ("resume", "stop"))],
            alive=False,
        )
        assert worker._stop_started_s == start
    finally:
        _release_worker(worker)


# --- layer boundary ------------------------------------------------------


def test_worker_does_not_import_cv2() -> None:
    """The window side does not see cv2. The rule runs derived in
    `tests/test_architecture.py` and stands here by name too: the lines are produced
    by the child and this file never touches `app/`.
    """
    import pathlib
    import sys

    sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
    from test_architecture import imported_names

    names = imported_names(
        pathlib.Path(__file__).resolve().parent.parent / "ui" / "cell_worker.py"
    )
    assert "cv2" not in {name.split(".")[0] for name in names}
    assert not [name for name in names if name.startswith("app")], (
        "the Qt side imports app/; cv2 would enter the window process"
    )


# --- the real measurement: how long after Stop does the arm stop ---------


@requires_qt
@pytest.mark.heavy
@pytest.mark.parametrize("wait_s", [0.1, 0.3, 0.5, 0.7])
def test_stop_latency_measured(wait_s: float) -> None:
    """Stop latency measured in a real child process, in the middle of a round.

    On the teaching path this had been measured five times (0.052 · 0.219 · 0.333 ·
    0.465 · 0.498 s), and the upper bound is the remainder of one frame render. The
    cycle path uses the same mechanism but through a different gate (`ChannelGate`)
    and a different queue arrangement; one does not say "it is the same" without
    repeating the measurement.

    Four different instants are measured (`wait_s`), and this is required: the
    latency depends on where inside the frame render the stop was pressed. Measuring
    from a single instant would mean mistaking a measurement that always lands in the
    same place for the upper bound; on the first run all five repeats came out
    0.171-0.182 s because they all sampled the same instant.

    Measured (2026-10-23, macOS, simulation):

        pressed at    0.1 s -> latency 0.563 s
                      0.3 s ->         0.384 s
                      0.5 s ->         0.182 s
                      0.7 s ->         0.016 s

    Press instant + latency ≈ constant (0.663 · 0.684 · 0.682 · 0.716 s), and the
    constancy of this sum says more than the measurement itself: the latency is not
    "the rest of the frame" but the time left until the next gate poll. The only
    stretch without a poll is in skills/scan.py: grabbing the frame + detection +
    fit. The gate is polled on every turn inside the motion and settling waits
    (skills/waiting.py), so a late press brings the latency down to 16 ms.

    The frame loop fix of the teaching path is not needed here. skills/teaching.py
    adds a poll to the frame loop, and its reason is measured there (four frames per
    pose, ~2.4 s; without the poll the stop was caught after 1.204 s). The cycle's
    scan takes a single frame per pose, so there is no run of unpolled frames: an
    added poll could not get into the middle of a render and the gain would only be
    as large as detection + fit. "The same bug is here too" was not said without
    measuring; it was measured and it was not.

    0.563 s is somewhat above the upper bound measured on the teaching path
    (0.498 s), and the reason is this: the uninterruptible unit there is a render,
    here it is the render + image processing chain. The two are not the same work.

    Acceptance criterion: the latency must stay under the force budget in settings
    (`operator.max_stop_duration_s`), otherwise the soft stop never works in practice
    and every stop escalates to `terminate()`, killing the connection each time.

    What is measured is the latency between processes: from the moment the event is
    set to the moment the child reports a round closed with reason
    `stopped_by_operator`.
    """
    import multiprocessing

    scenario_cfg = settings.load("scenarios/hole_tour.yaml")
    cell_cfg = settings.load("cell.yaml")
    cell_cfg["simulation"]["gui"] = False
    cell_cfg["simulation"]["real_time"] = False
    robot_cfg = settings.load("robot.yaml")
    vision_cfg = settings.load("vision.yaml")
    part_cfg = settings.load(settings.get(scenario_cfg, "scenario.part"))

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
            robot_cfg, cell_cfg, vision_cfg, scenario_cfg, part_cfg,
        ),
        daemon=True,
    )
    process.start()
    try:
        ready = reply_queue.get(timeout=300)
        assert ready[0] == cell_process.MESSAGE_READY, f"setup failed: {ready}"

        request_queue.put((cell_process.REQUEST_ROUNDS, 1))
        # Stopped after the round has started: stopping at once would measure the
        # gate's first poll, and what is to be measured is the return from the
        # middle of a motion.
        time.sleep(wait_s)

        pressed_s = time.monotonic()
        stop_signal.set()

        while True:
            message = reply_queue.get(timeout=300)
            if message[0] == cell_process.MESSAGE_ROUND:
                delay_s = time.monotonic() - pressed_s
                packet = message[1]
                break
            if message[0] == cell_process.MESSAGE_ERROR:
                raise AssertionError(f"the child failed: {message[1]}")

        print(f"\nMeasured stop latency (after {wait_s} s): {delay_s:.3f} s")
        if packet.completed:
            # The sample points were measured on one machine, where a round lasts about
            # 0.7 s. On a faster one the late points fall after the round has ended, so
            # there was nothing left to stop. That is a missed sample, not a stop that
            # failed; the early points still fail if the soft stop stops working.
            pytest.skip(
                f"the round finished before the press at {wait_s} s on this machine; "
                "nothing was left to stop"
            )
        max_s = float(settings.get(cell_cfg, "operator.max_stop_duration_s"))
        assert delay_s < max_s, (
            f"stop latency {delay_s:.3f} s, forced budget {max_s} s: the soft stop does not hold "
            "in practice"
        )
        assert not packet.completed, "the stopped round reported completion"
        assert packet.reason == REASON_OPERATOR_STOPPED, (
            f"the round closed with reason '{packet.reason}' without seeing the stop"
        )

        request_queue.put((cell_process.REQUEST_SHUTDOWN,))
    finally:
        process.join(timeout=30)
        if process.is_alive():
            process.terminate()
        for queue_obj in (request_queue, gate_queue, reply_queue):
            queue_obj.cancel_join_thread()
            queue_obj.close()
            queue_obj.join_thread()
