"""The half of the cycle that runs in a separate process. There is no Qt in this
file and there must not be.

Sibling of `ui/measurement_process.py`: that one carries the teaching
measurement, this one the cycle. All the reasons there apply here too and are not
repeated; only what is specific to this file is written here.

Why a separate process, measured (PROJECT.md §8, phase 17):

PyBullet's software renderer does not release the GIL during `getCameraImage`. If
the cycle runs in the same program as the Qt window, the window freezes: in a
`QThread` attempt, 6.56 s of a 7.2 s measurement were blocked, the longest blocks
567 · 565 · 550 ms. The second gain matters at least as much: a running thread
cannot be killed safely, a process can.

Why `measurement_process.py` was not extended, three measured reasons:

  1. Setup differs. `measurement_process` uses `skills/teaching.open_connection`,
     which deliberately builds the `Cell` with `detector=None, model=None` (the
     detector is born from the operator's declaration, which is unknown at
     startup). The cycle needs a detector from `part_cfg`, `part_model.load`, the
     part scene and the guard. Merging them would mean a half built `Cell` in one
     mode.
  2. Time semantics differ, which is the deciding one. `ui/worker.py` puts a
     total deadline on every request. `wait_to_resume()`, which legitimately
     blocks for minutes while the operator looks at the arm, does not fit that
     pump. Phase 18 PR 6b was exactly about two time semantics being separated;
     putting a third into the same pump would bring that class of bug back.
  3. Blast radius. `worker.py` is 388 lines and passes under 75 Qt tests; the
     teaching path works and this move must not break it.

A shared pump abstraction is not extracted now: the house rule of
`measurement_process.py` is not to produce an abstraction that has no second
consumer today. Once two pumps exist and the repetition is visible, it is
extracted in a separate round whose acceptance criterion is "the numbers are
identical".

Two queues carry load, not one. `request_queue` brings requests, `gate_queue`
brings the operator's answers. The reason is the same one
`measurement_process.py` gives for `stop_event`: during `REQUEST_ROUNDS` the child
is inside `run_one_round` for minutes and never reaches `request_queue.get()`.
With answers in that queue, the operator's decision would wait for the round to
finish, while that decision is exactly what keeps the round going.

Stop and pause do not go through a queue; they stay `Event`s. `poll()` is called
~1370 times per round (measured) and must not touch a queue; the reason is the
first decision in the `ChannelGate` description (skills/gate.py).

The setup currently exists in two copies, here and in `_attach` of app/panel.py.
This is a named debt, not a hidden one. Phase 19 Q7 closes the copy (as
app/panel.py goes headless). Until then the guard is a measurement: the
comparison test in tests/test_cell_process.py requires the numbers of a round run
in the child to be identical to an in process `run_one_round`. If the two setups
diverge, the numbers diverge and the test goes red.

The child produces the rows, which is why this file imports from `app/`. The
direction is downward and legitimate: in the layer scheme of PROJECT.md §4 the
operator interface sits above application logic. app/screen.py is a pure module
that opens no window and commands no arm (its own docstring, phase 11). The
alternative was the Qt side importing app/screen.py, which would be wrong:
app/screen.py loads cv2 through vision/drawing.py, so the window process would get
cv2 next to the 318 MB of PySide6. Here cv2 already exists and must.
"""

from __future__ import annotations

import contextlib
import logging
import queue
import time
from typing import Any, Mapping, Optional

from app import calibration_check, screen
from app.session import driver_line
from common import factory, log, part_model, settings
from skills import cycle
from skills import guard as guard_module
from skills import summary as summary_module
from skills.cell import Cell
from skills.gate import ChannelGate

_logger = logging.getLogger("ui.cell_process")

# --- requests: parent -> child (request_queue) ---------------------------
REQUEST_CALIBRATION = "check_calibration"
REQUEST_ROUNDS = "run_rounds"
REQUEST_SHUTDOWN = "shutdown"

# --- answers: parent -> child (gate_queue, a separate queue) -------------
REQUEST_ANSWER = "operator_answer"

# --- replies: child -> parent (reply_queue) ------------------------------
MESSAGE_READY = "ready"
MESSAGE_CALIBRATION = "calibration_result"
MESSAGE_ROUND = "round"
MESSAGE_WAITING = "waiting"
MESSAGE_QUESTION = "question"
MESSAGE_ANSWERED = "answered"
MESSAGE_FINISHED = "done"
MESSAGE_ERROR = "error"


class RoundPacket:
    """The form of a round that goes to the interface. It has to be picklable.

    A plain class rather than a `dataclass`, with fields only of `ndarray`, `str`,
    `float`, `bool`, `tuple`, `list` and `None`: the reason is documented, measured,
    on `measurement_process.Preview`. If a cv2 object, lambda or open file leaked in,
    the child process would die silently, the parent would get nothing from the queue
    and the window would stay on the "running" screen.

    `RoundResult` does not cross as it is, deliberately: it holds detections, frames
    and pose objects; even if picklable it would leak the vocabulary of the skill
    layer into the interface (§4: the interface does not leak the vocabulary of what
    is below it upwards).

    annotated_frame_bgr: frame with the detections drawn on it, (H,W,3) uint8, BGR.
        None if the arm never reached a scan pose, an ordinary situation
        (`draw_frame` in app/screen.py); the interface then shows only the rows.

        The frame crosses as pixels and is drawn here. The cost is measured and not
        worth shrinking: 640x480x3 = 921 600 bytes, pickling and unpickling 0.05 ms,
        rendering the same frame 565 ms, so transport is 0.01% of production
        (`measurement_process.py`). The gain is large: the measured label overlap
        handling, contrast strip and off frame suppression of vision/drawing.py are
        not written a second time in QPainter.

    panel_lines / status_lines: text does not cross as pixels but as a
        `list[tuple[str, str]]` of a few hundred bytes. This is where the transport
        pays for itself: Qt paints them with a real font, and the "+N rows hidden"
        overflow of the cv2 panel disappears.

        `status_lines` carries only rows that only the child can know: driver state
        and the calibration check if any. This process owns the arm connection (phase
        19 PR 6c-1), so the parent cannot call `get_state()`. The session state row
        is the parent's job and is not here.
    """

    def __init__(
        self,
        round_number: int,
        round_count: int,
        annotated_frame_bgr,
        panel_lines: list[tuple[str, str]],
        status_lines: list[tuple[str, str]],
        fatal: bool,
        completed: bool,
        reason: str,
    ) -> None:
        self.round_number = round_number
        self.round_count = round_count
        self.annotated_frame_bgr = annotated_frame_bgr
        self.panel_lines = panel_lines
        self.status_lines = status_lines
        self.fatal = fatal
        self.completed = completed
        self.reason = reason


class _QueueChannel:
    """`multiprocessing.Queue` counterpart of the `OperatorChannel` contract.

    This class lives here, not in skills/gate.py. That file sets the rule itself: the
    skill layer knows no transport technology and the channel is duck typed.
    `test_gate_contract_knows_no_transport` in tests/test_architecture.py locks it,
    and the lock is useful exactly while this file is written: slipping a
    `multiprocessing` import into skills/gate.py is the easiest wrong step when
    writing a gate that crosses a process boundary.

    It uses two queues with separate directions: questions are written to
    `reply_queue` (child -> parent), answers are read from `gate_queue` (parent ->
    child).
    """

    def __init__(self, reply_queue, gate_queue) -> None:
        self._reply_queue = reply_queue
        self._gate_queue = gate_queue

    def send_waiting(self, token: int, options: tuple[str, ...]) -> None:
        self._reply_queue.put((MESSAGE_WAITING, token, tuple(options)))

    def send_question(
        self, token: int, reason: str, model_name: str, options: tuple[str, ...]
    ) -> None:
        self._reply_queue.put(
            (MESSAGE_QUESTION, token, reason, model_name, tuple(options))
        )

    def receive_answer(self, timeout_s: float) -> Optional[tuple[int, str]]:
        """`(token, choice)`, or None if the time ran out.

        A timeout here is not a failure but a heartbeat. The gate makes this call
        in a loop with a short timeout and checks the stop flag on every turn (the
        second decision in skills/gate.py): a bare blocking read would hang forever
        when the window closes.
        """
        try:
            message = self._gate_queue.get(timeout=timeout_s)
        except queue.Empty:
            return None

        if not message or message[0] != REQUEST_ANSWER:
            # An unexpected message is not swallowed silently. Passing it with
            # `pass` would make a bug in the parent look like "the operator is not
            # answering", and the gate would wait forever.
            log.warning(
                _logger, "unexpected_gate_message", kind=str(message[0] if message else None)
            )
            return None
        return (int(message[1]), str(message[2]))

    def waiting_done(self, token: int, decision: str) -> None:
        self._reply_queue.put((MESSAGE_ANSWERED, token, decision))


@contextlib.contextmanager
def cycle_connection(
    robot_cfg: Mapping[str, Any],
    cell_cfg: Mapping[str, Any],
    vision_cfg: Mapping[str, Any],
    part_cfg: Mapping[str, Any],
    gate,
):
    """Builds the arm, camera, detector, model, cell and scene; closes them on exit.

    The connection is inside `try/finally` too, the measured lesson of
    app/panel.py: setup builds camera, detector, model and scene after connecting the
    arm. If one of those four fails (missing setting, broken recipe, missing file)
    and the close never runs, the price in simulation is a leaked PyBullet client, in
    a real cell an arm left connected and energised.

    `gate` is required and not left to the default of `Cell`: the default `AutoGate`
    never blocks and never stops. An arm that cannot be stopped in a cycle driven by
    the operator window would silently lose the safety requirement of phase 11.
    """
    arm = factory.make_robot_driver(robot_cfg, cell_cfg)
    arm.connect()
    try:
        camera = factory.make_camera(cell_cfg, arm)
        camera.connect()
        try:
            cell = Cell(
                arm=arm,
                camera=camera,
                detector=factory.make_detector(vision_cfg, part_cfg, cell_cfg),
                model=part_model.load(part_cfg),
                robot_cfg=dict(robot_cfg),
                cell_cfg=dict(cell_cfg),
                vision_cfg=dict(vision_cfg),
                gate=gate,
            )
            # In simulation the scene places the part; in a real cell the operator has
            # put it there and this returns None (common/factory.py). The same code
            # runs in both.
            yield cell, factory.make_part_scene(cell_cfg, arm)
        finally:
            camera.disconnect()
    finally:
        arm.disconnect()


def run(
    request_queue,
    gate_queue,
    reply_queue,
    stop_signal,
    pause_signal,
    robot_cfg: Mapping[str, Any],
    cell_cfg: Mapping[str, Any],
    vision_cfg: Mapping[str, Any],
    scenario_cfg: Mapping[str, Any],
    part_cfg: Mapping[str, Any],
) -> None:
    """Child process: connects once and serves requests in order.

    No exception leaks out: if one did, the child would die silently, the parent
    would get nothing from the queue and the window would stay on the "running"
    screen. An error is a result too and goes through the queue.

    It is caught per request, not per process: one round blowing up must not kill the
    process, so the operator can see the reason and retry. Only a setup exception is
    fatal; without a connection there is nothing to do.
    """
    # No window is opened, and this is enforced at the child's own boundary.
    # Measured leak (2026-10-22, see `measurement_process.py`): app/panel.py
    # writes `--gui` into `cell_cfg["simulation"]` and passes the same
    # dictionary down; no link in the chain turned it back. The surface the
    # operator looks at is the Qt window, and the image goes through it.
    #
    # Before log setup: not opening a window is a safety decision and must not
    # be skippable because of a broken `log:` section.
    # `dict()` copies shallowly and the nested `simulation` dictionary is
    # shared with the caller; the two writes below would change its setting too
    # (measured, `test_child_overrides_window_setting_at_its_boundary`). In a
    # real child process the setting arrives as a pickled copy and the
    # difference does not show; it shows when called in process (tests, and
    # the panel itself at Q7). The child not reaching into the parent's state
    # is the basic rule of this file.
    #
    # `.get(...) or {}` also covers an empty YAML section, unlike
    # `setdefault`: writing `simulation:` and leaving it empty makes the value
    # None, and `setdefault` would return that None and kill the child with
    # `None["gui"]`.
    cell_cfg = dict(cell_cfg)
    cell_cfg["simulation"] = dict(cell_cfg.get("simulation") or {})
    cell_cfg["simulation"]["gui"] = False
    cell_cfg["simulation"]["real_time"] = False

    start_s = time.monotonic()
    try:
        # Logging is set up again in this process. A child born with `spawn` does
        # not inherit the logging state of the main process: the root logger has no
        # handler and Python's `lastResort` takes over (level WARNING, unformatted,
        # without source name). Until this line was written, all INFO telemetry of
        # the cycle was dropped silently, on the very path the operator uses.
        #
        # It is inside the `try`, a deliberate departure from
        # `measurement_process.py`: there log setup is outside the try, so with a
        # missing or broken `log:` section `settings.get` raises, the exception
        # leaks out of `run` and the child dies silently; the parent gets nothing
        # from the queue and the window stays on "running". This file's docstring
        # says exactly that must not happen, so log setup is a reportable error
        # too. Closing the window setting stays above, before logging: it is a
        # safety decision and, written the way it is, cannot raise.
        log.setup(settings.get(cell_cfg, "log"))

        operator_cfg = settings.get(cell_cfg, "operator")
        gate = ChannelGate(
            _QueueChannel(reply_queue, gate_queue),
            is_stopped=stop_signal.is_set,
            # No constant number: the interval comes from `operator.poll_interval_s`,
            # and its meaning (maximum time between the key press and the arm
            # stopping) is written in config/cell.yaml.
            poll_interval_s=float(settings.get(operator_cfg, "poll_interval_s")),
            is_paused=pause_signal.is_set,
        )
        with cycle_connection(
            robot_cfg, cell_cfg, vision_cfg, part_cfg, gate
        ) as (cell, part_scene):
            setup_s = time.monotonic() - start_s
            # The ready signal is sent and Q1b connects it. `ui/worker.py` defines the
            # same signal but its window never connects it, so the operator never
            # learns that setup takes seconds. Not repeated here.
            reply_queue.put((MESSAGE_READY, round(setup_s, 3)))
            _serve_requests(
                request_queue,
                reply_queue,
                cell,
                part_scene,
                cell_cfg,
                scenario_cfg,
            )
    except BaseException as error:  # noqa: BLE001 — reason in the docstring
        reply_queue.put((MESSAGE_ERROR, f"{type(error).__name__}: {error}"))


def _serve_requests(
    request_queue,
    reply_queue,
    cell,
    part_scene,
    cell_cfg: Mapping[str, Any],
    scenario_cfg: Mapping[str, Any],
) -> None:
    while True:
        request = request_queue.get()
        kind = request[0]
        if kind == REQUEST_SHUTDOWN:
            return

        try:
            if kind == REQUEST_CALIBRATION:
                _serve_calibration(reply_queue, cell, cell_cfg)
            elif kind == REQUEST_ROUNDS:
                _serve_rounds(
                    reply_queue,
                    cell,
                    part_scene,
                    cell_cfg,
                    scenario_cfg,
                    int(request[1]),
                )
            else:
                reply_queue.put((MESSAGE_ERROR, f"unknown request: {kind}"))
        except BaseException as error:  # noqa: BLE001 — reason in `run`
            reply_queue.put((MESSAGE_ERROR, f"{type(error).__name__}: {error}"))


def _serve_calibration(reply_queue, cell, cell_cfg: Mapping[str, Any]) -> None:
    """The start of session routine of §9; the gate is passed through.

    The check takes seconds and goes to reference poses; the arm has to be stoppable
    then too. Called without a gate the behaviour does not change
    (app/calibration_check.py), so not passing it would be a silent loss of safety.
    """
    result = calibration_check.check(
        cell.arm, cell.camera, dict(cell_cfg), gate=cell.gate
    )
    # `CheckResult` does not cross as an object: the output of `lines()` and two
    # scalars cross. The picklability rule is written on `RoundPacket` and applies
    # here too; these three are all the interface needs anyway.
    reply_queue.put(
        (MESSAGE_CALIBRATION, result.passed, result.state, result.lines())
    )


def _serve_rounds(
    reply_queue,
    cell,
    part_scene,
    cell_cfg: Mapping[str, Any],
    scenario_cfg: Mapping[str, Any],
    round_count: int,
) -> None:
    """Runs the requested number of rounds; sends a packet at the end of each.

    Stops on a fatal error (§4: stop and lock). The session holds the lock and the
    session is in the parent, so all that is done here is to stop and report the flag
    with the packet: after a round that comes with `fatal`, the parent requests no new
    round. Deriving the decision in two places (once here, once in the parent) would
    be a copy that can diverge; the `RoundResult.fatal` flag exists for exactly that.
    """
    operator_cfg = settings.get(cell_cfg, "operator")

    for round_number in range(1, round_count + 1):
        if part_scene is not None:
            part_scene.place()

        outcome = cycle.run_one_round(cell, dict(scenario_cfg))
        # Guard state is reported every round: the counters accumulate over the whole
        # session, so the summary of the last round describes the whole session.
        summary = summary_module.summarize(outcome, guard_module.summary(cell.guard))

        log.event(
            _logger,
            "round_done",
            round_no=round_number,
            completed=summary.completed,
            reason=summary.reason,
            found_holes=summary.found_holes,
            processed=summary.processed,
            fatal=outcome.fatal,
        )

        reply_queue.put(
            (
                MESSAGE_ROUND,
                _make_packet(outcome, summary, cell, operator_cfg, round_number, round_count),
            )
        )
        if outcome.fatal:
            return

    reply_queue.put((MESSAGE_FINISHED,))


def _make_packet(
    outcome, summary, cell, operator_cfg: dict, round_number: int, round_count: int
) -> RoundPacket:
    """Turns the round into flat data for the interface: frame as pixels, text as data."""
    scan = screen.scan_to_show(outcome)
    frame = screen.draw_frame(
        scan, cell.model, cell.camera.intrinsics_of(), operator_cfg
    )
    return RoundPacket(
        round_number=round_number,
        round_count=round_count,
        annotated_frame_bgr=frame,
        panel_lines=screen.panel_lines(summary, scan, round_number, round_count),
        status_lines=_status_lines(cell),
        fatal=bool(outcome.fatal),
        completed=bool(summary.completed),
        reason=str(summary.reason),
    )


def _status_lines(cell) -> list[tuple[str, str]]:
    """Status rows that only this process can know.

    Driver state has to go through here: this process owns the arm connection (phase
    19 PR 6c-1, driver/base.py), and if the parent could call `get_state()` the single
    owner rule would be broken.

    The session state row is deliberately not here: the session machine reacts to the
    operator's actions (app/session.py) and has to sit beside the window. The two are
    joined in the panel as separate rows; app/panel.py explains why they were not
    reduced to one.
    """
    return [("driver", driver_line(cell.arm.get_state().state))]
