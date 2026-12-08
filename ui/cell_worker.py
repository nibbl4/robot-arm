"""Bridge that drives the cycle process and turns its replies into Qt signals.

Sibling of `ui/worker.py`: that one drives the teaching measurement, this one the
cycle. The work is done by a separate process, and the reason with its
measurement is in `ui/cell_process.py`. The `QThread` here only drains the child's
reply queue: since it does no work itself it does not hold the GIL, and the
interface stays smooth.

It deliberately differs from `worker.py` in three places:

1. No total deadline per request. `ui/worker.py` puts a total deadline on every
   request, which is right for the teaching measurement: the operator presses the
   button, the measurement takes 7.2 s, and if it is not done in 60 s it is stuck.
   The cycle has no such number and none will be made up:

   - `REQUEST_ROUNDS(n)` legitimately takes minutes; the operator chooses n.
   - `wait_to_resume()` is only called while the arm is stopped, and the time that
     passes while the operator looks at the arm is not a fault. A deadline would
     mean "decide in N seconds, or the arm carries on by itself / the job is
     cancelled"; both directions are unsafe, and that N would be a number nobody
     measured.

   What fills the gap is not a guess but two real signals: whether the child
   process has died (`is_alive`) and whether the soft stop was answered (measured
   budget, `operator.max_stop_duration_s`). Both are observable; neither tries to
   answer "how long should it have taken".

   There is no inactivity watchdog either, for the same reason: its budget has to
   exceed the longest legitimate duration of a round, that duration has not been
   measured in a real cell, and a number derived from the 1.67 s of simulation
   would be wrong on a real arm. The operator has "Stop" at every moment, and if
   it goes unanswered it escalates to force. A silent death is caught by
   `is_alive`; these two close the case of the window saying "running" forever.

2. A separate module. `worker.py` is 388 lines and passes under 75 Qt tests; the
   teaching path works and this move must not break it. The time semantics differ
   anyway (item above): putting a third semantic into the same pump would bring
   back the class of bug closed by phase 18 PR 6b.

3. No shared pump abstraction is extracted. The house rule of
   `measurement_process.py`: no abstraction without a second consumer today. Once
   two pumps exist and the repetition is visible, it is extracted in a separate
   round whose acceptance criterion is "the numbers are identical".

Requests are sent from the Qt main thread and this is safe:
`multiprocessing.Queue.put` does not block (the queue has its own feeder thread),
so the event loop does not freeze.
"""

from __future__ import annotations

import logging
import multiprocessing
import queue
import time
from typing import Any, Mapping, Optional

from PySide6.QtCore import QThread, Signal

from common import log, settings
from ui import cell_process

_logger = logging.getLogger("ui.cell_worker")

# The queue is polled at this interval. Not a threshold, only how often we look
# whether the child has died; messages arrive without waiting (same reason and
# number as `worker.py`).
_POLL_S = 0.1

CANCEL_MESSAGE = "cycle cancelled"
# The soft stop went unanswered and the process was terminated by force. A text
# separate from cancellation: the operator pressed "Stop" and may think the arm
# stopped; since force also kills the connection, the next request pays the setup
# again and the screen has to show that.
FORCE_STOPPED_MESSAGE = "cycle process terminated (stop request got no reply)"


class CellWorker(QThread):
    """Drives the cycle process and turns its replies into Qt signals.

    The core does not know Qt: only picklable data goes to the child and only
    picklable data comes back. This is the boundary; if Qt leaked into the core the
    same cycle could no longer run from the command line.

    Stopping has two stages (the pattern of `worker.py`):

      `halt()`   soft. An event is set, the child sees it through `ChannelGate`
                 inside the motion loop and stops the arm there
                 (skills/waiting.py). The connection lives, the process lives, the
                 round closes with reason `stopped_by_operator`, and the next request
                 does not pay the setup cost again.
      `abort()`  force. `terminate()`s the process; the connection dies too. Used
                 only if the soft stop does not answer within
                 `operator.max_stop_duration_s`.

    The operator sees one button. The system chooses the stage; two buttons would ask
    the operator a question they cannot know the answer to.
    """

    ready = Signal(float)
    calibration = Signal(bool, str, object)
    round_finished = Signal(object)
    # `tuple` does not pass as a type in a Qt signal; options are carried as `object`.
    waiting_state = Signal(int, object)
    asked = Signal(int, str, str, object)
    answered = Signal(int, str)
    rounds_done = Signal()
    failed = Signal(str)

    def __init__(
        self,
        robot_cfg: Mapping[str, Any],
        cell_cfg: Mapping[str, Any],
        vision_cfg: Mapping[str, Any],
        scenario_cfg: Mapping[str, Any],
        part_cfg: Mapping[str, Any],
        parent: Optional[Any] = None,
    ) -> None:
        super().__init__(parent)
        self._robot_cfg = robot_cfg
        self._cell_cfg = cell_cfg
        self._vision_cfg = vision_cfg
        self._scenario_cfg = scenario_cfg
        self._part_cfg = part_cfg
        self._max_stop_s = float(
            settings.get(cell_cfg, "operator.max_stop_duration_s")
        )

        self._process: Optional[Any] = None
        self._cancel = False
        self._stop_started_s: Optional[float] = None
        # A clean shutdown and a silent death are different things and the pump
        # must not confuse them. Without this flag, a child exiting after
        # `shut_down()` would show "ended unexpectedly" on screen. `worker.py` has
        # the same structure today and it does not show there because the window is
        # closing at that moment, so nobody reads the error. Not copied.
        self._close_requested = False

        context = multiprocessing.get_context("spawn")
        self._context = context
        self._request_queue = context.Queue()
        # Answers are in a separate queue. The reason is in the module description
        # of `cell_process.py`: during `REQUEST_ROUNDS` the child is inside
        # `run_one_round` for minutes and never reaches `request_queue.get()`.
        self._gate_queue = context.Queue()
        # Stop and pause do not go through a queue: `poll()` is called ~1370 times
        # per round and must not touch a queue (skills/gate.py).
        self._stop_signal = context.Event()
        self._pause_signal = context.Event()

        # The process is not born here but inside `run()` (pattern of
        # `worker.py`, verified by measurement). If it were, every Qt test building
        # the worker would open a PyBullet process and the whole panel suite would
        # fall out of the 13 second fast set.

    # --- requests ---------------------------------------------------------

    def check_calibration(self) -> None:
        """Orders the start of session routine of §9 from the child."""
        self._send_request((cell_process.REQUEST_CALIBRATION,))

    def run_rounds(self, round_count: int) -> None:
        self._send_request((cell_process.REQUEST_ROUNDS, int(round_count)))

    def _send_request(self, request: tuple) -> None:
        # A stale stop must not poison the next request. If the event stayed set,
        # the new cycle would stop at the first motion poll and the operator would
        # see nothing happen although they pressed "Start".
        self._stop_signal.clear()
        self._stop_started_s = None
        self._request_queue.put(request)

    def reply(self, token: int, choice: str) -> None:
        """Passes the operator's decision to the child, on the gate queue.

        Written to the request queue, the answer would wait for the round to
        finish: the child is inside `wait_to_resume()` and does not read the request
        queue, while this answer is exactly what keeps the round going.
        """
        self._gate_queue.put((cell_process.REQUEST_ANSWER, int(token), str(choice)))

    def pause(self) -> None:
        self._pause_signal.set()

    def resume(self) -> None:
        self._pause_signal.clear()

    def halt(self) -> None:
        """The operator's "Stop", the first step of the escalation.

        It sets the event and returns without blocking. The child sees it inside the
        motion polling loop, stops the arm there and ends the round with reason
        `stopped_by_operator`; the connection lives.
        """
        log.event(_logger, "cycle_stopping")
        # The deadline comes from the monotonic clock. The stop budget is real time
        # from the button press, and incoming messages cannot extend it; if they
        # could, a stuck cycle that keeps producing messages would never escalate
        # to force (lesson of phase 18 PR 6b).
        self._stop_started_s = time.monotonic()
        self._stop_signal.set()

    def shut_down(self) -> None:
        """Shuts the process down cleanly; not a cancel.

        The order matters and the reverse deadlocks: first the stop event is set, then
        the shutdown request is queued. If the child is running a round or waiting for
        the operator's answer inside `wait_to_resume()`, it is not reading
        `request_queue`; queueing shutdown alone would leave a message never read while
        the window closes. The stop event releases the gate and the motion loop, the
        round closes, the child returns to the request queue and sees shutdown there: it
        leaves the context manager and closes arm and camera itself. `terminate()` does
        not do that, and in a real cell this means not leaving the arm energised.
        """
        self._close_requested = True
        self._stop_signal.set()
        try:
            self._request_queue.put((cell_process.REQUEST_SHUTDOWN,))
        except (ValueError, OSError):
            # The queue is already closed, and there is nothing left to close.
            pass

    def abort(self) -> None:
        """Terminates the process by force, the second step of the escalation.

        There is no way to kill a running thread safely; a thread cut in the middle
        of a PyBullet call corrupts the process. A separate process can be
        terminated, and the arm connection closes with it.

        The price is clear: the connection dies too, so the next request pays the
        setup again. That is why `halt()` is tried first.
        """
        self._cancel = True
        process = self._process
        if process is not None and process.is_alive():
            process.terminate()

    # --- pompa ------------------------------------------------------------

    def run(self) -> None:
        reply_queue = self._context.Queue()
        # daemon: if the window is closed the cycle process is not left behind.
        self._process = self._context.Process(
            target=cell_process.run,
            args=(
                self._request_queue,
                self._gate_queue,
                reply_queue,
                self._stop_signal,
                self._pause_signal,
                dict(self._robot_cfg),
                dict(self._cell_cfg),
                dict(self._vision_cfg),
                dict(self._scenario_cfg),
                dict(self._part_cfg),
            ),
            daemon=True,
        )
        self._process.start()
        try:
            self._drain_queue(reply_queue)
        finally:
            self._process.join(timeout=_POLL_S * 10)
            if self._process.is_alive():
                self._process.kill()
            # If the queues are not closed, operating system semaphores leak and the
            # feeder threads write into closed pipes, printing orphan `BrokenPipeError`
            # traces (measured, phase 19 Q1a).
            for queue_obj in (reply_queue, self._request_queue, self._gate_queue):
                queue_obj.cancel_join_thread()
                queue_obj.close()
                queue_obj.join_thread()

    def _drain_queue(self, queue_obj) -> None:
        while True:
            try:
                message = queue_obj.get(timeout=_POLL_S)
            except queue.Empty:
                if self._cancel:
                    self.failed.emit(CANCEL_MESSAGE)
                    return
                if not self._process.is_alive():
                    if self._close_requested:
                        # The requested shutdown: the child saw it, left the context
                        # manager and closed arm and camera itself. This is not an
                        # error but the planned end.
                        log.event(_logger, "cycle_process_closed")
                        return
                    # The process died without leaving a message: memory, signal or
                    # crash. If this stayed silent the window would say "running"
                    # forever.
                    self.failed.emit(
                        f"cycle process ended unexpectedly (exit {self._process.exitcode})"
                    )
                    return
                if self._should_force_stop():
                    log.warning(
                        _logger,
                        "cycle_stop_forced",
                        max_stop_s=self._max_stop_s,
                    )
                    self.abort()
                    self.failed.emit(FORCE_STOPPED_MESSAGE)
                    return
                continue

            if self._dispatch(message):
                return

    def _dispatch(self, message) -> bool:
        """Sends the message to the right signal. Returns True when the pump should end."""
        kind = message[0]

        if kind == cell_process.MESSAGE_ROUND:
            self._clear_stop()
            self.round_finished.emit(message[1])
            return False

        if kind == cell_process.MESSAGE_READY:
            log.event(_logger, "cycle_process_ready", setup_s=message[1])
            self.ready.emit(float(message[1]))
            return False

        if kind == cell_process.MESSAGE_CALIBRATION:
            self._clear_stop()
            log.event(
                _logger, "calibration_check", passed=message[1], state=message[2]
            )
            self.calibration.emit(bool(message[1]), str(message[2]), message[3])
            return False

        if kind == cell_process.MESSAGE_WAITING:
            self.waiting_state.emit(int(message[1]), message[2])
            return False

        if kind == cell_process.MESSAGE_QUESTION:
            log.event(
                _logger, "operator_asked", reason=str(message[2]), hole=str(message[3])
            )
            self.asked.emit(int(message[1]), str(message[2]), str(message[3]), message[4])
            return False

        if kind == cell_process.MESSAGE_ANSWERED:
            self.answered.emit(int(message[1]), str(message[2]))
            return False

        if kind == cell_process.MESSAGE_FINISHED:
            self._clear_stop()
            self.rounds_done.emit()
            return False

        if kind == cell_process.MESSAGE_ERROR:
            self._clear_stop()
            log.error(
                _logger, "cycle_interrupted", reason="cell_process", message=str(message[1])
            )
            self.failed.emit(str(message[1]))
            return False

        # An unknown message type does not bring the pump down. This used to be an
        # `else` branch in `worker.py` saying "anything else is an error", and adding
        # a new message type while forgetting its dispatch would silently count the
        # cycle as failed and end it. The problem is logged by its own name and the
        # pump stays up.
        log.warning(_logger, "unknown_cycle_message", kind=str(kind))
        return False

    def _should_force_stop(self) -> bool:
        """Whether the soft stop has exceeded its budget."""
        start_s = self._stop_started_s
        if start_s is None:
            return False
        return time.monotonic() - start_s > self._max_stop_s

    def _clear_stop(self) -> None:
        """A final reply came from the child: the stop budget is lifted.

        Round packet, calibration result, done or error all mean "the stop took
        effect or the job is already over". `MESSAGE_WAITING` and `MESSAGE_QUESTION`
        are deliberately not in this list: they say the child is waiting for the
        operator, not that the stop held. For a stopped arm the gate will return STOP
        at the next poll anyway.
        """
        self._stop_started_s = None
