"""Bridge that drives the long lived measurement process and turns its replies into
Qt signals.

The measurement takes the arm to three scan poses, grabs 12 frames and lasts 7.2 s
(measured). The window has to respond during that time; otherwise macOS counts the
application as "not responding" and the operator, thinking the program crashed,
closes it.

The work is done by a separate process, not a thread; the reason and measurement
are in `ui/measurement_process.py`. The `QThread` here only drains the queue of the
child process: since it does no work itself it does not hold the GIL, and the
interface stays smooth.

The process is no longer single shot (phase 18 PR 4). `run()` used to run one
measurement and kill the process. Once preview was added that got expensive: the
operator corrects the declaration and previews again and again, and every preview
would pay the setup cost (arm connection + URDF + camera + scene) anew. Now
`run()` is a pump: the process is born once and fed from the request queue.

Requests are sent from the Qt main thread and this is safe:
`multiprocessing.Queue.put` does not block (the queue has its own feeder thread),
so the event loop does not freeze. The plan relies on this and
tests/test_teaching_ui.py pins it.
"""

from __future__ import annotations

import logging
import multiprocessing
import queue
import threading
import time
from typing import Any, Mapping, Optional

from PySide6.QtCore import QThread, Signal

from common import log, settings
from skills import teaching as core
from ui import measurement_process

_logger = logging.getLogger("ui.worker")

# The queue is polled at this interval. The number is not a threshold, only how often
# we look whether the child process has died; progress messages arrive without
# waiting.
_POLL_S = 0.1

CANCEL_MESSAGE = "measurement cancelled"
# The soft stop went unanswered and the process was terminated by force. A text
# separate from cancellation: the operator pressed "Stop" and may think the arm
# stopped; since force also kills the connection, the next request pays the setup
# again and the screen has to show that.
FORCE_STOPPED_MESSAGE = "measurement terminated (stop request got no reply)"

# Which request's reply is awaited. The timeout budget is chosen by it: the
# measurement visits three poses and takes 12 frames, the preview one pose and one
# frame. Waiting 60 s for a preview would hide that it is stuck.
PENDING_NONE = None
PENDING_PREVIEW = "preview"
PENDING_MEASUREMENT = "measurement"


class MeasurementWorker(QThread):
    """Drives the measurement process and turns its replies into Qt signals.

    The core does not know Qt: it is given plain progress and observer callbacks.
    This is the boundary; if Qt leaked into the core, the same measurement could no
    longer run from the command line.

    Stopping has two stages (phase 18 PR 5):

      `halt()`   soft. An event is set, the child sees it through `FlagGate` inside
                 the motion loop and stops the arm there (skills/waiting.py). The
                 connection lives, the process lives, the measurement returns with
                 `stopped_by_operator` and the next request does not pay the setup
                 cost again.
      `abort()`  force. `terminate()`s the process; the connection dies too and the
                 window builds a new worker on the next request. Used only if the soft
                 stop does not answer: the middle of a camera render (565 ms) or a
                 stuck driver.

    The operator sees one button. The system chooses the stage; two buttons would ask
    the operator a question they cannot know the answer to.

    This corrects a reason written here in PR 4, which said that cooperative cancel
    would only take hold at pose boundaries (with ~2.5 s delay) and would need cancel
    checks scattered through the `skills/` layer. Neither was true:
    skills/waiting.py was written for exactly this in phase 11, and `poll()` is called
    inside every polling loop.
    """

    ready = Signal(float)
    progressed = Signal(str, int, int)
    preview_ready = Signal(object)
    completed = Signal(object, object)
    failed = Signal(str, object)

    def __init__(
        self,
        robot_cfg: Mapping[str, Any],
        cell_cfg: Mapping[str, Any],
        vision_cfg: Mapping[str, Any],
        parent: Optional[Any] = None,
    ) -> None:
        super().__init__(parent)
        self._robot_cfg = robot_cfg
        self._cell_cfg = cell_cfg
        self._vision_cfg = vision_cfg
        self._max_measurement_s = float(
            settings.get(vision_cfg, "teaching.max_measurement_time_s")
        )
        self._max_preview_s = float(
            settings.get(vision_cfg, "teaching.max_preview_time_s")
        )
        self._max_stop_s = float(
            settings.get(vision_cfg, "teaching.max_stop_duration_s")
        )
        self._process: Optional[Any] = None
        self._cancel = False
        # `_pending` is seen by two threads: the request is written from the Qt main
        # thread, the reply is cleared by the pump. Without a lock the timeout counter
        # could run at the wrong moment.
        self._lock = threading.Lock()
        self._pending: Optional[str] = PENDING_NONE
        # Total deadline of the request, from the monotonic clock (phase 18 PR 6b).
        # Kept under the same lock as `_pending`: both are written together and
        # cleared together.
        self._deadline_s: Optional[float] = None
        context = multiprocessing.get_context("spawn")
        self._request_queue = context.Queue()
        # Stop does not go through the queue: the child cannot read the queue while
        # processing a request. The event is the only channel that can be polled from
        # inside the motion loop.
        self._stop_signal = context.Event()
        self._stop_started_s: Optional[float] = None
        self._context = context

    # --- requests ---------------------------------------------------------

    def preview_request(self, declaration: "core.Declaration") -> None:
        self._send_request(measurement_process.REQUEST_PREVIEW, declaration, PENDING_PREVIEW)

    def measure(self, declaration: "core.Declaration") -> None:
        self._send_request(measurement_process.REQUEST_MEASURE, declaration, PENDING_MEASUREMENT)

    def _send_request(self, kind: str, declaration: "core.Declaration", pending: str) -> None:
        # A stale stop must not poison the next request. If the event stayed set, the
        # new measurement would stop at the first motion poll and the operator would
        # see nothing happen although they pressed "Measure".
        self._stop_signal.clear()
        self._stop_started_s = None
        with self._lock:
            self._pending = pending
            # The deadline starts here, not at the first reply: the setting says "if
            # the measurement is not done in this time", and the measurement starts
            # when the operator presses the button. Setup cost is inside this budget.
            self._deadline_s = time.monotonic() + self._max_s(pending)
        self._request_queue.put((kind, declaration))

    def shut_down(self) -> None:
        """Shuts the process down cleanly; not a cancel.

        Called when the window closes. The shutdown request is queued, the child leaves
        the context manager and closes the arm/camera connection itself. `terminate()`
        does not do that.
        """
        try:
            self._request_queue.put((measurement_process.REQUEST_SHUTDOWN,))
        except (ValueError, OSError):
            # The queue is already closed, and there is nothing left to close.
            pass

    def halt(self) -> None:
        """The operator's "Stop", the first step of the escalation.

        It sets the event and returns without blocking. The child sees it inside the
        motion polling loop, stops the arm there and ends the measurement with
        `stopped_by_operator`; the connection lives.

        If no reply comes within `max_stop_duration_s`, the pump escalates to
        `abort()`. Escalation is the system's job, not the operator's.
        """
        log.event(_logger, "measurement_stopping", pending=str(self._pending))
        # The deadline comes from the monotonic clock. The stop budget is real time
        # from the button press, and progress messages cannot extend it; if they
        # could, a stuck measurement that keeps producing progress would never
        # escalate to force.
        #
        # Until PR 6b this file had two time semantics: real time here, and in the
        # measurement timeout a tick counter reset on every message. The second was
        # fixed (`_expired`), and now both measure the same thing.
        self._stop_started_s = time.monotonic()
        self._stop_signal.set()

    def abort(self) -> None:
        """Terminates the process by force, the second step of the escalation.

        There is no safe way to kill a running thread; a thread cut in the middle of a
        PyBullet call corrupts the process. A separate process can be terminated, and
        the arm connection closes with it.

        The price is clear: the connection dies too, so the next request pays the setup
        again. The window builds a new worker. So `halt()` is tried first; this is
        called only if that goes unanswered (and on window close if `shut_down()` does
        not finish in time).
        """
        self._cancel = True
        process = self._process
        if process is not None and process.is_alive():
            process.terminate()

    # --- pompa ------------------------------------------------------------

    def run(self) -> None:
        queue_obj = self._context.Queue()
        # daemon: if the window is closed the measurement process is not left behind.
        self._process = self._context.Process(
            target=measurement_process.run,
            args=(
                self._request_queue,
                queue_obj,
                self._stop_signal,
                dict(self._robot_cfg),
                dict(self._cell_cfg),
                dict(self._vision_cfg),
            ),
            daemon=True,
        )
        self._process.start()
        try:
            self._drain_queue(queue_obj)
        finally:
            self._process.join(timeout=_POLL_S * 10)
            if self._process.is_alive():
                self._process.kill()
            # If the queue is not closed, operating system semaphores leak and Python
            # prints a warning at exit; one would pile up per measurement.
            queue_obj.close()
            queue_obj.join_thread()
            self._request_queue.close()
            self._request_queue.join_thread()

    def _max_s(self, pending: Optional[str]) -> float:
        """Time budget of this request kind."""
        if pending == PENDING_PREVIEW:
            return self._max_preview_s
        return self._max_measurement_s

    def _drain_queue(self, queue_obj) -> None:
        while True:
            try:
                message = queue_obj.get(timeout=_POLL_S)
            except queue.Empty:
                if self._cancel:
                    self.failed.emit(CANCEL_MESSAGE, None)
                    return
                if not self._process.is_alive():
                    # The process died without leaving a message: memory, signal or
                    # crash. If this stayed silent the window would say "measuring"
                    # forever.
                    self.failed.emit(
                        f"measurement process ended unexpectedly (exit {self._process.exitcode})",
                        None,
                    )
                    return

                if self._should_force_stop():
                    log.warning(
                        _logger,
                        "teaching_stop_forced",
                        pending=str(self._pending),
                        max_stop_s=self._max_stop_s,
                    )
                    self.abort()
                    self.failed.emit(FORCE_STOPPED_MESSAGE, None)
                    return

                if self._expired():
                    return
                continue

            if self._dispatch(message):
                return

            # The deadline is checked when a message arrives too. Checked only
            # in the empty queue branch, a measurement that produces progress
            # messages but never finishes would never hit the limit: if messages
            # come more often than `_POLL_S`, that branch is not entered. This is
            # the real closure of 6b.
            if self._expired():
                return

    def _dispatch(self, message) -> bool:
        """Sends the message to the right signal. Returns True when the pump should end."""
        kind = message[0]

        if kind == measurement_process.MESSAGE_PROGRESS:
            self.progressed.emit(message[1], message[2], message[3])
            return False

        if kind == measurement_process.MESSAGE_READY:
            log.event(_logger, "measurement_process_ready", setup_s=message[1])
            self.ready.emit(float(message[1]))
            return False

        if kind == measurement_process.MESSAGE_PREVIEW:
            self._clear_pending()
            preview = message[1]
            log.event(
                _logger, "preview_ready",
                pose=preview.pose_name,
                plate=preview.plate_found,
                hole_candidates=preview.hole_candidates,
                setup_s=preview.setup_s,
                motion_s=preview.motion_s,
            )
            self.preview_ready.emit(preview)
            return False

        if kind == measurement_process.MESSAGE_RESULT:
            self._clear_pending()
            self.completed.emit(message[1], message[2])
            return False

        if kind == measurement_process.MESSAGE_ERROR:
            self._clear_pending()
            log.error(
                _logger,
                "teaching_ui_measurement_interrupted",
                reason="measurement_process",
                message=str(message[1]),
            )
            self.failed.emit(str(message[1]), message[2])
            return False

        # Unknown message type. This used to be an `else` branch saying "anything
        # else is an error", and adding a new message type while forgetting its
        # dispatch would silently count the measurement as failed and end it. Now
        # the pump stays up and the problem is logged by its own name.
        log.warning(_logger, "unknown_measurement_message", kind=str(kind))
        return False

    def _expired(self) -> bool:
        """Whether the total time of the pending request has run out; if so, give up.

        The limit is total time, not the gap between messages (phase 18 PR 6b). Until
        2026-09-25 the counter was reset on every message; the settings file said "if
        the measurement is not done in this time" but the code did "if there is this
        much silence between two messages". With 12 progress messages the real ceiling
        was ~720 s. When a documented contract and behaviour diverge, what is trusted
        is the document; the side that was fixed is the code.

        The pattern is not new: the stop budget (`_should_force_stop`) has been
        measured from the monotonic clock the same way since PR 5.
        """
        with self._lock:
            deadline_s = self._deadline_s
            pending = self._pending
        # Counting with nothing pending would make a window with no requests report
        # "measurement not done" after 60 s.
        if deadline_s is None or time.monotonic() <= deadline_s:
            return False

        max_s = self._max_s(pending)
        log.warning(
            _logger, "measurement_time_expired", pending=str(pending), max_s=max_s
        )
        self.abort()
        self.failed.emit(
            f"{pending} did not finish within {max_s:.0f} seconds in total", None
        )
        return True

    def _should_force_stop(self) -> bool:
        """Whether the soft stop has exceeded its budget."""
        start_s = self._stop_started_s
        if start_s is None:
            return False
        return time.monotonic() - start_s > self._max_stop_s

    def _clear_pending(self) -> None:
        # The stop deadline is lifted here too: a final reply from the child
        # (result, preview or error) means the stop took effect or the job was
        # already over.
        self._stop_started_s = None
        with self._lock:
            self._pending = PENDING_NONE
            self._deadline_s = None
