"""Bridge that drives the inspection process and turns its replies into Qt signals.

A simpler sibling of `ui/cell_worker.py`: inspection has no stop, pause or
question to the operator; there is one request (inspect) and one reply. The work
runs in a separate process; the `QThread` here only drains the reply queue.

The process is born inside `run()`, not in the constructor (reason in
cell_worker.py): not every Qt test that builds the worker should open a PyBullet
process.

If the child dies silently (`is_alive`) the window does not stay on "inspecting";
an error signal is sent.
"""

from __future__ import annotations

import logging
import multiprocessing
import queue
from typing import Any, Mapping, Optional

from PySide6.QtCore import QThread, Signal

from common import log
from ui import inspection_process

_logger = logging.getLogger("ui.inspection_worker")

_POLL_S = 0.1


class InspectionWorker(QThread):
    ready = Signal(float, object)  # setup_s, scenario names (list)
    result = Signal(object)  # InspectionPacket
    failed = Signal(str)
    recipe_changed = Signal(str, int)  # recipe name, hole count

    def __init__(
        self,
        robot_cfg: Mapping[str, Any],
        cell_cfg: Mapping[str, Any],
        vision_cfg: Mapping[str, Any],
        parent: Optional[Any] = None,
        recipe_path: Optional[str] = None,
    ) -> None:
        super().__init__(parent)
        self._cfgs = (robot_cfg, cell_cfg, vision_cfg)
        self._recipe_path = recipe_path
        context = multiprocessing.get_context("spawn")
        self._context = context
        self._request_queue = context.Queue()
        self._reply_queue = context.Queue()
        self._stop_signal = context.Event()
        self._process: Optional[Any] = None
        self._close_requested = False

    def inspect(self, scenario: Optional[str] = None) -> None:
        self._request_queue.put((inspection_process.REQUEST_INSPECT, scenario))

    def change_recipe(self, recipe_path: str) -> None:
        """Changes the recipe to inspect without dropping the connection."""
        self._request_queue.put((inspection_process.REQUEST_RECIPE, recipe_path))

    def shut_down(self) -> None:
        """Clean shutdown: tells the child to close and waits for it to finish."""
        self._close_requested = True
        self._request_queue.put((inspection_process.REQUEST_SHUTDOWN,))
        if self.isRunning():
            self.wait(10_000)

    def run(self) -> None:  # noqa: D102 — QThread entry point
        robot_cfg, cell_cfg, vision_cfg = self._cfgs
        self._process = self._context.Process(
            target=inspection_process.run,
            args=(
                self._request_queue, self._reply_queue, self._stop_signal,
                dict(robot_cfg), dict(cell_cfg), dict(vision_cfg), self._recipe_path,
            ),
            daemon=True,
        )
        self._process.start()
        try:
            while True:
                try:
                    message = self._reply_queue.get(timeout=_POLL_S)
                except queue.Empty:
                    if not self._process.is_alive():
                        if not self._close_requested:
                            self.failed.emit("inspection process ended unexpectedly")
                        return
                    continue
                if message[0] == inspection_process.MESSAGE_READY:
                    self.ready.emit(float(message[1]), list(message[2]))
                elif message[0] == inspection_process.MESSAGE_RESULT:
                    self.result.emit(message[1])
                elif message[0] == inspection_process.MESSAGE_RECIPE:
                    self.recipe_changed.emit(str(message[1]), int(message[2]))
                elif message[0] == inspection_process.MESSAGE_ERROR:
                    self.failed.emit(str(message[1]))
                    if not self._process.is_alive():
                        return
        finally:
            if self._process is not None and self._process.is_alive():
                self._process.join(timeout=2.0)
                if self._process.is_alive():
                    self._process.terminate()
            log.event(_logger, "inspection_worker_finished")
