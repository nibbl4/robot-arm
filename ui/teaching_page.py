"""Teaching page: plugs the teaching window into the operator screen as a tab.

Temporary design: the inner `TeachingWindow` stays as it is with its own (old)
look and is only wrapped. When its look is redesigned, ui/teaching_window.py
changes, not this file.

The inner window is built on first open (`open_page`), not when the window opens:
its setup reads `hole_kinds(vision_cfg)`, and on most shifts the operator may
never enter this tab.

The shell decides who owns the arm and camera connection
(ui/inspection_window.py): this page only says "I am busy" and "I wrote a recipe",
and releases its own connection with `shut_down()` when asked.
"""

from __future__ import annotations

from typing import Any, Callable, Mapping, Optional

from PySide6.QtCore import Qt, Signal
from PySide6.QtWidgets import QFrame, QScrollArea, QVBoxLayout

from ui.hmi_shell import Page
from ui.teaching_window import TeachingWindow


class TeachingPage(Page):
    busy_changed = Signal(bool)
    recipe_saved = Signal(object)  # path of the written recipe (Path)

    def __init__(
        self,
        robot_cfg: Mapping[str, Any],
        cell_cfg: Mapping[str, Any],
        vision_cfg: Mapping[str, Any],
        window_factory: Optional[Callable[[], Any]] = None,
        parent=None,
    ) -> None:
        super().__init__("teaching", "Teach part", "teaching", (), parent)
        self._factory = window_factory or (
            lambda: TeachingWindow(robot_cfg, cell_cfg, vision_cfg)
        )
        self._inner: Optional[Any] = None
        self._vertical = QVBoxLayout(self)
        self._vertical.setContentsMargins(0, 0, 0, 0)

    def open_page(self) -> None:
        """Builds the inner window the first time; later calls do nothing."""
        if self._inner is not None:
            return
        self._inner = self._factory()
        self._inner.busy_changed.connect(self.busy_changed)
        self._inner.recipe_saved.connect(self.recipe_saved)
        # The standalone window sets its own minimum size (880x620) explicitly, and
        # that overrode the real minimum of the layout and squashed the rows
        # (measured: page area 672 px in a 1280x800 window, the form is taller). We
        # reset the minimum and put the page into a scroll area: if it does not fit
        # it scrolls instead of being squashed.
        self._inner.setMinimumSize(0, 0)
        scroll_area = QScrollArea()
        scroll_area.setWidgetResizable(True)
        scroll_area.setFrameShape(QFrame.NoFrame)
        scroll_area.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        scroll_area.setWidget(self._inner)
        self._vertical.addWidget(scroll_area)

    def is_busy(self) -> bool:
        return self._inner is not None and self._inner.is_busy()

    def shut_down(self) -> None:
        """Shuts down the measurement process (if any). The form stays as it is."""
        if self._inner is not None:
            self._inner.shut_down()
