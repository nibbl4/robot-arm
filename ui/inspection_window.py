"""Quality inspection window: the screen where the operator looks at a part and sees
the verdict.

Visual language: an industrial machine panel (`operator.hmi`, `hmi_qss` in
ui/formatting.py). The window is a shell (`ui/hmi_shell.py`): a bar on top
(machine state tile, cell identity, message area, camera lamp, alarm counters,
clock), the page area in the middle, an icon navigation bar below with the action
area at its right. The pages come from settings (`operator.hmi.pages`). On the
inspection page the camera is on the left (dark viewing area), the quality result
and hole table on the right, production counters below. Colour tells state only;
panels are separated by surface tone and a blue top line.

The window makes no decision: sentences, table rows, machine state, counters and
event rows are in `ui/inspection_view.py`, the verdict in `skills/quality.py`.
Here they are only shown. It does not see cv2; the frame arrives drawn in the
child process (`ui/inspection_process.py`).

The arm does not move during inspection; while one is running the button is locked
(a frame takes ~0.6 s, PROJECT.md §8). If the window is closed the child process is
shut down cleanly: no arm or camera connection stays open.

Fonts are loaded from `assets/fonts` and verified at startup (`ui/fonts.py`): if a
requested face is not found the window does not open, it does not fall back to a
system font silently.
"""

from __future__ import annotations

import time
from pathlib import Path
from typing import Any, Callable, Mapping, Optional

from PySide6.QtCore import Qt, QTimer
from PySide6.QtGui import QBrush, QColor, QGuiApplication, QKeySequence, QShortcut
from PySide6.QtWidgets import (
    QAbstractItemView,
    QComboBox,
    QFrame,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QPushButton,
    QSizePolicy,
    QStyledItemDelegate,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

from common import settings
from ui import fonts, formatting, inspection_view
from ui.event_page import EventPage
from ui.hmi_shell import (  # noqa: F401 — Indicator stays accessible from here too
    BottomNav,
    Indicator,
    Page,
    PageStack,
    TopBar,
    make_panel,
)
from ui.hmi_shell import set_tone as _set_tone
from ui.inspection_worker import InspectionWorker
from ui.teaching_page import TeachingPage
from ui.teaching_window import FrameView

_SCENARIO_LABELS = {
    "intact": "Good part",
    "screw_not_drilled": "Screw hole not drilled",
    "shift_0.5mm": "Hole shifted 0.5 mm",
    "shift_1mm": "Hole shifted 1 mm",
    "shift_2mm": "Hole shifted 2 mm",
    "shift_4mm": "Hole shifted 4 mm",
    "diameter_x1.10": "Hole 10% larger",
    "diameter_x1.25": "Hole 25% larger",
    "diameter_x1.50": "Hole 50% larger",
    "pin_missing": "Pin missing",
    "screw_filled": "Screw hole filled",
}

_COLUMNS = ("No", "Hole", "Type", "Error mm", "Dia. mm", "Result")
_NUMERIC_COLUMNS = (3, 4)  # right aligned: digits stay lined up in columns



class _BackgroundDelegate(QStyledItemDelegate):
    """Really paints the `BackgroundRole` background of a cell.

    When the style sheet has an `::item` rule, Qt ignores the model background of the
    cell (measured, 2026-11-23: the pixel of a defective cell was exactly the panel
    colour, `#212b37`, not the red tone `#442421` it should have been; the data was
    right, it just did not show). We draw the background ourselves here.
    """

    def paint(self, fill_color, option, idx) -> None:  # noqa: N802 — Qt name
        ground = idx.data(Qt.BackgroundRole)
        if ground is not None:
            fill_color.fillRect(option.rect, ground)
        super().paint(fill_color, option, idx)



class DefectList(QWidget):
    """Rows of defective holes: number badge + one sentence.

    The number of the badge is the same as the badge in the picture and the "No"
    column of the hole table. With no defect the list takes no space at all (the old
    fixed height defect panel stood empty and ate a quarter of the screen).
    """

    def __init__(self, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self._vertical = QVBoxLayout(self)
        self._vertical.setContentsMargins(0, 0, 0, 0)
        self._vertical.setSpacing(0)
        self._sentences: list[str] = []
        self.hide()

    def populate(self, lines: list[tuple[int, str]]) -> None:
        while self._vertical.count():
            item = self._vertical.takeAt(0)
            if item.widget() is not None:
                item.widget().deleteLater()
        self._sentences = [sentence for _, sentence in lines]
        for number, sentence in lines:
            row = QFrame()
            row.setObjectName("defectRow")
            h = QHBoxLayout(row)
            h.setContentsMargins(12, 7, 12, 7)
            h.setSpacing(10)
            badge = QLabel(str(number))
            badge.setObjectName("numberBadge")
            badge.setProperty("mono", True)
            badge.setAlignment(Qt.AlignCenter)
            badge.setFixedSize(22, 22)
            text = QLabel(sentence)
            text.setWordWrap(True)
            h.addWidget(badge, 0, Qt.AlignTop)
            h.addWidget(text, 1)
            self._vertical.addWidget(row)
        self.setVisible(bool(lines))

    def count(self) -> int:
        return len(self._sentences)

    def text(self, order: int) -> str:
        return self._sentences[order]



class InspectionWindow(QWidget):
    def __init__(
        self,
        robot_cfg: Mapping[str, Any],
        cell_cfg: Mapping[str, Any],
        vision_cfg: Mapping[str, Any],
        worker: Optional[InspectionWorker] = None,
        parent: Optional[QWidget] = None,
        worker_factory: Optional[Callable[[Optional[str]], Any]] = None,
    ) -> None:
        super().__init__(parent)
        inspection_cfg = settings.get(cell_cfg, "operator.inspection")
        qt_cfg = settings.get(cell_cfg, "operator.qt")
        hmi_cfg = settings.get(cell_cfg, "operator.hmi")
        # If the fonts cannot be loaded it fails here (FontNotLoaded): the window
        # does not open at all, rather than opening with the wrong font.
        fonts.load(hmi_cfg)

        self._hmi_cfg = hmi_cfg
        self.setWindowTitle(str(settings.get(inspection_cfg, "window_name")))
        width, height = (int(x) for x in settings.get(inspection_cfg, "startup_size_px"))
        self.resize(width, height)
        self.setObjectName("hmi")
        self.setAttribute(Qt.WA_StyledBackground, True)

        self._counter = inspection_view.InspectionCounter()
        self._ready = False
        self._busy = False

        theme = formatting.select_theme(str(settings.get(qt_cfg, "theme")), _system_is_dark())
        self._r = formatting.hmi_palette(hmi_cfg, theme)
        self.setStyleSheet(formatting.hmi_qss(hmi_cfg, theme))

        dimension = lambda name: int(settings.get(hmi_cfg, f"dimensions.{name}"))  # noqa: E731
        self._spacing = dimension("spacing_px")
        self._row_px = dimension("table_row_px")
        self._mono_font = fonts.font(hmi_cfg, "mono", "title", 500)
        self._touch_px = int(settings.get(qt_cfg, "touch_target_px"))

        # --- top bar ----------------------------------------------------
        self._top_bar = TopBar(
            hmi_cfg,
            str(settings.get(inspection_cfg, "cell_name")),
            str(settings.get(inspection_cfg, "mode_name")),
        )
        self._status_area = self._top_bar.status_area
        self._machine_word = self._top_bar.machine_word
        self._machine_detail = self._top_bar.machine_detail
        self._message_box = self._top_bar.message_box
        self._state = self._top_bar.message_text  # text of the message area
        self._camera_lamp = self._top_bar.camera_lamp
        self._clock_label = self._top_bar.clock_label
        self._date_label = self._top_bar.date_label

        # --- parts ------------------------------------------------------
        self._frame_view = FrameView(settings.get(cell_cfg, "operator.teaching.colors"))
        self._frame_view.setAccessibleName("Camera frame with each hole marked by its verdict")
        self._frame_view.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

        self._verdict = QLabel("—")
        self._verdict.setObjectName("verdictBadge")
        self._verdict.setAccessibleName("Part verdict")
        self._verdict.setAlignment(Qt.AlignCenter)
        self._verdict.setMinimumWidth(108)
        self._verdict.setProperty("tone", "idle")
        self._description = QLabel()
        self._description.setObjectName("description")
        self._description.setWordWrap(True)
        self._description.setAccessibleName("Verdict explanation")

        self._table = self._build_table()
        self._defects = DefectList()
        self._defects.setAccessibleName("Defective holes")
        self._metric_values: list[QLabel] = []
        self._metric_labels: list[QLabel] = []

        self._scenario = QComboBox()
        self._scenario.setObjectName("simSelector")
        self._scenario.setAccessibleName("Simulated part")
        self._scenario.setToolTip("Simulation only: which part appears in front of the camera")
        self._scenario.setFixedHeight(self._touch_px)
        self._scenario_label = QLabel("Simulated part")
        self._scenario_label.setObjectName("simLabel")
        self._scenario.hide()
        self._scenario_label.hide()

        # Part recipe to inspect against (config/parts). In simulation the plate on
        # the table is independent of it (`cell.part`): the recipe is "what we are
        # looking for", the plate "what is in front of us".
        self._recipe_label = QLabel("Part recipe")
        self._recipe_label.setObjectName("simLabel")
        self._recipe_picker = QComboBox()
        self._recipe_picker.setObjectName("simSelector")
        self._recipe_picker.setAccessibleName("Part recipe to inspect")
        self._recipe_picker.setToolTip("Part recipe used for inspection (config/parts)")
        self._recipe_picker.setFixedHeight(self._touch_px)
        self._recipe_picker.setMinimumWidth(190)
        self._recipe_path = str(settings.get(cell_cfg, "cell.part.definition_file"))
        self._active_recipe = self._recipe_path
        self._requested_recipe = self._recipe_path
        self._recipe_pending = False
        self._populate_recipes()
        self._recipe_picker.activated.connect(self._recipe_selected)

        self._mode_inspection = str(settings.get(inspection_cfg, "mode_name"))
        self._mode_teaching = str(settings.get(inspection_cfg, "teaching_mode_name"))
        self._owner = "inspection"  # which page holds the arm and camera right now
        self._teaching: Optional[TeachingPage] = None

        self._inspect_button = QPushButton("Inspect")
        self._inspect_button.setObjectName("primaryKey")
        self._inspect_button.setAccessibleName("Inspect the part")
        self._inspect_button.setToolTip("Look at the part and show the verdict (Enter)")
        self._inspect_button.setEnabled(False)
        self._inspect_button.setFixedHeight(dimension("button_px"))
        self._inspect_button.setMinimumWidth(180)
        self._inspect_button.clicked.connect(self._inspect_requested)

        self._reset_button = QPushButton("Reset counters")
        self._reset_button.setObjectName("key")
        self._reset_button.setAccessibleName("Reset session counters")
        self._reset_button.setFixedHeight(dimension("button_px"))
        self._reset_button.clicked.connect(self._reset_counters)

        self._counter_values: list[tuple[QLabel, QLabel]] = []
        self._counter_label = QLabel()  # plain text summary for accessibility and tests
        self._counter_label.hide()
        self._counter_label.setAccessibleName("Session counters")

        # --- pages and navigation --------------------------------------
        page_names = [str(a) for a in settings.get(hmi_cfg, "pages")]
        if "inspection" not in page_names:
            raise ValueError(
                "operator.hmi.pages does not include 'inspection', the main page of this window"
            )
        builders = {
            "inspection": lambda: self._build_inspection_page(inspection_cfg),
            "teaching": lambda: self._make_teaching(robot_cfg, cell_cfg, vision_cfg),
            "events": lambda: EventPage(
                hmi_cfg, self._r, int(settings.get(inspection_cfg, "max_event_count"))
            ),
        }
        unknown = [a for a in page_names if a not in builders]
        if unknown:
            raise ValueError(f"unknown page(s): {unknown}; known: {sorted(builders)}")

        self._stack = PageStack()
        self._nav = BottomNav(hmi_cfg)
        for name in page_names:
            page = builders[name]()
            self._stack.add(page)
            self._nav.add_page(page, self._r["text_secondary"], self._r["selected_text"], 24)
        self._events: Optional[EventPage] = (
            self._stack.page("events") if "events" in page_names else None  # type: ignore[assignment]
        )
        self._nav.page_chosen.connect(self._page_requested)
        if self._events is not None:
            self._top_bar.alarm_requested.connect(lambda: self._open_page("events"))
        for counter, color in (
            (self._top_bar.alarm_bad, self._r["bad_text"]),
            (self._top_bar.alarm_caution, self._r["caution_text"]),
            (self._top_bar.alarm_info, self._r["accent_text"]),
        ):
            counter.paint_icon(color, 18)

        # --- layout -----------------------------------------------------
        root = QVBoxLayout(self)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(0)
        root.addWidget(self._top_bar)
        root.addWidget(self._stack, 1)
        root.addWidget(self._nav)

        # Order: Reset → Inspect (Tab); the defect list and table take no focus.
        self.setTabOrder(self._scenario, self._reset_button)
        self.setTabOrder(self._reset_button, self._inspect_button)
        for button in ("Return", "Enter"):
            QShortcut(QKeySequence(button), self, activated=self._inspect_requested)

        self._clock_timer = QTimer(self)
        self._clock_timer.timeout.connect(self._refresh_clock)
        self._clock_timer.start(1000)
        self._refresh_clock()

        self._open_page("inspection")
        self._connecting()

        self._worker_factory = worker_factory or (
            lambda path: InspectionWorker(robot_cfg, cell_cfg, vision_cfg, self, recipe_path=path)
        )
        self._worker: Optional[Any] = None
        self._build_worker(self._recipe_path, worker)
        self._refresh_lock()

    # --- setup ------------------------------------------------------------

    def _make_teaching(self, robot_cfg, cell_cfg, vision_cfg) -> TeachingPage:
        page = TeachingPage(robot_cfg, cell_cfg, vision_cfg)
        page.busy_changed.connect(self._teaching_busy)
        page.recipe_saved.connect(self._teaching_saved)
        self._teaching = page
        return page

    def _build_worker(self, recipe_path: str, ready_worker: Optional[Any] = None) -> None:
        """Builds and starts the inspection worker (arm + camera connection)."""
        worker = ready_worker or self._worker_factory(recipe_path)
        worker.ready.connect(self._became_ready)
        worker.result.connect(self._result_arrived)
        worker.failed.connect(self._error_arrived)
        worker.recipe_changed.connect(self._recipe_change_arrived)
        self._worker = worker
        self._active_recipe = recipe_path
        worker.start()

    def _release_inspection(self) -> None:
        """Releases the arm and camera connection (the worker shuts down cleanly)."""
        worker = self._worker
        if worker is None:
            return
        self._worker = None
        for signal, slot in (
            (worker.ready, self._became_ready),
            (worker.result, self._result_arrived),
            (worker.failed, self._error_arrived),
            (worker.recipe_changed, self._recipe_change_arrived),
        ):
            try:
                signal.disconnect(slot)
            except (RuntimeError, TypeError):
                pass
        worker.shut_down()
        self._ready = False
        self._busy = False
        self._recipe_pending = False

    def _label(self, text: str = "", obj: str = "", mono: bool = False) -> QLabel:
        e = QLabel(text)
        if obj:
            e.setObjectName(obj)
        if mono:
            e.setProperty("mono", True)
        return e

    def _open_page(self, key: str) -> None:
        self._stack.select(key)
        self._nav.select(key)

    # --- tabs and ownership of the connection -------------------------------
    #
    # The arm and camera belong to one page: inspection or teaching. When the
    # owner changes, the old one releases the connection (a real cell has one
    # camera and one arm) and the new one opens it. The events tab uses no
    # connection and can always be opened. While the owner is working (inspecting
    # or measuring) the other tab is locked.

    def _page_requested(self, key: str) -> None:
        if key in ("inspection", "teaching") and key != self._owner:
            if self._is_busy() or (key == "teaching" and self._teaching is None):
                return
            self._change_owner(key)
        self._open_page(key)

    def _is_busy(self) -> bool:
        return self._busy or (self._teaching is not None and self._teaching.is_busy())

    def _refresh_lock(self) -> None:
        busy = self._is_busy()
        keys_list = self._nav.keys_list()
        for key in ("inspection", "teaching"):
            if key in keys_list:
                self._nav.button(key).setEnabled(not (busy and key != self._owner))

    def _change_owner(self, target: str) -> None:
        if target == "teaching":
            self._release_inspection()
            self._owner = "teaching"
            self._teaching.open_page()
            self._top_bar.mode_label.setText(self._mode_teaching)
            self._show_machine(inspection_view.machine_status("teaching"))
            self._show_message(
                "Part teaching: this tab is using the arm and camera. The connection is set up "
                "again when you return to inspection."
            )
            self._camera_lamp.set_color(self._r["lamp_off"])
            self._refresh_button()
        else:
            self._teaching.shut_down()
            self._owner = "inspection"
            self._top_bar.mode_label.setText(self._mode_inspection)
            self._connecting()
            # So that the result of the previous part is not misread on a new connection.
            self._populate_table([])
            self._defects.populate([])
            self._quality_meta.setText("")
            self._refresh_layout()
            self._build_worker(self._recipe_path)
        self._refresh_lock()

    def _teaching_busy(self, busy: bool) -> None:
        self._show_machine(
            inspection_view.machine_status("teaching_measuring" if busy else "teaching")
        )
        self._refresh_lock()

    def _teaching_saved(self, path) -> None:
        """A new recipe was written: add it to the list and select it for inspection."""
        path = Path(path)
        self._recipe_path = f"{path.parent.name}/{path.name}"
        self._populate_recipes()
        self._log_event(inspection_view.saved_event(path.stem))

    # --- recipe selection ---------------------------------------------------

    def _populate_recipes(self) -> None:
        options = inspection_view.recipe_list(settings.CONFIG_ROOT / "parts")
        if self._recipe_path not in [y for _, y in options]:
            options.append((Path(self._recipe_path).stem, self._recipe_path))
        self._recipe_picker.blockSignals(True)
        self._recipe_picker.clear()
        for name, path in options:
            self._recipe_picker.addItem(name, path)
        self._recipe_picker.setCurrentIndex(self._recipe_picker.findData(self._recipe_path))
        self._recipe_picker.blockSignals(False)

    def _recipe_selected(self, order: int) -> None:
        path = self._recipe_picker.itemData(order)
        if self._worker is None or not self._ready or self._busy or path == self._active_recipe:
            self._recipe_picker.setCurrentIndex(self._recipe_picker.findData(self._active_recipe))
            return
        self._requested_recipe = path
        self._recipe_pending = True
        self._busy = True
        self._show_message("Switching part recipe…")
        self._refresh_button()
        self._worker.change_recipe(path)

    def _recipe_change_arrived(self, name: str, hole_quantity: int) -> None:
        self._busy = False
        self._recipe_pending = False
        self._active_recipe = self._recipe_path = self._requested_recipe
        self._show_message(
            f"Inspection recipe: {name} ({hole_quantity} holes). Place the part and press Inspect."
        )
        self._log_event(inspection_view.recipe_event(name, hole_quantity))
        self._refresh_button()

    def _build_inspection_page(self, inspection_cfg) -> Page:
        page = Page(
            "inspection", "Inspection", "inspection", (self._reset_button, self._inspect_button)
        )
        vertical = QVBoxLayout(page)
        vertical.setContentsMargins(0, 0, 0, 0)
        vertical.setSpacing(0)
        vertical.addWidget(self._build_content(inspection_cfg), 1)
        vertical.addWidget(self._build_side_panel())
        return page

    def _panel(self, title_text: str, camera: bool = False):
        """(frame, body layout, meta label): a section with a title bar."""
        return make_panel(self._hmi_cfg, title_text, camera)

    def _metric_block(self, label: str, unit: str) -> QVBoxLayout:
        """Label on top, below it a large blue mono value and a small unit."""
        e = self._label(label, "metricLabel")
        d = self._label("—", "largeValue", mono=True)
        b = self._label(unit, "unit")
        row = QHBoxLayout()
        row.setSpacing(6)
        row.addWidget(d, 0, Qt.AlignBottom)
        row.addWidget(b, 0, Qt.AlignBottom)
        row.addStretch(1)
        box = QVBoxLayout()
        box.setSpacing(0)
        box.addWidget(e)
        box.addLayout(row)
        self._metric_labels.append(e)
        self._metric_values.append(d)
        return box

    def _build_content(self, inspection_cfg) -> QWidget:
        box = QWidget()
        h = QHBoxLayout(box)
        h.setContentsMargins(self._spacing, self._spacing, self._spacing, self._spacing)
        h.setSpacing(self._spacing)

        camera, key_value, self._camera_meta = self._panel("Camera 1", camera=True)
        self._camera_meta.setText("arm still")
        key_value.addWidget(self._frame_view, 1)
        h.addWidget(camera, 1)

        right_side = QVBoxLayout()
        right_side.setSpacing(self._spacing)

        # Quality result: a small badge + one sentence, two large measurement values
        # below; numbered rows at the bottom if there are defects. The large state
        # word is already in the bar and is not repeated here.
        quality, quality_value, self._quality_meta = self._panel("Quality result")
        upper = QHBoxLayout()
        upper.setContentsMargins(12, 10, 12, 6)
        upper.setSpacing(12)
        upper.addWidget(self._verdict, 0, Qt.AlignTop)
        upper.addWidget(self._description, 1, Qt.AlignTop)
        quality_value.addLayout(upper)
        dimensions = QHBoxLayout()
        dimensions.setContentsMargins(12, 2, 12, 10)
        dimensions.setSpacing(28)
        dimensions.addLayout(self._metric_block("Largest error", "mm"))
        dimensions.addLayout(self._metric_block("Defective holes", "pcs"))
        dimensions.addStretch(1)
        quality_value.addLayout(dimensions)
        quality_value.addWidget(self._defects)
        # It does not grow beyond its content: the height freed when the defect list
        # is hidden has to go to the table panel. Without this line the panel stayed
        # at its size for a defective part (measured: 121 px instead of 92 px) and
        # the description label swelled.
        quality.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Maximum)
        right_side.addWidget(quality)

        # Holes: all the remaining height. The defect panel does not stand apart; it
        # was moved inside the quality panel so that it does not stay empty and take
        # space.
        hole, hole_value, self._hole_meta = self._panel("Holes")
        self._table_empty = QLabel(
            "No inspection yet.\nPlace the part in front of the camera and press Inspect; the "
            "holes are listed here."
        )
        self._table_empty.setObjectName("description")
        self._table_empty.setAlignment(Qt.AlignCenter)
        self._table_empty.setWordWrap(True)
        hole_value.addWidget(self._table_empty, 1)
        hole_value.addWidget(self._table, 1)
        self._table.hide()
        right_side.addWidget(hole, 1)

        right_box = QWidget()
        right_box.setLayout(right_side)
        right_box.setFixedWidth(int(settings.get(inspection_cfg, "right_column_px")))
        h.addWidget(right_box)
        return box


    def _build_side_panel(self) -> QFrame:
        """Strip at the bottom of the page: production counters (cells separated by thin
        lines) and, in simulation only, the part selector. The keys are not here but in
        the action area of the bottom navigation.
        """
        strip_area = QFrame()
        strip_area.setObjectName("counterStrip")
        self._side_panel = strip_area
        self._side_panel_narrow_px = 40
        self._side_panel_wide_px = self._touch_px + 10
        # The recipe selector is always visible: the strip is always selector height.
        strip_area.setFixedHeight(self._side_panel_wide_px)
        sh = QHBoxLayout(strip_area)
        sh.setContentsMargins(16, 0, 12, 0)
        sh.setSpacing(0)
        fields = self._counter.fields()
        for order, (label, _, _) in enumerate(fields):
            cell = QHBoxLayout()
            cell.setSpacing(8)
            e = self._label(label, "counterLabel")
            # Only numbers are mono (so digits stay lined up); "most common defect" is
            # a word, and in mono it looks spaced out and technical.
            d = self._label("", "counterValue", mono=order < 4)
            cell.addWidget(e)
            cell.addWidget(d)
            sh.addLayout(cell)
            if order < len(fields) - 1:
                sh.addSpacing(18)
                separator = QFrame()
                separator.setObjectName("separator")
                separator.setFixedSize(1, 16)
                sh.addWidget(separator)
                sh.addSpacing(18)
            self._counter_values.append((e, d))
        sh.addStretch(1)
        sh.addWidget(self._recipe_label)
        sh.addSpacing(10)
        sh.addWidget(self._recipe_picker)
        sh.addSpacing(18)

        self._sim_rail = QWidget()
        sr = QHBoxLayout(self._sim_rail)
        sr.setContentsMargins(0, 0, 0, 0)
        sr.setSpacing(10)
        sr.addWidget(self._scenario_label)
        sr.addWidget(self._scenario)
        self._sim_rail.hide()
        sh.addWidget(self._sim_rail)
        return strip_area

    def _build_table(self) -> QTableWidget:
        t = QTableWidget(0, len(_COLUMNS))
        t.setObjectName("holeTable")
        t.setItemDelegate(_BackgroundDelegate(t))
        t.setAccessibleName("Hole table")
        # Header alignment matches the cells: numeric columns are right aligned.
        for j, name in enumerate(_COLUMNS):
            item = QTableWidgetItem(name)
            right_side = j in _NUMERIC_COLUMNS
            item.setTextAlignment((Qt.AlignRight if right_side else Qt.AlignLeft) | Qt.AlignVCenter)
            t.setHorizontalHeaderItem(j, item)
        t.verticalHeader().setVisible(False)
        t.verticalHeader().setDefaultSectionSize(self._row_px)
        t.setShowGrid(False)
        t.setEditTriggers(QAbstractItemView.NoEditTriggers)
        t.setSelectionMode(QAbstractItemView.NoSelection)
        t.setFocusPolicy(Qt.NoFocus)
        title_text = t.horizontalHeader()
        title_text.setHighlightSections(False)
        title_text.setSectionsClickable(False)
        title_text.setSectionResizeMode(QHeaderView.Fixed)
        for i, g in enumerate((38, 106, 62, 80, 70)):
            t.setColumnWidth(i, g)
        title_text.setSectionResizeMode(len(_COLUMNS) - 1, QHeaderView.Stretch)
        t.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        return t

    # --- stages -----------------------------------------------------------

    def _show_machine(self, state: inspection_view.MachineStatus) -> None:
        self._machine_word.setText(state.word)
        self._machine_detail.setText(state.lower)
        _set_tone(self._status_area, state.tone)

    def _show_message(self, text: str, tone: str = "") -> None:
        self._state.setText(text)
        _set_tone(self._message_box, tone)

    def _log_event(self, row: inspection_view.EventRow) -> None:
        if self._events is None:
            return
        self._events.add(row)
        self._top_bar.show_alarm(*self._events.numbers())

    def _connecting(self) -> None:
        self._show_machine(inspection_view.machine_status("connecting"))
        self._show_message("Connecting camera and arm…")
        self._camera_lamp.set_color(self._r["lamp_off"])
        self._show_verdict(inspection_view.pending())
        self._show_metrics(None)
        self._show_counters()
        self._top_bar.show_alarm(0, 0, 0)

    # --- coming from the worker -------------------------------------------

    def _became_ready(self, setup_s: float, scenarios) -> None:
        self._ready = True
        self._show_machine(inspection_view.machine_status("ready"))
        self._show_message(
            f"Ready; connecting took {inspection_view.count(setup_s, 1)} s. Place the part in "
            "front of the camera and press "
            "Inspect."
        )
        self._camera_lamp.set_color(self._r["good"])
        self._log_event(inspection_view.connection_event(setup_s))
        if scenarios:
            for name in scenarios:
                self._scenario.addItem(_SCENARIO_LABELS.get(name, name), name)
            self._sim_rail.show()
            self._scenario.show()
            self._scenario_label.show()
            self._side_panel.setFixedHeight(self._side_panel_wide_px)
        self._refresh_button()

    def _result_arrived(self, packet) -> None:
        self._busy = False
        self._counter.add(packet)
        self._frame_view.display(packet.annotated_frame_bgr)
        self._show_machine(inspection_view.machine_status("result", packet))
        self._show_verdict(inspection_view.verdict_view(packet))
        self._show_metrics(packet)
        self._populate_table(inspection_view.hole_rows(packet))
        self._defects.populate(inspection_view.defect_rows(packet))
        self._quality_meta.setText(f"inspection {inspection_view.count(packet.duration_s, 1)} s")
        self._show_counters()
        self._show_message("Result ready. Place the next part and press Inspect.")
        self._log_event(inspection_view.event_row(packet))
        # The defect list appeared or hid and the table filled: recompute the
        # layout now, then adjust the rows to the new height. Without this the
        # quality panel froze at its size for a defective part (measured: hint
        # 92 px, actual 129 px) and rows were computed for the old area.
        self._refresh_layout()
        self._adjust_row_height()
        self._refresh_button()

    def _error_arrived(self, message: str) -> None:
        self._busy = False
        if self._recipe_pending:  # broken recipe: the old one stays, the selector goes back
            self._recipe_pending = False
            self._recipe_picker.setCurrentIndex(self._recipe_picker.findData(self._active_recipe))
        self._show_machine(inspection_view.machine_status("error"))
        self._show_message(f"Error: {message}", "bad")
        self._camera_lamp.set_color(self._r["bad"])
        self._log_event(inspection_view.error_event(message))
        self._refresh_button()

    # --- coming from the operator -----------------------------------------

    def _inspect_requested(self) -> None:
        # The Enter shortcut is window wide: with another page open, inspection does not
        # start.
        if self._stack.current_key() != "inspection":
            return
        if not self._ready or self._busy:
            return
        self._busy = True
        self._show_machine(inspection_view.machine_status("inspecting"))
        self._show_message("Inspecting…")
        self._refresh_button()
        self._worker.inspect(self._scenario.currentData() if self._scenario.count() else None)

    def _reset_counters(self) -> None:
        self._counter.reset()
        self._show_counters()

    # --- display ----------------------------------------------------------

    def _show_verdict(self, view) -> None:
        self._verdict.setText(view.title_text)
        self._description.setText(view.description_text)
        _set_tone(self._verdict, inspection_view.TONE[view.color])

    def _show_metrics(self, packet) -> None:
        for (label, value, _), e, d in zip(
            inspection_view.dimensions(packet), self._metric_labels, self._metric_values
        ):
            e.setText(label)
            d.setText(value)

    def _show_counters(self) -> None:
        for (_, value), (_, text, tone) in zip(self._counter_values, self._counter.fields()):
            value.setText(text)
            _set_tone(value, tone)
        self._counter_label.setText("\n".join(self._counter.lines()))

    def _refresh_layout(self) -> None:
        """Refreshes the layout of every layer from the defect list up to the window.

        Calling `activate()` on the root layout alone is not enough: layouts of nested
        widgets run separately, and the height freed by the hidden defect list left the
        quality panel swollen until it saw it (measured: root `activate()` 129 px, the
        panel's own `activate()` 84 px).
        """
        w = self._defects.parentWidget()
        while w is not None:
            if w.layout() is not None:
                w.layout().invalidate()
                w.layout().activate()
            w = w.parentWidget()

    def _adjust_row_height(self) -> None:
        """Rows fill the remaining height: floor `table_row_px`, ceiling
        `max_table_row_px`. At a fixed 32 px the table of a six hole part left half the
        panel empty; with many holes the rows stay at the floor and the table scrolls.
        """
        n = self._table.rowCount()
        if n == 0:
            return
        maximum_value = int(settings.get(self._hmi_cfg, "dimensions.max_table_row_px"))
        height = self._table.viewport().height()
        h = max(self._row_px, min(height // n, maximum_value))
        self._table.verticalHeader().setDefaultSectionSize(h)
        for i in range(n):
            self._table.setRowHeight(i, h)

    def resizeEvent(self, event) -> None:  # noqa: N802 — Qt name
        super().resizeEvent(event)
        self._adjust_row_height()

    def _populate_table(self, lines) -> None:
        r = self._r
        self._table_empty.setVisible(not lines)
        self._table.setVisible(bool(lines))
        self._table.setRowCount(len(lines))
        self._hole_meta.setText(f"{len(lines)} holes")
        for i, s in enumerate(lines):
            cells = (
                (str(s.number), Qt.AlignLeft, True, "number"),
                (s.name, Qt.AlignLeft, True, None),
                (s.kind, Qt.AlignLeft, False, None),
                (s.deviation, Qt.AlignRight, True, "deviation"),
                (s.diameter, Qt.AlignRight, True, "diameter"),
                (s.result, Qt.AlignLeft, False, "result"),
            )
            for j, (text, alignment, mono, role) in enumerate(cells):
                item = QTableWidgetItem(text)
                item.setTextAlignment(alignment | Qt.AlignVCenter)
                if mono:
                    item.setFont(self._mono_font)
                color = r["text"] if role is None else r["text_secondary"]
                if role == "result" and s.tone != "good":
                    color = r[f"{s.tone}_text"]
                    item.setBackground(QBrush(QColor(r[f"{s.tone}_ground"])))
                    item.setFont(fonts.font(self._hmi_cfg, "sans", "title", 600))
                elif role == s.accent and role is not None:
                    color = r["bad_text"]
                    item.setBackground(QBrush(QColor(r["bad_ground"])))
                item.setForeground(QBrush(QColor(color)))
                self._table.setItem(i, j, item)
        self._adjust_row_height()

    def _refresh_button(self) -> None:
        self._inspect_button.setEnabled(self._ready and not self._busy)
        self._recipe_picker.setEnabled(self._ready and not self._busy)
        self._refresh_lock()

    def _refresh_clock(self) -> None:
        self._clock_label.setText(time.strftime("%H:%M:%S"))
        self._date_label.setText(time.strftime("%Y-%m-%d"))

    def closeEvent(self, event) -> None:  # noqa: N802 — Qt name
        """On close the child process is shut down cleanly (no arm/camera connection stays open)."""
        self._clock_timer.stop()
        if self._teaching is not None:
            self._teaching.shut_down()
        if self._worker is not None and self._worker.isRunning():
            self._worker.shut_down()
            self._worker.wait(3000)
        super().closeEvent(event)


def _system_is_dark() -> Optional[bool]:
    """The system preference; None if it cannot be asked (`select_theme` falls back)."""
    application = QGuiApplication.instance()
    if application is None:
        return None
    from PySide6.QtCore import Qt as _Qt

    scheme = application.styleHints().colorScheme()
    if scheme == _Qt.ColorScheme.Dark:
        return True
    if scheme == _Qt.ColorScheme.Light:
        return False
    return None
