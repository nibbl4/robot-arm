"""Teaching window: where the operator never touches a terminal.

PROJECT.md §2 item 8: an operator who does not program must be able to introduce a
new part to the system in 10 minutes. What was measured is written in §10: someone
who knows how to type a command line with 12 flags can introduce it. This file
closes that gap.

The four items of the phase 17 scope map one to one onto the pages of the screen:

    1. entering the recipe on screen           -> declaration page
    2. confirming the measured hole positions  -> confirmation page
    3. writing it under config/parts/          -> save button
    4. opening it with one key from the panel  -> app/teach_ui.py (step 4)

Phase 18 PR 4 added the fourth page: preview. The operator sees what the camera
sees before starting the measurement, and when the measurement fails the last
frame stays there. It closed the gap described in `ui/form.py`: if 12 is typed
instead of 0.12 for the plate size, the detector says "plate not found" and the
operator is never told why.

Qt is only under `ui/`. The same rule app/panel.py sets for cv2: the skill layer
knows nothing about presentation. The logic that decides stays pure in
`ui/form.py` and its tests run without opening a window.

cv2 does not come in here, and still did not after the camera image was added.
This file had said since 2026-09-09 that if a camera image were added, its place
would be a separate decision. That decision was made on 2026-09-23:

  - The image sits on a separate page. The confirmation page still draws not the
    photograph but the measured geometry, because what the operator confirms is
    not a photo but the numbers that will be written into the recipe, and
    perspective distortion must not come between. The two pages look at two
    different questions: preview "what does the camera see", confirmation "what
    will be written".
  - Detections are drawn onto the frame in the child process
    (ui/measurement_process.py), where cv2 already is. A ready pixel array arrives
    here and `FrameView` only scales and centres it. The "cv2 in one file" boundary
    was not broken, and there is a test for it.
  - No live stream, a single frame on request. In simulation a 640x480 frame takes
    565 ms (§8, measured), and streaming would require lowering the working
    camera's resolution, which changes the detector input and means rerunning all
    the tables of §3.
"""

from __future__ import annotations

import logging
import time
from pathlib import Path
from typing import Any, Mapping, Optional

from PySide6.QtCore import Qt, Signal
from PySide6.QtGui import (
    QColor,
    QFontMetrics,
    QImage,
    QPainter,
    QPen,
    QPixmap,
)
from PySide6.QtWidgets import (
    QAbstractItemView,
    QCheckBox,
    QComboBox,
    QFormLayout,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QProgressBar,
    QPushButton,
    QStackedWidget,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

from common import log, settings
from skills import teaching as core
from ui import form, placement
from ui.worker import MeasurementWorker
from vision import teaching as teaching_logic

_logger = logging.getLogger("ui.teaching")

PAGE_DECLARATION = 0
PAGE_MEASUREMENT = 1
PAGE_APPROVAL = 2
# Preview page (phase 18 PR 4). Not a panel embedded in the declaration page: that
# page is already full with three groups and nine fields, and a 640x480 frame would
# either shrink beyond inspection or grow the window. The real reason is the second:
# the failure frame is shown on this page too, and an image sitting next to editable
# fields could not tell the operator whether it belongs to the current declaration
# or the previous one.
PAGE_PREVIEW = 3

# Reason texts shown on screen. The reason constants are the contract of the skill
# layer (REASON_* in vision/teaching.py); turning them into sentences is the job of
# presentation, the same rule as "question text is not produced here" in
# skills/gate.py.
_REASON_TEXTS = {
    "no_plate": "The plate was not seen. Put the part flat under the camera.",
    "no_holes": "No holes found. Check the lighting and the part.",
    "yaw_out_of_range": "The part lies outside the declared feed direction.",
    "too_few_rounds": "Not enough holes could be measured.",
    "spread_too_large": (
        "The measurements are inconsistent (large spread). The part may be vibrating or sliding."
    ),
    # Not a fault but a decision of the operator. The text has to say so, and its most
    # important part is the last sentence: since the connection lives, trying again is
    # cheap.
    "stopped_by_operator": (
        "Measurement stopped. The arm is still and the connection stays open; you can correct "
        "the entries and measure again right away."
    ),
}


def make_pixmap(frame_bgr) -> QPixmap:
    """BGR ndarray -> QPixmap, without cv2, closing three traps.

    1. The channel order is not converted. The frame colour is BGR (driver/camera.py)
       and Qt's `Format_BGR888` reads it directly. A reverse slice with numpy
       (`[:, :, ::-1]`) produces a view with negative stride, and giving Qt a non
       contiguous buffer means a garbage image or a crash; fixing it with
       `ascontiguousarray` is a 0.9 MB copy per frame. Choosing the right format makes
       both unnecessary, and `ui/` does not even import numpy.

    2. `bytesPerLine` is given explicitly. Otherwise Qt assumes 32 bit alignment per
       line; since 640*3 = 1920 happens to divide by 4, it works at width 640 and
       skews the image at 641. Code resting on coincidence breaks silently.

    3. `QImage` does not copy the buffer. Once `frame_bgr` is garbage collected, Qt
       reads freed memory and the corruption only shows at a later repaint, so the bug
       appears far from its cause. `QPixmap.fromImage` copies and removes the
       dependency entirely.
    """
    height, width = frame_bgr.shape[:2]
    image = QImage(
        frame_bgr.data, width, height, 3 * width, QImage.Format_BGR888
    )
    return QPixmap.fromImage(image)


class FrameView(QWidget):
    """Shows the frame the camera sees without distorting its aspect ratio.

    The frame arrives already drawn on: plate outline and hole candidates were
    processed with cv2 in the measurement process (ui/measurement_process.py). Here it
    is only scaled and centred; `ui/` does not know cv2 and should not.
    """

    def __init__(self, colors: Mapping[str, str], parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self._background = QColor(str(settings.get(colors, "background")))
        self._pixmap: Optional[QPixmap] = None
        # The minimum is kept small and the area grows with the stretch factor. A large
        # minimum pushed the diagnostics line below down and clipped it; found by looking at
        # the generated screenshot, not by reading code.
        self.setMinimumSize(320, 240)

    def display(self, frame_bgr) -> None:
        self._pixmap = None if frame_bgr is None else make_pixmap(frame_bgr)
        self.update()

    def has_frame(self) -> bool:
        return self._pixmap is not None

    def paintEvent(self, event) -> None:  # noqa: N802 — Qt name
        fill_color = QPainter(self)
        fill_color.fillRect(self.rect(), self._background)
        if self._pixmap is None:
            return
        # The aspect ratio is kept: a stretched frame would spoil the operator's
        # judgement of the framing, the plate would look skewed.
        scaled_image = self._pixmap.scaled(
            self.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation
        )
        fill_color.drawPixmap(
            (self.width() - scaled_image.width()) // 2,
            (self.height() - scaled_image.height()) // 2,
            scaled_image,
        )


class PlateDrawing(QWidget):
    """Scaled drawing of the measured hole positions: the visual half of confirmation.

    The table has the numbers; here is their position relative to each other. The
    operator answers "six holes, two rows of three?" from here, not from the table. A
    wrongly matched or ghost hole stands out here and not in the table.

    The symmetry warning is now visible (phase 18 PR 5). Since 2026-09-09 it had been
    text only, and text describes the ambiguity without showing it. With the pattern
    rotated 180° drawn dashed, the operator sees at a glance that the two sets sit on
    top of each other, and the shadow uses the very numbers the warning was decided on
    (`vision/teaching.reflected_points`).

    Selection by clicking: with 20 holes the operator looks at the pattern, not the
    table, and "the pins in those two corners" can only be pointed at here.
    """

    # Maximum distance for a click to count for a hole, as a multiple of the hole
    # radius. Without a limit, clicking an empty corner would select a far hole; too
    # narrow, and on small holes the operator would have to try several times.
    _HIT_FACTOR = 2.0
    _MIN_HIT_PX = 12.0
    _MARGIN_PX = 24.0

    # The symmetry shadow is drawn as a halo, larger than the circle of the hole.
    #
    # Drawn at the same radius it was invisible (found by looking at the generated
    # screenshot). The cause is the warning itself: if the pattern is fully
    # symmetric, the reflections fall exactly on the measured holes and the solid
    # circle covers the dashed one. So what was meant to be shown, the two sets
    # coinciding, was exactly what made it invisible. The halo shows the
    # coincidence instead of covering it.
    _SHADOW_FACTOR = 1.75
    # The label is written below the circle, centred. Written to the right it ran
    # into the circle of the horizontal neighbour (seen in the same screenshot);
    # since rows are further apart than columns, the space below stays free.
    _LABEL_GAP_PX = 4.0

    page_chosen = Signal(str)

    def __init__(
        self, colors: Mapping[str, str], parent: Optional[QWidget] = None
    ) -> None:
        super().__init__(parent)
        self._background = QColor(str(settings.get(colors, "background")))
        self._plate_edge = QColor(str(settings.get(colors, "plate_edge")))
        self._hole_color = QColor(str(settings.get(colors, "hole")))
        self._symmetry_color = QColor(str(settings.get(colors, "symmetry_shadow")))
        self._selection_color = QColor(str(settings.get(colors, "selection")))
        self._size_m: tuple[float, float] = (0.0, 0.0)
        self._holes: tuple[Any, ...] = ()
        self._reflections: tuple[tuple[float, float], ...] = ()
        self._selected_names: frozenset = frozenset()
        self._diameter_m = 0.0
        self.setMinimumSize(320, 240)

    def display(
        self, declaration: core.Declaration, holes, symmetry_warning: bool = False
    ) -> None:
        self._size_m = (declaration.size_m[0], declaration.size_m[1])
        self._diameter_m = declaration.diameter_m
        self._holes = tuple(holes)
        # The reflection comes from the function the decision uses; recomputed here,
        # warning and drawing could diverge silently.
        self._reflections = (
            teaching_logic.reflected_points(self._holes)
            if symmetry_warning
            else ()
        )
        self._selected_names = frozenset()
        self.update()

    def selection_changed(self, names) -> None:
        """Reflects the selection coming from the table onto the drawing."""
        self._selected_names = frozenset(names)
        self.update()

    def _placement(self):
        return placement.build_placement(
            self.width(), self.height(), self._size_m, self._MARGIN_PX
        )

    def _radius_px(self, setup_state) -> float:
        return max(3.0, self._diameter_m / 2.0 * setup_state.scale_px_per_m)

    def mousePressEvent(self, event) -> None:  # noqa: N802 — Qt name
        setup_state = self._placement()
        if setup_state is None:
            return
        point = event.position()
        name = placement.nearest_hole(
            setup_state,
            self._holes,
            point.x(),
            point.y(),
            max(self._MIN_HIT_PX, self._radius_px(setup_state) * self._HIT_FACTOR),
        )
        if name is not None:
            self.page_chosen.emit(name)

    def paintEvent(self, event) -> None:  # noqa: N802 — Qt name
        fill_color = QPainter(self)
        fill_color.setRenderHint(QPainter.Antialiasing)
        fill_color.fillRect(self.rect(), self._background)

        setup_state = self._placement()
        if setup_state is None:
            return

        fill_color.setPen(QPen(self._plate_edge, 2))
        fill_color.drawRect(
            int(setup_state.left_px), int(setup_state.top_px),
            int(setup_state.width_px), int(setup_state.height_px),
        )

        radius = self._radius_px(setup_state)

        # Shadow first: measured holes are drawn on top of it, not under.
        if self._reflections:
            shadow_radius = radius * self._SHADOW_FACTOR
            fill_color.setPen(QPen(self._symmetry_color, 2, Qt.DashLine))
            for x_m, y_m in self._reflections:
                x_px, y_px = placement.point_to_screen(setup_state, x_m, y_m)
                fill_color.drawEllipse(
                    int(x_px - shadow_radius), int(y_px - shadow_radius),
                    int(2 * shadow_radius), int(2 * shadow_radius),
                )
            fill_color.setPen(QPen(self._symmetry_color, 1))
            # Shortened instead of clipped. A long text ran past the right
            # edge of the widget and was cut halfway (seen in a screenshot),
            # and half an explanation is worse than none: the operator tries
            # to complete the sentence. The full warning text is in
            # `warning_label` below anyway.
            fill_color.drawText(
                int(setup_state.left_px),
                int(setup_state.top_px + setup_state.height_px + 20),
                QFontMetrics(fill_color.font()).elidedText(
                    "dashed ring: pattern rotated 180°",
                    Qt.ElideRight,
                    int(self.width() - setup_state.left_px - 4),
                ),
            )

        dimensions = QFontMetrics(fill_color.font())
        for hole in self._holes:
            selected = hole.name in self._selected_names
            fill_color.setPen(
                QPen(self._selection_color, 3) if selected else QPen(self._hole_color, 2)
            )
            x_px, y_px = placement.point_to_screen(
                setup_state, hole.center_xy_in_part_m[0], hole.center_xy_in_part_m[1]
            )
            fill_color.drawEllipse(
                int(x_px - radius), int(y_px - radius),
                int(2 * radius), int(2 * radius),
            )
            # The label is below and centred: written to the right it ran into the
            # circle of the horizontal neighbour.
            width = dimensions.horizontalAdvance(hole.name)
            fill_color.drawText(
                int(x_px - width / 2.0),
                int(
                    y_px
                    + radius * self._SHADOW_FACTOR
                    + self._LABEL_GAP_PX
                    + dimensions.ascent()
                ),
                hole.name,
            )


class TeachingWindow(QWidget):
    """Declaration -> measurement -> confirmation -> save. Three pages, one window.

    It works both as a standalone window and as a page of the operator screen
    (`ui/teaching_page.py`). Embedded, it tells the outside two things: whether it is
    working with arm and camera (`busy_changed`) and that it wrote a new recipe
    (`recipe_saved`). Closing cleanup is in `shut_down()`; the same path runs when the
    window closes and when the embedded page does.
    """

    busy_changed = Signal(bool)
    recipe_saved = Signal(object)  # path of the written recipe (Path)

    def __init__(
        self,
        robot_cfg: Mapping[str, Any],
        cell_cfg: Mapping[str, Any],
        vision_cfg: Mapping[str, Any],
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self._robot_cfg = robot_cfg
        self._cell_cfg = cell_cfg
        self._vision_cfg = vision_cfg
        self._kinds = core.hole_kinds(vision_cfg)
        # The order is the order in settings, not alphabetical, and the default is
        # read from settings. Sorted alphabetically, the pass through kind came
        # first and was selected: target=false, so on the taught plate the arm would
        # go to no hole at all. No error shows anywhere and the scenario silently
        # says "0 touches" (caught on 2026-09-09 in an end to end run).
        self._kind_order = list(self._kinds)
        self._default = str(
            settings.get(vision_cfg, "teaching.default_hole_kind")
        )

        self._declaration: Optional[core.Declaration] = None
        self._result: Optional[core.MeasurementResult] = None
        self._worker: Optional[MeasurementWorker] = None
        self._busy = False
        self.written_path: Optional[Path] = None
        # For the closing measurement of §2 item 8: the moment the window opened.
        # What is measured is the time the operator spends on screen; measuring
        # with the caliper is not included, and that is the real bottleneck.
        self._opened_s = time.monotonic()

        self.setWindowTitle("Part teaching")
        self.setMinimumSize(880, 620)
        self._colors = settings.get(cell_cfg, "operator.teaching.colors")
        self._last_preview: Optional[Any] = None

        self._pages = QStackedWidget()
        self._pages.addWidget(self._declaration_page())
        self._pages.addWidget(self._measurement_page())
        self._pages.addWidget(self._approval_page())
        self._pages.addWidget(self._preview_page())

        layout_box = QVBoxLayout(self)
        layout_box.setContentsMargins(0, 0, 0, 0)
        layout_box.addWidget(self._pages)
        self.setStyleSheet(_STYLE_SHEET)

    # --- page 1: declaration ----------------------------------------------

    def _declaration_page(self) -> QWidget:
        page = QWidget()
        layout_box = QVBoxLayout(page)
        layout_box.setContentsMargins(28, 24, 28, 24)
        layout_box.setSpacing(16)

        title_text = QLabel("Teach a new part")
        title_text.setObjectName("title")
        layout_box.addWidget(title_text)

        description_text = QLabel(
            "Enter the values you measured with a caliper. The system measures the hole "
            "positions itself."
        )
        description_text.setObjectName("description")
        description_text.setWordWrap(True)
        layout_box.addWidget(description_text)

        self._boxes: dict[str, QLineEdit] = {}
        self._error_labels: dict[str, QLabel] = {}

        identity = QGroupBox("Part")
        identity_layout = QFormLayout(identity)
        identity_layout.addRow(*self._row(form.NAME, "Part name", ""))
        self._default_kind = QComboBox()
        self._default_kind.addItems(self._kind_order)
        self._default_kind.setCurrentText(self._default)
        identity_layout.addRow("Default hole type", self._default_kind)
        # Overwriting is mentioned before saving. This is the half that prevents the
        # wrong choice: saying "this name already exists" after the operator has run
        # the measurement and reached the confirmation screen means changing the
        # name after ten minutes were spent. A note, not an error: the name may
        # legitimately be taught again.
        self._name_note = QLabel("")
        self._name_note.setObjectName("description")
        self._name_note.setWordWrap(True)
        identity_layout.addRow("", self._name_note)
        self._boxes[form.NAME].textChanged.connect(self._refresh_name_note)
        layout_box.addWidget(identity)

        dimensions = QGroupBox("Measured with a caliper")
        dimension_layout = QFormLayout(dimensions)
        for spec in form.DIMENSION_FIELDS:
            dimension_layout.addRow(*self._row(spec.key, spec.label, spec.unit))
        layout_box.addWidget(dimensions)

        direction = QGroupBox("Feed direction")
        direction_layout = QFormLayout(direction)
        self._yaw_known = QCheckBox(
            "The orientation of the part on the line is known (this resolves the ambiguity of a "
            "symmetric part)"
        )
        self._yaw_known.setChecked(True)
        self._yaw_known.toggled.connect(self._refresh_yaw_fields)
        direction_layout.addRow(self._yaw_known)
        for spec in form.YAW_FIELDS:
            direction_layout.addRow(*self._row(spec.key, spec.label, spec.unit))
        layout_box.addWidget(direction)

        layout_box.addStretch(1)
        self._form_error = QLabel("")
        self._form_error.setObjectName("error")
        self._form_error.setWordWrap(True)
        layout_box.addWidget(self._form_error)

        buttons = QHBoxLayout()
        self.preview_button = QPushButton("Preview")
        self.preview_button.clicked.connect(self.start_preview)
        buttons.addWidget(self.preview_button)
        self.measure_button = QPushButton("Measure")
        self.measure_button.setObjectName("primary")
        self.measure_button.clicked.connect(self.start_measurement)
        buttons.addWidget(self.measure_button)
        layout_box.addLayout(buttons)
        return page

    def _row(self, key: str, label: str, unit: str):
        box = QLineEdit()
        box.setPlaceholderText(unit)
        self._boxes[key] = box
        error = QLabel("")
        error.setObjectName("error")
        self._error_labels[key] = error
        wrapper = QWidget()
        horizontal = QHBoxLayout(wrapper)
        horizontal.setContentsMargins(0, 0, 0, 0)
        horizontal.addWidget(box, 2)
        horizontal.addWidget(QLabel(unit), 0)
        horizontal.addWidget(error, 3)
        return label, wrapper

    def _refresh_yaw_fields(self, enabled: bool) -> None:
        for spec in form.YAW_FIELDS:
            self._boxes[spec.key].setEnabled(enabled)

    # --- page 2: measurement ----------------------------------------------

    def _measurement_page(self) -> QWidget:
        page = QWidget()
        layout_box = QVBoxLayout(page)
        layout_box.setContentsMargins(28, 24, 28, 24)
        layout_box.addStretch(1)

        title_text = QLabel("Measuring")
        title_text.setObjectName("title")
        layout_box.addWidget(title_text)

        self._progress_label = QLabel("Arm is moving to the scan pose…")
        layout_box.addWidget(self._progress_label)

        self._progress = QProgressBar()
        self._progress.setRange(0, 0)
        layout_box.addWidget(self._progress)

        warning = QLabel(
            "The arm is moving. Stay out of the work area."
        )
        warning.setObjectName("warning")
        layout_box.addWidget(warning)

        # One button, two stages (phase 18 PR 5). When pressed, a soft stop is tried
        # first: the arm stops inside the motion polling loop and the connection
        # lives (skills/waiting.py). If unanswered, the worker terminates the process
        # by force. Giving the operator two buttons would ask them a question they
        # cannot know the answer to: whether the arm is in the middle of a camera
        # render or a motion at that moment.
        self.stop_button = QPushButton("Stop")
        self.stop_button.clicked.connect(self.stop_measurement)
        layout_box.addWidget(self.stop_button)
        layout_box.addStretch(2)
        return page

    # --- page 3: confirmation ---------------------------------------------

    def _approval_page(self) -> QWidget:
        page = QWidget()
        layout_box = QVBoxLayout(page)
        layout_box.setContentsMargins(28, 24, 28, 24)
        layout_box.setSpacing(12)

        title_text = QLabel("Confirm the measured holes")
        title_text.setObjectName("title")
        layout_box.addWidget(title_text)

        middle = QGridLayout()
        self._drawing = PlateDrawing(self._colors)
        self._drawing.page_chosen.connect(self._selected_from_drawing)
        middle.addWidget(self._drawing, 0, 0)

        right_side = QVBoxLayout()
        right_side.addLayout(self._bulk_kind_row())

        self.table = QTableWidget(0, 6)
        self.table.setHorizontalHeaderLabels(
            ["Hole", "X (mm)", "Y (mm)", "Seen", "Spread (mm)", "Type"]
        )
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.verticalHeader().setVisible(False)
        self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.table.itemSelectionChanged.connect(self._reflect_selection)
        right_side.addWidget(self.table, 1)

        middle.addLayout(right_side, 0, 1)
        middle.setColumnStretch(0, 1)
        middle.setColumnStretch(1, 2)
        layout_box.addLayout(middle, 1)

        self.warning_label = QLabel("")
        self.warning_label.setObjectName("warning")
        self.warning_label.setWordWrap(True)
        layout_box.addWidget(self.warning_label)

        buttons = QHBoxLayout()
        self.restart_button = QPushButton("Start over")
        self.restart_button.clicked.connect(self.start_over)
        buttons.addWidget(self.restart_button)
        self.close_button = QPushButton("Close")
        self.close_button.clicked.connect(self.close)
        buttons.addWidget(self.close_button)
        buttons.addStretch(1)
        # A second button, not a button that changes meaning. If "Save" wrote on the
        # second press, a double click would confirm overwriting by accident. A
        # separate button has to appear, normally hidden.
        #
        # No QMessageBox: the repository has no modal dialog, and building it as page
        # state can be tested without opening a window.
        self.overwrite_button = QPushButton("Overwrite")
        self.overwrite_button.setObjectName("warning")
        self.overwrite_button.clicked.connect(self._overwrite)
        self.overwrite_button.setVisible(False)
        buttons.addWidget(self.overwrite_button)
        self.save_button = QPushButton("Save")
        self.save_button.setObjectName("primary")
        self.save_button.clicked.connect(self.save)
        buttons.addWidget(self.save_button)
        layout_box.addLayout(buttons)
        return page

    def _bulk_kind_row(self) -> QHBoxLayout:
        """"Apply to all" + "Apply to selected rows".

        With six holes a drop down per row is manageable; with twenty it is not.
        Individual correction stays: bulk assignment does not replace it, it comes
        before it.
        """
        row = QHBoxLayout()
        row.addWidget(QLabel("Type:"))
        self._bulk_kind = QComboBox()
        self._bulk_kind.addItems(self._kind_order)
        self._bulk_kind.setCurrentText(self._default)
        row.addWidget(self._bulk_kind)

        self.apply_all_button = QPushButton("Apply to all")
        self.apply_all_button.clicked.connect(self.apply_to_all)
        row.addWidget(self.apply_all_button)

        self.apply_selected_button = QPushButton("Apply to selected rows")
        self.apply_selected_button.clicked.connect(self.apply_to_selected)
        row.addWidget(self.apply_selected_button)
        row.addStretch(1)
        return row

    def apply_to_all(self) -> None:
        self._apply_kind(self._kind_boxes.keys())

    def apply_to_selected(self) -> None:
        """Does nothing if there is no selection.

        Counting an empty selection as "all" would silently change the whole table
        the moment the operator forgot to select a hole, noticed only when the arm
        went to the wrong one.
        """
        self._apply_kind(self._selected_holes())

    def _apply_kind(self, names) -> None:
        kind = self._bulk_kind.currentText()
        for name in names:
            box = self._kind_boxes.get(name)
            if box is not None:
                box.setCurrentText(kind)

    def _selected_holes(self) -> list[str]:
        names = []
        for row in sorted({choice.row() for choice in self.table.selectedIndexes()}):
            cell = self.table.item(row, 0)
            if cell is not None:
                names.append(cell.text())
        return names

    def _reflect_selection(self) -> None:
        self._drawing.selection_changed(self._selected_holes())

    def _selected_from_drawing(self, name: str) -> None:
        """A hole in the drawing was clicked: that row of the table is selected.

        A two way link, not one way: selecting in the table marks the drawing,
        selecting in the drawing marks the table. With 20 holes the operator looks
        at the pattern, and "the pin in that corner" can only be shown there.
        """
        for row in range(self.table.rowCount()):
            cell = self.table.item(row, 0)
            if cell is not None and cell.text() == name:
                self.table.selectRow(row)
                self.table.scrollToItem(cell)
                return

    # --- page 4: preview --------------------------------------------------

    def _preview_page(self) -> QWidget:
        """The frame the camera sees + a diagnostics line. The error mode is here too.

        Failure is not a separate page but a mode of this one: the operator's question
        is the same in both, "what did the system see". A separate page would show the
        same image in two places.
        """
        page = QWidget()
        layout_box = QVBoxLayout(page)
        layout_box.setContentsMargins(28, 24, 28, 24)
        layout_box.setSpacing(12)

        title_text = QLabel("Camera view")
        title_text.setObjectName("title")
        layout_box.addWidget(title_text)

        self._preview_status = QLabel("")
        self._preview_status.setWordWrap(True)
        # Its space is guaranteed: same reason and fix as for the diagnostics label.
        # The height of a wrapping QLabel depends on its width, and the layout
        # squeezes it in favour of the stretching frame area. In PR 4 the diagnostics
        # line was clipped this way; when PR 5 added the cross check sentence this
        # label went to two lines and the same flaw repeated here, again found by
        # looking at the generated screenshot, not by reading code.
        #
        # Four lines: "Plate NOT FOUND ... contour 120x80 mm." is one line, and the
        # decimal slip sentence wraps to two or three at this width. The number is
        # not a constant but derived from the font line spacing (docs/CODING_RULES.md
        # forbids pixel constants, and rightly).
        self._preview_status.setMinimumHeight(
            QFontMetrics(self._preview_status.font()).lineSpacing() * 4
        )
        self._preview_status.setAlignment(Qt.AlignTop)
        layout_box.addWidget(self._preview_status)

        self._frame_view_widget = FrameView(self._colors)
        layout_box.addWidget(self._frame_view_widget, 1)

        self._diagnostics_label = QLabel("")
        self._diagnostics_label.setObjectName("description")
        self._diagnostics_label.setWordWrap(True)
        # Space for two lines is guaranteed. The height of a wrapping QLabel depends
        # on its width; the layout squeezed it in favour of the stretching frame area
        # and clipped the bottom line (found by looking at the generated screenshot).
        # The number is not a constant but derived from the font line spacing;
        # docs/CODING_RULES.md forbids pixel constants, and rightly: changing the
        # font would bring the clipping back.
        _row_spacing = QFontMetrics(self._diagnostics_label.font()).lineSpacing()
        self._diagnostics_label.setMinimumHeight(_row_spacing * 3)
        layout_box.addWidget(self._diagnostics_label)

        buttons = QHBoxLayout()
        self.preview_back_button = QPushButton("Back to entries")
        self.preview_back_button.clicked.connect(
            lambda: self._pages.setCurrentIndex(PAGE_DECLARATION)
        )
        buttons.addWidget(self.preview_back_button)
        self.preview_again_button = QPushButton("Preview again")
        self.preview_again_button.clicked.connect(self.start_preview)
        buttons.addWidget(self.preview_again_button)
        buttons.addStretch(1)
        self.measure_from_preview_button = QPushButton("Measure")
        self.measure_from_preview_button.setObjectName("primary")
        self.measure_from_preview_button.clicked.connect(self.start_measurement)
        buttons.addWidget(self.measure_from_preview_button)
        layout_box.addLayout(buttons)
        return page

    # --- flow -------------------------------------------------------------

    def _refresh_name_note(self, name: str) -> None:
        """As the name box changes, says whether a recipe with that name exists."""
        self._name_note.setText(self._name_note_text(name.strip()))

    @staticmethod
    def _name_note_text(name: str) -> str:
        """The decision is from the core (`recipe_status`), the sentence from here.

        A hand written file is mentioned separately because what is lost differs:
        `config/parts/plate.yaml` is the reference of the scenario and holds a
        `simulation` section that teaching does not produce.
        """
        if not name:
            return ""
        try:
            path = core.output_path(name)
        except core.InvalidNameError:
            # Called while the operator is typing, so the name may be half done
            # (such as "plate/"). The core now validates the name (phase 18 PR 6e)
            # and blowing up here would give a crashing window instead of a valid
            # warning. The message comes from the same constant as the form's: one
            # rule must not be told in two different sentences.
            return f"'{name}' cannot be a file name: {form.ERROR_NAME_FORMAT}."
        state = core.recipe_status(path)
        if state == core.RECIPE_TAUGHT:
            return (
                f"'{name}' has already been taught; you will be asked to confirm when saving, and "
                "the old file is backed up."
            )
        if state == core.RECIPE_HAND_WRITTEN:
            return (
                f"Warning: '{name}' is a hand-written recipe. It may contain sections the teaching "
                "tool does not produce (such as 'simulation'), and they are lost if it is "
                "overwritten."
            )
        return ""

    def _read_declaration(self) -> Optional[core.Declaration]:
        """Validates the form. If invalid, shows the errors and returns None.

        Validation must come before the arm moves: saying "plate size was left empty"
        after the arm has travelled for seven seconds wastes the operator's time and
        also makes them think the error depends on the measurement. Preview passes the
        same door, since it moves the arm too.
        """
        declaration, errors = form.build_declaration(
            {key: box.text() for key, box in self._boxes.items()},
            self._kinds,
            self._default_kind.currentText(),
            self._yaw_known.isChecked(),
        )
        self._show_errors(errors)
        return declaration

    def is_busy(self) -> bool:
        """A preview or measurement is running: the arm is moving and I hold the connection."""
        return self._busy

    def _set_busy(self, value: bool) -> None:
        if value != self._busy:
            self._busy = value
            self.busy_changed.emit(value)

    def _get_worker(self) -> MeasurementWorker:
        """Returns the running worker, or builds a new one.

        The worker is long lived and therefore reused: the setup cost (arm connection
        + URDF + camera + scene) should be paid once. The operator will correct the
        declaration and preview again and again; that is the real usage pattern.

        After a cancel the worker is dead (the process was terminated) and a new one is
        born here. The price is clear: that request pays the setup again.
        """
        if self._worker is not None and self._worker.isRunning():
            return self._worker

        worker = MeasurementWorker(
            self._robot_cfg, self._cell_cfg, self._vision_cfg, self
        )
        worker.progressed.connect(self._show_progress)
        worker.completed.connect(self.show_result)
        worker.failed.connect(self._show_error)
        worker.preview_ready.connect(self.show_preview)
        worker.start()
        self._worker = worker
        return worker

    def start_preview(self) -> bool:
        """Requests a single frame preview. With an invalid form, does not move the arm."""
        declaration = self._read_declaration()
        if declaration is None:
            return False

        self._declaration = declaration
        self._preview_status.setText("Capturing a frame; the arm is moving to the scan pose…")
        self._diagnostics_label.setText("")
        self._pages.setCurrentIndex(PAGE_PREVIEW)
        self._set_busy(True)
        self._get_worker().preview_request(declaration)
        return True

    def start_measurement(self) -> bool:
        """Validates the form and starts the measurement. If invalid, does not start."""
        declaration = self._read_declaration()
        if declaration is None:
            # If pressed from the preview page, the operator has to see the error in
            # the form; staying there would hide it.
            self._pages.setCurrentIndex(PAGE_DECLARATION)
            return False

        self._declaration = declaration
        self.stop_button.setEnabled(True)
        self._progress_label.setText("Arm is moving to the scan pose…")
        self._pages.setCurrentIndex(PAGE_MEASUREMENT)
        self._set_busy(True)
        self._get_worker().measure(declaration)
        return True

    def stop_measurement(self) -> None:
        """The operator's "Stop". No file is written and the page does not change.

        Not changing the page here is deliberate: a soft stop waits for the arm to stop,
        and the answer comes from the child as a `stopped_by_operator` result.
        Returning to the declaration page at once would tell the operator "done" while
        the arm is still moving, though what they want to know is whether it stopped.

        The button is disabled so that a second press does nothing: the system manages
        the escalation (ui/worker.py), and pressing repeatedly does not speed it up.
        """
        if self._worker is None:
            return
        self._result = None
        self.stop_button.setEnabled(False)
        self._progress_label.setText("Stopping; the arm is coming to a safe stop…")
        self._worker.halt()

    # --- preview presentation ---------------------------------------------

    def show_preview(self, preview: Any) -> None:
        """Writes the incoming frame and diagnostics line onto the page."""
        self._set_busy(False)
        self._last_preview = preview
        self._frame_view_widget.display(preview.annotated_frame_bgr)
        self._preview_status.setText(self._preview_text(preview))
        self._diagnostics_label.setText(self._diagnostics_text(preview))
        self._pages.setCurrentIndex(PAGE_PREVIEW)

    @staticmethod
    def _preview_text(preview: Any) -> str:
        """Whether the plate was found, and if not, why.

        These two sentences are the reason PR 4 exists. Until then the screen only said
        "no_plate" and, as `ui/form.py` put it, the operator was never told why.
        """
        if preview.plate_found:
            return (
                f"Plate found · {preview.hole_candidates} hole candidates ({preview.pose_name})"
            )

        edges = preview.largest_candidate_edges_m
        if edges is None:
            return (
                "Plate not found: there is no plate-like contour in the frame. Is the part in "
                "view and is there enough light?"
            )

        found = (
            "Plate not found: the largest contour is "
            f"{edges[0] * 1000.0:.0f}x{edges[1] * 1000.0:.0f} mm."
        )
        # The cross check decision comes from the core (phase 18 PR 5); here it
        # is only turned into a sentence. `ui/form.py` had described this gap
        # itself: if 12 is typed instead of 0.12, the operator is never told why.
        warning = preview.size_warning
        if warning is None:
            return f"{found} Does the plate size you entered match this?"

        if warning.state == core.SIZE_DECIMAL_SLIP:
            # `ratio` = measured / declared. 10 means the operator shifted the
            # decimal left (12 instead of 120), 0.1 right (120 instead of 12).
            direction = "smaller" if warning.ratio >= 1.0 else "larger"
            return (
                f"{found}\nDecimal slip: you entered "
                f"{warning.declared_mm[0]:.0f}x{warning.declared_mm[1]:.0f} mm, which is ten "
                "times what was found "
                f"{direction}. Did you enter the dimensions in millimetres?"
            )

        if warning.state == core.SIZE_MATCHES:
            return (
                f"{found}\nThe size you entered matches this, so the problem is not the "
                "dimensions. Is "
                "the whole part in the frame, is there enough light, and is the plate lying flat?"
            )

        return (
            f"{found}\nYou entered {warning.declared_mm[0]:.0f}x{warning.declared_mm[1]:.0f} mm, "
            "which does not match. Is the part on the table the one "
            "you described?"
        )

    @staticmethod
    def _diagnostics_text(preview: Any) -> str:
        """Diagnostics line: millimetres and percent on screen (ui/form.py).

        No threshold, no colour change, no warning. Choosing a threshold that says
        "saturation too high" is an unmeasured quality judgement, and what the
        detector does in saturation is a separate job (PR 3). PR 4 shows the number
        neutrally and writes beside it what it means.
        """
        if preview.surface_brightness is None:
            return "no diagnostics: this detector does not report them"

        return (
            f"surface brightness {preview.surface_brightness:.0f}  ·  saturation "
            f"{preview.saturation_ratio * 100.0:.1f}%  ·  scale {preview.scale_m * 1000.0:.3f} "
            "mm/px\nsaturation grows "
            "when the bright part of the plate is clipped"
        )

    def _show_errors(self, errors: Mapping[str, str]) -> None:
        for key, label in self._error_labels.items():
            label.setText(errors.get(key, ""))
        self._form_error.setText(
            "Some fields are missing or invalid." if errors else ""
        )

    def _show_progress(self, stage: str, order: int, total: int) -> None:
        if stage == core.STAGE_POSE:
            self._progress_label.setText(f"Scan pose {order}/{total}")
            self._progress.setRange(0, total)
            self._progress.setValue(order)
        else:
            self._progress_label.setText(
                f"{self._progress_label.text().split(' — ')[0]}: frame {order}/{total}"
            )

    def _show_error(self, message: str, preview: Any = None) -> None:
        """Shows the error message from the process (a fault or a cancel)."""
        self._show_failure(f"Measurement failed: {message}", preview)

    def _show_failure(self, title_text: str, preview: Any = None) -> None:
        """Shows the failure, and the last frame if there is one.

        One presentation for two paths: an error from the process (`MESSAGE_ERROR`)
        and a rejection from the core without holes (`no_plate`,
        `stopped_by_operator`) are the same to the operator: "it did not work, why".
        Two screens would give two answers to one question.

        There used to be only a text here, with a return to the declaration page: the
        operator read "no_plate" and reran the seven second measurement without
        knowing whether framing, light or declaration was wrong. If there is a frame it
        now stays on the preview page.

        Without a frame it returns to the declaration: on the cancel and "process
        died" paths there is no image to show, and an empty frame area would read as
        "the camera sees nothing".
        """
        self._set_busy(False)
        self._form_error.setText(title_text)
        if preview is None:
            self._pages.setCurrentIndex(PAGE_DECLARATION)
            return

        self._last_preview = preview
        self._frame_view_widget.display(preview.annotated_frame_bgr)
        self._preview_status.setText(
            f"{title_text}\n{self._preview_text(preview)}"
        )
        self._diagnostics_label.setText(self._diagnostics_text(preview))
        self._pages.setCurrentIndex(PAGE_PREVIEW)

    def show_result(
        self, result: core.MeasurementResult, preview: Any = None
    ) -> None:
        """Fills the confirmation page and decides the fate of the save button.

        A rejection without holes does not go to the confirmation page. `no_plate`,
        `yaw_out_of_range` and `stopped_by_operator` return without the measurement
        producing any hole; the confirmation page then showed an empty table and an
        empty drawing, the only readable thing being the warning line at the side. The
        place to look is not the table but the frame, where the last frame of the
        measurement is.

        A rejection that does have holes (e.g. `spread_too_large`) stays on the
        confirmation page: there are real numbers to look at.
        """
        self._set_busy(False)
        if not result.accepted and not result.holes:
            self._result = None
            self._show_failure(
                _REASON_TEXTS.get(result.reason, f"Measurement failed: {result.reason}"),
                preview,
            )
            return

        if preview is not None:
            # The last frame of the measurement is kept: if something looks odd on the
            # confirmation screen, this is where the operator will look.
            self._last_preview = preview
            self._frame_view_widget.display(preview.annotated_frame_bgr)
            self._preview_status.setText(self._preview_text(preview))
            self._diagnostics_label.setText(self._diagnostics_text(preview))

        self._result = result
        self._pages.setCurrentIndex(PAGE_APPROVAL)
        self._populate_table(result)
        if self._declaration is not None:
            self._drawing.display(
                self._declaration, result.holes, result.symmetry_warning
            )

        # A measurement that was not accepted cannot be saved. A bad teaching
        # written to file becomes the reference of every later run and nobody
        # looks at it with suspicion (skills/teaching.py).
        self.save_button.setEnabled(result.accepted)
        # The confirmation screen starts clean with every new result: if an
        # "Overwrite" button from the previous measurement stayed, the operator
        # could take it for confirmation of the current result.
        self.overwrite_button.setVisible(False)
        self.warning_label.setText(self._warning_text(result))

    def _populate_table(self, result: core.MeasurementResult) -> None:
        self.table.setRowCount(len(result.holes))
        self._kind_boxes: dict[str, QComboBox] = {}
        for row, hole in enumerate(result.holes):
            x_mm, y_mm = (value * 1000.0 for value in hole.center_xy_in_part_m)
            for col, text in enumerate(
                (
                    hole.name,
                    f"{x_mm:+.3f}",
                    f"{y_mm:+.3f}",
                    f"{hole.sightings}/{result.round_count}",
                    f"{hole.spread_m * 1000.0:.3f}",
                )
            ):
                self.table.setItem(row, col, QTableWidgetItem(text))

            # A kind is not measured but declared: the camera cannot tell a pin hole
            # from a screw hole (sim/scene.py deliberately draws them the same). The
            # choice is made here, after the hole names are known; on the command line
            # the operator had to guess the names in advance.
            box = QComboBox()
            box.addItems(self._kind_order)
            box.setCurrentText(
                self._declaration.default_kind
                if self._declaration is not None
                else self._default
            )
            self._kind_boxes[hole.name] = box
            self.table.setCellWidget(row, 5, box)

    def _warning_text(self, result: core.MeasurementResult) -> str:
        lines: list[str] = []
        if result.symmetry_warning:
            # This is the warning that has to be seen before saving: fixing it later
            # means teaching again. It also shows while the arm runs (the ambiguous
            # identity warning in the panel), but there the price is already paid: the
            # arm has gone to the wrong hole and the error measure does not show it.
            lines.append(
                "Symmetry warning: the hole pattern looks the same rotated by 180° and no feed "
                "direction was given. The camera cannot tell which end of the part faces "
                "forward, so the arm may go to the rotated pattern on any cycle. If you know the "
                "feed direction, enter it and measure again."
            )
        if not result.accepted:
            lines.append(
                "Rejected:"
                + _REASON_TEXTS.get(result.reason, result.reason)
            )
        for warning in result.diameter_warnings:
            lines.append(
                f"{warning.hole}: measured diameter {warning.measured_mm:.2f} mm, entered "
                f"{warning.declared_mm:.2f} mm (limit {warning.limit_mm:.2f} mm). Your value is "
                "written to the recipe; still, check the part on the table."
            )
        if result.teaching.rejected_clusters:
            lines.append(
                f"{result.teaching.rejected_clusters} blob(s) were dropped because they were not "
                "seen in most rounds (possibly a "
                "reflection or shadow)."
            )
        return "\n".join(lines)

    def save(self) -> Optional[Path]:
        """Writes the confirmed recipe to `config/parts/<name>.yaml`.

        Does not write an existing file on the first click. The protection is in the
        core (`skills/teaching.write` does not write without permission); this is
        where that permission is taken from the operator. Losing a reference recipe is
        irreversible, and until 2026-09-24 this screen deleted it silently.
        """
        if self._result is None or self._declaration is None or not self._result.accepted:
            return None

        state = core.recipe_status(core.output_path(self._declaration.name))
        if state != core.RECIPE_ABSENT:
            self.warning_label.setText(self._overwrite_text(self._declaration.name, state))
            self.overwrite_button.setVisible(True)
            return None
        return self._write(overwrite=False)

    def _overwrite(self) -> Optional[Path]:
        """The operator confirmed: the old version is backed up and overwritten."""
        return self._write(overwrite=True)

    @staticmethod
    def _overwrite_text(name: str, state: str) -> str:
        path = core.output_path(name)
        if state == core.RECIPE_HAND_WRITTEN:
            return (
                f"Warning: {path} is a hand-written recipe and may contain sections the teaching "
                "tool does not produce (such as 'simulation'); they are lost if it is "
                "overwritten. If you continue, the old file is kept as "
                f"{core.backup_path(path).name}."
            )
        return (
            f"{path} already exists and will be overwritten. The old file is kept as "
            f"{core.backup_path(path).name}."
        )

    def _write(self, overwrite: bool) -> Optional[Path]:
        if self._result is None or self._declaration is None or not self._result.accepted:
            return None
        declaration = form.assign_kinds(
            self._declaration,
            {name: box.currentText() for name, box in self._kind_boxes.items()},
        )
        recipe = core.to_recipe(declaration, self._result)
        try:
            path = core.write(
                core.output_path(declaration.name),
                recipe,
                self._result.teaching,
                overwrite=overwrite,
            )
        except (core.OverwriteError, OSError) as error:
            # The file appeared between the two clicks or the disk cannot be written.
            # Staying silent would let the operator think they saved.
            log.error(
                _logger, "teaching_ui_write_failed",
                name=declaration.name, message=f"{type(error).__name__}: {error}",
            )
            self.warning_label.setText(f"Could not save: {error}")
            return None
        self.written_path = path
        log.event(
            _logger,
            "teaching_ui_saved",
            name=declaration.name,
            hole=len(self._result.holes),
            # §2 item 8: "the operator introduces it in 10 minutes". This number is the
            # measurable half of that claim: from the screen opening to the file being
            # written. Caliper time is not included.
            ui_duration_s=round(time.monotonic() - self._opened_s, 1),
            output=str(path),
        )
        backup = core.backup_path(path)
        self.warning_label.setText(
            f"Saved: {path}"
            + (f"\nOld file: {backup}" if overwrite else "")
        )
        self.save_button.setEnabled(False)
        self.overwrite_button.setVisible(False)
        self.recipe_saved.emit(path)
        return path

    def start_over(self) -> None:
        self._result = None
        self.written_path = None
        self.overwrite_button.setVisible(False)
        self._pages.setCurrentIndex(PAGE_DECLARATION)

    def page(self) -> int:
        return self._pages.currentIndex()

    def closeEvent(self, event) -> None:  # noqa: N802 — Qt name
        self.shut_down()
        super().closeEvent(event)

    def shut_down(self) -> None:
        """Shuts the measurement process down cleanly; called when the window closes or
        when the embedded page makes way for inspection.

        If the window is closed during a measurement, the process is not left behind.

        The measurement process is a `daemon` and dies with the main process, but it is
        shut down explicitly and waited for so that the arm connection closes properly.
        Otherwise a half done PyBullet connection and a running QThread remain at exit
        (Qt reports it as 'Destroyed while thread is still running').

        First `shut_down()`, then `abort()` if needed. They are different things:
        `shut_down()` queues the shutdown request, the child leaves the context manager
        and closes the arm/camera connection itself, which in a real cell means not
        leaving the arm energised. `terminate()` does not do that, it cuts the process
        where it is. Force is used only if the child does not exit in time.
        """
        if self._worker is not None and self._worker.isRunning():
            self._worker.shut_down()
            if not self._worker.wait(3000):
                self._worker.abort()
                self._worker.wait(1000)
        self._worker = None
        self._set_busy(False)


_STYLE_SHEET = """
QWidget { background: #14181d; color: #e6e9ee; font-size: 14px; }
QLabel#title { font-size: 24px; font-weight: 600; }
QLabel#description { color: #9aa4b2; }
QLabel#error { color: #ff8a7a; }
QLabel#warning { color: #ffcc66; }
QGroupBox { border: 1px solid #2b323b; border-radius: 6px; margin-top: 12px;
            padding: 12px; }
QGroupBox::title { subcontrol-origin: margin; left: 10px; color: #9aa4b2; }
QLineEdit, QComboBox { background: #1b2027; border: 1px solid #2b323b;
                       border-radius: 4px; padding: 7px; min-height: 20px; }
QLineEdit:focus { border-color: #4ea1ff; }
QPushButton { background: #232a33; border: 1px solid #2b323b;
              border-radius: 4px; padding: 11px 26px; }
QPushButton:hover { background: #2b333d; }
QPushButton#primary { background: #1f6feb; border-color: #1f6feb;
                       font-weight: 600; }
QPushButton#primary:disabled { background: #2b323b; color: #6b7280;
                                border-color: #2b323b; }
/* The button of an irreversible action cannot be primary blue: blue means
   "the expected path" here. The yellow border matches the warning label. */
QPushButton#warning { border-color: #ffcc66; color: #ffcc66; }
QTableWidget { background: #1b2027; gridline-color: #2b323b; }
QHeaderView::section { background: #232a33; border: 0; padding: 7px; }
QProgressBar { border: 1px solid #2b323b; border-radius: 4px; height: 22px;
               text-align: center; }
QProgressBar::chunk { background: #1f6feb; }
"""


# The QApplication that was opened lives as long as the process: creating a second
# QApplication is an error in Qt, and the panel can open teaching several times.
_application = None


def run_window(robot_cfg, cell_cfg, vision_cfg) -> Optional[Path]:
    """Opens the teaching window, blocks until it closes, returns the written path.

    This is the door the panel calls. Blocking is right: the arm waits stopped and
    the operator is at the screen; with a cycle running behind, they would have to
    look at two things at once.

    Measured (macOS, 2026-09-09): cv2 highgui and Qt live in the same process.
    Tested in sequence: cv2 window → `destroyAllWindows` → Qt `exec()` → cv2 window
    again → a second Qt `exec()`; all five worked. So no separate process is opened:
    one would cost ~2 s of startup and carrying state between the two sides.

    The measurement itself still runs in a separate process, but for another reason
    (the GIL, ui/measurement_process.py).
    """
    global _application

    from PySide6.QtWidgets import QApplication

    _application = QApplication.instance() or QApplication([])
    window_obj = TeachingWindow(robot_cfg, cell_cfg, vision_cfg)
    window_obj.show()
    window_obj.raise_()
    window_obj.activateWindow()
    _application.exec()
    return window_obj.written_path
