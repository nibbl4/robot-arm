"""Tests of the teaching interface, without opening a window.

The pattern of `tests/test_panel.py`: what is tested is not drawing but the decision
paths. Most of the file looks at `ui/form.py` and runs even without PySide6
installed; only a few tests at the end need Qt, and they run under
`QT_QPA_PLATFORM=offscreen`, drawing nothing on screen.

Why we do not test the window: whether the window draws correctly can only be told
by looking, and an automatic test imitating that would be both brittle and
untruthful. What can be tested is this: which input starts a measurement, which
result blocks saving, and whether the chosen type lands in the recipe unchanged.
"""

from __future__ import annotations

import ast
import importlib.util
import math
import pickle
import re
from pathlib import Path

import pytest

from common import settings
from skills import teaching as core
from ui import form
from vision import teaching as teaching_logic


@pytest.fixture(scope="module")
def vision_cfg() -> dict:
    return settings.load("vision.yaml")


@pytest.fixture(scope="module")
def kinds(vision_cfg: dict) -> dict:
    return core.hole_kinds(vision_cfg)


def _texts(**changes) -> dict[str, str]:
    """Texts of a valid form, in millimetres and degrees."""
    basis = {
        form.NAME: "new_plate",
        form.SIZE_X: "120",
        form.SIZE_Y: "80",
        form.SIZE_Z: "6",
        form.DIAMETER: "12",
        form.DEPTH: "4",
        form.FILLED_PROTRUSION: "2",
        form.YAW_MIN: "-28.65",
        form.YAW_MAX: "28.65",
    }
    basis.update({key: str(value) for key, value in changes.items()})
    return basis


# --- unit conversion: mm on screen, m in the core ------------------------


def test_millimetres_converted_to_metres(kinds) -> None:
    """The operator types what the caliper shows; the core sees metres.

    The one place of the conversion is the form module. Done in two places, one would be
    forgotten and the plate size would go 1000 times wrong: the detector could not pass
    the area filter and the error would reach the operator as "plate not found", so the
    cause would never be told.
    """
    declaration, errors = form.build_declaration(_texts(), kinds, "screw", True)
    assert errors == {}
    assert declaration is not None
    assert declaration.size_m == pytest.approx((0.120, 0.080, 0.006))
    assert declaration.diameter_m == pytest.approx(0.012)
    assert declaration.depth_m == pytest.approx(0.004)
    assert declaration.filled_protrusion_m == pytest.approx(0.002)


def test_degrees_converted_to_radians(kinds) -> None:
    declaration, _ = form.build_declaration(_texts(), kinds, "screw", True)
    assert declaration is not None
    lower, upper = declaration.yaw_range_rad
    assert lower == pytest.approx(math.radians(-28.65), abs=1e-9)
    assert upper == pytest.approx(math.radians(28.65), abs=1e-9)


def test_decimal_comma_accepted(kinds) -> None:
    """Many keyboard layouts use a decimal comma; rejecting it is an artificial obstacle.
    """
    declaration, errors = form.build_declaration(_texts(diameter="12,5"), kinds, "screw", True)
    assert errors == {}
    assert declaration is not None
    assert declaration.diameter_m == pytest.approx(0.0125)


# --- validation: invalid input does not start a measurement ---------------


def test_empty_field_builds_no_declaration(kinds) -> None:
    """A measurement must not start with a missing field.

    If it did, the arm would travel for seven seconds, come back and finally say "size
    is wrong"; the operator would tie the error to the measurement, not to the form.
    """
    declaration, errors = form.build_declaration(_texts(diameter=""), kinds, "screw", True)
    assert declaration is None
    assert errors[form.DIAMETER] == form.ERROR_EMPTY


def test_non_numeric_field_caught(kinds) -> None:
    declaration, errors = form.build_declaration(_texts(size_x="twelve"), kinds, "screw", True)
    assert declaration is None
    assert errors[form.SIZE_X] == form.ERROR_NOT_NUMBER


def test_zero_and_negative_dimension_rejected(kinds) -> None:
    """Zero thickness or negative diameter do not exist physically."""
    for key in (form.SIZE_Z, form.DIAMETER):
        _, errors = form.build_declaration(_texts(**{key: "0"}), kinds, "screw", True)
        assert errors[key] == form.ERROR_NOT_POSITIVE
        _, errors = form.build_declaration(_texts(**{key: "-3"}), kinds, "screw", True)
        assert errors[key] == form.ERROR_NOT_POSITIVE


def test_errors_reported_per_field(kinds) -> None:
    """A single "invalid input" message leaves the operator not knowing which box to look
    at; the error must stand next to the box.
    """
    _, errors = form.build_declaration(
        _texts(diameter="", depth="abc"), kinds, "screw", True
    )
    assert set(errors) == {form.DIAMETER, form.DEPTH}


def test_yaw_limits_cannot_be_reversed(kinds) -> None:
    _, errors = form.build_declaration(
        _texts(yaw_min="30", yaw_max="-30"), kinds, "screw", True
    )
    assert errors[form.YAW_MIN] == form.ERROR_YAW_ORDER


def test_unknown_yaw_skips_its_fields(kinds) -> None:
    """With an unknown feed direction the range is None, not an empty list.

    On None the matcher ignores the prior and reports the ambiguity on a symmetric part;
    given an empty range it would accept no orientation at all.
    """
    declaration, errors = form.build_declaration(
        _texts(yaw_low="", yaw_high=""), kinds, "screw", False
    )
    assert errors == {}
    assert declaration is not None
    assert declaration.yaw_range_rad is None


# --- the part name goes into the file path --------------------------------


@pytest.mark.parametrize("name", ["../cell", "a/b", "plate 2", "plate.yaml", ""])
def test_dangerous_part_name_rejected(kinds, name: str) -> None:
    """The name goes straight into the path `config/parts/<name>.yaml`.

    On the command line that was the operator's own responsibility; in a form that takes
    free text it is not. A name like "../cell" would write over the cell settings.
    """
    _, errors = form.build_declaration(_texts(name=name), kinds, "screw", True)
    assert form.NAME in errors


def test_valid_name_accepted(kinds) -> None:
    declaration, errors = form.build_declaration(
        _texts(name="plate-v2_small"), kinds, "screw", True
    )
    assert errors == {}
    assert declaration is not None
    assert core.output_path(declaration.name).name == "plate-v2_small.yaml"


# --- type declaration: the choice lands in the recipe unchanged -----------


def _measurement_result(
    accepted: bool = True, spread_m: float = 0.00002, symmetry: bool = False
):
    holes = tuple(
        teaching_logic.MeasuredHole(
            name=f"hole_{order}",
            center_xy_in_part_m=(-0.035 + 0.035 * order, -0.020),
            sightings=12,
            spread_m=spread_m,
            worst_error_m=spread_m * 2,
            measured_diameter_m=0.0133,
        )
        for order in range(3)
    )
    raw = teaching_logic.TeachingResult(
        valid=True,
        reason=teaching_logic.REASON_OK,
        holes=holes,
        round_count=12,
        rejected_clusters=0,
        max_spread_m=spread_m,
    )
    return core.MeasurementResult(
        accepted=accepted,
        reason=teaching_logic.REASON_OK if accepted else teaching_logic.REASON_SPREAD_TOO_LARGE,
        teaching=raw,
        rejected_by_threshold=not accepted,
        symmetry_warning=symmetry,
    )


def test_selected_kind_goes_into_recipe(kinds) -> None:
    """The type chosen on the approval screen must land in the recipe's `kind` field unchanged.

    The type is not measured but declared: the camera cannot tell a pin hole from a
    screw hole. If the choice is lost, the arm goes to a hole it should not, and that
    never shows in the error figure.
    """
    declaration, _ = form.build_declaration(_texts(), kinds, "screw", True)
    assert declaration is not None
    with_selection = form.assign_kinds(declaration, {"hole_0": "pin", "hole_2": "through"})
    recipe = core.to_recipe(with_selection, _measurement_result())

    by_kind = {
        hole["name"]: hole["kind"]
        for hole in recipe["part"]["holes"]["extra_holes"]
    }
    assert by_kind == {"hole_0": "pin", "hole_1": "screw", "hole_2": "through"}


def test_undefined_kind_choice_ignored(kinds) -> None:
    """A type not in the catalogue does not pass into the declaration; the default type is kept."""
    declaration, _ = form.build_declaration(_texts(), kinds, "screw", True)
    assert declaration is not None
    with_selection = form.assign_kinds(declaration, {"hole_0": "made_up_type"})
    assert with_selection.kind_assignments == {}


def test_kind_catalog_comes_from_config(vision_cfg: dict, kinds: dict) -> None:
    """The catalogue must not be a constant in code (docs/CODING_RULES.md).

    If the drop down of the interface and the types the command line accepts do not come
    from the same source, a name is valid in one place and undefined in another.
    """
    assert set(kinds) == set(settings.get(vision_cfg, "teaching.hole_kinds"))
    assert any(fields.get("target") for fields in kinds.values())
    source = (_ROOT / "app" / "teach.py").read_text(encoding="utf-8")
    assert '"screw": {"target": True}' not in source


def test_default_kind_is_reachable_by_arm(vision_cfg: dict, kinds: dict) -> None:
    """The `target` field of the default hole type must be true.

    Guard of a bug caught in an end to end run on 2026-09-09. The drop down of the
    interface was sorted alphabetically and a through hole type landed at the head of
    the list; that became the selected type, and all holes of the taught plate were
    written with a target=false type. Result: the arm goes to no hole on that part
    (skills/targets.py), and this shows nowhere as an error: the scenario quietly says
    "0 touches" and the error figures come out empty.

    The test of a bug that stayed silent must not be silent either: it is not a
    threshold but a logic check.
    """
    default = str(settings.get(vision_cfg, "teaching.default_hole_kind"))
    assert default in kinds, "the default type is not in the catalogue"
    assert kinds[default].get("target") is True, (
        f"default type {default!r} is not a target; the arm would go to no hole on a taught part "
        "and "
        "nothing would show the error"
    )


# --- Qt: offscreen only, decision paths only -----------------------------

# Note: `importorskip` is not used at module level; it would skip the whole file,
# and without PySide6 the pure decision tests would silently not run either. The
# skip is attached only to the tests that need Qt.
_HAS_QT = importlib.util.find_spec("PySide6") is not None
requires_qt = pytest.mark.skipif(not _HAS_QT, reason="PySide6 is not installed")

_ROOT = Path(__file__).resolve().parent.parent


def test_ui_dependency_must_be_installed() -> None:
    """If requirements.txt pins Qt, it has to be installed.

    A suite with skipif carries a trap: if the dependency is missing from the
    environment, all Qt tests are silently skipped and a green run proves nothing; had
    libEGL been missing in CI, exactly that would have happened. This test turns that
    silence into noise: skipping is legitimate only when Qt is not in the dependency
    list.
    """
    requirements = (_ROOT / "requirements.txt").read_text(encoding="utf-8")
    if "PySide6" not in requirements:
        pytest.skip("Qt is not in the dependency list")
    assert _HAS_QT, (
        "requirements.txt pins PySide6 but it cannot be imported; UI tests would be skipped "
        "silently"
    )


@pytest.fixture(scope="module")
def application():
    """Offscreen QApplication: nothing is drawn on screen."""
    import os

    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PySide6.QtWidgets import QApplication

    existing = QApplication.instance() or QApplication([])
    yield existing


@pytest.fixture
def window_obj(application, vision_cfg: dict):
    from ui.teaching_window import TeachingWindow

    return TeachingWindow(
        settings.load("robot.yaml"), settings.load("cell.yaml"), vision_cfg
    )


@requires_qt
def test_window_builds(window_obj) -> None:
    """Smoke test: Qt is really installed and the window can be built."""
    from ui.teaching_window import PAGE_DECLARATION

    assert window_obj.page() == PAGE_DECLARATION


@requires_qt
def test_invalid_form_does_not_start_measurement(window_obj) -> None:
    """If validation fails, `measure()` is never called and the page does not change."""
    from ui.teaching_window import PAGE_DECLARATION

    assert window_obj.start_measurement() is False
    assert window_obj.page() == PAGE_DECLARATION


@requires_qt
def test_over_threshold_measurement_cannot_be_saved(window_obj) -> None:
    """On a rejected measurement Save is disabled and `save()` writes no file.

    A bad teaching written to a file becomes the reference of all later runs, and nobody
    looks at it with suspicion (skills/teaching.py).
    """
    from ui.teaching_window import PAGE_APPROVAL

    window_obj.show_result(_measurement_result(accepted=False))
    assert window_obj.page() == PAGE_APPROVAL
    assert window_obj.save_button.isEnabled() is False
    assert window_obj.save() is None
    assert window_obj.written_path is None


@requires_qt
def test_accepted_measurement_enables_save(window_obj, kinds) -> None:
    window_obj.show_result(_measurement_result(accepted=True))
    assert window_obj.save_button.isEnabled() is True


@requires_qt
def test_approval_table_shows_measured_in_mm(window_obj) -> None:
    """The operator does not read metres; the table must show mm."""
    window_obj.show_result(_measurement_result())
    assert window_obj.table.rowCount() == 3
    assert window_obj.table.item(0, 0).text() == "hole_0"
    assert window_obj.table.item(0, 1).text() == "-35.000"


@requires_qt
def test_window_takes_default_kind_from_config(window_obj, vision_cfg: dict) -> None:
    """Form and approval table must show the same default, not the alphabetically first."""
    default = str(settings.get(vision_cfg, "teaching.default_hole_kind"))
    assert window_obj._default_kind.currentText() == default

    window_obj._declaration = None
    window_obj.show_result(_measurement_result())
    selected_items = {
        name: box.currentText() for name, box in window_obj._kind_boxes.items()
    }
    assert set(selected_items.values()) == {default}


@requires_qt
def test_stopping_writes_no_file_and_keeps_page(window_obj) -> None:
    """A stopped measurement writes no file, and the page stays where it is.

    The page not changing is the behaviour itself: the soft stop waits for the arm to
    stop, and the answer comes from the child as a `stopped_by_operator` result. Going
    back to the declaration page at once would tell the operator "done" while the arm is
    still moving.
    """
    from ui.teaching_window import PAGE_MEASUREMENT

    class _FakeWorker:
        def __init__(self) -> None:
            self.stopped = False
            self.cancelled = False

        def halt(self) -> None:
            self.stopped = True

        def abort(self) -> None:
            self.cancelled = True

    worker = _FakeWorker()
    window_obj._worker = worker
    window_obj._pages.setCurrentIndex(PAGE_MEASUREMENT)

    window_obj.stop_measurement()

    assert worker.stopped, "the soft stop was not called"
    assert not worker.cancelled, "the window terminated directly"
    assert window_obj.page() == PAGE_MEASUREMENT, "the page changed while the arm was stopping"
    assert not window_obj.stop_button.isEnabled(), "the second press was not blocked"
    assert window_obj.save() is None
    assert window_obj.written_path is None


@requires_qt
def test_symmetry_warning_shown_on_approval(window_obj) -> None:
    """The symmetry warning must show before saving.

    Correcting it afterwards means teaching again. The warning also appears while the
    arm is working ("!ambiguous identity" on the panel), but there the price has already
    been paid: the arm has gone to the wrong hole and the error figure does not show it.
    """
    window_obj.show_result(_measurement_result(symmetry=True))
    text = window_obj.warning_label.text()
    assert "Symmetry" in text
    assert "feed direction" in text

    window_obj.show_result(_measurement_result(symmetry=False))
    assert "Symmetry" not in window_obj.warning_label.text()


@requires_qt
def test_symmetry_warning_does_not_block_save(window_obj) -> None:
    """It is a warning, not a rejection: the operator may not know the feed direction.

    The matcher reports the ambiguity and `skills/targets.py` produces no targets from
    an ambiguous fit, so the system already falls on the safe side. Blocking the save
    would leave an operator without that knowledge unable to introduce the part at all.
    """
    window_obj.show_result(_measurement_result(accepted=True, symmetry=True))
    assert window_obj.save_button.isEnabled() is True


# --- preview (phase 18 PR 4) ----------------------------------------------


# The cv2 import test of the interface moved from here to tests/test_architecture.py.
#
# The reason is a measurement, not style: the form here looked for indirect cv2 under
# the name `vision.drawing`, but `ui/measurement_process.py` writes
# `from vision import drawing`, and in the AST the module name is just `'vision'`, so
# the forbidden list never saw that line. Measured (2026-10-20): after
# `import ui.measurement_process`, `'cv2' in sys.modules` was True, so the rule was
# passing by accident.
#
# In the new place the hole is closed (`imported_names()` reduces both import forms to
# one name) and the exception is named: the window does not see cv2 (`_qt_side()`),
# the child process does not see Qt (`_CHILD_PROCESSES`). cv2 in the child is
# deliberate; the reason is in `ui/measurement_process.py`.


def test_measurement_process_does_not_import_qt() -> None:
    """There must be no Qt in the body of the child process.

    `multiprocessing` "spawn" re imports the module of the target function; if Qt leaked
    in here, the 318 MB PySide6 would load on every measurement in a process that never
    opens a window.
    """
    tree = ast.parse(
        (_ROOT / "ui" / "measurement_process.py").read_text(encoding="utf-8")
    )
    for node in ast.walk(tree):
        names = []
        if isinstance(node, ast.Import):
            names = [name.name for name in node.names]
        elif isinstance(node, ast.ImportFrom) and node.module:
            names = [node.module]
        for name in names:
            assert name.split(".")[0] != "PySide6", (
                f"measurement_process.py imports Qt: {name}"
            )


def test_no_hardcoded_colors_in_preview_window() -> None:
    """Drawing colours must come from settings (docs/CODING_RULES.md: no numeric constants in code).

    The style sheet (`_STYLE_SHEET`) is out of scope on purpose: it is one opaque asset
    and the subject of a separate job. What is tested is the colour of the geometry
    QPainter draws.
    """
    source = (_ROOT / "ui" / "teaching_window.py").read_text(encoding="utf-8")
    body = source.split("_STYLE_SHEET = ")[0]
    leaks = re.findall(r'QColor\("#[0-9a-fA-F]{3,8}"\)', body)
    assert not leaks, f"a hard-coded colour is left in the code: {leaks}"


def _fake_preview(**changes):
    """A preview packet built without opening a process."""
    from ui.measurement_process import Preview

    default = {
        "annotated_frame_bgr": None,
        "pose_name": "scan_center",
        "hole_candidates": 6,
        "surface_brightness": 174.0,
        "saturation_ratio": 0.004,
        "scale_m": 0.000542,
        "plate_found": True,
        "largest_candidate_edges_m": None,
        "size_warning": None,
    }
    default.update(changes)
    return Preview(**default)


def test_preview_packet_is_picklable() -> None:
    """The preview crosses the process boundary; an unpicklable field is a silent death.

    If a cv2 object, a lambda or an open file leaks into the child, the process dies
    without leaving anything on the queue and the window says "measuring" for ever. In a
    test it raises an explicit error.
    """
    import numpy as np

    packet = _fake_preview(
        annotated_frame_bgr=np.zeros((4, 4, 3), dtype=np.uint8)
    )
    restored = pickle.loads(pickle.dumps(packet))

    assert restored.pose_name == packet.pose_name
    assert restored.hole_candidates == packet.hole_candidates
    assert restored.annotated_frame_bgr.shape == (4, 4, 3)


def test_preview_text_gives_rejected_candidate_size() -> None:
    """The reason PR 4 exists: saying "no plate" is not enough, the cause has to be told.

    ui/form.py: if the plate size is typed as 12 instead of 0.12, the detector cannot
    pass the area filter and "the reason is never told to the operator".
    """
    from ui.teaching_window import TeachingWindow

    text = TeachingWindow._preview_text(
        _fake_preview(
            plate_found=False, largest_candidate_edges_m=(0.120, 0.080)
        )
    )

    assert "not found" in text
    # Millimetres on screen (ui/form.py), not metres.
    assert "120x80 mm" in text


def test_preview_text_differs_without_contours() -> None:
    """With no candidate at all a size comparison is meaningless; the cause is another."""
    from ui.teaching_window import TeachingWindow

    text = TeachingWindow._preview_text(
        _fake_preview(plate_found=False, largest_candidate_edges_m=None)
    )

    assert "not found" in text
    assert "mm" not in text


def test_diagnostics_line_uses_operator_units() -> None:
    """Millimetres and percent on screen; metres and ratio in the core.

    And no threshold: a limit saying "saturation too high" is an unmeasured quality
    judgement and the subject of PR 3. PR 4 shows the number neutrally.
    """
    from ui.teaching_window import TeachingWindow

    text = TeachingWindow._diagnostics_text(
        _fake_preview(surface_brightness=174.0, saturation_ratio=0.004,
                        scale_m=0.000542)
    )

    assert "174" in text
    assert "0.4%" in text
    assert "0.542 mm/px" in text
    for forbidden in ("warning", "HIGH", "very high"):
        assert forbidden not in text, f"PR 4 must not judge quality: {forbidden}"


def test_detector_without_diagnostics_keeps_line() -> None:
    """Diagnostics are optional; with a detector that gives none the screen must not lie.
    """
    from ui.teaching_window import TeachingWindow

    text = TeachingWindow._diagnostics_text(
        _fake_preview(surface_brightness=None, saturation_ratio=None, scale_m=None)
    )
    assert "no diagnostics" in text


@requires_qt
def test_bgr_qimage_channel_order_correct(application) -> None:
    """A pure blue BGR frame must look blue on screen.

    A channel swap is the error no other test catches and a human sees at a glance: red
    and blue change places and everything seems to work.
    """
    import numpy as np

    from ui.teaching_window import make_pixmap

    # In BGR order (255, 0, 0) = blue (driver/camera.py).
    frame = np.zeros((2, 2, 3), dtype=np.uint8)
    frame[:, :, 0] = 255

    color = make_pixmap(frame).toImage().pixelColor(0, 0)

    assert (color.red(), color.green(), color.blue()) == (0, 0, 255)


@requires_qt
def test_invalid_form_does_not_start_preview(window_obj) -> None:
    """The preview moves the arm too; validation must come before it."""
    from ui.teaching_window import PAGE_DECLARATION

    assert window_obj.start_preview() is False
    assert window_obj.page() == PAGE_DECLARATION
    assert window_obj._worker is None, "a measurement process was spawned for an invalid form"


@requires_qt
def test_preview_page_shows_frame_and_diagnostics(window_obj) -> None:
    """The slot is called directly: no process, no camera, no render."""
    import numpy as np

    from ui.teaching_window import PAGE_PREVIEW

    window_obj.show_preview(
        _fake_preview(annotated_frame_bgr=np.zeros((8, 8, 3), dtype=np.uint8))
    )

    assert window_obj.page() == PAGE_PREVIEW
    assert window_obj._frame_view_widget.has_frame()
    assert "174" in window_obj._diagnostics_label.text()


@requires_qt
def test_failure_shows_last_frame(window_obj) -> None:
    """When the measurement fails the operator must see the frame, not only the reason code.

    The screen used to say "measurement failed: no_plate" and go back to the declaration
    page; the operator ran the seven second measurement again without knowing whether
    framing, light or declaration was wrong.
    """
    import numpy as np

    from ui.teaching_window import PAGE_PREVIEW

    window_obj._show_error(
        "no_plate",
        _fake_preview(
            annotated_frame_bgr=np.zeros((8, 8, 3), dtype=np.uint8),
            plate_found=False,
            largest_candidate_edges_m=(0.120, 0.080),
        ),
    )

    assert window_obj.page() == PAGE_PREVIEW
    assert window_obj._frame_view_widget.has_frame()
    assert "120x80 mm" in window_obj._preview_status.text()


@requires_qt
def test_error_without_frame_returns_to_declaration(window_obj) -> None:
    """On the cancel and "process died" paths there is no frame to show.

    An empty image area would read as "the camera sees nothing", while the camera never
    looked.
    """
    from ui.teaching_window import PAGE_DECLARATION

    window_obj._show_error("measurement cancelled", None)

    assert window_obj.page() == PAGE_DECLARATION
    assert not window_obj._frame_view_widget.has_frame()


# --- worker: staged stopping (phase 18 PR 5) ------------------------------
#
# The stopping logic of the worker sends no Qt signals, it only holds state, so it can
# be tested without opening a window. Two decisions are tested: does a stale stop
# poison the next request, and does a soft stop left unanswered escalate to force.


def _worker(vision_cfg):
    """A worker that can be built without Qt; no process is spawned since `run()` is not called."""
    from ui.worker import MeasurementWorker

    return MeasurementWorker({}, {}, vision_cfg)


def _release_worker(worker) -> None:
    """Releases the worker's request queue: `close()` alone is not enough.

    Measured (2026-10-22): these tests write requests to the queue (`worker.measure(...)`)
    but since the process never starts nobody reads them. `close()` does not drop the
    buffer, it tries to drain it in the background; when the queue is garbage collected
    the feeder thread writes into a closed pipe and an ownerless `BrokenPipeError` trace
    is printed into the pytest output, under the line of whatever other test is running
    at that moment. Confirmed with a ten line reproduction: a queue written to, not
    read and closed without `cancel_join_thread` does this every time, even with no
    child process at all.

    The trace did not show for a long time because the timing of garbage collection was
    down to chance; adding the tests of phase 19 Q1a made it visible on every full run.
    Dropping the buffer is right here: the process never started and the request has
    nowhere to go.
    """
    worker._request_queue.cancel_join_thread()
    worker._request_queue.close()


@requires_qt
def test_sending_request_clears_stale_stop(vision_cfg) -> None:
    """Pressing "Measure" after a stopped measurement must measure again.

    If the event stayed set, the new measurement would stop at the first motion poll and
    the operator would see nothing happen although they pressed the button.
    """
    worker = _worker(vision_cfg)
    try:
        worker.halt()
        assert worker._stop_signal.is_set()

        worker.measure(declaration=None)

        assert not worker._stop_signal.is_set(), "a stale stop was carried over to the new request"
        assert worker._stop_started_s is None
    finally:
        _release_worker(worker)


@requires_qt
def test_stop_not_escalated_before_budget(vision_cfg) -> None:
    """The arm may be stopping; terminating before the budget runs out would kill the
    connection needlessly.
    """
    worker = _worker(vision_cfg)
    try:
        worker.halt()
        assert not worker._should_force_stop()
    finally:
        _release_worker(worker)


@requires_qt
def test_unanswered_stop_escalates_to_force(vision_cfg) -> None:
    """In the middle of a camera render (565 ms) the gate cannot be polled; with a hung
    driver the soft stop may never answer.
    """
    import time

    worker = _worker(vision_cfg)
    try:
        worker.halt()
        # The deadline is read from the monotonic clock, not from a per message counter: a
        # hung measurement that keeps reporting progress must not be able to extend the
        # budget.
        worker._stop_started_s = time.monotonic() - (
            worker._max_stop_s + 1.0
        )
        assert worker._should_force_stop()
    finally:
        _release_worker(worker)


@requires_qt
def test_no_force_without_stop_request(vision_cfg) -> None:
    """A worker waiting idle must not terminate itself."""
    worker = _worker(vision_cfg)
    try:
        assert worker._stop_started_s is None
        assert not worker._should_force_stop()
    finally:
        _release_worker(worker)


@requires_qt
def test_reply_clears_stop_deadline(vision_cfg) -> None:
    """A final answer arrived from the child: the stop took hold or the job finished."""
    worker = _worker(vision_cfg)
    try:
        worker.halt()
        worker._clear_pending()
        assert worker._stop_started_s is None
    finally:
        _release_worker(worker)


# --- worker: the timeout is the total duration (phase 18 PR 6b) ----------
#
# Until 2026-09-25 the counter was reset on every message: the setting said "if the
# measurement does not finish within this time", while the code did "if there is this
# much silence between two messages". With 12 progress messages the real ceiling was
# ~720 seconds.


@requires_qt
def test_request_sets_total_deadline(vision_cfg) -> None:
    """The deadline starts when the button is pressed, not at the first answer.

    The cost of setup (arm + URDF + camera + scene) is inside this budget too; left
    outside, a measurement hanging in setup would never time out.
    """
    import time

    worker = _worker(vision_cfg)
    try:
        assert worker._deadline_s is None
        before = time.monotonic()
        worker.measure(declaration=None)

        assert worker._deadline_s is not None
        budget = worker._deadline_s - before
        assert budget == pytest.approx(worker._max_measurement_s, abs=0.5)
    finally:
        _release_worker(worker)


@requires_qt
def test_preview_budget_separate_from_measurement(vision_cfg) -> None:
    """A preview is one pose, one frame; waiting 60 seconds would make a hang invisible."""
    import time

    worker = _worker(vision_cfg)
    try:
        before = time.monotonic()
        worker.preview_request(declaration=None)

        budget = worker._deadline_s - before
        assert budget == pytest.approx(worker._max_preview_s, abs=0.5)
        assert worker._max_preview_s < worker._max_measurement_s
    finally:
        _release_worker(worker)


@requires_qt
def test_progress_messages_do_not_extend_total_time(vision_cfg, monkeypatch) -> None:
    """The real flaw 6b fixed: a hung measurement reporting progress never stopped.

    The queue keeps giving progress messages, so the pump never enters the empty queue
    branch. If the limit were only checked there, this measurement would run for ever.
    """
    from ui import measurement_process
    from ui import worker as worker_module

    class _EndlessProgress:
        def get(self, timeout=None):
            return (measurement_process.MESSAGE_PROGRESS, "scan_center", 1, 3)

    worker = _worker(vision_cfg)
    errors = []
    worker.failed.connect(lambda message, _extra: errors.append(message))
    try:
        worker.measure(declaration=None)
        # The clock is moved past the budget; the queue is still producing progress.
        deadline_value = worker._deadline_s
        monkeypatch.setattr(
            worker_module.time, "monotonic", lambda: deadline_value + 1.0
        )

        worker._drain_queue(_EndlessProgress())

        assert errors, "a stuck measurement that reports progress never stopped"
        assert "total" in errors[0]
    finally:
        _release_worker(worker)


@requires_qt
def test_no_pending_no_timeout(vision_cfg) -> None:
    """A window waiting idle must not say "the measurement did not finish" after 60 seconds."""
    worker = _worker(vision_cfg)
    try:
        assert worker._deadline_s is None
        assert not worker._expired()
    finally:
        _release_worker(worker)


@requires_qt
def test_reply_clears_total_deadline(vision_cfg) -> None:
    """The final answer arrived: there is no pending job and no time to count."""
    worker = _worker(vision_cfg)
    try:
        worker.measure(declaration=None)
        worker._clear_pending()
        assert worker._deadline_s is None
    finally:
        _release_worker(worker)


# --- rejection without holes: no empty table (phase 18 PR 5) -------------


def _rejection_without_holes(reason: str):
    """`no_plate`, `yaw_out_of_range` and `stopped_by_operator` return like this.

    `skills/teaching._rejected` builds a `MeasurementResult` without producing any hole;
    in that case the approval page showed an empty table and an empty drawing.
    """
    return core.MeasurementResult(
        accepted=False,
        reason=reason,
        teaching=teaching_logic.TeachingResult(valid=False, reason=reason),
    )


@requires_qt
def test_rejection_without_holes_shows_frame(window_obj) -> None:
    """The place to look is the frame, not the table: there are no numbers there."""
    import numpy as np

    from ui.teaching_window import PAGE_PREVIEW

    window_obj.show_result(
        _rejection_without_holes("no_plate"),
        _fake_preview(
            annotated_frame_bgr=np.zeros((8, 8, 3), dtype=np.uint8),
            plate_found=False,
            largest_candidate_edges_m=(0.120, 0.080),
        ),
    )

    assert window_obj.page() == PAGE_PREVIEW
    assert window_obj._frame_view_widget.has_frame()
    assert window_obj.save() is None, "a rejected measurement stayed writable"


@requires_qt
def test_stopped_measurement_states_reason(window_obj) -> None:
    """A reason code such as `stopped_by_operator` must not show on screen.

    The reason constants are the contract of the skill layer; turning them into a
    sentence is the job of presentation (the rule of skills/gate.py).
    """
    import numpy as np

    window_obj.show_result(
        _rejection_without_holes("stopped_by_operator"),
        _fake_preview(annotated_frame_bgr=np.zeros((8, 8, 3), dtype=np.uint8)),
    )

    text = window_obj._preview_status.text()
    assert "stopped_by_operator" not in text, "a raw reason code leaked to the screen"
    assert "stopped" in text.lower()
    # The most important part: since the connection is alive, trying again is cheap.
    assert "again" in text.lower()


@requires_qt
def test_rejection_without_holes_or_frame_returns_to_declaration(window_obj) -> None:
    """With no frame to show, no empty image area is left."""
    from ui.teaching_window import PAGE_DECLARATION

    window_obj.show_result(_rejection_without_holes("no_plate"), None)

    assert window_obj.page() == PAGE_DECLARATION
    assert not window_obj._frame_view_widget.has_frame()


@requires_qt
def test_rejection_with_holes_stays_on_approval(window_obj) -> None:
    """A result rejected at a threshold but measured has numbers worth looking at.

    `spread_too_large` is exactly that: the holes were measured, their spread is in the
    table and those numbers are what the operator needs to see.
    """
    from ui.teaching_window import PAGE_APPROVAL

    window_obj.show_result(_measurement_result(accepted=False, spread_m=0.002))

    assert window_obj.page() == PAGE_APPROVAL
    assert window_obj.table.rowCount() == 3
    assert not window_obj.save_button.isEnabled()


# --- plate size cross check, on screen (phase 18 PR 5) -------------------


def _size_warning(state: str, declared_mm=(12.0, 8.0), measured_mm=(120.0, 80.0),
                   ratio: float = 10.0):
    return core.SizeWarning(
        state=state, declared_mm=declared_mm, measured_mm=measured_mm, ratio=ratio
    )


def _preview_with_edges(warning):
    return _fake_preview(
        plate_found=False,
        largest_candidate_edges_m=(0.120, 0.080),
        size_warning=warning,
    )


@requires_qt
def test_decimal_slip_named_on_screen(window_obj) -> None:
    """This sentence is why PR 5 exists.

    Since 2026-09-09 ui/form.py had said: if 12 is typed instead of 0.12, "the reason is
    never told to the operator".
    """
    text = window_obj._preview_text(
        _preview_with_edges(_size_warning(core.SIZE_DECIMAL_SLIP))
    )

    assert "Decimal slip" in text
    assert "120x80 mm" in text, "the size of the found contour was lost"
    assert "12x8 mm" in text, "the declaration is not on screen"
    assert "smaller" in text, "the direction of the slip is not stated"
    assert "millimetres" in text


@requires_qt
def test_reverse_slip_says_larger(window_obj) -> None:
    text = window_obj._preview_text(
        _preview_with_edges(
            _size_warning(
                core.SIZE_DECIMAL_SLIP,
                declared_mm=(120.0, 80.0),
                measured_mm=(12.0, 8.0),
                ratio=0.1,
            )
        )
    )
    assert "larger" in text


@requires_qt
def test_matching_declaration_sends_operator_to_framing(window_obj) -> None:
    """Ruling the size out is as valuable as saying it is wrong: otherwise the operator
    keeps trying to correct a number that is already right.
    """
    text = window_obj._preview_text(
        _preview_with_edges(_size_warning(core.SIZE_MATCHES, ratio=1.0))
    )

    assert "matches this" in text
    assert "problem is not the dimensions" in text
    assert "frame" in text.lower() or "light" in text.lower()


@requires_qt
def test_without_cross_check_old_text_kept(window_obj) -> None:
    """Without diagnostics the warning stays None; the screen must not go quiet.
    """
    text = window_obj._preview_text(_preview_with_edges(None))

    assert "Plate not found" in text
    assert "120x80 mm" in text


@requires_qt
def test_size_warning_crosses_process_boundary() -> None:
    """`SizeWarning` is produced in the child process and goes through the queue.

    If it could not be pickled, the process would die leaving nothing on the queue and
    the window would stay on the "measuring" screen for ever.
    """
    import pickle

    packet = _preview_with_edges(_size_warning(core.SIZE_DECIMAL_SLIP))
    restored = pickle.loads(pickle.dumps(packet))

    assert restored.size_warning.state == core.SIZE_DECIMAL_SLIP
    assert restored.size_warning.measured_mm == (120.0, 80.0)


# --- overwriting, on screen (phase 18 PR 5) -------------------------------


def _declaration():
    """The valid declaration the approval screen needs."""
    from common import settings

    kinds = core.hole_kinds(settings.load("vision.yaml"))
    declaration, errors = form.build_declaration(_texts(), kinds, "screw", True)
    assert not errors, errors
    return declaration



@requires_qt
def test_existing_recipe_not_written_on_first_click(window_obj, monkeypatch, tmp_path) -> None:
    """Losing a reference recipe cannot be undone; until 2026-09-24 this screen erased it
    silently.
    """
    path = tmp_path / "already_exists.yaml"
    path.write_text("hand written\n", encoding="utf-8")
    monkeypatch.setattr(core, "output_path", lambda name: path)

    window_obj._declaration = _declaration()
    window_obj.show_result(_measurement_result())

    assert window_obj.save() is None, "wrote on the first click"
    assert path.read_text(encoding="utf-8") == "hand written\n"
    assert window_obj.overwrite_button.isVisible() or window_obj.isHidden()
    assert window_obj.written_path is None


@requires_qt
def test_confirm_writes_and_gives_backup_path(
    window_obj, monkeypatch, tmp_path
) -> None:
    path = tmp_path / "already_exists.yaml"
    path.write_text("hand written\n", encoding="utf-8")
    monkeypatch.setattr(core, "output_path", lambda name: path)

    window_obj._declaration = _declaration()
    window_obj.show_result(_measurement_result())
    window_obj.save()

    written = window_obj._overwrite()

    assert written == path
    assert core.backup_path(path).read_text(encoding="utf-8") == "hand written\n"
    assert "Old file" in window_obj.warning_label.text()
    assert core.backup_path(path).name in window_obj.warning_label.text()


@requires_qt
def test_new_name_written_on_single_click(window_obj, monkeypatch, tmp_path) -> None:
    """The protection must not force a second click for a file that does not exist: asking
    for approval on every save makes approval meaningless.
    """
    path = tmp_path / "new.yaml"
    monkeypatch.setattr(core, "output_path", lambda name: path)

    window_obj._declaration = _declaration()
    window_obj.show_result(_measurement_result())

    assert window_obj.save() == path
    assert path.exists()
    assert not core.backup_path(path).exists()


@requires_qt
def test_hand_written_recipe_warns_harder(window_obj) -> None:
    """What would be lost is different: a hand written recipe may contain sections teaching
    does not produce (`simulation`), and the scenario would not run again.
    """
    taught = window_obj._overwrite_text("x", core.RECIPE_TAUGHT)
    by_hand = window_obj._overwrite_text("x", core.RECIPE_HAND_WRITTEN)

    assert "Warning" not in taught
    assert "Warning" in by_hand
    assert "simulation" in by_hand
    for text in (taught, by_hand):
        assert ".bak" in text, "the backup path is not mentioned"


@requires_qt
def test_declaration_page_flags_existing_name_early(window_obj) -> None:
    """The half that prevents the wrong choice: changing the name after running the
    measurement and reaching the approval screen throws ten minutes away.
    """
    assert window_obj._name_note_text("") == ""
    assert window_obj._name_note_text("no_such_part") == ""

    taught = window_obj._name_note_text("plate_taught")
    assert "already been taught" in taught
    assert "backed up" in taught

    by_hand = window_obj._name_note_text("plate")
    assert "hand-written" in by_hand
    assert "simulation" in by_hand


@requires_qt
def test_name_change_updates_note(window_obj) -> None:
    """The note must appear while typing, not at validation."""
    window_obj._boxes[form.NAME].setText("plate")
    assert "hand-written" in window_obj._name_note.text()

    window_obj._boxes[form.NAME].setText("no_such_part")
    assert window_obj._name_note.text() == ""


@requires_qt
def test_invalid_name_while_typing_does_not_crash(window_obj) -> None:
    """The note is produced while the operator is typing, so the name may be half done.

    Since phase 18 PR 6e the core validates the name and `output_path` raises on an
    invalid one. If it were not caught here, an operator typing "plate/" would see a
    crashed window instead of a warning.
    """
    window_obj._boxes[form.NAME].setText("plate/sub")

    note_text = window_obj._name_note.text()
    assert form.ERROR_NAME_FORMAT in note_text


@requires_qt
def test_new_result_clears_overwrite_button(
    window_obj, monkeypatch, tmp_path
) -> None:
    """A button left from the last measurement would be taken as approval of the current result.
    """
    path = tmp_path / "already_exists.yaml"
    path.write_text("x\n", encoding="utf-8")
    monkeypatch.setattr(core, "output_path", lambda name: path)

    window_obj._declaration = _declaration()
    window_obj.show_result(_measurement_result())
    window_obj.save()

    window_obj.show_result(_measurement_result())

    assert not window_obj.overwrite_button.isVisible()


# --- symmetry shadow and bulk type assignment (phase 18 PR 5) -------------


@requires_qt
def test_symmetry_warning_draws_shadow(window_obj) -> None:
    """Since 2026-09-09 the warning had been text only, and the text described the
    ambiguity without showing it.
    """
    window_obj._declaration = _declaration()

    window_obj.show_result(_measurement_result(symmetry=True))
    assert window_obj._drawing._reflections, "no reflection in the shadow drawing"

    window_obj.show_result(_measurement_result(symmetry=False))
    assert not window_obj._drawing._reflections, "a shadow was drawn without a warning"


@requires_qt
def test_shadow_uses_decision_numbers(window_obj) -> None:
    """Computed separately, the warning could say "symmetric" while the drawing showed two
    sets that do not coincide, and the operator would not know which to believe.
    """
    result = _measurement_result(symmetry=True)
    window_obj._declaration = _declaration()
    window_obj.show_result(result)

    assert window_obj._drawing._reflections == teaching_logic.reflected_points(
        result.holes
    )


@requires_qt
def test_apply_all_changes_every_row(window_obj) -> None:
    window_obj._declaration = _declaration()
    window_obj.show_result(_measurement_result())

    window_obj._bulk_kind.setCurrentText("pin")
    window_obj.apply_to_all()

    selected_items = {name: k.currentText() for name, k in window_obj._kind_boxes.items()}
    assert set(selected_items.values()) == {"pin"}


@requires_qt
def test_apply_selected_changes_only_selected_row(window_obj) -> None:
    window_obj._declaration = _declaration()
    window_obj.show_result(_measurement_result())

    window_obj.table.selectRow(1)
    window_obj._bulk_kind.setCurrentText("through")
    window_obj.apply_to_selected()

    assert window_obj._kind_boxes["hole_1"].currentText() == "through"
    assert window_obj._kind_boxes["hole_0"].currentText() != "through"
    assert window_obj._kind_boxes["hole_2"].currentText() != "through"


@requires_qt
def test_apply_selected_without_selection_changes_nothing(window_obj) -> None:
    """Treating an empty selection as "all" would silently change the whole table the
    moment the operator forgot to select a hole.
    """
    window_obj._declaration = _declaration()
    window_obj.show_result(_measurement_result())
    previous = {name: k.currentText() for name, k in window_obj._kind_boxes.items()}

    window_obj.table.clearSelection()
    window_obj._bulk_kind.setCurrentText("pin")
    window_obj.apply_to_selected()

    assert {name: k.currentText() for name, k in window_obj._kind_boxes.items()} == previous


@requires_qt
def test_selection_on_drawing_selects_table_row(window_obj) -> None:
    """With 20 holes the operator looks at the pattern, not at the table."""
    window_obj._declaration = _declaration()
    window_obj.show_result(_measurement_result())

    window_obj._selected_from_drawing("hole_2")

    assert window_obj._selected_holes() == ["hole_2"]


@requires_qt
def test_table_selection_reflected_on_drawing(window_obj) -> None:
    """The link goes both ways: the selected hole must be marked in the drawing too."""
    window_obj._declaration = _declaration()
    window_obj.show_result(_measurement_result())

    window_obj.table.selectRow(0)

    assert window_obj._drawing._selected_names == frozenset({"hole_0"})


@requires_qt
def test_bulk_assignment_reaches_recipe(window_obj, monkeypatch, tmp_path) -> None:
    """End to end: a bulk selection must be written to the file through `form.assign_kinds`."""
    path = tmp_path / "bulk.yaml"
    monkeypatch.setattr(core, "output_path", lambda name: path)

    window_obj._declaration = _declaration()
    window_obj.show_result(_measurement_result())
    window_obj._bulk_kind.setCurrentText("pin")
    window_obj.apply_to_all()
    window_obj.save()

    import yaml

    recipe = yaml.safe_load(path.read_text(encoding="utf-8"))
    kinds = {
        hole["name"]: hole["kind"]
        for hole in recipe["part"]["holes"]["extra_holes"]
    }
    assert set(kinds.values()) == {"pin"}


@requires_qt
def test_shadow_drawn_larger_than_hole_circle(window_obj) -> None:
    """The shadow was drawn with the same radius and did not show.

    The reason is the warning itself: if the pattern is symmetric, the reflections land
    exactly on the measured holes and the solid circle hides the dashed one, so the very
    thing to be shown (the two sets coinciding) made it invisible. Found by looking at
    the produced screenshot.
    """
    assert window_obj._drawing._SHADOW_FACTOR > 1.0, (
        "the shadow is the same size as the hole circle: invisible on a symmetric pattern"
    )


@requires_qt
def test_symmetric_pattern_reflections_land_on_holes(window_obj) -> None:
    """This is the claim of the warning: every hole sits on a reflection.

    If the drawing shows it, the numbers must say it too; if they diverge, the operator
    does not know which to believe.
    """
    import math

    result = _measurement_result(symmetry=True)
    window_obj._declaration = _declaration()
    window_obj.show_result(result)

    for reflection in window_obj._drawing._reflections:
        nearest = min(
            math.dist(hole.center_xy_in_part_m, reflection)
            for hole in result.holes
        )
        assert nearest < 0.003, "the reflection sits on no hole"


# --- embedding in the operator screen: busy state, close, saved -----------


@requires_qt
def test_busy_signal_on_at_start_off_at_result(window_obj) -> None:
    events: list[bool] = []
    window_obj.busy_changed.connect(events.append)

    class _Worker:
        def isRunning(self) -> bool:  # noqa: N802 - Qt name
            return True

        def measure(self, declaration) -> None:
            pass

    window_obj._worker = _Worker()
    window_obj._read_declaration = lambda: _declaration()  # form validation is not this test's job
    assert window_obj.start_measurement()
    assert window_obj.is_busy() and events == [True]

    window_obj.show_result(_measurement_result())
    assert not window_obj.is_busy() and events == [True, False]


@requires_qt
def test_busy_signal_off_on_error_and_stop(window_obj) -> None:
    events: list[bool] = []
    window_obj._set_busy(True)
    window_obj.busy_changed.connect(events.append)
    window_obj._show_error("no camera")
    assert events == [False]
    # The same value is not emitted again.
    window_obj._show_error("no camera")
    assert events == [False]


@requires_qt
def test_close_shuts_worker_and_clears_busy(window_obj) -> None:
    class _Worker:
        def __init__(self) -> None:
            self.was_closed = False

        def isRunning(self) -> bool:  # noqa: N802 - Qt name
            return True

        def shut_down(self) -> None:
            self.was_closed = True

        def wait(self, ms: int = 0) -> bool:
            return True

    worker = _Worker()
    window_obj._worker = worker
    window_obj._set_busy(True)
    window_obj.shut_down()
    assert worker.was_closed
    assert window_obj._worker is None
    assert not window_obj.is_busy()


@requires_qt
def test_saved_signal_carries_written_path(window_obj, monkeypatch, tmp_path) -> None:
    path = tmp_path / "new.yaml"
    monkeypatch.setattr(core, "output_path", lambda name: path)
    incoming: list = []
    window_obj.recipe_saved.connect(incoming.append)

    window_obj._declaration = _declaration()
    window_obj.show_result(_measurement_result())
    assert window_obj.save() == path
    assert incoming == [path]
