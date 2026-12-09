"""Tests of the operator screen (PROJECT.md §2 item 7, phase C).

The tests do not render: skills/summary.py and vision/drawing.py are pure modules,
one consumes a result object and produces numbers, the other takes an array and
returns an array. The simulator is opened only in the `--save` end to end test.

What is protected is not a number but a boundary: the screen shows only numbers
that can also be obtained in a real cell. The total error (distance of the tip from
the true hole centre) comes from sim/scene.py and does not exist in a real cell.
"""

from __future__ import annotations

import ast
import math
import pathlib
import re

import numpy as np
import pytest

from app import screen as screen_module
from common import settings
from driver.base import Pose
from skills import guard as guard_module
from skills import summary as summary_module
from skills.cycle import RoundResult, TourRecord
from skills.results import (
    REASON_IK_UNSOLVABLE,
    REASON_NO_DETECTION,
    REASON_OK,
    ScanResult,
    TouchResult,
    TourResult,
)
from skills.targets import REASON_FILLED, REASON_KIND_NOT_TARGET, Skipped, Target
from vision import drawing
from vision.detector import KIND_HOLE, STATE_EMPTY, Detection
from vision.matcher import Fit, MatchedHole

_REPO_ROOT = pathlib.Path(__file__).resolve().parent.parent


# --- fake data -----------------------------------------------------------


def _pose(x: float, y: float, z: float = 0.306) -> Pose:
    return Pose(position_m=(x, y, z), orientation_quat=(0.0, 0.0, 0.0, 1.0))


def _detection(x: float, y: float) -> Detection:
    return Detection(
        kind=KIND_HOLE,
        pose_in_world=_pose(x, y),
        confidence=0.9,
        attributes={"status": STATE_EMPTY, "diameter_m": 0.012},
    )


class _FakeHole:
    """Smallest object standing in for HoleModel: MatchedHole only reads the name."""

    def __init__(self, name: str) -> None:
        self.name = name


def _fit(matched_count: int = 6, **changes) -> Fit:
    default = {
        "part_pose_in_world": _pose(0.55, 0.0),
        "matches": tuple(
            MatchedHole(_FakeHole(f"screw_{i}"), _detection(0.55 + i * 0.01, 0.0), 0.0001)
            for i in range(matched_count)
        ),
        "missing_model_holes": (),
        "unmatched_detections": (),
        "residual_rms_m": 0.000103,
        "ambiguous": False,
        "valid": True,
        "reason": REASON_OK,
    }
    default.update(changes)
    return Fit(**default)


def _scan(success: bool = True, **changes) -> ScanResult:
    default = {
        "success": success,
        "reason": REASON_OK if success else REASON_NO_DETECTION,
        "targets": (
            Target("screw_0", _pose(0.55, 0.0), 0.9),
            Target("screw_1", _pose(0.56, 0.0), 0.9),
        ),
        "skipped_items": (
            Skipped("screw_2", REASON_FILLED),
            Skipped("pin_0", REASON_KIND_NOT_TARGET),
        ),
        "used_scan_pose": "scan_center",
        "tried_pose_count": 1,
        "pose_fit": _fit(),
        "duration_s": 3.0,
    }
    default.update(changes)
    return ScanResult(**default)


def _touch_record(success: bool = True, error_m: float = 0.00008) -> TouchResult:
    return TouchResult(
        success=success,
        reason=REASON_OK if success else REASON_IK_UNSOLVABLE,
        model_name="screw_0",
        target_pose_in_world=_pose(0.55, 0.0),
        tip_pose_in_world=_pose(0.55, 0.0),
        error_m=error_m,
        duration_s=2.04,
    )


def _round(completed: bool = True, touches=None, scan=None) -> RoundResult:
    scan = scan or _scan()
    touches = touches if touches is not None else (_touch_record(), _touch_record())
    return RoundResult(
        completed=completed,
        round_duration_s=12.06,
        tours=(
            TourRecord(
                scan=scan,
                tour=TourResult(
                    success=True,
                    reason=REASON_OK,
                    touches=tuple(touches),
                    failed_count=sum(1 for d in touches if not d.success),
                    duration_s=6.15,
                ),
            ),
        ),
    )


# --- what §2 item 7 asks for ---------------------------------------------


def test_summary_produces_section7_numbers() -> None:
    """Found, processed, skipped + reason, mean error, cycle time."""
    summary = summary_module.summarize(_round())

    assert summary.found_holes == 6
    assert summary.processed == 2
    assert summary.skipped_count() == 2
    assert dict(summary.reasons) == {REASON_FILLED: 1, REASON_KIND_NOT_TARGET: 1}
    assert summary.mean_error_mm == pytest.approx(0.08, abs=1e-6)
    assert summary.round_duration_s == pytest.approx(12.06)
    assert summary.time_per_hole_s == pytest.approx(2.04)


def test_skip_reason_carried() -> None:
    """"Skipped and why": if the reason is lost, item 7 is not met."""
    summary = summary_module.summarize(_round())
    assert dict(summary.skipped_items) == {
        "screw_2": REASON_FILLED,
        "pin_0": REASON_KIND_NOT_TARGET,
    }


def test_failed_descent_counted_with_reason() -> None:
    """A failed descent is counted with a reason too; it does not silently vanish."""
    summary = summary_module.summarize(
        _round(touches=(_touch_record(), _touch_record(success=False)))
    )

    assert summary.processed == 1
    assert summary.failed == 1
    assert summary.reasons[REASON_IK_UNSOLVABLE] == 1
    # The error of a failed descent must not mix into the mean: a point that was not
    # reached has no error, and adding it to the mean makes the number look good.
    assert summary.mean_error_mm == pytest.approx(0.08, abs=1e-6)


def test_summary_produced_when_scan_fails() -> None:
    """An empty screen raises "has the system frozen"; the reason must be told.

    Having no part on the table is an ordinary case, not a fault.
    """
    outcome = RoundResult(
        completed=False,
        round_duration_s=3.2,
        failed_scan=_scan(success=False, pose_fit=None, targets=(), skipped_items=()),
    )
    summary = summary_module.summarize(outcome)

    assert not summary.completed
    assert summary.reason == REASON_NO_DETECTION
    assert summary.found_holes == 0
    assert summary.mean_error_mm is None, "unmeasured and zero must not be confused"


def test_identity_ambiguity_shown() -> None:
    """An error that never shows in the error figure and ruins the part in production.

    If identity is ambiguous the arm may go to the neighbouring hole every round and
    the detection still comes out "close". If the operator does not see this, they have
    no way of noticing.
    """
    summary = summary_module.summarize(_round(scan=_scan(pose_fit=_fit(ambiguous=True))))
    assert summary.identity_ambiguous


def test_missing_and_unmatched_reported() -> None:
    """A hole in the model that was not found and a blob not in the model are counted separately."""
    summary = summary_module.summarize(
        _round(
            scan=_scan(
                pose_fit=_fit(
                    missing_model_holes=("screw_5",),
                    unmatched_detections=(_detection(0.60, 0.05),),
                )
            )
        )
    )
    assert summary.missing_holes == ("screw_5",)
    assert summary.unmatched_detection_count == 1


# --- boundary: the screen shows no truth bound number ---------------------


def test_summary_independent_of_true_position() -> None:
    """skills/summary.py must know neither sim/scene.py nor the part scene.

    The total error (tip ↔ true centre of the hole) is known only in simulation. If the
    screen showed it, half would stay empty in a real cell, where `part_scene` is None
    (common/factory.py).

    The source text is examined because a leaked dependency raises no error in
    simulation: the scene exists, the test stays green, and it crashes in a real cell.
    """
    for path in (_REPO_ROOT / "skills" / "summary.py", _REPO_ROOT / "vision" / "drawing.py"):
        tree = ast.parse(path.read_text(encoding="utf-8"))
        imported = set()
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                imported.update(name.name for name in node.names)
            elif isinstance(node, ast.ImportFrom) and node.module:
                imported.add(node.module)

        leaks = {name for name in imported if name.split(".")[0] == "sim"}
        assert not leaks, f"{path.name} depends on the simulation: {sorted(leaks)}"


def test_summary_has_no_total_error_field() -> None:
    """The summary object must have no field measured against the truth."""
    fields = set(summary_module.OperatorSummary.__dataclass_fields__)
    assert not {name for name in fields if "total" in name or "actual" in name}


def test_drawing_layer_knows_no_skills() -> None:
    """The vision/ layer must not import the skills/ layer (PROJECT.md §4).

    Layer direction: skill → vision. A reverse dependency breaks the diagram and ties
    the detector to the task.
    """
    tree = ast.parse((_REPO_ROOT / "vision" / "drawing.py").read_text(encoding="utf-8"))
    for node in ast.walk(tree):
        module_name = None
        if isinstance(node, ast.ImportFrom):
            module_name = node.module
        elif isinstance(node, ast.Import):
            module_name = node.names[0].name
        if module_name:
            assert module_name.split(".")[0] != "skill", (
                f"vision/drawing.py depends on skills: {module_name}"
            )


# --- drawing -------------------------------------------------------------


@pytest.fixture(scope="module")
def drawing_cfg() -> dict:
    return settings.get(settings.load("cell.yaml"), "operator")


@pytest.fixture(scope="module")
def intrinsics_of():
    from driver.camera import Intrinsics

    return Intrinsics(
        fx=600.0, fy=600.0, cx=320.0, cy=240.0,
        width=640, height=480, distortion=(0.0, 0.0, 0.0, 0.0, 0.0),
    )


def _empty_frame() -> np.ndarray:
    return np.zeros((480, 640, 3), dtype=np.uint8)


def test_drawing_keeps_source_frame(drawing_cfg, intrinsics_of) -> None:
    """The same frame must be usable for both drawing and measurement.

    If drawn in place, a detector processing that frame later would detect our own
    lines.
    """
    frame = _empty_frame()
    duplicate = frame.copy()

    drawing.draw_marks(
        frame,
        intrinsics_of,
        _pose(0.55, 0.0, 0.9),
        [drawing.Mark((0.55, 0.0, 0.3), "screw_0", drawing.CLASS_TARGET)],
        drawing_cfg,
    )
    assert np.array_equal(frame, duplicate), "the source frame was modified"


def test_mark_is_drawn_on_frame(drawing_cfg, intrinsics_of) -> None:
    camera_pose = Pose.from_rpy([0.55, 0.0, 0.9], [3.14159265, 0.0, 0.0])
    drawn_image = drawing.draw_marks(
        _empty_frame(),
        intrinsics_of,
        camera_pose,
        [drawing.Mark((0.55, 0.0, 0.3), "screw_0", drawing.CLASS_TARGET)],
        drawing_cfg,
    )
    assert drawn_image.any(), "nothing was drawn"


def test_mark_outside_frame_does_not_crash(drawing_cfg, intrinsics_of) -> None:
    """While the arm is moving a hole may be outside the frame; not an error."""
    camera_pose = Pose.from_rpy([0.55, 0.0, 0.9], [3.14159265, 0.0, 0.0])
    drawn_image = drawing.draw_marks(
        _empty_frame(),
        intrinsics_of,
        camera_pose,
        [
            drawing.Mark((0.55, 0.0, 5.0), "behind_camera", drawing.CLASS_TARGET),
            drawing.Mark((0.55, 0.0, 0.3), "visible", drawing.CLASS_TARGET),
        ],
        drawing_cfg,
    )
    assert drawn_image.shape == (480, 640, 3)


def test_empty_mark_list_keeps_frame(drawing_cfg, intrinsics_of) -> None:
    frame = _empty_frame()
    drawn_image = drawing.draw_marks(frame, intrinsics_of, _pose(0.55, 0.0, 0.9), [], drawing_cfg)
    assert np.array_equal(drawn_image, frame)


def test_overlapping_labels_separate(drawing_cfg, intrinsics_of) -> None:
    """Regression: the labels of two neighbouring holes overlapped almost entirely.

    The hole pitch is 70 mm, ~90 pixels on screen; a label is ~80 pixels. Neither was
    readable. Labels are now shifted down when they collide; an unreadable label is a
    label that does not exist.

    Criterion: the two labels must be drawn on different rows, that is, the vertical
    range covered by the drawn pixels is clearly wider than that of a single label.
    """
    camera_pose = Pose.from_rpy([0.55, 0.0, 0.9], [3.14159265, 0.0, 0.0])

    def vertical_scatter(marks) -> int:
        drawn_image = drawing.draw_marks(
            _empty_frame(), intrinsics_of, camera_pose, marks, drawing_cfg
        )
        lines = np.where(drawn_image.any(axis=(1, 2)))[0]
        return int(lines.max() - lines.min()) if lines.size else 0

    single = vertical_scatter([drawing.Mark((0.55, 0.0, 0.3), "screw_1_0", drawing.CLASS_TARGET)])
    pair = vertical_scatter(
        [
            drawing.Mark((0.55, 0.0, 0.3), "screw_1_0", drawing.CLASS_TARGET),
            drawing.Mark((0.5505, 0.0, 0.3), "screw_1_1", drawing.CLASS_TARGET),
        ]
    )
    assert pair > single, "overlapping labels were not separated"


def test_panel_lines_drawn(drawing_cfg) -> None:
    panel = drawing.draw_panel(
        480, [("holes found", "6"), ("", ""), ((
            "!ambiguous identity"
        ), (
            "present"
        ))], drawing_cfg, "plate"
    )
    assert panel.shape[0] == 480
    assert panel.shape[1] == int(settings.get(drawing_cfg, "panel_width_px"))
    assert panel.any()


def test_panel_overflow_does_not_crash(drawing_cfg) -> None:
    """When the panel is full the remaining rows are dropped quietly, without crashing."""
    panel = drawing.draw_panel(120, [(f"row_{i}", str(i)) for i in range(200)], drawing_cfg)
    assert panel.shape[0] == 120


# --- tool: end to end (renders, runs once) --------------------------------


def test_panel_save_produces_working_screen(tmp_path) -> None:
    """`--save` writes the screen to disk in a headless environment.

    The only end to end test of the tool. It is expensive (render) but needed: although
    the skill and drawing layers are tested separately, the bridge between them
    (turning the scan result into marks, the intrinsics of the camera, frame and pose
    belonging to the same instant) only runs here.

    In phase 11 it moved from `app/screen.py` to `app/panel.py`: the screen is no longer
    a script but a module. `--unchecked` is given because the start of session check
    depends on the calibration files under config/calib/; those are machine specific
    and not in the repository (.gitignore). A test depending on their presence would
    give a different result on a clean clone.

    It also tests the import chain. `app/screen.py` was once `app/operator.py` and
    shadowed the standard library module `operator`, crashing the interpreter while
    `argparse` loaded; only a test that really runs the tool catches such an error.
    """
    import cv2

    from app import panel as panel_tool

    path = tmp_path / "screen.png"
    exit_code = panel_tool.main(["--rounds", "1", "--unchecked", "--save", str(path)])
    assert exit_code == 0
    assert path.is_file(), "the screen file was not written"

    image = cv2.imread(str(path))
    assert image is not None, "the written file could not be read"

    cell_cfg = settings.load("cell.yaml")
    expected_width = (
        int(settings.get(cell_cfg, "camera.resolution.width"))
        + int(settings.get(cell_cfg, "operator.panel_width_px"))
    )
    assert image.shape[1] == expected_width, "image + panel width does not add up"
    # The panel may grow with the number of rows (vision/drawing.py); it never goes
    # below the image height.
    assert image.shape[0] >= int(settings.get(cell_cfg, "camera.resolution.height"))


def test_screen_module_is_not_a_script() -> None:
    """app/screen.py is a pure drawing module; the flow is in app/panel.py (phase 11).

    If the split is undone there are two doors and the operator does not know which to
    open; that was exactly the gap §10 closed.
    """
    from app import screen as screen_module

    assert not hasattr(screen_module, "main")
    source = (_REPO_ROOT / "app" / "screen.py").read_text(encoding="utf-8")
    assert "import cv2" not in source, "the drawing module must not open a window"
    assert "__main__" not in source


def test_panel_lines_public_in_screen_module() -> None:
    """The three functions the panel uses must stand under public names."""
    from app import screen as screen_module

    for name in ("draw_screen", "panel_lines", "marks"):
        assert hasattr(screen_module, name), name


# --- polygon: the plate contour (phase 18 PR 4) ---------------------------
#
# The plate is in the middle of the frame, on a plane 0.6 m below the camera: the same
# geometry the existing drawing tests use.

# `_pose` has identity orientation, so it looks along +Z (up) and the plate below
# stays behind the camera. That is why the drawing tests build the pose explicitly.
def _camera_down() -> Pose:
    return Pose.from_rpy([0.55, 0.0, 0.9], [3.14159265, 0.0, 0.0])


_PLATE_CORNERS = (
    (0.49, -0.04, 0.3), (0.61, -0.04, 0.3),
    (0.61, 0.04, 0.3), (0.49, 0.04, 0.3),
)


def test_polygon_drawn_on_frame(drawing_cfg, intrinsics_of) -> None:
    """The plate contour must be drawn without spoiling the source frame."""
    frame = _empty_frame()
    duplicate = frame.copy()
    polygon = drawing.Polygon(_PLATE_CORNERS, "plate", drawing.CLASS_PLATE)

    drawn_image = drawing.draw_marks(
        frame, intrinsics_of, _camera_down(), (), drawing_cfg,
        polygons=(polygon,),
    )

    assert drawn_image.any(), "the polygon was not drawn at all"
    assert np.array_equal(frame, duplicate), "the source frame was modified in place"


def test_polygon_skipped_if_any_corner_drops(drawing_cfg, intrinsics_of) -> None:
    """A polygon with one corner outside the frame must be skipped entirely.

    With marks a missing point is skipped quietly, and rightly: a lost mark only loses
    itself. With a polygon the same would be wrong: a quadrilateral built from three
    corners says the plate is lying in a shape it is not in. Not showing incomplete
    information is better than showing wrong information.
    """
    frame = _empty_frame()
    # The last corner is behind the camera (camera z = 0.9, looking down).
    missing = drawing.Polygon(
        _PLATE_CORNERS[:3] + ((0.49, 0.04, 5.0),),
        "plate",
        drawing.CLASS_PLATE,
    )

    drawn_image = drawing.draw_marks(
        frame, intrinsics_of, _camera_down(), (), drawing_cfg,
        polygons=(missing,),
    )

    assert not drawn_image.any(), "a polygon with a missing corner was drawn anyway"


def test_preview_class_colors_in_config(drawing_cfg) -> None:
    """If a new class is added and its colour forgotten, drawing blows up at run time.

    `_color` turns the class name directly into a settings key; the contract is implicit
    and this test makes it explicit.
    """
    for category in (drawing.CLASS_PLATE, drawing.CLASS_CANDIDATE):
        color = drawing._color(drawing_cfg, category)
        assert len(color) == 3
        assert all(0 <= component <= 255 for component in color)


# --- collision guard: does the operator see it ----------------------------
#
# Until 2026-10-20 the word "guard" never appeared on the operator screen: zero
# matches in `app/panel.py`, `app/screen.py`, `skills/summary.py` and
# `app/session.py`. In a cell whose `collision:` block was deleted or misnamed every
# motion ran unguarded and the panel looked exactly the same. The gap was not in
# presentation but in the data layer: `OperatorSummary` had no guard field.


class _FakeGuard:
    """Smallest object standing in for `Guard`: `summary()` only reads four counters.

    Building a real `Guard` needs the URDF, the collision model and the furniture;
    what is measured is that the counters are carried into the summary correctly.
    """

    def __init__(
        self,
        checked: int = 40,
        rejected_count: int = 0,
        tightest_m: float = 0.0085,
        pair: str = "tip_vs_plate",
    ) -> None:
        self.checked_moves = checked
        self.rejected_moves = rejected_count
        self.observed_tightest_m = tightest_m
        self.observed_tightest_pair = pair


def _summary_guard(**changes) -> summary_module.OperatorSummary:
    return summary_module.summarize(_round(), guard_module.summary(_FakeGuard(**changes)))


def _labels(lines) -> list[str]:
    return [label for label, _ in lines]


def test_uninstalled_guard_shows_warning_line() -> None:
    """An unguarded cell cannot stay silent on screen.

    tests/test_guard.py states the rule: a guard silently disabled is worse than none.
    Until now that rule was kept only for the log; the screen said nothing.
    """
    summary = summary_module.summarize(_round(), guard_module.summary(None))
    lines = screen_module.panel_lines(summary, _scan(), 1, 5)
    assert ("!collision guard", "NOT SET UP") in lines


def test_unreported_guard_shows_no_line() -> None:
    """`guard=None` means "I do not know", not "off".

    The old call form (`summarize(outcome)`) does not report the guard at all. Printing
    it as "not installed" would put a false alarm on the screen of the measuring tools.
    """
    summary = summary_module.summarize(_round())
    assert summary.guard is None
    labels = _labels(screen_module.panel_lines(summary, _scan(), 1, 5))
    assert not [name for name in labels if "guard" in name]


def test_installed_guard_shows_counter_and_tightest_clearance() -> None:
    """With an installed guard the checked motions and the narrowest clearance are shown.

    The label says "session" because the counters are not reset per round
    (skills/guard.py): the number the margin is chosen from is the narrowest clearance
    seen over the session.
    """
    lines = screen_module.panel_lines(_summary_guard(), _scan(), 1, 5)
    assert ("guard (session)", "40 checked") in lines
    assert ("  closest clearance", "8.5 mm · tip_vs_plate") in lines


def test_guard_rejection_shows_warning_line() -> None:
    """A refused motion count above zero is a warning (starting with '!')."""
    lines = screen_module.panel_lines(_summary_guard(rejected_count=3), _scan(), 1, 5)
    assert ("!guard rejected", "3") in lines


def test_no_rejection_no_line() -> None:
    """Giving a line to zero refusals drowns the panel in noise."""
    labels = _labels(screen_module.panel_lines(_summary_guard(), _scan(), 1, 5))
    assert "!guard rejected" not in labels


def test_no_measurement_tightest_clearance_none() -> None:
    """If no motion was checked, `math.inf` does not reach the screen.

    Converting inf to millimetres and printing it would say "there is infinite
    clearance".
    """
    report = guard_module.summary(_FakeGuard(checked=0, tightest_m=math.inf, pair=""))
    assert report.observed_tightest_mm is None
    labels = _labels(
        screen_module.panel_lines(
            summary_module.summarize(_round(), report), _scan(), 1, 5
        )
    )
    assert "  closest clearance" not in labels


def test_guard_summary_fields_match_log_line() -> None:
    """`GuardSummary` and what `clearance_report` logs must have the same fields.

    The same number goes to the screen and to the log. If they diverge, "why did it
    refuse last night" has two different answers and nobody knows which is right.
    `installed` excluded: that is only the screen's question, the log prints no line
    anyway when `guard is None`.
    """
    source = (_REPO_ROOT / "skills" / "guard.py").read_text(encoding="utf-8")
    body = source.split("def clearance_report")[1]
    log_fields = set(re.findall(r"(\w+)=report\.", body))
    summary_fields = set(guard_module.GuardSummary.__dataclass_fields__) - {"installed"}
    assert log_fields == summary_fields, (
        f"screen and log differ: only in log={sorted(log_fields - summary_fields)} only in "
        f"summary={sorted(summary_fields - log_fields)}"
    )


# --- reason histogram and the names of holes not found --------------------
#
# `OperatorSummary.reasons` was not shown at all until 2026-10-20 (it was only logged
# in app/panel.py); `missing_holes` was printed only as a number, with the names
# dropped. The data of both sat ready in the summary.


def _multi_reason_summary() -> summary_module.OperatorSummary:
    """Worst case with all six holes skipped/dropped."""
    scan = _scan(
        skipped_items=(
            Skipped("screw_0", REASON_FILLED),
            Skipped("screw_1", REASON_FILLED),
            Skipped("screw_2", REASON_FILLED),
            Skipped("pin_0", REASON_KIND_NOT_TARGET),
            Skipped("pin_1", REASON_KIND_NOT_TARGET),
        ),
        pose_fit=_fit(
            missing_model_holes=("screw_4", "screw_5"),
            unmatched_detections=(_detection(0.70, 0.10),),
        ),
    )
    return summary_module.summarize(
        _round(
            completed=False,
            scan=scan,
            touches=(_touch_record(success=False), _touch_record(success=False)),
        ),
        guard_module.summary(_FakeGuard(rejected_count=2)),
    )


def test_reason_histogram_on_screen() -> None:
    """The only field counting skipped and failed descents together reaches the screen."""
    lines = screen_module.panel_lines(_multi_reason_summary(), _scan(), 1, 5)
    assert ("reasons", "") in lines
    assert (f"  {REASON_FILLED}", "3") in lines
    assert (f"  {REASON_KIND_NOT_TARGET}", "2") in lines
    assert (f"  {REASON_IK_UNSOLVABLE}", "2") in lines


def test_reason_order_is_deterministic() -> None:
    """Most frequent first, ties by name: the same scene must give the same screen.

    `Counter.most_common()` leaves equal counts in insertion order, and that order
    depends on the order the scan result arrives in; the same scene could produce two
    different screens in two runs, and the `--save` images would move for no reason.
    """
    from collections import Counter

    order = screen_module._reason_order(Counter({"bbb": 1, "aaa": 1, "zzz": 5}))
    assert order == [("zzz", 5), ("aaa", 1), ("bbb", 1)]
    # The same histogram inserted in reverse must give the same order.
    assert order == screen_module._reason_order(Counter({"zzz": 5, "aaa": 1, "bbb": 1}))


def test_names_of_missing_holes_printed() -> None:
    """The count alone did not answer "which hole"."""
    lines = screen_module.panel_lines(_multi_reason_summary(), _scan(), 1, 5)
    assert ("!hole not found", "2") in lines
    assert ("  screw_4", "") in lines
    assert ("  screw_5", "") in lines


def test_worst_case_hides_no_line(drawing_cfg, monkeypatch) -> None:
    """There are more rows; as long as the panel grows with `needed_height` none may drop.

    vision/drawing.py writes "+N rows hidden" when the panel is full, and the first
    things hidden are the warnings, which are at the end of the list. Since D2 added
    rows, this path is tied to a test.

    The measurement is made without reading the drawn text: the `cv2.putText` calls are
    recorded and it is checked that "hidden" appears in none.
    """
    lines = screen_module.panel_lines(_multi_reason_summary(), _scan(), 1, 5)
    written_items: list[str] = []
    original = drawing.cv2.putText

    def _recording(canvas, text, *args, **kwargs):
        written_items.append(text)
        return original(canvas, text, *args, **kwargs)

    monkeypatch.setattr(drawing.cv2, "putText", _recording)
    drawing.draw_panel(
        drawing.needed_height(lines, drawing_cfg), lines, drawing_cfg
    )
    assert not [m for m in written_items if "hidden" in m], (
        f"the panel hid rows: {[m for m in written_items if 'hidden' in m]}"
    )
    # Negative control: if the panel is deliberately squeezed the warning must appear,
    # otherwise the test would stay green in a world where nothing is ever hidden.
    written_items.clear()
    drawing.draw_panel(120, lines, drawing_cfg)
    assert [m for m in written_items if "hidden" in m], "the hidden-rows warning never fires"


# --- diagnostics: "what the camera sees" reached the cycle screen ---------
#
# PR 4 had brought these numbers to the teaching window; they never reached the
# cycle screen because skills/scan.py called the plain `find()` and `Diagnostics`
# never reached the summary. The rejection counters only went to the log.


class _FakeFiltering:
    def __init__(self, **counters) -> None:
        default = {
            "contour": 8,
            "out_of_area": 2,
            "clipped": 0,
            "no_center": 0,
            "projection_error": 0,
            "accepted": 6,
        }
        default.update(counters)
        for name, value in default.items():
            setattr(self, name, value)


class _FakeDiagnostics:
    """Smallest object standing in for `Diagnostics`: the summary reads the fields by duck typing.
    """

    def __init__(self, **changes) -> None:
        default = {
            "surface_brightness": 174.0,
            "saturation_ratio": 0.012,
            "scale_m": 0.000542,
            "hole_filtering": _FakeFiltering(),
        }
        default.update(changes)
        for name, value in default.items():
            setattr(self, name, value)


def test_diagnostics_carried_into_summary() -> None:
    """The scale is converted from metres to millimetres, not shown raw."""
    summary = summary_module.summarize(_round(scan=_scan(diagnostics=_FakeDiagnostics())))
    assert summary.surface_brightness == 174.0
    assert summary.saturation_ratio == 0.012
    assert summary.scale_mm == 0.542


def test_scan_without_diagnostics_keeps_summary() -> None:
    """Diagnostics are optional; their absence is normal and the fields stay None."""
    summary = summary_module.summarize(_round())
    assert summary.surface_brightness is None
    assert summary.scale_mm is None
    assert summary.hole_filtering == ()


def test_diagnostics_lines_on_screen() -> None:
    lines = screen_module.panel_lines(
        summary_module.summarize(_round(scan=_scan(diagnostics=_FakeDiagnostics()))), _scan(), 1, 5
    )
    assert ("what the camera sees", "") in lines
    assert ("  surface brightness", "174") in lines
    assert ("  saturation", "1.2%") in lines
    assert ("  scale", "0.542 mm/px") in lines


def test_cv2_can_print_non_ascii_letters() -> None:
    """The reason once given in the repository, that cv2 cannot print letters outside
    ASCII, is wrong: the measurement is here.

    `ui/measurement_process.py` kept labels ASCII saying that `cv2.FONT_HERSHEY_*`
    could not print such letters. With `opencv-python==5.0.0.93` (requirements.txt)
    that is not true: accented letters are drawn as correct glyphs, different from
    their ASCII counterparts.

    In old OpenCV the Hershey tables were ASCII only; the reason dates from then. The
    test stands so that it speaks up if a version change makes the reason true again;
    on that day the label decision has to be thought through anew.
    """
    import cv2
    import numpy as np

    def _pixel(text: str) -> int:
        canvas = np.zeros((40, 200, 3), np.uint8)
        cv2.putText(
            canvas, text, (5, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1
        )
        return int((canvas > 0).sum())

    # Dotless i has fewer pixels than dotted i: the dot really is not drawn.
    assert _pixel("\u0131") < _pixel("i")
    # Accented letters have more pixels than their ASCII counterparts.
    for letter, plain in (("\u011f", "g"), ("\u015f", "s"), ("\u00f6", "o"), ("\u00e7", "c")):
        assert _pixel(letter) > _pixel(plain), letter


def test_screen_labels_use_characters_cv2_can_print() -> None:
    """Labels today are ASCII + middle dot; both were measured to be printable.

    This is not an ASCII mandate (the test above shows cv2 prints other letters too);
    the aim is to keep an unprintable character from slipping onto the screen unnoticed.
    `·` is deliberate as a separator and is drawn (it does not give the same canvas as
    a space).
    """
    allowed_non_ascii = {"·"}
    # The most crowded screen possible: every block on, so that no label goes untested.
    crowded = summary_module.summarize(
        _round(
            completed=False,
            scan=_scan(
                diagnostics=_FakeDiagnostics(),
                pose_fit=_fit(missing_model_holes=("screw_5",)),
            ),
            touches=(_touch_record(success=False),),
        ),
        guard_module.summary(_FakeGuard(rejected_count=2)),
    )
    for label, value in screen_module.panel_lines(crowded, _scan(), 1, 5):
        for text, where_found in ((label, "label"), (value, "value")):
            leaks = {k for k in text if not k.isascii()} - allowed_non_ascii
            assert not leaks, f"unexpected character ({where_found}): {sorted(leaks)}"


def test_filtering_funnel_order_fixed() -> None:
    """Rejection is not a histogram but a funnel: the order is that of the source, not by count.

    Sorting by count would make the funnel unreadable: contours go in, pass the gates,
    accepted ones come out.
    """
    summary = summary_module.summarize(
        _round(scan=_scan(diagnostics=_FakeDiagnostics(hole_filtering=_FakeFiltering(clipped=3))))
    )
    assert summary.hole_filtering == (
        ("contour", 8), ("out_of_area", 2), ("clipped", 3), ("accepted", 6),
    )


def test_no_hole_search_no_filtering_line() -> None:
    """If the plate was not found no hole is looked for; printing zero would say "searched"."""
    summary = summary_module.summarize(
        _round(scan=_scan(diagnostics=_FakeDiagnostics(hole_filtering=None)))
    )
    assert summary.hole_filtering == ()
    labels = _labels(screen_module.panel_lines(summary, _scan(), 1, 5))
    assert "hole filtering" not in labels


def test_summary_does_not_know_vision_layer() -> None:
    """Diagnostics are read by duck typing; `skills/summary.py` must not import vision.

    The layer direction is skill → vision (PROJECT.md §4), and the test
    `test_drawing_layer_knows_no_skills` in tests/test_screen.py forbids the reverse.
    Using `isinstance` for diagnostics would bring `vision/diagnostics.py` in here.
    """
    tree = ast.parse((_REPO_ROOT / "skills" / "summary.py").read_text(encoding="utf-8"))
    for node in ast.walk(tree):
        names = []
        if isinstance(node, ast.Import):
            names = [name.name for name in node.names]
        elif isinstance(node, ast.ImportFrom) and node.module:
            names = [node.module]
        for name in names:
            assert name.split(".")[0] != "vision", f"summary.py depends on vision: {name}"
