"""Tests of the teaching core: skills/teaching.py.

The tests here do not render and build no simulator: what is tested is not
measurement but the decision paths: which result is accepted, which rejected, who
logs the rejection, whether measuring writes a file. This is the pattern of
`tests/test_panel.py` and for the same reason: since the core is independent of
presentation, writing a fake context is easy, and that it is easy is the evidence of
the independence.

The accuracy of the measurement itself (how close the hole positions are to the
truth) is the job of tests/test_teaching.py, where it runs with the real scene.
"""

from __future__ import annotations

import copy

import pytest

from common import settings
from driver.base import DriverError
from driver.camera import Frame
from skills import scan as scan_skill
from skills import teaching as core
from skills.gate import AutoGate, FlagGate
from skills.results import REASON_DRIVER_ERROR, REASON_OK, REASON_OPERATOR_STOPPED
from vision import teaching as teaching_logic


def _always_ok(cell, scan_pose) -> str:
    """The arm can go to every pose. `go_to_scan_pose` returns a reason, not a bool."""
    return REASON_OK


def _always_fail(cell, scan_pose) -> str:
    """The arm cannot go to any pose: a fault (not an operator stop)."""
    return REASON_DRIVER_ERROR


@pytest.fixture
def vision_cfg() -> dict:
    return copy.deepcopy(settings.load("vision.yaml"))


@pytest.fixture
def declaration() -> core.Declaration:
    return core.Declaration(
        name="plate_test",
        size_m=(0.12, 0.08, 0.006),
        diameter_m=0.012,
        depth_m=0.004,
        filled_protrusion_m=0.002,
        default_kind="screw",
        yaw_range_rad=(-0.5, 0.5),
        kind_assignments={"hole_0": "pin"},
        kinds={
            "screw": {"target": True},
            "pin": {"target": False},
            "through": {"target": False},
        },
    )


def _hole(
    name: str, diameter_m: float = 0.012, spread_m: float = 0.0
) -> teaching_logic.MeasuredHole:
    return teaching_logic.MeasuredHole(
        name=name,
        center_xy_in_part_m=(0.02, 0.02),
        sightings=12,
        spread_m=spread_m,
        worst_error_m=spread_m,
        measured_diameter_m=diameter_m,
    )


def _raw(holes, max_spread_m: float = 0.0) -> teaching_logic.TeachingResult:
    return teaching_logic.TeachingResult(
        valid=True,
        reason=teaching_logic.REASON_OK,
        holes=tuple(holes),
        round_count=12,
        rejected_clusters=0,
        max_spread_m=max_spread_m,
    )


class FakeCell:
    """All `measure` needs are the settings dictionaries.

    Arm, camera and detector are used only inside `collect_rounds`, and that function
    is replaced in the tests, so the decision paths can be tested without rendering.
    """

    def __init__(self, vision_cfg: dict, gate=None) -> None:
        self.vision_cfg = vision_cfg
        self.cell_cfg = {"scan": {"poses": []}}
        self.arm = None
        self.camera = None
        self.detector = None
        # The real `Cell` fits an `AutoGate` when no gate is given
        # (skills/cell.py); the fake must too, otherwise the test has not
        # tested the default of the real cell.
        self.gate = gate if gate is not None else AutoGate()


# --- declaration ---------------------------------------------------------


def test_declaration_from_dict_matches_command_line(declaration) -> None:
    """The command line dictionary and the typed Declaration must say the same thing.

    The two forms drifting apart would be a silent fault: the interface would teach one
    thing and the command line another.
    """
    mapping = {
        "size_m": [0.12, 0.08, 0.006],
        "diameter_m": 0.012,
        "depth_m": 0.004,
        "filled_protrusion_m": 0.002,
        "default_kind": "screw",
        "yaw_range_rad": [-0.5, 0.5],
        "kind_assignments": {"hole_0": "pin"},
        "kinds": declaration.kinds,
    }
    assert core.Declaration.from_dict(mapping, name="plate_test") == declaration


def test_unknown_feed_direction_leaves_yaw_none() -> None:
    """`--no-yaw-range` produces None; it must not turn into an empty list.

    None and [] differ: None means "unknown", [] means "no orientation is accepted",
    and the second would reject every plate.
    """
    mapping = {
        "size_m": [0.1, 0.1, 0.006],
        "diameter_m": 0.01,
        "depth_m": 0.004,
        "filled_protrusion_m": 0.002,
        "default_kind": "screw",
        "yaw_range_rad": None,
    }
    assert core.Declaration.from_dict(mapping).yaw_range_rad is None


def test_temporary_recipe_has_empty_hole_list(declaration) -> None:
    """Teaching starts with zero holes: that is what it is going to find."""
    recipe = core.temporary_recipe(declaration)
    assert recipe["part"]["holes"]["extra_holes"] == []
    assert recipe["part"]["holes"]["grid"] is None
    # The four fields the detector reads must come from the declaration.
    assert recipe["part"]["body"]["size_m"] == [0.12, 0.08, 0.006]
    assert recipe["part"]["holes"]["diameter_m"] == 0.012


# --- acceptance decision -------------------------------------------------


def test_missing_plate_rejects_measurement(monkeypatch, vision_cfg, declaration) -> None:
    monkeypatch.setattr(
        core,
        "collect_rounds",
        lambda cell, progress=None, observer=None: ([], [], core.REASON_OK),
    )
    result = core.measure(FakeCell(vision_cfg), declaration)

    assert not result.accepted
    assert result.reason == teaching_logic.REASON_NO_PLATE
    # It never reached the threshold: the caller must log the rejection, not the core.
    assert not result.rejected_by_threshold


def test_spread_over_threshold_blocks_recipe(monkeypatch, vision_cfg, declaration) -> None:
    """Writing a bad teaching to a file spreads the error into later runs."""
    limit_mm = float(settings.get(vision_cfg, "teaching.thresholds.max_spread_mm"))
    excess_m = (limit_mm + 1.0) / 1000.0

    monkeypatch.setattr(
        core,
        "collect_rounds",
        lambda cell, progress=None, observer=None: (
            [()], [None], core.REASON_OK
        ),
    )
    monkeypatch.setattr(teaching_logic, "yaw_accepted", lambda pose, interval: True)
    monkeypatch.setattr(
        teaching_logic,
        "merge",
        lambda *a, **k: _raw([_hole("hole_0"), _hole("hole_1")], excess_m),
    )

    result = core.measure(FakeCell(vision_cfg), declaration)
    assert not result.accepted
    assert result.reason == teaching_logic.REASON_SPREAD_TOO_LARGE
    # The core logged the threshold rejection; the caller must not log it a second time.
    assert result.rejected_by_threshold


def test_below_min_holes_rejected(monkeypatch, vision_cfg, declaration) -> None:
    monkeypatch.setattr(
        core,
        "collect_rounds",
        lambda cell, progress=None, observer=None: (
            [()], [None], core.REASON_OK
        ),
    )
    monkeypatch.setattr(teaching_logic, "yaw_accepted", lambda pose, interval: True)
    monkeypatch.setattr(
        teaching_logic, "merge", lambda *a, **k: _raw([_hole("hole_0")])
    )

    result = core.measure(FakeCell(vision_cfg), declaration)
    assert not result.accepted
    assert result.reason == teaching_logic.REASON_NO_HOLES


def test_plate_outside_yaw_range_rejects(monkeypatch, vision_cfg, declaration) -> None:
    monkeypatch.setattr(
        core,
        "collect_rounds",
        lambda cell, progress=None, observer=None: (
            [()], [None], core.REASON_OK
        ),
    )
    monkeypatch.setattr(teaching_logic, "yaw_accepted", lambda pose, interval: False)

    result = core.measure(FakeCell(vision_cfg), declaration)
    assert not result.accepted
    assert result.reason == teaching_logic.REASON_YAW_OUT_OF_RANGE


def test_diameter_warning_does_not_block_acceptance(monkeypatch, vision_cfg, declaration) -> None:
    """The diameter measurement is area based and shadow inflates it: it warns, it does not reject.

    The operator's caliper value goes into the recipe anyway; the measured diameter is
    only a cross check (the systematic 11% inflation measured in config/vision.yaml).
    """
    limit_mm = float(settings.get(vision_cfg, "teaching.thresholds.max_diameter_difference_mm"))
    outlier_diameter_m = declaration.diameter_m + (limit_mm + 1.0) / 1000.0

    monkeypatch.setattr(
        core,
        "collect_rounds",
        lambda cell, progress=None, observer=None: (
            [()], [None], core.REASON_OK
        ),
    )
    monkeypatch.setattr(teaching_logic, "yaw_accepted", lambda pose, interval: True)
    monkeypatch.setattr(
        teaching_logic,
        "merge",
        lambda *a, **k: _raw([_hole("hole_0", outlier_diameter_m), _hole("hole_1")]),
    )

    result = core.measure(FakeCell(vision_cfg), declaration)
    assert result.accepted, "a diameter warning must not reject teaching"
    assert [warning.hole for warning in result.diameter_warnings] == ["hole_0"]
    assert result.max_diameter_difference_mm(declaration) > limit_mm


# --- measuring does not write ---------------------------------------------


def test_measurement_writes_no_file(monkeypatch, vision_cfg, declaration, tmp_path) -> None:
    """`measure` and `write` are separate calls: the operator's approval goes in between (phase 17).

    With a single `teach()` call there would be no room for approval and the measurement
    would become the reference directly.
    """
    monkeypatch.setattr(
        core,
        "collect_rounds",
        lambda cell, progress=None, observer=None: (
            [()], [None], core.REASON_OK
        ),
    )
    monkeypatch.setattr(teaching_logic, "yaw_accepted", lambda pose, interval: True)
    monkeypatch.setattr(
        teaching_logic,
        "merge",
        lambda *a, **k: _raw([_hole("hole_0"), _hole("hole_1")]),
    )
    monkeypatch.setattr(core.settings, "CONFIG_ROOT", tmp_path)

    result = core.measure(FakeCell(vision_cfg), declaration)
    assert result.accepted
    assert list(tmp_path.rglob("*.yaml")) == [], "measuring must not write anything"

    # Writing is a separate decision and a separate call.
    path = core.write(
        core.output_path(declaration.name), core.to_recipe(declaration, result), result.teaching
    )
    assert path.exists()
    assert path == tmp_path / "parts" / "plate_test.yaml"


# --- progress reporting --------------------------------------------------


def test_progress_reported_for_every_pose_and_frame(monkeypatch, vision_cfg) -> None:
    """The interface must not freeze during measurement; this callback is the only hook.

    The measurement goes to three poses and takes a few frames per pose (~7 s). The
    callback is pure Python: the core does not know Qt.
    """
    vision_cfg["teaching"]["frames_per_pose"] = 2

    class FakeCamera:
        def get_pose_in_world(self):
            return None

        def capture_frame(self):
            # `Observation` carries the colour array of the frame (so that the last frame
            # can be shown to the operator when the measurement fails), so the fake camera
            # has to produce something shaped like a frame too.
            return Frame(color=object(), depth_m=None, timestamp_s=0.0)

        def intrinsics_of(self):
            return None

    class FakeDetector:
        def find(self, frame, intrinsics, pose):
            return []

    cell = FakeCell(vision_cfg)
    cell.camera = FakeCamera()
    cell.detector = FakeDetector()
    cell.cell_cfg = {
        "scan": {
            "poses": [
                {"name": "pose_a", "position_m": [0, 0, 0], "rpy_rad": [0, 0, 0]},
                {"name": "pose_b", "position_m": [0, 0, 0], "rpy_rad": [0, 0, 0]},
            ]
        }
    }

    monkeypatch.setattr(scan_skill, "go_to_scan_pose", _always_ok)
    monkeypatch.setattr(
        teaching_logic, "to_plate_frame", lambda detections: None
    )

    notifications: list[tuple[str, int, int]] = []
    core.collect_rounds(cell, progress=lambda *record: notifications.append(record))

    poses = [record for record in notifications if record[0] == core.STAGE_POSE]
    squared = [record for record in notifications if record[0] == core.STAGE_FRAME]
    assert poses == [(core.STAGE_POSE, 1, 2), (core.STAGE_POSE, 2, 2)]
    assert len(squared) == 4, "2 poses × 2 frames"


def test_measurement_runs_without_progress_callback(monkeypatch, vision_cfg) -> None:
    """The command line gives no callback; passing None must not be an error."""
    cell = FakeCell(vision_cfg)
    cell.cell_cfg = {"scan": {"poses": []}}
    rounds, poses, _reason = core.collect_rounds(cell)
    assert rounds == [] and poses == []


# --- preview and observer (phase 18 PR 4) --------------------------------


def _fake_look_cell(
    vision_cfg: dict, pose_names=("pose_a", "pose_b"), gate=None
):
    """A cell imitating arm and camera, without rendering."""

    class FakeCamera:
        def get_pose_in_world(self):
            return None

        def capture_frame(self):
            return Frame(color=object(), depth_m=None, timestamp_s=0.0)

        def intrinsics_of(self):
            return None

    class FakeDetector:
        def find(self, frame, intrinsics, pose):
            return []

    cell = FakeCell(vision_cfg, gate=gate)
    cell.camera = FakeCamera()
    cell.detector = FakeDetector()
    cell.cell_cfg = {
        "scan": {
            "poses": [
                {"name": name, "position_m": [0, 0, 0], "rpy_rad": [0, 0, 0]}
                for name in pose_names
            ]
        }
    }
    return cell


def test_observer_sees_every_frame(monkeypatch, vision_cfg) -> None:
    """Every frame seen during the measurement must reach the observer.

    The hook exists so that the last frame can be shown to the operator when the
    measurement fails: today the screen only says "no_plate", and it is not said whether
    the framing, the light or the declaration is wrong.
    """
    vision_cfg["teaching"]["frames_per_pose"] = 3
    cell = _fake_look_cell(vision_cfg)

    monkeypatch.setattr(scan_skill, "go_to_scan_pose", _always_ok)
    monkeypatch.setattr(
        teaching_logic, "to_plate_frame", lambda detections: None
    )

    seen_items: list = []
    core.collect_rounds(cell, observer=seen_items.append)

    assert len(seen_items) == 2 * 3, "expected poses × frames observations"
    assert [g.pose_name for g in seen_items[:3]] == ["pose_a"] * 3
    assert [g.pose_name for g in seen_items[3:]] == ["pose_b"] * 3
    for observation in seen_items:
        assert observation.frame_bgr is not None


def test_measurement_without_observer_uses_same_path(monkeypatch, vision_cfg) -> None:
    """Without an observer behaviour must be exactly as before.

    The command line passes nothing (app/teach.py); if the hook leaked there, the same
    measurement would run differently by two routes.
    """
    vision_cfg["teaching"]["frames_per_pose"] = 2
    cell = _fake_look_cell(vision_cfg)

    monkeypatch.setattr(scan_skill, "go_to_scan_pose", _always_ok)
    monkeypatch.setattr(
        teaching_logic, "to_plate_frame", lambda detections: None
    )

    rounds, poses, _reason = core.collect_rounds(cell)
    assert rounds == [] and poses == []


def test_preview_pose_selected_by_name(monkeypatch, vision_cfg) -> None:
    """The preview must go to the pose named in settings, not to the first of the list.

    If the order of poses changes one day, the preview would silently start looking from
    another angle and the operator would think they saw the framing the measurement will
    use.
    """
    vision_cfg["teaching"]["preview_pose"] = "pose_b"
    cell = _fake_look_cell(vision_cfg)

    visited: list[str] = []

    def _go(cell, pose):
        visited.append(str(pose["name"]))
        return REASON_OK

    monkeypatch.setattr(scan_skill, "go_to_scan_pose", _go)

    observation = core.preview_frame(cell)

    assert visited == ["pose_b"], "went to the first in the list"
    assert observation.pose_name == "pose_b"


def test_undefined_preview_pose_raises_settings_error(monkeypatch, vision_cfg) -> None:
    """A pose name that is not in settings must not silently fall back to the first pose."""
    vision_cfg["teaching"]["preview_pose"] = "no_such_pose"
    cell = _fake_look_cell(vision_cfg)

    monkeypatch.setattr(scan_skill, "go_to_scan_pose", _always_ok)

    with pytest.raises(settings.SettingsError):
        core.preview_frame(cell)


def test_unreachable_preview_pose_is_not_silent(monkeypatch, vision_cfg) -> None:
    """If the arm could not reach the pose, the preview must raise, not return an empty frame.

    An empty preview reads as "the camera sees nothing", while the problem is that the
    arm never went there.
    """
    vision_cfg["teaching"]["preview_pose"] = "pose_a"
    cell = _fake_look_cell(vision_cfg)

    monkeypatch.setattr(scan_skill, "go_to_scan_pose", _always_fail)

    with pytest.raises(DriverError):
        core.preview_frame(cell)


def test_refresh_detector_uses_new_declaration(monkeypatch, vision_cfg, declaration) -> None:
    """When the declaration changes, the detector must be rebuilt with the new sizes.

    While the long lived measurement process keeps the connection open, the operator
    corrects the sizes and previews again. If the detector is not refreshed, the preview
    shows what the previous declaration looked for and the operator thinks they have
    corrected it.
    """
    cell = FakeCell(vision_cfg)
    cell.cell_cfg = {}

    given: list = []

    def _fake_make(vision_cfg, part_cfg, cell_cfg):
        given.append(part_cfg)
        return object()

    from common import factory

    monkeypatch.setattr(factory, "make_detector", _fake_make)

    core.refresh_detector(cell, declaration)

    assert cell.detector is not None
    assert len(given) == 1
    assert (
        settings.get(given[0], "part.body.size_m")[0] == declaration.size_m[0]
    ), "the detector was not built with the declared dimensions"


# --- operator stop (phase 18 PR 5) ---------------------------------------
#
# Until now the teaching cell was built without a gate (AutoGate), and for 3 poses /
# 12 frames / ~7 s the operator had no stop key. The only way out was to terminate the
# process: SIGTERM in the middle of a PyBullet call and a dead connection.


def test_stop_does_not_go_to_next_pose(monkeypatch, vision_cfg) -> None:
    """The most critical test in this file: "Stop" must break the whole pose loop.

    Not reaching a pose is a fault and the next pose is tried; an operator stop is a
    decision and it is not. Had both been reduced to the same `False`, an operator
    pressing "Stop" would watch the arm go to the next pose: the button lying.
    """
    cell = _fake_look_cell(vision_cfg, pose_names=("pose_a", "pose_b", "pose_c"))
    visited: list[str] = []

    def _stop_event(cell_, scan_pose) -> str:
        visited.append(str(scan_pose["name"]))
        return REASON_OPERATOR_STOPPED

    monkeypatch.setattr(scan_skill, "go_to_scan_pose", _stop_event)

    rounds, poses, reason = core.collect_rounds(cell)

    assert visited == ["pose_a"], f"it kept moving after the stop: {visited}"
    assert reason == REASON_OPERATOR_STOPPED
    assert rounds == [] and poses == []


def test_unreachable_pose_tries_next_one(monkeypatch, vision_cfg) -> None:
    """Today's behaviour on the fault path is preserved: it is not the twin of a stop."""
    cell = _fake_look_cell(vision_cfg, pose_names=("pose_a", "pose_b", "pose_c"))
    visited: list[str] = []

    def _fault(cell_, scan_pose) -> str:
        visited.append(str(scan_pose["name"]))
        return REASON_DRIVER_ERROR

    monkeypatch.setattr(scan_skill, "go_to_scan_pose", _fault)

    _rounds, _poses, reason = core.collect_rounds(cell)

    assert visited == ["pose_a", "pose_b", "pose_c"], "a failure dropped the whole round"
    assert reason == REASON_OK, "a failure was confused with a stop"


def test_stopped_measurement_does_not_say_no_plate(monkeypatch, vision_cfg, declaration) -> None:
    """A measurement stopped at the first pose has collected no plate pose.

    In the reverse order, the result of the button the operator pressed themself would be
    shown to them as "the plate could not be seen", and they would try to place the part
    again.
    """
    cell = _fake_look_cell(vision_cfg)
    monkeypatch.setattr(
        core,
        "collect_rounds",
        lambda cell_, progress=None, observer=None: (
            [], [], REASON_OPERATOR_STOPPED
        ),
    )

    result = core.measure(cell, declaration)

    assert not result.accepted
    assert result.reason == REASON_OPERATOR_STOPPED
    assert result.holes == ()


def test_teaching_cell_without_gate_behaves_as_before(vision_cfg) -> None:
    """A cell given no gate fits `AutoGate` and never stops.

    All the figures of §3 run this way: command line, scenario and tests pass no gate.
    Adding the gate must not move this path.
    """
    from skills.cell import Cell
    from skills.gate import AutoGate

    cell = Cell(
        arm=None,
        camera=None,
        detector=None,
        model=None,
        robot_cfg={},
        cell_cfg={},
        vision_cfg=vision_cfg,
    )
    assert isinstance(cell.gate, AutoGate)
    assert cell.gate.poll().value == "resume"


# --- cross check of the plate size (phase 18 PR 5) -----------------------
#
# `ui/form.py` had written the gap itself: there is a cross check for the diameter,
# there was none for the plate size, and when 12 was typed instead of 0.12 the
# detector said "plate not found" and could not say why.


def test_decimal_slip_caught(vision_cfg) -> None:
    """The operator typed 12 mm instead of 120: the one class of error that can be diagnosed."""
    warning = core.cross_check_size(
        (0.012, 0.008, 0.006), (0.120, 0.080), vision_cfg
    )
    assert warning is not None
    assert warning.state == core.SIZE_DECIMAL_SLIP
    assert warning.ratio == pytest.approx(10.0)


def test_reverse_decimal_slip_caught(vision_cfg) -> None:
    """Declaring a 12 mm part as 120 mm is the same error."""
    warning = core.cross_check_size(
        (0.120, 0.080, 0.006), (0.012, 0.008), vision_cfg
    )
    assert warning is not None
    assert warning.state == core.SIZE_DECIMAL_SLIP
    assert warning.ratio == pytest.approx(0.1)


def test_matching_declaration_rules_out_dimension(vision_cfg) -> None:
    """This branch is at least as valuable as the other: it rules out the declaration and
    sends the operator to the framing and the light.
    """
    warning = core.cross_check_size(
        (0.120, 0.080, 0.006), (0.123, 0.082), vision_cfg
    )
    assert warning is not None and warning.state == core.SIZE_MATCHES


def test_swapped_axis_order_not_an_error(vision_cfg) -> None:
    """The (width, height) order of `minAreaRect` changes with the rotation of the contour.

    Comparing the order as it is would show an operator who declared the right size with
    the axes swapped an error that does not exist. Which edge of the part is X is a
    separate question, answered by the feed direction declaration.
    """
    flat = core.cross_check_size(
        (0.120, 0.080, 0.006), (0.120, 0.080), vision_cfg
    )
    swapped = core.cross_check_size(
        (0.120, 0.080, 0.006), (0.080, 0.120), vision_cfg
    )
    assert flat is not None and swapped is not None
    assert flat.state == swapped.state == core.SIZE_MATCHES
    assert flat.measured_mm == swapped.measured_mm


def test_unrelated_contour_says_mismatch(vision_cfg) -> None:
    """Neither a decimal error nor a match: there may be another part on the table."""
    warning = core.cross_check_size(
        (0.120, 0.080, 0.006), (0.300, 0.040), vision_cfg
    )
    assert warning is not None and warning.state == core.SIZE_MISMATCH


def test_single_edge_tenfold_not_a_decimal_slip(vision_cfg) -> None:
    """A decimal error shifts both edges at once; a single edge being tenfold means a
    wrong part or a wrong measurement.
    """
    warning = core.cross_check_size(
        (0.012, 0.080, 0.006), (0.120, 0.080), vision_cfg
    )
    assert warning is not None and warning.state != core.SIZE_DECIMAL_SLIP


def test_no_contour_no_warning(vision_cfg) -> None:
    """If the plate was found, `largest_candidate_edges_m` is None (vision/diagnostics.py),
    so there is no mismatch to compare either.
    """
    assert core.cross_check_size(
        (0.120, 0.080, 0.006), None, vision_cfg
    ) is None


def test_zero_declaration_does_not_crash(vision_cfg) -> None:
    """The form already rejects a zero size, but the core must not rely on it."""
    assert core.cross_check_size(
        (0.0, 0.0, 0.0), (0.120, 0.080), vision_cfg
    ) is None
    assert core.cross_check_size(
        (0.120, 0.080, 0.006), (0.0, 0.0), vision_cfg
    ) is None


# --- overwrite protection (phase 18 PR 5) --------------------------------
#
# Until 2026-09-24 `write()` silently wrote over an existing recipe, and an operator
# typing `plate` as the name irreversibly erased the reference recipe of the scenario.


def _recipe_and_result():
    from vision import teaching as logic

    return {"part": {"name": "x"}}, logic.TeachingResult(
        valid=True, reason=logic.REASON_OK, holes=(), round_count=1
    )


def test_existing_recipe_not_overwritten_without_permission(tmp_path) -> None:
    path = tmp_path / "plate.yaml"
    path.write_text("hand written content\n", encoding="utf-8")
    recipe, result = _recipe_and_result()

    with pytest.raises(core.OverwriteError):
        core.write(path, recipe, result)

    assert path.read_text(encoding="utf-8") == "hand written content\n"


def test_permission_writes_and_takes_backup(tmp_path) -> None:
    """The backup is the operator's way back: approval is given once, the error is permanent."""
    path = tmp_path / "plate.yaml"
    old = "# Drilled plate\nsimulation:\n  teaching_never_produces_this: true\n"
    path.write_text(old, encoding="utf-8")
    recipe, result = _recipe_and_result()

    core.write(path, recipe, result, overwrite=True)

    assert core.backup_path(path).read_text(encoding="utf-8") == old
    assert path.read_text(encoding="utf-8").startswith(core.GENERATED_MARKER)


def test_new_file_takes_no_backup(tmp_path) -> None:
    """There is nothing to back up; an empty .bak file would be confusing."""
    path = tmp_path / "new.yaml"
    recipe, result = _recipe_and_result()

    core.write(path, recipe, result)

    assert path.exists()
    assert not core.backup_path(path).exists()


def test_recipe_status_distinguishes_hand_written() -> None:
    """On the real files in the repository: if the distinction does not work, the warning
    comes out with the wrong weight too.
    """
    from common import settings

    parts = settings.CONFIG_ROOT / "parts"
    assert core.recipe_status(parts / "plate.yaml") == core.RECIPE_HAND_WRITTEN
    assert (
        core.recipe_status(parts / "plate_taught.yaml")
        == core.RECIPE_TAUGHT
    )
    assert core.recipe_status(parts / "no_such_part.yaml") == core.RECIPE_ABSENT


def test_generated_marker_is_first_header_line(tmp_path) -> None:
    """If the constant and the header diverge, `recipe_status` counts every file as
    'hand written' and generated recipes get a needlessly heavy warning.
    """
    path = tmp_path / "new.yaml"
    recipe, result = _recipe_and_result()

    core.write(path, recipe, result)

    first_line = path.read_text(encoding="utf-8").splitlines()[0]
    assert first_line.startswith(core.GENERATED_MARKER)
    assert core.recipe_status(path) == core.RECIPE_TAUGHT


def test_unreadable_file_treated_as_hand_written(tmp_path) -> None:
    """In doubt the heavy side is chosen: falling on the wrong side erases the file."""
    path = tmp_path / "broken.yaml"
    path.write_bytes(b"\xff\xfe\x00broken")

    assert core.recipe_status(path) == core.RECIPE_HAND_WRITTEN


def test_can_stop_inside_frame_loop(monkeypatch, vision_cfg) -> None:
    """Grabbing a frame is not motion, and `skills/waiting.py` does not poll there.

    Four frames per pose take ~2.4 seconds; without a poll in the frame loop the stop
    would only be caught at the next pose transition. Measured (2026-09-24): 1.204 s
    before the poll was added, 0.052-0.498 s after (the latency is the rest of the
    current frame render).
    """
    vision_cfg["teaching"]["frames_per_pose"] = 4
    stopped = {"yes": False}
    cell = _fake_look_cell(
        vision_cfg, gate=FlagGate(lambda: stopped["yes"])
    )
    monkeypatch.setattr(scan_skill, "go_to_scan_pose", _always_ok)

    received_frames = {"count": 0}
    original_look = core.look

    def _counting_look(cell_, pose_name=""):
        received_frames["count"] += 1
        # On the second frame the operator pressed "Stop".
        if received_frames["count"] == 2:
            stopped["yes"] = True
        return original_look(cell_, pose_name)

    monkeypatch.setattr(core, "look", _counting_look)

    _rounds, _poses, reason = core.collect_rounds(cell)

    assert reason == REASON_OPERATOR_STOPPED
    # The third frame must never be taken: it would have been two poses x four frames = 8.
    assert received_frames["count"] == 2, f"a frame was taken after the stop: {received_frames}"


def test_frame_loop_polls_without_gate_too(monkeypatch, vision_cfg) -> None:
    """`AutoGate` always returns CONTINUE: the poll line is inert on the command line path
    and the figures of §3 do not move.
    """
    vision_cfg["teaching"]["frames_per_pose"] = 3
    cell = _fake_look_cell(vision_cfg)
    monkeypatch.setattr(scan_skill, "go_to_scan_pose", _always_ok)
    monkeypatch.setattr(
        teaching_logic, "to_plate_frame", lambda detections: None
    )

    seen_items: list = []
    _rounds, _poses, reason = core.collect_rounds(cell, observer=seen_items.append)

    assert reason == REASON_OK
    assert len(seen_items) == 2 * 3, "the frame count changed in a cell without a gate"


# --- name validation: one gate for the file path (phase 18 PR 6e) --------


@pytest.mark.parametrize(
    "name",
    [
        "../cell",          # config/parts/../cell.yaml = config/cell.yaml
        "../../etc/passwd",
        "/absolute/path",
        "plate/sub",
        "plate.yaml",       # dot: the core adds the extension
        "plate v2",         # space
        "",
    ],
)
def test_output_path_rejects_dangerous_name(name) -> None:
    """The name goes straight into the file path; the gate is in `output_path`.

    `--name ../cell` was not validated on the command line and pointed at
    `config/parts/../cell.yaml`, that is, the cell settings themselves. The overwrite
    protection of PR 5 narrowed this hole but did not close it: together with
    `--overwrite` the file really was overwritten.
    """
    with pytest.raises(core.InvalidNameError):
        core.output_path(name)


def test_output_path_puts_valid_name_under_config_parts() -> None:
    path = core.output_path("plate-v2_small")

    assert path.parent == core.settings.CONFIG_ROOT / "parts"
    assert path.name == "plate-v2_small.yaml"


def test_name_pattern_defined_in_one_place() -> None:
    """Form and core must use the same pattern.

    If the two copies diverged, a name would be valid in the form and invalid on the
    command line, or the other way round, which is the dangerous one.
    """
    from ui import form

    assert form._NAME_PATTERN is core.NAME_PATTERN
