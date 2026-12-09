"""Tests of the plate detector.

The tests render and are therefore expensive (one frame ~0.65 s, software
renderer), so they work with few placements. The actual hundred round measurement
is the job of app/measure_detection.py.

The error thresholds were set by measuring, not by guessing. The measurement was
repeated on 2026-09-05 with the small plate and the new arm
(app/measure_detection.py, 100 rounds / 600 detections):

    raw detection   mean 0.047 mm · median 0.042 · worst 0.210
    fitted          mean 0.020 mm · worst 0.054
    missed 0 · false detections 0 · misclassifications 0 · identity 100%

The old numbers were 0.082 / 0.393 mm (full size plate, old arm). The scale
improved from 0.78 to 0.54 mm/pixel (1.4x) and the error fell 1.7-1.9x: the
prediction in the scan section of config/cell.yaml that it should fall by a similar
ratio was confirmed by measurement, so the only thing that changed really was the
scale.

The thresholds here are a few times the measured values; a real degradation (for
instance, if the principal point shift came back the mean rises to 0.78 mm) clears
the threshold easily.
"""

from __future__ import annotations

import ast
import copy
import math
import pathlib

import numpy as np
import pytest

from common import factory, settings
from driver.base import Pose, RobotDriver, StatusCode
from vision.detector import (
    KIND_HOLE,
    KIND_PART,
    STATE_EMPTY,
    STATE_FILLED,
    Detection,
    Detector,
    DetectorError,
)

# This file is heavy: it opens a PyBullet connection and/or renders frames
# (phase 18 PR 6g). It can be left out with `pytest -m "not heavy"`.
pytestmark = pytest.mark.heavy


# The regression limits come from settings, not from constants here
# (docs/CODING_RULES.md, no numeric constants in code). The measurement log and the
# margin of every limit are in config/regression.yaml; do not change these numbers
# without looking there.
#
# Until 2026-09-21 these two numbers stood here as 0.30 / 1.00, 5-6 times the
# measured values: detector accuracy could degrade that far and CI would stay
# green. The precondition for tightening was measuring determinism, and it was
# measured (same placement 5 repeats: difference 4e-8 mm; separate process:
# identical).
_REGRESSION_CFG = settings.load("regression.yaml")
_MEAN_THRESHOLD_MM = float(
    settings.get(_REGRESSION_CFG, "detector.fixed_placement.max_mean_error_mm")
)
_WORST_THRESHOLD_MM = float(
    settings.get(_REGRESSION_CFG, "detector.fixed_placement.max_worst_error_mm")
)
_RESIDUAL_RMS_THRESHOLD_MM = float(
    settings.get(_REGRESSION_CFG, "detector.fixed_placement.max_residual_rms_mm")
)
# Random placement tries everywhere in the envelope and the tail comes from there;
# hence a limit separate from and looser than the one for fixed placements.
_RANDOM_WORST_THRESHOLD_MM = float(
    settings.get(_REGRESSION_CFG, "detector.random_placement.max_worst_error_mm")
)


# `robot_cfg` comes from tests/conftest.py; `cell_cfg` is overridden here because
# this file tests the camera on the arm (phase 18 PR 6g).
@pytest.fixture(scope="module")
def cell_cfg(cell_setting) -> dict:
    cfg = cell_setting()
    cfg["camera"]["mode"] = "on_tip"
    return cfg


@pytest.fixture(scope="module")
def part_cfg(cell_cfg: dict) -> dict:
    """The detector is given the recipe of the part in the cell, not a fixed file name.

    Both whatever builds the scene (sim/scene.py) and whatever tells the detector
    what to look for must read the same file. Written separately, nothing blows up:
    the detector looks for a plate of the wrong size, the contour does not pass the
    area filter and all detection silently comes to nothing. In phase 8 exactly that
    happened: the cell moved to plate_small, the test file stayed on plate.yaml.
    """
    return settings.load(settings.get(cell_cfg, "cell.part.definition_file"))


@pytest.fixture(scope="module")
def vision_cfg() -> dict:
    return settings.load("vision.yaml")


@pytest.fixture(scope="module")
def cell(robot_cfg: dict, cell_cfg: dict, part_cfg: dict, vision_cfg: dict):
    """Arm moved to the scan pose, camera, scene and detector.

    Module scoped: moving the arm again for every test is unnecessary, the tests only
    move the part.
    """
    arm: RobotDriver = factory.make_robot_driver(robot_cfg, cell_cfg)
    arm.connect()
    camera = factory.make_camera(cell_cfg, arm)
    camera.connect()
    part_scene = factory.make_part_scene(cell_cfg, arm)
    detector = factory.make_detector(vision_cfg, part_cfg, cell_cfg)

    arm.move_joints(settings.get(robot_cfg, "robot.start_joint_angles_rad"))
    while not arm.is_done():
        pass
    scan = settings.get(cell_cfg, "scan.poses")[0]
    arm.move_to_pose(Pose.from_rpy(settings.get(scan, "position_m"), settings.get(scan, "rpy_rad")))
    while not arm.is_done():
        pass
    assert arm.get_state().state is StatusCode.READY, "could not move to the scan pose"

    yield part_scene, camera, detector

    camera.disconnect()
    arm.disconnect()


def _find(cell, pose_in_world: Pose | None = None):
    """Places the part, grabs a frame and returns the detections."""
    part_scene, camera, detector = cell
    part_scene.place(pose_in_world)
    camera_pose_in_world = camera.get_pose_in_world()
    frame = camera.capture_frame()
    detections = detector.find(frame, camera.intrinsics_of(), camera_pose_in_world)
    return part_scene, detections


def _horizontal_error_mm(detection: Detection, hole) -> float:
    return (
        math.dist(
            detection.pose_in_world.position_m[:2], hole.center_pose_in_world.position_m[:2]
        )
        * 1000.0
    )


def _placement(cell_cfg: dict, part_cfg: dict, corner: str) -> tuple[list[float], float]:
    """Derives three deterministic placements from the part's roaming envelope.

    The envelope is in the part recipe (simulation.placement.random); the height is
    the cell's work surface plus half the plate thickness: sim/scene.py puts the part
    exactly there. None of it is written by hand here.
    """
    interval = settings.get(part_cfg, "simulation.placement.random")
    x_low, x_high = (float(value) for value in settings.get(interval, "x_range_m"))
    y_low, y_high = (float(value) for value in settings.get(interval, "y_range_m"))
    yaw_low, yaw_high = (
        float(value) for value in settings.get(part_cfg, "part.orientation_prior.yaw_range_rad")
    )
    z = float(settings.get(cell_cfg, "cell.work_surface_height_m")) + float(
        settings.get(part_cfg, "part.body.size_m")[2]
    ) / 2.0

    placements = {
        "centre": ([(x_low + x_high) / 2.0, (y_low + y_high) / 2.0, z], 0.0),
        "near_corner": ([x_low, y_low, z], yaw_high * 0.8),
        "far_corner": ([x_high, y_high, z], yaw_low * 0.9),
    }
    return placements[corner]


def _match(detections, true_hole_list):
    """Matches every true hole to the nearest detection; (hole, detection, error_mm)."""
    hole_detections = [t for t in detections if t.kind == KIND_HOLE]
    match_list = []
    for hole in true_hole_list:
        if not hole_detections:
            break
        nearest = min(hole_detections, key=lambda t: _horizontal_error_mm(t, hole))
        match_list.append((hole, nearest, _horizontal_error_mm(nearest, hole)))
    return match_list


# --- interface conformance -----------------------------------------------


def test_detector_implements_abstract_interface(
    vision_cfg: dict, part_cfg: dict, cell_cfg: dict
) -> None:
    """The factory gives an object of the abstract type; the upper layer sees no concrete class."""
    detector = factory.make_detector(vision_cfg, part_cfg, cell_cfg)
    assert isinstance(detector, Detector)
    assert callable(detector.find)


def test_detections_carry_no_pixel_data(cell) -> None:
    """The detector returns world coordinates, not pixels (PROJECT.md §4).

    If a pixel field leaks, the upper layer starts looking at it and everything
    breaks at the move to a real camera.
    """
    _, detections = _find(cell)
    assert detections
    for detection in detections:
        fields = set(detection.attributes)
        assert not any("pixel" in name for name in fields), fields
        # The position is a world coordinate in metres; in pixels it would be in the
        # hundreds.
        assert all(abs(component) < 10.0 for component in detection.pose_in_world.position_m)


# --- detection accuracy --------------------------------------------------


def test_all_holes_found(cell) -> None:
    part_scene, detections = _find(cell)
    hole_detections = [t for t in detections if t.kind == KIND_HOLE]
    assert len(hole_detections) == len(part_scene.holes())


def test_plate_also_found(cell) -> None:
    _, detections = _find(cell)
    assert sum(1 for t in detections if t.kind == KIND_PART) == 1


@pytest.mark.parametrize("corner", ["centre", "near_corner", "far_corner"])
def test_known_layout_error_within_threshold(cell, cell_cfg, part_cfg, corner) -> None:
    """The error is measured in millimetres and compared with the threshold.

    The placements are not written by hand but derived from the corners of the
    roaming envelope in the part recipe; the three together try the centre and the
    edges of the field of view. Hand written world coordinates silently fell outside
    the envelope when the cell layout changed (it did in phase 8).
    """
    position_m, yaw_rad = _placement(cell_cfg, part_cfg, corner)
    part_scene, detections = _find(cell, Pose.from_rpy(position_m, [0.0, 0.0, yaw_rad]))
    match_list = _match(detections, part_scene.holes())
    assert len(match_list) == len(part_scene.holes())

    errors = [deviation for _, _, deviation in match_list]
    mean_value = sum(errors) / len(errors)
    assert mean_value <= _MEAN_THRESHOLD_MM, f"mean error {mean_value:.3f} mm"
    assert max(errors) <= _WORST_THRESHOLD_MM, f"worst error {max(errors):.3f} mm"


@pytest.mark.parametrize("corner", ["centre", "near_corner", "far_corner"])
def test_fit_residual_within_limit(
    cell, cell_cfg, part_cfg: dict, vision_cfg: dict, corner
) -> None:
    """Absolute limit of the fit residual: what the relative test cannot catch.

    `test_fitted_position_better_than_raw_detection` only says "fitted < raw", and
    that does not see a loss of identity: when the yaw prior was removed the raw
    detection stayed bit identical while the fitted error went from 0.0196 mm to
    37.58 mm. The fit can collapse while the raw detection is good, and the relative
    comparison would still pass.

    The placements are chosen among the deterministic ones (not random): being able
    to keep the limit tight depends on it. Measured residual RMS: centre 0.0330 mm,
    near corner 0.0674 mm, far corner 0.0779 mm.
    """
    from common import part_model
    from vision import matcher

    position_m, yaw_rad = _placement(cell_cfg, part_cfg, corner)
    _, detections = _find(cell, Pose.from_rpy(position_m, [0.0, 0.0, yaw_rad]))

    pose_fit = matcher.fit_pose(detections, part_model.load(part_cfg), vision_cfg)
    assert pose_fit.valid, f"invalid fit: {pose_fit.reason}"
    assert not pose_fit.ambiguous, "ambiguous fit; identity cannot be trusted"

    residual_rms_mm = pose_fit.residual_rms_m * 1000.0
    assert residual_rms_mm <= _RESIDUAL_RMS_THRESHOLD_MM, (
        f"{corner}: fit residual {residual_rms_mm:.4f} mm, limit {_RESIDUAL_RMS_THRESHOLD_MM} mm"
    )


# --- brightness gradient: a silent shift (2026-09-22) --------------------


def _apply_gradient(frame, severity: float):
    """Linear darkening from left to right: the counterpart of one sided lighting.

    `vision/degradation.py` cannot be imported here: an AST test keeps it open only
    to `app/measure_robustness.py` and its own test, because the module must not run
    on the production path. Same form, four lines.
    """
    from driver.camera import Frame

    image = frame.color.astype(np.float32)
    factor = np.linspace(1.0, 1.0 - severity, image.shape[1], dtype=np.float32)
    return Frame(
        color=np.clip(image * factor[None, :, None], 0, 255).astype(np.uint8),
        depth_m=frame.depth_m,
        timestamp_s=frame.timestamp_s,
    )


@pytest.mark.parametrize("corner", ["centre", "far_corner"])
def test_positions_stable_under_gradient(
    cell, cell_cfg, part_cfg: dict, corner
) -> None:
    """The real regression test: the silent row of the robustness table of §3.

    At gradient 0.4 (one edge of the plate 40% dark) the number of holes stayed
    right; what shifted was the position: 2.48 mm, 83% of the error budget. An
    operator looking at the count would think nothing had gone wrong, which is what
    the word "insidious" in the table refers to.

    The cause was one line in the detector: surface brightness was taken as a single
    75th percentile over the whole mask. At the dark end the threshold stays too high
    and the blob swells, at the bright end it stays too low and thins; the centroid
    shifts in two directions at the two ends.

    This test could not be written on a synthetic frame (the reason is at the end of
    tests/test_detector_synthetic.py): on a hand drawn plate the transition is one
    pixel wide, so the old code gives the same error too.
    """
    gradient_cfg = settings.get(_REGRESSION_CFG, "detector.gradient")
    severity = float(settings.get(gradient_cfg, "severity"))
    limit_mm = float(settings.get(gradient_cfg, "max_worst_error_mm"))

    part_scene, camera, detector = cell
    position_m, yaw_rad = _placement(cell_cfg, part_cfg, corner)
    part_scene.place(Pose.from_rpy(position_m, [0.0, 0.0, yaw_rad]))

    camera_pose_in_world = camera.get_pose_in_world()
    distorted = _apply_gradient(camera.capture_frame(), severity)
    detections = detector.find(distorted, camera.intrinsics_of(), camera_pose_in_world)

    match_list = _match(detections, part_scene.holes())
    assert len(match_list) == len(part_scene.holes()), (
        "hole count changed under the gradient"
    )

    worst = max(deviation for _, _, deviation in match_list)
    assert worst <= limit_mm, (
        f"{corner}: worst error {worst:.3f} mm under gradient {severity}, limit {limit_mm} mm"
    )


def test_filled_holes_not_taken_for_empty(cell) -> None:
    """Taking a filled hole for empty sends the arm onto the screw; the most expensive error."""
    part_scene, detections = _find(cell)
    for hole, detection, _ in _match(detections, part_scene.holes()):
        assert detection.state() == hole.state, f"{hole.name}: {detection.state()} != {hole.state}"
    assert any(d.state == STATE_FILLED for d in part_scene.holes())
    assert any(d.state == STATE_EMPTY for d in part_scene.holes())


def test_plate_angle_matches_truth(cell, cell_cfg, part_cfg) -> None:
    position_m, _ = _placement(cell_cfg, part_cfg, "centre")
    part_scene, detections = _find(cell, Pose.from_rpy(position_m, [0.0, 0.0, 0.3]))
    plate = next(t for t in detections if t.kind == KIND_PART)
    difference_deg = math.degrees(
        plate.pose_in_world.angle_distance_rad(part_scene.part_pose_in_world())
    )
    assert difference_deg < 2.0, f"plate angle error {difference_deg:.2f} deg"


def test_stable_across_layouts(cell) -> None:
    """Detection count and error do not degrade over successive random placements."""
    for _ in range(4):
        part_scene, detections = _find(cell)
        match_list = _match(detections, part_scene.holes())
        assert len(match_list) == len(part_scene.holes())
        assert (
            max(deviation for _, _, deviation in match_list) <= _RANDOM_WORST_THRESHOLD_MM
        )


def test_empty_table_reports_no_holes(cell) -> None:
    """Without a part an empty list is returned: not an error but an ordinary result."""
    part_scene, camera, detector = cell
    part_scene.place()
    part_scene.remove_part()

    camera_pose_in_world = camera.get_pose_in_world()
    detections = detector.find(
        camera.capture_frame(), camera.intrinsics_of(), camera_pose_in_world
    )
    assert not [t for t in detections if t.kind == KIND_HOLE]


# --- matching integration ------------------------------------------------
#
# The tests here run the whole chain: render -> detector -> matcher -> target list.
# The unit tests (test_matcher.py) test the mathematics with synthetic data; these
# test whether identity holds on a real image.


def test_identities_correct_on_real_image(cell, part_cfg: dict, vision_cfg: dict) -> None:
    """Is every detection tied to the right hole: the real gain of this step."""
    from common import part_model
    from vision import matcher

    model = part_model.load(part_cfg)
    part_scene, detections = _find(cell)
    pose_fit = matcher.fit_pose(detections, model, vision_cfg)

    assert pose_fit.valid, f"fit failed: {pose_fit.reason}"
    assert not pose_fit.ambiguous
    assert len(pose_fit.matches) == len(part_scene.holes())

    truths = {hole.name: hole for hole in part_scene.holes()}
    for matched in pose_fit.matches:
        actual = truths[matched.model.name]
        error_m = math.dist(
            actual.center_pose_in_world.position_m[:2],
            matched.detection.pose_in_world.position_m[:2],
        )
        # If it was tied to the right hole the error is far below the hole radius; tied to
        # a neighbour it would come out at least one hole pitch (70 mm).
        assert error_m < actual.diameter_m / 2.0, (
            f"{matched.model.name} was bound to the wrong blob: {error_m * 1000:.2f} mm"
        )


def test_fitted_position_better_than_raw_detection(cell, part_cfg: dict, vision_cfg: dict) -> None:
    """Does the sqrt(n) gain show on a real image too.

    Measured: raw 0.078 mm mean / 0.297 mm worst, fitted 0.033 / 0.101 mm. The
    average of all holes is used instead of the noise of a single one.
    """
    from common import part_model
    from kinematics import frames
    from vision import matcher

    model = part_model.load(part_cfg)
    top_surface_z_in_part = model.body_size_m[2] / 2.0

    raw_total = fitted_total = 0.0
    counter = 0
    for _ in range(3):
        part_scene, detections = _find(cell)
        pose_fit = matcher.fit_pose(detections, model, vision_cfg)
        assert pose_fit.valid

        truths = {hole.name: hole for hole in part_scene.holes()}
        for matched in pose_fit.matches:
            true_xy = truths[matched.model.name].center_pose_in_world.position_m[:2]
            wrapped = frames.compose(
                pose_fit.part_pose_in_world,
                Pose(
                    position_m=(*matched.model.center_xy_in_part_m, top_surface_z_in_part),
                    orientation_quat=(0.0, 0.0, 0.0, 1.0),
                ),
            )
            raw_total += math.dist(true_xy, matched.detection.pose_in_world.position_m[:2])
            fitted_total += math.dist(true_xy, wrapped.position_m[:2])
            counter += 1

    assert fitted_total < raw_total, (
        f"the fit did not improve: raw {raw_total / counter * 1000:.4f} mm, fitted "
        f"{fitted_total / counter * 1000:.4f} mm"
    )


def test_pin_hole_not_in_target_list(cell, part_cfg: dict, vision_cfg: dict) -> None:
    """End to end: on a real image the pin hole is found empty but does not become a target."""
    from common import part_model
    from skills import targets
    from vision import matcher

    model = part_model.load(part_cfg)
    part_scene, detections = _find(cell)
    pose_fit = matcher.fit_pose(detections, model, vision_cfg)
    items_list = targets.select(pose_fit, model, vision_cfg)

    assert items_list.valid
    pin_names = {hole.name for hole in model.holes if not hole.target}
    assert pin_names, "the recipe has no non-target hole; the test is meaningless"
    assert not (pin_names & {target.model_name for target in items_list.targets})

    # The pin hole must have been found in the image: it is skipped because of its
    # type, not because it was missed. If the two are confused, the test stays green
    # when the detector breaks.
    skipped_items = {skipped.model_name: skipped.reason for skipped in items_list.skipped_items}
    for name in pin_names:
        assert skipped_items.get(name) == targets.REASON_KIND_NOT_TARGET

    # Filled holes are not targets either.
    filled_names = {
        hole.name for hole in part_scene.holes() if hole.state == STATE_FILLED
    }
    assert not (filled_names & {target.model_name for target in items_list.targets})
    assert items_list.targets, "no target left; the test is meaningless"


# --- settings schema: the part.* / simulation.* split (phase B, B0) ------
#
# These tests do not render and run in under a second. What they protect is not a
# number but a boundary: the part recipe was split in two, and the split has to be
# kept on the code side as well.


def test_work_surface_matches_table_top(cell_cfg: dict) -> None:
    """The work surface height must equal the top of the table box.

    This number lives in two places: once as an explicit value and once derived from
    the geometry of the table box. It cannot be avoided, because the table is scene
    furniture while the surface height is the plane the detector intersects the ray
    with.

    If they drift apart nothing blows up: the detector intersects the wrong plane and
    all hole positions silently shift. In an oblique view the shift is proportional
    to the surface error: a 1 cm error in table height means ~8 mm of position error
    at a 40 degree incidence angle, twice the 3.0 mm budget.
    """
    tables = [
        box
        for box in settings.get(cell_cfg, "cell.boxes")
        if settings.get(box, "name") == "table"
    ]
    assert len(tables) == 1, "the cell is expected to have exactly one 'table' box"

    table_surface = tables[0]
    table_top_surface = (
        float(settings.get(table_surface, "pose_in_world.position_m")[2])
        + float(settings.get(table_surface, "size_m")[2]) / 2.0
    )
    declared = float(settings.get(cell_cfg, "cell.work_surface_height_m"))

    assert table_top_surface == pytest.approx(declared, abs=1e-9), (
        f"table top is at {table_top_surface} m but cell.work_surface_height_m is {declared} m"
    )


def _read_setting_keys(file_path: pathlib.Path) -> set[str]:
    """Collects the keys a module reads with settings.get / settings.if_present.

    A plain search in the source text is not enough: comments and docstrings mention
    key names too. Only real calls in the syntax tree are looked at.
    """
    tree = ast.parse(file_path.read_text(encoding="utf-8"))
    keys_list: set[str] = set()
    for node in ast.walk(tree):
        if not isinstance(node, ast.Call):
            continue
        function = node.func
        if not isinstance(function, ast.Attribute) or function.attr not in ("get", "if_present"):
            continue
        if len(node.args) < 2:
            continue
        path_node = node.args[1]
        if isinstance(path_node, ast.Constant) and isinstance(path_node.value, str):
            keys_list.add(path_node.value)
    return keys_list


def test_vision_layer_ignores_simulation_settings(part_cfg: dict) -> None:
    """The detector must not read the simulation.* section of the part recipe.

    The architectural criterion of PROJECT.md §3: the same application code runs in
    simulation and on the real arm. If the vision layer leans on sim data such as
    colour, mass, placement seed or which hole is filled, that criterion collapses:
    in a real cell those keys have no counterpart.

    A leaked read raises no error at run time: in simulation the key exists and the
    test stays green, and in a real cell it fails on the first run with
    SettingsError. So the check looks at the source, not at a run.
    """
    vision_root = pathlib.Path(__file__).resolve().parent.parent / "vision"
    for source in sorted(vision_root.glob("*.py")):
        leaks = {
            key
            for key in _read_setting_keys(source)
            if key.startswith("simulation.")
        }
        assert not leaks, (
            f"{source.name} reads the simulation.* section of the part recipe ({sorted(leaks)}); "
            "that section has no "
            "counterpart on a real cell"
        )


def test_sim_fields_split_from_physical_section(part_cfg: dict) -> None:
    """Keys that belong to sim are under simulation.*, not under part.*.

    The other half of the split. If one leaks back under part.*, teaching mode
    (app/teach.py) cannot fill it: the operator cannot measure colour with a caliper,
    nor know in advance which hole is filled; that comes from the image.
    """
    for key in (
        "body.color_rgba",
        "body.mass_kg",
        "holes.color_rgba",
        "holes.filled_color_rgba",
        "holes.filled_ones",
        "placement.seed",
    ):
        assert settings.if_present(part_cfg, f"simulation.{key}") is not None, (
            f"simulation.{key} is not in the recipe file"
        )
        assert settings.if_present(part_cfg, f"part.{key}") is None, (
            f"part.{key} is still in the physical section; it must move under simulation.*"
        )

    # The other direction: physical dimensions must stay under part.*. The detector
    # reads them (hole diameter, depth, screw head protrusion) and in a real cell each
    # has a counterpart measured with a caliper.
    for key in (
        "body.size_m",
        "holes.diameter_m",
        "holes.depth_m",
        "holes.filled_protrusion_m",
    ):
        assert settings.if_present(part_cfg, f"part.{key}") is not None, (
            f"part.{key} is gone; the physical dimension must stay in the recipe"
        )

    # The work surface is knowledge of the cell, not of the part; it must not be in the recipe.
    assert settings.if_present(part_cfg, "part.placement.surface_height_m") is None, (
        "surface height is in the part recipe; it belongs in the cell settings"
    )


def _code_directories() -> list[pathlib.Path]:
    """All production packages that read settings. Excluding tests/ and .venv."""
    root = pathlib.Path(__file__).resolve().parent.parent
    return [
        root / name
        for name in (
            "app",
            "ui",
            "common",
            "driver",
            "kinematics",
            "sim",
            "vision",
            "skills",
        )
    ]


def _leaf_keys(node, prefix: str = ""):
    """Gives every leaf of a settings dictionary as a dotted path."""
    if isinstance(node, dict) and node:
        for name, lower in node.items():
            yield from _leaf_keys(lower, f"{prefix}.{name}" if prefix else str(name))
    else:
        yield prefix


def _is_path_segment(read_values: tuple[str, ...], key: tuple[str, ...]) -> bool:
    """Whether the read path is a contiguous slice of the key path."""
    if not read_values or len(read_values) > len(key):
        return False
    return any(
        key[start_index : start_index + len(read_values)] == read_values
        for start_index in range(len(key) - len(read_values) + 1)
    )


def test_every_vision_setting_is_read_by_code() -> None:
    """Every key in config/vision.yaml must have a reader in the code.

    The reverse of the schema check. The other tests say "code must not read a
    setting that does not exist"; this one says "settings must not describe behaviour
    nobody reads".

    A violation is silent and it lies: until 2026-09-08 there were two dead settings,
    `detector.plate.thresholding` and `detector.hole.report_circularity`. Both stood
    in the file with reasoned comments, and the code read neither. Someone changing
    the value expects the behaviour to change and nothing happens. It is the "no
    numeric constants in code" rule of docs/CODING_RULES.md broken the other way
    round: the number is in settings, the behaviour is fixed in code.

    Matching looks at path parts, not at the full path: if the read path is a
    contiguous slice of the key's parts, the key counts as read. Two legitimate
    patterns require this and both really exist:

      - reading a sub dictionary: the matcher takes its own section and says
        "max_residual_m" inside it: the read path is the end of the key.
      - reading a subtree: `teaching.hole_kinds` is read once as the whole
        catalogue, and every type and field under it is consumed with it: the read
        path is the start of the key.

    Requiring the full path would raise a false alarm for both.
    """
    vision_path = (
        pathlib.Path(__file__).resolve().parent.parent / "config" / "vision.yaml"
    )
    keys_list = sorted(_leaf_keys(settings.load("vision.yaml")))
    assert keys_list, "vision.yaml read as empty; the test is meaningless"

    read_values: set[str] = set()
    for folder in _code_directories():
        for source in sorted(folder.rglob("*.py")):
            read_values |= _read_setting_keys(source)

    read_parts = [tuple(reading.split(".")) for reading in read_values]
    dead_keys = [
        key
        for key in keys_list
        if not any(
            _is_path_segment(pieces, tuple(key.split(".")))
            for pieces in read_parts
        )
    ]
    assert not dead_keys, (
        f"the code never reads these keys in {vision_path.name}: {dead_keys}. Read them or delete "
        "them; a setting with "
        "no effect is misleading."
    )


def test_unknown_thresholding_method_rejected(
    vision_cfg: dict, part_cfg: dict, cell_cfg: dict
) -> None:
    """The thresholding setting is really read: an unknown value raises an error.

    This is the proof that the setting is not dead. If it silently fell back to Otsu,
    the setting would start lying again and the schema test above could not catch it:
    that one asks "is it read", not "does it have an effect".
    """
    distorted = copy.deepcopy(vision_cfg)
    distorted["detector"]["plate"]["thresholding"] = "adaptive"
    with pytest.raises(DetectorError):
        factory.make_detector(distorted, part_cfg, cell_cfg)
