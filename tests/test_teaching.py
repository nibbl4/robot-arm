"""Tests of teaching mode (PROJECT.md §2 item 8, phase B).

The tests do not render: vision/teaching.py is a pure module, it consumes a list of
detections and produces a recipe. Since no simulator is opened the suite runs in
under a second. End to end verification is the job of app/teach.py --measure.

What is protected is not a number but a division: the system measures positions, the
operator declares plate size, hole diameter and hole type. If the division blurs,
the system starts giving numbers to things it cannot measure.
"""

from __future__ import annotations

import math

import pytest
import yaml

from common import part_model
from driver.base import Pose
from vision import teaching
from vision.detector import KIND_HOLE, KIND_PART, Detection

# This file is heavy: it opens a PyBullet connection and/or renders frames
# (phase 18 PR 6g). It can be left out with `pytest -m "not heavy"`.
pytestmark = pytest.mark.heavy



# The same number the matcher uses (config/vision.yaml).
_MAX_RESIDUAL_M = 0.003


def _hole_detection(x: float, y: float, diameter_m: float = 0.012) -> Detection:
    return Detection(
        kind=KIND_HOLE,
        pose_in_world=Pose(position_m=(x, y, 0.306), orientation_quat=(0.0, 0.0, 0.0, 1.0)),
        confidence=0.9,
        attributes={"status": "empty", "diameter_m": diameter_m},
    )


def _plate_detection(x: float = 0.0, y: float = 0.0, yaw: float = 0.0) -> Detection:
    return Detection(
        kind=KIND_PART,
        pose_in_world=Pose.from_rpy([x, y, 0.306], [0.0, 0.0, yaw]),
        confidence=1.0,
        attributes={"long_edge_m": 0.24},
    )


def _declaration(kind_assignments: dict | None = None) -> dict:
    return {
        "size_m": [0.24, 0.16, 0.006],
        "diameter_m": 0.012,
        "depth_m": 0.004,
        "filled_protrusion_m": 0.002,
        "default_kind": "screw",
        "yaw_range_rad": [-0.5, 0.5],
        "kind_assignments": kind_assignments or {},
        "kinds": {
            "screw": {"target": True},
            "pin": {"target": False},
            "through": {"target": False},
        },
    }


# --- bringing down into the plate frame ----------------------------------


def test_holes_reduced_to_plate_frame() -> None:
    """A world coordinate is converted into a coordinate fixed to the part.

    What goes into the recipe is the number that stays the same wherever the part sits
    on the table. Shifting the plate 0.5 m must not change the hole positions.
    """
    hole_in_world = (0.55, 0.02)
    reduced = teaching.to_plate_frame(
        [_plate_detection(x=0.50, y=0.0), _hole_detection(*hole_in_world)]
    )
    assert reduced is not None
    _, points = reduced

    assert len(points) == 1
    assert points[0][0] == pytest.approx(0.05, abs=1e-9)
    assert points[0][1] == pytest.approx(0.02, abs=1e-9)


def test_rotated_plate_same_local_position() -> None:
    """When the plate turns, the same hole must give the same local coordinate."""
    yaw = 0.4
    local_x, local_y = 0.07, -0.04
    world_x = 0.50 + local_x * math.cos(yaw) - local_y * math.sin(yaw)
    world_y = 0.00 + local_x * math.sin(yaw) + local_y * math.cos(yaw)

    reduced = teaching.to_plate_frame(
        [_plate_detection(x=0.50, y=0.0, yaw=yaw), _hole_detection(world_x, world_y)]
    )
    assert reduced is not None
    _, points = reduced
    assert points[0][0] == pytest.approx(local_x, abs=1e-6)
    assert points[0][1] == pytest.approx(local_y, abs=1e-6)


def test_without_plate_hole_position_meaningless() -> None:
    """Without an anchor point hole positions mean nothing."""
    assert teaching.to_plate_frame([_hole_detection(0.55, 0.02)]) is None


# --- merging the rounds --------------------------------------------------


def test_rounds_averaged_and_spread_reported() -> None:
    """The position is the mean of the rounds; the spread is reported separately.

    Reporting the spread is required: averaging hides noise. Vibration or a sliding
    part shows only in the spread.
    """
    rounds = [
        [(0.070, -0.040, 0.012)],
        [(0.072, -0.040, 0.012)],
        [(0.068, -0.040, 0.012)],
    ]
    result = teaching.merge(rounds, _MAX_RESIDUAL_M, 0.8)

    assert result.valid
    assert len(result.holes) == 1
    hole = result.holes[0]
    assert hole.center_xy_in_part_m[0] == pytest.approx(0.070, abs=1e-9)
    assert hole.sightings == 3
    # Two rounds off by ±2 mm, one exactly in the middle: RMS = sqrt(2/3)*2 mm
    assert hole.spread_m == pytest.approx(0.002 * math.sqrt(2.0 / 3.0), abs=1e-9)
    assert hole.worst_error_m == pytest.approx(0.002, abs=1e-9)


def test_ghost_blob_rejected() -> None:
    """A cluster not seen in most rounds does not enter the recipe.

    A reflection or shadow appearing in a single frame builds a cluster too. Without
    this filter a phantom hole enters the taught recipe and the arm descends into empty
    space: an error that ruins a part in production and never shows in the error figure.
    """
    actual = (0.070, -0.040, 0.012)
    rounds = [[actual] for _ in range(10)]
    rounds[0].append((0.0, 0.0, 0.012))  # a blob seen in only one round

    result = teaching.merge(rounds, _MAX_RESIDUAL_M, 0.8)

    assert result.valid
    assert [hole.center_xy_in_part_m[0] for hole in result.holes] == [
        pytest.approx(0.070, abs=1e-9)
    ]
    assert result.rejected_clusters == 1


def test_neighbour_hole_not_merged_into_cluster() -> None:
    """The matching threshold is smaller than the hole radius: no slipping to a neighbour."""
    rounds = [[(0.0, 0.0, 0.012), (0.070, 0.0, 0.012)] for _ in range(4)]
    result = teaching.merge(rounds, _MAX_RESIDUAL_M, 0.8)
    assert len(result.holes) == 2


def test_ordering_deterministic_despite_noise() -> None:
    """Names must reflect the real arrangement of the holes, not the order of the noise.

    Regression: raw (y, x) sorting did not provide this. The y values of holes on the
    same row do not come out equal because of measurement noise
    (-0.040024 / -0.039998 / -0.039968 m, values from a real run), so the comparison
    ended at the first field and x never came into play. Result: teaching the same
    plate twice could give different names, and the name is the identity used for
    matching.
    """
    rounds = [
        [
            (0.070047, -0.039998, 0.012),
            (-0.069983, -0.040024, 0.012),
            (-0.000037, -0.039968, 0.012),
            (0.069832, 0.039924, 0.012),
            (-0.069975, 0.040020, 0.012),
            (0.000050, 0.040057, 0.012),
        ]
        for _ in range(4)
    ]
    result = teaching.merge(rounds, _MAX_RESIDUAL_M, 0.8)

    assert result.valid
    x_order = [hole.center_xy_in_part_m[0] for hole in result.holes]
    y_order = [hole.center_xy_in_part_m[1] for hole in result.holes]

    # First the lower row (y<0), then the upper; x increasing in each row.
    assert all(y < 0 for y in y_order[:3]) and all(y > 0 for y in y_order[3:])
    assert x_order[:3] == sorted(x_order[:3])
    assert x_order[3:] == sorted(x_order[3:])


def test_teaching_without_rounds_rejected() -> None:
    result = teaching.merge([], _MAX_RESIDUAL_M, 0.8)
    assert not result.valid
    assert result.reason == teaching.REASON_TOO_FEW_ROUNDS


# --- yaw check ------------------------------------------------------------


def test_plate_outside_yaw_range_rejected() -> None:
    """If the plate is not lying in the declared feed direction, teaching is rejected.

    A list measured from a plate lying the wrong way round is consistent in itself and
    causes no error anywhere; it is just 180° turned relative to the truth of the part,
    and identities are assigned reversed on every run. For things that are silently
    wrong like this, the check has to be made at teaching time.
    """
    assert teaching.yaw_accepted(_plate_detection(yaw=0.2).pose_in_world, [-0.5, 0.5])
    assert not teaching.yaw_accepted(_plate_detection(yaw=1.4).pose_in_world, [-0.5, 0.5])


def test_unknown_feed_direction_skips_yaw_check() -> None:
    """With a null range no check is made; the matcher reports the ambiguity."""
    assert teaching.yaw_accepted(_plate_detection(yaw=2.5).pose_in_world, None)


# --- turning into a recipe: measured and declared -------------------------


def _sample_result() -> teaching.TeachingResult:
    rounds = [
        [
            (-0.070, -0.040, 0.012),
            (0.000, -0.040, 0.012),
            (0.070, -0.040, 0.012),
            (-0.070, 0.040, 0.012),
            (0.000, 0.040, 0.012),
            (0.070, 0.040, 0.012),
        ]
        for _ in range(4)
    ]
    return teaching.merge(rounds, _MAX_RESIDUAL_M, 0.8)


def test_recipe_has_explicit_list_not_grid() -> None:
    """The positions were measured, not derived from a grid; the format must show that."""
    recipe = teaching.to_recipe(
        "plate_v2", _sample_result(), _declaration(), _declaration()["kinds"]
    )
    holes = recipe["part"]["holes"]

    assert holes["grid"] is None
    assert len(holes["extra_holes"]) == 6
    assert holes["special_kinds"] == []


def test_declared_kind_carried_into_recipe() -> None:
    """The type comes from the operator; the system cannot measure it (pin and screw look the same).
    """
    declaration = _declaration({"hole_0": "pin", "hole_4": "through"})
    recipe = teaching.to_recipe("plate_v2", _sample_result(), declaration, declaration["kinds"])

    kinds = {
        hole["name"]: hole["kind"] for hole in recipe["part"]["holes"]["extra_holes"]
    }
    assert kinds["hole_0"] == "pin"
    assert kinds["hole_4"] == "through"
    assert kinds["hole_1"] == "screw", "an unassigned hole should get the default type"


def test_name_unchanged_when_kind_changes() -> None:
    """The name is the identity and does not carry the type.

    If the name carried the type, marking a hole as a pin would change its name too and
    break the identity; besides, the flag declaring the type (--kind <name>=<type>)
    uses that name.
    """
    result = _sample_result()
    without_kind = teaching.to_recipe("p", result, _declaration(), _declaration()["kinds"])
    declaration = _declaration({"hole_0": "pin"})
    with_kind = teaching.to_recipe("p", result, declaration, declaration["kinds"])

    def names(recipe):
        return [d["name"] for d in recipe["part"]["holes"]["extra_holes"]]
    assert names(without_kind) == names(with_kind)
    assert all(not name.startswith("screw") for name in names(with_kind))


def test_recipe_has_no_simulation_section() -> None:
    """Teaching measures a real part; it does not produce scene decoration.

    Colour, mass and which hole is filled belong to the simulation (phase B, B0) and
    are not things the operator can measure with a caliper.
    """
    recipe = teaching.to_recipe(
        "plate_v2", _sample_result(), _declaration(), _declaration()["kinds"]
    )
    assert "simulation" not in recipe


def test_recipe_without_sim_section_can_be_scene_part(cell_cfg) -> None:
    """A taught recipe must be able to be the scene's part without being edited by hand.

    The other half of the test above and the precondition of phase 17's "open from the
    panel with one key". The section is not in the recipe, which is right, but until
    2026-09-08 sim/scene.py read it as mandatory: all six fields (body colour, mass,
    hole colours, roaming ranges) raised SettingsError. The operator had to open YAML
    and write colours; this was the only concrete obstacle contradicting the "operator
    who cannot program" condition of §2 item 8.

    Note: this flaw does not show with `--part`: that flag only changes the model the
    detector fits, not the scene's part. The scene part is set by
    cell.part.definition_file and the flaw only appears there. So the test builds the
    scene directly.
    """
    from common import factory, settings
    from sim.scene import PartScene

    recipe = teaching.to_recipe(
        "plate_v2", _sample_result(), _declaration(), _declaration()["kinds"]
    )
    assert "simulation" not in recipe, "precondition: the recipe has no scene decoration"

    arm = factory.make_robot_driver(settings.load("robot.yaml"), cell_cfg)
    arm.connect()
    try:
        scene = PartScene(recipe, cell_cfg, arm.client())
        pose = scene.place()
    finally:
        arm.disconnect()

    # The part is on the table and its holes are as they come from the model.
    assert pose.position_m[2] == pytest.approx(
        float(settings.get(cell_cfg, "cell.work_surface_height_m"))
        + float(settings.get(recipe, "part.body.size_m")[2]) / 2.0,
        abs=1e-9,
    )
    assert len(scene.holes()) == len(settings.get(recipe, "part.holes.extra_holes"))


def test_recipe_sim_section_beats_cell_default(cell_cfg) -> None:
    """Defaults only fill the gap; they do not overwrite an existing value.

    Otherwise recipes that measured their own colour and roaming envelope, such as
    plate_small, would silently drop to the cell's default, and all the measurements of
    §3 would have been taken at a single point: the error would shrink falsely.
    """
    from common import factory, settings
    from sim.scene import PartScene

    part_cfg = settings.load(settings.get(cell_cfg, "cell.part.definition_file"))

    default_x = settings.get(
        cell_cfg, "cell.part.simulation_defaults.placement.random.x_range_m"
    )
    recipe_x = settings.get(part_cfg, "simulation.placement.random.x_range_m")
    assert list(recipe_x) != list(default_x), "the test is meaningless: the two ranges are equal"

    arm = factory.make_robot_driver(settings.load("robot.yaml"), cell_cfg)
    arm.connect()
    try:
        scene = PartScene(part_cfg, cell_cfg, arm.client())
        poses = [scene.place().position_m[0] for _ in range(5)]
    finally:
        arm.disconnect()

    assert min(poses) >= float(recipe_x[0]) and max(poses) <= float(recipe_x[1])
    assert len(set(poses)) > 1, "the recipe envelope was ignored; the part is at a single point"


def test_written_recipe_can_be_read_back(tmp_path) -> None:
    """Round trip: the produced recipe must pass the existing chain unchanged.

    The whole value of teaching mode depends on this. If the recipe cannot be read,
    teaching has produced a file the system cannot use.
    """
    declaration = _declaration({"hole_0": "pin"})
    recipe = teaching.to_recipe("plate_v2", _sample_result(), declaration, declaration["kinds"])

    file = tmp_path / "plate_v2.yaml"
    file.write_text(yaml.safe_dump(recipe, allow_unicode=True), encoding="utf-8")
    reloaded = yaml.safe_load(file.read_text(encoding="utf-8"))

    model = part_model.load(reloaded)

    assert model.name == "plate_v2"
    assert len(model.holes) == 6
    # A recipe without a grid has no rows/columns; the matcher does not look at them anyway.
    assert all(hole.row is None and hole.col is None for hole in model.holes)
    # A declared pin is not a target; the arm does not go there.
    assert model.hole("hole_0").kind == "pin"
    assert not model.hole("hole_0").target
    assert len(model.target_holes()) == 5


def test_clustering_independent_of_measurement_order() -> None:
    """The same measurements arriving in a different order must cluster the same.

    Regression: the clustering threshold used to be applied against the running mean of
    the cluster, so the acceptance radius drifted as members joined. A single hole
    could split into several clusters depending on the order the measurements arrived,
    which means a phantom or a missing hole in the recipe.

    The measurements are from the real working region: an app/teach.py --measure run
    measured a spread of 0.084 mm, while the threshold is 3 mm.
    """
    measurements = [
        (0.070000, -0.040000, 0.012),
        (0.070084, -0.039950, 0.012),
        (0.069930, -0.040061, 0.012),
        (0.070045, -0.039972, 0.012),
    ]

    for order in ([0, 1, 2, 3], [3, 1, 0, 2], [2, 3, 1, 0], [1, 0, 3, 2]):
        rounds = [[measurements[idx]] for idx in order]
        result = teaching.merge(rounds, _MAX_RESIDUAL_M, 0.8)

        assert result.valid, f"order {order} broke teaching"
        assert len(result.holes) == 1, (
            f"order {order}: a single hole was split into {len(result.holes)} clusters"
        )
        assert result.holes[0].sightings == 4


def test_clustering_may_split_near_spread_threshold() -> None:
    """The limit of clustering: if the spread exceeds half the threshold, order matters.

    This is not a flaw but the mathematical limit of single pass clustering: if two
    measurements are farther apart than the threshold, no ordering can put them on the
    same hole. Between 0.072 and 0.068 there are 4 mm, the threshold is 3 mm: whichever
    is the anchor, the other stays out.

    The test exists not to catch this but to keep in writing where the limit is: that is
    why the max_spread_mm threshold in config/vision.yaml must be kept below half of
    matcher.max_residual_m. The real spread measured 0.084 mm, so this region is never
    entered.
    """
    measurements = [(0.072, -0.040, 0.012), (0.070, -0.040, 0.012), (0.068, -0.040, 0.012)]
    cluster_counts = set()

    for order in ([0, 1, 2], [1, 0, 2], [2, 1, 0]):
        result = teaching.merge(
            [[measurements[idx]] for idx in order], _MAX_RESIDUAL_M, 0.0
        )
        cluster_counts.add(len(result.holes))

    assert len(cluster_counts) > 1, (
        "while the spread exceeds the threshold, clustering should depend on order; if it does "
        "not, the limit this test relies on has changed"
    )


# --- tool: end to end teaching (renders, runs once) -----------------------
#
# The pattern of tests/test_calibration.py: the expensive run is done once in a
# module scoped fixture and the tests share the result. The frame count is lowered
# from the setting; the real run is the job of app/teach.py, the aim here is to see
# that the tool is not broken.


@pytest.fixture(scope="module")
def teaching_run(robot_cfg, cell_cfg):
    import copy

    from app import teach as teach_tool
    from common import factory, settings

    # robot_cfg/cell_cfg from tests/conftest.py (phase 18 PR 6g).
    vision_cfg = copy.deepcopy(settings.load("vision.yaml"))
    # 2 frames per pose in the test: 3 scan poses × 2 = 6 rounds. Rendering is
    # expensive (~0.65 s/frame) and the question here is "does the tool work", not "how
    # well".
    vision_cfg["teaching"]["frames_per_pose"] = 2

    # The numbers the operator declares with a caliper. Read from the part in the
    # cell, not written by hand: whichever plate was put in the scene is what the
    # operator measures. Written by hand the two silently drifted apart: in phase 8
    # the cell moved to plate_small, the declaration here stayed at 0.24x0.16, and
    # teaching never found the plate ("plate_not_found", 0 rounds).
    part_in_scene = settings.load(settings.get(cell_cfg, "cell.part.definition_file"))
    declaration = {
        "size_m": list(settings.get(part_in_scene, "part.body.size_m")),
        "diameter_m": float(settings.get(part_in_scene, "part.holes.diameter_m")),
        "depth_m": float(settings.get(part_in_scene, "part.holes.depth_m")),
        "filled_protrusion_m": float(
            settings.get(part_in_scene, "part.holes.filled_protrusion_m")
        ),
        "default_kind": "screw",
        "yaw_range_rad": list(
            settings.get(part_in_scene, "part.orientation_prior.yaw_range_rad")
        ),
        "kind_assignments": {"hole_0": "pin"},
        "kinds": {
            "screw": {"target": True},
            "pin": {"target": False},
            "through": {"target": False},
        },
    }

    arm = factory.make_robot_driver(robot_cfg, cell_cfg)
    arm.connect()
    camera = factory.make_camera(cell_cfg, arm)
    camera.connect()
    detector = factory.make_detector(
        vision_cfg, teach_tool._temporary_recipe(declaration), cell_cfg
    )
    part_scene = factory.make_part_scene(cell_cfg, arm)
    part_scene.place()

    try:
        rounds, plate_poses = teach_tool._collect_rounds(
            arm, camera, detector, robot_cfg, cell_cfg, vision_cfg
        )
    finally:
        camera.disconnect()
        arm.disconnect()

    result = teaching.merge(
        rounds,
        max_residual_m=_MAX_RESIDUAL_M,
        min_sighting_ratio=float(vision_cfg["teaching"]["min_sighting_ratio"]),
    )
    yield {
        "result": result,
        "declaration": declaration,
        "plate_poses": plate_poses,
        "true_holes": part_scene.holes(),
    }


def test_tool_finds_all_scene_holes(teaching_run) -> None:
    result = teaching_run["result"]
    assert result.valid, result.reason
    assert len(result.holes) == len(teaching_run["true_holes"])
    assert result.rejected_clusters == 0, "a phantom blob formed a cluster"


def test_taught_positions_close_to_truth(teaching_run) -> None:
    """The accuracy of teaching: in simulation the truth is known and it is measured against it.

    The threshold is a few times the measured value; its job is not to say "is teaching
    good" but to catch degradation. Measurement log (12 rounds,
    app/teach.py --measure): mean 0.070 mm, worst 0.185 mm. Budget 3.0 mm (PROJECT.md §3).
    """
    result = teaching_run["result"]
    truths = [
        hole.center_pose_in_part.position_m[:2]
        for hole in teaching_run["true_holes"]
    ]

    errors_mm = []
    for measured in result.holes:
        nearest = min(
            math.dist(measured.center_xy_in_part_m, actual) for actual in truths
        )
        errors_mm.append(nearest * 1000.0)

    # Limits from settings; measured 0.070 mean / 0.185 worst (config/regression.yaml).
    from common import settings as _settings

    _reg = _settings.load("regression.yaml")
    worst_limit = float(_settings.get(_reg, "teaching.max_worst_error_mm"))
    mean_limit = float(_settings.get(_reg, "teaching.max_mean_error_mm"))

    assert max(errors_mm) < worst_limit, (
        f"worst error {max(errors_mm):.4f} mm, limit {worst_limit} mm"
    )
    assert sum(errors_mm) / len(errors_mm) < mean_limit


def test_tool_keeps_spread_below_threshold(teaching_run) -> None:
    """Measured 0.084 mm; the threshold in config/vision.yaml is 0.5 mm."""
    from common import settings

    limit_mm = float(
        settings.get(settings.load("vision.yaml"), "teaching.thresholds.max_spread_mm")
    )
    assert teaching_run["result"].max_spread_m * 1000.0 < limit_mm


def test_tool_output_passes_pipeline(teaching_run, tmp_path) -> None:
    """The taught recipe must pass the existing chain unchanged.

    The whole value of teaching mode depends on this: if the file is produced and the
    system cannot use it, the job is not done.
    """
    from app import teach as teach_tool

    declaration = teaching_run["declaration"]
    recipe = teaching.to_recipe(
        "plate_tool", teaching_run["result"], declaration, declaration["kinds"]
    )
    file = tmp_path / "plate_tool.yaml"
    teach_tool._write_recipe(file, recipe, teaching_run["result"], declaration)

    reloaded = yaml.safe_load(file.read_text(encoding="utf-8"))
    model = part_model.load(reloaded)

    assert len(model.holes) == len(teaching_run["result"].holes)
    assert not model.hole("hole_0").target, "a declared pin must not be a target"
    # The header must say which numbers were measured and which declared.
    text = file.read_text(encoding="utf-8")
    assert "Measured" in text and "Declared" in text


def test_tool_finds_plate_within_yaw_range(teaching_run) -> None:
    """The scene places the part in the declared feed direction; teaching must see it."""
    interval = teaching_run["declaration"]["yaw_range_rad"]
    assert teaching_run["plate_poses"]
    assert all(teaching.yaw_accepted(pose, interval) for pose in teaching_run["plate_poses"])


# --- symmetry warning (phase 17, identity/symmetry) -----------------------
#
# In a symmetric pattern nothing in the image says which end of the part faces
# forward. The matcher does not make it up and reports it as ambiguous, but the
# operator only sees that report while the arm is working. Asking at teaching time is
# free; correcting it later means teaching again.


def _hole(name: str, x: float, y: float) -> teaching.MeasuredHole:
    return teaching.MeasuredHole(
        name=name, center_xy_in_part_m=(x, y), sightings=12,
        spread_m=2e-5, worst_error_m=4e-5, measured_diameter_m=0.0133,
    )


def test_grid_pattern_found_symmetric() -> None:
    """A 2x3 grid maps onto itself under a 180° turn: the plate in the cell."""
    holes = tuple(
        _hole(f"hole_{order}", x, y)
        for order, (x, y) in enumerate(
            (dx, dy) for dy in (-0.020, 0.020) for dx in (-0.035, 0.0, 0.035)
        )
    )
    assert teaching.is_symmetric(holes, _MAX_RESIDUAL_M)


def test_one_hole_breaking_symmetry_is_enough() -> None:
    """With one hole shifted the pattern no longer maps onto itself.

    In real parts this is usually what breaks symmetry: a single marker hole. The test
    pins that it is enough; if it were not, adding a breaking hole would be pointless.
    """
    holes = (
        _hole("hole_0", -0.035, -0.020),
        _hole("hole_1", 0.0, -0.020),
        _hole("hole_2", 0.035, -0.020),
        _hole("hole_3", -0.035, 0.020),
        _hole("hole_4", 0.0, 0.020),
        _hole("hole_5", 0.020, 0.020),      # shifted
    )
    assert not teaching.is_symmetric(holes, _MAX_RESIDUAL_M)


def test_tolerance_same_order_as_matcher() -> None:
    """The threshold must be `max_residual_m`: the matcher's "same hole" distance.

    If the symmetry test were stricter, a part the matcher would find ambiguous would
    not count as symmetric for us and the warning would never appear, so the warning
    would miss the real danger.
    """
    # Tested with three holes, not two: a two point set is always symmetric about
    # its own centroid, where tolerance cannot distinguish anything (see the test
    # below).
    def _order(shift_m: float):
        return (
            _hole("hole_0", -0.035, 0.0),
            _hole("hole_1", 0.0, 0.0),
            _hole("hole_2", 0.035 - shift_m, 0.0),
        )

    assert teaching.is_symmetric(_order(_MAX_RESIDUAL_M), _MAX_RESIDUAL_M)
    assert not teaching.is_symmetric(_order(_MAX_RESIDUAL_M * 3.0), _MAX_RESIDUAL_M)


def test_two_holes_always_symmetric() -> None:
    """A two point pattern is always 180° symmetric about its own centre.

    A mathematical fact, not a flaw, and the consequence is this: since
    `min_detections` is 2, a part with two holes taught without a prior always warns.
    That is right: orientation cannot be solved from two holes.
    """
    for second_x in (0.01, 0.035, 0.2):
        holes = (_hole("hole_0", -0.035, 0.0), _hole("hole_1", second_x, 0.0))
        assert teaching.is_symmetric(holes, _MAX_RESIDUAL_M)


def test_single_hole_not_considered_symmetric() -> None:
    """With a single hole orientation cannot be solved anyway; teaching rejects it at `min_holes`.
    """
    assert not teaching.is_symmetric((_hole("hole_0", 0.0, 0.0),), _MAX_RESIDUAL_M)
    assert not teaching.is_symmetric((), _MAX_RESIDUAL_M)
