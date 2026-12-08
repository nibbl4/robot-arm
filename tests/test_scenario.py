"""End to end scenario tests: in the real simulation, the arm actually moves.

They are expensive (render + motion), so few rounds are run. The actual
measurement is the job of app/scenario.py. The questions here are: does the arm
really go, does it go to the right holes, and does the system return to a known
state when a round ends.

The most critical test is `test_pin_and_filled_holes_not_visited`: it catches an
error that never shows in the error figure. If the arm goes to the wrong hole with
millimetre precision, the error comes out perfect and in production the part is
ruined.
"""

from __future__ import annotations

import math

import pytest

from common import factory, part_model, settings
from driver.base import StatusCode
from skills import scan as scan_skill
from skills.cell import Cell
from skills.results import REASON_OK
from skills.tour import tour_targets

# This file is heavy: it opens a PyBullet connection and/or renders frames
# (phase 18 PR 6g). It can be left out with `pytest -m "not heavy"`.
pytestmark = pytest.mark.heavy




# Regression limit of the primary criterion of §3. The number did not change
# (1.0 mm), only its place: instead of a constant in code it is read from
# config/regression.yaml (docs/CODING_RULES.md). The measurement log and why it was
# not tightened are there.
_TIP_ERROR_THRESHOLD_MM = float(
    settings.get(settings.load("regression.yaml"), "scenario.max_tip_error_mm")
)


@pytest.fixture(scope="module")
def scenario_cfg() -> dict:
    return settings.load("scenarios/hole_tour.yaml")


@pytest.fixture(scope="module")
def cell_and_scene(scenario_cfg: dict, robot_cfg, cell_cfg):
    # Settings come from tests/conftest.py (phase 18 PR 6g).
    vision_cfg = settings.load("vision.yaml")
    part_cfg = settings.load(settings.get(scenario_cfg, "scenario.part"))

    arm = factory.make_robot_driver(robot_cfg, cell_cfg)
    arm.connect()
    camera = factory.make_camera(cell_cfg, arm)
    camera.connect()
    part_scene = factory.make_part_scene(cell_cfg, arm)

    cell = Cell(
        arm=arm,
        camera=camera,
        detector=factory.make_detector(vision_cfg, part_cfg, cell_cfg),
        model=part_model.load(part_cfg),
        robot_cfg=robot_cfg,
        cell_cfg=cell_cfg,
        vision_cfg=vision_cfg,
    )
    yield cell, part_scene
    camera.disconnect()
    arm.disconnect()


def _step(scenario_cfg: dict, skill_name: str) -> dict:
    for step in settings.get(scenario_cfg, "scenario.steps"):
        if settings.get(step, "skill") == skill_name:
            return step
    raise AssertionError(f"the recipe has no {skill_name} step")


@pytest.fixture(scope="module")
def one_round(cell_and_scene, scenario_cfg: dict):
    """Runs one full round: the part is placed, scanned and the targets visited."""
    cell, part_scene = cell_and_scene
    part_scene.place()

    scan_result = scan_skill.scan_part(cell, _step(scenario_cfg, "scan_part"))
    assert scan_result.success, f"scan failed: {scan_result.reason}"

    tour = tour_targets(
        cell,
        scan_result.targets,
        settings.get(_step(scenario_cfg, "tour_targets"), "at_each_target"),
    )
    return cell, part_scene, scan_result, tour


def test_arm_actually_reaches_every_target(one_round) -> None:
    _, _, scan_result, tour = one_round

    assert len(tour.touches) == len(scan_result.targets)
    assert tour.failed_count == 0, f"failed touch: {tour.reason}"
    for touch_record in tour.touches:
        assert touch_record.success
        assert touch_record.tip_pose_in_world is not None


def test_pin_and_filled_holes_not_visited(one_round) -> None:
    """The error the error figure does not show: going to the wrong hole, not the wrong place.

    Tip positions are compared with the true hole positions; whichever hole the arm
    stood over must be a target.
    """
    _, part_scene, _, tour = one_round
    truths = list(part_scene.holes())
    off_target = [d for d in truths if d.kind != "screw" or d.state != "empty"]
    assert off_target, "the recipe has no non-target hole; the test is meaningless"

    for touch_record in tour.touches:
        tip_xy = touch_record.tip_pose_in_world.position_m[:2]
        nearest = min(
            truths, key=lambda d: math.dist(d.center_pose_in_world.position_m[:2], tip_xy)
        )
        assert nearest.kind == "screw", (
            f"the arm descended into hole {nearest.kind}: {nearest.name}"
        )
        assert nearest.state == "empty", f"the arm descended into a filled hole: {nearest.name}"
        assert nearest.name == touch_record.model_name, "identity and actual position disagree"


def test_tip_stops_over_hole_center(one_round) -> None:
    """Primary criterion of §3: offset from the hole centre when the tip is down.

    The threshold was set by measuring. The measurement was repeated on 2026-09-05 with
    the new arm (app/scenario.py --rounds 20, 60 touches, all successful):

        total   mean 0.366 mm · median 0.356 · worst 0.506 · std 0.066
        ├─ target component (vision) mean 0.020 · worst 0.050 mm
        └─ arm component             mean 0.351 · worst 0.488 mm

    The old numbers (0.058 / 0.118 mm) belonged to the KUKA iiwa and the full size
    plate and could not be carried over. The error is now dominated by the arm, not by
    vision: the servo tracking error of the small arm is larger than that of the big
    one. There is still plenty of room in the 3.0 mm budget of §3.

    The limit is about twice the measured worst; its job is not to say "is the arm
    good" but to catch degradation (for instance, if yaw alignment is lost the targets
    cannot be solved at all, and if the linear speed returns to its old value the
    descent path deviates by 16 mm).
    """
    _, part_scene, _, tour = one_round
    truths = {d.name: d for d in part_scene.holes()}

    for touch_record in tour.touches:
        actual = truths[touch_record.model_name]
        error_mm = (
            math.dist(
                touch_record.tip_pose_in_world.position_m[:2],
                actual.center_pose_in_world.position_m[:2],
            )
            * 1000.0
        )
        assert error_mm < _TIP_ERROR_THRESHOLD_MM, (
            f"{touch_record.model_name}: error {error_mm:.3f} mm, limit {_TIP_ERROR_THRESHOLD_MM} "
            "mm"
        )


def test_tip_stops_at_hole_mouth_without_entering(one_round) -> None:
    """The tip stops at the hole mouth (descent_depth_m = 0); it does not go into the plate."""
    _, part_scene, _, tour = one_round
    top_surface_z = part_scene.top_surface_height_m()

    for touch_record in tour.touches:
        z = touch_record.tip_pose_in_world.position_m[2]
        assert z == pytest.approx(top_surface_z, abs=0.005), f"{touch_record.model_name}: z={z:.5f}"


def test_returns_to_start_after_round(one_round) -> None:
    """Starting from a known point makes inverse kinematics deterministic."""
    cell, _, _, _ = one_round

    assert scan_skill.return_to_start(cell) == REASON_OK
    state = cell.arm.get_state()
    assert state.state is StatusCode.READY
    expected = settings.get(cell.robot_cfg, "robot.start_joint_angles_rad")
    tolerance = float(settings.get(cell.robot_cfg, "motion.joint_tolerance_rad"))
    for current, target in zip(state.joint_angles_rad, expected):
        assert abs(current - target) <= tolerance


def test_scan_skips_non_target_holes_with_reason(one_round) -> None:
    _, _, scan_result, _ = one_round
    reasons = {skipped.reason for skipped in scan_result.skipped_items}

    assert scan_result.skipped_items, "no hole was skipped; the test is meaningless"
    assert "kind_not_target" in reasons


# --- cycle time regression limit (§3, 2026-09-09) ------------------------
#
# The "cycle time target" field of §3 is empty and stays so: the specification of the
# first real job will set it, and there is no such job. A made up target says nothing
# whether it is met or not.
#
# The limit here does a different job: it catches degradation. A change that lowers
# linear speed or adds a step to the path lengthens the cycle, and until now that
# showed nowhere.


def test_cycle_time_limit_configured_and_read() -> None:
    """The limit must be in the recipe, not in code (docs/CODING_RULES.md)."""
    from app.scenario import cycle_time_exceeded

    recipe = settings.load("scenarios/hole_tour.yaml")
    limit = float(settings.get(recipe, "scenario.max_time_per_hole_s"))
    assert limit > 0

    assert cycle_time_exceeded({"time_per_hole_s": limit - 0.1}, recipe) is None
    assert cycle_time_exceeded({"time_per_hole_s": limit + 0.1}, recipe) == limit


def test_no_limit_recipe_no_check() -> None:
    """A recipe with no limit written runs as before; it does not silently break."""
    from app.scenario import cycle_time_exceeded

    assert cycle_time_exceeded({"time_per_hole_s": 999.0}, {"scenario": {}}) is None
    assert cycle_time_exceeded({}, settings.load("scenarios/hole_tour.yaml")) is None


def test_real_cycle_time_below_limit() -> None:
    """Runs a single round and compares the time per hole with the limit.

    One round is enough because the time is deterministic: it comes from the driver's
    timestamps (step count x dt), not from the wall clock. Two separate runs give
    exactly the same number, so CI load does not affect the result. It costs ~3 s and
    in return cycle time becomes a protected number.

    When this test turns red the question is not "shall we raise the limit" but what
    got slower and why.
    """
    from app import scenario as scenario_tool

    limit = float(
        settings.get(
            settings.load("scenarios/hole_tour.yaml"),
            "scenario.max_time_per_hole_s",
        )
    )

    # If main() returns a non zero code, one of the criteria was not met; which one is
    # written in the `target_evaluation` event (a filled cycle_time_limit_s field means
    # the time was exceeded).
    exit_code = scenario_tool.main(["--rounds", "1"])
    assert exit_code == 0, (
        f"the scenario missed one of the criteria in a single round (cycle time limit {limit} "
        "s/hole); the reason is in the target_evaluation event"
    )
