"""Does the guard really guard: two deliberately broken scenarios (phase 10, step 3).

Why in this form. A passing test does not prove that it protects what it claims to.
The same lesson came up in step 1: after the cell layout test was written it was
probed with seven separate mutations and all seven were caught; only then could one
say "it binds".

Here the same method is applied to the guard. The two scenarios were chosen on
purpose, because both are the reason the guard exists:

  1. The target is shifted outside the hole pattern. The tool is about to descend
     onto the solid surface of the plate; if a taught pose is wrong, the target
     list has shifted or the fit settled on another hole, this is exactly what
     happens in a real cell.
  2. An artificial obstacle is put on the table. The path sweep must see it; if it
     does not, the guard only protects the world it knows, and that world is
     incomplete.

A third check is here too: that the guard does not refuse the task path. A guard
that refuses everything is also "safe", and useless.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from common import factory, part_model, settings
from driver.base import Pose
from kinematics import collision
from skills import guard as guard_module
from skills.cell import Cell
from skills.motion import touch
from skills.results import REASON_COLLISION_RISK

# This file is heavy: it opens a PyBullet connection and/or renders frames
# (phase 18 PR 6g). It can be left out with `pytest -m "not heavy"`.
pytestmark = pytest.mark.heavy




@pytest.fixture(scope="module")
def cell(robot_cfg, cell_cfg):
    # Settings come from tests/conftest.py (phase 18 PR 6g); here too they used to be
    # modified without copying.
    vision_cfg = settings.load("vision.yaml")
    part_cfg = settings.load(str(settings.get(cell_cfg, "cell.part.definition_file")))

    arm = factory.make_robot_driver(robot_cfg, cell_cfg)
    arm.connect()
    scene = factory.make_part_scene(cell_cfg, arm)
    part_pose = scene.place()

    unit = Cell(
        arm=arm,
        camera=None,
        detector=None,
        model=part_model.load(part_cfg),
        robot_cfg=robot_cfg,
        cell_cfg=cell_cfg,
        vision_cfg=vision_cfg,
    )
    # In the real cycle the scan does this (skills/cycle.py); here the place of the
    # part is told directly, because what is tested is the guard, not the vision.
    unit.report_part(part_pose)
    try:
        yield unit
    finally:
        arm.disconnect()


def _touch_setting(cell: Cell) -> dict:
    scenario = settings.load("scenarios/hole_tour.yaml")
    for step in settings.get(scenario, "scenario.steps"):
        at_each_target = settings.if_present(step, "at_each_target")
        if at_each_target is not None and str(settings.get(at_each_target, "skill")) == "touch":
            return at_each_target
    raise AssertionError("the scenario has no touch step")


def _target_hole(cell: Cell):
    """A reachable target hole and its world pose."""
    part_pose = cell.part_pose_in_world
    assert part_pose is not None
    for hole in cell.model.target_holes():
        x, y = hole.center_xy_in_part_m
        in_world = Pose.from_rpy(
            list(
                np.asarray(
                    __import__("kinematics", fromlist=["frames"]).frames.transform_point(
                        part_pose, (float(x), float(y), 0.0)
                    )
                )
            ),
            [math.pi, 0.0, 0.0],
        )
        surface_z = float(settings.get(cell.cell_cfg, "cell.work_surface_height_m"))
        thickness_m = float(cell.model.body_size_m[2])
        target = Pose(
            position_m=(in_world.position_m[0], in_world.position_m[1], surface_z + thickness_m),
            orientation_quat=in_world.orientation_quat,
        )
        if guard_module.target_configuration(
            cell.arm, cell.world_to_base(target), [0.0, 0.6981, 1.3963, 1.0472, 0.0]
        ):
            return hole, target
    raise AssertionError("no reachable target hole found")


def test_task_target_touch_not_rejected(cell: Cell) -> None:
    """The guard must not block the task path: a guard that refuses everything is useless.

    Measured basis: in a 20 round run 0 of 200 motions were refused, and the narrowest
    clearance observed on the task path was 5.0 mm (tool ↔ table; the thickness of the
    plate minus the sampling margin). The margin was put on this side of it.
    """
    _, target = _target_hole(cell)
    result = touch(cell, cell.model.target_holes()[0].name, target, _touch_setting(cell))
    assert result.reason != REASON_COLLISION_RISK


def test_descent_onto_filled_surface_rejected(cell: Cell) -> None:
    """If the target is shifted outside the hole pattern, the guard must stop it.

    The shift was chosen to fall between holes (hole pitch 35-40 mm, shift half that)
    and to stay above the plate: the tool will descend onto the solid surface. The
    exemption cylinder stands over the fitted hole and does not move with the target,
    which is why the check works.
    """
    hole, target = _target_hole(cell)
    offset_value = Pose(
        position_m=(target.position_m[0] + 0.018, target.position_m[1], target.position_m[2]),
        orientation_quat=target.orientation_quat,
    )
    result = touch(cell, hole.name, offset_value, _touch_setting(cell))
    assert result.reason == REASON_COLLISION_RISK, (
        f"descent onto a filled surface was not rejected, reason={result.reason}"
    )


def test_artificial_obstacle_on_table_seen(cell: Cell) -> None:
    """An obstacle placed on the swept path must make the motion be refused.

    The obstacle is added directly to the guard model (not to the scene): what is
    tested is not whether physics stops the obstacle but whether the sweep sees it. If
    it does not, the guard only protects the world it knows.
    """
    hole, target = _target_hole(cell)
    target_in_base = cell.world_to_base(target)
    start = cell.arm.get_state().joint_angles_rad
    target_angles = guard_module.target_configuration(cell.arm, target_in_base, start)
    assert target_angles is not None

    guard = cell.guard
    # The exemption is given as in `touch`: the path ends at the mouth of the hole and
    # that contact is the task itself. Without it the path comes out risky even with no
    # obstacle.
    allowed = guard.allowed_hole(
        hole.name,
        float(settings.if_present(cell.robot_cfg, "collision.fit_margin_m", 0.0)),
    )
    path = guard.joint_path(start, target_angles)
    assert guard.inspect(path, allowed).safe, "the path was already risky with no obstacle"

    # Put the obstacle where the flange is in the posture halfway along the path.
    middle = path[len(path) // 2]
    flange = guard._model.bodies(middle)[-1].end_a_m
    obstacle = collision.Box.from_pose(
        "artificial_obstacle",
        Pose.from_rpy([float(flange[0]), float(flange[1]), float(flange[2])], [0.0, 0.0, 0.0]),
        [0.05, 0.05, 0.05],
    )
    guard._furniture.append(obstacle)
    try:
        result = guard.inspect(path, allowed)
        assert not result.safe, "the obstacle on the path was not seen"
        assert "artificial_obstacle" in result.pair
    finally:
        guard._furniture.remove(obstacle)


def test_press_budget_consistent_with_measurement() -> None:
    """The budget must cover the commanded depth plus the measured overshoot.

    Three numbers live in three places and none checked another:

        config/scenarios/hole_tour.yaml   descent_depth_m
        config/robot.yaml                 measured_deepest_press_m
        config/robot.yaml                 press_budget_m

    The way it breaks is concrete: the descent depth is set negative (as it will be
    when a real screwdriver tip is fitted) or the budget is narrowed without measuring
    again; from then on every descent exceeds the budget and the cycle reports
    `press_budget_exceeded` from start to finish. The test catches this at the settings
    level, without running.
    """
    robot_cfg = settings.load("robot.yaml")
    scenario_cfg = settings.load("scenarios/hole_tour.yaml")
    touch_cfg = None
    for step in settings.get(scenario_cfg, "scenario.steps"):
        at_each_target = settings.if_present(step, "at_each_target")
        if at_each_target is not None and str(settings.get(at_each_target, "skill")) == "touch":
            touch_cfg = at_each_target
    assert touch_cfg is not None

    descent_m = float(settings.get(touch_cfg, "descent_depth_m"))
    measured_m = float(settings.get(robot_cfg, "collision.measured_deepest_press_m"))
    budget_m = float(settings.get(robot_cfg, "collision.press_budget_m"))

    assert descent_m + measured_m <= budget_m, (
        f"commanded depth {descent_m * 1000:.2f} mm + measured overshoot {measured_m * 1000:.2f} "
        f"mm exceeds the budget {budget_m * 1000:.2f} mm"
    )
    # The budget must be at least twice the measured value: once would be endorsing
    # today's run itself, leaving no room for any degradation.
    assert budget_m >= 2.0 * (descent_m + measured_m), (
        "the budget is less than twice the measured value; no margin for degradation"
    )


# --- the guard must not be silent when it is off (2026-09-21) ------------
#
# `Guard.from_settings` read the `collision` section with `settings.if_present` and
# returned `None` if there was none, without a single log line. Deleting the section
# and misspelling its name had the same result: every motion runs unguarded and it
# shows nowhere. The function's own docstring said the opposite: a guard silently
# disabled is worse than none.


def test_missing_collision_section_warns_without_guard(caplog) -> None:
    """If the section is missing (or misspelled) a warning must be logged."""
    cell_cfg = settings.load("cell.yaml")

    with caplog.at_level("WARNING"):
        guard = guard_module.Guard.from_settings({"robot": {}}, cell_cfg)

    assert guard is None
    assert any("guard_setup_failed" in record.message for record in caplog.records), (
        "the guard switched off silently; no log"
    )


def test_disabled_collision_warns_without_guard(caplog) -> None:
    """Deliberate disabling is logged too: one asks which measurement was taken unguarded."""
    robot_cfg = settings.load("robot.yaml")
    cell_cfg = settings.load("cell.yaml")
    robot_cfg["collision"]["enabled"] = False

    with caplog.at_level("WARNING"):
        guard = guard_module.Guard.from_settings(robot_cfg, cell_cfg)

    assert guard is None
    assert any("guard_disabled" in record.message for record in caplog.records)


def test_configured_guard_installed_without_warning(caplog) -> None:
    """On the ordinary path no warning may appear; if it did, the warning would lose its meaning."""
    robot_cfg = settings.load("robot.yaml")
    cell_cfg = settings.load("cell.yaml")

    with caplog.at_level("WARNING"):
        guard = guard_module.Guard.from_settings(robot_cfg, cell_cfg)

    assert guard is not None, "the guard could not be built with the normal settings"
    assert not any(
        "guard_setup_failed" in record.message or "guard_disabled" in record.message
        for record in caplog.records
    )

