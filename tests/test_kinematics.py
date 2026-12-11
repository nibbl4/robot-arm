"""FK/IK verification: the regression test of PROJECT.md §8 step 2.

The tool (app/measure_kinematics.py) runs the full sweep over 1000 rounds; this
file repeats the same measurement with a small sample and a fixed seed. There are
not two implementations: the test calls the tool's own function, otherwise the two
would drift apart over time.

The job of the test is not to say "is the solver good" but to catch degradation.
The thresholds are under ik.verification.thresholds in config/robot.yaml and were
written after measuring.

The contract of the kinematic methods is tested too: they are pure computation;
they do not move the arm and do not disturb the driver state.
"""

from __future__ import annotations

import contextlib

import pytest

from app.measure_kinematics import (
    FAR_SEED,
    NEAR_SEED,
    evaluate_thresholds,
    perform_scan,
)
from common import factory, settings
from driver.base import IKUnsolvable, Pose, RobotDriver, StatusCode

# This file is heavy: it opens a PyBullet connection and/or renders frames
# (phase 18 PR 6g). It can be left out with `pytest -m "not heavy"`.
pytestmark = pytest.mark.heavy




@pytest.fixture(scope="module")
def robot_cfg() -> dict:
    return settings.load("robot.yaml")


@pytest.fixture(scope="module")
def arm(robot_cfg: dict, cell_cfg: dict) -> RobotDriver:
    """One driver for the module: the sweep never moves the arm."""
    driver = factory.make_robot_driver(robot_cfg, cell_cfg)
    driver.connect()
    yield driver
    driver.disconnect()


@pytest.fixture(scope="module")
def scan(arm: RobotDriver, robot_cfg: dict) -> dict:
    """Runs the sweep once; the threshold tests share the same result."""
    return perform_scan(
        arm,
        robot_cfg,
        round_count=int(settings.get(robot_cfg, "ik.verification.test_round_count")),
        random_seed=int(settings.get(robot_cfg, "ik.verification.random_seed")),
    )


# --- contract of the kinematic methods -----------------------------------


def test_forward_kinematics_matches_live_pose(arm: RobotDriver, robot_cfg: dict) -> None:
    """The pose reported by FK is what get_state() says in the same posture.

    This test verifies that both quantities are computed in the same frame and with the
    same tip offset. If they diverged, the whole measurement would be silently wrong.
    """
    configuration = list(settings.get(robot_cfg, "robot.start_joint_angles_rad"))
    computed = arm.forward_kinematics(configuration)
    live = arm.get_state().tip_pose_in_robot_base

    tolerance_m = float(settings.get(robot_cfg, "ik.accept_distance_m"))
    assert computed.position_distance_m(live) < tolerance_m


def test_kinematic_query_does_not_move_arm(arm: RobotDriver, robot_cfg: dict) -> None:
    """It is pure computation: joint angles and state do not change."""
    before = arm.get_state()

    limits = arm.joint_limits_rad()
    # The middle of the limits: a reachable posture (we produce the pose from it) but
    # not the current one. Seeded from the start posture the solver may miss it, which
    # is exactly the main finding of the measurement. What the test checks is not the
    # success of the solution but the absence of side effects: either way the arm must
    # not move and the state must not be disturbed.
    other_configuration = [(lower + upper) / 2.0 for lower, upper in limits]
    target = arm.forward_kinematics(other_configuration)
    with contextlib.suppress(IKUnsolvable):
        arm.inverse_kinematics(target)

    after = arm.get_state()
    # Exact equality is not sought: get_state() advances the simulation one step, so
    # physics runs by itself between the two measurements and joint angles move by
    # numerical noise (~1e-8 rad). The question asked is "did the arm move", and the
    # criterion is the project's own joint tolerance.
    tolerance_rad = float(settings.get(robot_cfg, "motion.joint_tolerance_rad"))
    assert all(
        abs(new - old) < tolerance_rad
        for new, old in zip(after.joint_angles_rad, before.joint_angles_rad)
    )
    assert after.state is before.state


def test_unsolved_query_leaves_driver_intact(arm: RobotDriver) -> None:
    """Querying an unreachable pose is not a fault; the state stays READY.

    On a motion attempt the state becomes ERROR, which is right there. But with a query
    the arm has not moved, and a 1000 round sweep cannot go on with a broken driver
    after the first unsolvable pose.
    """
    far = Pose.from_rpy([10.0, 10.0, 10.0], [0.0, 0.0, 0.0])
    with pytest.raises(IKUnsolvable):
        arm.inverse_kinematics(far)
    assert arm.get_state().state is StatusCode.READY


def test_joint_limits_consistent_with_urdf(arm: RobotDriver, robot_cfg: dict) -> None:
    """There are as many active limits as joints, and lower < upper."""
    limits = arm.joint_limits_rad()
    assert len(limits) == len(settings.get(robot_cfg, "robot.start_joint_angles_rad"))
    assert all(lower < upper for lower, upper in limits)


# --- §8 step 2: back computation error -----------------------------------


def test_sweep_measures_both_strategies(scan: dict, robot_cfg: dict) -> None:
    round_count = int(settings.get(robot_cfg, "ik.verification.test_round_count"))
    assert set(scan) == {FAR_SEED, NEAR_SEED}
    assert all(strategy.trials == round_count for strategy in scan.values())


def test_thresholds_not_exceeded(scan: dict, robot_cfg: dict) -> None:
    """Acceptance test of §8 step 2. If exceeded, the message says which measure it was."""
    exceeding = evaluate_thresholds(scan, robot_cfg)
    assert not exceeding, "acceptance threshold exceeded:" + "; ".join(exceeding)


def test_solvability_independent_of_seed(scan: dict) -> None:
    """In closed form the seed does not affect the existence of a solution: the new main finding.

    This test was rewritten on 2026-09-05 (phase 8). The old one said "a near seed
    leaves fewer unsolved", which was true of the numerical solver (KUKA iiwa: far
    47.5%, near 9.0%). In closed form that finding was disproved: there is no such
    thing as the solver giving up; either there is a solution or the target is
    unreachable. Measured: 4 seeds x 1000 rounds x 2 policies = 8000 targets,
    unsolved 0.

    The old test's own note required this: "if the order of magnitude changes, this
    finding has been disproved and the commentary in §3 must be rewritten." The
    rewritten commentary is in §3.
    """
    assert scan[FAR_SEED].unsolved_ratio() == 0.0
    assert scan[NEAR_SEED].unsolved_ratio() == 0.0


def test_cold_seed_finds_same_configuration(scan: dict) -> None:
    """The solution is the very posture that produced the target, even from a cold seed.

    This is not luck but a consequence of the j3 limit: since its range
    [0.5516, 2.7887] is entirely positive, the elbow down branch never falls inside the
    limits, and given a pose the posture is unique.

    Why it matters: if the posture were not unique, the arm could go to the same pose
    in another posture and hit its surroundings; on a linear path it would switch
    branches at a waypoint half way and swing out. The day a 6th axis is added or the j3
    limit is opened to negative values this test will fail, and rightly: posture
    selection will then have become an explicit decision.
    """
    for name in (FAR_SEED, NEAR_SEED):
        worst = scan[name].report()["posture_jump_rad_worst"]
        assert worst == 0.0, f"{name}: posture jump {worst} rad"


def test_sweep_same_seed_same_result(
    arm: RobotDriver, robot_cfg: dict, scan: dict
) -> None:
    """Determinism: if a seed does not give the same number, regression cannot be measured.
    """
    recheck = perform_scan(
        arm,
        robot_cfg,
        round_count=int(settings.get(robot_cfg, "ik.verification.test_round_count")),
        random_seed=int(settings.get(robot_cfg, "ik.verification.random_seed")),
    )
    for name in (FAR_SEED, NEAR_SEED):
        assert recheck[name].report() == scan[name].report()
