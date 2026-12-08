"""Skill layer tests: with a fake driver, without opening a simulator.

Since `RobotDriver` is an abstract interface, writing a fake implementation is
easy, and that is the evidence that the interface really is independent of
hardware: the skills know the interface, not PyBullet.

The tests here check the decision logic of the skills, what is done on an error.
Real motion tests are expensive (tests/test_scenario.py) and kept few; error paths
are hard to produce there and easy here.
"""

from __future__ import annotations

import math

import pytest

from common import settings
from driver.base import IKUnsolvable, LimitViolation, Pose, RobotState, StatusCode
from skills import results
from skills.cell import Cell
from skills.motion import go, touch
from skills.tour import ON_ERROR_SKIP, ON_ERROR_STOP, tour_targets

# Height of the hole mouth in the world frame: work surface + plate thickness. The
# skill layer takes targets in the world frame.
TOP_SURFACE_Z_M = 0.306


def _base_z_m(cell_cfg: dict) -> float:
    """Height of the robot base in the world.

    The arm's commands are in the base frame; the skills convert from world to base
    (skills/cell.py). On 2026-09-05 the base was mounted on the work surface
    (z = 0.30) and the two frames no longer coincide; until that day these tests had
    not seen the difference and their expectations were written as world numbers.
    """
    return float(settings.get(cell_cfg, "cell.robot_base_in_world.position_m")[2])


class FakeArm:
    """A fake driver recording commands, with the outcome set by the test.

    Imitates three behaviours of a real driver: motion commands do not block, is_done()
    is polled, success is learnt from get_state().
    """

    def __init__(
        self,
        command_to_fail: int | None = None,
        failure_kind: str = "status",
        arrival_shift_m: tuple[float, float, float] = (0.0, 0.0, 0.0),
    ) -> None:
        self.commands: list[tuple[str, Pose | None]] = []
        self.pose = Pose(position_m=(0.5, 0.0, 0.5), orientation_quat=(0.0, 0.0, 0.0, 1.0))
        self.time_s = 0.0
        self._command_to_fail = command_to_fail
        self._failure_kind = failure_kind
        # The arm does not settle exactly on the target; the arrival offset imitates
        # the error of a real arm. Zero offset means "no error", and the tests
        # checking the sign of the error could not tell that apart.
        self._arrival_shift_m = arrival_shift_m
        self._state = StatusCode.READY
        # The known start posture of the arm; see the description of inverse_kinematics.
        self._configuration = tuple(
            settings.get(settings.load("robot.yaml"), "robot.start_joint_angles_rad")
        )

    def _command(self, name: str, target: Pose) -> None:
        self.commands.append((name, target))
        self.time_s += 1.0
        if self._command_to_fail is not None and len(self.commands) == self._command_to_fail:
            if self._failure_kind == "ik":
                raise IKUnsolvable("test")
            if self._failure_kind == "limit":
                raise LimitViolation("test")
            self._state = StatusCode.ERROR
            return
        self._state = StatusCode.READY
        self.pose = Pose(
            position_m=tuple(
                value + shift
                for value, shift in zip(target.position_m, self._arrival_shift_m)
            ),
            orientation_quat=target.orientation_quat,
        )

    def move_to_pose(self, target: Pose, speed_scale=None) -> None:
        self._command("move_pose", target)

    def move_linear(self, target: Pose, speed_scale=None) -> None:
        self._command("move_linear", target)

    def move_joints(self, angles, speed_scale=None) -> None:
        self.commands.append(("move_joints", None))
        self._state = StatusCode.READY

    def is_done(self) -> bool:
        return True

    def inverse_kinematics(self, target: Pose, seed=None):
        """Part of the driver interface (driver/base.py), so the fake implements it too.

        Added on 2026-09-06: the collision guard (skills/guard.py) uses the driver's own
        solver to sweep the path, and since the fake arm did not implement it, ten tests
        failed at once. It was the fake's omission, not a fault of the guard: one method of
        the interface had not been imitated.

        Returns a fixed posture: these tests check the motion logic (command order, error
        paths), not kinematics. The guard's own tests run with the real driver
        (tests/test_guard.py).
        """
        return self._configuration

    def joint_limits_rad(self):
        return tuple((-3.0, 3.0) for _ in self._configuration)

    def get_state(self) -> RobotState:
        return RobotState(
            joint_angles_rad=self._configuration,
            joint_velocities_rad_s=tuple(0.0 for _ in self._configuration),
            tip_pose_in_robot_base=self.pose,
            # The fake driver has no tool offset: TCP and flange coincide.
            flange_pose_in_robot_base=self.pose,
            state=self._state,
            timestamp_s=self.time_s,
        )


@pytest.fixture(scope="module")
def cfgs() -> tuple[dict, dict, dict]:
    return settings.load("robot.yaml"), settings.load("cell.yaml"), settings.load("vision.yaml")


def _cell(arm: FakeArm, cfgs) -> Cell:
    robot_cfg, cell_cfg, vision_cfg = cfgs
    return Cell(
        arm=arm, camera=None, detector=None, model=None,
        robot_cfg=robot_cfg, cell_cfg=cell_cfg, vision_cfg=vision_cfg,
    )


TOUCH_CFG = {
    "approach_height_m": 0.06,
    "descent_depth_m": 0.0,
    "contact_dwell_s": 0.0,
    "tip_roll_pitch_rad": [math.pi, 0.0],
    "auto_yaw": True,
}


def _target_pose() -> Pose:
    return Pose(position_m=(0.55, 0.02, TOP_SURFACE_Z_M), orientation_quat=(0.0, 0.0, 0.0, 1.0))


# --- go ------------------------------------------------------------------


def test_move_ik_unsolvable_raises_no_exception(cfgs) -> None:
    """Skills raise nothing; they return a reason. One hole must not bring down the whole cycle.
    """
    arm = FakeArm(command_to_fail=1, failure_kind="ik")
    result = go(_cell(arm, cfgs), _target_pose())

    assert not result.success
    assert result.reason == results.REASON_IK_UNSOLVABLE


def test_move_limit_violation_returns_reason(cfgs) -> None:
    arm = FakeArm(command_to_fail=1, failure_kind="limit")
    result = go(_cell(arm, cfgs), _target_pose())

    assert not result.success
    assert result.reason == results.REASON_LIMIT_VIOLATION


def test_move_error_state_reports_timeout(cfgs) -> None:
    """is_done() does not say "I arrived" but "the motion ended"; the state makes the difference."""
    arm = FakeArm(command_to_fail=1, failure_kind="status")
    result = go(_cell(arm, cfgs), _target_pose())

    assert not result.success
    assert result.reason == results.REASON_TIMEOUT


def test_successful_move_returns_actual_pose(cfgs) -> None:
    arm = FakeArm()
    result = go(_cell(arm, cfgs), _target_pose())

    assert result.success
    assert result.reached_pose_in_world is not None
    assert result.duration_s > 0.0


# --- touch ---------------------------------------------------------------


def test_touch_follows_approach_descend_retract(cfgs) -> None:
    """Descent and ascent must be straight lines: on a free path the tip can pass through the plate.
    """
    arm = FakeArm()
    result = touch(_cell(arm, cfgs), "screw_1_1", _target_pose(), TOUCH_CFG)

    assert result.success
    assert [name for name, _ in arm.commands] == ["move_pose", "move_linear", "move_linear"]

    # Commands are in the base frame; the expected value is brought down there too.
    mouth_z = TOP_SURFACE_Z_M - _base_z_m(cfgs[1])
    approach_z = arm.commands[0][1].position_m[2]
    descent_z = arm.commands[1][1].position_m[2]
    retract_z = arm.commands[2][1].position_m[2]
    assert approach_z == pytest.approx(mouth_z + 0.06)
    assert descent_z == pytest.approx(mouth_z)
    assert retract_z == pytest.approx(approach_z)


def test_touch_yaw_aligned_with_reach_direction(cfgs) -> None:
    """Yaw is not arbitrary: unaligned, the wrist hits its limit and IK cannot be solved."""
    arm = FakeArm()
    target = Pose(position_m=(0.55, 0.16, TOP_SURFACE_Z_M), orientation_quat=(0.0, 0.0, 0.0, 1.0))

    touch(_cell(arm, cfgs), "screw_1_2", target, TOUCH_CFG)

    commanded = arm.commands[0][1]
    x, y, z, w = commanded.orientation_quat
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    assert yaw == pytest.approx(math.atan2(0.16, 0.55), abs=1e-6)


def test_failed_descent_retracts_arm(cfgs) -> None:
    """If the arm stays stuck in the hole the next target fails too: recovery is required."""
    arm = FakeArm(command_to_fail=2, failure_kind="ik")
    result = touch(_cell(arm, cfgs), "screw_1_1", _target_pose(), TOUCH_CFG)

    assert not result.success
    assert result.reason == results.REASON_IK_UNSOLVABLE
    # The 3rd command is recovery: retreating to the approach height.
    assert len(arm.commands) == 3
    assert arm.commands[2][0] == "move_pose"
    assert arm.commands[2][1].position_m[2] == pytest.approx(
        TOP_SURFACE_Z_M - _base_z_m(cfgs[1]) + 0.06
    )


def test_failed_approach_skips_descent(cfgs) -> None:
    """If we could not approach, trying to descend means descending from an unknown place."""
    arm = FakeArm(command_to_fail=1, failure_kind="ik")
    result = touch(_cell(arm, cfgs), "screw_1_1", _target_pose(), TOUCH_CFG)

    assert not result.success
    assert [name for name, _ in arm.commands] == ["move_pose"]


def test_failed_retract_still_reports_error(cfgs) -> None:
    """The descent is measured before the ascent; if the ascent fails the number is not lost.
    """
    arm = FakeArm(command_to_fail=3, failure_kind="status")
    result = touch(_cell(arm, cfgs), "screw_1_1", _target_pose(), TOUCH_CFG)

    assert not result.success
    assert result.reason == results.REASON_COULD_NOT_RETRACT
    assert result.tip_pose_in_world is not None


# --- hedefleri_dolas -----------------------------------------------------


class FakeTarget:
    def __init__(self, name: str, x: float) -> None:
        self.model_name = name
        self.pose_in_world = Pose(
            position_m=(x, 0.0, TOP_SURFACE_Z_M), orientation_quat=(0.0, 0.0, 0.0, 1.0)
        )
        self.confidence = 0.9


def test_tour_continues_after_failed_hole(cfgs) -> None:
    """What is normal in industry: skip the hole, count it, go on."""
    arm = FakeArm(command_to_fail=2, failure_kind="ik")
    targets = [FakeTarget("a", 0.52), FakeTarget("b", 0.55), FakeTarget("c", 0.58)]

    result = tour_targets(_cell(arm, cfgs), targets, TOUCH_CFG, ON_ERROR_SKIP)

    assert not result.success
    assert result.failed_count == 1
    assert len(result.touches) == 3, "the other targets should still be tried"
    assert result.touches[1].success and result.touches[2].success


def test_tour_stop_option_halts_on_first_error(cfgs) -> None:
    arm = FakeArm(command_to_fail=2, failure_kind="ik")
    targets = [FakeTarget("a", 0.52), FakeTarget("b", 0.55), FakeTarget("c", 0.58)]

    result = tour_targets(_cell(arm, cfgs), targets, TOUCH_CFG, ON_ERROR_STOP)

    assert len(result.touches) == 1
    assert result.failed_count == 1


def test_tour_empty_target_list_does_not_crash(cfgs) -> None:
    result = tour_targets(_cell(FakeArm(), cfgs), [], TOUCH_CFG)

    assert not result.success
    assert result.reason == results.REASON_NO_TARGET


def test_tour_succeeds_when_all_succeed(cfgs) -> None:
    arm = FakeArm()
    targets = [FakeTarget("a", 0.52), FakeTarget("b", 0.55)]

    result = tour_targets(_cell(arm, cfgs), targets, TOUCH_CFG)

    assert result.success
    assert result.failed_count == 0
    assert len(result.touches) == 2


# --- vertical error (2026-09-06) -----------------------------------------
#
# Why these tests exist: the vertical component was not measured at all until
# 2026-09-06. The primary criterion of §3 was only horizontal
# (_horizontal_distance_m), and when measured the deepest press came out 3.124 mm,
# six times the worst horizontal arm component. Two things are protected: that the
# component exists, and that its sign is kept.


def test_vertical_error_negative_when_pressing(cfgs) -> None:
    """If the tip goes below the commanded plane the vertical error must be negative.

    In a real cell this means pressing into the plate: a pressed arm bends, the plate
    slides or a motor locks. If the sign is lost, this drops to the same number as
    never touching the target.
    """
    arm = FakeArm(arrival_shift_m=(0.0, 0.0, -0.003))
    result = touch(_cell(arm, cfgs), "hole", _target_pose(), TOUCH_CFG)

    assert result.vertical_error_m == pytest.approx(-0.003, abs=1e-9)

    # A press of 3 mm exceeds the budget in settings (2 mm), so the touch counts
    # as failed: the press budget added on 2026-09-06 (config/robot.yaml,
    # collision.press_budget_m). The test checks that behaviour together: the sign
    # must be kept and the budget overrun must show. They are separate things; had
    # it been refused without reporting the error, how far it pressed would be lost
    # and the next measurement would have no basis.
    assert not result.success
    assert result.reason == results.REASON_PRESS_BUDGET


def test_vertical_error_positive_when_not_touching(cfgs) -> None:
    """If the tip stays above the plane the vertical error must be positive.

    The opposite of pressing is also a fault: the work was not done. Reported with the
    same sign, the two cancel in the mean and both become invisible.
    """
    arm = FakeArm(arrival_shift_m=(0.0, 0.0, 0.002))
    result = touch(_cell(arm, cfgs), "hole", _target_pose(), TOUCH_CFG)

    assert result.success
    assert result.vertical_error_m == pytest.approx(0.002, abs=1e-9)


def test_horizontal_error_unaffected_by_vertical(cfgs) -> None:
    """The components must stay separate: a pure vertical error must not move the horizontal one.

    All past numbers in §3 are horizontal. If the vertical component leaked into the
    horizontal, that table would silently change meaning and no row would be comparable
    with before; so the vertical component was put beside it, not instead of it.
    """
    arm = FakeArm(arrival_shift_m=(0.0, 0.0, -0.005))
    result = touch(_cell(arm, cfgs), "hole", _target_pose(), TOUCH_CFG)

    assert result.error_m == pytest.approx(0.0, abs=1e-12)
    assert result.vertical_error_m == pytest.approx(-0.005, abs=1e-9)


def test_horizontal_error_measures_horizontal(cfgs) -> None:
    """Counter test: with a horizontal shift the horizontal error must show it."""
    arm = FakeArm(arrival_shift_m=(0.003, 0.004, 0.0))
    result = touch(_cell(arm, cfgs), "hole", _target_pose(), TOUCH_CFG)

    assert result.error_m == pytest.approx(0.005, abs=1e-9)
    assert result.vertical_error_m == pytest.approx(0.0, abs=1e-12)
