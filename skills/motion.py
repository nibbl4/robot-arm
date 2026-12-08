"""Motion skills: go and touch.

These two functions take on all the contact application code has with the
driver. A scenario says "touch that hole"; going to the pose, waiting, polling
the state and retracting to a safe height on error are closed in here.

Why yaw is computed here: inverse kinematics is a local solver seeded from the
current joint state. If the tip orientation is not aligned with the reach
direction of the arm, the wrist axis runs into its limit and no solution is
found. This is measured behaviour (see the comments in config/cell.yaml and
app/demo.py) and happens on a real arm too; it is a fact of the workspace.
demo.py wrote the yaw for each pose by hand; in a scenario the targets come from
the image, so it cannot be written by hand and has to be computed.
"""

from __future__ import annotations

import logging
import math
from typing import Any, Optional

from common import log, settings
from driver.base import DriverError, IKUnsolvable, LimitViolation, Pose, StatusCode
from skills import guard as guard_module
from skills import waiting
from skills.cell import Cell
from skills.gate import Decision
from skills.results import (
    REASON_COLLISION_RISK,
    REASON_COULD_NOT_RETRACT,
    REASON_DRIVER_ERROR,
    REASON_IK_UNSOLVABLE,
    REASON_LIMIT_VIOLATION,
    REASON_NOT_REACHED,
    REASON_OK,
    REASON_OPERATOR_STOPPED,
    REASON_PRESS_BUDGET,
    REASON_TIMEOUT,
    MoveResult,
    TouchResult,
)

_logger = logging.getLogger(__name__)


def go(
    cell: Cell,
    target_pose_in_world: Pose,
    linear: bool = False,
    allowed_hole: Optional["guard_module.AllowedHole"] = None,
) -> MoveResult:
    """Takes the tip to the given pose and verifies arrival.

    With linear=True the tip follows a straight line (for approaches such as going
    down to a hole). It does not raise: the three error paths of the driver (IK
    unsolvable, limit violation, timeout) are turned into a reason.

    The path is scanned before the command is given (phase 10 step 3). If it is
    risky the arm does not move at all and the reason is `collision_risk`.
    `allowed_hole` is passed only by `touch`: the one place the tool may enter the
    plate is the commanded target hole (skills/guard.py).

    The operator can stop in the middle of a motion (phase 11). There are two ways,
    and both meet in the loop below:

        pause → the arm stops, and if the operator continues the motion is commanded again
        stop  → the arm stops and failure is returned with `stopped_by_operator`

    After a pause the guard check runs again, and that is not a detail: `stop()`
    cancels the command (driver/base.py), so continuing means commanding the
    remaining path afresh, and the line from where the arm stopped to the target is
    not the line first scanned. Trusting the first scan would count an unscanned
    path as scanned.
    """
    target_in_base = cell.world_to_base(target_pose_in_world)
    start_s = cell.arm.get_state().timestamp_s

    while True:
        obstacle = _guard_check(cell, target_in_base, linear, allowed_hole)
        if obstacle is not None:
            log.warning(
                _logger, "guard_rejected_move",
                pair=obstacle.pair,
                clearance_mm=round(obstacle.clearance_m * 1000.0, 3),
                waypoint=obstacle.waypoint,
                linear=linear,
            )
            return _failure(cell, REASON_COLLISION_RISK, start_s)

        try:
            if linear:
                cell.arm.move_linear(target_in_base)
            else:
                cell.arm.move_to_pose(target_in_base)
        except IKUnsolvable:
            return _failure(cell, REASON_IK_UNSOLVABLE, start_s)
        except LimitViolation:
            return _failure(cell, REASON_LIMIT_VIOLATION, start_s)
        except DriverError:
            return _failure(cell, REASON_DRIVER_ERROR, start_s)

        try:
            decision = waiting.wait_for_motion(cell)
        except DriverError:
            return _failure(cell, REASON_DRIVER_ERROR, start_s)

        if decision is Decision.CONTINUE:
            break
        if decision is Decision.STOP or cell.gate.wait_to_resume() is Decision.STOP:
            return _failure(cell, REASON_OPERATOR_STOPPED, start_s)

        log.event(_logger, "move_reissued", linear=linear)

    state = cell.arm.get_state()
    if state.state is not StatusCode.READY:
        # is_done() does not say "the target was reached", it says "the motion is
        # over". Timeouts and IK failures end the motion too; the state tells them
        # apart.
        reason = REASON_TIMEOUT if state.state is StatusCode.ERROR else REASON_NOT_REACHED
        return _failure(cell, reason, start_s)

    return MoveResult(
        success=True,
        reason=REASON_OK,
        reached_pose_in_world=cell.tip_pose_in_world(),
        duration_s=state.timestamp_s - start_s,
    )


def touch(
    cell: Cell, model_name: str, target_pose_in_world: Pose, touch_cfg: dict[str, Any]
) -> TouchResult:
    """Goes above the hole, descends, touches and lifts.

    Three stages: approach (free path) → descent (straight line) → lift (straight
    line). Descent and lift have to be straight lines: on a free path the tip could
    pass through the hole or over the plate.

    If any stage fails, the arm is retracted to a safe height. Otherwise it stays
    stuck in the hole and the next target fails too, so one error takes the whole
    cycle down.
    """
    approach_height_m = float(settings.get(touch_cfg, "approach_height_m"))
    descent_depth_m = float(settings.get(touch_cfg, "descent_depth_m"))
    contact_dwell_s = float(settings.if_present(touch_cfg, "contact_dwell_s", 0.0))

    aligned = _align_tip_orientation(cell, target_pose_in_world, touch_cfg)
    approach = _change_height(aligned, approach_height_m)
    descent = _change_height(aligned, -descent_depth_m)
    start_s = cell.arm.get_state().timestamp_s

    # This hole is the only place the tool may enter the plate. It is passed to
    # all three moves: while approaching and lifting the tool must not dive into
    # another part of the plate either.
    allowed_hole = _allowed_hole(cell, model_name)

    approach_result = go(cell, approach, allowed_hole=allowed_hole)
    if not approach_result.success:
        return _touch_failed(cell, model_name, descent, approach_result.reason, start_s)

    descent_result = go(cell, descent, linear=True, allowed_hole=allowed_hole)
    if not descent_result.success:
        # The arm may be halfway down the descent path; retract to the approach point.
        _retract_to_safe_height(cell, approach)
        return _touch_failed(cell, model_name, descent, descent_result.reason, start_s)

    # Moment of contact: the actual pose is read while the tip is down. This is
    # the number that gets measured.
    tip_pose = cell.tip_pose_in_world()
    error_m = _horizontal_distance_m(tip_pose, descent)
    vertical_error_m = _vertical_difference_m(tip_pose, descent)

    # Press budget. The guard cannot see this in advance: pressing happens
    # during motion and is the arm overshooting its command. No extra polling
    # cost, since the vertical error was already read above. If exceeded the
    # touch counts as failed and the arm retracts; it does not move on to the
    # next hole silently.
    budget_m = _press_budget_m(cell)
    if budget_m is not None and vertical_error_m < -budget_m:
        log.warning(
            _logger, "press_budget_exceeded",
            hole=model_name,
            press_mm=round(-vertical_error_m * 1000.0, 3),
            budget_mm=round(budget_m * 1000.0, 3),
        )
        _retract_to_safe_height(cell, approach)
        return TouchResult(
            success=False,
            reason=REASON_PRESS_BUDGET,
            model_name=model_name,
            target_pose_in_world=descent,
            tip_pose_in_world=tip_pose,
            error_m=error_m,
            vertical_error_m=vertical_error_m,
            duration_s=cell.arm.get_state().timestamp_s - start_s,
        )

    if contact_dwell_s > 0.0:
        if waiting.wait_duration(cell, contact_dwell_s) is not Decision.CONTINUE:
            # Stopped with the tip inside the plate. No measurement is taken and
            # the arm is retracted to a safe height: left there the tool stays
            # in the hole, the next round starts from there and one stop takes
            # the whole cycle down (reason in this function's docstring).
            #
            # The retraction is polled too, so it also stops if the operator
            # holds the key. That is right: the operator's wish that the arm not
            # move comes before the recovery attempt. If it cannot retract,
            # `_retract_to_safe_height` writes to the log.
            _retract_to_safe_height(cell, approach)
            return _touch_failed(
                cell, model_name, approach, REASON_OPERATOR_STOPPED, start_s
            )

    retract_result = go(cell, approach, linear=True, allowed_hole=allowed_hole)
    if not retract_result.success:
        _retract_to_safe_height(cell, approach)
        return TouchResult(
            success=False,
            reason=REASON_COULD_NOT_RETRACT,
            model_name=model_name,
            target_pose_in_world=descent,
            tip_pose_in_world=tip_pose,
            error_m=error_m,
            vertical_error_m=vertical_error_m,
            duration_s=cell.arm.get_state().timestamp_s - start_s,
        )

    return TouchResult(
        success=True,
        reason=REASON_OK,
        model_name=model_name,
        target_pose_in_world=descent,
        tip_pose_in_world=tip_pose,
        error_m=error_m,
        vertical_error_m=vertical_error_m,
        duration_s=cell.arm.get_state().timestamp_s - start_s,
    )


# --- helpers -------------------------------------------------------------


def _guard_check(
    cell: Cell,
    target_in_base: Pose,
    linear: bool,
    allowed_hole: Optional["guard_module.AllowedHole"],
) -> Optional["guard_module.GuardResult"]:
    """Scans the path before the command is given. Returns None if there is no risk.

    If IK cannot be solved the guard stays silent and returns None: the driver will
    report that error in its own words (`ik_unsolvable`). Reporting an unsolvable
    target as "collision risk" would name the cause wrongly.

    Postures come from the driver's solver (the guard writes no IK of its own). For a
    linear move the path is the straight line the driver commands, sampled with the
    same step. Orientation is held at the target's: `touch` uses the same
    orientation in all three moves, so it is constant along the line anyway.
    """
    guard = cell.guard
    if guard is None:
        return None

    state = cell.arm.get_state()
    start_angles = state.joint_angles_rad
    target_angles = guard_module.target_configuration(
        cell.arm, target_in_base, start_angles
    )
    if target_angles is None:
        return None

    if not linear:
        configurations = guard.joint_path(start_angles, target_angles)
    else:
        configurations = _linear_configurations(
            cell, state.tip_pose_in_robot_base, target_in_base, start_angles
        )
        if configurations is None:
            return None

    result = guard.inspect(configurations, allowed_hole)
    return None if result.safe else result


def _linear_configurations(
    cell: Cell,
    start_in_base: Pose,
    target_in_base: Pose,
    seed: Any,
) -> Optional[list[tuple[float, ...]]]:
    """Turns the waypoints of a straight line into joint postures.

    The step equals the driver's own `linear_step_m`: scanning at another spacing,
    the guard could skip a point the driver passes through.

    Returns None if a waypoint cannot be solved, and the guard stays silent: the
    driver will fail the motion with `ik_unsolvable` anyway.
    """
    step_m = float(settings.get(cell.robot_cfg, "motion.linear_step_m"))
    start = start_in_base.position_m
    target = target_in_base.position_m
    length_m = math.dist(start, target)
    count = max(2, int(math.ceil(length_m / step_m)) + 1)

    configurations: list[tuple[float, ...]] = []
    previous = seed
    for step in range(count):
        ratio = step / (count - 1)
        intermediate = Pose(
            position_m=tuple(
                b + (h - b) * ratio for b, h in zip(start, target)
            ),
            orientation_quat=target_in_base.orientation_quat,
        )
        solution = guard_module.target_configuration(cell.arm, intermediate, previous)
        if solution is None:
            return None
        configurations.append(solution)
        previous = solution
    return configurations


def _allowed_hole(cell: Cell, model_name: str) -> Optional["guard_module.AllowedHole"]:
    """Allowance cylinder of the target hole, for the guard.

    The guard builds the cylinder itself and takes its centre from the fit, not from
    the target given here: built around the target, the exemption would move with it
    (`allowed_hole` in skills/guard.py).
    """
    if cell.guard is None:
        return None
    collision_cfg = settings.if_present(cell.robot_cfg, "collision")
    if collision_cfg is None:
        return None
    return cell.guard.allowed_hole(
        model_name, float(settings.if_present(collision_cfg, "fit_margin_m", 0.0))
    )


def _press_budget_m(cell: Cell) -> Optional[float]:
    """Press budget; no check if the setting is absent (None)."""
    collision_cfg = settings.if_present(cell.robot_cfg, "collision")
    if collision_cfg is None:
        return None
    budget = settings.if_present(collision_cfg, "press_budget_m")
    return float(budget) if budget is not None else None



def tip_orientation(target: Pose, base_in_world: Pose, touch_cfg: dict[str, Any]) -> Pose:
    """Sets the tip orientation: pointing down, yaw along the reach direction.

    Roll and pitch come from settings (roll=pi on a flat plate, tip straight down).
    Yaw is computed because the tip is symmetric about its own axis, and that
    degree of freedom is used to ease the inverse kinematics.

    For a tilted part this is not enough: roll and pitch would have to come from the
    hole axis. Today's part is flat and the setting says so; since the assumption is
    visible in settings, the day it changes this is a settings change, not code.

    Why it is public (no underscore): this rule is now asked for outside the cycle
    too. `app/measure_torque.py` measures J2 torque in task postures and has to know
    which posture the arm takes to a target; with the camera bracket 70 mm off the
    tool axis, yaw turns the moment arm of the bracket directly. A second copy of
    the rule would diverge silently: the measurement would use one posture and the
    cycle another, and the difference would only show in the numbers.
    """
    roll, pitch = settings.get(touch_cfg, "tip_roll_pitch_rad")
    if not bool(settings.if_present(touch_cfg, "auto_yaw", True)):
        return target

    yaw = math.atan2(
        target.position_m[1] - base_in_world.position_m[1],
        target.position_m[0] - base_in_world.position_m[0],
    )
    return Pose.from_rpy(target.position_m, [float(roll), float(pitch), yaw])


def _align_tip_orientation(cell: Cell, target: Pose, touch_cfg: dict[str, Any]) -> Pose:
    return tip_orientation(target, cell.robot_base_in_world(), touch_cfg)


def _change_height(pose: Pose, delta_z_m: float) -> Pose:
    return Pose(
        position_m=(pose.position_m[0], pose.position_m[1], pose.position_m[2] + delta_z_m),
        orientation_quat=pose.orientation_quat,
    )


def _horizontal_distance_m(left_side: Pose, right_side: Pose) -> float:
    """x-y only. The vertical component is not mixed in here: the z of the hole mouth
    is a known quantity (surface height), not a measured one, so the horizontal
    error measures image plus arm accuracy.

    Note that this reasoning is about the z of the target, not the error in the z
    the arm reaches. The two differ, and the latter was not measured until
    2026-09-06. When it was, the deepest press came out at 3.124 mm, six times the
    horizontal number here. The vertical component is now carried separately by
    _vertical_difference_m; this function is left as it is for comparability with
    the history in §3.
    """
    return math.dist(left_side.position_m[:2], right_side.position_m[:2])


def _vertical_difference_m(tip_pose: Pose, target: Pose) -> float:
    """Signed vertical position of the tip relative to the commanded plane.

    negative = below the plane (pressing) · positive = above it (not touching).
    The sign is kept on purpose; see TouchResult in skills/results.py.
    """
    return tip_pose.position_m[2] - target.position_m[2]


def _retract_to_safe_height(cell: Cell, safe_pose: Pose) -> None:
    """Retracts the arm above the hole after an error. Silent if it fails.

    An error here is swallowed on purpose: we are already handling an error and the
    recovery attempt itself must not bring down the cycle. It is logged.
    """
    try:
        result = go(cell, safe_pose)
        if not result.success:
            log.warning(_logger, "safe_height_not_reached", reason=result.reason)
    except DriverError as error_of:
        log.warning(_logger, "safe_height_not_reached", reason=type(error_of).__name__)


def _failure(cell: Cell, reason: str, start_s: float) -> MoveResult:
    log.warning(_logger, "move_failed", reason=reason)
    return MoveResult(
        success=False,
        reason=reason,
        reached_pose_in_world=cell.tip_pose_in_world(),
        duration_s=cell.arm.get_state().timestamp_s - start_s,
    )


def _touch_failed(
    cell: Cell, model_name: str, target: Pose, reason: str, start_s: float
) -> TouchResult:
    log.warning(_logger, "touch_failed", hole=model_name, reason=reason)
    return TouchResult(
        success=False,
        reason=reason,
        model_name=model_name,
        target_pose_in_world=target,
        tip_pose_in_world=cell.tip_pose_in_world(),
        duration_s=cell.arm.get_state().timestamp_s - start_s,
    )
