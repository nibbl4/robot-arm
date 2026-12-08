"""Scan skill: look, understand, produce the target list.

The industrial pattern "go first, then look": the arm settles at a known pose,
stays there, and the camera looks from there. Grabbing a frame while moving means
that, with a camera on the tip, image and pose do not match and the detections
shift.

The whole chain closes here:

    go to scan pose → frame + camera pose (at the same moment) → detector
    → matcher (identity) → target list (decision)

The upper layer sees only the list; which scan pose worked, how many were tried
and why a fit was rejected are carried by the result object.
"""

from __future__ import annotations

import logging
from typing import Any

from common import log, settings
from driver.base import DriverError, Pose
from skills import targets as target_selector
from skills import waiting
from skills.cell import Cell
from skills.gate import Decision
from skills.motion import go
from skills.results import (
    REASON_DRIVER_ERROR,
    REASON_INVALID_FIT,
    REASON_NO_DETECTION,
    REASON_NO_TARGET,
    REASON_NOT_REACHED,
    REASON_OK,
    REASON_OPERATOR_STOPPED,
    ScanResult,
)
from vision import matcher
from vision.diagnostics import DiagnosticsProvider

_logger = logging.getLogger(__name__)


def scan_part(cell: Cell, scan_cfg: dict[str, Any]) -> ScanResult:
    """Tries the scan poses in order and returns the first successful result.

    Several poses are tried so as not to depend on one viewing geometry: when the
    plate lands near the edge or a hole is in the arm's shadow, looking from another
    angle solves it. With `first_success_is_enough` off, all are tried and the one
    producing most targets is chosen (at the cost of cycle time).
    """
    pose_names = list(settings.get(scan_cfg, "scan_poses"))
    first_is_enough = bool(settings.if_present(scan_cfg, "first_success_is_enough", True))
    defined = {
        str(settings.get(pose, "name")): pose
        for pose in settings.get(cell.cell_cfg, "scan.poses")
    }

    start_s = cell.arm.get_state().timestamp_s
    best: ScanResult | None = None
    tried = 0

    for name in pose_names:
        if name not in defined:
            raise DriverError(
                f"scan pose not defined: {name!r} (cell.yaml has: {sorted(defined)})"
            )
        tried += 1
        result = _scan_at_one_pose(cell, defined[name], name, tried, start_s)
        if result.success and first_is_enough:
            return result
        if result.reason == REASON_OPERATOR_STOPPED:
            # The next pose is not tried: if the operator stopped, looking from another
            # angle is a motion too and counts as stopped.
            return result
        if best is None or len(result.targets) > len(best.targets):
            best = result

    return best if best is not None else ScanResult(False, REASON_NOT_REACHED)


def _scan_at_one_pose(
    cell: Cell, scan_pose: dict, name: str, tried: int, start_s: float
) -> ScanResult:
    arrival_reason = go_to_scan_pose(cell, scan_pose)
    if arrival_reason != REASON_OK:
        return ScanResult(
            False, arrival_reason, used_scan_pose=name, tried_pose_count=tried
        )

    wait_s = float(settings.get(cell.cell_cfg, "scan.wait_s"))
    if wait_s > 0.0:
        if waiting.wait_duration(cell, wait_s) is not Decision.CONTINUE:
            # The settling wait was cut: no frame is taken. Taking one would produce
            # targets from a frame shot while the arm was still shaking.
            return ScanResult(
                False,
                REASON_OPERATOR_STOPPED,
                used_scan_pose=name,
                tried_pose_count=tried,
            )

    # Pose and frame are taken at the same moment; a gap shifts the world coordinates.
    camera_pose_in_world = cell.camera.get_pose_in_world()
    frame = cell.camera.capture_frame()
    detections, diagnostics = _find(cell, frame, camera_pose_in_world)
    if not detections:
        return ScanResult(
            False, REASON_NO_DETECTION, used_scan_pose=name, tried_pose_count=tried,
            frame=frame, camera_pose_in_world=camera_pose_in_world, diagnostics=diagnostics,
        )

    pose_fit = matcher.fit_pose(detections, cell.model, cell.vision_cfg)
    items_list = target_selector.select(pose_fit, cell.model, cell.vision_cfg)
    duration_s = cell.arm.get_state().timestamp_s - start_s

    if not items_list.valid:
        return ScanResult(
            False,
            REASON_INVALID_FIT,
            used_scan_pose=name,
            tried_pose_count=tried,
            pose_fit=pose_fit,
            duration_s=duration_s,
            frame=frame,
            camera_pose_in_world=camera_pose_in_world,
            diagnostics=diagnostics,
        )

    log.event(
        _logger,
        "scan_done",
        pose=name,
        target=len(items_list.targets),
        skipped=len(items_list.skipped_items),
        residual_mm=round(pose_fit.residual_rms_m * 1000.0, 4),
    )
    return ScanResult(
        success=bool(items_list.targets),
        reason=REASON_OK if items_list.targets else REASON_NO_TARGET,
        targets=items_list.targets,
        skipped_items=items_list.skipped_items,
        used_scan_pose=name,
        tried_pose_count=tried,
        pose_fit=pose_fit,
        duration_s=duration_s,
        frame=frame,
        camera_pose_in_world=camera_pose_in_world,
        diagnostics=diagnostics,
    )


def _find(cell: Cell, frame, camera_pose_in_world: Pose):
    """Gets the detections and, if the detector can provide them, the frame diagnostics.

    Diagnostics are an optional ability, on purpose: "surface brightness" or
    "saturation ratio" are concepts of classical thresholding with no counterpart in
    a learned detector (vision/diagnostics.py). A required method would force it to
    make these numbers up. The caller asks, and otherwise works without.

    Since `DiagnosticsProvider` is `runtime_checkable`, `isinstance` only looks at
    whether the method exists, which is the documented use.

    In the production detector the two paths are the same code: the body of
    `PlateDetector.find` is `return self.find_and_diagnose(...)[0]`. So this cannot
    move the §3 numbers, and tests/test_detector_synthetic.py already guards the
    float equality of the two paths. If they move, the detector has diverged.
    """
    intrinsics_of = cell.camera.intrinsics_of()
    if isinstance(cell.detector, DiagnosticsProvider):
        detections, diagnostics = cell.detector.find_with_diagnostics(
            frame, intrinsics_of, camera_pose_in_world
        )
        return list(detections), diagnostics
    return cell.detector.find(frame, intrinsics_of, camera_pose_in_world), None


def go_to_scan_pose(cell: Cell, scan_pose: dict) -> str:
    """Takes the arm to a scan pose, passing through the start posture first.

    Returns `ok` on success and otherwise the failure reason. The reason has to be
    carried: an operator stop and an unreachable pose are not the same thing, and
    the next scan pose is tried for the second but not the first.

    Public because it has a second consumer (phase 18, PR 5): the teaching skill
    goes to the same poses in the same way and used to carry a copy of this. The
    copy reduced an operator stop on the teaching path to a bool, indistinguishable
    from a driver fault. One function means one contract.

    Inverse kinematics is a local solver seeded from the current joint state; moving
    straight from one scan pose to another, the wrist can hit its limit and find no
    solution (measured, note in config/cell.yaml). Going from a known posture makes
    the sequence deterministic: the same scenario follows the same path on every
    run, which repeatable measurement requires.
    """
    return_reason = return_to_start(cell)
    if return_reason != REASON_OK:
        return return_reason
    target = Pose.from_rpy(
        settings.get(scan_pose, "position_m"), settings.get(scan_pose, "rpy_rad")
    )
    result = go(cell, cell.base_to_world(target))
    return REASON_OK if result.success else result.reason


def return_to_start(cell: Cell) -> str:
    """Takes the arm to the start joint posture from settings.

    It moves in joint space: no inverse kinematics is needed, so it cannot fail to
    solve. This is the known point to return to when a cycle ends and when
    recovering from an error.

    It returns a reason, not a bool (phase 11): `ok` on success. Called as
    `if not ...` it catches no error, since every reason is a non-empty string and
    therefore true. The reason replaced the bool because an operator stop and a
    driver error are not the same: one is a decision, the other a fault.
    """
    try:
        target_angles = settings.get(cell.robot_cfg, "robot.start_joint_angles_rad")
        while True:
            cell.arm.move_joints(target_angles)
            decision = waiting.wait_for_motion(cell)
            if decision is Decision.CONTINUE:
                break
            # This is a joint space move: no guard check is needed to command it again,
            # since the target posture is fixed and known, which is the difference from
            # go().
            if decision is Decision.STOP or cell.gate.wait_to_resume() is Decision.STOP:
                log.warning(_logger, "return_to_start_stopped")
                return REASON_OPERATOR_STOPPED
    except DriverError as error_of:
        log.warning(
            _logger, "return_to_start_failed", reason=type(error_of).__name__
        )
        return REASON_DRIVER_ERROR
    return REASON_OK

