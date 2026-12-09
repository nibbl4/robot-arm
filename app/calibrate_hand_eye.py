"""Hand-eye calibration: PROJECT.md §9, the third calibration job.

The question: where on the flange is the camera? Every world coordinate coming
from the image passes through this transform; if it is wrong, the detector finds
the hole correctly but the arm goes to the wrong place, and the error gets
searched for in the vision code.

The setup is eye-in-hand: the board stays fixed on the table and the camera moves
with the arm. In each frame two things are known: the pose of the flange in the
robot base (from the arm) and the pose of the board in the camera (from
solvePnP). The equation AX = XB gives the flange ↔ camera transform from these two
chains; the solver is in kinematics/hand_eye.py (OpenCV 5.0 removed
cv2.calibrateHandEye from the Python bindings).

The flange goes into the chain, not the TCP (fixed 2026-09-05). The bracket is
bolted to the flange; changing the tool on the tip does not move the camera. With
the TCP, the solution would be the camera pose relative to the TCP and could not
be compared with the design value in the flange frame in cell.yaml; the difference
is the tool length (60 mm).

Why now: in simulation the right answer is known,
`camera.on_tip.offset_in_flange_frame` in cell.yaml. The value the calibration
finds is compared with it. On the real arm there will be no truth to compare with;
the confidence measure there is the spread across poses.

An important distinction: the offset in cell.yaml is the design (where the camera
will be mounted), while the hand_eye.yaml this tool produces is a measurement
(where it is actually mounted). In a real cell the two will not agree, and the
measurement is the right one.
"""

from __future__ import annotations

import argparse
import logging
import sys
from pathlib import Path
from typing import Any, Optional

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from app import calibrate_intrinsics  # noqa: E402
from common import (  # noqa: E402
    calibration,
    factory,
    log,  # noqa: E402
    settings,
)
from driver.base import Pose, RobotDriver  # noqa: E402
from driver.camera import Camera, Intrinsics  # noqa: E402
from kinematics import frames, hand_eye  # noqa: E402

_logger = logging.getLogger("app.calibrate_hand_eye")

# How many subsets to solve for the confidence measure. Since there is no truth to
# compare with on the real arm, the only measure is whether different parts of the
# same data give the same answer.
_SUBSET_COUNT = 8


def select_intrinsics(camera: Camera) -> tuple[Intrinsics, str]:
    """The calibrated intrinsics if present, otherwise what the camera knows.

    In production the calibration file is always used; a real camera has no truth of
    its own. In simulation, without the file, the camera's ideal values are used and
    this is reported: what is then measured is pure hand-eye error, with no intrinsic
    error mixed in.
    """
    from_file = calibration.read_intrinsics()
    if from_file is not None:
        return from_file, "calibration_file"
    log.warning(
        _logger,
        "intrinsics_file_missing",
        reason="run app/calibrate_intrinsics.py --write first",
    )
    return camera.intrinsics_of(), "camera_own_value"


def board_pose_in_camera(
    object_points: np.ndarray, corners: np.ndarray, intrinsics: Intrinsics
) -> Optional[tuple[np.ndarray, np.ndarray]]:
    """Pose of the board in the camera frame (rotation matrix, translation)."""
    success, rotation_vector, translation = cv2.solvePnP(
        object_points, corners, intrinsics.matrix(), intrinsics.distortion_array()
    )
    if not success:
        return None
    return cv2.Rodrigues(rotation_vector)[0], translation


def _subset_spread(
    flange_poses: list[Pose], board_poses: list[Pose], seed: int
) -> tuple[float, float, int]:
    """Spread of the solutions from different halves of the data.

    This is the only confidence measure on the real arm: there is no truth to compare
    with. If different parts of the same data do not give the same answer, the
    solution has fitted noise, not data, usually because of too little rotational
    variety.

    The spread is the largest difference among the subsets that could be solved, not
    the mean. A mean hides a single bad subset.
    """
    if len(flange_poses) < 6:
        return 0.0, 0.0, 0

    maker = np.random.default_rng(seed)
    solutions: list[Pose] = []
    for _ in range(_SUBSET_COUNT):
        choice = maker.permutation(len(flange_poses))[: max(3, len(flange_poses) // 2)]
        try:
            solutions.append(
                hand_eye.solve(
                    [flange_poses[i] for i in choice], [board_poses[i] for i in choice]
                )
            )
        except hand_eye.HandEyeError:
            continue

    if len(solutions) < 2:
        return 0.0, 0.0, len(solutions)

    max_position = max(
        left_side.position_distance_m(right_side)
        for order, left_side in enumerate(solutions)
        for right_side in solutions[order + 1 :]
    )
    max_angle = max(
        left_side.angle_distance_rad(right_side)
        for order, left_side in enumerate(solutions)
        for right_side in solutions[order + 1 :]
    )
    return max_position, max_angle, len(solutions)


def calibrate(
    arm: RobotDriver,
    camera: Camera,
    target,
    cell_cfg: dict[str, Any],
    intrinsics_of: Optional[Intrinsics] = None,
    collected: Optional[tuple] = None,
) -> Optional[dict[str, Any]]:
    """Runs the scan and solves the tip ↔ camera transform. None with too little data.

    If intrinsics are not given, the production path is followed: the calibration file
    if present, otherwise the camera's own value. Tests give them explicitly, because
    the calibration file is specific to the machine (.gitignore), and a test depending
    on its presence would give another result on a clean clone.
    """
    calib_cfg = settings.get(cell_cfg, "calibration.intrinsics")

    if intrinsics_of is None:
        intrinsics, intrinsics_source = select_intrinsics(camera)
    else:
        intrinsics, intrinsics_source = intrinsics_of, "from_caller"
    obj, image, flange_poses, _ = collected or calibrate_intrinsics.perform_scan(
        arm, camera, target, cell_cfg
    )

    # calibrateHandEye needs at least three poses and rotational variety; if
    # all frames are taken with one orientation the solution is not unique.
    if len(obj) < 3:
        log.error(_logger, "hand_eye_not_possible", frame=len(obj), minimum_value=3)
        return None

    used_flange: list[Pose] = []
    board_in_camera: list[Pose] = []

    for object_points, corners, flange_pose in zip(obj, image, flange_poses):
        solution = board_pose_in_camera(object_points, corners, intrinsics)
        if solution is None:
            continue
        board_in_camera.append(frames.from_matrix(solution[0], np.asarray(solution[1]).ravel()))
        used_flange.append(flange_pose)

    if len(used_flange) < 3:
        log.error(
            _logger, "hand_eye_not_possible", solved_pose=len(used_flange), minimum_value=3
        )
        return None

    try:
        solution = hand_eye.solve(used_flange, board_in_camera)
    except hand_eye.HandEyeError as error_of:
        log.error(_logger, "hand_eye_not_solved", message=str(error_of))
        return None

    spread_m, spread_rad, subset = _subset_spread(
        used_flange,
        board_in_camera,
        int(settings.get(calib_cfg, "poses.random_seed")),
    )
    return {
        "frame_count": len(used_flange),
        "intrinsics_source": intrinsics_source,
        "camera_pose_in_flange_frame": solution,
        "spread_m": spread_m,
        "spread_rad": spread_rad,
        "subset_count": subset,
    }


def compare_with_design(result: dict[str, Any], cell_cfg: dict[str, Any]) -> dict[str, float]:
    """Compares the measured transform with the design value in the settings file.

    In simulation design and reality are the same, so this comparison measures the
    accuracy of the calibration. In a real cell they do not agree, and the difference
    is a mounting error, not a calibration error.
    """
    design = calibrate_intrinsics._pose_from_settings(
        settings.get(cell_cfg, "camera.on_tip.offset_in_flange_frame")
    )
    measured = result["camera_pose_in_flange_frame"]
    return {
        "position_error_mm": 1000.0 * measured.position_distance_m(design),
        "angle_error_mrad": 1000.0 * measured.angle_distance_rad(design),
    }


def evaluate_thresholds(result: dict[str, Any], cell_cfg: dict[str, Any]) -> list[str]:
    """Returns the measures exceeding the threshold. An empty list means passed."""
    thresholds = settings.if_present(cell_cfg, "calibration.hand_eye.thresholds", None)
    if not thresholds:
        log.warning(
            _logger, "threshold_undefined", reason="calibration.hand_eye.thresholds is empty"
        )
        return []

    comparison = compare_with_design(result, cell_cfg)
    measured_ones = (
        ("position_error_mm", comparison["position_error_mm"],
         float(settings.get(thresholds, "max_position_error_mm"))),
        ("angle_error_mrad", comparison["angle_error_mrad"],
         float(settings.get(thresholds, "max_angle_error_mrad"))),
        ("spread_mm", 1000.0 * result["spread_m"],
         float(settings.get(thresholds, "max_spread_mm"))),
    )
    exceeding = [
        f"{dimension}: {measured:.4f} > {limit}"
        for dimension, measured, limit in measured_ones
        if measured > limit
    ]
    min_frames = int(settings.get(thresholds, "min_frames"))
    if result["frame_count"] < min_frames:
        exceeding.append(f"frame_count: {result['frame_count']} < {min_frames}")

    for message in exceeding:
        log.error(_logger, "threshold_exceeded", details=message)
    return exceeding


def main() -> int:
    parser = argparse.ArgumentParser(description="Hand-eye calibration (§9)")
    parser.add_argument(
        "--write", action="store_true", help="write the result to config/calib/hand_eye.yaml"
    )
    options = parser.parse_args()

    robot_cfg = settings.load("robot.yaml")
    cell_cfg = settings.load("cell.yaml")
    log.setup(settings.get(cell_cfg, "log"))
    cell_cfg["simulation"]["gui"] = False
    cell_cfg["simulation"]["real_time"] = False

    arm = factory.make_robot_driver(robot_cfg, cell_cfg)
    arm.connect()
    camera = factory.make_camera(cell_cfg, arm)
    camera.connect()
    target = factory.make_calibration_target(cell_cfg, arm)

    if target is None:
        log.error(_logger, "no_target", reason="on_a_real_cell_the_operator_places_the_board")
        camera.disconnect()
        arm.disconnect()
        return 1

    try:
        result = calibrate(arm, camera, target, cell_cfg)
        reference_records = (
            _measure_reference(arm, camera, cell_cfg, result)
            if (options.write and result is not None)
            else []
        )
    finally:
        camera.disconnect()
        arm.disconnect()

    if result is None:
        return 1

    measured = result["camera_pose_in_flange_frame"]
    log.event(
        _logger,
        "hand_eye_done",
        frame_count=result["frame_count"],
        intrinsics_source_name=result["intrinsics_source"],
        position_m=[round(value, 6) for value in measured.position_m],
        spread_mm=round(1000.0 * result["spread_m"], 4),
        spread_mrad=round(1000.0 * result["spread_rad"], 4),
        subset_count=result["subset_count"],
    )
    log.event(_logger, "compared_with_design", **compare_with_design(result, cell_cfg))

    if options.write:
        written = calibration.write_hand_eye(
            measured,
            residual_m=result["spread_m"],
            residual_rad=result["spread_rad"],
            frame_count=result["frame_count"],
        )
        log.event(_logger, "written", path=str(written))

        # The reference of the start of session check is written the same day
        # (§9). Taken another day, a drift that happened in between would enter
        # the reference and the check could never see it again.
        if reference_records:
            written = calibration.write_check_reference(
                reference_records, hand_eye_residual_m=result["spread_m"]
            )
            log.event(
                _logger, "check_reference_written",
                path=str(written), pose=len(reference_records),
            )
        else:
            log.warning(
                _logger, "check_reference_write_failed",
                reason="the marker was not seen from any check pose",
            )

    return 1 if evaluate_thresholds(result, cell_cfg) else 0


def _measure_reference(
    arm: RobotDriver, camera: Camera, cell_cfg: dict[str, Any], result
) -> list[dict]:
    """Measures the reference of the start of session check (§9).

    The solved hand-eye transform is given from here, not from the file: the file is
    written after this function, and trying to read it would use the value of the
    previous calibration, so the reference would be computed with a chain different
    from the one it was measured with.

    The import is inside the function: app/calibration_check.py already imports this
    module, and writing it at the top would be circular.
    """
    from app import calibration_check

    if result is None:
        return []
    return calibration_check.make_reference(
        arm, camera, cell_cfg, result["camera_pose_in_flange_frame"]
    )


if __name__ == "__main__":
    raise SystemExit(main())
