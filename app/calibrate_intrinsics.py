"""Intrinsic calibration of the camera: PROJECT.md §9, the third calibration job.

The arm views a chessboard from many poses and tilts; the inner corners are found
in each frame, and cv2.calibrateCamera solves the focal length, principal point
and distortion coefficients. The output is `config/calib/camera_intrinsics.yaml`.

Why now, with no hardware: whether this tool is right can be proven in simulation.
The true intrinsics of the virtual camera are derived from the field of view in
settings and are known exactly; the value the calibration recovers is compared
with them. Having the code tested when the real camera arrives removes the question
"is the calibration wrong or the lens bad".

In simulation the distortion is zero, so the recovered coefficients are expected
to be near zero too. That is a check, not a weakness: the tool must not invent a
distortion that is not there.

Variety of poses is critical. Calibration is an ill conditioned problem: if all
frames are taken from the same distance and head on, focal length and distance get
mixed up and the solution does not separate. So both height and tilt are varied.
"""

from __future__ import annotations

import argparse
import logging
import math
import sys
from pathlib import Path
from typing import Any, Optional

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from common import (  # noqa: E402
    calibration,
    factory,
    log,  # noqa: E402
    settings,
)
from driver.base import DriverError, Pose, RobotDriver  # noqa: E402
from driver.camera import Camera, Intrinsics  # noqa: E402
from kinematics import frames  # noqa: E402

_logger = logging.getLogger("app.calibrate_intrinsics")

# Search window and stopping criterion of the subpixel refinement. Corner positions
# are the raw data of calibration; calibrating with corners rounded to whole pixels
# is systematically wrong.
_SUBPIXEL_WINDOW = (5, 5)
_SUBPIXEL_CRITERIA = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)


def _rz(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _ry(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


# The fixed Rz(pi) at the flange. It must be the same as _FLANGE_ROTATION in
# kinematics/analytic.py: the pose generation here imitates the arm's kinematics.
_FLANGE_ROTATION = _rz(math.pi)


def wrist_turn_rad(
    board_center_in_base: np.ndarray, camera_offset_m: np.ndarray, q1_rad: float
) -> Optional[float]:
    """Wrist turn (q5) satisfying the constraint of 5 axes; None if there is none.

    The constraint itself. The tool axis is always inside the arm plane (the vertical
    plane set by J1), and the flange has to lie in that plane too (the structural limit
    of 5 axes, kinematics/analytic.py). Because the camera is mounted beside the
    flange, offset [0.07, 0, 0], the camera looking at the board and the flange staying
    in the plane are not two separate conditions but a single equation:

        -Cx*sin(q1) + Cy*cos(q1) = -ox*sin(q5) - oy*cos(q5)

    The left side is the perpendicular distance of the board centre from the arm plane,
    the right side the component of the camera bracket in the same direction. The
    wrist turn brings the bracket back to the plane; if it cannot (|left| > bracket
    radius), there is no solution at that azimuth, which is not a fault but the
    definition of the arm.

    With this geometry q1 can only be solved within ±22.6 degrees (measured: board
    distance 0.182 m, bracket radius 0.07 m, asin(0.07/0.182) = 22.6 degrees). The old
    tool did not know this constraint at all: it put the camera on a random patch of a
    sphere looking at the board and left the roll free. It worked on the 7 axis KUKA
    iiwa; on our own arm 24 of 24 poses were unreachable and the calibration collected
    zero frames.

    There are two branches (the two solutions of asin); the one closest to the seed is
    chosen so that the wrist stays in the middle of its range.
    """
    radius = float(np.hypot(camera_offset_m[0], camera_offset_m[1]))
    if radius < 1e-12:
        # Camera on the tool axis: the constraint holds by itself, but only if the
        # board is in the plane too. This mounting is not used today.
        return 0.0

    left_side = -float(board_center_in_base[0]) * math.sin(q1_rad) + float(
        board_center_in_base[1]
    ) * math.cos(q1_rad)
    if abs(left_side / radius) > 1.0:
        return None

    phase = math.atan2(-float(camera_offset_m[1]), -float(camera_offset_m[0]))
    base_angle = math.asin(left_side / radius)
    candidates = (base_angle - phase, math.pi - base_angle - phase)
    return min(candidates, key=lambda angle: abs(math.atan2(math.sin(angle), math.cos(angle))))


def camera_poses(
    calib_cfg: dict[str, Any],
    board_pose_in_world: Pose,
    cell_cfg: dict[str, Any],
) -> list[Pose]:
    """Calibration poses looking at the board that the arm can reach (world frame).

    Calibration is an ill conditioned problem: with all frames from one distance and
    head on, focal length and distance get mixed up and the solution does not
    separate. So distance, tilt and azimuth are all varied.

    The poses are built according to the 5 axis constraint rather than filtered later.
    The three free parameters are the arm's own:

        q1      azimuth of the arm plane      (azimuth_range_rad)
        tilt    tool axis away from vertical; its range depends on the distance
                (near_tilt_range_rad / far_tilt_range_rad)
        h       distance of the camera from the board (height_range_m)

    The wrist turn q5 is not free; it is solved from the constraint (wrist_turn_rad).
    Azimuths that cannot be solved are skipped and counted, not swallowed silently.

    The returned pose is that of the camera, not the arm; `_tip_pose_in_base` turns it
    into the TCP target given to the arm.
    """
    pose_cfg = settings.get(calib_cfg, "poses")
    count = int(settings.get(pose_cfg, "count"))
    height_low, height_high = settings.get(pose_cfg, "height_range_m")
    near_tilt = settings.get(pose_cfg, "near_tilt_range_rad")
    far_tilt = settings.get(pose_cfg, "far_tilt_range_rad")
    azimuth_low, azimuth_high = settings.get(pose_cfg, "azimuth_range_rad")
    maker = np.random.default_rng(int(settings.get(pose_cfg, "random_seed")))

    base = _pose_from_settings(settings.get(cell_cfg, "cell.robot_base_in_world"))
    offset = np.asarray(
        settings.get(cell_cfg, "camera.on_tip.offset_in_flange_frame.position_m"),
        dtype=np.float64,
    )
    center_in_base = np.asarray(
        frames.express_in_frame(board_pose_in_world, base).position_m, dtype=np.float64
    )

    poses: list[Pose] = []
    out_of_bounds = 0
    for order in range(count):
        # Distance and tilt are swept regularly (so the whole range is guaranteed to
        # be covered), azimuth is chosen at random (so that poses do not line up in
        # one plane). The same division as in the old tool; only which axis is left
        # random changed.
        margin = order / max(1, count - 1)
        height = float(height_low + margin * (height_high - height_low))
        # The tilt range depends on the distance: a rectangular sweep does not fit
        # into the region the arm can reach. Details and map: config/cell.yaml,
        # calibration.intrinsics.poses.
        tilt_low = float(near_tilt[0] + margin * (far_tilt[0] - near_tilt[0]))
        tilt_high = float(near_tilt[1] + margin * (far_tilt[1] - near_tilt[1]))
        slope = float(tilt_low + (tilt_high - tilt_low) * ((order % 4) / 3.0))
        q1 = float(maker.uniform(azimuth_low, azimuth_high))

        q5 = wrist_turn_rad(center_in_base, offset, q1)
        if q5 is None:
            out_of_bounds += 1
            continue

        # t4 = total tilt of the tool axis. pi = straight down; taking back by the
        # tilt makes the camera look at the board at an angle.
        t4 = math.pi - slope
        rotation_matrix = _rz(q1) @ _ry(t4) @ _rz(q5) @ _FLANGE_ROTATION
        view_direction = rotation_matrix[:, 2]
        position_in_base = center_in_base - height * view_direction
        poses.append(
            frames.compose(base, frames.from_matrix(rotation_matrix, position_in_base))
        )

    log.event(
        _logger,
        "calibration_poses_generated",
        requested=count,
        generated=len(poses),
        out_of_bounds_azimuth=out_of_bounds,
    )
    return poses


def _tip_pose_in_base(
    camera_pose_in_world: Pose, cell_cfg: dict[str, Any]
) -> Pose:
    """Turns the desired camera pose into the TCP pose to give to the arm.

    The chain has three links, and the middle one was missing for a while (found
    2026-09-05):

        camera = flange * camera_offset     (bracket bolted to the flange)
        TCP    = flange * tool_offset       (tool mounted on the flange)

    so TCP = camera * camera_offset^-1 * tool_offset.

    The offset key got the name `offset_in_flange_frame` in phase 8; until then it was
    relative to the TCP. This tool read the new name but built the old chain: it went
    from camera to flange and gave the result to the arm as if it were the TCP target.
    The difference is exactly the tool length (60 mm), and nothing raises an error:
    the camera silently looks from 60 mm off.
    """
    camera_offset = _pose_from_settings(
        settings.get(cell_cfg, "camera.on_tip.offset_in_flange_frame")
    )
    flange_in_world = frames.compose(camera_pose_in_world, frames.inverse(camera_offset))
    tip_in_world = frames.compose(flange_in_world, factory.tool_offset(cell_cfg))
    base = _pose_from_settings(settings.get(cell_cfg, "cell.robot_base_in_world"))
    return frames.express_in_frame(tip_in_world, base)


def _pose_from_settings(section: dict[str, Any]) -> Pose:
    return Pose.from_rpy(settings.get(section, "position_m"), settings.get(section, "rpy_rad"))


def _collect_corners(
    arm: RobotDriver,
    camera: Camera,
    target,
    cell_cfg: dict[str, Any],
    poses: list[Pose],
) -> tuple[list[np.ndarray], list[np.ndarray], list[Pose], tuple[int, int]]:
    """Goes to each pose, grabs the frame and records inner corners and the flange pose.

    The flange pose is not needed for intrinsic calibration but is the raw data of
    hand-eye calibration; it is collected here so the two tools do not run the same
    scan twice.

    Poses that cannot be reached or where the board is not visible are not skipped
    silently; they are counted and reported. How many frames the calibration rests on
    is the first indicator of how reliable the result is.
    """
    inner_corners = target.inner_corners()
    object_template = target.object_points()

    object_points: list[np.ndarray] = []
    image_points: list[np.ndarray] = []
    flange_poses: list[Pose] = []
    unreachable = 0
    not_visible = 0
    resolution: tuple[int, int] | None = None

    for order, camera_pose in enumerate(poses):
        try:
            arm.move_to_pose(_tip_pose_in_base(camera_pose, cell_cfg))
        except DriverError:
            unreachable += 1
            continue
        while not arm.is_done():
            pass

        # Pose and image are taken at the same moment; since the arm has settled
        # there is no drift between them.
        #
        # What is recorded is the flange, not the TCP. The camera bracket is
        # bolted to the flange (RobotState in driver/base.py). The hand-eye solver
        # extracts from this chain the camera pose in the frame given to it; with
        # the TCP, the result would be the camera relative to the TCP and could
        # not be compared with the design value in the flange frame in cell.yaml,
        # the difference being the tool length (60 mm).
        state = arm.get_state()
        gray = cv2.cvtColor(camera.capture_frame().color, cv2.COLOR_BGR2GRAY)
        resolution = (gray.shape[1], gray.shape[0])
        was_found, corners = cv2.findChessboardCorners(gray, inner_corners, None)
        if not was_found:
            not_visible += 1
            continue

        object_points.append(object_template.copy())
        image_points.append(
            cv2.cornerSubPix(gray, corners, _SUBPIXEL_WINDOW, (-1, -1), _SUBPIXEL_CRITERIA)
        )
        flange_poses.append(state.flange_pose_in_robot_base)

    log.event(
        _logger,
        "corner_collection_done",
        requested_pose=len(poses),
        used=len(object_points),
        unreachable=unreachable,
        not_visible=not_visible,
    )
    if resolution is None:
        # No pose could be reached: the resolution is read from settings. This
        # used to look at the size of the last frame and crashed with
        # UnboundLocalError when not even one frame was taken, while the real
        # fault (no pose reachable) was written in the log above.
        resolution = (
            int(settings.get(cell_cfg, "camera.resolution.width")),
            int(settings.get(cell_cfg, "camera.resolution.height")),
        )
    return object_points, image_points, flange_poses, resolution


def perform_scan(
    arm: RobotDriver,
    camera: Camera,
    target,
    cell_cfg: dict[str, Any],
) -> tuple[list[np.ndarray], list[np.ndarray], list[Pose], tuple[int, int]]:
    """Places the board, visits the poses and collects the raw data.

    Separate from solving: intrinsic and hand-eye calibration use the same scan. In
    tests it runs once and feeds both solutions; otherwise the suite would visit the
    same 24 poses twice.
    """
    calib_cfg = settings.get(cell_cfg, "calibration.intrinsics")
    board_pose = _pose_from_settings(settings.get(calib_cfg, "pose_in_world"))
    target.place(board_pose)
    return _collect_corners(
        arm, camera, target, cell_cfg,
        camera_poses(calib_cfg, board_pose, cell_cfg),
    )


def calibrate(
    arm: RobotDriver,
    camera: Camera,
    target,
    cell_cfg: dict[str, Any],
    collected: Optional[tuple] = None,
) -> Optional[dict[str, Any]]:
    """Solves the intrinsics. None if there are not enough frames.

    If `collected` is given, the scan is not repeated; the output of `perform_scan()`
    is expected.
    """
    calib_cfg = settings.get(cell_cfg, "calibration.intrinsics")
    obj, image, _, resolution = collected or perform_scan(arm, camera, target, cell_cfg)

    # Below five frames the solution is numerically meaningless: nine unknowns
    # (fx, fy, cx, cy, five distortion) and six degrees of freedom per frame.
    if len(obj) < 5:
        log.error(_logger, "calibration_not_possible", frame=len(obj), minimum_value=5)
        return None

    residual, matrix, distortion, _, _ = cv2.calibrateCamera(
        obj, image, resolution, None, None, flags=_model_flags(calib_cfg)
    )
    return {
        "frame_count": len(obj),
        "fx": float(matrix[0, 0]),
        "fy": float(matrix[1, 1]),
        "cx": float(matrix[0, 2]),
        "cy": float(matrix[1, 2]),
        "distortion": [float(k) for k in np.asarray(distortion).ravel()],
        "width": int(resolution[0]),
        "height": int(resolution[1]),
        "residual_px": float(residual),
    }


def _model_flags(calib_cfg: dict[str, Any]) -> int:
    """Reads from settings which terms of the distortion model are free.

    With too much freedom the solver absorbs corner noise as distortion: measured, with
    k3 free, in simulation (true distortion zero) |k|max comes out 0.29, with k3 fixed
    0.028.
    """
    model = settings.if_present(calib_cfg, "model", {}) or {}
    flags_value = 0
    if bool(model.get("fix_k3", True)):
        flags_value |= cv2.CALIB_FIX_K3
    if bool(model.get("zero_tangential", False)):
        flags_value |= cv2.CALIB_ZERO_TANGENT_DIST
    return flags_value


def compare_with_truth(result: dict[str, Any], camera: Camera) -> dict[str, float]:
    """Compares the recovered values with the truth the simulation knows.

    Only meaningful in simulation; with a real camera there is no truth to compare
    with, and the confidence measure is the residual error.
    """
    actual = camera.intrinsics_of()
    return {
        "fx_error_percent": 100.0 * abs(result["fx"] - actual.fx) / actual.fx,
        "fy_error_percent": 100.0 * abs(result["fy"] - actual.fy) / actual.fy,
        "cx_error_px": abs(result["cx"] - actual.cx),
        "cy_error_px": abs(result["cy"] - actual.cy),
        "max_distortion": max(abs(k) for k in result["distortion"]),
    }


def evaluate_thresholds(
    result: dict[str, Any], camera: Camera, cell_cfg: dict[str, Any]
) -> list[str]:
    """Returns the measures exceeding the threshold. An empty list means passed.

    In simulation the correctness of calibration can be tested because the true values
    are known. With a real camera there is no truth to compare with; there only the
    residual error and the frame count are meaningful.
    """
    thresholds = settings.if_present(cell_cfg, "calibration.intrinsics.thresholds", None)
    if not thresholds:
        log.warning(
            _logger, "threshold_undefined", reason="calibration.intrinsics.thresholds is empty"
        )
        return []

    comparison = compare_with_truth(result, camera)
    measured_ones = (
        ("fx_error_percent", comparison["fx_error_percent"],
         float(settings.get(thresholds, "max_focal_error_percent"))),
        ("fy_error_percent", comparison["fy_error_percent"],
         float(settings.get(thresholds, "max_focal_error_percent"))),
        ("cx_error_px", comparison["cx_error_px"],
         float(settings.get(thresholds, "max_principal_point_error_px"))),
        ("cy_error_px", comparison["cy_error_px"],
         float(settings.get(thresholds, "max_principal_point_error_px"))),
        # In simulation the true distortion is zero; every coefficient here is what
        # the solver made up from noise.
        ("phantom_distortion", comparison["max_distortion"],
         float(settings.get(thresholds, "max_phantom_distortion"))),
        ("residual_px", result["residual_px"],
         float(settings.get(thresholds, "max_residual_px"))),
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
    parser = argparse.ArgumentParser(description="Intrinsic calibration (§9)")
    parser.add_argument(
        "--write", action="store_true", help=(
            "write the result to config/calib/camera_intrinsics.yaml"
        )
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
        log.error(
            _logger, "no_target", reason="on_a_real_cell_the_operator_places_the_board"
        )
        camera.disconnect()
        arm.disconnect()
        return 1

    try:
        result = calibrate(arm, camera, target, cell_cfg)
    finally:
        camera.disconnect()
        arm.disconnect()

    if result is None:
        return 1

    log.event(_logger, "calibration_done", **{
        key: value for key, value in result.items() if key != "distortion"
    })
    log.event(_logger, "distortion", coefficients=result["distortion"])
    log.event(_logger, "compared_with_truth", **compare_with_truth(result, camera))

    if options.write:
        written = calibration.write_intrinsics(
            Intrinsics(
                fx=result["fx"], fy=result["fy"], cx=result["cx"], cy=result["cy"],
                width=result["width"], height=result["height"],
                distortion=tuple(result["distortion"]),
            ),
            residual_px=result["residual_px"],
            frame_count=result["frame_count"],
        )
        log.event(_logger, "written", path=str(written))

    return 1 if evaluate_thresholds(result, camera, cell_cfg) else 0


if __name__ == "__main__":
    raise SystemExit(main())
