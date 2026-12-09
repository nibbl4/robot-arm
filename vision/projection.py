"""Conversion between pixel and world coordinates.

The detector returns world coordinates, not pixels (PROJECT.md §4). This module is
the only place that does the conversion; detectors do not write their own
projection.

Method: ray-plane intersection. The ray from the camera is intersected with the
horizontal plane representing the top surface of the part. The depth buffer is
deliberately not used: the simulation has depth, but the cheap real USB camera
will not. A method that works in simulation must work in reality too, otherwise
the vision side has to be rewritten when the hardware arrives.

The camera frame follows OpenCV: +X right, +Y down, +Z viewing direction.
"""

from __future__ import annotations

import math
from typing import Sequence

import cv2
import numpy as np

from driver.base import Pose
from driver.camera import Intrinsics
from kinematics import frames


class ProjectionError(Exception):
    """The ray does not intersect the plane or the point is behind the camera."""


# If the ray is more parallel to the plane than this, the intersection is
# numerically meaningless: a very small angle error moves it by metres.
_MIN_SLOPE = 1e-6


def pixel_ray(intrinsics_of: Intrinsics, pixel: Sequence[float]) -> np.ndarray:
    """Unit direction vector, in the camera frame, of the ray from a pixel.

    pixel: (u, v), u the column from left to right, v the row from top to bottom.
    Pixel centres are integers; subpixel values are accepted.

    The incoming pixel is the one measured in the image, that is, distorted; the lens
    distortion is undone here. If this correction were skipped, the error would not
    show in simulation (coefficients are zero there) but on a real lens it would eat
    the error budget by itself: on an ordinary USB camera at 640x480 with k1=-0.10,
    the shift at the frame corner is 30 pixels, 11 mm at a scale of 0.38 mm/pixel
    (the budget is 3.0 mm, PROJECT.md §3).

    With zero coefficients cv2.undistortPoints gives bit for bit the same result as
    the ideal pinhole formula (measured), so simulation numbers are unaffected by
    this correction.
    """
    distorted = np.array([[[float(pixel[0]), float(pixel[1])]]], dtype=np.float64)
    undistorted = cv2.undistortPoints(
        distorted, intrinsics_of.matrix(), intrinsics_of.distortion_array()
    ).reshape(2)

    direction = np.array([undistorted[0], undistorted[1], 1.0], dtype=np.float64)
    return direction / float(np.linalg.norm(direction))


def ray_in_world(
    intrinsics_of: Intrinsics,
    camera_pose_in_world: Pose,
    pixel: Sequence[float],
) -> tuple[np.ndarray, np.ndarray]:
    """Gives the ray of a pixel in the world frame: (origin_m, unit_direction).

    The origin is the optical centre of the camera.
    """
    direction_in_camera = pixel_ray(intrinsics_of, pixel)
    direction_in_world = np.array(
        frames.transform_direction(camera_pose_in_world, direction_in_camera), dtype=np.float64
    )
    start = np.array(camera_pose_in_world.position_m, dtype=np.float64)
    return start, direction_in_world


def project_to_plane(
    intrinsics_of: Intrinsics,
    camera_pose_in_world: Pose,
    pixel: Sequence[float],
    plane_height_m: float,
) -> tuple[float, float, float]:
    """Converts a pixel to a world point on the horizontal plane z = plane_height_m.

    The plane height comes from settings: table top + part thickness. Neglecting the
    part thickness goes straight into the measurement: with a tilted camera, 6 mm of
    thickness turns into centimetres of lateral shift.

    If the ray is parallel to the plane or the plane is behind the camera,
    ProjectionError is raised; a wild coordinate is never returned silently.
    """
    start, direction = ray_in_world(intrinsics_of, camera_pose_in_world, pixel)

    if abs(direction[2]) < _MIN_SLOPE:
        raise ProjectionError(
            "the ray is parallel to the plane; no point on the plane for this pixel"
        )

    distance = (plane_height_m - start[2]) / direction[2]
    if distance <= 0.0:
        raise ProjectionError(
            f"the plane (z={plane_height_m:.3f} m) is behind the camera"
        )

    point = start + distance * direction
    return (float(point[0]), float(point[1]), float(point[2]))


def project_to_pixel(
    intrinsics_of: Intrinsics,
    camera_pose_in_world: Pose,
    point_in_world: Sequence[float],
) -> tuple[float, float]:
    """Gives where a world point appears in the image, the inverse of project_to_plane.

    Used for measurement, verification and drawing marks on the image. If the point
    is behind the camera, ProjectionError is raised.
    """
    point_in_camera = frames.transform_point(
        frames.inverse(camera_pose_in_world), point_in_world
    )
    depth = point_in_camera[2]
    if depth <= _MIN_SLOPE:
        raise ProjectionError("the point is behind the camera or exactly at the lens")

    # Normalised plane coordinates, then the lens distortion is applied: this
    # function answers "where does the point appear in the image", and in a real
    # image it appears at the distorted place. Being the inverse of pixel_ray,
    # the two must use the same model.
    x = point_in_camera[0] / depth
    y = point_in_camera[1] / depth
    x_distorted, y_distorted = _apply_distortion(x, y, intrinsics_of.distortion_array())

    return (
        intrinsics_of.cx + intrinsics_of.fx * x_distorted,
        intrinsics_of.cy + intrinsics_of.fy * y_distorted,
    )


def _apply_distortion(
    x: float, y: float, coefficients: np.ndarray
) -> tuple[float, float]:
    """OpenCV's radial and tangential distortion model, in the forward direction.

    It is closed form and needs no iteration, while the reverse (undistortPoints) is
    iterative. Coefficients are in the order (k1, k2, p1, p2, k3); missing ones count
    as zero, and if all are zero the point is returned as is.
    """
    array_values = np.zeros(5, dtype=np.float64)
    array_values[: len(coefficients)] = np.asarray(coefficients, dtype=np.float64).ravel()[:5]
    k1, k2, p1, p2, k3 = array_values

    r2 = x * x + y * y
    radial = 1.0 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2
    return (
        x * radial + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x),
        y * radial + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y,
    )


def metres_per_pixel(
    intrinsics_of: Intrinsics,
    camera_pose_in_world: Pose,
    plane_height_m: float,
) -> float:
    """How many metres a pixel corresponds to on the plane (approximately).

    It exists so the detector can answer "how many pixels wide a circle should I look
    for" from the hole diameter in millimetres in settings: instead of writing pixel
    thresholds in code, they are derived from the real size. Computed at the image
    centre assuming the plane is perpendicular to the camera; with a tilted view it
    drifts towards the edges.
    """
    height_difference = abs(camera_pose_in_world.position_m[2] - plane_height_m)
    _, _, view_direction = frames.axes(camera_pose_in_world)
    slope = abs(float(view_direction[2]))
    if slope < _MIN_SLOPE:
        raise ProjectionError("the camera looks parallel to the plane; scale undefined")

    distance = height_difference / slope
    return distance / intrinsics_of.fy


def angle_distance_rad(left_side: Sequence[float], right_side: Sequence[float]) -> float:
    """Angle between two direction vectors, used to compare rays."""
    left_array = np.asarray(left_side, dtype=np.float64)
    right_array = np.asarray(right_side, dtype=np.float64)
    cross_sum = float(np.linalg.norm(np.cross(left_array, right_array)))
    point = float(np.dot(left_array, right_array))
    return math.atan2(cross_sum, point)
