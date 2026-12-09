"""Transforms between coordinate frames, kept in one central place.

PROJECT.md §4: "Transforms are kept in one central place." This module is it.
The driver, camera and detector do not repeat the same maths themselves.

Defined frames: world, robot_base, tip, camera, tray, part. Every pose carries
its frame in the variable name.

The module is pure NumPy and does not depend on PyBullet: real hardware has no
simulator installed but still needs these transforms.

What a Pose means: the place of a frame inside its parent frame.
``tip_pose_in_world`` is both "the pose of the tip in the world" and "the
transform that takes a point in the tip frame into the world". The two are the
same thing, and the whole module rests on that reading.
"""

from __future__ import annotations

import math
from typing import Sequence

import numpy as np

from driver.base import Pose

IDENTITY = Pose(position_m=(0.0, 0.0, 0.0), orientation_quat=(0.0, 0.0, 0.0, 1.0))


def compose(outer_pose: Pose, inner_pose: Pose) -> Pose:
    """Chains two transforms.

    compose(tip_pose_in_world, camera_pose_in_tip) -> camera_pose_in_world

    The second argument is expressed in the frame of the first; the result is in
    the parent frame of the first.
    """
    rotated_position = _rotate(outer_pose.orientation_quat, inner_pose.position_m)
    return Pose(
        position_m=tuple(float(d + i) for d, i in zip(outer_pose.position_m, rotated_position)),
        orientation_quat=_quat_multiply(outer_pose.orientation_quat, inner_pose.orientation_quat),
    )


def inverse(pose: Pose) -> Pose:
    """Returns the inverse of a transform.

    inverse(camera_pose_in_world) -> the transform from world into camera frame.
    """
    inverse_quat = _quat_conjugate(pose.orientation_quat)
    rotated_position = _rotate(inverse_quat, pose.position_m)
    return Pose(
        position_m=tuple(float(-component) for component in rotated_position),
        orientation_quat=inverse_quat,
    )


def express_in_frame(pose_in_parent_frame: Pose, target_frame_pose_in_parent: Pose) -> Pose:
    """Moves a pose from the parent frame into another frame.

    express_in_frame(part_pose_in_world, robot_base_pose_in_world)
        -> part_pose_in_robot_base
    """
    return compose(inverse(target_frame_pose_in_parent), pose_in_parent_frame)


def transform_point(pose: Pose, point_m: Sequence[float]) -> tuple[float, float, float]:
    """Transforms a single point (for a coordinate without orientation).

    transform_point(camera_pose_in_world, point_in_camera) -> point_in_world
    """
    rotated = _rotate(pose.orientation_quat, point_m)
    return tuple(float(k + d) for k, d in zip(pose.position_m, rotated))


def transform_direction(pose: Pose, direction: Sequence[float]) -> tuple[float, float, float]:
    """Rotates a direction vector; no translation is applied.

    Used for quantities such as a ray direction or a surface normal.
    """
    return tuple(float(component) for component in _rotate(pose.orientation_quat, direction))


def rotation_from_quat(pose: Pose) -> np.ndarray:
    """3x3 rotation matrix of a pose. Its columns are the x, y, z axes of the frame."""
    x, y, z, w = pose.orientation_quat
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def from_matrix(rotation_matrix: np.ndarray, position_m: Sequence[float]) -> Pose:
    """Builds a Pose from a 3x3 rotation matrix and a position, the inverse of rotation_from_quat.

    The calibration world produces matrices (cv2.Rodrigues, cv2.solvePnP and
    cv2.calibrateHandEye all return a matrix or a rotation vector), while this
    project speaks in Pose. Converting in one place stops every calibration tool
    from writing its own quaternion maths.

    Shepperd's method: the largest of the four diagonal candidates is chosen. The
    direct formula tends to divide by zero as the trace approaches negative values.
    """
    matrix = np.asarray(rotation_matrix, dtype=np.float64).reshape(3, 3)
    trace_value = float(np.trace(matrix))

    if trace_value > 0.0:
        scale = math.sqrt(trace_value + 1.0) * 2.0
        w = 0.25 * scale
        x = (matrix[2, 1] - matrix[1, 2]) / scale
        y = (matrix[0, 2] - matrix[2, 0]) / scale
        z = (matrix[1, 0] - matrix[0, 1]) / scale
    elif matrix[0, 0] > matrix[1, 1] and matrix[0, 0] > matrix[2, 2]:
        scale = math.sqrt(1.0 + matrix[0, 0] - matrix[1, 1] - matrix[2, 2]) * 2.0
        w = (matrix[2, 1] - matrix[1, 2]) / scale
        x = 0.25 * scale
        y = (matrix[0, 1] + matrix[1, 0]) / scale
        z = (matrix[0, 2] + matrix[2, 0]) / scale
    elif matrix[1, 1] > matrix[2, 2]:
        scale = math.sqrt(1.0 + matrix[1, 1] - matrix[0, 0] - matrix[2, 2]) * 2.0
        w = (matrix[0, 2] - matrix[2, 0]) / scale
        x = (matrix[0, 1] + matrix[1, 0]) / scale
        y = 0.25 * scale
        z = (matrix[1, 2] + matrix[2, 1]) / scale
    else:
        scale = math.sqrt(1.0 + matrix[2, 2] - matrix[0, 0] - matrix[1, 1]) * 2.0
        w = (matrix[1, 0] - matrix[0, 1]) / scale
        x = (matrix[0, 2] + matrix[2, 0]) / scale
        y = (matrix[1, 2] + matrix[2, 1]) / scale
        z = 0.25 * scale

    norm = math.sqrt(x * x + y * y + z * z + w * w)
    return Pose(
        position_m=(float(position_m[0]), float(position_m[1]), float(position_m[2])),
        orientation_quat=(x / norm, y / norm, z / norm, w / norm),
    )


def axes(pose: Pose) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Gives the x, y, z unit axes of a frame in its parent frame.

    The camera frame follows OpenCV (+X right, +Y down, +Z along the view); the z
    axis is the view direction.
    """
    matrix = rotation_from_quat(pose)
    return matrix[:, 0], matrix[:, 1], matrix[:, 2]


# --- quaternion maths (x, y, z, w order, same as PyBullet) -----------------


def _quat_multiply(
    left_side: Sequence[float],
    right_side: Sequence[float],
) -> tuple[float, float, float, float]:
    x1, y1, z1, w1 = left_side
    x2, y2, z2, w2 = right_side
    return (
        float(w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2),
        float(w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2),
        float(w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2),
        float(w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2),
    )


def _quat_conjugate(quat: Sequence[float]) -> tuple[float, float, float, float]:
    """Conjugate of a unit quaternion, which equals its inverse."""
    x, y, z, w = quat
    return (float(-x), float(-y), float(-z), float(w))


def _rotate(quat: Sequence[float], vector: Sequence[float]) -> tuple[float, float, float]:
    """Rotates a vector by a quaternion: v' = q v q*."""
    x, y, z, w = quat
    vx, vy, vz = (float(component) for component in vector)

    # v' = v + 2w(u x v) + 2(u x (u x v)),  u = (x, y, z)
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (
        vx + w * tx + (y * tz - z * ty),
        vy + w * ty + (z * tx - x * tz),
        vz + w * tz + (x * ty - y * tx),
    )
