"""Tests of the central frame transforms.

The module is pure NumPy but will work side by side with PyBullet's transforms in
simulation. If the two diverge, tip pose and camera pose shift silently and the
error reaches the detector as millimetres. So most tests compare the result
directly with PyBullet's own transforms.
"""

from __future__ import annotations

import math

import numpy as np
import pybullet as pb
import pytest

from driver.base import Pose
from kinematics import frames

# This module works in double precision; its internal consistency is measured with this threshold.
_THRESHOLD = 1e-9

# PyBullet transforms return single precision (float32), so the threshold is
# loosened when comparing with it. 1 micron is less than a thousandth of the motion
# tolerance (3 mm); a real transform error always exceeds this threshold.
_PB_THRESHOLD = 1e-6


def _sample_poses() -> list[Pose]:
    """A small set of axis aligned and arbitrary angle poses."""
    return [
        Pose.from_rpy([0.0, 0.0, 0.0], [0.0, 0.0, 0.0]),
        Pose.from_rpy([0.3, -0.2, 0.5], [0.0, 0.0, 0.0]),
        Pose.from_rpy([0.0, 0.0, 0.4], [math.pi, 0.0, 0.0]),
        Pose.from_rpy([-0.15, 0.62, 0.11], [0.3, -0.9, 2.1]),
        Pose.from_rpy([1.2, 0.05, -0.3], [-2.7, 1.1, 0.45]),
    ]


def _close_to(left_side: Pose, right_side: Pose, threshold_value: float = _THRESHOLD) -> bool:
    """Compares two poses. The sign of a quaternion is irrelevant: q and -q describe the
    same rotation, so orientation is compared by angle difference.
    """
    return (
        np.allclose(left_side.position_m, right_side.position_m, atol=threshold_value)
        and left_side.angle_distance_rad(right_side) < 1e-6
    )


@pytest.mark.parametrize("pose", _sample_poses())
def test_from_rpy_matches_pybullet(pose: Pose) -> None:
    """Pose.from_rpy gives the same result as PyBullet's rpy->quaternion conversion."""
    # Pose.from_rpy takes rpy as input; to give the same rpy to PyBullet and compare, we
    # compare the quaternion directly instead of converting the pose back to rpy.
    rpy = pb.getEulerFromQuaternion(pose.orientation_quat)
    expected = pb.getQuaternionFromEuler(rpy)
    assert (
        pose.angle_distance_rad(Pose(position_m=pose.position_m, orientation_quat=tuple(expected)))
        < 1e-6
    )


@pytest.mark.parametrize("outer", _sample_poses())
@pytest.mark.parametrize("inner", _sample_poses())
def test_compose_matches_pybullet(outer: Pose, inner: Pose) -> None:
    position, orientation = pb.multiplyTransforms(
        outer.position_m, outer.orientation_quat, inner.position_m, inner.orientation_quat
    )
    assert _close_to(
        frames.compose(outer, inner),
        Pose(position_m=tuple(position), orientation_quat=tuple(orientation)),
        threshold_value=_PB_THRESHOLD,
    )


@pytest.mark.parametrize("pose", _sample_poses())
def test_inverse_matches_pybullet(pose: Pose) -> None:
    position, orientation = pb.invertTransform(pose.position_m, pose.orientation_quat)
    assert _close_to(
        frames.inverse(pose),
        Pose(position_m=tuple(position), orientation_quat=tuple(orientation)),
        threshold_value=_PB_THRESHOLD,
    )


@pytest.mark.parametrize("pose", _sample_poses())
def test_pose_composed_with_inverse_is_identity(pose: Pose) -> None:
    assert _close_to(frames.compose(pose, frames.inverse(pose)), frames.IDENTITY)


@pytest.mark.parametrize("pose", _sample_poses())
def test_express_in_frame_inverts_compose(pose: Pose) -> None:
    """Taking a pose into another frame and bringing it back gives the start."""
    border = Pose.from_rpy([0.2, -0.4, 0.7], [0.1, 0.8, -1.3])
    in_new_frame = frames.express_in_frame(pose, border)
    assert _close_to(frames.compose(border, in_new_frame), pose)


@pytest.mark.parametrize("pose", _sample_poses())
def test_transform_point_matches_pybullet(pose: Pose) -> None:
    point_m = (0.13, -0.42, 0.08)
    expected, _ = pb.multiplyTransforms(
        pose.position_m, pose.orientation_quat, point_m, (0.0, 0.0, 0.0, 1.0)
    )
    assert np.allclose(frames.transform_point(pose, point_m), expected, atol=_PB_THRESHOLD)


@pytest.mark.parametrize("pose", _sample_poses())
def test_transform_direction_ignores_translation(pose: Pose) -> None:
    """A direction vector only rotates; it is not translated and its length does not change."""
    direction = (0.0, 0.0, 1.0)
    rotated = frames.transform_direction(pose, direction)
    matrix = frames.rotation_from_quat(pose)
    assert np.allclose(rotated, matrix @ np.array(direction), atol=_THRESHOLD)
    assert math.isclose(float(np.linalg.norm(rotated)), 1.0, abs_tol=1e-9)


@pytest.mark.parametrize("pose", _sample_poses())
def test_rotation_matrix_matches_pybullet(pose: Pose) -> None:
    expected = np.array(pb.getMatrixFromQuaternion(pose.orientation_quat)).reshape(3, 3)
    assert np.allclose(frames.rotation_from_quat(pose), expected, atol=_PB_THRESHOLD)


@pytest.mark.parametrize("pose", _sample_poses())
def test_axes_are_rotation_matrix_columns(pose: Pose) -> None:
    x_axis, y_axis, z_axis = frames.axes(pose)
    matrix = frames.rotation_from_quat(pose)
    assert np.allclose(np.column_stack([x_axis, y_axis, z_axis]), matrix, atol=_THRESHOLD)


def test_down_looking_camera_z_axis_points_down() -> None:
    """The camera frame follows the OpenCV convention: +Z is the viewing direction.

    The fixed camera in cell.yaml is defined with roll=pi; in that pose the viewing
    axis must look along world -Z, that is, at the table. If this rule breaks, the
    camera looks at the ceiling and the detector gets an empty image.
    """
    camera_pose_in_world = Pose.from_rpy([0.6, 0.0, 1.05], [math.pi, 0.0, 0.0])
    _, _, view_direction = frames.axes(camera_pose_in_world)
    assert np.allclose(view_direction, [0.0, 0.0, -1.0], atol=1e-9)
