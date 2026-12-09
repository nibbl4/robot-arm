"""Solution of the hand-eye equation AX = XB (Tsai-Lenz).

The unknown X is the pose of the camera in the tip frame. It cannot be measured
directly: nobody can find the optical centre of the lens with a caliper. It can
be solved indirectly: if the camera watches a fixed target while the arm moves
by known amounts, the inconsistency between the two motion chains gives X.

Why we wrote it ourselves: OpenCV 5.0 removed `cv2.calibrateHandEye` from the
Python bindings (the CALIB_HAND_EYE_* constants remain but the function does
not). The options were to downgrade a pinned dependency or to write the
algorithm; the second was chosen because the correct answer is known in
simulation and the implementation can be tested exactly with synthetic data
(PROJECT.md §14).

Method, Tsai & Lenz (1989): rotation first, then translation. Translation
cannot be solved before rotation, since its equation takes the rotation as
input.

Its limit: the solution relies on variety in the rotation of the arm. If all
frames are taken from the same orientation, the equation has no unique solution
and the result settles on noise. So the caller has to vary the tilt of the
poses.
"""

from __future__ import annotations

import math
from typing import Sequence

import numpy as np

from driver.base import DriverError, Pose
from kinematics import frames


class HandEyeError(DriverError):
    """The hand-eye equation could not be solved: too little data or rotation variety."""


# If the rotation between a pair of poses is below this angle, its
# contribution to the equation is only noise and spoils the solution. Known
# behaviour of Tsai-Lenz: nearly parallel rotation axes make the coefficient
# matrix singular.
_MIN_ROTATION_RAD = math.radians(5.0)

# Upper bound: near a 180 degree rotation the Rodrigues representation
# becomes singular (the antisymmetric part goes to zero). Such pairs are
# dropped without raising an error: a sweep with many poses has plenty of
# good pairs, and failing the whole calibration over one extreme pair would
# be wrong.
_MAX_ROTATION_RAD = math.radians(175.0)


def solve(
    bracket_poses_in_base: Sequence[Pose],
    board_poses_in_camera: Sequence[Pose],
) -> Pose:
    """Solves the pose of the camera in the tip frame.

    bracket_poses_in_base: pose of the tip in the robot base for each frame (from the arm)
    board_poses_in_camera: pose of the board in the camera for each frame (from solvePnP)

    Both must be in the same order and of the same length; the i-th pose and the
    i-th board pose must belong to the same frame. If they get mixed up the result
    is silently meaningless, so the length is checked here.
    """
    if len(bracket_poses_in_base) != len(board_poses_in_camera):
        raise HandEyeError(
            f"pose counts differ: {len(bracket_poses_in_base)} bracket, "
            f"{len(board_poses_in_camera)} board"
        )
    if len(bracket_poses_in_base) < 3:
        raise HandEyeError(f"at least 3 poses are needed, got {len(bracket_poses_in_base)}")

    bracket = [_matrix(pose) for pose in bracket_poses_in_base]
    board = [_matrix(pose) for pose in board_poses_in_camera]

    # Motion pairs: A is the bracket motion, B the camera motion.
    # The target is fixed in the base, so  bracket_i X board_i = bracket_j X board_j,
    # that is (bracket_j^-1 bracket_i) X = X (board_j board_i^-1).
    motions: list[tuple[np.ndarray, np.ndarray]] = []
    for i in range(len(bracket)):
        for j in range(i + 1, len(bracket)):
            A = np.linalg.inv(bracket[j]) @ bracket[i]
            B = board[j] @ np.linalg.inv(board[i])
            angle = _rotation_angle(A[:3, :3])
            if not (_MIN_ROTATION_RAD <= angle <= _MAX_ROTATION_RAD):
                continue
            motions.append((A, B))

    if len(motions) < 2:
        raise HandEyeError(
            "not enough rotation variety: the poses are too similar"
        )

    rotation_matrix = _solve_rotation(motions)
    translation = _solve_translation(motions, rotation_matrix)
    return frames.from_matrix(rotation_matrix, translation)


# --- rotation ------------------------------------------------------------


def _solve_rotation(motions: Sequence[tuple[np.ndarray, np.ndarray]]) -> np.ndarray:
    """The rotation step of Tsai-Lenz.

    For each motion pair the rotations are turned into "modified Rodrigues" vectors
    (P = 2 sin(theta/2) * axis) and the linear equation

        skew(P_A + P_B) P' = P_B - P_A

    is set up. All pairs are stacked and solved by least squares. One pair is not
    enough (three unknowns, and the three equations of a pair have rank 2), so at
    least two independent pairs are required.
    """
    coefficients: list[np.ndarray] = []
    rhs: list[np.ndarray] = []
    for A, B in motions:
        pa = _rodrigues_vector(A[:3, :3])
        pb = _rodrigues_vector(B[:3, :3])
        coefficients.append(_skew(pa + pb))
        rhs.append(pb - pa)

    solution, *_ = np.linalg.lstsq(np.vstack(coefficients), np.hstack(rhs), rcond=None)

    # Undo the scaling: P' -> P -> R
    scale = 2.0 * solution / math.sqrt(1.0 + float(np.dot(solution, solution)))
    frame = float(np.dot(scale, scale))
    if frame > 4.0:
        raise HandEyeError("the rotation solution is invalid; the data are inconsistent")

    return (
        (1.0 - frame / 2.0) * np.eye(3)
        + 0.5 * (np.outer(scale, scale) + math.sqrt(4.0 - frame) * _skew(scale))
    )


def _solve_translation(
    motions: Sequence[tuple[np.ndarray, np.ndarray]], rotation_matrix: np.ndarray
) -> np.ndarray:
    """Once the rotation is known, translation is linear: (R_A - I) t = R_X t_B - t_A."""
    coefficients: list[np.ndarray] = []
    rhs: list[np.ndarray] = []
    for A, B in motions:
        coefficients.append(A[:3, :3] - np.eye(3))
        rhs.append(rotation_matrix @ B[:3, 3] - A[:3, 3])

    solution, *_ = np.linalg.lstsq(np.vstack(coefficients), np.hstack(rhs), rcond=None)
    return solution


# --- small helpers -------------------------------------------------------


def _matrix(pose: Pose) -> np.ndarray:
    """4x4 homogeneous transform matrix of a pose."""
    matrix = np.eye(4)
    matrix[:3, :3] = frames.rotation_from_quat(pose)
    matrix[:3, 3] = np.asarray(pose.position_m, dtype=np.float64)
    return matrix


def _rotation_angle(rotation_matrix: np.ndarray) -> float:
    """Angle of a rotation matrix. The trace is clipped against numerical overflow."""
    trace_value = float(np.trace(rotation_matrix))
    return math.acos(max(-1.0, min(1.0, (trace_value - 1.0) / 2.0)))


def _rodrigues_vector(rotation_matrix: np.ndarray) -> np.ndarray:
    """P = 2 sin(theta/2) * axis, the representation Tsai-Lenz uses.

    The axis comes from the antisymmetric part of the rotation matrix. As the angle
    approaches pi this part goes to zero; such pairs are removed in solve() by
    _MAX_ROTATION_RAD and never reach here.
    """
    angle = _rotation_angle(rotation_matrix)
    if angle < 1e-12:
        return np.zeros(3)

    axis = np.array(
        [
            rotation_matrix[2, 1] - rotation_matrix[1, 2],
            rotation_matrix[0, 2] - rotation_matrix[2, 0],
            rotation_matrix[1, 0] - rotation_matrix[0, 1],
        ]
    ) / (2.0 * math.sin(angle))
    return 2.0 * math.sin(angle / 2.0) * axis


def _skew(vector: np.ndarray) -> np.ndarray:
    """Cross product matrix of a vector."""
    x, y, z = vector
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
