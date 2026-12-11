"""Closed form kinematics of our own arm, forward and inverse.

Why there is no numerical solver. PyBullet's `calculateInverseKinematics` is a
damped least squares solver that works on a 6 dimensional target. On a 5 joint
arm, when the target carries a general orientation the residual does not go to
zero; the solver says "close enough" and the driver's acceptance check rejects
it. The 47.5% unsolved rate measured in PROJECT.md §3 (on targets known to have a
solution) shows that this class of failure appears even with 7 axes.

A closed form removes it structurally: either a solution exists and is found,
or the target really is unreachable. There is no third case where "the solver
gave up".

It is also required for the real arm: `driver/` cannot depend on PyBullet.

Kinematic layout
----------------

    J1  z axis,    base rotation         q1
    J2  y axis,    shoulder              q2   (zero = upper arm straight up)
    J3  y axis,    elbow                 q3   (zero = forearm in line with upper arm)
    J4  y axis,    wrist pitch           q4   (zero = in line)
    J5  tool axis, wrist roll            q5
    tool0  fixed joint, flange face

Link distances: pedestal (base→J2), upper arm (J2→J3), forearm (J3→J4), wrist
(J4→tool0).

The fixed Rz(pi) at the flange
------------------------------

The `flange_joint` frame has a fixed Rz(pi), and it is not arbitrary. Without
it, the case "tool yaw aligned with the reach direction of the arm" (every
descent target in skills/motion.py) gives q5 = -pi, the end of the joint range.
With it, q5 = 0, the middle of the range. Same physical posture, twice the
usable joint range.

The structural limit of 5 axes
------------------------------

The tool axis is always inside the arm plane (the vertical plane set by J1).
For targets pointing straight down this never binds: a vertical vector lies in
every vertical plane. An orientation that leaves the arm plane has no solution,
and that is not a fault but what this arm is; the 6th axis is added for exactly
that (PROJECT.md §8 step 2 notes).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Sequence

import numpy as np

from common import settings
from driver.base import DriverError, Pose
from kinematics import frames

AXIS_COUNT = 5

# For a branch to count as valid, its forward kinematics must be this close
# to the target. This is not the acceptance threshold, which lives in the
# driver and in config/robot.yaml. It only checks that the closed form is
# consistent with itself, a few times above the noise floor of double
# precision arithmetic.
# Measured, not chosen (20000 rounds x 4 branches):
#   true residual of valid branches : 2.05e-13 m · 2.00e-15 rad
#   residual of out of plane target : 2.00e-01 m
# There are 12 orders of magnitude between them. The threshold sits in that
# gap but not near the noise: when a target pose comes from a settings file,
# numbers like pi may be truncated (3.14159265 is 3.6e-9 rad from the real
# value), and the truncation counts. With the threshold at 1e-9, valid scan
# poses were silently rejected.
_CONSISTENCY_M = 1e-6
_CONSISTENCY_RAD = 1e-6


class GeometryError(DriverError):
    """The arm geometry is undefined or inconsistent."""


@dataclass(frozen=True)
class ArmGeometry:
    """Link lengths of the arm, in metres.

    The only source is config/arm_design.yaml; the URDF is generated from it too,
    so no number lives in two places (PROJECT.md §4).
    """

    pedestal_m: float
    upper_arm_m: float
    forearm_m: float
    wrist_m: float

    @classmethod
    def from_settings(cls, design_cfg: dict[str, Any]) -> "ArmGeometry":
        link = settings.get(design_cfg, "arm.links")
        return cls(
            pedestal_m=float(settings.get(link, "pedestal_m")),
            upper_arm_m=float(settings.get(link, "upper_arm_m")),
            forearm_m=float(settings.get(link, "forearm_m")),
            wrist_m=float(settings.get(link, "wrist_m")),
        )

    @property
    def reach_m(self) -> float:
        """Maximum distance from the shoulder to tool0, with the arm fully extended."""
        return self.upper_arm_m + self.forearm_m + self.wrist_m

    def __post_init__(self) -> None:
        if min(self.upper_arm_m, self.forearm_m, self.wrist_m) <= 0.0:
            raise GeometryError("link lengths must be positive")


def _rz(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _ry(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


# Fixed rotation at the flange. See the module description above.
_FLANGE_ROTATION = _rz(math.pi)


def forward(geom: ArmGeometry, joint_angles_rad: Sequence[float]) -> Pose:
    """Pose of tool0 in the robot base frame. Does not move the arm.

    The tool offset is not applied: this is the flange pose, not the tool tip. The
    driver converts to the tip (set_tip_offset in driver/base.py).
    """
    if len(joint_angles_rad) != AXIS_COUNT:
        raise GeometryError(
            f"expected {AXIS_COUNT} joints, got {len(joint_angles_rad)}"
        )
    q1, q2, q3, q4, q5 = (float(a) for a in joint_angles_rad)
    t4 = q2 + q3 + q4
    position = chain_points(geom, joint_angles_rad)[-1]
    rotation_matrix = _rz(q1) @ _ry(t4) @ _rz(q5) @ _FLANGE_ROTATION
    return frames.from_matrix(rotation_matrix, position)


def chain_points(
    geom: ArmGeometry, joint_angles_rad: Sequence[float]
) -> np.ndarray:
    """Joint points of the chain in the robot base frame, a (5, 3) array.

        [0] base     (j1 axis, surface)
        [1] shoulder (j2 axis)
        [2] elbow    (j3 axis)
        [3] wrist    (j4 axis)
        [4] flange   (tool0 face)

    Why it is separate: the collision model (kinematics/collision.py) carries the
    links as line segments between these points. `forward()` returned only the last
    point and the intermediate ones existed nowhere; had the model written its own
    chain, the same geometry would live in two places and diverge sooner or later.

    `forward()` uses this function too. The order of the additions is kept on
    purpose, so the result is bit for bit the same as before
    (tests/test_kinematics.py checks forward kinematics against PyBullet at
    2.7e-8 m).
    """
    if len(joint_angles_rad) != AXIS_COUNT:
        raise GeometryError(
            f"expected {AXIS_COUNT} joints, got {len(joint_angles_rad)}"
        )
    q1, q2, q3, q4, _ = (float(a) for a in joint_angles_rad)
    t2, t3, t4 = q2, q2 + q3, q2 + q3 + q4

    # Inside the arm plane: r horizontal, z vertical. Sums accumulate left to right.
    r_elbow = geom.upper_arm_m * math.sin(t2)
    r_wrist = r_elbow + geom.forearm_m * math.sin(t3)
    r_flange = r_wrist + geom.wrist_m * math.sin(t4)
    z_elbow = geom.pedestal_m + geom.upper_arm_m * math.cos(t2)
    z_wrist = z_elbow + geom.forearm_m * math.cos(t3)
    z_flange = z_wrist + geom.wrist_m * math.cos(t4)

    in_plane = np.array(
        [
            [0.0, 0.0, 0.0],
            [0.0, 0.0, geom.pedestal_m],
            [r_elbow, 0.0, z_elbow],
            [r_wrist, 0.0, z_wrist],
            [r_flange, 0.0, z_flange],
        ]
    )
    return in_plane @ _rz(q1).T


def inverse(
    geom: ArmGeometry,
    target_pose_in_robot_base: Pose,
    limits_rad: Sequence[tuple[float, float]] | None = None,
    seed_angles_rad: Sequence[float] | None = None,
) -> list[tuple[float, ...]]:
    """Returns every joint solution for a target tool0 pose.

    The list is sorted by closeness to the seed (to the zero posture without one).
    An empty list means the target is unreachable; there is no "solver gave up"
    case.

    With limits_rad, branches outside the limits are dropped. Returned angles of
    revolute joints are brought into the limits by trying their 2*pi equivalents.

    The structural limit of 5 axes shows here: if the tool axis leaves the arm
    plane, no branch passes the consistency check and the list is empty.
    """
    target_rotation = frames.rotation_from_quat(target_pose_in_robot_base)
    px, py, pz = target_pose_in_robot_base.position_m
    tool_axis = target_rotation[:, 2]          # +z of tool0: the approach direction

    candidates: list[tuple[float, ...]] = []
    for q1 in _q1_candidates(px, py, tool_axis):
        plane = _rz(-q1)
        p_in_plane = plane @ np.array([px, py, pz])
        a_in_plane = plane @ tool_axis
        # Angle of the tool axis from vertical. t4 = q2+q3+q4.
        t4 = math.atan2(a_in_plane[0], a_in_plane[2])
        # Wrist point: back from tool0 along the tool axis.
        wr = p_in_plane[0] - geom.wrist_m * math.sin(t4)
        wz = p_in_plane[2] - geom.pedestal_m - geom.wrist_m * math.cos(t4)

        for q2, q3 in _two_link(geom.upper_arm_m, geom.forearm_m, wr, wz):
            q4 = t4 - q2 - q3
            # q5: the remaining rotation.
            # R = Rz(q1) Ry(t4) Rz(q5) F  ->  Rz(q5) = Ry(-t4) Rz(-q1) R F^T
            remaining = _ry(-t4) @ plane @ target_rotation @ _FLANGE_ROTATION.T
            q5 = math.atan2(remaining[1, 0], remaining[0, 0])
            candidates.append((q1, q2, q3, q4, q5))

    solutions: list[tuple[float, ...]] = []
    for candidate in candidates:
        wrapped = _wrap_into_limits(candidate, limits_rad, seed_angles_rad)
        if wrapped is None:
            continue
        if not _consistent(geom, wrapped, target_pose_in_robot_base):
            continue
        if any(_same_configuration(wrapped, exists) for exists in solutions):
            continue
        solutions.append(wrapped)

    seed = tuple(seed_angles_rad) if seed_angles_rad is not None else (0.0,) * AXIS_COUNT
    solutions.sort(key=lambda c: sum((a - t) ** 2 for a, t in zip(c, seed)))
    return solutions


def _q1_candidates(px: float, py: float, tool_axis: np.ndarray) -> list[float]:
    """Candidates for the base rotation.

    There are two independent sources, and which one decides depends on the target:

      - Orientation: if the tool axis has a horizontal component, the arm plane has
        to line up with it.
      - Position: if the tool axis is vertical (all our descent and scan targets),
        orientation does not determine q1; the azimuth of the tool tip does.

    Both are tried, and no choice is made between them. An earlier version asked
    "is the horizontal component larger than 1e-9" and picked one, which caused a
    measured failure: `3.14159265` in a settings file is 3.6e-9 rad away from the
    real pi, so a tool pointing straight down counted as tilted, the arm plane
    locked onto a random azimuth indicated by noise, and valid scan poses appeared
    unsolvable. A physical quantity does not get a threshold at the level of
    floating point noise; the consistency check already decides which candidate is
    right.
    """
    candidates: list[float] = []
    if math.hypot(float(tool_axis[0]), float(tool_axis[1])) > 0.0:
        candidates.append(math.atan2(float(tool_axis[1]), float(tool_axis[0])))
    if math.hypot(px, py) > 0.0:
        candidates.append(math.atan2(py, px))
    if not candidates:
        # The target is right above the J1 axis with the tool vertical: shoulder
        # singularity. q1 really is free; zero is chosen. The solution is correct,
        # only not unique.
        candidates.append(0.0)
    return [angle + extra for angle in candidates for extra in (0.0, math.pi)]


def _two_link(a2: float, a3: float, r: float, z: float) -> list[tuple[float, float]]:
    """Two link inverse kinematics in the plane: elbow up and elbow down branches.

    Angles are measured from vertical: q2 = 0 means the upper arm points up.
    """
    distance_sq = r * r + z * z
    distance = math.sqrt(distance_sq)
    if distance > a2 + a3 or distance < abs(a2 - a3):
        return []                                    # unreachable, truly
    if distance < 1e-12:
        return []                                    # wrist at the shoulder: undefined

    cos_elbow = (distance_sq - a2 * a2 - a3 * a3) / (2.0 * a2 * a3)
    cos_shoulder = (distance_sq + a2 * a2 - a3 * a3) / (2.0 * a2 * distance)
    elbow = math.acos(max(-1.0, min(1.0, cos_elbow)))
    shoulder = math.acos(max(-1.0, min(1.0, cos_shoulder)))

    direction = math.atan2(r, z)                           # angle of the wrist point from vertical
    return [(direction - shoulder, elbow), (direction + shoulder, -elbow)]


def _wrap_into_limits(
    candidate: Sequence[float],
    limits_rad: Sequence[tuple[float, float]] | None,
    seed_angles_rad: Sequence[float] | None,
) -> tuple[float, ...] | None:
    """Brings angles into the limits; returns None if that is not possible.

    Adding 2*pi to a revolute joint gives the same physical posture. Among the
    equivalents the one closest to the seed is chosen; otherwise the wrist turns
    360 degrees to reach the same posture and the arm swings about (deliberately
    the same rule as the method of the same name in sim/pybullet_driver.py).
    """
    seed = seed_angles_rad if seed_angles_rad is not None else (0.0,) * len(candidate)

    if limits_rad is None:
        # The choice among 2*pi equivalents is made even without limits. The
        # reason is a measured failure: with the tool pointing straight down, the
        # horizontal component of the tool axis wobbles around ±1e-17 and atan2
        # jumps between +pi and -pi, so q4 jumps by 2*pi as well. It is the same
        # physical posture, but it inflates the measured joint range from 172 to
        # 439 degrees. The canonical form is the equivalent closest to the seed.
        return tuple(
            min((angle + k * 2.0 * math.pi for k in (-1, 0, 1)), key=lambda e: abs(e - target))
            for angle, target in zip(candidate, seed)
        )

    result: list[float] = []
    for angle, (lower, upper), target in zip(candidate, limits_rad, seed):
        equivalents = [angle + k * 2.0 * math.pi for k in (-1, 0, 1)]
        inside = [e for e in equivalents if lower <= e <= upper]
        if not inside:
            return None                              # this branch is in fact unreachable
        result.append(min(inside, key=lambda e: abs(e - target)))
    return tuple(result)


def _consistent(geom: ArmGeometry, angles: Sequence[float], target: Pose) -> bool:
    """Whether the forward kinematics of a branch hits the target.

    This is the closed form's own consistency check. A branch that fails it is the
    wrong branch (for example the tool axis has left the arm plane).
    """
    found = forward(geom, angles)
    return (
        found.position_distance_m(target) <= _CONSISTENCY_M
        and found.angle_distance_rad(target) <= _CONSISTENCY_RAD
    )


def _same_configuration(left_side: Sequence[float], right_side: Sequence[float]) -> bool:
    return all(abs(a - b) < 1e-9 for a, b in zip(left_side, right_side))
