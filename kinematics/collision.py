"""Portable collision model without PyBullet (phase 10, step 2).

Why without PyBullet. The guard runs in the `skills/` layer, which does not
know which driver is connected (docs/CODING_RULES.md: sim/ and driver/
implement the same interface). The real arm has no PyBullet, and the model must
give the same answer there. So only NumPy and the arm's own geometry are used.

The model is pessimistic, on purpose
------------------------------------

Every body is a capsule (line segment plus radius) and every obstacle an
oriented box. The box section links of the arm (link_2, link_3) are wrapped by
the circumscribed radius of the section, so in the model a link is thicker than
in reality:

    link_2  section 50x40 mm -> circumscribed radius 32.0 mm (real half width 25.0)
    link_3  section 44x36 mm -> circumscribed radius 28.4 mm (real half width 22.0)

The acceptance criterion is zero false clears: the model must never call clean
a posture that PyBullet calls a collision. A pessimistic model cannot err in
that direction; the price is false alarms, and that price is measured and
reported (app/measure_collision.py --validate-model).

Capsule to box distance: sampled, but not a guess
-------------------------------------------------

The distance between a segment and a box can be solved in closed form, but the
code gets heavy. Instead the segment is sampled at points Δ apart, the closed
form point to box distance is taken for each, and Δ/2 is subtracted from the
result.

This is not an approximation but a proven lower bound: the distance function is
1-Lipschitz along the segment (moving one unit in the parameter changes the
distance by at most one unit), so the true minimum between two samples can be
at most Δ/2 below the smallest sample. Sampling can therefore never show dirty
as clean, only clean as dirty.

Structural pairs are derived from the chain
-------------------------------------------

Bodies that share an end point (neighbouring links, link_4/link_5 at the same
joint centre, the tool and bracket seated on the flange) never separate in any
posture; that is not a collision but bodies overlapping at the joint. The list
is not written by hand, it comes out of the chain, and tests/test_collision.py
verifies that this set is the same one app/measure_collision.py finds by
measuring in PyBullet.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Optional, Sequence

import numpy as np

from common import settings
from driver.base import Pose
from kinematics import analytic, frames
from kinematics.analytic import ArmGeometry


class CollisionError(Exception):
    """The model could not be built or is inconsistent."""


@dataclass(frozen=True)
class Capsule:
    """A line segment plus a radius. The bodies of the arm are carried this way.

    With `flat_end=True` the body is not a capsule but a flat ended cylinder, and
    its distance to boxes is computed by sampling the surface (the capsule formula
    adds a half sphere of the radius below the end).

    Why this exists, measured rather than designed: the tool is a flat ended
    screwdriver bit 16 mm across, and its job is to touch the surface of the plate.
    Modelled as a capsule, its rounded end hangs 8 mm below the tool tip; when the
    tip touched the plate the model said "the tool is 1 mm inside the table" (the
    plate is 6 mm thick, so the real tip is 6 mm above the table). The guard
    therefore rejected every descent. The overhang was not real, the body was
    modelled wrongly.

    The arm links do not have this problem, and the capsule is kept there on
    purpose: they approach no surface, and the capsule's excess errs on the safe
    side.
    """

    name: str
    end_a_m: np.ndarray
    end_b_m: np.ndarray
    radius_m: float
    flat_end: bool = False


@dataclass(frozen=True)
class Box:
    """An oriented box: table and plate. The rotation matrix is stored row wise."""

    name: str
    center_m: np.ndarray
    half_size_m: np.ndarray
    rotation_matrix: np.ndarray

    @classmethod
    def from_pose(cls, name: str, pose: Pose, size_m: Sequence[float]) -> "Box":
        return cls(
            name=name,
            center_m=np.asarray(pose.position_m, dtype=float),
            half_size_m=np.asarray([float(o) / 2.0 for o in size_m], dtype=float),
            rotation_matrix=frames.rotation_from_quat(pose),
        )


# --- closed form distances ------------------------------------------------


def _segment_segment_distance_m(
    p1: np.ndarray, q1: np.ndarray, p2: np.ndarray, q2: np.ndarray
) -> np.ndarray:
    """Shortest distance between two line segments. Inputs (..., 3), output (...).

    Closed form from Ericson, Real-Time Collision Detection §5.1.9. Parallel and
    degenerate (zero length) cases are handled separately: the wrist links of the
    arm can have a zero length segment.
    """
    d1 = q1 - p1
    d2 = q2 - p2
    r = p1 - p2
    a = np.sum(d1 * d1, axis=-1)
    e = np.sum(d2 * d2, axis=-1)
    f = np.sum(d2 * r, axis=-1)
    c = np.sum(d1 * r, axis=-1)
    b = np.sum(d1 * d2, axis=-1)

    tiny = 1e-18
    denominator = a * e - b * b
    s = np.where(
        denominator > tiny, (b * f - c * e) / np.where(denominator > tiny, denominator, 1.0), 0.0
    )
    s = np.clip(s, 0.0, 1.0)
    t = (b * s + f) / np.where(e > tiny, e, 1.0)
    t = np.where(e > tiny, np.clip(t, 0.0, 1.0), 0.0)
    s = (b * t - c) / np.where(a > tiny, a, 1.0)
    s = np.where(a > tiny, np.clip(s, 0.0, 1.0), 0.0)

    near1 = p1 + d1 * s[..., None]
    near2 = p2 + d2 * t[..., None]
    return np.linalg.norm(near1 - near2, axis=-1)


def _point_box_distance_m(points: np.ndarray, box: Box) -> np.ndarray:
    """Distance of points to an oriented box. Negative inside.

    The point is taken into the box's own frame. Outside: the norm of the overflow
    per axis. Inside: minus the distance to the nearest face, so the penetration
    depth is measured too and "slightly overlapping" differs from "went through".
    """
    # `einsum` rather than `@`, for a measured reason: the Accelerate BLAS of
    # macOS raises spurious floating point warnings for a matmul of this size
    # ("divide by zero", "overflow", "invalid") while the input is entirely
    # finite and the result is identical to einsum's. Instead of silencing the
    # warning its cause was removed: a warning that is not real teaches people
    # to ignore warnings, and one day the real one is missed.
    local = np.einsum("...i,ij->...j", points - box.center_m, box.rotation_matrix)
    overflow = np.abs(local) - box.half_size_m
    outside = np.linalg.norm(np.maximum(overflow, 0.0), axis=-1)
    interior = np.minimum(np.max(overflow, axis=-1), 0.0)
    return outside + interior


def _cylinder_surface_points(cylinder: Capsule, step_m: float) -> np.ndarray:
    """Points sampling the surface of a flat ended cylinder, (N, 3).

    Three sets: the two end discs (polar grid) and the side surface. The point of a
    cylinder closest to a convex box is on the cylinder's boundary, and the
    boundary is these three sets. The largest gap between samples is kept within
    `step_m`; the caller subtracts half of it as margin (1-Lipschitz argument in
    the file header).
    """
    axis = cylinder.end_b_m - cylinder.end_a_m
    length = float(np.linalg.norm(axis))
    unit = axis / length if length > 0.0 else np.array([0.0, 0.0, 1.0])
    # Two unit vectors perpendicular to the axis.
    helper = np.array([1.0, 0.0, 0.0]) if abs(unit[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    e1 = np.cross(unit, helper)
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(unit, e1)

    r = cylinder.radius_m
    angle_count = max(4, int(math.ceil(2.0 * math.pi * r / step_m)))
    angles = np.linspace(0.0, 2.0 * math.pi, angle_count, endpoint=False)
    circle_points = np.outer(np.cos(angles), e1) + np.outer(np.sin(angles), e2)

    points = [cylinder.end_a_m[None, :], cylinder.end_b_m[None, :]]
    # End discs: rings from the centre to the rim.
    for radius in np.linspace(0.0, r, max(2, int(math.ceil(r / step_m)) + 1))[1:]:
        for end in (cylinder.end_a_m, cylinder.end_b_m):
            points.append(end + circle_points * radius)
    # Side surface: rings along the axis.
    for ratio in np.linspace(0.0, 1.0, max(2, int(math.ceil(length / step_m)) + 1)):
        points.append(cylinder.end_a_m + axis * ratio + circle_points * r)
    return np.vstack(points)


def capsule_box_distance_m(capsule: Capsule, box: Box, step_m: float) -> float:
    """Clearance between a capsule and a box, a proven lower bound.

    The sampling margin (step_m / 2) is subtracted from the result; the reason is
    in the file header.
    """
    if capsule.flat_end:
        # Flat ended cylinder: the surface is sampled and the radius is not
        # subtracted (the points are already on the surface). The only margin is
        # the sampling spacing.
        points = _cylinder_surface_points(capsule, step_m)
        return float(np.min(_point_box_distance_m(points, box))) - step_m / 2.0

    length = float(np.linalg.norm(capsule.end_b_m - capsule.end_a_m))
    sample = max(2, int(math.ceil(length / step_m)) + 1)
    ratio = np.linspace(0.0, 1.0, sample)[:, None]
    points = capsule.end_a_m + (capsule.end_b_m - capsule.end_a_m) * ratio
    nearest = float(np.min(_point_box_distance_m(points, box)))
    actual_step = length / (sample - 1) if sample > 1 else 0.0
    return nearest - capsule.radius_m - actual_step / 2.0


def capsule_capsule_distance_m(left_side: Capsule, right_side: Capsule) -> float:
    """Clearance between two capsules. Closed form, no margin subtracted."""
    distance = float(
        _segment_segment_distance_m(
            left_side.end_a_m, left_side.end_b_m, right_side.end_a_m, right_side.end_b_m
        )
    )
    return distance - left_side.radius_m - right_side.radius_m


# --- arm model ------------------------------------------------------------


def _circumradius_m(section_m: Sequence[float]) -> float:
    """Radius of the circle around a box section: where the model is pessimistic."""
    return math.hypot(float(section_m[0]), float(section_m[1])) / 2.0


class ArmModel:
    """The bodies of the arm: built from settings, computed from the posture.

    The only source of the geometry is config/arm_design.yaml, from which the URDF
    is generated too (kinematics/generate_urdf.py), so the model and the
    simulation look at the same numbers. The tool is not part of the robot
    description and comes separately (config/tools/*.yaml), as in the URDF.
    """

    def __init__(
        self,
        geom: ArmGeometry,
        pedestal_radius_m: float,
        upper_arm_radius_m: float,
        forearm_radius_m: float,
        wrist_radius_m: float,
        pitch_length_m: float,
        bracket_offset_in_flange: Optional[Pose],
        bracket_radius_m: float,
        bracket_half_length_m: float,
        tool_offset_in_flange: Optional[Pose],
        tool_radius_m: float,
    ) -> None:
        self._geom = geom
        self._pedestal_r = pedestal_radius_m
        self._upper_arm_r = upper_arm_radius_m
        self._forearm_r = forearm_radius_m
        self._wrist_r = wrist_radius_m
        self._pitch_length = pitch_length_m
        self._bracket_offset = bracket_offset_in_flange
        self._bracket_r = bracket_radius_m
        self._bracket_half_length = bracket_half_length_m
        self._tool_offset = tool_offset_in_flange
        self._tool_r = tool_radius_m

    @classmethod
    def from_settings(
        cls,
        design_cfg: dict[str, Any],
        tool_cfg: Optional[dict[str, Any]] = None,
    ) -> "ArmModel":
        design = settings.get(design_cfg, "design")
        body = settings.get(design, "body")
        geom = ArmGeometry.from_settings(design_cfg)

        bracket = settings.get(design, "camera_bracket")
        bracket_size = [float(o) for o in settings.get(bracket, "body_size_m")]
        # Capsule around the box: axis along the long edge, radius equal to the
        # circumscribed radius of the section. All eight corners of the box lie
        # exactly on the surface of this capsule (no larger, no smaller).
        bracket_offset = Pose.from_rpy(
            [float(settings.get(bracket, "lateral_radius_m")), 0.0, 0.0], [0.0, 0.0, 0.0]
        )

        tool_offset = None
        tool_r = 0.0
        if tool_cfg is not None:
            collision = settings.if_present(tool_cfg, "tool.collision")
            if collision is not None:
                tool_r = float(settings.get(collision, "radius_m"))
                tool_offset = Pose.from_rpy(
                    [0.0, 0.0, float(settings.get(collision, "length_m"))], [0.0, 0.0, 0.0]
                )

        return cls(
            geom=geom,
            pedestal_radius_m=float(settings.get(body, "pedestal_radius_m")),
            upper_arm_radius_m=_circumradius_m(settings.get(body, "upper_arm_section_m")),
            forearm_radius_m=_circumradius_m(settings.get(body, "forearm_section_m")),
            wrist_radius_m=float(settings.get(body, "wrist_radius_m")),
            # Same rule as the URDF generator (the pitch housing length in generate()).
            pitch_length_m=round(min(0.025, geom.wrist_m / 3.0), 6),
            bracket_offset_in_flange=bracket_offset,
            bracket_radius_m=_circumradius_m(bracket_size[:2]),
            bracket_half_length_m=bracket_size[2] / 2.0,
            tool_offset_in_flange=tool_offset,
            tool_radius_m=tool_r,
        )

    @property
    def tool_radius_m(self) -> float:
        """Rough body radius of the tool; the guard narrows its allowance cylinder with it."""
        return self._tool_r

    def bodies(self, joint_angles_rad: Sequence[float]) -> list[Capsule]:
        """All bodies in the given posture, in the robot base frame.

        The names are exactly the link names in the URDF; validation against PyBullet
        matches pairs by name.
        """
        points = analytic.chain_points(self._geom, joint_angles_rad)
        base, shoulder, elbow, wrist, flange = (points[i] for i in range(5))
        flange_pose = analytic.forward(self._geom, joint_angles_rad)
        _, _, flange_z = frames.axes(flange_pose)

        bodies = [
            Capsule("link_1", base, shoulder, self._pedestal_r),
            Capsule("link_2", shoulder, elbow, self._upper_arm_r),
            Capsule("link_3", elbow, wrist, self._forearm_r),
            # link_4 is the short pitch housing of the wrist, link_5 the tube to the flange.
            Capsule("link_4", wrist, wrist + flange_z * self._pitch_length, self._wrist_r),
            Capsule("link_5", wrist, flange, self._wrist_r),
        ]

        if self._bracket_offset is not None:
            center = np.asarray(
                frames.compose(flange_pose, self._bracket_offset).position_m, dtype=float
            )
            bodies.append(
                Capsule(
                    "camera_bracket",
                    center - flange_z * self._bracket_half_length,
                    center + flange_z * self._bracket_half_length,
                    self._bracket_r,
                )
            )
        if self._tool_offset is not None:
            end = np.asarray(
                frames.compose(flange_pose, self._tool_offset).position_m, dtype=float
            )
            # The tool has a flat end (flat_end=True); see the measurement in the
            # Capsule description. In capsule to capsule comparisons it still behaves
            # like a capsule; the excess is on the safe side there and those pairs are
            # not tight.
            bodies.append(Capsule("tool", flange, end, self._tool_r, flat_end=True))
        return bodies

    def structural_pairs(self, joint_angles_rad: Sequence[float]) -> set[str]:
        """Pairs that share an end point, and so never separate in any posture.

        Not written by hand: the ends of the bodies are compared. link_4 and link_5
        start at the same joint centre, and the tool and bracket sit on the flange; the
        rule finds all of these by itself (a neighbour index could not, as the
        measurement in PROJECT.md §3 showed).
        """
        bodies = self.bodies(joint_angles_rad)
        structural: set[str] = set()
        for order, left_side in enumerate(bodies):
            for right_side in bodies[order + 1:]:
                ends = (
                    np.allclose(left_side.end_a_m, right_side.end_a_m),
                    np.allclose(left_side.end_a_m, right_side.end_b_m),
                    np.allclose(left_side.end_b_m, right_side.end_a_m),
                    np.allclose(left_side.end_b_m, right_side.end_b_m),
                )
                if any(ends):
                    structural.add(pair_name(left_side.name, right_side.name))
        return structural


def pair_name(left_side: str, right_side: str) -> str:
    """Pair name, in the same form app/measure_collision.py reports."""
    return f"{left_side} <-> {right_side}"


# --- clearance computation ------------------------------------------------


def clearances(
    model: ArmModel,
    joint_angles_rad: Sequence[float],
    obstacles: Sequence[Box],
    step_m: float,
    structural: Optional[set[str]] = None,
) -> dict[str, float]:
    """Clearance of every pair in the given posture. Negative means overlapping.

    Structural pairs (sharing an end point) are skipped; if not given they are
    computed from the posture. Body to body is closed form, body to obstacle is the
    sampled lower bound (file header).
    """
    bodies = model.bodies(joint_angles_rad)
    to_skip = structural if structural is not None else model.structural_pairs(joint_angles_rad)

    result: dict[str, float] = {}
    for order, left_side in enumerate(bodies):
        for right_side in bodies[order + 1:]:
            name = pair_name(left_side.name, right_side.name)
            if name in to_skip:
                continue
            result[name] = capsule_capsule_distance_m(left_side, right_side)
        for obstacle in obstacles:
            name = pair_name(left_side.name, obstacle.name)
            if name in to_skip:
                continue
            result[name] = capsule_box_distance_m(left_side, obstacle, step_m)
    return result


def tightest(
    model: ArmModel,
    configurations: Sequence[Sequence[float]],
    obstacles: Sequence[Box],
    step_m: float,
    structural: Optional[set[str]] = None,
) -> tuple[str, float]:
    """The tightest pair along a path and its clearance.

    This is what the guard asks: "if I follow this path, what do I come closest
    to".
    """
    tightest_name, tightest_m = "", math.inf
    for angles in configurations:
        for name, clearance in clearances(model, angles, obstacles, step_m, structural).items():
            if clearance < tightest_m:
                tightest_name, tightest_m = name, clearance
    return tightest_name, tightest_m


def bolted_pairs(
    model: ArmModel,
    start_joint_angles_rad: Sequence[float],
    mount_box: Box,
    step_m: float,
) -> set[str]:
    """Bodies touching the furniture the robot is bolted to; not counted as contact.

    Same rule as in the driver (`_filter_bolted_contacts` in
    sim/pybullet_driver.py): which links to filter is not written by hand, those
    touching the mounting box in the start posture are found by scanning. If the
    same rule gave two different lists in two places, the guard would invent a
    "collision" the driver does not see.

    The physical reason: at a bolted joint there is no surface that rubs, hits or
    separates. Modelling it as contact is not extra realism but wrong modelling,
    and its price was measured (PROJECT.md §3, phase 10 step 1c).
    """
    bolted: set[str] = set()
    for body in model.bodies(start_joint_angles_rad):
        if capsule_box_distance_m(body, mount_box, step_m) < 0.0:
            bolted.add(pair_name(body.name, mount_box.name))
    return bolted
