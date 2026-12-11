"""Taught part recipe: produces a model from measured detections.

It is the reverse direction of the matcher and lives in the same layer:

    matcher  → model + detections → identity  ("this blob is screw_1_0")
    teaching → detections         → model     ("this part has 6 holes, here")

The reason this module exists is PROJECT.md §2 item 8: the operator can introduce a
new plate type within 10 minutes. Until now introducing a new part meant editing
config/parts/*.yaml by hand, with hole positions coming from a grid generator; on
a real plate the holes need not be on a grid, and the operator does not have
those numbers.

Guiding principle: measured versus declared.

    measured   hole positions. The camera sees where a hole is.
    declared   plate size, hole diameter, hole kind. The camera cannot say
               these: plate size is a precondition of detection (the detector
               derives its area filter from it), and a pin hole and a screw hole
               are optically identical. The operator measures with a caliper and
               declares from product knowledge.

Where the distinction blurs, the system starts making things up: it gives a
number to something it cannot measure, the number goes into the recipe, and six
months later nobody knows where it came from.

The module is pure: it knows no arm, camera or simulator and consumes only a list
of detections. The tool itself is app/teach.py. Thanks to the split the teaching
logic can be tested without rendering, in under a second.
"""

from __future__ import annotations

import math
import statistics
from dataclasses import dataclass
from typing import Any, Optional, Sequence

from driver.base import Pose
from kinematics import frames
from vision.detector import KIND_HOLE, KIND_PART, Detection

# Why teaching failed: shown as it is on the operator screen.
REASON_OK = "ok"
REASON_NO_PLATE = "no_plate"
REASON_NO_HOLES = "no_holes"
REASON_YAW_OUT_OF_RANGE = "yaw_out_of_range"
REASON_TOO_FEW_ROUNDS = "too_few_rounds"
REASON_SPREAD_TOO_LARGE = "spread_too_large"


@dataclass
class _Cluster:
    """Measurements thought to show the same hole, and the anchor of the cluster."""

    anchor: tuple[float, float]
    members: list[tuple[float, float, float]]


@dataclass(frozen=True)
class MeasuredHole:
    """Measurement of one hole from the teaching rounds.

    center_xy_in_part_m: mean over the rounds. Reading from one frame is noisy
        (measured: raw detection 0.078 mm mean / 0.297 mm worst); averaging lowers
        it by √n.
    spread_m: RMS distance of the rounds from the mean. It does not go into the
        recipe; it answers the operator's question "is this teaching reliable". A
        large spread usually means vibration, bad lighting or a sliding part, and
        averaging hides it; unreported, nobody notices.
    measured_diameter_m: diameter derived from the detection area. It does not go
        into the recipe, where the operator's caliper value is written. It is a cross
        check: if the two disagree, the wrong part is on the table or the scale is
        wrong.
    name: matching identity, of the form `hole_0`, `hole_1`, ... It does not carry
        the kind, unlike the `screw_0_0` / `pin_0_0` pattern of hand written recipes.
        The reason: a name is an identity, while the kind is information declared
        later that can change. If the name carried the kind, marking a hole as a pin
        would change its name and break the identity; also the flag that declares the
        kind (--kind <name>=<kind>) uses that name.
    """

    name: str
    center_xy_in_part_m: tuple[float, float]
    sightings: int
    spread_m: float
    worst_error_m: float
    measured_diameter_m: float


@dataclass(frozen=True)
class TeachingResult:
    """Result of a teaching run.

    Pattern of the skill layer (skills/results.py): no exception is raised, a reason
    is returned. Teaching failing is an ordinary event: the plate was put down
    askew or the light is bad; the operator fixes it and repeats.
    """

    valid: bool
    reason: str
    holes: tuple[MeasuredHole, ...] = ()
    round_count: int = 0
    rejected_clusters: int = 0
    max_spread_m: float = 0.0


def to_plate_frame(
    detections: Sequence[Detection],
) -> Optional[tuple[Pose, tuple[tuple[float, float, float], ...]]]:
    """Brings the holes of a frame into the plate frame.

    Hole positions arrive in the world frame and change with where the part is on the
    table. What goes into the recipe is the position fixed to the part: the number
    that stays the same wherever the part is put. The transform uses the pose of the
    plate detection.

    Returns None if no plate is found: without an anchor, hole positions mean
    nothing.

    The z of the anchor pose is not used; the holes are already on the top surface
    and the recipe is two dimensional (x, y). The third dimension is derived from the
    plate thickness, not measured.
    """
    plates = [detection for detection in detections if detection.kind == KIND_PART]
    if not plates:
        return None
    plate_pose_in_world = plates[0].pose_in_world

    points: list[tuple[float, float, float]] = []
    for detection in detections:
        if detection.kind != KIND_HOLE:
            continue
        local = frames.express_in_frame(detection.pose_in_world, plate_pose_in_world)
        points.append(
            (
                local.position_m[0],
                local.position_m[1],
                float(detection.attributes.get("diameter_m", 0.0)),
            )
        )
    return plate_pose_in_world, tuple(points)


def yaw_accepted(plate_pose_in_world: Pose, yaw_range_rad: Optional[Sequence[float]]) -> bool:
    """Whether the plate orientation is in the declared range.

    During teaching this check is required and does a different job from the one in
    the matcher. A rectangular plate maps onto itself under 180°; the detector reduces
    yaw to half a turn (vision/plate_detector.py). If the plate lies reversed at
    teaching time, the measured hole list is self consistent but rotated 180°
    relative to the truth of the part, and that causes no error anywhere; identities
    are simply assigned reversed on every run.

    If the range is null (feed direction unknown) no check is made; in that case the
    matcher will report the ambiguity anyway.
    """
    if yaw_range_rad is None:
        return True
    _, _, yaw = _rpy(plate_pose_in_world)
    return float(yaw_range_rad[0]) <= yaw <= float(yaw_range_rad[1])


def is_symmetric(
    holes: Sequence[MeasuredHole], tolerance_m: float
) -> bool:
    """Whether the hole pattern maps onto itself under a 180° rotation.

    Why it is asked: if it does, nothing in the image says which end of the part
    points forward. The matcher does not make it up and reports it as ambiguous
    (`_yaw_allowed` in vision/matcher.py), but the operator only sees that report
    while the arm is running. Asking at teaching time is free, and so is the fix:
    write the feed direction and it is done.

    Without the question a symmetric part would be taught without a prior, the arm
    could go to the 180° rotated pattern on any round, and the error measure would
    never show it: every hole lands on a hole, just the wrong one.

    The tolerance must equal the matcher's `max_residual_m` (3 mm): that is the
    distance counted there as "the same hole", and with a tighter symmetry test we
    would not call symmetric a part that the matcher finds ambiguous.

    A pattern with one hole or none does not count as symmetric: orientation cannot
    be solved there anyway, and teaching rejects it at the `min_holes` threshold.

    A two hole pattern is always symmetric, which is a mathematical fact and not a
    flaw: two points always map onto each other about their midpoint. Since
    `matcher.min_detections` is 2, a two hole part taught without a prior always
    raises the warning, which is correct, because orientation cannot be solved from
    two holes.
    """
    if len(holes) < 2:
        return False

    for reflection in reflected_points(holes):
        nearest = min(
            math.dist(other.center_xy_in_part_m, reflection) for other in holes
        )
        if nearest > tolerance_m:
            return False
    return True


def reflected_points(
    holes: Sequence[MeasuredHole],
) -> tuple[tuple[float, float], ...]:
    """The pattern rotated 180° about its centroid.

    `is_symmetric` decides on exactly these points, and the teaching interface uses
    them when drawing the symmetry warning (phase 18 PR 5). That is the only reason
    it is public: computed separately, the warning could say "symmetric" while the
    drawing showed two sets that do not overlap, and the operator would not know
    which to believe.

    The order is the same as the input: the i-th reflection corresponds to the i-th
    hole.
    """
    if not holes:
        return ()

    center_x = sum(hole.center_xy_in_part_m[0] for hole in holes) / len(holes)
    center_y = sum(hole.center_xy_in_part_m[1] for hole in holes) / len(holes)
    return tuple(
        (
            2.0 * center_x - hole.center_xy_in_part_m[0],
            2.0 * center_y - hole.center_xy_in_part_m[1],
        )
        for hole in holes
    )


def merge(
    rounds: Sequence[Sequence[tuple[float, float, float]]],
    max_residual_m: float,
    min_sighting_ratio: float,
) -> TeachingResult:
    """Clusters the hole measurements of the rounds into a single recipe list.

    Matching across rounds is by nearest neighbour with threshold `max_residual_m`,
    the same number the matcher uses (3 mm). Being smaller than the hole radius
    (6 mm), it is comfortable with noise and closed to the neighbouring hole.

    Limit: this is single pass clustering, and if the spread exceeds half the
    threshold the result depends on the order of measurements; if two measurements
    are further apart than the threshold, no ordering can put them in one hole. That
    is not a flaw but the mathematical limit of the method. So
    `teaching.thresholds.max_spread_mm` in config/vision.yaml is kept below half of
    `matcher.max_residual_m`. The measured spread is 0.084 mm, so that region is
    never entered (margin ~18x).

    Clusters below `min_sighting_ratio` are discarded, because a reflection or shadow
    appearing in a single frame also forms a cluster. A real hole shows in every
    round; something seen once is not a hole. Without this filter a ghost hole enters
    the taught recipe and the arm goes down into nothing.

    Holes are ordered row by row in the plate frame (y first, then x). The order has
    to be deterministic: the name is the matching identity, and teaching the same
    plate twice must give the same names.

    Raw (y, x) sorting does not achieve this, as measured: the y values of six holes
    in one row are not equal because of noise (-0.040024 / -0.039998 / -0.039968 m),
    so the comparison ends at the first field and x never comes into play; the order
    reflects the order of the noise, not the layout of the holes. y is therefore
    rounded into bands of width `max_residual_m`: two holes closer than that count as
    the same hole anyway, so a row separation narrower than the band can never be
    meaningful.
    """
    if not rounds:
        return TeachingResult(False, REASON_TOO_FEW_ROUNDS)

    clusters: list[_Cluster] = []
    for round_points in rounds:
        for point in round_points:
            target = _nearest_cluster(clusters, point, max_residual_m)
            if target is None:
                clusters.append(_Cluster(anchor=(point[0], point[1]), members=[point]))
            else:
                target.members.append(point)

    min_sightings = max(1, math.ceil(len(rounds) * min_sighting_ratio))
    survivors = [cluster for cluster in clusters if len(cluster.members) >= min_sightings]
    rejected = len(clusters) - len(survivors)

    if not survivors:
        return TeachingResult(
            False, REASON_NO_HOLES, round_count=len(rounds), rejected_clusters=rejected
        )

    def _sort_key(cluster: "_Cluster"):
        x, y = _center(cluster.members)
        return (round(y / max_residual_m), x)

    survivors.sort(key=_sort_key)

    holes: list[MeasuredHole] = []
    max_spread = 0.0
    for idx, cluster in enumerate(survivors):
        center = _center(cluster.members)
        errors = [math.dist(center, (point[0], point[1])) for point in cluster.members]
        spread = math.sqrt(sum(deviation**2 for deviation in errors) / len(errors))
        max_spread = max(max_spread, spread)
        holes.append(
            MeasuredHole(
                name=f"hole_{idx}",
                center_xy_in_part_m=center,
                sightings=len(cluster.members),
                spread_m=spread,
                worst_error_m=max(errors),
                measured_diameter_m=statistics.mean(point[2] for point in cluster.members),
            )
        )

    return TeachingResult(
        valid=True,
        reason=REASON_OK,
        holes=tuple(holes),
        round_count=len(rounds),
        rejected_clusters=rejected,
        max_spread_m=max_spread,
    )


def to_recipe(
    name: str,
    result: TeachingResult,
    declaration: dict[str, Any],
    kinds: dict[str, Any],
) -> dict[str, Any]:
    """Converts the measurement result into the config/parts/*.yaml format.

    Holes are listed explicitly in `extra_holes` and `grid` is null: on a real plate
    holes need not be on a grid. This format goes through the existing pipeline
    unchanged: common/part_model.py returns an empty list when there is no grid, and
    the matcher does not look at row or column information at all.

    The produced recipe has no `simulation` section: teaching measures a real part
    and produces no scene decoration. To run this recipe in simulation, the section
    is added by hand, and the fact that it has to be added is itself proof that the
    part.* / simulation.* split works.
    """
    return {
        "part": {
            "name": name,
            "body": {"size_m": list(declaration["size_m"])},
            "holes": {
                "diameter_m": declaration["diameter_m"],
                "depth_m": declaration["depth_m"],
                "filled_protrusion_m": declaration["filled_protrusion_m"],
                # No grid: the positions were measured, not derived.
                "grid": None,
                "default_kind": declaration["default_kind"],
                "kinds": kinds,
                "special_kinds": [],
                "extra_holes": [
                    {
                        "name": hole.name,
                        "center_in_part_m": [
                            round(hole.center_xy_in_part_m[0], 6),
                            round(hole.center_xy_in_part_m[1], 6),
                        ],
                        "kind": declaration["kind_assignments"].get(
                            hole.name, declaration["default_kind"]
                        ),
                    }
                    for hole in result.holes
                ],
            },
            "orientation_prior": {
                "yaw_range_rad": (
                    list(declaration["yaw_range_rad"])
                    if declaration["yaw_range_rad"] is not None
                    else None
                )
            },
        }
    }


# --- small helpers --------------------------------------------------------


def _nearest_cluster(
    clusters: list["_Cluster"],
    point: tuple[float, float, float],
    max_residual_m: float,
) -> Optional["_Cluster"]:
    """Cluster the point joins; the threshold is applied against the cluster anchor.

    The anchor is the first point of the cluster and is fixed. Measuring against a
    moving mean is tempting (the centre converges to the truth), but it shifts the
    acceptance radius as members join: the same three measurements arriving in
    another order cluster differently. Measured: in the sequence 0.070 / 0.072 /
    0.068 the first two merge and move the centre to 0.071, the third falls exactly
    on the threshold, stays out through float rounding, and one hole splits into
    three clusters.

    The anchor is a noisy first measurement, but that does not matter in practice:
    real spread was measured at the order of 0.08 mm and the threshold is 3 mm, a 37x
    margin. What matters is that the behaviour is order independent and explainable.
    """
    best, best_distance = None, max_residual_m
    for cluster in clusters:
        dist_value = math.dist(cluster.anchor, (point[0], point[1]))
        if dist_value <= best_distance:
            best, best_distance = cluster, dist_value
    return best


def _center(cluster: Sequence[tuple[float, float, float]]) -> tuple[float, float]:
    return (
        statistics.mean(point[0] for point in cluster),
        statistics.mean(point[1] for point in cluster),
    )


def _rpy(pose: Pose) -> tuple[float, float, float]:
    """Roll-pitch-yaw from a quaternion. Only yaw is used."""
    x, y, z, w = pose.orientation_quat
    return (
        math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y)),
        math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x)))),
        math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)),
    )
