"""The layer that fits the measurement to the part model: where holes get identities.

The detector says "there is a dark blob here"; the model says "this part has
these holes". This is the bridge: it says which blob is which hole, and therefore
where the part is.

Without it, a line cannot say which hole gets the screw: the n blobs the detector
returns are nameless. Screwing order, pin holes to skip, missing hole warnings
all need identity.

The detector interface does not change for this module (PROJECT.md §12). The
matcher consumes the detector's output; the detector does not know the matcher.

The transform solved for is 2D and rigid: x, y, yaw. Scale is not left free,
because it is known (1.0), and if freed the solver grows or shrinks the part to
lower the residual artificially: a 1% scale error over a 144 mm half diagonal
hides 1.44 mm of position error. For us a scale away from 1.0 is an error signal
(wrong part, wrong surface height); freeing it would destroy the signal.
"""

from __future__ import annotations

import itertools
import logging
import math
from dataclasses import dataclass
from typing import Any, Optional, Sequence

from common import log, settings
from common.part_model import HoleModel, PartModel
from driver.base import Pose
from vision.detector import KIND_HOLE, Detection

_logger = logging.getLogger(__name__)

# Why a fit is invalid: reasons shown to the operator.
REASON_OK = "ok"
REASON_TOO_FEW_DETECTIONS = "too_few_detections"
REASON_NO_HYPOTHESIS = "no_hypothesis"
REASON_RESIDUAL_TOO_LARGE = "residual_too_large"
REASON_TOO_FEW_INLIERS = "too_few_inliers"


@dataclass(frozen=True)
class MatchedHole:
    """Match of a model hole with the detection that shows it."""

    model: HoleModel
    detection: Detection
    residual_m: float


@dataclass(frozen=True)
class Fit:
    """The model fitted to the image.

    part_pose_in_world: pose solved by least squares from n holes. Because it comes
        from all matched holes, not one hole or the contour, random error drops by
        ~sqrt(n).
    missing_model_holes: in the model, not in the image. The hole may not be drilled
        or may be blocked; a line without a model can never get this information.
    unmatched_detections: in the image, not in the model. Reflection, burr, foreign
        object.
    ambiguous: there is another, almost equally good solution assigning the same
        detections to other holes. It happens with a symmetric part and means the
        identity is unreliable.
    valid: if False, this part is not this model and the line should stop.
    """

    part_pose_in_world: Optional[Pose]
    matches: tuple[MatchedHole, ...]
    missing_model_holes: tuple[str, ...]
    unmatched_detections: tuple[Detection, ...]
    residual_rms_m: float
    ambiguous: bool
    valid: bool
    reason: str

    def hole(self, model_name: str) -> Optional[MatchedHole]:
        for matched in self.matches:
            if matched.model.name == model_name:
                return matched
        return None


def fit_pose(
    detections: Sequence[Detection],
    model: PartModel,
    vision_cfg: dict[str, Any],
) -> Fit:
    """Fits the hole detections to the model and assigns identities.

    Method: inlier voting with full enumeration. Every (detection pair, model pair)
    gives a transform hypothesis; hypotheses compete on vote count (matches within
    the threshold); the final solution is computed by least squares from the inliers
    of the winner.

    The RMS residual is not used as the score. RMS listens to all points equally: a
    single false blob (reflection, burr) pulls the solution towards itself and spoils
    the angle. Vote count is closed to this effect: an outlier cannot vote, it only
    stays among those that do not. This is the core idea of RANSAC, applied here with
    full enumeration instead of random sampling, because the number of holes is small
    (7 points -> 21 pairs): when all hypotheses can be counted anyway, random
    sampling has no advantage over a guaranteed search, and we gain determinism, the
    same image giving the same result on every run.
    """
    cfg = settings.get(vision_cfg, "matcher")
    max_residual_m = float(settings.get(cfg, "max_residual_m"))
    min_detections = int(settings.get(cfg, "min_detections"))
    min_inlier_ratio = float(settings.get(cfg, "min_inlier_ratio"))
    distance_margin_factor = float(settings.get(cfg, "hypothesis_distance_factor"))

    hole_detections = [t for t in detections if t.kind == KIND_HOLE]
    model_holes = model.holes

    if len(hole_detections) < min_detections or len(model_holes) < 2:
        return _invalid(REASON_TOO_FEW_DETECTIONS, hole_detections, model)

    detection_xy = [
        (t.pose_in_world.position_m[0], t.pose_in_world.position_m[1]) for t in hole_detections
    ]
    model_xy = [d.center_xy_in_part_m for d in model_holes]

    # Hypothesis prefilter: the distance between two points does not change under
    # rotation. Pairs whose distances disagree are not tried at all, which lowers
    # the number of hypotheses.
    distance_margin = max_residual_m * distance_margin_factor

    best: Optional[_Candidate] = None
    best_distinct: Optional[_Candidate] = None

    for quantity in _hypotheses(detection_xy, model_xy, distance_margin, model.yaw_range_rad):
        candidate = _evaluate_candidate(quantity, detection_xy, model_xy, max_residual_m)
        if candidate is None:
            continue
        if best is None or candidate.is_better(best):
            # If the previous best makes a different assignment from the new best, it
            # is kept as an ambiguity candidate.
            if best is not None and best.assignment != candidate.assignment:
                if best_distinct is None or best.is_better(best_distinct):
                    best_distinct = best
            best = candidate
        elif candidate.assignment != best.assignment:
            if best_distinct is None or candidate.is_better(best_distinct):
                best_distinct = candidate

    if best is None:
        return _invalid(REASON_NO_HYPOTHESIS, hole_detections, model)

    return _build_result(
        best=best,
        best_distinct=best_distinct,
        detections=hole_detections,
        detection_xy=detection_xy,
        model=model,
        model_xy=model_xy,
        max_residual_m=max_residual_m,
        min_inlier_ratio=min_inlier_ratio,
        ambiguity_ratio=float(settings.get(cfg, "ambiguity_ratio")),
    )


# --- internal structures --------------------------------------------------


@dataclass(frozen=True)
class _Candidate:
    """A transform hypothesis and its vote.

    assignment: (detection index -> model index) matches, as an ordered tuple.
        Ambiguity is judged from this set: two solutions are real rivals if they
        assign the same detections to different holes. Hundreds of hypotheses giving
        the same assignment (different point pairs leading to one solution) are not
        rivals of each other; counting them as such would make every fit
        "ambiguous".
    """

    yaw_rad: float
    translation_m: tuple[float, float]
    assignment: tuple[tuple[int, int], ...]
    residual_rms_m: float

    def is_better(self, other: "_Candidate") -> bool:
        """Vote count first, residual on a tie. The residual never decides alone."""
        if len(self.assignment) != len(other.assignment):
            return len(self.assignment) > len(other.assignment)
        return self.residual_rms_m < other.residual_rms_m


def _hypotheses(
    detection_xy: list[tuple[float, float]],
    model_xy: list[tuple[float, float]],
    distance_margin: float,
    yaw_range: Optional[tuple[float, float]],
):
    """Produces (yaw, translation) hypotheses.

    Two points fully determine a rigid transform: yaw comes from the direction
    difference of the edge, translation from the centroids.
    """
    for i, j in itertools.combinations(range(len(detection_xy)), 2):
        t_first, t_last = detection_xy[i], detection_xy[j]
        t_distance = math.dist(t_first, t_last)

        for a, b in itertools.combinations(range(len(model_xy)), 2):
            m_first, m_last = model_xy[a], model_xy[b]
            if abs(math.dist(m_first, m_last) - t_distance) > distance_margin:
                continue

            # Two orientations: (i->a, j->b) and (i->b, j->a).
            for model_first, model_last in ((m_first, m_last), (m_last, m_first)):
                yaw = math.atan2(t_last[1] - t_first[1], t_last[0] - t_first[0]) - math.atan2(
                    model_last[1] - model_first[1], model_last[0] - model_first[0]
                )
                yaw = (yaw + math.pi) % (2.0 * math.pi) - math.pi
                if not _yaw_allowed(yaw, yaw_range):
                    continue
                yield yaw, _translation(yaw, (m_first, m_last), (t_first, t_last))


def _yaw_allowed(yaw: float, interval: Optional[tuple[float, float]]) -> bool:
    """Orientation prior, the step that breaks the 180° symmetry ambiguity.

    Both the hole grid and the rectangular outline of this plate map onto themselves
    under a 180° rotation; nothing in the image distinguishes them. If the part is
    physically symmetric the camera sees it symmetrically, and there is no solution
    from the image. The solution comes from knowledge: the feed direction on the
    conveyor is known.

    If the range is None nothing is filtered; the ambiguity is reported, not made up.
    """
    if interval is None:
        return True
    lower, upper = interval
    center = (lower + upper) / 2.0
    half_width = (upper - lower) / 2.0
    difference = (yaw - center + math.pi) % (2.0 * math.pi) - math.pi
    return abs(difference) <= half_width


def _translation(
    yaw: float,
    model_pairs: tuple[tuple[float, float], tuple[float, float]],
    detection_pairs: tuple[tuple[float, float], tuple[float, float]],
) -> tuple[float, float]:
    cosine, sinus = math.cos(yaw), math.sin(yaw)
    model_center = _center(model_pairs)
    detection_center = _center(detection_pairs)
    return (
        detection_center[0] - (cosine * model_center[0] - sinus * model_center[1]),
        detection_center[1] - (sinus * model_center[0] + cosine * model_center[1]),
    )


def _center(points) -> tuple[float, float]:
    return (
        sum(point[0] for point in points) / len(points),
        sum(point[1] for point in points) / len(points),
    )


def _apply(yaw: float, translation: tuple[float, float], point: tuple[float, float]):
    cosine, sinus = math.cos(yaw), math.sin(yaw)
    return (
        cosine * point[0] - sinus * point[1] + translation[0],
        sinus * point[0] + cosine * point[1] + translation[1],
    )


def _evaluate_candidate(
    hypothesis: tuple[float, tuple[float, float]],
    detection_xy: list[tuple[float, float]],
    model_xy: list[tuple[float, float]],
    max_residual_m: float,
) -> Optional[_Candidate]:
    yaw, translation = hypothesis
    assignment = _one_to_one_match(yaw, translation, detection_xy, model_xy, max_residual_m)
    if len(assignment) < 2:
        return None

    squared = 0.0
    for detection_index, model_index in assignment:
        moved = _apply(yaw, translation, model_xy[model_index])
        squared += (
            (moved[0] - detection_xy[detection_index][0]) ** 2
            + (moved[1] - detection_xy[detection_index][1]) ** 2
        )
    return _Candidate(
        yaw_rad=yaw,
        translation_m=translation,
        assignment=assignment,
        residual_rms_m=math.sqrt(squared / len(assignment)),
    )


def _one_to_one_match(
    yaw: float,
    translation: tuple[float, float],
    detection_xy: list[tuple[float, float]],
    model_xy: list[tuple[float, float]],
    max_residual_m: float,
) -> tuple[tuple[int, int], ...]:
    """Builds one to one matches within the threshold: the inliers.

    One to one is required: if two blobs map to the same hole, the hole count looks
    right but the identities are wrong. The closest pair is taken first.
    """
    candidates = []
    for detection_index, detection_point in enumerate(detection_xy):
        for model_index, model_point in enumerate(model_xy):
            dist_value = math.dist(_apply(yaw, translation, model_point), detection_point)
            if dist_value <= max_residual_m:
                candidates.append((dist_value, detection_index, model_index))

    candidates.sort()
    used_detections: set[int] = set()
    used_model: set[int] = set()
    assignment: list[tuple[int, int]] = []
    for _, detection_index, model_index in candidates:
        if detection_index in used_detections or model_index in used_model:
            continue
        used_detections.add(detection_index)
        used_model.add(model_index)
        assignment.append((detection_index, model_index))
    return tuple(sorted(assignment))


def _least_squares(
    assignment: tuple[tuple[int, int], ...],
    detection_xy: list[tuple[float, float]],
    model_xy: list[tuple[float, float]],
) -> tuple[float, tuple[float, float]]:
    """Closed form solution of the rigid 2D transform (x, y, yaw; scale fixed at 1.0).

    The centroids are brought together and the remaining rotation comes from a single
    atan2. Called with inliers only.
    """
    detection_points = [detection_xy[i] for i, _ in assignment]
    model_points = [model_xy[j] for _, j in assignment]
    detection_center = _center(detection_points)
    model_center = _center(model_points)

    cross_sum = 0.0
    dot_sum = 0.0
    for model_point, detection_point in zip(model_points, detection_points):
        model_x = model_point[0] - model_center[0]
        model_y = model_point[1] - model_center[1]
        detection_x = detection_point[0] - detection_center[0]
        detection_y = detection_point[1] - detection_center[1]
        cross_sum += model_x * detection_y - model_y * detection_x
        dot_sum += model_x * detection_x + model_y * detection_y

    yaw = math.atan2(cross_sum, dot_sum)
    cosine, sinus = math.cos(yaw), math.sin(yaw)
    return yaw, (
        detection_center[0] - (cosine * model_center[0] - sinus * model_center[1]),
        detection_center[1] - (sinus * model_center[0] + cosine * model_center[1]),
    )


def _build_result(
    best: _Candidate,
    best_distinct: Optional[_Candidate],
    detections: list[Detection],
    detection_xy: list[tuple[float, float]],
    model: PartModel,
    model_xy: list[tuple[float, float]],
    max_residual_m: float,
    min_inlier_ratio: float,
    ambiguity_ratio: float,
) -> Fit:
    """Refines the winning hypothesis by least squares and builds the report."""
    # The hypothesis from two points is a rough start; the final solution comes
    # from all inliers. Random error drops by ~sqrt(n) here.
    yaw, translation = _least_squares(best.assignment, detection_xy, model_xy)
    assignment = _one_to_one_match(yaw, translation, detection_xy, model_xy, max_residual_m)
    if len(assignment) >= 2:
        # The refined solution may have caught more holes; solve once more.
        yaw, translation = _least_squares(assignment, detection_xy, model_xy)
    else:
        assignment = best.assignment

    matches = []
    squared = 0.0
    for detection_index, model_index in assignment:
        moved = _apply(yaw, translation, model_xy[model_index])
        residual = math.dist(moved, detection_xy[detection_index])
        squared += residual * residual
        matches.append(
            MatchedHole(
                model=model.holes[model_index],
                detection=detections[detection_index],
                residual_m=residual,
            )
        )
    residual_rms = math.sqrt(squared / len(assignment)) if assignment else float("inf")

    matched_detection_indices = {i for i, _ in assignment}
    matched_model_indices = {j for _, j in assignment}

    # Ambiguity: if there is another almost equally good solution assigning the same
    # detections to other holes, identity is unreliable. This is exactly what happens
    # with a symmetric part and no orientation prior.
    ambiguous = bool(
        best_distinct is not None
        and len(best.assignment) > 0
        and len(best_distinct.assignment) >= ambiguity_ratio * len(best.assignment)
    )

    inlier_ratio = len(assignment) / len(model.holes)
    if residual_rms > max_residual_m:
        valid, reason = False, REASON_RESIDUAL_TOO_LARGE
    elif inlier_ratio < min_inlier_ratio:
        valid, reason = False, REASON_TOO_FEW_INLIERS
    else:
        valid, reason = True, REASON_OK

    if not valid or ambiguous:
        log.warning(
            _logger,
            "fit_suspect",
            part=model.name,
            reason=reason,
            ambiguous=ambiguous,
            inlier=len(assignment),
            model_hole=len(model.holes),
            residual_mm=round(residual_rms * 1000.0, 4),
        )

    return Fit(
        part_pose_in_world=_part_pose(yaw, translation, detections, model),
        matches=tuple(matches),
        missing_model_holes=tuple(
            hole.name
            for idx, hole in enumerate(model.holes)
            if idx not in matched_model_indices
        ),
        unmatched_detections=tuple(
            detection
            for idx, detection in enumerate(detections)
            if idx not in matched_detection_indices
        ),
        residual_rms_m=residual_rms,
        ambiguous=ambiguous,
        valid=valid,
        reason=reason,
    )


def _part_pose(
    yaw: float,
    translation: tuple[float, float],
    detections: list[Detection],
    model: PartModel,
) -> Pose:
    """World pose of the part centre.

    x-y come from the solution. z is not a measured quantity: the hole mouths are on
    the top surface of the plate and the part centre is half a thickness below.
    Without this subtraction the pose comes out systematically high by half a
    thickness, and compared with the true pose exactly that much "error" is measured:
    what would be measured is not the detector's error but a comparison of two
    different points.
    """
    top_surface_z = sum(t.pose_in_world.position_m[2] for t in detections) / len(detections)
    center_z = top_surface_z - model.body_size_m[2] / 2.0
    return Pose.from_rpy([translation[0], translation[1], center_z], [0.0, 0.0, yaw])


def _invalid(reason: str, detections: list[Detection], model: PartModel) -> Fit:
    log.warning(
        _logger,
        "fit_failed",
        part=model.name,
        reason=reason,
        detection=len(detections),
    )
    return Fit(
        part_pose_in_world=None,
        matches=(),
        missing_model_holes=tuple(hole.name for hole in model.holes),
        unmatched_detections=tuple(detections),
        residual_rms_m=float("inf"),
        ambiguous=False,
        valid=False,
        reason=reason,
    )
