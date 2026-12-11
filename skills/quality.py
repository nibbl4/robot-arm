"""Quality verdict: the answer to "is this part good?".

The detector measures blobs and the matcher gives them hole identities. This
module compares the output of the two with the recipe and produces one verdict
for the part:

  PASS     every hole is drilled, in place, of the right diameter, with the
           expected content.
  FAIL     at least one hole has a definite defect.
  RECHECK  the image is not good enough to decide.

RECHECK is a deliberate third answer. Saying "pass" on a bad image releases a
defective part down the line; saying "fail" throws away a good one. Both are
wrong, but the first is expensive. A system that cannot be sure should say so.

The module is pure: it knows neither cv2 nor cameras and works only with `Fit`
and the recipe. Four questions are asked of each hole: is it drilled, is it in
place, is its diameter right, is its content as expected.
"""

from __future__ import annotations

import math
import statistics
from dataclasses import dataclass
from typing import Any, Optional

from common import settings
from common.part_model import HoleModel, PartModel
from vision.detector import STATE_FAULTY
from vision.matcher import Fit

VERDICT_PASS = "passed"
VERDICT_FAIL = "failed"
VERDICT_RECHECK = "recheck"

# Finding of one hole. Anything other than OK is a defect or an uncertainty.
FINDING_OK = "ok"
FINDING_NOT_DRILLED = "not_drilled"  # no hole at all in the image
FINDING_SHIFTED = "shifted"  # there is a hole but not where the recipe has it
FINDING_BAD_DIAMETER = "wrong_diameter"
FINDING_WRONG_CONTENT = "wrong_content"  # pin missing / screw hole filled
FINDING_UNCERTAIN = "uncertain"  # detected, but not reliably

_DEFECTS = (FINDING_NOT_DRILLED, FINDING_SHIFTED, FINDING_BAD_DIAMETER, FINDING_WRONG_CONTENT)

REASON_INVALID_FIT = "invalid_fit"
REASON_AMBIGUOUS_IDENTITY = "ambiguous_identity"
REASON_SATURATION = "saturation"
REASON_GLOBAL_ERROR = "global_error"
REASON_OK = "ok"


@dataclass(frozen=True)
class HoleFinding:
    """Quality result of a single model hole.

    error_mm / diameter_mm: measured values (None for missing holes). A small error
    is good; the closer diameter_mm is to the declared diameter, the better.
    """

    name: str
    kind: str
    finding: str
    error_mm: Optional[float] = None
    diameter_mm: Optional[float] = None
    description_text: str = ""


@dataclass(frozen=True)
class QualityVerdict:
    verdict: str
    findings: tuple[HoleFinding, ...]
    reason: str = REASON_OK

    def defects(self) -> tuple[HoleFinding, ...]:
        return tuple(b for b in self.findings if b.finding in _DEFECTS)

    def summary(self) -> str:
        """One line for the operator: 'FAIL: screw_1_2 not_drilled, pin_0_0 wrong_content'."""
        if self.verdict == VERDICT_PASS:
            return "PASS"
        if self.verdict == VERDICT_RECHECK:
            return f"RECHECK ({self.reason})"
        pieces = ", ".join(f"{b.name} {b.finding}" for b in self.defects())
        return f"FAIL: {pieces}"


def evaluate(
    pose_fit: Fit,
    model: PartModel,
    vision_cfg: dict[str, Any],
    saturation_ratio: Optional[float] = None,
) -> QualityVerdict:
    """Compares the fit with the recipe and gives the verdict of the part.

    saturation_ratio: from the detector's diagnostics (`Diagnostics.saturation_ratio`),
        how much of the plate is clipped to white. If given and above the
        threshold, the verdict is RECHECK: on a glaring surface an empty hole can
        look pinned (in simulation 20% of parts with a missing pin were passed).
    """
    if saturation_ratio is not None and saturation_ratio > float(
        settings.get(vision_cfg, "quality.max_saturation_ratio")
    ):
        return QualityVerdict(VERDICT_RECHECK, (), REASON_SATURATION)
    if not pose_fit.valid:
        # The part is not this model, or not visible enough. That is not a hole
        # defect, so no individual findings are produced.
        return QualityVerdict(VERDICT_RECHECK, (), REASON_INVALID_FIT)

    max_shift_m = float(settings.get(vision_cfg, "quality.max_shift_m"))
    max_diameter_ratio = float(settings.get(vision_cfg, "quality.max_diameter_error_ratio"))
    diameter_factor = float(settings.get(vision_cfg, "quality.diameter_measurement_factor"))
    absolute_diameter_ratio = float(
        settings.get(vision_cfg, "quality.max_absolute_diameter_error_ratio")
    )
    min_peer_count = int(settings.get(vision_cfg, "quality.min_diameter_peers"))
    peer_diameter_mm = _peer_diameter_mm(pose_fit, min_peer_count)
    expected_state = settings.get(vision_cfg, "quality.expected_state")
    search_m = float(settings.get(vision_cfg, "quality.missing_search_radius_m"))
    min_confidence = float(settings.get(vision_cfg, "detector.hole.min_confidence"))

    # Position is measured leaving out the hole itself: a single shifted hole
    # pulls the least squares solution towards itself and spreads a false
    # residual to its neighbours, which then makes good holes look "shifted"
    # too (in a synthetic test 1 shifted hole came out as 6 defects).
    shift_m = _leave_one_out_shift(pose_fit.matches, max_shift_m)

    findings: list[HoleFinding] = []
    for hole in model.holes:
        matched = pose_fit.hole(hole.name)
        if matched is None:
            findings.append(_missing_hole(hole, pose_fit, search_m))
            continue

        detection = matched.detection
        diameter_mm = float(detection.attributes.get("diameter_m", 0.0)) * 1000.0
        error_mm = shift_m[hole.name] * 1000.0

        if detection.state() == STATE_FAULTY or detection.confidence < min_confidence:
            findings.append(
                HoleFinding(hole.name, hole.kind, FINDING_UNCERTAIN, error_mm, diameter_mm,
                             "detection is not reliable")
            )
            continue

        expected = str(expected_state[hole.kind])
        if detection.state() != expected:
            findings.append(
                HoleFinding(hole.name, hole.kind, FINDING_WRONG_CONTENT, error_mm, diameter_mm,
                             f"expected {expected}, saw {detection.state()}")
            )
            continue

        # Diameter is checked in two ways. (1) Against the median of neighbouring
        # holes of the same diameter, so that a degradation which inflates every
        # hole equally, such as blur, does not make a good part look defective
        # (checked with a fixed factor, 5/5 good parts were rejected under blur).
        # (2) Loosely against the corrected absolute diameter: if all holes were
        # drilled wrong together, the neighbour comparison cannot see it.
        absolute_error = abs(diameter_mm / (hole.diameter_m * 1000.0 * diameter_factor) - 1.0)
        peer_key = (hole.diameter_m, detection.state())
        if peer_key in peer_diameter_mm:
            diameter_ratio = abs(diameter_mm / peer_diameter_mm[peer_key] - 1.0)
            diameter_defective = (
                diameter_ratio > max_diameter_ratio or absolute_error > absolute_diameter_ratio
            )
        else:
            # A hole on its own (for example the only pinned one in its group): there
            # is no neighbour to compare with, only the loose absolute limit. A tight
            # limit rejected a good pinned hole under blur (13.6 mm, +5.4%).
            diameter_ratio = absolute_error
            diameter_defective = diameter_ratio > absolute_diameter_ratio
        if diameter_defective:
            findings.append(
                HoleFinding(hole.name, hole.kind, FINDING_BAD_DIAMETER, error_mm, diameter_mm,
                             f"diameter error {diameter_ratio:.0%}")
            )
            continue

        if shift_m[hole.name] > max_shift_m:
            findings.append(
                HoleFinding(hole.name, hole.kind, FINDING_SHIFTED, error_mm, diameter_mm,
                             f"shift {error_mm:.2f} mm")
            )
            continue

        findings.append(HoleFinding(hole.name, hole.kind, FINDING_OK, error_mm, diameter_mm))

    return _decide_verdict(
        tuple(findings), pose_fit,
        float(settings.get(vision_cfg, "quality.global_error_ratio")),
    )


def _missing_hole(
    hole: HoleModel, pose_fit: Fit, search_m: float
) -> HoleFinding:
    """Unmatched model hole: if there is a leftover blob nearby, it is shifted.

    The matcher does not match a blob further than 3 mm, so a hole standing far off
    looks absent. An unmatched blob is searched for nearby, and if found the hole
    counts as shifted rather than not drilled.
    """
    if pose_fit.part_pose_in_world is not None:
        from skills.targets import hole_pose

        location = hole_pose(pose_fit.part_pose_in_world, hole, 0.0).position_m
        for detection in pose_fit.unmatched_detections:
            dist_value = math.hypot(
                detection.pose_in_world.position_m[0] - location[0],
                detection.pose_in_world.position_m[1] - location[1],
            )
            if dist_value <= search_m:
                return HoleFinding(
                    hole.name, hole.kind, FINDING_SHIFTED, dist_value * 1000.0, None,
                    f"{dist_value * 1000.0:.2f} mm from its recipe position",
                )
    return HoleFinding(hole.name, hole.kind, FINDING_NOT_DRILLED, None, None,
                        "no hole at the recipe position")


def _peer_diameter_mm(pose_fit: Fit, min_count: int) -> dict[tuple[float, str], float]:
    """Median measured diameter (mm) of the holes per (declared diameter, content).

    Split by content too: a filled (pinned) hole is measured as a bright blob and an
    empty one as a dark blob, and blur inflates the two differently (at blur 1.5 the
    pinned hole came out at 13.6 mm and the empty ones at about 12.9 mm). In a mixed
    group a good pinned hole looked "wrong diameter".

    Median rather than mean: one oversized hole pulls the mean but not the median.
    A group with fewer than `min_count` holes is not compared (with two holes the
    median would take a defective hole as its own reference).
    """
    groups: dict[tuple[float, str], list[float]] = {}
    for matched in pose_fit.matches:
        diameter = float(matched.detection.attributes.get("diameter_m", 0.0)) * 1000.0
        if diameter > 0.0:
            key = (matched.model.diameter_m, matched.detection.state())
            groups.setdefault(key, []).append(diameter)
    return {
        declaration: statistics.median(measured_ones)
        for declaration, measured_ones in groups.items()
        if len(measured_ones) >= min_count
    }


def _decide_verdict(
    findings: tuple[HoleFinding, ...], pose_fit: Fit, global_error_ratio: float
) -> QualityVerdict:
    # If most holes show a shift or diameter defect at once, the cause is very
    # probably the measurement rather than the part (uncalibrated lens, camera
    # moved). Instead of scrapping a part because six holes are all off, say
    # "look again". A hole that was not drilled is a real per hole defect and
    # does not count.
    # Wrong content counts here too: with 3 pixels of blur the detector read
    # every empty hole as filled (measured) and 5 screw holes came out as
    # wrong content at once. One or two wrong contents are real defects; half
    # of them at once is the measurement.
    measurement_fault = sum(
        1 for b in findings
        if b.finding in (FINDING_SHIFTED, FINDING_BAD_DIAMETER, FINDING_WRONG_CONTENT)
    )
    if findings and measurement_fault / len(findings) >= global_error_ratio:
        return QualityVerdict(VERDICT_RECHECK, findings, REASON_GLOBAL_ERROR)
    # A definite defect outweighs uncertainty: a verdict that sees one hole not
    # drilled must not turn into "look again" because another is uncertain.
    if any(b.finding in _DEFECTS for b in findings):
        return QualityVerdict(VERDICT_FAIL, findings)
    if pose_fit.ambiguous:
        return QualityVerdict(VERDICT_RECHECK, findings, REASON_AMBIGUOUS_IDENTITY)
    if any(b.finding == FINDING_UNCERTAIN for b in findings):
        return QualityVerdict(VERDICT_RECHECK, findings, FINDING_UNCERTAIN)
    return QualityVerdict(VERDICT_PASS, findings)


def _leave_one_out_shift(matches, threshold_m: float) -> dict[str, float]:
    """For each hole: distance (m) between where the pose expects it and where it is seen.

    Two stages, because one pass was not enough (in a synthetic test a single hole
    shifted by 2 mm also made 5 good neighbours look "shifted" by 0.3-0.7 mm: their
    pose included the shifted hole):
      1. Each hole is measured leaving itself out. The one exceeding the threshold
         most is declared suspect and removed from the pool.
      2. The rest are measured again against the pool without suspects, and the
         suspects against the same healthy pool. Repeat until no new suspect
         exceeds the threshold.
    At least three holes must stay in the pool; otherwise the matcher residual is
    used.
    """
    result = {e.model.name: e.residual_m for e in matches}
    suspect: set[str] = set()
    while True:
        pool_points = [e for e in matches if e.model.name not in suspect]
        if len(pool_points) < 4:  # 3 holes stay in the pool with one to be measured
            return result
        shift = {}
        for target in matches:
            pool = [e for e in pool_points if e is not target]
            shift[target.model.name] = _shift_from_pose(target, pool)
        # Look for the worst only among those not yet suspect.
        candidate = max(
            (e for e in pool_points), key=lambda e: shift[e.model.name]
        )
        result = shift
        if shift[candidate.model.name] <= threshold_m:
            return result
        suspect.add(candidate.model.name)


def _shift_from_pose(target, pool_points) -> float:
    """Distance between where `target` is expected, using the pose built from the holes in
    `pool_points`, and where it is seen.
    """
    model_xy = [e.model.center_xy_in_part_m for e in pool_points]
    seen_xy = [
        (e.detection.pose_in_world.position_m[0], e.detection.pose_in_world.position_m[1])
        for e in pool_points
    ]
    model_center = (
        sum(p[0] for p in model_xy) / len(model_xy),
        sum(p[1] for p in model_xy) / len(model_xy),
    )
    seen_center = (
        sum(p[0] for p in seen_xy) / len(seen_xy),
        sum(p[1] for p in seen_xy) / len(seen_xy),
    )
    cross_sum = point = 0.0
    for (mx, my), (gx, gy) in zip(model_xy, seen_xy):
        mx, my = mx - model_center[0], my - model_center[1]
        gx, gy = gx - seen_center[0], gy - seen_center[1]
        cross_sum += mx * gy - my * gx
        point += mx * gx + my * gy
    yaw = math.atan2(cross_sum, point)
    run, sin = math.cos(yaw), math.sin(yaw)
    mx = target.model.center_xy_in_part_m[0] - model_center[0]
    my = target.model.center_xy_in_part_m[1] - model_center[1]
    expected = (
        seen_center[0] + run * mx - sin * my,
        seen_center[1] + sin * mx + run * my,
    )
    seen = target.detection.pose_in_world.position_m
    return math.hypot(seen[0] - expected[0], seen[1] - expected[1])
