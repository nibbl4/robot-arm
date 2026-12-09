"""Data of the operator screen, answering PROJECT.md §2 item 7.

    "Shows on screen: number of holes found, processed, skipped and why,
     mean error, cycle time."

This module is pure: it knows no cv2, no window and does no formatting. It only
produces numbers. Keeping presentation apart is deliberate: §6 foresees FastAPI
plus a browser later; if that day comes only a new presentation is written and
this layer stays.

The most important rule: only numbers that can be obtained in a real cell too.

app/scenario.py measures the total error, the difference between where the tip
actually is and the true centre of the hole. That number comes from
sim/scene.py and does not exist in a real cell; if it were known there would be
no need to see.

The error here is something else: the difference between the commanded target
and where the tip actually arrived (TouchResult.error_m). It is the arm
component and can be measured in a real cell too, from joint feedback and
forward kinematics.

The distinction matters. Putting information needed for measurement on the
operator path produces a screen that is full in simulation and half empty in a
real cell: there `part_scene` is None (common/factory.py) and no true position
ever arrives.
"""

from __future__ import annotations

import statistics
from collections import Counter
from dataclasses import dataclass, field
from typing import Optional

from skills.cycle import RoundResult
from skills.guard import GuardSummary
from skills.results import REASON_OK


@dataclass(frozen=True)
class OperatorSummary:
    """One round as shown to the operator.

    found_holes: holes found in the image and fitted to the model. Holes in the
        model that were not found are not counted here but in `missing_holes`.
    processed: holes the arm went down to and back.
    skipped_items: model name -> reason. Reasons are the REASON_* constants in
        skills/targets.py and skills/results.py; no text is buried in code, the
        screen shows these values as they are.
    mean_error_mm / worst_error_mm: arm error (commanded ↔ reached). Not the total
        error measured against the truth; see the module docstring.
    fit_residual_mm: how well the detections fit the model (RMS). Obtainable in a
        real cell too, and the answer to "is this part this model".
    ambiguous_identity: a rival solution assigns the same detections to other
        holes. It happens with a symmetric part and means identities are
        unreliable; if the operator does not see it, the arm goes to the wrong hole
        every round and the error measure never shows it.
    """

    found_holes: int = 0
    processed: int = 0
    failed: int = 0
    skipped_items: tuple[tuple[str, str], ...] = field(default_factory=tuple)
    reasons: Counter = field(default_factory=Counter)
    missing_holes: tuple[str, ...] = field(default_factory=tuple)
    unmatched_detection_count: int = 0

    mean_error_mm: Optional[float] = None
    worst_error_mm: Optional[float] = None

    round_duration_s: float = 0.0
    time_per_hole_s: Optional[float] = None
    scan_duration_s: float = 0.0

    fit_residual_mm: Optional[float] = None
    identity_ambiguous: bool = False

    completed: bool = False
    reason: str = REASON_OK

    # Collision guard. None = the caller did not report it at all (old call
    # form); `GuardSummary(installed=False)` = reported, and there is no guard.
    # These differ, and the screen shows a warning only for the second: showing
    # something unknown as "off" would be a false alarm.
    guard: Optional[GuardSummary] = None

    # Diagnostic numbers of the frame (vision/diagnostics.py). Producing them is
    # optional for a detector, so all of them can be None.
    #
    # All four obey the module rule above: obtainable in a real cell too. Surface
    # brightness, saturation and scale are measured from what the camera sees,
    # and the filtering counters come from the detector's own gates.
    surface_brightness: Optional[float] = None
    saturation_ratio: Optional[float] = None
    scale_mm: Optional[float] = None
    # Ordered pairs, not a dictionary, so the presentation layer assumes no order.
    # Only gates above zero are carried: a "0 dropped" line is noise, not
    # information.
    hole_filtering: tuple[tuple[str, int], ...] = field(default_factory=tuple)

    def skipped_count(self) -> int:
        return len(self.skipped_items)


def summarize(
    outcome: RoundResult, guard_summary: Optional[GuardSummary] = None
) -> OperatorSummary:
    """Turns the raw result of a round into the numbers of the operator screen.

    A summary is produced even when the scan failed: an empty screen raises "has the
    system frozen", whereas no part on the table is a normal situation whose reason
    should be stated.

    `guard_summary` is a separate parameter, not a field of `RoundResult`, for two
    reasons: `RoundResult` is the raw, uninterpreted result (skills/cycle.py), while
    guard counters accumulate over the whole session and are not the raw result of
    one round. Its None default is deliberate too: all old `summarize(round)` calls
    keep working and the §3 measurement tools do not move.
    """
    if outcome.failed_scan is not None:
        scan = outcome.failed_scan
        return OperatorSummary(
            found_holes=_found(scan),
            skipped_items=_skipped_items(scan),
            reasons=Counter({scan.reason: 1}),
            missing_holes=_missing(scan),
            unmatched_detection_count=_unmatched(scan),
            scan_duration_s=scan.duration_s,
            round_duration_s=outcome.round_duration_s,
            fit_residual_mm=_residual_mm(scan),
            identity_ambiguous=_ambiguous(scan),
            completed=False,
            reason=scan.reason,
            guard=guard_summary,
            **_diagnostic_fields(scan),
        )

    record = outcome.last_record()
    if record is None:
        return OperatorSummary(
            round_duration_s=outcome.round_duration_s,
            completed=outcome.completed,
            guard=guard_summary,
        )

    scan, tour = record.scan, record.tour

    errors_mm = [
        touch_record.error_m * 1000.0 for touch_record in tour.touches if touch_record.success
    ]
    durations_s = [touch_record.duration_s for touch_record in tour.touches if touch_record.success]

    reasons: Counter = Counter(skipped[1] for skipped in _skipped_items(scan))
    for touch_record in tour.touches:
        if not touch_record.success:
            reasons[touch_record.reason] += 1

    return OperatorSummary(
        found_holes=_found(scan),
        processed=sum(1 for touch_record in tour.touches if touch_record.success),
        failed=tour.failed_count,
        skipped_items=_skipped_items(scan),
        reasons=reasons,
        missing_holes=_missing(scan),
        unmatched_detection_count=_unmatched(scan),
        mean_error_mm=_rounded(statistics.mean(errors_mm)) if errors_mm else None,
        worst_error_mm=_rounded(max(errors_mm)) if errors_mm else None,
        round_duration_s=outcome.round_duration_s,
        time_per_hole_s=(
            round(statistics.mean(durations_s), 2) if durations_s else None
        ),
        scan_duration_s=scan.duration_s,
        fit_residual_mm=_residual_mm(scan),
        identity_ambiguous=_ambiguous(scan),
        completed=outcome.completed,
        reason=outcome.reason if not outcome.completed else REASON_OK,
        guard=guard_summary,
        **_diagnostic_fields(scan),
    )


def _diagnostic_fields(scan) -> dict:
    """Turns diagnostics into summary fields; their absence is normal.

    Read with `getattr`, not `isinstance`: this module must not know the `vision/`
    layer (the layer direction in PROJECT.md §4 is skill → vision, and
    tests/test_screen.py forbids the reverse). Diagnostics arrive here as a
    passenger and their fields are read by duck typing.
    """
    diagnostics = getattr(scan, "diagnostics", None)
    if diagnostics is None:
        return {}
    scale_m = getattr(diagnostics, "scale_m", None)
    return {
        "surface_brightness": getattr(diagnostics, "surface_brightness", None),
        "saturation_ratio": getattr(diagnostics, "saturation_ratio", None),
        "scale_mm": None if scale_m is None else round(scale_m * 1000.0, 4),
        "hole_filtering": _filtering_pairs(getattr(diagnostics, "hole_filtering", None)),
    }


def _filtering_pairs(filtering) -> tuple[tuple[str, int], ...]:
    """Turns the filtering counters into (name, count) pairs.

    If holes were never searched for (no plate found), `None` comes in and the
    result is empty: "never searched" and "searched, all dropped" are different, and
    showing zero would claim the second (vision/diagnostics.py).

    The order is fixed and is the source order, not by count: these are not a
    histogram but a funnel (contours go in, pass the gates, accepted ones come out).
    Sorting by count would make the funnel unreadable.
    """
    if filtering is None:
        return ()
    pairs = []
    for name in ("contour", "out_of_area", "clipped", "no_center", "projection_error", "accepted"):
        value = getattr(filtering, name, None)
        if value:
            pairs.append((name, int(value)))
    return tuple(pairs)


# --- read from the fit ----------------------------------------------------
#
# The fit can be None when the scan failed; every access guards for that.
# The screen not crashing matters most at the moment the system finds
# nothing.


def _found(scan) -> int:
    pose_fit = scan.pose_fit
    return len(pose_fit.matches) if pose_fit is not None else 0


def _skipped_items(scan) -> tuple[tuple[str, str], ...]:
    return tuple((skipped.model_name, skipped.reason) for skipped in scan.skipped_items)


def _missing(scan) -> tuple[str, ...]:
    pose_fit = scan.pose_fit
    return tuple(pose_fit.missing_model_holes) if pose_fit is not None else ()


def _unmatched(scan) -> int:
    pose_fit = scan.pose_fit
    return len(pose_fit.unmatched_detections) if pose_fit is not None else 0


def _residual_mm(scan) -> Optional[float]:
    pose_fit = scan.pose_fit
    return _rounded(pose_fit.residual_rms_m * 1000.0) if pose_fit is not None else None


def _ambiguous(scan) -> bool:
    pose_fit = scan.pose_fit
    return bool(pose_fit.ambiguous) if pose_fit is not None else False


def _rounded(value: float) -> float:
    return round(value, 4)
