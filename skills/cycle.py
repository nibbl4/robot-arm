"""Running one cycle: executes the steps of the recipe in order.

This module does not measure and does not know about screens. It only executes
the recipe and reports what happened in a result object. The reason is that it
has two separate consumers:

    app/scenario.py → adds the true hole positions to the result and measures
                      the error (possible only in simulation, the primary
                      criterion of §3)
    app/panel.py    → turns the same result into the operator screen
                      (has to work in a real cell too)

Had the cycle been written separately in both, a change in one that was
forgotten in the other would silently split screen from measurement: the
operator would see one thing and the report would say another.

A recipe has no loops or conditions (PROJECT.md §4). "tour_targets" is a skill and
the loop is inside it. The loop here is over the steps of the recipe, not over
repetitions; the caller decides the number of rounds.
"""

from __future__ import annotations

import logging
from dataclasses import dataclass, field
from typing import Any, Optional

from common import log, settings
from driver.base import DriverError
from skills import scan as scan_skill
from skills.cell import Cell
from skills.errors import CLASS_FATAL, ErrorClasses
from skills.results import (
    REASON_OK,
    REASON_OPERATOR_STOPPED,
    ScanResult,
    TourResult,
)
from skills.tour import tour_targets

_logger = logging.getLogger(__name__)

_SKILL_SCAN = "scan_part"
_SKILL_TOUR = "tour_targets"


@dataclass(frozen=True)
class TourRecord:
    """One tour and the scan that feeds it.

    The two travel together because every descent in a tour belongs to a target
    that scan produced: the commanded pose of the target is in the scan result and
    where the tip actually arrived is in the tour result. The error is the
    difference of the two and cannot be computed from a tour separated from its
    pair.
    """

    scan: ScanResult
    tour: TourResult


@dataclass(frozen=True)
class RoundResult:
    """Raw result of one round, not interpreted.

    completed: whether all steps ran. When the scan produces no target the round
        stops partway and this is False; whether to count that as a fault or as
        normal is the caller's decision.
    failed_scan: the scan that cut the round short. Being set does not by itself
        mean "fault"; there may be no part on the table.
    reason: why, if the round did not complete. It has to be separate from the
        scan reason: the operator can also stop at the end of a round, long after
        the scan succeeded. At that point `scan.reason` says "ok" and cannot say
        why the round was left unfinished.
    """

    completed: bool
    round_duration_s: float
    tours: tuple[TourRecord, ...] = field(default_factory=tuple)
    failed_scan: Optional[ScanResult] = None
    reason: str = REASON_OK

    # Whether the round was cut by a fatal error (§4: "stop and lock"). The
    # classification is in the recipe, so the decision is made here and carried
    # as a flag: having the caller (app/panel.py) reread the recipe and derive
    # the classification a second time would be a copy that could diverge.
    fatal: bool = False

    def last_record(self) -> Optional[TourRecord]:
        """The last scan and tour pair, which is what the operator screen shows."""
        return self.tours[-1] if self.tours else None


def run_one_round(cell: Cell, scenario_cfg: dict[str, Any]) -> RoundResult:
    """Runs the steps of the recipe in order.

    If a scan produces no target the round ends there: there is nothing to visit,
    and the arm does not return to the start posture either. It is already at the
    scan pose and the next round will go there itself.
    """
    round_start_s = cell.arm.get_state().timestamp_s
    error_behaviour = str(settings.get(scenario_cfg, "scenario.on_error"))
    classes = ErrorClasses.from_settings(scenario_cfg)

    scan_result: Optional[ScanResult] = None
    tours: list[TourRecord] = []

    for step in settings.get(scenario_cfg, "scenario.steps"):
        skill_name = str(settings.get(step, "skill"))

        if skill_name == _SKILL_SCAN:
            scan_result = scan_skill.scan_part(cell, step)
            # The part position goes to the guard from here: the pose found by the
            # fit, not the true pose the scene knows. It is reported even if the scan
            # failed (None is passed): guarding with a stale part pose is worse than
            # not guarding it, since the obstacle may no longer be there.
            pose_fit = getattr(scan_result, "pose_fit", None)
            cell.report_part(
                getattr(pose_fit, "part_pose_in_world", None) if pose_fit else None
            )
            if not scan_result.success:
                return RoundResult(
                    completed=False,
                    round_duration_s=_elapsed_s(cell, round_start_s),
                    tours=tuple(tours),
                    failed_scan=scan_result,
                    reason=scan_result.reason,
                )

        elif skill_name == _SKILL_TOUR:
            if scan_result is None:
                raise DriverError(
                    f"the recipe has no {_SKILL_SCAN!r} before {_SKILL_TOUR!r}"
                )
            tour_result = tour_targets(
                cell,
                scan_result.targets,
                settings.get(step, "at_each_target"),
                error_behaviour,
                classes,
            )
            tours.append(
                TourRecord(scan=scan_result, tour=tour_result)
            )
            if tour_result.reason == REASON_OPERATOR_STOPPED:
                # The round ends here and there is no return to the start posture:
                # returning is a motion, and the operator asked the arm to stop.
                return RoundResult(
                    completed=False,
                    round_duration_s=_elapsed_s(cell, round_start_s),
                    tours=tuple(tours),
                    reason=REASON_OPERATOR_STOPPED,
                )

            # Fatal class, §4: "stop and lock". Until 2026-09-21 this check did not
            # exist and the document and the code had diverged: on a fatal reason
            # `skills/tour.py` only broke out of the target loop, while the round went
            # on below with `return_to_start_after_round`, moved the arm and returned
            # `completed=True`. The panel then took it as ready and entered the next
            # round, so the system kept running after communication with the driver was
            # lost.
            #
            # No return is made, because returning is a motion and a fatal error means
            # exactly "send this arm no more commands".
            if classes.category(tour_result.reason) == CLASS_FATAL:
                # Which hole it broke on comes from the last touch: `TourResult` carries
                # the reason but not the hole.
                last_touch = (
                    tour_result.touches[-1]
                    if tour_result.touches
                    else None
                )
                log.error(
                    _logger,
                    "round_interrupted_by_fatal_error",
                    reason=tour_result.reason,
                    hole=last_touch.model_name if last_touch else "-",
                    failed=tour_result.failed_count,
                )
                return RoundResult(
                    completed=False,
                    round_duration_s=_elapsed_s(cell, round_start_s),
                    tours=tuple(tours),
                    reason=tour_result.reason,
                    fatal=True,
                )

        else:
            raise DriverError(f"unknown skill in the recipe: {skill_name!r}")

    return_reason = REASON_OK
    if bool(settings.if_present(scenario_cfg, "scenario.return_to_start_after_round", True)):
        return_reason = scan_skill.return_to_start(cell)

    return RoundResult(
        # If the return to start was stopped, the round does not count as completed:
        # the arm is somewhere unknown and the next round cannot assume it will get
        # there itself. A driver error did not fail the round before and still does
        # not; there the arm at least received the command.
        completed=return_reason != REASON_OPERATOR_STOPPED,
        reason=return_reason,
        round_duration_s=_elapsed_s(cell, round_start_s),
        tours=tuple(tours),
    )


def _elapsed_s(cell: Cell, start_s: float) -> float:
    """Time elapsed on the driver's own time base, not wall clock time.

    The simulation can run unpaced; measuring with the wall clock would measure the
    speed of the machine, not the duration of the cycle.
    """
    return cell.arm.get_state().timestamp_s - start_s
