"""Drawing of the operator screen: PROJECT.md §2 item 7.

    The screen shows: number of holes found, processed, skipped and why, mean
    error, cycle time.

On the left the frame the camera saw with the detections drawn on it, on the right
the numbers.

This file is not a script but a module (phase 11). It used to have its own `main()`
and run the cycle itself; once the operator's single door became `app/panel.py`,
drawing and flow were separated. The gain of the split is not for the panel but for
testability: every function here is pure, takes a result object and returns an
array; it opens no window and commands no arm.

The error on the screen is the difference between the commanded target and where
the tip actually arrived (arm component), and on the real arm it is obtained from
joint feedback too. The total error computed from the true hole positions is not
here and cannot be: that number comes from sim/scene.py and has no counterpart in a
real cell (app/scenario.py measures it, not the screen).

Why the file is not named `operator.py`: when a script is run directly its own
folder goes to the front of `sys.path`; `app/operator.py` would then shadow the
standard library module `operator` and the interpreter would crash while loading
`argparse` (the `re` → `enum` → `operator` chain). The file is no longer a script
but kept its name: `app/panel.py` imports it and the panel is a script. The section
name in the settings file stayed `operator`, since there is no such clash there and
it is the language of PROJECT.md §2.
"""


from __future__ import annotations

import sys
from pathlib import Path
from typing import Any, Optional

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from skills import cycle  # noqa: E402
from skills import summary as summary_module  # noqa: E402
from skills.targets import REASON_NOT_FOUND, hole_pose  # noqa: E402
from vision import drawing  # noqa: E402
from vision.detector import STATE_EMPTY  # noqa: E402

# --- screen ---------------------------------------------------------------


def draw_screen(
    outcome: cycle.RoundResult,
    summary: summary_module.OperatorSummary,
    model: Any,
    intrinsics_of: Any,
    operator_cfg: dict,
    round_number: int,
    round_count: int,
    extra_lines: Optional[list[tuple[str, str]]] = None,
):
    """Image + panel. Returns None if there is no frame (the scan never reached its pose).

    `extra_lines` go at the top of the panel and in practice carry the state machine
    (app/panel.py). Being at the very top is deliberate: the §4 requirement to show
    the state machine is not met unless it is where the operator's eye goes first.
    """
    scan = scan_to_show(outcome)
    view = draw_frame(scan, model, intrinsics_of, operator_cfg)
    if view is None:
        return None

    lines = list(extra_lines or [])
    if lines:
        lines.append(("", ""))
    lines += panel_lines(summary, scan, round_number, round_count)
    # The panel grows with the number of lines and hides none. If it were fixed to
    # the image height, overflowing lines would be dropped and the first to go
    # would be the warnings (they are at the end of the list). side_by_side pads
    # the shorter canvas at the bottom.
    panel = drawing.draw_panel(
        max(view.shape[0], drawing.needed_height(lines, operator_cfg, model.name)),
        lines, operator_cfg, title_text=model.name,
    )
    return drawing.side_by_side(view, panel)


def scan_to_show(outcome: cycle.RoundResult) -> Any:
    """The scan to show the operator: the one that broke the round, else the last successful one.

    One line but a decision, and it stands apart because it has a second consumer
    (`ui/cell_process.py`): while the cycle runs in a separate process the frame is
    drawn there, since the window is not in that process. Written separately in two
    places, the frame the window shows and the one the child draws could silently
    diverge.
    """
    last = outcome.last_record()
    return outcome.failed_scan or (last.scan if last is not None else None)


def draw_frame(
    scan: Any, model: Any, intrinsics_of: Any, operator_cfg: dict
):
    """Draws the detections onto the scan frame. Returns None if there is no frame.

    Having no frame is an ordinary case: when the arm never reached the scan pose
    (driver error, or the operator stopping it right then) the scan ends without a
    frame. The caller then draws the panel only.
    """
    if scan is None or scan.frame is None or scan.camera_pose_in_world is None:
        return None
    return drawing.draw_marks(
        scan.frame.color,
        intrinsics_of,
        # The pose is the one taken at the same moment as the frame (the rule in
        # skills/scan.py). If the camera were asked now, the arm would already be
        # elsewhere and all the marks would shift.
        scan.camera_pose_in_world,
        marks(scan, model),
        operator_cfg,
    )


def marks(scan: Any, model: Any) -> list[drawing.Mark]:
    """Turns the scan result into marks to draw.

    The translation is done in the application layer: vision/drawing.py does not
    know skill types, and the skill layer does not know cv2. This is the bridge.
    """
    marks: list[drawing.Mark] = []
    pose_fit = scan.pose_fit

    for target in scan.targets:
        marks.append(
            drawing.Mark(target.pose_in_world.position_m, target.model_name, drawing.CLASS_TARGET)
        )

    if pose_fit is None or pose_fit.part_pose_in_world is None:
        return marks

    top_surface_z = model.body_size_m[2] / 2.0

    for skipped in scan.skipped_items:
        # A hole that was not found is not in the image; its place is computed from
        # the model and drawn with a cross meaning "we looked and did not see it".
        matched = pose_fit.hole(skipped.model_name)
        if skipped.reason == REASON_NOT_FOUND or matched is None:
            position = hole_pose(
                pose_fit.part_pose_in_world, model.hole(skipped.model_name), top_surface_z
            ).position_m
            category = drawing.CLASS_MISSING
        else:
            position = matched.detection.pose_in_world.position_m
            category = drawing.CLASS_SKIPPED
        marks.append(
            drawing.Mark(position, f"{skipped.model_name}: {skipped.reason}", category)
        )

    for detection in pose_fit.unmatched_detections:
        state = detection.attributes.get("status", STATE_EMPTY)
        marks.append(
            drawing.Mark(detection.pose_in_world.position_m, f"? {state}", drawing.CLASS_UNMATCHED)
        )

    return marks


def panel_lines(
    summary: summary_module.OperatorSummary, scan: Any, round_number: int, round_count: int
) -> list[tuple[str, str]]:
    """The numbers §2 item 7 asks for, plus the quality indicators.

    A line whose label starts with '!' is drawn in the warning colour, so that the
    operator's eye goes there first.
    """
    # The scan line is drawn without a `scan` too: the fix of a measured crash
    # (2026-10-22). `app/panel.py:_panel_only` passes `None` here on purpose (so
    # that the panel is still drawn when no frame could be produced, as the comment
    # there says), but this line read the scan pose unconditionally:
    #
    #     AttributeError: 'NoneType' object has no attribute
    #     'used_scan_pose'
    #
    # So an operator who stopped the arm on its way to the scan pose got a
    # traceback instead of a panel showing why it stopped; no frame has been taken
    # in that round. The line is not removed, only the pose name drops: the
    # duration comes from `summary`, and a vanishing line is lost information for
    # the operator.
    scan_line = f"{summary.scan_duration_s:.2f} s"
    if scan is not None:
        scan_line += f" · {scan.used_scan_pose}"

    lines: list[tuple[str, str]] = [
        ("round", f"{round_number} / {round_count}"),
        ("holes found", str(summary.found_holes)),
        ("processed", str(summary.processed)),
        ("skipped", str(summary.skipped_count())),
        ("", ""),
        ("mean error", _mm(summary.mean_error_mm)),
        ("worst error", _mm(summary.worst_error_mm)),
        ("fit residual", _mm(summary.fit_residual_mm)),
        ("", ""),
        ("cycle time", f"{summary.round_duration_s:.2f} s"),
        ("per hole", _seconds(summary.time_per_hole_s)),
        ("scan", scan_line),
    ]

    if summary.skipped_items:
        lines.append(("", ""))
        lines.append(("skipped holes", ""))
        lines.extend((f"  {name}", reason) for name, reason in summary.skipped_items)

    # Histogram of reasons. `OperatorSummary.reasons` was not shown at all until
    # 2026-10-20 (it was only logged in app/panel.py), yet it is the only field
    # counting skipped and failed descents together. With 6 holes a list can be
    # read one by one, with 20 it cannot; the histogram answers "what dominates" at
    # a glance.
    if summary.reasons:
        lines.append(("", ""))
        lines.append(("reasons", ""))
        lines.extend(
            (f"  {reason}", str(count)) for reason, count in _reason_order(summary.reasons)
        )

    # What the camera sees: a diagnostics block. These numbers had reached the
    # teaching window in PR 4 but never the cycle screen, because skills/scan.py
    # called the plain `find()` and the diagnostics never reached the summary. The
    # operator's question "why could it not find it" is answered here.
    #
    # Saturation is not a warning: its threshold is to be measured by PR 3. Putting
    # a made up limit next to the "%" sign would be exactly what is being avoided
    # (config/vision.yaml: this block enters no decision).
    if summary.surface_brightness is not None or summary.scale_mm is not None:
        lines.append(("", ""))
        # ASCII, to be consistent with all the labels around it, not because of a
        # cv2 limitation. The claim that cv2 cannot print non ASCII letters was
        # measured and disproved (tests/test_screen.py).
        lines.append(("what the camera sees", ""))
        if summary.surface_brightness is not None:
            lines.append(("  surface brightness", f"{summary.surface_brightness:.0f}"))
        if summary.saturation_ratio is not None:
            lines.append(("  saturation", f"{summary.saturation_ratio * 100.0:.1f}%"))
        if summary.scale_mm is not None:
            lines.append(("  scale", f"{summary.scale_mm:.3f} mm/px"))

    # The elimination funnel: contours go in, pass the gates, accepted ones come
    # out. Four gates were silent until 2026-09-25 (three were never logged and
    # the fourth was at DEBUG level); PR 6 put them in the log, but they had
    # never reached this screen.
    if summary.hole_filtering:
        lines.append(("", ""))
        lines.append(("hole filtering", ""))
        lines.extend((f"  {name}", str(count)) for name, count in summary.hole_filtering)

    # Collision guard. Until 2026-10-20 the word "guard" never appeared on the
    # operator screen. In a cell whose `collision:` block was deleted or
    # misnamed every motion ran unguarded and the panel looked exactly the same
    # (skills/cell.py). The numbers are the same ones `clearance_report` in
    # skills/guard.py logs: a single source.
    if summary.guard is not None and summary.guard.installed:
        lines.append(("", ""))
        # "session" is in the label: the counters are not reset per round, and the
        # number the margin is chosen from is the narrowest clearance seen over the
        # session.
        lines.append(
            ("guard (session)", f"{summary.guard.checked_moves} checked")
        )
        if summary.guard.observed_tightest_mm is not None:
            lines.append(
                (
                    "  closest clearance",
                    f"{summary.guard.observed_tightest_mm:.1f} mm · "
                    f"{summary.guard.observed_tightest_pair}",
                )
            )

    warnings: list[tuple[str, str]] = []
    # The guard being silently off is worse than not having it
    # (tests/test_guard.py). That is why it is at the head of the warning block.
    if summary.guard is not None and not summary.guard.installed:
        warnings.append(("!collision guard", "NOT SET UP"))
    if summary.guard is not None and summary.guard.rejected_moves:
        warnings.append(("!guard rejected", str(summary.guard.rejected_moves)))
    if summary.identity_ambiguous:
        # An error that never shows in the error figure but ruins the part in production.
        warnings.append(("!ambiguous identity", "a rival solution exists"))
    if summary.failed:
        warnings.append(("!failed descent", str(summary.failed)))
    if summary.missing_holes:
        # The names are printed too. The count alone did not answer "which hole",
        # and the answer sat ready in `summary.missing_holes`; an operator about to
        # look at the part on the table needs to know which hole to look at. The
        # list of names arrives sorted (from the fit).
        warnings.append(("!hole not found", str(len(summary.missing_holes))))
        warnings.extend((f"  {name}", "") for name in summary.missing_holes)
    if summary.unmatched_detection_count:
        warnings.append(("!blob not in model", str(summary.unmatched_detection_count)))
    if not summary.completed:
        warnings.append(("!round left unfinished", summary.reason))

    if warnings:
        lines.append(("", ""))
        lines.extend(warnings)
    return lines


# --- small helpers ---------------------------------------------------


def _reason_order(reasons: Any) -> list[tuple[str, int]]:
    """Row order of the histogram: most frequent first, ties by name.

    The order has to be deterministic. `Counter.most_common()` leaves equal counts
    in insertion order; since that order depends on the order the scan result
    arrives in, the same scene could produce two different screens in two runs, and
    the `--save` images and line tests would move for no reason.
    """
    return sorted(reasons.items(), key=lambda binary: (-binary[1], binary[0]))


def _mm(value: Optional[float]) -> str:
    return "-" if value is None else f"{value:.3f} mm"


def _seconds(value: Optional[float]) -> str:
    return "-" if value is None else f"{value:.2f} s"
