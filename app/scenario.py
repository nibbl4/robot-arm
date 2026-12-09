"""Scenario runner: strings together the skills in the recipe and measures the error.

There is not a single coordinate number in this file. Where to go comes from the
image, how to go from the recipe. This is the test of the PROJECT.md §4 ban on fixed
coordinates in application code: the moment `go(0.3, 0.2, 0.1)` is written, the
code gets forked for the second customer.

What it measures is the primary criterion of §3: the offset from the hole centre
when the tip is down. The number alone is not enough, it is split into components:

    total   = actual tip TCP  ↔ true hole centre
    ├─ target component = target pose ↔ true hole centre   (vision error)
    └─ arm component    = tip TCP     ↔ target pose        (kinematics+control)

Without the split there is no knowing where to look when the error grows.

The true hole positions are for measurement only; the scenario itself does not see
them (see the note at the top of sim/scene.py).
"""

from __future__ import annotations

import argparse
import logging
import math
import statistics
import sys
from collections import Counter
from pathlib import Path
from typing import Any, Optional

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from common import (  # noqa: E402
    factory,
    log,  # noqa: E402
    part_model,
    settings,
)
from driver.base import DriverError  # noqa: E402
from skills import cycle  # noqa: E402
from skills import gate as gate_module  # noqa: E402
from skills import guard as guard_module
from skills.cell import Cell  # noqa: E402

_logger = logging.getLogger("app.scenario")


class Result:
    """Accumulated measurements of one scenario run."""

    def __init__(self) -> None:
        self.rounds_run = 0
        self.completed_rounds = 0
        self.failed_scans = 0

        # Primary criterion of §3 and its components (mm), all horizontal
        self.total_errors: list[float] = []
        self.target_components: list[float] = []
        self.arm_components: list[float] = []

        # Vertical component (mm), signed: negative = pressing into the plate,
        # positive = not reaching the target. It is kept beside the horizontal
        # criterion, not instead of it: all past numbers in §3 are horizontal, and
        # changing the criterion would make none of them comparable with before.
        # The sign is kept: so that pressing and not touching do not cancel in a
        # mean, the deepest and the highest are reported separately.
        self.vertical_errors: list[float] = []

        self.hole_durations_s: list[float] = []
        self.round_durations_s: list[float] = []
        self.touch_record = 0
        self.failed_touches = 0
        self.reasons: Counter = Counter()
        # Was a hole visited that should not have been a target: it never shows in
        # the error figure, but it is the error that ruins a part in production.
        self.wrong_hole_visits = 0
        # The tip went down but there is no true hole nearby: the recipe may contain
        # a phantom hole. It does not show in the mean error (that descent is not
        # counted at all), so it is counted separately.
        self.unmatched_touches = 0

    def report(self) -> dict[str, Any]:
        if not self.total_errors:
            return {"status": "no hole was approached", "round": self.rounds_run}
        return {
            "round": self.rounds_run,
            "completed_rounds": self.completed_rounds,
            "failed_scan_count": self.failed_scans,
            "touches": self.touch_record,
            "failed_touches": self.failed_touches,
            "went_to_wrong_hole": self.wrong_hole_visits,
            "unmatched_touches": self.unmatched_touches,
            "reasons": dict(self.reasons),
            # --- primary criterion of §3 ---
            "total_mean_error_mm": _rounded(self.total_errors, statistics.mean),
            "total_median_error_mm": _rounded(self.total_errors, statistics.median),
            "total_worst_error_mm": _rounded(self.total_errors, max),
            # --- components ---
            "target_mean_mm": _rounded(self.target_components, statistics.mean),
            "target_worst_mm": _rounded(self.target_components, max),
            "arm_mean_mm": _rounded(self.arm_components, statistics.mean),
            "arm_worst_mm": _rounded(self.arm_components, max),
            # --- vertical component (signed; negative = pressing) ---
            "vertical_mean_mm": _rounded(self.vertical_errors, statistics.mean),
            "vertical_deepest_mm": _rounded(self.vertical_errors, min),
            "vertical_highest_mm": _rounded(self.vertical_errors, max),
            "vertical_abs_worst_mm": _rounded(
                [abs(value) for value in self.vertical_errors], max
            ),
            "pressing_descents": sum(1 for value in self.vertical_errors if value < 0.0),
            # --- secondary criteria (§3) ---
            "time_per_hole_s": _rounded(self.hole_durations_s, statistics.mean, 2),
            "round_time_s": _rounded(self.round_durations_s, statistics.mean, 2),
            # Spread: when run with --fixed-part this is repeatability.
            "error_std_mm": round(statistics.pstdev(self.total_errors), 4)
            if len(self.total_errors) > 1
            else None,
        }


def main(argv: Optional[list[str]] = None) -> int:
    options = _read_options(argv)

    robot_cfg = settings.load("robot.yaml")
    cell_cfg = settings.load("cell.yaml")
    vision_cfg = settings.load("vision.yaml")
    scenario_cfg = settings.load(options.scenario)
    log.setup(settings.get(cell_cfg, "log"))

    # The scenario runs without a window; a GUI comes from the flag, not from
    # settings, because this is a measurement run and not a show.
    cell_cfg["simulation"]["gui"] = options.gui
    cell_cfg["simulation"]["real_time"] = options.gui

    arm = factory.make_robot_driver(robot_cfg, cell_cfg)
    arm.connect()
    camera = factory.make_camera(cell_cfg, arm)
    camera.connect()
    part_scene = factory.make_part_scene(cell_cfg, arm)
    if part_scene is None:
        log.error(_logger, "measurement_not_possible", reason="no_true_position_on_a_real_cell")
        return 1

    # The part recipe normally comes from the scenario; --part overrides it.
    # This is how the recipe produced by teaching mode is tested (phase B, B3):
    # the scene places the real plate (from cell.yaml) and the system tries to
    # find it with the taught recipe. Keeping the two apart is the whole point:
    # with the same file the system would be verifying itself.
    part_cfg = settings.load(
        options.part or settings.get(scenario_cfg, "scenario.part")
    )
    cell = Cell(
        arm=arm,
        camera=camera,
        detector=factory.make_detector(vision_cfg, part_cfg, cell_cfg),
        model=part_model.load(part_cfg),
        robot_cfg=robot_cfg,
        cell_cfg=cell_cfg,
        vision_cfg=vision_cfg,
        # The gate is built from the recipe: the scenario says what an unattended
        # run does on an intervention class error (scenario.auto_answer).
        gate=gate_module.from_settings(scenario_cfg),
    )

    result = Result()
    log.event(
        _logger,
        "scenario_started",
        name=settings.get(scenario_cfg, "scenario.name"),
        rounds=options.rounds,
    )

    try:
        # For the repeatability measurement the part stays fixed. Accuracy and
        # repeatability are different things (PROJECT.md §15): the camera corrects
        # accuracy, it cannot correct repeatability. The spread measured while the
        # part moves is the sum of the two; separating them requires turning off
        # free placement.
        fixed_pose = part_scene.place() if options.fixed_part else None
        for _ in range(options.rounds):
            result.rounds_run += 1
            part_scene.place(fixed_pose)
            _run_round(cell, scenario_cfg, part_scene, result)
    except DriverError as error_of:
        log.error(
            _logger, "scenario_interrupted", reason=type(error_of).__name__, message=str(error_of)
        )
        return 1
    finally:
        camera.disconnect()
        arm.disconnect()

    report = result.report()
    guard_module.clearance_report(cell.guard)
    log.event(_logger, "scenario_done", **report)
    return _evaluate_target(report, vision_cfg, scenario_cfg)


def _run_round(cell: Cell, scenario_cfg: dict, part_scene: Any, result: Result) -> None:
    """Runs one round and adds the measurement.

    The cycle itself is in skills/cycle.py and does not see the true hole positions;
    measurement is added here, on top of the result. Thanks to that split the
    operator screen (app/panel.py) can run the same cycle without measuring: in a
    real cell there is no "true position" to measure against.
    """
    outcome = cycle.run_one_round(cell, scenario_cfg)

    if outcome.failed_scan is not None:
        result.failed_scans += 1
        result.reasons[outcome.failed_scan.reason] += 1
        return

    for record in outcome.tours:
        _measure_touches(
            record.tour, record.scan, part_scene, result, cell.vision_cfg
        )

    if outcome.completed:
        result.completed_rounds += 1
        result.round_durations_s.append(outcome.round_duration_s)


def _measure_touches(
    tour: Any, scan_result: Any, part_scene: Any, result: Result, vision_cfg: dict
) -> None:
    """Turns every descent into the primary criterion of §3.

    The true hole positions are read here; the scenario itself does not see them.
    This split is essential: feeding the information needed for measurement into the
    decision path produces a system that works in simulation and not in reality.

    The true hole is found by position, not by name. Matching by name requires the
    recipe to use the same hole names as the scene; in a recipe produced by teaching
    mode (phase B) the names are `hole_0`, `hole_1`... and do not match the scene's
    names, nor are they expected to: teaching does not and should not know the
    scene's internal names. With name matching this showed up silently as "no hole
    was visited": the arm had gone down into all three holes and the measurement did
    not recognise them (measured).
    """
    truths = part_scene.holes()
    target_poses = {target.model_name: target.pose_in_world for target in scan_result.targets}
    match_factor = float(settings.get(vision_cfg, "measurement.match_radius_factor"))

    for touch_record in tour.touches:
        result.touch_record += 1
        result.reasons[touch_record.reason] += 1
        if not touch_record.success:
            result.failed_touches += 1
            continue

        actual = _find_true_hole(touch_record, truths, match_factor)
        if actual is None:
            result.unmatched_touches += 1
            continue

        # Was a hole visited that should not have been a target.
        if actual.state != "empty" or actual.kind != "screw":
            result.wrong_hole_visits += 1

        true_xy = actual.center_pose_in_world.position_m[:2]
        tip_xy = touch_record.tip_pose_in_world.position_m[:2]
        target_pose = target_poses.get(touch_record.model_name)

        result.total_errors.append(math.dist(tip_xy, true_xy) * 1000.0)
        result.arm_components.append(touch_record.error_m * 1000.0)
        result.vertical_errors.append(touch_record.vertical_error_m * 1000.0)
        if target_pose is not None:
            result.target_components.append(
                math.dist(target_pose.position_m[:2], true_xy) * 1000.0
            )
        result.hole_durations_s.append(touch_record.duration_s)


def _find_true_hole(touch_record: Any, truths: Any, match_factor: float) -> Any:
    """Finds the true hole closest to the point the tip went down to.

    The threshold is a multiple of the hole radius (config/vision.yaml:
    measurement.match_radius_factor). It is not a quality criterion but a matching
    one: it answers "which hole did this descent belong to", not "was it good".
    Quality is measured separately; mixing the two makes a bad system look good by
    matching every descent to some hole.
    """
    tip_xy = touch_record.tip_pose_in_world.position_m[:2]
    nearest, nearest_dist = None, float("inf")
    for hole in truths:
        dist_value = math.dist(tip_xy, hole.center_pose_in_world.position_m[:2])
        if dist_value < nearest_dist:
            nearest, nearest_dist = hole, dist_value

    if nearest is None:
        return None
    return nearest if nearest_dist <= nearest.diameter_m / 2.0 * match_factor else None


def cycle_time_exceeded(
    report: dict[str, Any], scenario_cfg: dict
) -> Optional[float]:
    """Whether the cycle time went over the regression limit; returns the limit if so.

    The limit is not a target (the target field of §3 is empty and stays so; the
    specification of the first real job will set it). Its job is to catch
    degradation: a change that lowers linear speed, raises the approach height or
    adds a step to the path lengthens the cycle, and until now that showed nowhere:
    the tool printed the number and nobody looked.

    The duration is not wall clock but comes from the driver's own timestamps
    (skills/tour.py), so in simulation it is step count x dt. It is independent of
    machine and CI load; two separate runs give exactly the same number.
    """
    limit = settings.if_present(scenario_cfg, "scenario.max_time_per_hole_s")
    measured = report.get("time_per_hole_s")
    if limit is None or measured is None:
        return None
    return float(limit) if float(measured) > float(limit) else None


def _evaluate_target(
    report: dict[str, Any], vision_cfg: dict, scenario_cfg: dict
) -> int:
    """Whether the target was met; the exit code reports it."""
    if "total_mean_error_mm" not in report:
        return 1

    target_avg = float(settings.get(vision_cfg, "measurement.target_mean_error_mm"))
    target_worst = float(settings.get(vision_cfg, "measurement.target_worst_error_mm"))
    exceeded_limit = cycle_time_exceeded(report, scenario_cfg)
    held = (
        report["total_mean_error_mm"] <= target_avg
        and report["total_worst_error_mm"] <= target_worst
        and report["failed_touches"] == 0
        and report["failed_scan_count"] == 0
        and report["went_to_wrong_hole"] == 0
        and report["unmatched_touches"] == 0
        and exceeded_limit is None
    )
    log.event(
        _logger,
        "target_evaluation",
        held=held,
        target_mean_mm=target_avg,
        target_worst_mm=target_worst,
        cycle_time_limit_s=exceeded_limit if exceeded_limit is not None else "-",
    )
    return 0 if held else 1


def _rounded(values: list[float], function, digits: int = 4):
    """None for an empty list, so "not measured" is not confused with "came out zero"."""
    return round(function(values), digits) if values else None


def _read_options(argv: Optional[list[str]]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Scenario runner and error measurement")
    parser.add_argument(
        "--rounds", type=int, default=5,
        help="number of rounds (each round puts the part in a new pose)",
    )
    parser.add_argument(
        "--scenario", default="scenarios/hole_tour.yaml", help="scenario recipe file",
    )
    parser.add_argument(
        "--part",
        help="take the part recipe from here instead of the scenario (e.g. a taught recipe)",
    )
    parser.add_argument(
        "--gui", action="store_true", help="open a window and run in real time (demonstration)",
    )
    parser.add_argument(
        "--fixed-part", action="store_true",
        help=(
            "put the part in the same pose every round (repeatability measurement: removes the "
            "fixtureless placement and measures the arm alone)"
        ),
    )
    return parser.parse_args(argv)


if __name__ == "__main__":
    sys.exit(main())
