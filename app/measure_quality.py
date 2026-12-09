"""Quality control measurement: does it catch defective parts without scrapping good
ones?

Production code does not change. It makes the simulation scene draw defects on
purpose (`PartScene.set_defects`), passes them through detector + matcher + quality
verdict, and counts.

Numbers to read:
  The FAIL column should be large in defective scenarios (catch rate).
  The PASS column should be zero in defective scenarios: releasing a defective part
  is the most expensive error.
  In the healthy row FAIL should be zero (false alarm).
  The RECHECK column counts for neither; it means "not sure".
  correct_findings: rounds in which the verdict gave the defective hole the right
  name.

    .venv/bin/python app/measure_quality.py
    .venv/bin/python app/measure_quality.py --rounds 10
"""

from __future__ import annotations

import argparse
import dataclasses
import logging
import statistics
import sys
from pathlib import Path
from typing import Optional

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from app.measure_robustness import _go_to_scan_pose  # noqa: E402
from common import (  # noqa: E402
    factory,
    log,  # noqa: E402
    part_model,  # noqa: E402
    settings,
)
from driver.base import DriverError  # noqa: E402
from sim import defect_scenarios  # noqa: E402
from skills import quality  # noqa: E402
from vision import degradation as degradation_module  # noqa: E402
from vision import matcher  # noqa: E402
from vision.detector import KIND_HOLE  # noqa: E402

_logger = logging.getLogger("app.measure_quality")

SCENARIOS = defect_scenarios.SCENARIOS


@dataclasses.dataclass
class Result:
    """Numbers of one scenario under one condition."""

    name: str
    expected: Optional[str]
    trials: int = 0
    passed: int = 0
    failed_parts: int = 0
    recheck: int = 0
    correct: int = 0
    innocent: int = 0


def _grab_frame(camera, condition):
    """Grabs the frame, degrading it under a condition. Also returns the detector intrinsics.
    """
    frame = camera.capture_frame()
    intrinsics = camera.intrinsics_of()
    if condition is None:
        return frame, intrinsics
    name, severity = condition
    distorted = degradation_module.apply(frame.color, name, severity, intrinsics)
    frame = dataclasses.replace(frame, color=distorted)
    if name == degradation_module.LENS_DISTORTION_CALIBRATED:
        intrinsics = dataclasses.replace(intrinsics, distortion=(-severity, 0.0, 0.0, 0.0, 0.0))
    return frame, intrinsics


def _run_scenarios(
    camera, detector, scene, model, vision_cfg, trials: int, condition
) -> tuple[list[Result], list[float], list[float]]:
    results: list[Result] = []
    healthy_residual: list[float] = []
    healthy_diameter: list[float] = []
    for name, filled, defects, expected in SCENARIOS:
        scene.set_defects([tuple(d) for d in filled], defects)
        result = Result(name, expected)
        # The defective hole: a pin in the pin scenario, a screw in the others.
        defective_name = "pin_0_0" if name == "pin_missing" else "screw_1_1"
        for _ in range(trials):
            scene.place()
            frame, intrinsics = _grab_frame(camera, condition)
            detections, diagnostics = detector.find_with_diagnostics(
                frame, intrinsics, camera.get_pose_in_world()
            )
            holes = [t for t in detections if t.kind == KIND_HOLE]
            pose_fit = matcher.fit_pose(holes, model, vision_cfg)
            verdict = quality.evaluate(
                pose_fit, model, vision_cfg, saturation_ratio=diagnostics.saturation_ratio
            )
            result.trials += 1
            if verdict.verdict == quality.VERDICT_PASS:
                result.passed += 1
            elif verdict.verdict == quality.VERDICT_FAIL:
                result.failed_parts += 1
            else:
                result.recheck += 1
            # A defect written on a flawless hole is an "innocent mark": even with the
            # right verdict it sends the operator to the wrong hole.
            result.innocent += sum(
                1 for b in verdict.defects()
                if b.name != defective_name and not (name == "screw_filled" and b.name == "pin_0_0")
            )
            if expected is not None and any(
                b.finding == expected and b.name == defective_name for b in verdict.findings
            ):
                result.correct += 1
            if name == "intact":
                for b in verdict.findings:
                    if b.error_mm is not None:
                        healthy_residual.append(b.error_mm)
                    if b.diameter_mm is not None:
                        healthy_diameter.append(b.diameter_mm)
        results.append(result)
    return results, healthy_residual, healthy_diameter


def _write_detailed(results, healthy_residual, healthy_diameter) -> None:
    print(f"{'scenario':<18}{'round':>4} {'PASS':>6} {'FAIL':>6} {'RECHECK':>7} "
          f"{'correct_findings':>12} {'false_flags':>13}")
    for s in results:
        print(f"{s.name:<18}{s.trials:>4} {s.passed:>6} {s.failed_parts:>6} {s.recheck:>7} "
              f"{(str(s.correct) if s.expected else '-'):>12} {s.innocent:>13}")
    if healthy_residual and healthy_diameter:
        print(
            (
                f"\nnoise on a good part: shift mean {statistics.mean(healthy_residual):.3f} mm, "
                f"worst {max(healthy_residual):.3f} mm; diameter mean "
                f"{statistics.mean(healthy_diameter):.3f} mm (min "
                f"{min(healthy_diameter):.3f}, max {max(healthy_diameter):.3f})"
            )
        )


def _summary_line(condition_name: str, results) -> str:
    """One line per condition: what happened to the healthy part and to the defective ones."""
    healthy = next(s for s in results if s.expected is None)
    defective_ones = [s for s in results if s.expected is not None]
    total = sum(s.trials for s in defective_ones)
    caught = sum(s.failed_parts for s in defective_ones)
    missed = sum(s.passed for s in defective_ones)
    recheck = sum(s.recheck for s in defective_ones)
    correct = sum(s.correct for s in defective_ones)
    return (
        f"{condition_name:<34} good P/F/R "
        f"{healthy.passed:>3}/{healthy.failed_parts:>3}/{healthy.recheck:>3}   defective {total}: "
        f"caught {caught:>3} MISSED {missed:>3} recheck {recheck:>3} "
        f"right_name {correct:>3}"
    )


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--rounds", type=int, default=10, help="rounds per scenario")
    parser.add_argument(
        "--sweep", action="store_true",
        help=(
            "run the quality.degradation_sweep conditions of vision.yaml in turn and print one "
            "summary line per condition"
        ),
    )
    options = parser.parse_args(argv)

    robot_cfg = settings.load("robot.yaml")
    cell_cfg = settings.load("cell.yaml")
    vision_cfg = settings.load("vision.yaml")
    log.setup(settings.get(cell_cfg, "log"))
    cell_cfg["simulation"]["gui"] = False
    cell_cfg["simulation"]["real_time"] = False

    arm = factory.make_robot_driver(robot_cfg, cell_cfg)
    arm.connect()
    camera = factory.make_camera(cell_cfg, arm)
    camera.connect()
    scene = factory.make_part_scene(cell_cfg, arm)
    if scene is None:
        log.error(_logger, "measurement_not_possible", reason="no_scene")
        return 1
    part_cfg = settings.load(settings.get(cell_cfg, "cell.part.definition_file"))
    detector = factory.make_detector(vision_cfg, part_cfg, cell_cfg)
    model = part_model.load(part_cfg)

    try:
        if not _go_to_scan_pose(arm, robot_cfg, cell_cfg):
            log.error(_logger, "scan_pose_not_reached")
            return 1
        if not options.sweep:
            results, residual, diameter = _run_scenarios(
                camera, detector, scene, model, vision_cfg, options.rounds, None
            )
            _write_detailed(results, residual, diameter)
            return 0
        for condition in settings.get(vision_cfg, "quality.degradation_sweep"):
            name, severity = str(condition["name"]), float(condition["severity"])
            results, _, _ = _run_scenarios(
                camera, detector, scene, model, vision_cfg, options.rounds, (name, severity)
            )
            print(_summary_line(f"{name} {severity:g}", results), flush=True)
    except DriverError as error_of:
        log.error(_logger, "quality_measurement_interrupted", message=str(error_of))
        return 1
    finally:
        camera.disconnect()
        arm.disconnect()
    return 0


if __name__ == "__main__":
    sys.exit(main())
