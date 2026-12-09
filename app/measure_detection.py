"""Detector error measurement: turns the primary criterion of PROJECT.md §3 into
numbers.

The arm goes to a scan pose, the camera looks, the detector runs, and the hole
centres found are compared with the true ones. The output is millimetres: not
"works nicely in simulation" but "over 100 rounds mean 0.09 mm, worst 0.28 mm".

Speed note: the arm is not moved every round. It goes to the scan pose once and
then the part is teleported to new placements, so a hundred rounds take seconds
instead of minutes. So as not to be blinded by one viewing geometry, all scan
poses in settings are visited in turn.

The measurement can only be done in simulation: it needs the true hole positions.
In a real cell this number is produced with a dial indicator (PROJECT.md §9).
"""

from __future__ import annotations

import argparse
import dataclasses
import logging
import statistics
import sys
from pathlib import Path
from typing import Any, Optional, Sequence

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from common import (  # noqa: E402
    factory,
    log,  # noqa: E402
    part_model,  # noqa: E402
    settings,
)
from common.part_model import PartModel  # noqa: E402
from driver.base import DriverError, Pose, RobotDriver, StatusCode  # noqa: E402
from driver.camera import Camera  # noqa: E402
from kinematics import frames  # noqa: E402
from skills import targets as target_selector  # noqa: E402
from vision import matcher  # noqa: E402
from vision.detector import KIND_HOLE, KIND_PART, Detection, Detector  # noqa: E402

_logger = logging.getLogger("app.measure_detection")


class Result:
    """Accumulated results of one measurement run."""

    def __init__(self) -> None:
        self.errors_mm: list[float] = []
        self.off_axis_distances_mm: list[float] = []
        # Plate error is measured horizontally. A 3D distance used to be taken
        # and all of the measured 3.0 mm came from the z difference: the detector
        # reports the plate pose on the top surface, where the hole mouths are,
        # while the true value is the part centre, exactly half a thickness (3 mm)
        # away. What was measured was not the detector's error but a comparison of
        # two different points. The horizontal component is 0.008 mm.
        self.plate_horizontal_errors_mm: list[float] = []
        self.plate_angle_errors_deg: list[float] = []
        self.missed = 0
        self.false_detections = 0
        self.misclassified = 0
        self.true_holes = 0

        # --- model matching metrics ---
        self.fit_count = 0
        self.invalid_fits = 0
        self.ambiguous_fits = 0
        self.identity_correct = 0
        self.identity_total = 0
        self.fitted_errors_mm: list[float] = []
        self.fit_residuals_mm: list[float] = []
        self.fit_horizontal_errors_mm: list[float] = []
        self.fit_angle_errors_deg: list[float] = []
        self.reported_missing = 0
        self.unmatched_detection_count = 0
        self.target_count = 0
        self.wrong_targets = 0

    def report(self) -> dict[str, Any]:
        if not self.errors_mm:
            return {"status": "no hole was matched"}
        return {
            "matched_holes": len(self.errors_mm),
            "true_holes": self.true_holes,
            "missed": self.missed,
            "false_detections": self.false_detections,
            "misclassified": self.misclassified,
            "mean_error_mm": round(statistics.mean(self.errors_mm), 3),
            "median_error_mm": round(statistics.median(self.errors_mm), 3),
            "worst_error_mm": round(max(self.errors_mm), 3),
            "plate_mean_lateral_error_mm": _rounded(
                self.plate_horizontal_errors_mm, statistics.mean
            ),
            "plate_worst_angle_error_deg": _rounded(
                self.plate_angle_errors_deg, max
            ),
            # --- model matching ---
            "fit": self.fit_count,
            "invalid_fit": self.invalid_fits,
            "ambiguous_fit": self.ambiguous_fits,
            "identity_accuracy_percent": round(
                100.0 * self.identity_correct / self.identity_total, 2
            )
            if self.identity_total
            else None,
            "fitted_mean_error_mm": _rounded(
                self.fitted_errors_mm, statistics.mean
            ),
            "fitted_worst_error_mm": _rounded(self.fitted_errors_mm, max),
            "fit_mean_residual_mm": _rounded(
                self.fit_residuals_mm, statistics.mean
            ),
            "fit_part_lateral_error_mm": _rounded(
                self.fit_horizontal_errors_mm, statistics.mean
            ),
            "fit_part_angle_error_deg": _rounded(
                self.fit_angle_errors_deg, max
            ),
            "reported_missing": self.reported_missing,
            "unmatched_detections": self.unmatched_detection_count,
            "target": self.target_count,
            "wrong_targets": self.wrong_targets,
        }


def _rounded(values: list[float], function, digits: int = 4):
    """Returns None for an empty list, so that "not measured" and "zero" do not mix."""
    return round(function(values), digits) if values else None


def main(argv: Optional[list[str]] = None) -> int:
    options = _read_options(argv)

    robot_cfg = settings.load("robot.yaml")
    cell_cfg = settings.load("cell.yaml")
    vision_cfg = settings.load("vision.yaml")
    log.setup(settings.get(cell_cfg, "log"))

    # --part changes the part of the scene, not only the model: detector,
    # matcher and scene have to see the same recipe. Changing only the model, the
    # detector would look for a plate of the wrong size and all detection would
    # silently come to nothing.
    if options.part:
        cell_cfg["cell"]["part"]["definition_file"] = options.part

    # The measurement runs without window or real time: there is no point in
    # waiting for a hundred rounds by the wall clock.
    cell_cfg["simulation"]["gui"] = False
    cell_cfg["simulation"]["real_time"] = False

    arm = factory.make_robot_driver(robot_cfg, cell_cfg)
    arm.connect()
    camera = factory.make_camera(cell_cfg, arm)
    camera.connect()

    part_scene = factory.make_part_scene(cell_cfg, arm)
    if part_scene is None:
        log.error(_logger, (
            "measurement_not_possible"
        ), reason="true_position_unknown_on_a_real_cell")
        return 1

    part_cfg = settings.load(settings.get(cell_cfg, "cell.part.definition_file"))
    detector = factory.make_detector(vision_cfg, part_cfg, cell_cfg)
    # The model the matcher will fit. The scene reads the same model; since the
    # recipe comes from one place, measurement and scene never diverge.
    model = part_model.load(part_cfg)

    # A measurement option, not production behaviour: removing the orientation
    # prior to measure how often identity ambiguity then arises. With a
    # symmetric part and no prior the matcher reports the ambiguity instead of
    # making it up (`_yaw_allowed` in vision/matcher.py); what is measured is
    # how often that report appears.
    if options.no_yaw_prior:
        model = dataclasses.replace(model, yaw_range_rad=None)
        log.event(_logger, "yaw_prior_removed", part=model.name)

    # The round count comes from settings (the §3 run is 100 rounds). `--rounds`
    # only overrides it and has no default: it exists so that CI can run this tool
    # in a short mode as a gate. A short run does not produce a §3 number; what
    # goes into the measurement log always comes from a full run. The job here is
    # to catch breakage.
    round_count = int(
        options.rounds
        if options.rounds is not None
        else settings.get(vision_cfg, "measurement.round_count")
    )
    match_factor = float(settings.get(vision_cfg, "measurement.match_radius_factor"))
    scan_poses = settings.get(cell_cfg, "scan.poses")

    wait_s = float(settings.get(cell_cfg, "scan.wait_s"))

    result = Result()
    log.event(_logger, "measurement_started", rounds=round_count, scan_pose=len(scan_poses))

    try:
        # The outer loop is the scan pose, the inner the round. The order is
        # deliberate: the arm goes to each scan pose once and rounds are done by
        # teleporting the part. The reverse order (moving the arm back every round)
        # makes the same measurement tens of times slower and gains nothing.
        for pose_number, scan in enumerate(scan_poses):
            round_share = _round_share(round_count, len(scan_poses), pose_number)
            if round_share == 0:
                continue

            if not _go_to_scan_pose(arm, robot_cfg, scan, wait_s):
                result.missed += round_share * len(part_scene.holes())
                continue

            for _ in range(round_share):
                part_scene.place()
                _measure_round(
                    detector, camera, part_scene, result, match_factor, model, vision_cfg
                )
    except DriverError as error_of:
        log.error(_logger, (
            "measurement_interrupted"
        ), reason=type(error_of).__name__, message=str(error_of))
        return 1
    finally:
        camera.disconnect()
        arm.disconnect()

    report = result.report()
    log.event(_logger, "measurement_done", **report)
    return _evaluate_target(report, vision_cfg)


def _round_share(round_count: int, pose_count: int, pose_number: int) -> int:
    """Splits the rounds evenly over scan poses; leftovers go to the first poses."""
    return round_count // pose_count + (1 if pose_number < round_count % pose_count else 0)


def _go_to_scan_pose(
    arm: RobotDriver,
    robot_cfg: dict,
    scan: dict,
    wait_s: float,
) -> bool:
    """Takes the arm to a scan pose.

    It returns to the start posture first. Inverse kinematics is a local solver
    seeded from the current joint state; moving straight from one scan pose to
    another, the wrist can hit its limit and find no solution (measured). Going
    from a known posture makes the sequence deterministic.
    """
    arm.move_joints(settings.get(robot_cfg, "robot.start_joint_angles_rad"))
    while not arm.is_done():
        pass

    target = Pose.from_rpy(settings.get(scan, "position_m"), settings.get(scan, "rpy_rad"))
    arm.move_to_pose(target)
    while not arm.is_done():
        pass

    if arm.get_state().state is not StatusCode.READY:
        log.warning(_logger, "scan_pose_not_reached", name=settings.get(scan, "name"))
        return False

    if wait_s > 0.0:
        start = arm.get_state().timestamp_s
        while arm.get_state().timestamp_s - start < wait_s:
            pass
    return True


def _measure_round(
    detector: Detector,
    camera: Camera,
    part_scene: Any,
    result: Result,
    match_factor: float,
    model: PartModel,
    vision_cfg: dict,
) -> None:
    """Measures one round and accumulates the results."""
    # Pose and frame are taken at the same moment; with a gap world coordinates shift.
    camera_pose_in_world = camera.get_pose_in_world()
    frame = camera.capture_frame()
    detections = detector.find(frame, camera.intrinsics_of(), camera_pose_in_world)

    true_hole_list = list(part_scene.holes())
    result.true_holes += len(true_hole_list)

    for detection in detections:
        if detection.kind == KIND_PART:
            true_part = part_scene.part_pose_in_world()
            # Measured horizontally: comparing z would compare two different points
            # (top surface and part centre), see the note at the top of the file.
            result.plate_horizontal_errors_mm.append(
                _horizontal_distance_m(detection.pose_in_world, true_part) * 1000.0
            )
            result.plate_angle_errors_deg.append(
                abs(_yaw_difference_deg(detection.pose_in_world, true_part))
            )

    hole_detections = [t for t in detections if t.kind == KIND_HOLE]
    matches: set[str] = set()

    for detection in hole_detections:
        nearest, dist_m = _nearest_truth(detection, true_hole_list)
        if nearest is None:
            result.false_detections += 1
            continue

        # The matching radius is not a quality criterion but the answer to "which
        # hole does this detection belong to". It is loose on purpose; quality is
        # reported separately.
        if dist_m > (nearest.diameter_m / 2.0) * match_factor:
            result.false_detections += 1
            continue

        matches.add(nearest.name)
        result.errors_mm.append(dist_m * 1000.0)
        result.off_axis_distances_mm.append(
            _off_axis_distance_mm(nearest, camera_pose_in_world)
        )
        if detection.state() != nearest.state:
            result.misclassified += 1

    result.missed += sum(1 for d in true_hole_list if d.name not in matches)

    _measure_fit(detections, true_hole_list, part_scene, result, model, vision_cfg)


def _measure_fit(
    detections: Sequence[Detection],
    true_hole_list: Sequence[Any],
    part_scene: Any,
    result: Result,
    model: PartModel,
    vision_cfg: dict,
) -> None:
    """Measures model matching: identity, pose, sqrt(n) gain, missing holes.

    The raw detection metrics (above) are kept. The two have to stand side by side
    so that what matching adds is visible and a regression in the detector does not
    hide behind the fit.
    """
    pose_fit = matcher.fit_pose(detections, model, vision_cfg)
    result.fit_count += 1
    if not pose_fit.valid:
        result.invalid_fits += 1
        return
    if pose_fit.ambiguous:
        result.ambiguous_fits += 1

    result.fit_residuals_mm.append(pose_fit.residual_rms_m * 1000.0)
    result.reported_missing += len(pose_fit.missing_model_holes)
    result.unmatched_detection_count += len(pose_fit.unmatched_detections)

    true_part = part_scene.part_pose_in_world()
    result.fit_horizontal_errors_mm.append(
        _horizontal_distance_m(pose_fit.part_pose_in_world, true_part) * 1000.0
    )
    result.fit_angle_errors_deg.append(
        abs(_yaw_difference_deg(pose_fit.part_pose_in_world, true_part))
    )

    truths = {hole.name: hole for hole in true_hole_list}
    top_surface_z_in_part = model.body_size_m[2] / 2.0

    for matched in pose_fit.matches:
        actual = truths.get(matched.model.name)
        result.identity_total += 1
        if actual is None:
            continue

        # Is the identity right: is the hole the matcher names the same as the true
        # hole actually closest to the detection. A wrong identity sends the arm to
        # the neighbouring hole and does not show in the error measure, so it has to
        # be counted separately.
        nearest, _ = _nearest_truth(matched.detection, true_hole_list)
        if nearest is not None and nearest.name == matched.model.name:
            result.identity_correct += 1

        wrapped = frames.compose(
            pose_fit.part_pose_in_world,
            Pose(
                position_m=(*matched.model.center_xy_in_part_m, top_surface_z_in_part),
                orientation_quat=(0.0, 0.0, 0.0, 1.0),
            ),
        )
        result.fitted_errors_mm.append(
            _horizontal_distance_m(wrapped, actual.center_pose_in_world) * 1000.0
        )

    _measure_targets(pose_fit, truths, result, model, vision_cfg)


def _measure_targets(
    pose_fit: Any,
    truths: dict,
    result: Result,
    model: PartModel,
    vision_cfg: dict,
) -> None:
    """Is the target list right: will a hole that is not a target be visited.

    A non zero `wrong_targets` means the arm goes to a pin hole or a filled hole: a
    fault that never shows in the error measure but would spoil the part in
    production.
    """
    items_list = target_selector.select(pose_fit, model, vision_cfg)
    if not items_list.valid:
        return
    result.target_count += len(items_list.targets)
    for target in items_list.targets:
        actual = truths.get(target.model_name)
        model_hole_ref = model.hole(target.model_name)
        if actual is None or not model_hole_ref.target or actual.state != "empty":
            result.wrong_targets += 1


def _nearest_truth(detection: Detection, true_hole_list: Sequence[Any]):
    if not true_hole_list:
        return None, 0.0
    nearest = min(
        true_hole_list,
        key=lambda d: _horizontal_distance_m(d.center_pose_in_world, detection.pose_in_world),
    )
    return nearest, _horizontal_distance_m(nearest.center_pose_in_world, detection.pose_in_world)


def _horizontal_distance_m(left_side: Pose, right_side: Pose) -> float:
    """Distance in the x-y plane only.

    The vertical component is left out on purpose: the z of the hole mouth is the
    known surface height, not a measured quantity. Adding it would stop measuring
    the detector and start measuring the settings file.
    """
    return (
        (left_side.position_m[0] - right_side.position_m[0]) ** 2
        + (left_side.position_m[1] - right_side.position_m[1]) ** 2
    ) ** 0.5


def _off_axis_distance_mm(hole: Any, camera_pose_in_world: Pose) -> float:
    """Distance of the hole from the point directly below the camera.

    Whether the error grows with this distance shows that a geometric systematic
    remains.
    """
    return (
        (hole.center_pose_in_world.position_m[0] - camera_pose_in_world.position_m[0]) ** 2
        + (hole.center_pose_in_world.position_m[1] - camera_pose_in_world.position_m[1]) ** 2
    ) ** 0.5 * 1000.0


def _yaw_difference_deg(left_side: Pose, right_side: Pose) -> float:
    import math

    def yaw(pose: Pose) -> float:
        x, y, z, w = pose.orientation_quat
        return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))

    # A rectangular plate is symmetric under half a turn.
    difference = (yaw(left_side) - yaw(right_side) + math.pi / 2.0) % math.pi - math.pi / 2.0
    return math.degrees(difference)


def _evaluate_target(report: dict[str, Any], vision_cfg: dict) -> int:
    """Whether the target was met; the exit code reports it."""
    if "mean_error_mm" not in report:
        return 1

    target_avg = float(settings.get(vision_cfg, "measurement.target_mean_error_mm"))
    target_worst = float(settings.get(vision_cfg, "measurement.target_worst_error_mm"))
    # Identity and target correctness are acceptance criteria too: a wrong
    # identity does not show in the error measure (the arm goes to the neighbour
    # hole and the detection still comes out "close"), so it is required
    # separately.
    held = (
        report["mean_error_mm"] <= target_avg
        and report["worst_error_mm"] <= target_worst
        and report["missed"] == 0
        and report["misclassified"] == 0
        and report.get("invalid_fit") == 0
        and report.get("ambiguous_fit") == 0
        and report.get("identity_accuracy_percent") == 100.0
        and report.get("wrong_targets") == 0
    )
    log.event(
        _logger,
        "target_evaluation",
        held=held,
        target_mean_mm=target_avg,
        target_worst_mm=target_worst,
    )
    return 0 if held else 1


def _read_options(argv: Optional[list[str]]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Detector and matcher error measurement (PROJECT.md §3)"
    )
    parser.add_argument(
        "--part", help="take the scene part recipe from here (e.g. parts/plate.yaml)"
    )
    parser.add_argument(
        "--rounds", type=int, default=None,
        help="number of rounds instead of the configured one (short CI run)",
    )
    parser.add_argument(
        "--no-yaw-prior", action="store_true",
        help="remove the orientation prior, to measure how often identity is ambiguous",
    )
    return parser.parse_args(argv)


if __name__ == "__main__":
    sys.exit(main())
