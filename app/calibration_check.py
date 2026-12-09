"""Start of session calibration check: PROJECT.md §9.

The section requires a 60 second calibration check routine at the start of every
session: go to fixed markers and write the error on screen. If the error has grown,
the mechanics have moved; do not look for a bug in the software.

That sentence had been in the document since 2026-08-17 and its implementation had
not been written (§10, one of the four gaps of phase 11).

What is measured. The poses recorded on calibration day are visited, the fixed
marker (a chessboard) is seen at each, and the world pose of the marker is computed
from the chain:

    marker_in_world = base_in_world · flange_in_base · camera_in_flange · marker_in_camera
                        (setting)       (from arm)      (hand_eye.yaml)      (solvePnP)

Today's result is compared with the reference result for the same pose. If the
difference has grown, a link of the chain has moved: bracket, camera screw or the
arm itself. The software has not moved: same code, same settings, same solver.

Why not arm repeatability. "Go to a pose and compare commanded with reached" is far
cheaper and needs no camera, but it cannot see the bracket moving: the arm keeps
going to its target, only the camera looks elsewhere. That is exactly the fault §9
wants to catch.

Why not under skills/. Chessboard detection is cv2 work and the skill layer does
not know cv2 (PROJECT.md §4). The check sits in the same layer and pattern as the two
other calibration tools.

The threshold is not made up. It is a multiple of the calibration's own measured
spread (config/cell.yaml → calibration.check.threshold_factor). The check does not
ask "is it good" but "has it changed", and so the basis of the threshold is not a
quality target but the noise of the measurement itself.

Without a reference the check does not pass. If
`config/calib/check_reference.yaml` is not found, the result is `no_reference` and
the session does not become ready. Saying "fine" silently would be taking an
uncalibrated cell for a calibrated one (the doctrine of common/calibration.py).
"""

from __future__ import annotations

import argparse
import logging
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Optional

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from app import calibrate_hand_eye, calibrate_intrinsics  # noqa: E402
from common import (  # noqa: E402
    calibration,
    factory,
    log,  # noqa: E402
    settings,
)
from driver.base import DriverError, Pose, RobotDriver  # noqa: E402
from driver.camera import Camera  # noqa: E402
from kinematics import frames  # noqa: E402
from skills.gate import Decision  # noqa: E402

_logger = logging.getLogger("app.calibration_check")

STATUS_PASSED = "passed"
STATUS_ERROR_GREW = "error_grew"
STATUS_NO_REFERENCE = "no_reference"
STATUS_MARKER_NOT_SEEN = "marker_not_seen"


@dataclass(frozen=True)
class CheckResult:
    """Result of one check run.

    `passed` is the single field to look at; the rest answers the operator's "why".
    Errors are in mm (the same unit as all tables of §3).
    """

    state: str
    pose_count: int = 0
    measured_pose: int = 0
    errors_mm: tuple[float, ...] = field(default_factory=tuple)
    mean_mm: Optional[float] = None
    worst_mm: Optional[float] = None
    threshold_mm: Optional[float] = None
    duration_s: float = 0.0
    budget_s: float = 0.0

    @property
    def passed(self) -> bool:
        return self.state == STATUS_PASSED

    def lines(self) -> list[tuple[str, str]]:
        """Rows to show on the operator panel (the format of app/screen.py)."""
        prefix = "" if self.passed else "!"
        lines = [
            (f"{prefix}calibration check", self.state),
            ("  poses seen", f"{self.measured_pose} / {self.pose_count}"),
        ]
        if self.mean_mm is not None:
            lines.append(("  mean shift", f"{self.mean_mm:.3f} mm"))
            lines.append(("  worst shift", f"{self.worst_mm:.3f} mm"))
            lines.append(("  limit", f"{self.threshold_mm:.3f} mm"))
        lines.append(("  duration", f"{self.duration_s:.1f} / {self.budget_s:.0f} s"))
        return lines


def check(
    arm: RobotDriver,
    camera: Camera,
    cell_cfg: dict[str, Any],
    reference: Optional[dict] = None,
    gate: Optional[Any] = None,
) -> CheckResult:
    """Goes to the reference poses and measures the drift of the marker.

    If `reference` is not given it is read from disk. Tests give it explicitly:
    calibration files are specific to the machine (.gitignore), and a test depending
    on their presence would give another result on a clean clone.

    `gate` is the operator's way to stop and was added on 2026-09-21. This check runs
    at the start of the session with the panel window open, and the arm goes to six
    poses; during that time the stop key did not work, because the wait was written as
    `while not is_done(): pass`. skills/waiting.py was written exactly to remove that
    pattern, but this copy had been missed.

    Without a gate the behaviour is exactly as before: measurement tools and tests keep
    calling without one.
    """
    check_cfg = settings.get(cell_cfg, "calibration.check")
    budget_s = float(settings.get(check_cfg, "budget_s"))

    reference = reference if reference is not None else calibration.read_check_reference()
    if reference is None:
        log.error(
            _logger, "check_reference_missing",
            reason="run app/calibrate_hand_eye.py --write first",
        )
        return CheckResult(STATUS_NO_REFERENCE, budget_s=budget_s)

    camera_in_flange = calibration.read_hand_eye()
    if camera_in_flange is None:
        # Without the hand-eye measurement the middle of the chain is missing.
        # Falling back to the design value would present an unmeasured mounting
        # as measured.
        log.error(_logger, "hand_eye_file_missing", reason="the middle of the chain is missing")
        return CheckResult(STATUS_NO_REFERENCE, budget_s=budget_s)

    context = _CheckContext.setup(arm, camera, cell_cfg, camera_in_flange, gate)

    start_s = arm.get_state().timestamp_s
    errors_mm: list[float] = []

    try:
        for record in reference["poses"]:
            measured = context.measure(record["camera_pose_in_world"])
            if measured is None:
                continue
            errors_mm.append(
                1000.0 * measured.position_distance_m(record["marker_pose_in_world"])
            )
    finally:
        # The board is not left on the table even if the check fails.
        context.remove_marker()

    duration_s = arm.get_state().timestamp_s - start_s
    pose_count = len(reference["poses"])
    minimum_value = int(settings.get(check_cfg, "min_poses"))

    if len(errors_mm) < minimum_value:
        log.error(
            _logger, "check_marker_not_seen",
            seen=len(errors_mm), minimum_value=minimum_value, requested=pose_count,
        )
        return CheckResult(
            STATUS_MARKER_NOT_SEEN, pose_count=pose_count,
            measured_pose=len(errors_mm), duration_s=duration_s, budget_s=budget_s,
        )

    threshold_mm = (
        1000.0 * float(reference["hand_eye_residual_m"])
        * float(settings.get(check_cfg, "threshold_factor"))
    )
    worst = max(errors_mm)
    result = CheckResult(
        state=STATUS_PASSED if worst <= threshold_mm else STATUS_ERROR_GREW,
        pose_count=pose_count,
        measured_pose=len(errors_mm),
        errors_mm=tuple(round(value, 4) for value in errors_mm),
        mean_mm=round(sum(errors_mm) / len(errors_mm), 4),
        worst_mm=round(worst, 4),
        threshold_mm=round(threshold_mm, 4),
        duration_s=round(duration_s, 2),
        budget_s=budget_s,
    )
    log.event(
        _logger, "calibration_check",
        state=result.state, seen=result.measured_pose, requested=pose_count,
        mean_mm=result.mean_mm, worst_mm=result.worst_mm,
        threshold_mm=result.threshold_mm, duration_s=result.duration_s, budget_s=budget_s,
    )
    if result.duration_s > budget_s:
        # The budget is a requirement (§9: a 60 second routine). If exceeded the
        # check is still valid but the requirement is not met, and the operator
        # should see that.
        log.warning(
            _logger, "check_budget_exceeded", duration_s=result.duration_s, budget_s=budget_s
        )
    return result


# --- measurement context --------------------------------------------------


class _CheckContext:
    """Chain that goes to a pose and measures the world pose of the marker.

    The reason it is a class is not encapsulation but to guarantee structurally that
    reference and check run the same code. Written separately, the smallest difference
    between them (another intrinsics source, another subpixel window) would be
    reported as a false drift in the first session, and the operator would look for a
    fault that is not there.
    """

    def __init__(self, arm, camera, cell_cfg, intrinsics, inner_corners, object_template,
                 camera_in_flange, base_in_world, target=None, gate=None) -> None:
        self._arm = arm
        self._gate = gate
        self._camera = camera
        self._cell_cfg = cell_cfg
        self._intrinsics = intrinsics
        self._inner_corners = inner_corners
        self._object_template = object_template
        self._camera_in_flange = camera_in_flange
        self._base_in_world = base_in_world
        self._target = target

    @classmethod
    def setup(cls, arm, camera, cell_cfg, camera_in_flange, gate=None) -> "_CheckContext":
        intrinsics, _ = calibrate_hand_eye.select_intrinsics(camera)
        target = factory.make_calibration_target(cell_cfg, arm)
        if target is not None:
            # In simulation the scene places the board; in a real cell the operator did.
            target.place(
                _pose_from_settings(settings.get(cell_cfg, "calibration.intrinsics.pose_in_world"))
            )
        calib_cfg = settings.get(cell_cfg, "calibration.intrinsics")
        return cls(
            arm, camera, cell_cfg, intrinsics,
            tuple(settings.get(calib_cfg, "inner_corners")),
            calibration.object_points(calib_cfg),
            camera_in_flange,
            _pose_from_settings(settings.get(cell_cfg, "cell.robot_base_in_world")),
            target,
            gate,
        )

    def remove_marker(self) -> None:
        """Takes the board off the table.

        In a real cell the operator does this and has to when the check is over; in
        simulation with nobody to lift it, the board stayed on the table and the
        detector saw it as false blobs (measured: the operator screen showed 10 blobs
        not in the model). This is exactly where the simulation has to imitate reality:
        with the board left there, a degradation that does not exist in a real cell is
        measured.
        """
        if self._target is not None:
            self._target.remove_part()

    def _wait(self) -> bool:
        """Waits until the motion ends; returns False if the operator stops.

        The pattern of `skills/waiting.wait_for_motion`. That function needs a `Cell`
        and there is none here (this is a calibration tool, not the skill layer), so the
        same decision is built here.

        The arm is stopped here, not in the caller: nothing may come between the key
        press and the arm stopping.
        """
        while not self._arm.is_done():
            if self._gate is None:
                continue
            if self._gate.poll() is not Decision.CONTINUE:
                self._arm.stop()
                return False
        return True

    def measure(self, camera_pose_in_world: Pose) -> Optional[Pose]:
        """Measures the world pose of the marker from one pose; None if not visible."""
        try:
            self._arm.move_to_pose(
                calibrate_intrinsics._tip_pose_in_base(camera_pose_in_world, self._cell_cfg)
            )
        except DriverError:
            return None
        # Not a busy loop: skills/waiting.py was written to remove exactly this
        # pattern but this copy had been missed. It matters here: the check runs at
        # the start of the session with the panel window open (app/panel.py), and
        # while the arm went to six poses the operator's stop key did not work.
        # Without a gate the behaviour stays exactly as before.
        if not self._wait():
            return None

        # Pose and image are taken at the same moment; with a gap the chain drifts.
        flange_in_base = self._arm.get_state().flange_pose_in_robot_base
        gray = cv2.cvtColor(self._camera.capture_frame().color, cv2.COLOR_BGR2GRAY)
        was_found, corners = cv2.findChessboardCorners(gray, self._inner_corners, None)
        if not was_found:
            return None

        corners = cv2.cornerSubPix(
            gray, corners, calibrate_intrinsics._SUBPIXEL_WINDOW, (-1, -1),
            calibrate_intrinsics._SUBPIXEL_CRITERIA,
        )
        solution = calibrate_hand_eye.board_pose_in_camera(
            self._object_template, corners, self._intrinsics
        )
        if solution is None:
            return None

        # The chain: base(setting) · flange(arm) · camera(hand_eye.yaml) · marker(solvePnP)
        marker_in_camera = frames.from_matrix(solution[0], np.asarray(solution[1]).ravel())
        flange_in_world = frames.compose(self._base_in_world, flange_in_base)
        camera_in_world = frames.compose(flange_in_world, self._camera_in_flange)
        return frames.compose(camera_in_world, marker_in_camera)


# --- producing the reference ----------------------------------------------


def check_poses(cell_cfg: dict[str, Any]) -> list[Pose]:
    """Camera poses the check will use: a subset of the calibration poses.

    They are picked at equal spacing from the calibration list: taking the first N
    would give them all from the same azimuth/distance region, and the check would see
    a drift only in one corner of the arm.

    The pose count comes from the 60 second budget (config/cell.yaml
    calibration.check.pose_count), and that number was determined by measurement.
    """
    calib_cfg = settings.get(cell_cfg, "calibration.intrinsics")
    board_pose = _pose_from_settings(settings.get(calib_cfg, "pose_in_world"))
    all_items = calibrate_intrinsics.camera_poses(calib_cfg, board_pose, cell_cfg)
    requested = int(settings.get(cell_cfg, "calibration.check.pose_count"))
    if requested >= len(all_items):
        return all_items
    step = len(all_items) / requested
    return [all_items[int(order * step)] for order in range(requested)]


def make_reference(
    arm: RobotDriver,
    camera: Camera,
    cell_cfg: dict[str, Any],
    camera_in_flange: Pose,
) -> list[dict]:
    """Measures the reference the check compares against, on calibration day.

    It is produced with the check's own measurement chain (`_CheckContext`). This is
    not a convenience but a requirement: computed another way, the difference between
    the two ways would be reported as "drift" in the first session.

    A pose where the marker is not seen does not go into the reference. If it did, the
    check would try that pose every session, fail to see it and inflate the "marker not
    seen" count.
    """
    context = _CheckContext.setup(arm, camera, cell_cfg, camera_in_flange)
    records: list[dict] = []
    try:
        for camera_pose in check_poses(cell_cfg):
            measured = context.measure(camera_pose)
            if measured is None:
                continue
            records.append(
                {"camera_pose_in_world": camera_pose, "marker_pose_in_world": measured}
            )
    finally:
        context.remove_marker()
    log.event(
        _logger, "check_reference_measured",
        requested=int(settings.get(cell_cfg, "calibration.check.pose_count")),
        saved_items=len(records),
    )
    return records


def _pose_from_settings(section: dict[str, Any]) -> Pose:
    return Pose.from_rpy(settings.get(section, "position_m"), settings.get(section, "rpy_rad"))


# --- script ---------------------------------------------------------------


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="Calibration check at the start of a session (§9)"
    )
    parser.add_argument("--gui", action="store_true", help="open a window")
    options = parser.parse_args(argv)

    robot_cfg = settings.load("robot.yaml")
    cell_cfg = settings.load("cell.yaml")
    log.setup(settings.get(cell_cfg, "log"))
    cell_cfg["simulation"]["gui"] = options.gui
    cell_cfg["simulation"]["real_time"] = options.gui

    arm = factory.make_robot_driver(robot_cfg, cell_cfg)
    arm.connect()
    camera = factory.make_camera(cell_cfg, arm)
    camera.connect()
    try:
        result = check(arm, camera, cell_cfg)
    finally:
        camera.disconnect()
        arm.disconnect()

    return 0 if result.passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
