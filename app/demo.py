"""Demo of the simulation skeleton.

Builds the scene, sends the arm to the poses in the settings file in turn and shows
the virtual camera image in a second window.

There is not a single constant coordinate, tolerance or duration in this file; all
are in config/cell.yaml. No concrete driver class appears either: objects are taken
from the factory as abstract types. The goal is that this file does not change when
moving to the second implementation (PROJECT.md §16).
"""

from __future__ import annotations

import logging
import sys
from pathlib import Path
from typing import Any

import cv2

# Run directly as "python app/demo.py", the repository root is not on the import
# path; it is added here. "python -m app.demo" works too.
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from common import (  # noqa: E402
    factory,
    log,  # noqa: E402
    settings,
)
from driver.base import DriverError, Pose, RobotDriver, StatusCode  # noqa: E402
from driver.camera import Camera  # noqa: E402

_logger = logging.getLogger("app.demo")

# Key name -> OpenCV code. Not a setting value but a table of names.
_SPECIAL_KEYS = {"esc": 27}

_KIND_JOINT = "joint"
_KIND_POSE = "pose"
_KIND_LINEAR = "linear"


def main() -> int:
    robot_cfg = settings.load("robot.yaml")
    cell_cfg = settings.load("cell.yaml")
    log.setup(settings.get(cell_cfg, "log"))

    arm = factory.make_robot_driver(robot_cfg, cell_cfg)
    arm.connect()
    camera = factory.make_camera(cell_cfg, arm)
    camera.connect()

    # In simulation we put the part into the scene; in a real cell the operator
    # does and the factory returns None. On every run the part is put at a pose
    # chosen from the ranges in the settings file: the fixtureless scenario itself.
    part_scene = factory.make_part_scene(cell_cfg, arm)
    if part_scene is not None:
        part_scene.place()

    window_name = str(settings.get(cell_cfg, "demo.window_name"))
    exit_codes = _exit_codes(settings.get(cell_cfg, "demo.exit_keys"))
    wait_s = float(settings.get(cell_cfg, "demo.pose_wait_s"))

    log.event(
        _logger,
        "demo_started",
        pose_count=len(settings.get(cell_cfg, "demo.poses")),
        camera_mode=settings.get(cell_cfg, "camera.mode"),
    )

    try:
        for order, pose_cfg in enumerate(settings.get(cell_cfg, "demo.poses"), start=1):
            if not _go_to_pose(arm, camera, pose_cfg, order, window_name, exit_codes):
                break
            if not _wait(arm, camera, wait_s, window_name, exit_codes):
                break
    except DriverError as error_of:
        log.error(_logger, (
            "demo_interrupted"
        ), reason=type(error_of).__name__, message=str(error_of))
        return 1
    finally:
        camera.disconnect()
        arm.disconnect()
        cv2.destroyAllWindows()

    log.event(_logger, "demo_done")
    return 0


def _go_to_pose(
    arm: RobotDriver,
    camera: Camera,
    pose_cfg: dict[str, Any],
    order: int,
    window_name: str,
    exit_codes: set[int],
) -> bool:
    """Goes to a target and keeps showing the camera until it arrives.

    Returns False if the user pressed the exit key.
    """
    name = str(settings.get(pose_cfg, "name"))
    kind = str(settings.get(pose_cfg, "kind"))
    log.event(_logger, "pose_started", order=order, name=name, kind=kind)

    if kind == _KIND_JOINT:
        arm.move_joints(settings.get(pose_cfg, "joint_angles_rad"))
    elif kind in (_KIND_POSE, _KIND_LINEAR):
        target_pose_in_robot_base = Pose.from_rpy(
            settings.get(pose_cfg, "position_m"), settings.get(pose_cfg, "rpy_rad")
        )
        if kind == _KIND_POSE:
            arm.move_to_pose(target_pose_in_robot_base)
        else:
            arm.move_linear(target_pose_in_robot_base)
    else:
        raise DriverError(f"unknown demo pose type: {kind}")

    start_s = arm.get_state().timestamp_s
    while not arm.is_done():
        if not _show_frame(camera, window_name, exit_codes):
            arm.stop()
            return False

    state = arm.get_state()
    measurement = {
        "order": order,
        "name": name,
        "status": state.state.value,
        "duration_s": state.timestamp_s - start_s,
        "tip_position_in_robot_base_m": state.tip_pose_in_robot_base.position_m,
    }
    if state.state is StatusCode.READY:
        log.event(_logger, "pose_done", **measurement)
    else:
        log.warning(_logger, "pose_failed", **measurement)
    return True


def _wait(
    arm: RobotDriver,
    camera: Camera,
    duration_s: float,
    window_name: str,
    exit_codes: set[int],
) -> bool:
    """Waits between poses; simulation and image keep flowing meanwhile."""
    start_s = arm.get_state().timestamp_s
    while arm.get_state().timestamp_s - start_s < duration_s:
        if not _show_frame(camera, window_name, exit_codes):
            return False
    return True


def _show_frame(camera: Camera, window_name: str, exit_codes: set[int]) -> bool:
    """Grabs one frame and shows it. Returns False if the exit key was pressed."""
    frame = camera.capture_frame()
    cv2.imshow(window_name, frame.color)
    # Without waitKey the window is not drawn; the 1 ms wait runs the event loop.
    button = cv2.waitKey(1) & 0xFF
    if button in exit_codes:
        log.event(_logger, "quit_by_user", button=button)
        return False
    return True


def _exit_codes(key_names: list[str]) -> set[int]:
    return {_SPECIAL_KEYS.get(str(name).lower(), ord(str(name)[:1])) for name in key_names}


if __name__ == "__main__":
    sys.exit(main())
