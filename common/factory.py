"""The one place where concrete implementations are chosen.

Upper layers never import a name like sim.pybullet_driver; they get an object
of the abstract type from here. This is what changes when the real arm
arrives: the 'driver.kind' value in cell.yaml and the mapping below.

It is the code form of the architecture criterion in PROJECT.md §3: the same
application code runs on the simulator and on the real arm, with only the
settings file changed.
"""

from __future__ import annotations

from typing import TYPE_CHECKING, Any, Optional

from common import settings
from driver.base import DriverError, Pose, RobotDriver
from driver.camera import Camera
from vision.detector import Detector

if TYPE_CHECKING:  # only for type checking; pybullet is not loaded at run time
    from sim.scene import Chessboard, PartScene

_KIND_SIM = "sim"
_KIND_PHONE = "phone"
_KIND_PLATE_OPENCV = "plate_opencv"


def make_robot_driver(
    robot_cfg: dict[str, Any],
    cell_cfg: dict[str, Any],
) -> RobotDriver:
    """Builds (without connecting) the robot driver named in the settings file."""
    kind = str(settings.get(cell_cfg, "driver.kind"))
    if kind == _KIND_SIM:
        # The import happens here: pybullet may not be installed on real
        # hardware, and the sim implementation must not be loaded at all.
        from sim.pybullet_driver import PyBulletDriver

        driver: RobotDriver = PyBulletDriver(robot_cfg, cell_cfg)
    else:
        raise DriverError(f"unknown driver type: {kind}")

    _attach_tool(driver, cell_cfg)
    return driver


# Tool tip coincides with the flange: the offset when no tool is declared.
_NO_OFFSET = Pose(position_m=(0.0, 0.0, 0.0), orientation_quat=(0.0, 0.0, 0.0, 1.0))


def tool_offset(cell_cfg: dict[str, Any]) -> Pose:
    """Tool tip offset of the tool mounted on the flange, in the flange frame.

    Without a `tool` section the offset is zero, so the tip coincides with the
    flange. The default is deliberate: calibration and measurement tools must be
    able to run with a bare arm.

    It is needed outside the driver too, and this is the only source. Any tool
    that turns the pose of something bolted to the flange (the camera bracket)
    into a tip target for the arm needs this offset, for example
    app/calibrate_intrinsics.py. If it were read in a second place, the day the
    tool changed one would be updated and the other forgotten, and the
    difference is a silent shift of 60 mm.
    """
    tool_path = settings.if_present(cell_cfg, "tool.definition_file")
    if tool_path is None:
        return _NO_OFFSET
    offset = settings.get(settings.load(str(tool_path)), "tool.tip_offset")
    return Pose.from_rpy(settings.get(offset, "position_m"), settings.get(offset, "rpy_rad"))


def _attach_tool(driver: RobotDriver, cell_cfg: dict[str, Any]) -> None:
    """Tells the driver the tip offset of the tool mounted on the flange.

    The tool belongs here, not in robot.yaml. A screwdriver bit is not a property
    of the robot; the same arm may carry a suction cup tomorrow. cell.yaml says
    which tool is mounted, config/tools/*.yaml holds its dimensions, and the
    driver knows neither: it only applies the offset it is given (PROJECT.md §4).
    """
    driver.set_tip_offset(tool_offset(cell_cfg))


def make_part_scene(
    cell_cfg: dict[str, Any],
    arm: RobotDriver,
) -> Optional["PartScene"]:
    """Builds the object that places the part in the scene (simulation only).

    In a real cell the operator puts the part on the table; there is no software
    counterpart and None is returned. Callers expect None, so the same
    application code runs in both environments.

    The returned object also knows the ground truth hole positions, against which
    the detector error is measured (PROJECT.md §3).
    """
    if str(settings.get(cell_cfg, "driver.kind")) != _KIND_SIM:
        return None

    from sim.pybullet_driver import PyBulletDriver
    from sim.scene import PartScene

    if not isinstance(arm, PyBulletDriver):
        raise DriverError("the part scene needs a sim driver sharing the same simulation")

    part_cfg = settings.load(settings.get(cell_cfg, "cell.part.definition_file"))
    return PartScene(part_cfg, cell_cfg, arm.client())


def make_calibration_target(
    cell_cfg: dict[str, Any],
    arm: RobotDriver,
) -> Optional["Chessboard"]:
    """Builds the object that places the calibration board (simulation only).

    In a real cell the operator puts the board on the table and None is returned.
    The calibration tool runs the same code in both environments; only the origin
    of the board differs (same pattern as make_part_scene).
    """
    if str(settings.get(cell_cfg, "driver.kind")) != _KIND_SIM:
        return None

    from sim.pybullet_driver import PyBulletDriver
    from sim.scene import Chessboard

    if not isinstance(arm, PyBulletDriver):
        raise DriverError(
            "the calibration target needs a sim driver sharing the same simulation"
        )

    return Chessboard(settings.get(cell_cfg, "calibration.intrinsics"), arm.client())


def make_camera(
    cell_cfg: dict[str, Any],
    arm: RobotDriver | None = None,
) -> Camera:
    """Builds (without connecting) the camera named in the settings file.

    The virtual camera in 'on_tip' mode needs the arm to read the tip pose; the
    arm is passed as the abstract type.
    """
    kind = str(settings.get(cell_cfg, "camera_driver.kind"))
    if kind == _KIND_SIM:
        from sim.pybullet_camera import PyBulletCamera
        from sim.pybullet_driver import PyBulletDriver

        if not isinstance(arm, PyBulletDriver):
            raise DriverError(
                "the virtual camera needs a sim driver sharing the same simulation"
            )
        return PyBulletCamera(cell_cfg, arm.client(), arm)
    if kind == _KIND_PHONE:
        # Fixed on a tripod, not attached to the arm: no arm needed.
        from driver.phone_camera import PhoneCamera

        return PhoneCamera(cell_cfg)
    raise DriverError(f"unknown camera type: {kind}")


def make_detector(
    vision_cfg: dict[str, Any],
    part_cfg: dict[str, Any],
    cell_cfg: dict[str, Any],
) -> Detector:
    """Builds the detector named in the settings file.

    The upper layer does not know which algorithm is connected. Adding a learned
    detector changes only the kind value in vision.yaml and the mapping below.

    All three settings are needed: how to look (vision), what to look for (part)
    and on which plane (cell.work_surface_height_m).
    """
    kind = str(settings.get(vision_cfg, "detector.kind"))
    if kind == _KIND_PLATE_OPENCV:
        from vision.plate_detector import PlateDetector

        return PlateDetector(vision_cfg, part_cfg, cell_cfg)
    raise DriverError(f"unknown detector type: {kind}")
