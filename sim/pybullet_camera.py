"""PyBullet implementation of the Camera interface: a virtual camera.

It exists so that vision work can proceed before the hardware arrives
(PROJECT.md §8, step 5).

The camera frame follows OpenCV: +Z along the view, +X right, +Y down. That way
the detector works with the same assumption on a real camera later.
"""

from __future__ import annotations

import logging
import math
import time
from typing import Any

import numpy as np
import pybullet as pb
from pybullet_utils import bullet_client

from common import log, settings
from driver.base import DriverError, Pose, RobotDriver
from driver.camera import Camera, Frame, Intrinsics
from kinematics import frames

_logger = logging.getLogger(__name__)

_MODE_FIXED = "fixed"
_MODE_ON_TIP = "on_tip"
_RENDERER_TINY = "tiny"
_RENDERER_OPENGL = "opengl"


class PyBulletCamera(Camera):
    """Virtual camera inside the simulation.

    It works in two modes:
      - fixed: stays at the pose given in the world
      - on_tip: follows the robot tip pose on every frame

    In 'on_tip' mode the arm is accessed through the RobotDriver interface, not the
    concrete class; the camera does not know which driver is underneath.
    """

    def __init__(
        self,
        cell_cfg: dict[str, Any],
        client: bullet_client.BulletClient,
        arm: RobotDriver | None = None,
    ) -> None:
        self._cell_cfg = cell_cfg
        self._client = client
        self._arm = arm
        self._is_open = False

        self._mode = str(settings.get(cell_cfg, "camera.mode"))
        if self._mode not in (_MODE_FIXED, _MODE_ON_TIP):
            raise DriverError(f"unknown camera mode: {self._mode}")
        if self._mode == _MODE_ON_TIP and arm is None:
            raise DriverError("a camera in on_tip mode needs a RobotDriver")

        self._width = int(settings.get(cell_cfg, "camera.resolution.width"))
        self._height = int(settings.get(cell_cfg, "camera.resolution.height"))
        self._fov_deg = float(
            settings.get(cell_cfg, "camera.vertical_fov_deg")
        )
        self._near_m = float(settings.get(cell_cfg, "camera.near_plane_m"))
        self._far_m = float(settings.get(cell_cfg, "camera.far_plane_m"))
        self._with_depth = bool(settings.get(cell_cfg, "camera.with_depth"))
        self._renderer = self._resolve_renderer(
            str(settings.get(cell_cfg, "camera.renderer"))
        )

    # --- life cycle ------------------------------------------------------

    def connect(self) -> None:
        self._is_open = True
        log.event(
            _logger,
            "camera_connected",
            name=settings.get(self._cell_cfg, "camera.name"),
            mode=self._mode,
            width=self._width,
            height=self._height,
        )

    def disconnect(self) -> None:
        self._is_open = False
        log.event(_logger, "camera_disconnected", name=settings.get(self._cell_cfg, "camera.name"))

    # --- data ------------------------------------------------------------

    def intrinsics_of(self) -> Intrinsics:
        """Intrinsics are derived from the field of view and resolution.

        Rendering and intrinsics come from the same settings, so the two are consistent
        by definition. The simulation is an ideal pinhole, so distortion is zero.
        """
        focal_y = (self._height / 2.0) / math.tan(
            math.radians(self._fov_deg) / 2.0
        )
        # The principal point is not at the ideal centre: there is a measured shift
        # from the row layout of the renderer (see the note in cell.yaml). The shift
        # is applied here because this is the layer that knows how the renderer
        # behaves; the projection maths and the detector stay unaware of it.
        offset_u, offset_v = settings.get(self._cell_cfg, "camera.principal_point_offset_px")
        return Intrinsics(
            fx=focal_y,  # square pixels assumed
            fy=focal_y,
            cx=self._width / 2.0 + float(offset_u),
            cy=self._height / 2.0 + float(offset_v),
            width=self._width,
            height=self._height,
            distortion=(0.0, 0.0, 0.0, 0.0, 0.0),
        )

    def get_pose_in_world(self) -> Pose:
        """Pose of the camera in the world frame.

        In simulation it is known exactly: from the settings file in fixed mode, from
        the current arm state in on_tip mode. On a real camera the same value comes
        from hand-eye calibration; the interface stays the same.
        """
        if self._mode == _MODE_FIXED:
            return self._pose_from_settings(
                settings.get(self._cell_cfg, "camera.fixed.pose_in_world")
            )

        # 'on_tip': the flange pose comes in the robot base frame, is taken into
        # the world, and then the bracket offset is added.
        #
        # The offset is relative to the flange, not the tool tip. The bracket is
        # bolted to the flange, so changing the tool does not move the camera. This
        # code was once chained to the tool tip, and then a settings change such as
        # lengthening the screwdriver bit from 60 mm to 200 mm also moved the camera
        # by 140 mm, although the real bracket stays put.
        assert self._arm is not None
        flange_pose_in_world = frames.compose(
            self._robot_base_in_world(),
            self._arm.get_state().flange_pose_in_robot_base,
        )
        offset_in_flange_frame = self._pose_from_settings(
            settings.get(self._cell_cfg, "camera.on_tip.offset_in_flange_frame")
        )
        return frames.compose(flange_pose_in_world, offset_in_flange_frame)

    def capture_frame(self) -> Frame:
        if not self._is_open:
            raise DriverError("camera is not connected; call connect() first")

        # Pose and image are taken at the same moment; if they drift apart while
        # the arm is moving, the world coordinates shift.
        camera_pose_in_world = self.get_pose_in_world()
        view_matrix = self._view_matrix(camera_pose_in_world)
        projection_matrix = self._client.computeProjectionMatrixFOV(
            fov=self._fov_deg,
            aspect=self._width / self._height,
            nearVal=self._near_m,
            farVal=self._far_m,
        )

        _, _, color_rgba, depth_buffer, _ = self._client.getCameraImage(
            width=self._width,
            height=self._height,
            viewMatrix=view_matrix,
            projectionMatrix=projection_matrix,
            renderer=self._renderer,
        )

        color = np.reshape(
            np.asarray(color_rgba, dtype=np.uint8),
            (self._height, self._width, 4),
        )
        color_bgr = np.ascontiguousarray(color[:, :, [2, 1, 0]])  # RGBA -> BGR

        depth_m = None
        if self._with_depth:
            depth_m = self._depth_to_metres(depth_buffer)

        return Frame(
            color=color_bgr,
            depth_m=depth_m,
            timestamp_s=self._timestamp_s(),
        )

    # --- internal helpers -------------------------------------------------

    def _view_matrix(self, camera_pose_in_world: Pose) -> list[float]:
        """Builds the PyBullet view matrix from the camera pose.

        The camera frame follows OpenCV (+Z view, +Y down), while PyBullet wants an
        eye, target and up vector. The columns of the rotation matrix give them.
        """
        _, down, forward = frames.axes(camera_pose_in_world)

        eye_position = camera_pose_in_world.position_m
        target = tuple(g + i for g, i in zip(eye_position, forward))
        up = tuple(-component for component in down)
        return self._client.computeViewMatrix(
            cameraEyePosition=eye_position,
            cameraTargetPosition=target,
            cameraUpVector=up,
        )

    def _depth_to_metres(self, depth_buffer: Any) -> np.ndarray:
        """Converts the OpenGL depth buffer to metres."""
        buffer = np.reshape(
            np.asarray(depth_buffer, dtype=np.float32),
            (self._height, self._width),
        )
        near, far = self._near_m, self._far_m
        return (far * near) / (far - (far - near) * buffer)

    def _timestamp_s(self) -> float:
        """Frame time.

        If an arm is given its simulation time is used, so the image and the robot
        state can be compared on the same time base. Without an arm the camera's own
        monotonic clock is used.
        """
        if self._arm is not None:
            return self._arm.get_state().timestamp_s
        return time.monotonic()

    def _robot_base_in_world(self) -> Pose:
        return self._pose_from_settings(settings.get(self._cell_cfg, "cell.robot_base_in_world"))

    @staticmethod
    def _pose_from_settings(pose_cfg: dict[str, Any]) -> Pose:
        return Pose.from_rpy(
            settings.get(pose_cfg, "position_m"), settings.get(pose_cfg, "rpy_rad")
        )

    @staticmethod
    def _resolve_renderer(name: str) -> int:
        if name == _RENDERER_TINY:
            return pb.ER_TINY_RENDERER
        if name == _RENDERER_OPENGL:
            return pb.ER_BULLET_HARDWARE_OPENGL
        raise DriverError(f"unknown camera renderer: {name}")
