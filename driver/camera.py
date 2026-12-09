"""Camera interface: virtual, USB and industrial cameras follow the same contract.

The image processing layer does not know which camera is connected, so a
detector written against the simulation runs unchanged on a real camera.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass

import numpy as np

from driver.base import Pose


@dataclass(frozen=True)
class Intrinsics:
    """Intrinsic parameters of the camera (pinhole model).

    Focal lengths and the principal point are in pixels. Distortion coefficients
    are in OpenCV order (k1, k2, p1, p2, k3); all zero for an ideal camera.
    """

    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int
    distortion: tuple[float, ...]

    def matrix(self) -> np.ndarray:
        """The 3x3 camera matrix K that OpenCV expects."""
        return np.array(
            [
                [self.fx, 0.0, self.cx],
                [0.0, self.fy, self.cy],
                [0.0, 0.0, 1.0],
            ],
            dtype=np.float64,
        )

    def distortion_array(self) -> np.ndarray:
        """The distortion coefficient array that OpenCV expects."""
        return np.array(self.distortion, dtype=np.float64)


@dataclass(frozen=True)
class Frame:
    """One image frame.

    color: (height, width, 3) uint8, BGR channel order as in OpenCV, so
          cv2.imshow and cv2.imwrite can be used directly.
    depth_m: (height, width) float32, in metres. None for a camera without depth;
          the upper layer must expect None.
    timestamp_s: when the frame was taken, in seconds of the camera's time base.
    """

    color: np.ndarray
    depth_m: np.ndarray | None
    timestamp_s: float


class Camera(ABC):
    """Camera driver interface.

    Typical use::

        with camera:
            frame = camera.capture_frame()
            K = camera.intrinsics_of().matrix()
    """

    @abstractmethod
    def connect(self) -> None:
        """Opens the camera. Not an error if it is already open."""

    @abstractmethod
    def disconnect(self) -> None:
        """Closes the camera and releases resources."""

    def __enter__(self) -> "Camera":
        self.connect()
        return self

    def __exit__(self, *_) -> None:
        self.disconnect()

    @abstractmethod
    def capture_frame(self) -> Frame:
        """Returns a single frame.

        Raises a DriverError subclass if the camera is not connected.
        """

    @abstractmethod
    def intrinsics_of(self) -> Intrinsics:
        """Returns the intrinsic parameters of the camera.

        The values come from calibration (real camera) or from the field of view and
        resolution in the settings file (virtual camera), not from constants in code.
        """

    @abstractmethod
    def get_pose_in_world(self) -> Pose:
        """Extrinsic parameters of the camera: its pose in the world frame.

        The detector has to return world coordinates, not pixels (PROJECT.md §4), so
        this is an inseparable part of the interface. The intrinsics give the
        direction of a ray in the camera frame; this pose takes it into the world.

        The camera frame follows OpenCV: +X right, +Y down, +Z along the view.

        Where the value comes from depends on the implementation, the contract does
        not:
          - virtual camera: known exactly from the simulation
          - real fixed camera: read from the calibration file
          - real camera on the tip: the mounting offset found by calibration,
            combined with the current robot state

        For a camera on the tip the value depends on the arm: it reflects the robot
        state at the moment of the call. When a frame is taken into the world, the pose
        read at the same moment as the frame must be used; a pose asked for later,
        while the arm is moving, does not match the image.
        """
