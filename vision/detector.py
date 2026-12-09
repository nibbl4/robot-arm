"""Detector interface: produces a list of objects from an image.

Two rules shape this interface (PROJECT.md §4):

  1. The detector returns world coordinates, not pixels. Detection has no pixel
     field. The upper layer never sees the image and works with coordinates.
  2. Vision code does not know the robot. Detection has no "then the arm should
     go there"; ordering and motion decisions belong to the skill layer.

find() takes a frame and parameters, not a camera object. So the detector can be
tested with saved images without opening the simulator, and the same detector
works with the virtual and the real camera.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import Any, Mapping, Sequence

from driver.base import Pose
from driver.camera import Frame, Intrinsics

# Detection kinds. A new part family may bring new kinds; existing ones do not
# change.
KIND_PART = "part"
KIND_HOLE = "hole"

# Hole states (PROJECT.md §2, step 3).
STATE_EMPTY = "empty"
STATE_FILLED = "filled"
STATE_FAULTY = "faulty"


class DetectorError(Exception):
    """The image could not be processed or information needed for detection is missing."""


@dataclass(frozen=True)
class Detection:
    """A single object found in the image.

    pose_in_world: pose of the object in the world frame. For holes the centre of
        the hole mouth, for the plate its centre and angle.
    confidence: 0..1. Detections below the threshold are dropped by the upper
        layer; the threshold is in the settings file, not here.
    attributes: extra information specific to the kind, such as 'state'
        (empty|filled|faulty) and 'diameter_m' for a hole, or the hole count for the
        plate. Being a dictionary is deliberate: when a new part kind brings a new
        field, the interface does not change.
    """

    kind: str
    pose_in_world: Pose
    confidence: float
    attributes: Mapping[str, Any] = field(default_factory=dict)

    def state(self) -> str:
        """State of a hole detection. Counts as 'faulty' if not given.

        A detector that takes a hole it cannot classify for 'empty' sends the arm to a
        filled hole. An unknown state is rounded to the safe side.
        """
        return str(self.attributes.get("status", STATE_FAULTY))


class Detector(ABC):
    """Component that produces a list of objects from an image.

    Implementations: classical OpenCV, template matching, learning based. The upper
    layer does not know which is connected; the settings file chooses.
    """

    @abstractmethod
    def find(
        self,
        frame: Frame,
        intrinsics_of: Intrinsics,
        camera_pose_in_world: Pose,
    ) -> Sequence[Detection]:
        """Finds the objects in the frame and returns them in world coordinates.

        camera_pose_in_world must be the pose taken at the same moment as this frame;
        with a camera on the tip, a pose asked later while the arm is moving does not
        match the image and the detections shift.

        If no object is found an empty list is returned, which is not an error but an
        ordinary result (the table may be empty). If the image cannot be processed,
        DetectorError is raised.

        The returned list is not ordered; ordering is the job of the skill layer.
        """
