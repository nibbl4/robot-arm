"""The context skills work in: arm, camera, detector, model and frames.

Instead of passing six objects and three settings dictionaries to every skill,
one context is given. The real gain is not the parameter count but that the
frame conversion lives in one place (PROJECT.md §4: "Transforms are kept in one
central place").

Why the conversion is here: the detector produces coordinates in the world
frame, while the driver wants a pose in the robot base frame. The skill layer
translates between them; the detector does not know the robot and the driver
does not know the part.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Optional

from common import settings
from common.part_model import PartModel
from driver.base import Pose, RobotDriver
from driver.camera import Camera
from kinematics import frames
from skills.gate import AutoGate, OperatorGate
from skills.guard import Guard
from vision.detector import Detector


@dataclass
class Cell:
    """Everything needed to run one cycle."""

    arm: RobotDriver
    camera: Optional[Camera]
    detector: Optional[Detector]
    model: Optional[PartModel]
    robot_cfg: dict[str, Any]
    cell_cfg: dict[str, Any]
    vision_cfg: dict[str, Any]

    # Collision guard (phase 10 step 3). It builds itself from settings; without
    # a `collision` section it stays None and skills run unguarded, so that
    # tests do not have to build one by hand. None is not silent:
    # skills/motion.py knows it is running unguarded and behaves accordingly.
    guard: Optional["Guard"] = None

    # Operator gate (phase 11). If None, an AutoGate is installed: it never
    # blocks and never stops, so a cell without a gate behaves exactly as
    # before. app/scenario.py, CI and the tests run this way; in a windowed run
    # app/panel.py supplies its own gate.
    gate: Optional["OperatorGate"] = None

    # Pose of the part from the fit, not the true pose the simulation knows.
    # The cycle writes it after every scan (skills/cycle.py).
    part_pose_in_world: Optional[Pose] = None

    def __post_init__(self) -> None:
        if self.guard is None:
            self.guard = Guard.from_settings(self.robot_cfg, self.cell_cfg)
        if self.gate is None:
            self.gate = AutoGate()

    def report_part(self, part_pose_in_world: Optional[Pose]) -> None:
        """Passes the part pose found by the fit on to the guard.

        The pose arrives in the world frame (the detector's) and is given to the guard
        in the base frame (the model's). Doing the conversion here is why Cell exists
        (module description).
        """
        self.part_pose_in_world = part_pose_in_world
        if self.guard is None:
            return
        self.guard.report_part(
            self.world_to_base(part_pose_in_world) if part_pose_in_world else None,
            self.model.body_size_m if self.model is not None else None,
            self.model,
        )

    def robot_base_in_world(self) -> Pose:
        record = settings.get(self.cell_cfg, "cell.robot_base_in_world")
        return Pose.from_rpy(settings.get(record, "position_m"), settings.get(record, "rpy_rad"))

    def world_to_base(self, pose_in_world: Pose) -> Pose:
        return frames.express_in_frame(pose_in_world, self.robot_base_in_world())

    def base_to_world(self, pose_in_robot_base: Pose) -> Pose:
        return frames.compose(self.robot_base_in_world(), pose_in_robot_base)

    def tip_pose_in_world(self) -> Pose:
        """Actual pose of the tool tip in the world frame.

        Not the commanded target but where the arm really is. The difference between
        the two is the accuracy of the arm, which is what gets measured.
        """
        return self.base_to_world(self.arm.get_state().tip_pose_in_robot_base)
