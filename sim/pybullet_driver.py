"""PyBullet implementation of the RobotDriver interface.

Upper layers do not know this class directly; it is obtained through
common.factory. No simulator specific concept (step count, body id) leaks into
the interface.

Simulation steps are advanced inside the driver when get_state() and is_done()
are called. That way the application layer never has to call something like
"advance the simulation by one step", which only means something in
simulation.
"""

from __future__ import annotations

import logging
import math
import time
from typing import Any, Sequence

import pybullet as pb
import pybullet_data
from pybullet_utils import bullet_client

from common import log, settings
from driver import base as driver_base
from driver.base import (
    DriverError,
    IKUnsolvable,
    LimitViolation,
    Pose,
    RobotDriver,
    RobotState,
    StatusCode,
)
from kinematics import analytic, frames

_logger = logging.getLogger(__name__)

# URDF source names -> how to resolve them. A table of names, not a setting.
_SOURCE_PYBULLET_DATA = "pybullet_data"
_SOURCE_REPO = "repo"


class PyBulletDriver(RobotDriver):
    """The arm as implemented in simulation.

    The constructor takes parsed settings dictionaries (not file paths), so tests
    can change settings in memory and build the driver.
    """

    def __init__(self, robot_cfg: dict[str, Any], cell_cfg: dict[str, Any]) -> None:
        self._robot_cfg = robot_cfg
        self._cell_cfg = cell_cfg

        self._client: bullet_client.BulletClient | None = None
        self._robot_id: int | None = None

        # Kinematic twin: a second, invisible simulation kept only for forward and
        # inverse kinematics. Computing requires teleporting the arm into the
        # solution posture for a moment; done in the live scene that would disturb
        # the physics and make the arm jitter in the GUI. With the twin the live
        # scene is never touched.
        self._kinematic_client: bullet_client.BulletClient | None = None
        self._kinematic_robot: int | None = None
        self._joint_indices: list[int] = []
        self._joint_names: list[str] = []
        self._joint_is_revolute: list[bool] = []
        self._tip_link_index: int = -1

        # Limits are read from the URDF on connect and tightened by the settings.
        self._lower_limits_rad: list[float] = []
        self._upper_limits_rad: list[float] = []
        self._max_speeds_rad_s: list[float] = []
        self._max_forces: list[float] = []
        self._box_ids: dict[str, int] = {}

        self._state = StatusCode.OFF
        self._sim_time_s = 0.0
        self._sim_step_s = float(settings.get(cell_cfg, "simulation.sim_step_s"))
        self._real_time = bool(settings.get(cell_cfg, "simulation.real_time"))
        self._last_wall_clock_s: float | None = None

        # State of the active motion command.
        self._target_joint_angles_rad: list[float] | None = None
        self._target_pose_in_robot_base: Pose | None = None

        # Cartesian path: the waypoints produced by move_linear and their progress
        # over time. The path is consumed according to simulation time, not the
        # polling rate, so the motion takes the same time even if the camera draws
        # slowly.
        self._path: list[Pose] = []
        self._path_index = 0
        self._path_start_s = 0.0
        self._path_speed_m_s = 0.0
        # Solution found for the last waypoint of the path; seed for the next one.
        self._path_last_solution: list[float] | None = None
        self._command_start_s: float = 0.0
        self._is_moving = False
        self._speed_scale = float(settings.get(robot_cfg, "motion.default_speed_scale"))

        self._tip_offset = self._offset_from_settings()
        self._arm_geometry = self._geometry_from_settings(robot_cfg)

    # --- life cycle ------------------------------------------------------

    def connect(self) -> None:
        if self._client is not None:
            return

        # The connection is registered (driver/base.py): a real cell has one arm,
        # and the simulation hides that, since every BulletClient opens its own
        # universe and two drivers work without trouble.
        #
        # Registration happens before the client is opened: in strict mode it
        # raises, and there must be no never opened client left to close.
        driver_base.register_connection(
            self,
            "sim/pybullet",
            strict=bool(settings.if_present(self._cell_cfg, "cell.single_arm_connection", False)),
        )

        gui = bool(settings.get(self._cell_cfg, "simulation.gui"))
        self._client = bullet_client.BulletClient(pb.GUI if gui else pb.DIRECT)
        self._client.setAdditionalSearchPath(pybullet_data.getDataPath())
        self._client.setGravity(*settings.get(self._cell_cfg, "simulation.gravity_m_s2"))
        self._client.setTimeStep(self._sim_step_s)
        if gui:
            self._set_gui_view()

        self._build_scene()
        self._load_robot()
        self._filter_bolted_contacts()
        self._build_kinematic_twin()
        self._read_limits()
        self._go_to_start_configuration()

        self._sim_time_s = 0.0
        self._last_wall_clock_s = None
        self._state = StatusCode.READY
        log.event(
            _logger,
            "driver_connected",
            application="pybullet",
            gui=gui,
            joint_count=len(self._joint_indices),
        )

    def disconnect(self) -> None:
        if self._client is None:
            # The registration is released anyway: in strict mode `connect()` can
            # raise before opening a client, and then no registration was made, but
            # by contract the caller may still call `disconnect()` without error.
            driver_base.release_connection(self)
            return
        self._client.disconnect()
        self._client = None
        self._robot_id = None
        if self._kinematic_client is not None:
            self._kinematic_client.disconnect()
            self._kinematic_client = None
            self._kinematic_robot = None
        self._is_moving = False
        self._state = StatusCode.OFF
        driver_base.release_connection(self)
        log.event(_logger, "driver_disconnected", application="pybullet")

    # --- state -----------------------------------------------------------

    def get_state(self) -> RobotState:
        self._advance()
        angles, speeds = self._joint_states()
        return RobotState(
            joint_angles_rad=angles,
            joint_velocities_rad_s=speeds,
            tip_pose_in_robot_base=self._tip_pose(),
            flange_pose_in_robot_base=self._flange_pose(),
            state=self._state,
            timestamp_s=self._sim_time_s,
        )

    # --- motion ----------------------------------------------------------

    def move_joints(
        self,
        target_joint_angles_rad: Sequence[float],
        speed_scale: float | None = None,
    ) -> None:
        self._check_connection()
        target = [float(angle) for angle in target_joint_angles_rad]
        if len(target) != len(self._joint_indices):
            self._state = StatusCode.ERROR
            raise DriverError(
                f"joint count mismatch: expected {len(self._joint_indices)}, got {len(target)}"
            )
        self._check_limits(target)

        self._reset_path()
        self._target_pose_in_robot_base = None
        self._apply_joint_target(target, speed_scale)
        log.event(_logger, "move_joints", target_rad=target)

    def move_to_pose(
        self,
        target_pose_in_robot_base: Pose,
        speed_scale: float | None = None,
    ) -> None:
        self._check_connection()
        target_joint = self._inverse_kinematics(target_pose_in_robot_base)

        self._reset_path()
        self._target_pose_in_robot_base = target_pose_in_robot_base
        self._apply_joint_target(target_joint, speed_scale)
        log.event(
            _logger,
            "move_pose",
            position_m=target_pose_in_robot_base.position_m,
        )

    def move_linear(
        self,
        target_pose_in_robot_base: Pose,
        speed_scale: float | None = None,
    ) -> None:
        self._check_connection()
        start = self._tip_pose()
        path = self._sample_along_line(start, target_pose_in_robot_base)

        # The first waypoint is commanded at once; the rest are handed out in
        # order by _advance_path() as simulation time passes.
        first_target_joint = self._inverse_kinematics(path[0])
        self._path = path
        self._path_index = 0
        self._path_last_solution = first_target_joint
        self._path_start_s = self._sim_time_s
        self._path_speed_m_s = float(
            settings.get(self._robot_cfg, "motion.linear_speed_m_s")
        ) * self._resolve_speed_scale(speed_scale)
        self._target_pose_in_robot_base = target_pose_in_robot_base
        self._apply_joint_target(first_target_joint, speed_scale)
        log.event(
            _logger,
            "move_linear",
            position_m=target_pose_in_robot_base.position_m,
            waypoint_count=len(path),
            path_speed_m_s=self._path_speed_m_s,
        )

    def stop(self) -> None:
        self._check_connection()
        angles, _ = self._joint_states()
        self._reset_path()
        self._target_pose_in_robot_base = None
        self._target_joint_angles_rad = list(angles)
        self._send_motor_target(list(angles), self._resolve_speed_scale(None))
        self._is_moving = False
        if self._state is StatusCode.RUNNING:
            self._state = StatusCode.READY
        log.event(_logger, "stop", joint_rad=list(angles))

    def is_done(self) -> bool:
        """For the contract see the docstring of driver.base.RobotDriver.is_done."""
        self._advance()
        if not self._is_moving:
            return True

        if self._timed_out():
            self._finish_motion(StatusCode.ERROR)
            log.error(
                _logger,
                "motion_timeout",
                elapsed_s=self._sim_time_s - self._command_start_s,
            )
            return True

        # If the Cartesian path is not yet consumed, the motion is still going.
        if self._path and self._path_index < len(self._path) - 1:
            return False

        if not self._at_target():
            return False

        self._finish_motion(StatusCode.READY)
        return True

    # --- end effector ----------------------------------------------------

    def set_tip_offset(self, offset_pose_in_flange_frame: Pose) -> None:
        self._tip_offset = offset_pose_in_flange_frame
        log.event(
            _logger,
            "tip_offset_set",
            position_m=offset_pose_in_flange_frame.position_m,
        )

    # --- kinematic computation -------------------------------------------
    #
    # None of these move the arm or change the state. The computation happens on
    # the kinematic twin; the arm in the live scene stays put.

    def forward_kinematics(self, joint_angles_rad: Sequence[float]) -> Pose:
        self._check_connection()
        angles = [float(angle) for angle in joint_angles_rad]
        if len(angles) != len(self._joint_indices):
            raise DriverError(
                f"joint count mismatch: expected {len(self._joint_indices)}, got {len(angles)}"
            )
        assert self._kinematic_client is not None
        self._sync_twin(angles)
        state = self._kinematic_client.getLinkState(
            self._kinematic_robot, self._tip_link_index, computeForwardKinematics=True
        )
        flange_in_world = Pose(position_m=tuple(state[4]), orientation_quat=tuple(state[5]))
        return self._world_to_base(self._add_offset(flange_in_world))

    def inverse_kinematics(
        self,
        target_pose_in_robot_base: Pose,
        seed_angles_rad: Sequence[float] | None = None,
    ) -> tuple[float, ...]:
        self._check_connection()
        solution = self._inverse_kinematics(
            target_pose_in_robot_base,
            seed_angles=seed_angles_rad,
            motion_attempt=False,
        )
        return tuple(solution)

    def joint_limits_rad(self) -> tuple[tuple[float, float], ...]:
        self._check_connection()
        return tuple(zip(self._lower_limits_rad, self._upper_limits_rad))

    # --- simulation specific, outside the interface ----------------------

    def client(self) -> bullet_client.BulletClient:
        """For other sim components sharing the same simulation (the camera).

        The application layer does not call this; only classes inside sim/ and the
        factory use it.
        """
        self._check_connection()
        assert self._client is not None
        return self._client

    # --- setup helpers ---------------------------------------------------

    def _build_scene(self) -> None:
        assert self._client is not None
        self._client.loadURDF(
            self._resolve_urdf_path(
                settings.get(self._cell_cfg, "cell.ground.source"),
                settings.get(self._cell_cfg, "cell.ground.path"),
            )
        )

        for box in settings.if_present(self._cell_cfg, "cell.boxes", []):
            half_size = [dimension / 2.0 for dimension in settings.get(box, "size_m")]
            pose = self._pose_from_settings(settings.get(box, "pose_in_world"))
            collision = self._client.createCollisionShape(pb.GEOM_BOX, halfExtents=half_size)
            visual = self._client.createVisualShape(
                pb.GEOM_BOX,
                halfExtents=half_size,
                rgbaColor=settings.get(box, "color_rgba"),
            )
            self._box_ids[str(settings.get(box, "name"))] = self._client.createMultiBody(
                baseMass=0.0,  # fixed furniture
                baseCollisionShapeIndex=collision,
                baseVisualShapeIndex=visual,
                basePosition=pose.position_m,
                baseOrientation=pose.orientation_quat,
            )

    def _filter_bolted_contacts(self) -> None:
        """Disables contact between the robot and the furniture it is bolted to.

        Why, found by measurement (2026-09-06, phase 10 step 1c), and taken for
        something else entirely until then:

        The pedestal column (a cylinder) sits exactly on the work surface, but PyBullet
        puts a 1 mm margin on URDF cylinders (PROJECT.md §3, measured). The result is
        that the robot stays 1 mm sunk into the table it is bolted to, permanently. The
        contact force reads zero and `getContactPoints` makes it look harmless, but the
        standing contact constraint is solved by the same solver as the motor
        constraints and enlarges the solver residual. The residual scales with the load
        on the flange.

        Measurement (same target, same gain, camera bracket fitted):
            table in scene, no filter     -> j4 71.87 mrad short of the target,
                                             5.2-9.7 mm at the tip, never arrives
            table <-> link_1 filtered     -> 0.00 mrad, 0.000 mm
            table not in the scene        -> 0.000 mm
        So the appearance of "the arm cannot carry its camera" was not a lack of torque
        or servo: no joint was saturating (highest 52.5%), and raising the gain and the
        time did not help either.

        The physical reason: a bolted joint is not a contact pair. In a real cell the
        base plate is bolted to the table; there is no surface that rubs, hits or
        separates. Modelling contact there is not extra realism but wrong modelling.

        Which links to filter is measured, not written by hand: the links touching the
        mounting box in the start posture are found by scanning. If the arm design
        changes (another pedestal, another height), the list changes by itself and is
        logged, so no wrong link is filtered silently.
        """
        assert self._client is not None
        box_name = settings.if_present(
            self._cell_cfg, "cell.robot_base_in_world.mounted_on_box"
        )
        if box_name is None:
            return
        box = self._box_ids.get(str(box_name))
        if box is None:
            raise DriverError(
                f"the box the robot is mounted on is not in the scene: {box_name}. It must be a "
                "name in "
                "cell.boxes."
            )

        rejected: list[str] = []
        for idx in range(-1, self._client.getNumJoints(self._robot_id)):
            if not self._client.getClosestPoints(
                self._robot_id, box, 0.0, linkIndexA=idx
            ):
                continue
            self._client.setCollisionFilterPair(
                self._robot_id, box, idx, -1, 0
            )
            rejected.append(self._link_name(idx))

        log.event(
            _logger, "bolted_contact_removed", box=str(box_name), link=rejected
        )

    def _link_name(self, idx: int) -> str:
        assert self._client is not None
        if idx < 0:
            return self._client.getBodyInfo(self._robot_id)[0].decode()
        return self._client.getJointInfo(self._robot_id, idx)[12].decode()

    def _load_robot(self) -> None:
        assert self._client is not None
        base = self._pose_from_settings(settings.get(self._cell_cfg, "cell.robot_base_in_world"))
        self._robot_id = self._client.loadURDF(
            self._resolve_urdf_path(
                settings.get(self._robot_cfg, "robot.urdf.source"),
                settings.get(self._robot_cfg, "robot.urdf.path"),
            ),
            basePosition=base.position_m,
            baseOrientation=base.orientation_quat,
            useFixedBase=bool(settings.get(self._robot_cfg, "robot.urdf.fixed_base")),
        )

        tip_link_name = str(settings.get(self._robot_cfg, "robot.tip_link_name"))
        self._joint_indices = []
        self._joint_names = []
        self._joint_is_revolute = []
        self._tip_link_index = -1
        for idx in range(self._client.getNumJoints(self._robot_id)):
            info = self._client.getJointInfo(self._robot_id, idx)
            if info[2] in (pb.JOINT_REVOLUTE, pb.JOINT_PRISMATIC):
                self._joint_indices.append(idx)
                self._joint_names.append(info[1].decode())
                self._joint_is_revolute.append(info[2] == pb.JOINT_REVOLUTE)
            if info[12].decode() == tip_link_name:
                self._tip_link_index = idx

        if self._tip_link_index < 0:
            raise DriverError(f"tip link not found in the URDF: {tip_link_name}")

    def _build_kinematic_twin(self) -> None:
        """Loads the same robot into a separate, invisible simulation.

        Same URDF and base pose; no ground, table or gravity. This twin is only for
        kinematic computation and is never stepped.
        """
        base = self._pose_from_settings(settings.get(self._cell_cfg, "cell.robot_base_in_world"))
        self._kinematic_client = bullet_client.BulletClient(pb.DIRECT)
        self._kinematic_client.setAdditionalSearchPath(pybullet_data.getDataPath())
        self._kinematic_robot = self._kinematic_client.loadURDF(
            self._resolve_urdf_path(
                settings.get(self._robot_cfg, "robot.urdf.source"),
                settings.get(self._robot_cfg, "robot.urdf.path"),
            ),
            basePosition=base.position_m,
            baseOrientation=base.orientation_quat,
            useFixedBase=bool(settings.get(self._robot_cfg, "robot.urdf.fixed_base")),
        )

    def _sync_twin(self, joint_angles: Sequence[float]) -> None:
        """Puts the kinematic twin into the given posture."""
        assert self._kinematic_client is not None
        for idx, angle in zip(self._joint_indices, joint_angles):
            self._kinematic_client.resetJointState(self._kinematic_robot, idx, angle)

    def _read_limits(self) -> None:
        """Limits are read from the URDF and tightened by the margins in settings.

        The limits are not copied into the settings file, so that no number lives in
        two places; the file only states the safety margin and, if needed, a per joint
        tightening.
        """
        assert self._client is not None
        position_margin = float(settings.get(self._robot_cfg, "limits.position_margin_ratio"))
        speed_margin = float(settings.get(self._robot_cfg, "limits.speed_margin_ratio"))
        force_margin = float(settings.get(self._robot_cfg, "limits.force_margin_ratio"))
        custom = settings.if_present(self._robot_cfg, "limits.joint_override", {}) or {}

        self._lower_limits_rad = []
        self._upper_limits_rad = []
        self._max_speeds_rad_s = []
        self._max_forces = []

        for idx, name in zip(self._joint_indices, self._joint_names):
            info = self._client.getJointInfo(self._robot_id, idx)
            lower, upper, max_force, max_speed = info[8], info[9], info[10], info[11]

            lower *= position_margin
            upper *= position_margin
            joint_override = custom.get(name, {}) or {}
            lower = max(lower, float(joint_override.get("lower_limit_rad", lower)))
            upper = min(upper, float(joint_override.get("upper_limit_rad", upper)))

            self._lower_limits_rad.append(lower)
            self._upper_limits_rad.append(upper)
            self._max_speeds_rad_s.append(max_speed * speed_margin)
            self._max_forces.append(max_force * force_margin)

    def _go_to_start_configuration(self) -> None:
        assert self._client is not None
        start = [
            float(angle)
            for angle in settings.get(self._robot_cfg, "robot.start_joint_angles_rad")
        ]
        if len(start) != len(self._joint_indices):
            raise DriverError(
                "length of start_joint_angles_rad does not match the URDF joint count: "
                f"{len(start)} != {len(self._joint_indices)}"
            )
        for idx, angle in zip(self._joint_indices, start):
            self._client.resetJointState(self._robot_id, idx, angle)
        self._target_joint_angles_rad = list(start)
        self._send_motor_target(start, self._resolve_speed_scale(None))

    def _set_gui_view(self) -> None:
        assert self._client is not None
        view = settings.get(self._cell_cfg, "simulation.view")
        self._client.resetDebugVisualizerCamera(
            cameraDistance=float(settings.get(view, "distance_m")),
            cameraYaw=math.degrees(float(settings.get(view, "yaw_rad"))),
            cameraPitch=math.degrees(float(settings.get(view, "pitch_rad"))),
            cameraTargetPosition=settings.get(view, "focus_m"),
        )

    # --- motion helpers --------------------------------------------------

    def _apply_joint_target(
        self,
        target: list[float],
        speed_scale: float | None,
        reset_time: bool = True,
    ) -> None:
        self._target_joint_angles_rad = target
        self._speed_scale = self._resolve_speed_scale(speed_scale)
        self._send_motor_target(target, self._speed_scale)
        self._is_moving = True
        self._state = StatusCode.RUNNING
        if reset_time:
            self._command_start_s = self._sim_time_s

    def _send_motor_target(self, target: list[float], speed_scale: float) -> None:
        """Hands the joint targets to the motor controller.

        The speed limit applies per joint: PyBullet's array form of the call does not
        accept maxVelocity, so joints are driven one by one. The joint count is small,
        so the cost does not matter.

        The position gain is passed explicitly. When it was not, PyBullet's default was
        low and the servo settled 0.7 degrees short of the target; the 0.130 m lever
        between j4 and the tool tip turned that into 2.5 mm, 83% of the 3.0 mm error
        budget. The measurement log is in config/robot.yaml.
        """
        assert self._client is not None
        gain = float(settings.get(self._robot_cfg, "motion.position_gain"))
        for idx, angle, max_speed, max_force in zip(
            self._joint_indices, target, self._max_speeds_rad_s, self._max_forces
        ):
            self._client.setJointMotorControl2(
                bodyUniqueId=self._robot_id,
                jointIndex=idx,
                controlMode=pb.POSITION_CONTROL,
                targetPosition=angle,
                force=max_force,
                maxVelocity=max_speed * speed_scale,
                positionGain=gain,
            )

    def _resolve_speed_scale(self, speed_scale: float | None) -> float:
        if speed_scale is None:
            return float(settings.get(self._robot_cfg, "motion.default_speed_scale"))
        return float(speed_scale)

    def _sample_along_line(self, start: Pose, target: Pose) -> list[Pose]:
        """Splits a straight line into waypoints at the step spacing from settings."""
        step_m = float(settings.get(self._robot_cfg, "motion.linear_step_m"))
        distance_m = start.position_distance_m(target)
        quantity = max(1, int(math.ceil(distance_m / step_m)))

        points: list[Pose] = []
        for order in range(1, quantity + 1):
            ratio = order / quantity
            position = tuple(
                begin + (finish - begin) * ratio
                for begin, finish in zip(start.position_m, target.position_m)
            )
            # Orientation at the waypoints is set to the target's; in approach motions
            # the tip orientation is fixed anyway.
            points.append(Pose(position_m=position, orientation_quat=target.orientation_quat))
        return points

    def _inverse_kinematics(
        self,
        target_pose_in_robot_base: Pose,
        seed_angles: Sequence[float] | None = None,
        motion_attempt: bool = True,
    ) -> list[float]:
        """Solves joint angles for a target pose.

        With motion_attempt=False the call is a pure query: an unreachable target still
        raises IKUnsolvable, but the driver state is left alone. The arm has not moved;
        "this pose cannot be solved" is the answer to the question, not a fault.

        With seed_angles the solver starts from there. On Cartesian paths each waypoint
        is seeded with the previous solution, which keeps one posture family along the
        path. Seeding from the measured posture can make the solution jump to another
        branch halfway along and swing the arm about.
        """
        assert self._client is not None
        flange_target = self._remove_offset(target_pose_in_robot_base)
        target_in_world = self._base_to_world(flange_target)

        if seed_angles is None:
            seed_angles, _ = self._joint_states()

        if self._arm_geometry is not None:
            target_joint = self._analytic_solution(flange_target, seed_angles)
        else:
            target_joint = self._numeric_solution(target_in_world, seed_angles)

        if target_joint is None:
            error_m = error_rad = float("inf")
        else:
            # The check is made at the tool tip, not at the flange.
            # Fixed on 2026-09-05 (phase 8). It used to look at the flange, which
            # created a hidden ceiling that grew with the tip offset: an angle error
            # at the flange is levered along the offset into the tip position. The
            # structural ceiling was accept_distance_m + |offset| * accept_angle_rad,
            # which is 2.2 mm with the 60 mm screwdriver bit (73% of the 3.0 mm
            # budget) and 5.0 mm with a 200 mm glue nozzle, more than the whole
            # budget. Modularity (config/tools/) made this fix mandatory: the offset
            # now changes from a settings file.
            error_m, error_rad = self._solution_error(
                target_joint, self._base_to_world(target_pose_in_robot_base)
            )

        accept_m = float(settings.get(self._robot_cfg, "ik.accept_distance_m"))
        accept_rad = float(settings.get(self._robot_cfg, "ik.accept_angle_rad"))
        if target_joint is None or error_m > accept_m or error_rad > accept_rad:
            # Only a real motion attempt changes the state and logs ERROR. In a pure
            # query the arm has not moved, and the caller (such as
            # app/measure_kinematics.py) receives this answer thousands of times and
            # counts it itself; an error line for each would drown real faults.
            if motion_attempt:
                self._state = StatusCode.ERROR
                log.error(
                    _logger,
                    "ik_unsolvable",
                    position_m=target_pose_in_robot_base.position_m,
                    error_m=error_m,
                    error_rad=error_rad,
                    accept_m=accept_m,
                    accept_rad=accept_rad,
                )
            if target_joint is None:
                raise IKUnsolvable(
                    "target unreachable: the closed form gave no solution (tool axis outside the "
                    "arm plane, out of reach, or every branch outside the joint limits)"
                )
            raise IKUnsolvable(
                f"target unreachable: position error {error_m:.4f} m (limit {accept_m:.4f}), "
                f"orientation error {error_rad:.4f} rad "
                f"(limit {accept_rad:.4f})"
            )

        # No limit violation can remain after clipping, so none is checked.
        return target_joint

    def _analytic_solution(
        self, flange_target_in_base: Pose, seed_angles: Sequence[float]
    ) -> list[float] | None:
        """Closed form solution. It either gives the right answer or says the target
        is unreachable; there is no third case where "the solver gave up".

        The returned branches are sorted by closeness to the seed; choosing the nearest
        keeps the arm in the same posture family over successive moves.
        """
        assert self._arm_geometry is not None
        solutions = analytic.inverse(
            self._arm_geometry,
            flange_target_in_base,
            limits_rad=self.joint_limits_rad(),
            seed_angles_rad=seed_angles,
        )
        return list(solutions[0]) if solutions else None

    def _numeric_solution(
        self, target_in_world: Pose, seed_angles: Sequence[float]
    ) -> list[float]:
        """PyBullet's damped least squares solver, the fallback path.

        Not used for our own arm (it has a closed form). It remains so that a
        comparison run can be made with a ready URDF (such as the old KUKA iiwa); the
        47.5% unsolved measurement in PROJECT.md §3 was taken this way.

        Limits are not given to the solver as constraints. Measured: PyBullet's limit
        constrained (null space) IK stalls at about 1.8 mm, while the unconstrained
        solution gets down to about 0.09 mm.
        """
        self._sync_twin(seed_angles)
        assert self._kinematic_client is not None
        solution = self._kinematic_client.calculateInverseKinematics(
            self._kinematic_robot,
            self._tip_link_index,
            targetPosition=target_in_world.position_m,
            targetOrientation=target_in_world.orientation_quat,
            maxNumIterations=int(settings.get(self._robot_cfg, "ik.max_iterations")),
            residualThreshold=float(settings.get(self._robot_cfg, "ik.residual_threshold_m")),
        )
        return self._wrap_into_limits(
            [float(angle) for angle in solution[: len(self._joint_indices)]], seed_angles
        )

    @staticmethod
    def _geometry_from_settings(robot_cfg: dict[str, Any]) -> "analytic.ArmGeometry | None":
        """Geometry for the closed form solver; falls back to numerical if undeclared.

        The declaration is explicit in the settings file (robot.design_file). With a
        silent default, loading another URDF would make the solver answer with the
        wrong geometry and nothing would show it.
        """
        path = settings.if_present(robot_cfg, "robot.design_file")
        if path is None:
            return None
        return analytic.ArmGeometry.from_settings(settings.load(str(path)))

    def _wrap_into_limits(
        self, solution: list[float], seed_angles: Sequence[float]
    ) -> list[float]:
        """Brings a solution inside the joint limits.

        For a revolute joint, adding 2*pi gives the same physical posture, so an angle
        outside the limits can be brought in with such an equivalent. The one closest
        to the seed is chosen; otherwise the wrist has to turn 360 degrees to reach the
        same posture and the arm swings about.

        If no equivalent fits, the angle is clipped; the caller decides with forward
        kinematics whether the solution really works.
        """
        wrapped: list[float] = []
        for angle, seed, lower, upper, revolute in zip(
            solution,
            seed_angles,
            self._lower_limits_rad,
            self._upper_limits_rad,
            self._joint_is_revolute,
        ):
            candidates = [angle]
            if revolute:
                candidates += [angle - 2.0 * math.pi, angle + 2.0 * math.pi]

            within_limits = [candidate for candidate in candidates if lower <= candidate <= upper]
            if within_limits:
                wrapped.append(min(within_limits, key=lambda a: abs(a - seed)))
            else:
                nearest = min(candidates, key=lambda a: abs(a - seed))
                wrapped.append(min(max(nearest, lower), upper))
        return wrapped

    def _solution_error(
        self, joint_angles: list[float], target_tcp_in_world: Pose
    ) -> tuple[float, float]:
        """Position and angle difference between the tip of an IK solution and the target.

        The comparison is made at the tool tip. At the flange, what was measured was
        not what matters: an angle error at the flange grows along the tip offset, and
        the error that counts is that of the tip.

        PyBullet's IK returns a result even when it finds no solution; only this check
        catches an unreachable target.

        The computation is on the kinematic twin: the solution posture is taken there,
        and the arm in the live scene stays put.
        """
        assert self._kinematic_client is not None
        self._sync_twin(joint_angles)
        solution_state = self._kinematic_client.getLinkState(
            self._kinematic_robot, self._tip_link_index, computeForwardKinematics=True
        )

        flange_pose = Pose(
            position_m=tuple(solution_state[4]), orientation_quat=tuple(solution_state[5])
        )
        tcp_pose = self._add_offset(flange_pose)
        return (
            tcp_pose.position_distance_m(target_tcp_in_world),
            tcp_pose.angle_distance_rad(target_tcp_in_world),
        )

    def _check_limits(self, target: list[float]) -> None:
        for name, angle, lower, upper in zip(
            self._joint_names, target, self._lower_limits_rad, self._upper_limits_rad
        ):
            if angle < lower or angle > upper:
                self._state = StatusCode.ERROR
                log.error(
                    _logger,
                    "limit_violation",
                    joint=name,
                    requested_rad=angle,
                    lower=lower,
                    upper=upper,
                )
                raise LimitViolation(
                    f"{name} outside limits: {angle:.4f} rad, allowed [{lower:.4f}, {upper:.4f}]"
                )

    def _at_target(self) -> bool:
        """Has the active target been reached? The criterion depends on the target.

        Settling is not required at waypoints: to keep the path smooth, the next one is
        taken as soon as the arm gets close. Only at the final target is the arm
        expected to stop. For Cartesian moves the criterion is the tip pose, not the
        joint angles from inverse kinematics; requiring both would be needlessly
        strict.
        """
        angles, speeds = self._joint_states()
        settle_threshold = float(
            settings.get(self._robot_cfg, "motion.settle_speed_threshold_rad_s")
        )
        if any(abs(speed) > settle_threshold for speed in speeds):
            return False

        if self._target_pose_in_robot_base is not None:
            position_tolerance_m = float(
                settings.get(self._robot_cfg, "motion.position_tolerance_m")
            )
            angle_tolerance_rad = float(
                settings.get(self._robot_cfg, "motion.orientation_tolerance_rad")
            )
            end = self._tip_pose()
            if end.position_distance_m(self._target_pose_in_robot_base) > position_tolerance_m:
                return False
            return end.angle_distance_rad(self._target_pose_in_robot_base) <= angle_tolerance_rad

        if self._target_joint_angles_rad is not None:
            joint_tolerance = float(settings.get(self._robot_cfg, "motion.joint_tolerance_rad"))
            return all(
                abs(current - target) <= joint_tolerance
                for current, target in zip(angles, self._target_joint_angles_rad)
            )

        return True

    def _reset_path(self) -> None:
        """Cancels the Cartesian path in progress, if any."""
        self._path = []
        self._path_index = 0
        self._path_last_solution = None

    def _timed_out(self) -> bool:
        limit_s = float(settings.get(self._robot_cfg, "motion.timeout_s"))
        return (self._sim_time_s - self._command_start_s) > limit_s

    def _finish_motion(self, state: StatusCode) -> None:
        """Closes the active motion.

        If it ends in an error, the arm is held where it is. Otherwise the motors keep
        driving to the last (and by now known to be wrong) target; noticing an error
        and letting the arm run on is not acceptable.
        """
        self._is_moving = False
        self._reset_path()
        self._state = state
        if state is not StatusCode.READY:
            angles, _ = self._joint_states()
            self._target_joint_angles_rad = list(angles)
            self._target_pose_in_robot_base = None
            self._send_motor_target(list(angles), self._speed_scale)

    # --- advancing the simulation ----------------------------------------

    def _advance(self) -> None:
        """Advances the simulation in step with the wall clock.

        With real_time off, each call takes one step, so tests run fast and
        deterministically.
        """
        if self._client is None:
            return

        if not self._real_time:
            self._single_step()
            return

        now = time.monotonic()
        if self._last_wall_clock_s is None:
            self._last_wall_clock_s = now
            self._single_step()
            return

        elapsed_s = now - self._last_wall_clock_s
        self._last_wall_clock_s = now
        # The catch-up is capped. Left unlimited, a slow poll would take more
        # steps, which makes the next poll slower still, and the simulation enters
        # a vicious circle. When the cap is hit, simulation time falls behind the
        # wall clock, which is the right behaviour.
        step_count = min(
            max(1, int(elapsed_s / self._sim_step_s)),
            int(settings.get(self._cell_cfg, "simulation.max_catchup_steps")),
        )
        for _ in range(step_count):
            self._single_step()

    def _single_step(self) -> None:
        assert self._client is not None
        self._client.stepSimulation()
        self._sim_time_s += self._sim_step_s
        self._advance_path()

    def _advance_path(self) -> None:
        """Commands the waypoint of the Cartesian path whose turn has come.

        Progress follows simulation time, not how often is_done() is called. Otherwise
        a slow camera would slow the motion too and run into the timeout.
        """
        if not self._path or not self._is_moving:
            return

        step_m = float(settings.get(self._robot_cfg, "motion.linear_step_m"))
        elapsed_s = self._sim_time_s - self._path_start_s
        requested_index = min(
            len(self._path) - 1, int(elapsed_s * self._path_speed_m_s / step_m)
        )
        if requested_index <= self._path_index:
            return

        # If the arm lags far behind the commanded point, the path cannot be
        # followed; raise an error instead of drifting along silently.
        lag_m = self._tip_pose().position_distance_m(self._path[self._path_index])
        max_lag_m = float(
            settings.get(self._robot_cfg, "motion.linear_path_tolerance_m")
        )
        if lag_m > max_lag_m:
            log.error(
                _logger,
                "path_not_followed",
                lag_m=lag_m,
                limit_m=max_lag_m,
            )
            self._finish_motion(StatusCode.ERROR)
            return

        self._path_index = requested_index
        try:
            solution = self._inverse_kinematics(
                self._path[self._path_index], seed_angles=self._path_last_solution
            )
        except IKUnsolvable:
            self._finish_motion(StatusCode.ERROR)
            return
        self._path_last_solution = solution
        self._apply_joint_target(solution, self._speed_scale, reset_time=False)

    # --- frame transforms ------------------------------------------------

    def _tip_pose(self) -> Pose:
        """Tool tip pose in the robot base frame (tip offset applied)."""
        return self._world_to_base(self._add_offset(self._flange_in_world()))

    def _flange_pose(self) -> Pose:
        """Pose of tool0 in the robot base frame. The tip offset is not applied.

        This pose does not change with the tool; the camera bracket bolted to the
        flange uses it (driver/base.py, description of RobotState).
        """
        return self._world_to_base(self._flange_in_world())

    def _flange_in_world(self) -> Pose:
        assert self._client is not None
        state = self._client.getLinkState(
            self._robot_id, self._tip_link_index, computeForwardKinematics=True
        )
        return Pose(position_m=tuple(state[4]), orientation_quat=tuple(state[5]))

    def _add_offset(self, flange_pose: Pose) -> Pose:
        return frames.compose(flange_pose, self._tip_offset)

    def _remove_offset(self, tcp_pose: Pose) -> Pose:
        """Derives the flange target from a tool tip target (inverse offset applied)."""
        return frames.compose(tcp_pose, frames.inverse(self._tip_offset))

    def _base_to_world(self, pose_in_robot_base: Pose) -> Pose:
        return frames.compose(self._robot_base_in_world(), pose_in_robot_base)

    def _world_to_base(self, pose_in_world: Pose) -> Pose:
        return frames.express_in_frame(pose_in_world, self._robot_base_in_world())

    def _robot_base_in_world(self) -> Pose:
        return self._pose_from_settings(settings.get(self._cell_cfg, "cell.robot_base_in_world"))

    # --- small helpers ---------------------------------------------------

    def _joint_states(self) -> tuple[tuple[float, ...], tuple[float, ...]]:
        assert self._client is not None
        states = self._client.getJointStates(self._robot_id, self._joint_indices)
        return (
            tuple(float(state[0]) for state in states),
            tuple(float(state[1]) for state in states),
        )

    @staticmethod
    def _offset_from_settings() -> Pose:
        """Initial tip offset: zero, meaning the tip coincides with the flange.

        The offset no longer comes from the robot description. A screwdriver bit is not
        a property of the robot (tomorrow the same arm gets a suction cup), so it lives
        in config/tools/*.yaml and common/factory.py loads it. The driver does not know
        the tool; it only applies the offset it is given.
        """
        return Pose(position_m=(0.0, 0.0, 0.0), orientation_quat=(0.0, 0.0, 0.0, 1.0))

    @staticmethod
    def _pose_from_settings(pose_cfg: dict[str, Any]) -> Pose:
        return Pose.from_rpy(
            settings.get(pose_cfg, "position_m"), settings.get(pose_cfg, "rpy_rad")
        )

    @staticmethod
    def _resolve_urdf_path(source: str, path: str) -> str:
        if source == _SOURCE_PYBULLET_DATA:
            return path  # pybullet_data added to the search path
        if source == _SOURCE_REPO:
            return str(settings.REPO_ROOT / path)
        raise DriverError(f"unknown urdf source: {source}")

    def _check_connection(self) -> None:
        if self._client is None:
            raise DriverError("driver is not connected; call connect() first")
