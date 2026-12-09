"""The robot driver interface, which is the hardware independence boundary.

No layer above this file knows whether a simulator or a real arm is connected
below. The driver does not leak the vocabulary of what is underneath: there is
no "step count of joint 3" here, only "the tip is at this pose".

Units are metres and radians without exception. Every pose carries its frame in
the variable name (for example ``target_pose_in_robot_base``).
"""

from __future__ import annotations

import logging
import math
import os
import weakref
from abc import ABC, abstractmethod
from dataclasses import dataclass
from enum import Enum
from typing import Sequence

from common import log

_logger = logging.getLogger(__name__)


class StatusCode(Enum):
    """Driver state machine. Every transition is logged."""

    OFF = "off"
    CALIBRATION = "calibration"
    READY = "ready"
    RUNNING = "running"
    ERROR = "error"
    EMERGENCY_STOP = "emergency_stop"


class DriverError(Exception):
    """A non-fatal error of the driver layer."""


class IKUnsolvable(DriverError):
    """Inverse kinematics found no solution for the requested pose."""


class LimitViolation(DriverError):
    """The requested target is outside the joint limits."""


@dataclass(frozen=True)
class Pose:
    """Position and orientation. The frame is carried in the variable name.

    position_m: (x, y, z) in metres
    orientation_quat: unit quaternion (x, y, z, w), same order as PyBullet
    """

    position_m: tuple[float, float, float]
    orientation_quat: tuple[float, float, float, float]

    @classmethod
    def from_rpy(
        cls,
        position_m: Sequence[float],
        rpy_rad: Sequence[float],
    ) -> "Pose":
        """Builds from roll-pitch-yaw (radians, intrinsic rotations applied in ZYX order).

        Settings files write orientation as rpy; a quaternion is not something to type
        by hand.
        """
        half_roll, half_pitch, half_yaw = (a / 2.0 for a in rpy_rad)
        sr, cr = math.sin(half_roll), math.cos(half_roll)
        sp, cp = math.sin(half_pitch), math.cos(half_pitch)
        sy, cy = math.sin(half_yaw), math.cos(half_yaw)
        return cls(
            position_m=(float(position_m[0]), float(position_m[1]), float(position_m[2])),
            orientation_quat=(
                sr * cp * cy - cr * sp * sy,
                cr * sp * cy + sr * cp * sy,
                cr * cp * sy - sr * sp * cy,
                cr * cp * cy + sr * sp * sy,
            ),
        )

    def position_distance_m(self, other: "Pose") -> float:
        """Translation distance between two poses, in metres."""
        return math.dist(self.position_m, other.position_m)

    def angle_distance_rad(self, other: "Pose") -> float:
        """Smallest rotation angle between two orientations, in radians (0..pi).

        The angle of the relative quaternion is computed with atan2. The obvious
        alternative, ``2*acos(dot_product)``, is badly conditioned near zero: if the
        quaternion norm is off from one by 1e-8 (which happens when it comes from a
        single precision source), the angle appears as 1e-4 rad. The atan2 form is
        both precise at small angles and robust to normalisation error, which is
        required in a function that produces measurement numbers.

        The sign of a quaternion does not matter: q and -q are the same rotation.
        """
        x1, y1, z1, w1 = self.orientation_quat
        x2, y2, z2, w2 = other.orientation_quat

        # Relative rotation: q_rel = q1* · q2
        relative_w = w1 * w2 + x1 * x2 + y1 * y2 + z1 * z2
        relative_x = w1 * x2 - x1 * w2 - y1 * z2 + z1 * y2
        relative_y = w1 * y2 + x1 * z2 - y1 * w2 - z1 * x2
        relative_z = w1 * z2 - x1 * y2 + y1 * x2 - z1 * w2

        vector_norm = math.sqrt(
            relative_x * relative_x + relative_y * relative_y + relative_z * relative_z
        )
        return 2.0 * math.atan2(vector_norm, abs(relative_w))


@dataclass(frozen=True)
class RobotState:
    """The state of the robot at one instant, the only data the driver reports upwards.

    timestamp_s: the driver's own time base, in seconds. Simulation time in the
    simulator, controller time on real hardware. It is not wall clock time; it is
    only guaranteed to be monotonic and comparable with itself.

    The tip pose and the flange pose are carried separately, on purpose:

      tip_pose    = the tool tip, with the tip offset applied. Changes with the tool.
      flange_pose = tool0, the flange face. Does not change with the tool.

    Everything bolted to the flange, above all the camera bracket, has to use the
    flange pose. The camera was once chained to the tool tip, which was a bug that
    silently moved the camera when the screwdriver bit was swapped for a suction
    cup: in software the camera moved, in reality the bracket stayed put. Carrying
    the two separately makes that mistake structurally impossible.

    Both are a snapshot of the same instant. Had they been read with separate
    calls, the arm could have moved in between; with a camera on the tip that means
    the image and the pose do not match and every detection shifts (skills/scan.py).
    """

    joint_angles_rad: tuple[float, ...]
    joint_velocities_rad_s: tuple[float, ...]
    tip_pose_in_robot_base: Pose
    flange_pose_in_robot_base: Pose
    state: StatusCode
    timestamp_s: float


# --- ownership of the arm connection -------------------------------------
#
# A real cell has one arm. The simulation hides this:
# `sim/pybullet_driver.py` opens its own `BulletClient` on every `connect()`,
# so two drivers connect to two separate universes and both work. With the real
# driver (phase 15) the same serial port or socket would either clash or refuse
# the second one, and the error seen that day would be one whose cause is not
# written in this file.
#
# This actually happens today on the path from the panel to teaching:
# `app/panel.py` opens the teaching window without releasing its own arm, and
# the measurement process creates its own.
#
# The registry is per process, and it is essential to know that: it cannot see
# the connection of a child process. It catches repeats within a process;
# ownership across processes is the job of a separate mechanism (the release and
# hold handover). Two mechanisms, because there are two ways to fail.

_open_connections: "dict[int, tuple[str, weakref.ref]]" = {}


def _purge_dead_records() -> None:
    """Drops drivers that were garbage collected without `disconnect()` being called.

    Otherwise one forgotten driver would make every later connection look like a
    second connection, and the registry would raise its own false alarm.
    """
    for key in [a for a, (_, weak) in _open_connections.items() if weak() is None]:
        _open_connections.pop(key, None)


def register_connection(driver: object, name: str, strict: bool = False) -> None:
    """Records an opened arm connection and reports a second one.

    `strict=False` (default) warns, `strict=True` raises. The lenient default is
    deliberate and temporary: the panel to teaching path that works today really
    does open two connections, and breaking it now would enforce an invariant
    before it has been made true. Switched on with the setting
    `cell.single_arm_connection`.
    """
    _purge_dead_records()
    previous_ones = [previous_name for previous_name, _ in _open_connections.values()]
    if previous_ones:
        if strict:
            raise DriverError(
                f"the arm is already connected ({', '.join(previous_ones)}); second connection: "
                f"{name}"
            )
        log.warning(
            _logger,
            "second_arm_connection",
            new=name,
            existing=", ".join(previous_ones),
            pid=os.getpid(),
        )
    _open_connections[id(driver)] = (name, weakref.ref(driver))


def release_connection(driver: object) -> None:
    """Removes a closed connection from the registry. Silent if it is not registered.

    The silence comes from the contract of `disconnect()`: "calling it when already
    closed is not an error."
    """
    _open_connections.pop(id(driver), None)
    _purge_dead_records()


def open_connection_names() -> tuple[str, ...]:
    """Arm connections that appear open in this process, for diagnostics and tests."""
    _purge_dead_records()
    return tuple(name for name, _ in _open_connections.values())


class RobotDriver(ABC):
    """Robot arm driver. Simulation and real hardware implement the same interface.

    Motion methods do not block: they hand over the target and return at once.
    Whether the motion has finished is polled with :meth:`is_done`. The split is
    deliberate: on a real system the microcontroller runs the motion in its own
    deterministic loop, and the computer is not inside that loop.

    Typical use::

        arm.move_to_pose(target_pose_in_robot_base)
        while not arm.is_done():
            ...  # the camera can be read and the interface updated meanwhile
        if arm.get_state().state is not StatusCode.READY:
            handle_error()
    """

    # --- life cycle ------------------------------------------------------

    @abstractmethod
    def connect(self) -> None:
        """Opens the hardware or simulator and brings the robot to its initial state.

        On success the state goes from OFF to READY.
        """

    @abstractmethod
    def disconnect(self) -> None:
        """Closes the connection and releases resources. The state becomes OFF.

        Calling it when already closed is not an error.
        """

    def __enter__(self) -> "RobotDriver":
        self.connect()
        return self

    def __exit__(self, *_) -> None:
        self.disconnect()

    # --- state -----------------------------------------------------------

    @abstractmethod
    def get_state(self) -> RobotState:
        """Returns the current state. Does not block.

        The tip pose is reported in the robot base frame, with the offset given to
        :meth:`set_tip_offset` applied.
        """

    # --- motion ----------------------------------------------------------

    @abstractmethod
    def move_joints(
        self,
        target_joint_angles_rad: Sequence[float],
        speed_scale: float | None = None,
    ) -> None:
        """Starts a move to a target in joint space and returns at once.

        speed_scale: 0..1, fraction of the speed limits in the settings file.
        None uses the default from the settings file.

        If the target is outside the joint limits, no motion starts, the state becomes
        ERROR and LimitViolation is raised.
        """

    @abstractmethod
    def move_to_pose(
        self,
        target_pose_in_robot_base: Pose,
        speed_scale: float | None = None,
    ) -> None:
        """Takes the tip to the given pose; the path taken is free.

        Inverse kinematics gives a joint target and the motion happens in joint space.
        The tip does not follow a straight line; use move_linear if there is an
        obstacle or a narrow passage. If there is no solution, the state becomes ERROR
        and IKUnsolvable is raised.
        """

    @abstractmethod
    def move_linear(
        self,
        target_pose_in_robot_base: Pose,
        speed_scale: float | None = None,
    ) -> None:
        """Takes the tip from the current pose to the target along a straight line.

        The path is split into waypoints and inverse kinematics is solved for each.
        Approach motions such as descending to a hole use this method. If any waypoint
        cannot be solved, the state becomes ERROR and IKUnsolvable is raised.
        """

    @abstractmethod
    def stop(self) -> None:
        """Stops the active motion in a controlled way and cancels the command.

        Afterwards is_done() returns True immediately and the state is READY. This is
        not an emergency stop: the emergency stop is in hardware and independent of
        software.
        """

    @abstractmethod
    def is_done(self) -> bool:
        """Reports that the last motion command is no longer running.

        Note that this does not say "the target was reached", it says "the motion is
        over". It can return True for three different reasons:

        1. Arrived. The target is within tolerance and the arm has settled:
           - for a joint move, ``|q - q_target| <= joint_tolerance_rad`` on every joint
           - for Cartesian moves, ``||p - p_target|| <= position_tolerance_m`` and
             orientation difference ``<= orientation_tolerance_rad``
           - and all joint speeds below ``settle_speed_threshold_rad_s``
           The tolerances come from the ``motion`` section of config/robot.yaml, not
           from constants in code. The state becomes READY.

        2. Cancelled. stop() was called. The state becomes READY.

        3. Failed. ``timeout_s`` was exceeded, inverse kinematics could not be solved
           or a limit was violated. The state becomes ERROR (or EMERGENCY_STOP after
           an external intervention).

        So success cannot be read from this method alone; the caller has to look at
        ``get_state().state``.

        Returns True when no motion command has been given. Never blocks.
        """

    # --- end effector ----------------------------------------------------

    @abstractmethod
    def set_tip_offset(self, offset_pose_in_flange_frame: Pose) -> None:
        """Defines the tool tip offset relative to the flange frame.

        Called when an element such as a screwdriver bit or a vacuum pad is mounted.
        After this call:
          - get_state() reports the pose of the tool tip, not of the flange
          - move_to_pose / move_linear targets are read as tool tip targets

        With a zero Pose offset the tip coincides with the flange.
        """

    # --- kinematic computation -------------------------------------------
    #
    # The three methods below do not move the arm. They are pure computation: a
    # question is asked and answered, the arm stays where it is and the state does
    # not change. Use move_to_pose / move_joints to move.
    #
    # They are part of the interface because of PROJECT.md §8 step 2: "back
    # calculation error over 1000 random poses" is an acceptance test and has to run
    # on the real arm too. If the measurement tool reached into the simulation by
    # hand, that test could not move to hardware.

    @abstractmethod
    def forward_kinematics(self, joint_angles_rad: Sequence[float]) -> Pose:
        """Computes where the tool tip would be for the given joint posture.

        The returned pose is in the robot base frame with the tip offset applied (the
        tool tip, not the flange), the same quantity get_state() reports.

        It does not depend on where the arm currently is: it does not go to the
        posture, it computes the result there.

        Raises DriverError if the joint count does not match. Limits are not checked; a
        posture outside the limits can be asked about and is computed.
        """

    @abstractmethod
    def inverse_kinematics(
        self,
        target_pose_in_robot_base: Pose,
        seed_angles_rad: Sequence[float] | None = None,
    ) -> tuple[float, ...]:
        """Solves joint angles for a target tool tip pose. The arm does not move.

        Without seed_angles_rad the current posture of the arm is the seed; that is
        what the running system does and what the measurement must measure. Seeding
        with the very posture being sought tells the solver the answer, and the
        measurement comes out better than it is.

        The returned angles are within the joint limits. If the solution misses the
        target (ik.accept_distance_m / ik.accept_angle_rad from the settings file are
        exceeded), IKUnsolvable is raised, meaning the target is unreachable.

        Several postures can solve the same pose; which one comes back depends on the
        seed. That is not an ambiguity but how the arm is.
        """

    @abstractmethod
    def joint_limits_rad(self) -> tuple[tuple[float, float], ...]:
        """Position limits (lower, upper) per joint, in joint order.

        These are the effective limits with the safety margin applied: the range the
        driver actually allows, not the raw URDF value. move_joints rejects anything
        outside it.
        """
