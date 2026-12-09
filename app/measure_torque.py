"""J2 gravity torque: the measuring tool of the "load" row of §5 (phase 10, step 1c).

Why it exists. The load table of §5 (0.00 / 0.09 / 0.20 kg) was written from
measurement, but the measuring tool never entered the repository. When the camera
bracket went into the URDF, the table had to be measured again and there was
nothing repeatable. Being able to repeat a measurement is as much part of the
result as the measurement itself.

--- Composite load: two masses, two different moment arms ---

There are two things on the flange, and their centres of mass are in different
places:

  camera bracket   a link of the URDF (since 2026-09-06). 70 mm radially off the
                   tool axis; its moment arm turns with the wrist angle.
  screwdriver tip  not in the URDF, deliberately: tool geometry is not part of the
                   robot description (config/tools/*.yaml). Its centre of mass is
                   half its length ahead of the flange along the tool axis.

PyBullet's inverse dynamics computes the bracket's contribution by itself. The
tool's is added here as an explicit point mass term:

    tau_j2 = ((r_load - r_j2) x m*g) . j2_axis

This term is not made up, it is tested (`_self_test`): the contribution of the
bracket to the torque is computed in two independent ways, (a) the difference of
inverse dynamics with and without its mass in the URDF, (b) the analytic formula
above at the bracket's own pose. If the two disagree, the tool term is wrong too
and the tool stops.

--- Two PyBullet traps (both found by measurement) ---

1. Changing mass with `changeDynamics` does not reach
   `calculateInverseDynamics` without reloading. So a fresh client and a fresh
   URDF are built for every mass.
2. Without calling `setGravity` the gravity torque comes out zero, and zero looks
   reasonable enough to be read as "no load".

--- Where the postures come from ---

Two sets, both places the arm actually goes:

  scan poses          config/cell.yaml (visited every round)
  descent/approach    the placement envelope of the plate is swept, and at each
                      placement the target holes of the model are taken; tip
                      orientation is computed by the cycle's own rule
                      (skills.motion.tip_orientation). A second copy would make the
                      measurement use one posture and the cycle another, and since
                      yaw turns the bracket's moment arm directly, the difference
                      would go into the torque.

The theoretical worst posture is searched for separately: the task envelope need not
use the place where the arm struggles most, while the drive is chosen for it.

--- Grid density was chosen by convergence (2026-09-07) ---

The worst posture is searched on a grid, so the result depends on grid density: a
coarse grid misses the worst posture and reports less torque than there is. The
default was 9 and had not converged: it did not produce the number recorded in §5
(2.252 Nm, margin 0.888):

    grid  9 -> 2.2432 Nm   margin 0.892   <- old default, not converged
    grid 13 -> 2.2534 Nm   margin 0.888   <- chosen
    grid 17 -> 2.2512 Nm   margin 0.888
    grid 21 -> 2.2522 Nm   margin 0.888

From 13 on the number stays within a 0.002 Nm band (the search is a grid maximum,
so it does not converge from one side; different points are sampled). The result is
not a quality improvement: it brings the tool back to the number the document says
was produced with it. Someone running the old default would see 2.2432, look at §5
and say "something drifted", when only the resolution of the search had.

Running:
    .venv/bin/python app/measure_torque.py
    .venv/bin/python app/measure_torque.py --bracket-mass-kg 0.04 \\
        --bracket-mass-kg 0.08 --bracket-mass-kg 0.12
    .venv/bin/python app/measure_torque.py --motor-placement from_settings \\
        --motor-placement j3=j2 --motor-placement j3=j2,j4=j2

--- Where the motor sits (phase 12 step 0a) ---

`--motor-placement` moves motors back and measures what J2 gains. PROJECT.md §5 says
motors as close to the base as possible, driven through belt reduction; until
2026-09-07 the model put every motor at the centre of its own joint, so it measured
the mounting the specification forbids. The placement goes through the URDF's own
generator (config/arm_design.yaml, design.drive.motor_placement); there is no
second mass model here.
"""

from __future__ import annotations

import argparse
import itertools
import logging
import math
import statistics
import sys
import tempfile
from pathlib import Path
from typing import Any, Optional, Sequence

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import numpy as np  # noqa: E402
import pybullet as pb  # noqa: E402
import pybullet_data  # noqa: E402
from pybullet_utils import bullet_client  # noqa: E402

from common import (  # noqa: E402
    log,  # noqa: E402
    part_model,
    settings,
)
from driver.base import Pose  # noqa: E402
from kinematics import analytic, frames, generate_urdf  # noqa: E402
from skills.motion import tip_orientation  # noqa: E402

_logger = logging.getLogger("app.measure_torque")

# Accepted difference between the analytic tool term and PyBullet's inverse dynamics.
# The measured quantity is of order 1e-16 (same physics, same double precision); the
# threshold is far above it but small enough to be physically meaningless: 1e-9 Nm, a
# billionth of the measured torques.
_SELF_TEST_NM = 1e-9


def _build_client(urdf_path: str, cell_cfg: dict[str, Any], robot_cfg: dict[str, Any]):
    """Fresh DIRECT client + robot. Called again for every mass.

    `setGravity` is called here before the robot is loaded; the order does not matter
    but calling it does (file header, trap 2).
    """
    client = bullet_client.BulletClient(pb.DIRECT)
    client.setAdditionalSearchPath(pybullet_data.getDataPath())
    client.setGravity(*settings.get(cell_cfg, "simulation.gravity_m_s2"))
    base = settings.get(cell_cfg, "cell.robot_base_in_world")
    base_pose = Pose.from_rpy(settings.get(base, "position_m"), settings.get(base, "rpy_rad"))
    robot = client.loadURDF(
        urdf_path,
        basePosition=base_pose.position_m,
        baseOrientation=base_pose.orientation_quat,
        useFixedBase=bool(settings.get(robot_cfg, "robot.urdf.fixed_base")),
    )
    joints = [
        i
        for i in range(client.getNumJoints(robot))
        if client.getJointInfo(robot, i)[2] in (pb.JOINT_REVOLUTE, pb.JOINT_PRISMATIC)
    ]
    return client, robot, joints, base_pose


def _write_urdf(
    design_cfg: dict[str, Any],
    bracket_mass_kg: float,
    folder: Path,
    placement: Optional[dict[str, str]] = None,
    label: str = "from_settings",
) -> str:
    """Produces a URDF with the given bracket mass and motor placement.

    The file in the repository is not touched: a measuring tool does not change what
    it measures; `urdf/arm.urdf` stays and every step of the sweep writes to a
    temporary file. Settings are read fresh from disk so that sweep steps do not
    pollute each other's dictionaries.
    """
    cfg = settings.load("arm_design.yaml")
    cfg["design"]["camera_bracket"]["mass_kg"] = float(bracket_mass_kg)
    if placement:
        cfg["design"]["drive"]["motor_placement"].update(placement)
    path = folder / f"arm_bracket_{bracket_mass_kg:.3f}_{label}.urdf"
    path.write_text(generate_urdf.generate(cfg), encoding="utf-8")
    return str(path)


def _parse_placement(text: str) -> tuple[str, dict[str, str]]:
    """"j3=j2,j4=j2" -> (label, {"j3": "j2", "j4": "j2"}).

    The label is used in file names and log lines; it is the raw text itself, because
    the reader of the report should not have to guess which placement was measured.
    No validation here: the URDF generator already checks the joint names, and a rule
    kept in two places diverges.
    """
    if text.strip() in ("", "from_settings"):
        return ("from_settings", {})
    placement: dict[str, str] = {}
    for part in text.split(","):
        if "=" not in part:
            raise ValueError(f"motor placement must be written as 'driven=seated': {part!r}")
        driven, seated = (p.strip() for p in part.split("=", 1))
        placement[driven] = seated
    return (text.strip().replace(",", "_").replace("=", "-"), placement)


def _j2_torque_nm(client, robot, joints: Sequence[int], angles: Sequence[float]) -> float:
    """Torque J2 has to give to hold the posture (gravity only).

    Velocity and acceleration are given as zero: what is sought is static gravity
    torque, not dynamic. The table of §5 was measured that way too.
    """
    zero = [0.0] * len(joints)
    torque = client.calculateInverseDynamics(robot, list(map(float, angles)), zero, zero)
    return float(torque[1])


def _point_mass_torque_nm(
    mass_kg: float,
    position_in_world: Sequence[float],
    j2_center_in_world: Sequence[float],
    j2_axis_in_world: Sequence[float],
    gravity_m_s2: Sequence[float],
) -> float:
    """Gravity torque a point mass applies about the J2 axis.

    The sign is the same as PyBullet's inverse dynamics: both are "the joint torque
    needed to hold this posture", not the torque applied by the load, hence the minus
    in the formula.
    """
    arm = np.asarray(position_in_world, dtype=float) - np.asarray(j2_center_in_world, dtype=float)
    effort = float(mass_kg) * np.asarray(gravity_m_s2, dtype=float)
    return -float(np.dot(np.cross(arm, effort), np.asarray(j2_axis_in_world, dtype=float)))


def _j2_axis(
    geom: analytic.ArmGeometry, base_pose: Pose, q1: float
) -> tuple[np.ndarray, np.ndarray]:
    """Centre and unit direction of the J2 axis in the world frame.

    J2 is at the top of the base column and its axis turns with j1 (URDF: axis
    [0, 1, 0], parent link_1).
    """
    center_in_base = np.array([0.0, 0.0, geom.pedestal_m])
    center = np.asarray(frames.transform_point(base_pose, center_in_base), dtype=float)
    axis_in_base = np.array([-math.sin(q1), math.cos(q1), 0.0])
    axis = np.asarray(frames.transform_direction(base_pose, axis_in_base), dtype=float)
    return center, axis


class TorqueMeter:
    """Measurement rig built for a single bracket mass."""

    def __init__(
        self,
        urdf_path: str,
        robot_cfg: dict[str, Any],
        cell_cfg: dict[str, Any],
        design_cfg: dict[str, Any],
        tool_mass_kg: float,
        tool_com_in_flange: Optional[Pose],
        extra_load_kg: float,
    ) -> None:
        self._client, self._robot, self._joints, self._base = _build_client(
            urdf_path, cell_cfg, robot_cfg
        )
        self._geom = analytic.ArmGeometry.from_settings(design_cfg)
        self._gravity = settings.get(cell_cfg, "simulation.gravity_m_s2")
        self._tool_mass_kg = tool_mass_kg
        self._tool_com = tool_com_in_flange
        self._extra_load_kg = extra_load_kg

    def force_ceiling_nm(self, joint_name: str) -> float:
        """The raw `effort` the URDF gives for that joint (without the settings margin).

        `getJointInfo[10]` returns the URDF value as is; the number the driver narrows
        with `force_margin_ratio` is the caller's business.
        """
        for idx in self._joints:
            if self._client.getJointInfo(self._robot, idx)[1].decode() == joint_name:
                return float(self._client.getJointInfo(self._robot, idx)[10])
        raise KeyError(f"no revolute joint named {joint_name!r} in the URDF")

    def disconnect(self) -> None:
        self._client.disconnect()

    def torque_nm(self, angles: Sequence[float]) -> float:
        """Total J2 torque of arm + bracket (from URDF) + tool (analytic)."""
        total = _j2_torque_nm(self._client, self._robot, self._joints, angles)
        load_kg = self._tool_mass_kg + self._extra_load_kg
        if load_kg <= 0.0 or self._tool_com is None:
            return total

        flange_in_base = analytic.forward(self._geom, angles)
        flange_in_world = frames.compose(self._base, flange_in_base)
        com = frames.compose(flange_in_world, self._tool_com)
        center, axis = self._j2_axis(angles[0])
        return total + _point_mass_torque_nm(
            load_kg, com.position_m, center, axis, self._gravity
        )

    def _j2_axis(self, q1: float) -> tuple[np.ndarray, np.ndarray]:
        return _j2_axis(self._geom, self._base, q1)

    def bracket_contribution_nm(self, angles: Sequence[float]) -> float:
        """Bracket contribution from the URDF alone, for the self test."""
        return _j2_torque_nm(self._client, self._robot, self._joints, angles)

    def bracket_pose_in_world(self, angles: Sequence[float], radius_m: float) -> Pose:
        flange_in_world = frames.compose(self._base, analytic.forward(self._geom, angles))
        return frames.compose(
            flange_in_world, Pose.from_rpy([radius_m, 0.0, 0.0], [0.0, 0.0, 0.0])
        )

    def analytic_point_torque_nm(
        self, angles: Sequence[float], mass_kg: float, pose: Pose
    ) -> float:
        center, axis = self._j2_axis(angles[0])
        return _point_mass_torque_nm(mass_kg, pose.position_m, center, axis, self._gravity)


# --- postures -------------------------------------------------------------


def task_configurations(
    arm,
    cell_cfg: dict[str, Any],
    part_cfg: dict[str, Any],
    scenario_cfg: dict[str, Any],
    grid: int,
) -> list[tuple[str, tuple[float, ...]]]:
    """Postures the arm actually takes in the task.

    Two sets: scan poses (visited every round) and descent/approach poses (the
    placement envelope of the plate is swept, the target holes of the model at each
    placement).

    IK is asked from the driver, not solved by hand: the driver narrows the joint
    limits with `position_margin_ratio` and does the TCP -> flange transform.
    Building a second solver here would mean measuring postures the cycle never goes
    to.

    Targets that cannot be solved are skipped and counted: the corners of the
    envelope may be outside the arm's reach, which is not an error (PROJECT.md §3,
    unsolvable region).
    """
    configurations: list[tuple[str, tuple[float, ...]]] = []

    for pose_record in settings.get(cell_cfg, "scan.poses"):
        target = Pose.from_rpy(
            settings.get(pose_record, "position_m"), settings.get(pose_record, "rpy_rad")
        )
        try:
            configurations.append(
                (
                    f"scan:{settings.get(pose_record, 'name')}",
                    tuple(arm.inverse_kinematics(target)),
                )
            )
        except Exception:  # noqa: BLE001 - an unsolvable pose does not stop the measurement
            log.warning(_logger, "scan_pose_not_solved", pose=settings.get(pose_record, "name"))

    model = part_model.load(part_cfg)
    touch_cfg = _touch_setting(scenario_cfg)
    approach_m = float(settings.get(touch_cfg, "approach_height_m"))
    descent_m = float(settings.get(touch_cfg, "descent_depth_m"))
    surface_z = float(settings.get(cell_cfg, "cell.work_surface_height_m"))
    base_record = settings.get(cell_cfg, "cell.robot_base_in_world")
    base = Pose.from_rpy(
        settings.get(base_record, "position_m"), settings.get(base_record, "rpy_rad")
    )

    placement = settings.get(part_cfg, "simulation.placement.random")
    x_range = [float(v) for v in settings.get(placement, "x_range_m")]
    y_range = [float(v) for v in settings.get(placement, "y_range_m")]
    yaw_range = [float(v) for v in settings.get(part_cfg, "part.orientation_prior.yaw_range_rad")]

    unsolved = 0
    for x, y, yaw in itertools.product(
        np.linspace(x_range[0], x_range[1], grid),
        np.linspace(y_range[0], y_range[1], grid),
        np.linspace(yaw_range[0], yaw_range[1], grid),
    ):
        for hole in model.target_holes():
            dx, dy = hole.center_xy_in_part_m
            target_in_world = Pose.from_rpy(
                [
                    float(x) + dx * math.cos(yaw) - dy * math.sin(yaw),
                    float(y) + dx * math.sin(yaw) + dy * math.cos(yaw),
                    surface_z - descent_m,
                ],
                [math.pi, 0.0, 0.0],
            )
            aligned = tip_orientation(target_in_world, base, touch_cfg)
            for label, dz in (("descent", 0.0), ("approach", approach_m)):
                target = frames.express_in_frame(
                    Pose(
                        position_m=(
                            aligned.position_m[0],
                            aligned.position_m[1],
                            aligned.position_m[2] + dz,
                        ),
                        orientation_quat=aligned.orientation_quat,
                    ),
                    base,
                )
                try:
                    configurations.append((label, tuple(arm.inverse_kinematics(target))))
                except Exception:  # noqa: BLE001
                    unsolved += 1

    log.event(
        _logger, "task_poses_collected",
        configuration=len(configurations), unsolved=unsolved, grid=grid,
    )
    return configurations


def _touch_setting(scenario_cfg: dict[str, Any]) -> dict[str, Any]:
    """Setting of the `touch` skill in the scenario: read from the recipe, not typed."""
    for step in settings.get(scenario_cfg, "scenario.steps"):
        at_each_target = settings.if_present(step, "at_each_target")
        if at_each_target is not None and str(settings.get(at_each_target, "skill")) == "touch":
            return at_each_target
    raise SystemExit((
        "the scenario has no 'touch' step; the torque measurement cannot build the task poses"
    ))


def theoretical_worst(
    meter: TorqueMeter, limits: Sequence[tuple[float, float]], grid: int
) -> tuple[float, tuple[float, ...]]:
    """The posture within joint limits that strains J2 most: searched, not assumed.

    "The arm fully horizontal" is an intuition and with the camera bracket no longer
    enough: since the bracket's 70 mm arm turns with the wrist angle, the worst
    posture depends on where the wrist is too. So all joints are swept.

    j1 is not swept, and that is not an assumption: gravity is along z and the J2
    axis turns with j1, so the torque is independent of j1. `main` verifies this by
    measurement (`_j1_effect_nm`).
    """
    grids = [
        np.linspace(lower, upper, grid) for lower, upper in limits[1:]
    ]
    largest = -math.inf
    worst: tuple[float, ...] = ()
    for combination in itertools.product(*grids):
        angles = (0.0,) + tuple(float(a) for a in combination)
        torque = abs(meter.torque_nm(angles))
        if torque > largest:
            largest, worst = torque, angles
    return largest, worst


# --- run ------------------------------------------------------------------


def _self_test(
    design_cfg: dict[str, Any],
    robot_cfg: dict[str, Any],
    cell_cfg: dict[str, Any],
    folder: Path,
    configurations: Sequence[tuple[str, tuple[float, ...]]],
) -> None:
    """Tests the analytic point mass term against PyBullet.

    The bracket contribution is computed in two independent ways: (a) the difference
    of inverse dynamics with and without its mass in the URDF, (b) the formula that
    computes the tool torque, at the bracket's own pose. If they disagree, the tool
    term is wrong too, and since the tool is not in the URDF that error would show
    nowhere else.
    """
    bracket = settings.get(design_cfg, "design.camera_bracket")
    mass = float(settings.get(bracket, "mass_kg"))
    radius = float(settings.get(bracket, "lateral_radius_m"))
    if mass <= 0.0:
        log.warning(_logger, "self_check_skipped", reason="bracket_mass_zero")
        return

    loaded_value = TorqueMeter(
        _write_urdf(design_cfg, mass, folder), robot_cfg, cell_cfg, design_cfg, 0.0, None, 0.0
    )
    empty = TorqueMeter(
        _write_urdf(design_cfg, 0.0, folder), robot_cfg, cell_cfg, design_cfg, 0.0, None, 0.0
    )
    try:
        max_difference = 0.0
        for _, angles in configurations[: min(len(configurations), 50)]:
            pybullet_difference = loaded_value.bracket_contribution_nm(
                angles
            ) - empty.bracket_contribution_nm(angles)
            analytic_term = loaded_value.analytic_point_torque_nm(
                angles, mass, loaded_value.bracket_pose_in_world(angles, radius)
            )
            max_difference = max(max_difference, abs(pybullet_difference - analytic_term))
        log.event(
            _logger, "self_check",
            max_difference_nm=f"{max_difference:.3e}", limit_nm=f"{_SELF_TEST_NM:.0e}",
            sample=min(len(configurations), 50),
        )
        if max_difference > _SELF_TEST_NM:
            raise SystemExit(
                f"the analytic point-mass term does not agree with PyBullet: {max_difference:.3e} "
                f"Nm > {_SELF_TEST_NM:.0e}. The "
                "torque contribution of the tool cannot be trusted; measurement stopped."
            )
    finally:
        loaded_value.disconnect()
        empty.disconnect()


def main(argv: Optional[list[str]] = None) -> int:
    options = _read_options(argv)

    robot_cfg = settings.load("robot.yaml")
    cell_cfg = settings.load("cell.yaml")
    design_cfg = settings.load(str(settings.get(robot_cfg, "robot.design_file")))
    scenario_cfg = settings.load(options.scenario)
    part_cfg = settings.load(str(settings.get(cell_cfg, "cell.part.definition_file")))
    log.setup(settings.get(cell_cfg, "log"))

    cell_cfg["simulation"]["gui"] = False
    cell_cfg["simulation"]["real_time"] = False

    from common import factory  # noqa: PLC0415 - so that PyBullet is not loaded early

    arm = factory.make_robot_driver(robot_cfg, cell_cfg)
    arm.connect()
    try:
        configurations = task_configurations(arm, cell_cfg, part_cfg, scenario_cfg, options.grid)
        limits = arm.joint_limits_rad()
    finally:
        arm.disconnect()

    if not configurations:
        log.error(_logger, "measurement_not_possible", reason="no_task_pose_solved")
        return 1

    tool_mass, tool_com = _tool_load(cell_cfg)
    force_margin_ratio = float(settings.get(robot_cfg, "limits.force_margin_ratio"))

    with tempfile.TemporaryDirectory(prefix="torque_measurement_") as temporary:
        folder = Path(temporary)
        _self_test(design_cfg, robot_cfg, cell_cfg, folder, configurations)

        placements = [_parse_placement(y) for y in options.motor_placement]
        for bracket_kg, (label, placement) in itertools.product(
            options.bracket_mass_kg, placements
        ):
            urdf_path = _write_urdf(design_cfg, bracket_kg, folder, placement, label)
            meter = TorqueMeter(
                urdf_path, robot_cfg, cell_cfg, design_cfg,
                tool_mass, tool_com, options.extra_load_kg,
            )
            # The ceiling is read from the URDF, not from settings (2026-09-07). The
            # drive is now derived per joint (`_drive_limits` in
            # kinematics/generate_urdf), so there is no single maximum force number in
            # the design settings. Reading from the URDF is also the right thing: the
            # arm measured is the arm built from the URDF, and
            # app/measure_dynamic_torque.py derives the ceiling from there too.
            # "j2" is fixed here because the whole tool is specific to J2
            # (`_j2_torque_nm`, `_j2_axis`); offering another joint would report the
            # ceiling of a joint it does not measure.
            ceiling_nm = meter.force_ceiling_nm("j2") * force_margin_ratio
            try:
                torques = [abs(meter.torque_nm(angles)) for _, angles in configurations]
                worst_nm, worst_configuration = theoretical_worst(
                    meter, limits, options.worst_grid
                )
                j1_effect = _j1_effect_nm(meter, configurations[0][1])
                log.event(
                    _logger, "j2_torque",
                    bracket_kg=bracket_kg,
                    motor_placement=label,
                    tool_kg=tool_mass,
                    extra_load_kg=options.extra_load_kg,
                    task_max_nm=round(max(torques), 4),
                    task_mean_nm=round(statistics.mean(torques), 4),
                    theoretical_worst_nm=round(worst_nm, 4),
                    ceiling_nm=round(ceiling_nm, 4),
                    task_margin=round(ceiling_nm / max(torques), 3) if max(torques) else None,
                    theoretical_margin=round(ceiling_nm / worst_nm, 3) if worst_nm else None,
                    worst_configuration_rad=[round(a, 4) for a in worst_configuration],
                    j1_effect_nm=f"{j1_effect:.3e}",
                    configuration=len(configurations),
                )
            finally:
                meter.disconnect()
    return 0


def _tool_load(cell_cfg: dict[str, Any]) -> tuple[float, Optional[Pose]]:
    """Mass of the tool and its centre of mass in the flange frame.

    The centre of mass is the middle of the cylinder (half its length ahead of the
    flange), not the TCP: the TCP is the end of the tip, and putting the mass there
    would double the moment arm. This distinction should be checked in the old
    number of §5.
    """
    tool_path = settings.if_present(cell_cfg, "tool.definition_file")
    if tool_path is None:
        return 0.0, None
    tool_cfg = settings.load(str(tool_path))
    mass = float(settings.if_present(tool_cfg, "tool.mass_kg", 0.0) or 0.0)
    collision = settings.if_present(tool_cfg, "tool.collision")
    if mass <= 0.0 or collision is None:
        return mass, None
    length = float(settings.get(collision, "length_m"))
    return mass, Pose.from_rpy([0.0, 0.0, length / 2.0], [0.0, 0.0, 0.0])


def _j1_effect_nm(meter: TorqueMeter, angles: Sequence[float]) -> float:
    """Whether J2 torque changes when j1 turns: measured, not assumed.

    The theoretical worst search does not sweep j1, on the grounds that "gravity is
    along z, the J2 axis turns with j1, the torque is independent of j1". That is
    true, but its proof is here: the same posture is measured at three different j1
    and the difference reported.
    """
    values = []
    for q1 in (-1.0, 0.0, 1.0):
        values.append(meter.torque_nm((q1,) + tuple(angles[1:])))
    return max(values) - min(values)


def _read_options(argv: Optional[list[str]]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="J2 gravity torque; measures the load line of §5"
    )
    parser.add_argument(
        "--bracket-mass-kg", type=float, action="append",
        help=(
            "bracket masses to sweep; may be given more than once (default: the value in "
            "config/arm_design.yaml)"
        ),
    )
    parser.add_argument(
        "--extra-load-kg", type=float, default=0.0,
        help="extra load carried on the flange (on top of the tool)",
    )
    parser.add_argument(
        "--motor-placement", action="append",
        help=(
            "motor placements to sweep, as 'j3=j2,j4=j2'; may be given more than once. "
            "'from_settings' uses the configured value (default)"
        ),
    )
    parser.add_argument(
        "--scenario", default="scenarios/hole_tour.yaml",
        help="scenario recipe the task poses are derived from",
    )
    parser.add_argument(
        "--grid", type=int, default=3,
        help="number of steps the plate placement envelope is split into (same for x, y and yaw)",
    )
    parser.add_argument(
        "--worst-grid", type=int, default=13,
        help="steps per joint in the search for the theoretical worst pose",
    )
    options = parser.parse_args(argv)
    if not options.motor_placement:
        options.motor_placement = ["from_settings"]
    if not options.bracket_mass_kg:
        design = settings.load("arm_design.yaml")
        options.bracket_mass_kg = [
            float(settings.get(design, "design.camera_bracket.mass_kg"))
        ]
    return options


if __name__ == "__main__":
    sys.exit(main())
