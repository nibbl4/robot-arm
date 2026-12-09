"""Collision measurement: the narrowest clearance of today's path (phase 10, step 0).

This tool fixes nothing, it only measures. That the first step of phase 10 is a
measurement is deliberate: today 100 rounds / 300 descents run with zero errors,
but how close the arm comes to the table, the plate and itself is unknown because
nobody ever looked. Had the guard been written first, what it fixed would never
have been known.

--- The measurement does not disturb the scene ---

Clearances are measured not in the production scene but in a separate DIRECT client
(the "twin"). The twin is built from the same settings, brought to the posture of
the production arm at every sample, and never stepped.

The reason: some of the bodies in the measurement do not exist in the production
scene, and adding them there could change the trajectory being measured, since a
ghost body can push the arm. A measuring tool does not disturb what it measures
(the same principle by which app/scenario.py only reads the true hole positions).

This list became shorter on 2026-09-06 (step 1c): the camera bracket is now a link
of the URDF (`camera_bracket`, bolted to tool0) and exists in every scene, mass
included. The only body still specific to the twin is the tool: tool geometry is
deliberately not in the robot description but in config/tools/*.yaml, and putting
it into the production scene would change all the error numbers of §3 (PROJECT.md §3).

That the twin has not diverged from production is checked at every sample: if the
flange poses of the two scenes disagree, the measurement stops. Silently measuring
the wrong scene is worse than not measuring.

--- getClosestPoints sees self collision without the flag too ---

Measured (2026-09-05), not assumed: with URDF_USE_SELF_COLLISION on and off, the
same six pairs are reported at the same distances in the same folded posture (the
deepest link_1 ↔ link_3, -66.6 mm). The flag turns on the physics of collision;
the query is independent of it.

Unmeasured, an empty result could have been taken for "no collision", exactly the
class of silent wrong answer. The flag is left on in the twin anyway, so the same
scene can be used if physics is needed later.

--- URDF cylinders carry a 1 mm margin ---

Measured (2026-09-05) against known separations:

    shape                                    error
    box (URDF)                               0.000 mm
    cylinder (URDF, default)                -1.000 mm   identical at every distance
    cylinder (URDF_USE_IMPLICIT_CYLINDER)    0.000 mm

PyBullet turns URDF cylinders into a convex hull with a 1 mm margin by default. In
our arm link_1, link_4 and link_5 are cylinders; link_2 and link_3 are boxes.
Without the flag some clearances come out 1 mm pessimistic and others exact, and
the difference would be taken for a real geometric one.

It had two concrete consequences:
  1. `link_1 <-> table` came out -1.000 mm; not penetration, the base sits exactly
     on the table (0.000). Without the margin question it would wrongly have been
     said that the arm is inside the table.
  2. The bracket clearance table in config/arm_design.yaml (+26.5 mm included) was
     measured with this margin, so it is 1 mm pessimistic. The obstacle is link_5,
     a cylinder.

So the flag is on: the measured number should be the geometry itself. The portable
model of phase 10 (kinematics/collision.py) computes geometric truth; without the
flag every cylinder pair would show a ghost difference of 1 mm.

--- Structural pairs are removed by measurement, not by index ---

The rule "skip neighbouring links" is not enough, as measurement showed: link_4 and
link_5 share the same joint centre (J5 is rotation about the tool axis, with no
translation), and `link_3 <-> link_5` gives the same number as the neighbour pair
`link_3 <-> link_4` in every posture. So a non neighbouring pair can be
structurally nested too.

Structural pairs are therefore found by scanning: if the widest clearance a pair
sees over random valid postures is still negative, the pair never separates in any
posture. That is not a collision but bodies overlapping at the joint. The removed
ones are written into the report so that it is visible what is not measured.
"""

from __future__ import annotations

import argparse
import logging
import math
import random
import statistics
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Optional, Sequence

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import pybullet as pb  # noqa: E402
import pybullet_data  # noqa: E402
from pybullet_utils import bullet_client  # noqa: E402

from common import (  # noqa: E402
    factory,
    log,  # noqa: E402
    part_model,
    settings,
)
from driver.base import DriverError, Pose, RobotDriver, RobotState  # noqa: E402
from kinematics import collision, frames  # noqa: E402
from skills import cycle  # noqa: E402
from skills import guard as guard_module  # noqa: E402
from skills.cell import Cell  # noqa: E402

_logger = logging.getLogger("app.measure_collision")

# Threshold checking that twin and production scene have not diverged. In two scenes
# built from the same numbers the flange pose must be identical at the bit level; the
# threshold only leaves room for floating point noise.
_TWIN_CONSISTENCY_M = 1e-9

# Query distance used during the structural scan. Since what is measured when looking
# for structural pairs is "does this pair ever separate", it is enough for the query
# to see just above zero; a larger value only slows it down.
_STRUCTURAL_SCAN_DISTANCE_M = 0.001

# Value the widest clearance of a pair has to stay below to count as "never
# separated". Comparing against zero is not enough, as measured: two exactly touching
# pairs (base/table and tool/wrist) give +1.6e-17 and +3.2e-8 m, geometrically zero
# and positive in floating point.
#
# The threshold was put into a measured gap, not chosen (200 random postures):
#     widest clearance of structural pairs        <= 3.2e-8 m
#     widest clearance of every separating pair   >  1.0e-3 m (query horizon)
# Five orders of magnitude lie between, with no pair in the middle. 1e-6 is ~30 times
# the noise and a thousandth of the horizon. The same value and reason are in
# `_CONSISTENCY_M` of kinematics/analytic.py: a physical quantity does not get a
# threshold at the order of floating point noise (PROJECT.md §14, 2026-09-05).
_STRUCTURAL_THRESHOLD_M = 1e-6


@dataclass
class PairRecord:
    """Narrowest clearance a body pair saw over the whole run."""

    name: str
    tightest_m: float
    joint_angles_rad: tuple[float, ...]
    tip_pose_in_world: tuple[float, float, float]
    sample_no: int


@dataclass(frozen=True)
class Segment:
    """Profile of one motion (go/descent/lift) against the watched pair.

    deepest_m: smallest clearance seen during the motion, the overshoot.
    final_m: clearance when the motion ended, the settled value.
    The difference is how far the arm dipped and came back out.
    """

    deepest_m: float
    end_value_m: float


class Twin:
    """Measurement scene: a second world built from the same settings and never stepped.

    Only what is not in the production scene is added here: the rough body of the
    screwdriver tip. Everything else (floor, furniture, part, robot with bracket, now a
    URDF link) is built from the same settings files at the same poses.
    """

    def __init__(
        self,
        robot_cfg: dict[str, Any],
        cell_cfg: dict[str, Any],
        part_cfg: dict[str, Any],
    ) -> None:
        self._robot_cfg = robot_cfg
        self._cell_cfg = cell_cfg
        self._part_cfg = part_cfg

        self._client = bullet_client.BulletClient(pb.DIRECT)
        self._client.setAdditionalSearchPath(pybullet_data.getDataPath())

        self._base_in_world = _pose_from_settings(
            settings.get(cell_cfg, "cell.robot_base_in_world")
        )
        self._robot = self._load_robot()
        self._joint_indices = self._find_joints()
        self._link_names = self._read_link_names()
        self._flange_index = self._link_index(
            str(settings.get(robot_cfg, "robot.tip_link_name"))
        )

        self._obstacles = self._load_obstacles()
        self._tool, self._tool_offset_in_flange = self._load_tool()
        self._part: Optional[int] = None

        # Structural pairs are filled by measurement (find_structural_pairs).
        self._structural: set[str] = set()

    # --- setup -----------------------------------------------------------

    def _load_robot(self) -> int:
        return self._client.loadURDF(
            _urdf_path(
                settings.get(self._robot_cfg, "robot.urdf.source"),
                settings.get(self._robot_cfg, "robot.urdf.path"),
            ),
            basePosition=self._base_in_world.position_m,
            baseOrientation=self._base_in_world.orientation_quat,
            useFixedBase=bool(settings.get(self._robot_cfg, "robot.urdf.fixed_base")),
            # Without IMPLICIT_CYLINDER the cylinder links carry a 1 mm margin (see
            # the measurement at the top of the file). SELF_COLLISION turns on the
            # physics; the query works without it, but it is ready if the twin should
            # ever be stepped.
            flags=pb.URDF_USE_SELF_COLLISION | pb.URDF_USE_IMPLICIT_CYLINDER,
        )

    def _find_joints(self) -> list[int]:
        indices = []
        for idx in range(self._client.getNumJoints(self._robot)):
            if self._client.getJointInfo(self._robot, idx)[2] in (
                pb.JOINT_REVOLUTE,
                pb.JOINT_PRISMATIC,
            ):
                indices.append(idx)
        return indices

    def _read_link_names(self) -> dict[int, str]:
        names = {-1: self._client.getBodyInfo(self._robot)[0].decode()}
        for idx in range(self._client.getNumJoints(self._robot)):
            names[idx] = self._client.getJointInfo(self._robot, idx)[12].decode()
        return names

    def _link_index(self, name: str) -> int:
        for idx, link_name in self._link_names.items():
            if link_name == name:
                return idx
        raise DriverError(f"link not found in the twin: {name}")

    def _load_obstacles(self) -> dict[str, int]:
        """Floor and furniture, from the same settings as the production scene."""
        obstacles = {
            "ground": self._client.loadURDF(
                _urdf_path(
                    settings.get(self._cell_cfg, "cell.ground.source"),
                    settings.get(self._cell_cfg, "cell.ground.path"),
                )
            )
        }
        for box in settings.if_present(self._cell_cfg, "cell.boxes", []):
            pose = _pose_from_settings(settings.get(box, "pose_in_world"))
            obstacles[str(settings.get(box, "name"))] = self._make_box(
                settings.get(box, "size_m"), pose
            )
        return obstacles

    def _load_tool(self) -> tuple[Optional[int], Optional[Pose]]:
        """Rough body of the screwdriver tip; this one exists in no scene.

        config/tools/screwdriver_tip.yaml carries a `collision:` section whose
        comment says phase 10 (collision) will read it; until now it was not read.
        The consequence: the tip goes down onto the plate, enters the hole, and
        since it has no body that can collide, no contact appears anywhere. The
        measurement cannot say "the clearance is this much" without closing this
        gap.

        A cylinder from the flange face towards the TCP, centred halfway between.
        """
        tool_path = settings.if_present(self._cell_cfg, "tool.definition_file")
        if tool_path is None:
            return None, None
        tool_cfg = settings.load(str(tool_path))
        collision = settings.if_present(tool_cfg, "tool.collision")
        if collision is None:
            return None, None

        length_m = float(settings.get(collision, "length_m"))
        radius_m = float(settings.get(collision, "radius_m"))
        body = self._client.createMultiBody(
            baseMass=0.0,
            baseCollisionShapeIndex=self._client.createCollisionShape(
                pb.GEOM_CYLINDER, radius=radius_m, height=length_m
            ),
        )
        return body, Pose.from_rpy([0.0, 0.0, length_m / 2.0], [0.0, 0.0, 0.0])

    def _make_box(self, size_m: Sequence[float], pose_in_world: Pose) -> int:
        half = [float(dimension) / 2.0 for dimension in size_m]
        return self._client.createMultiBody(
            baseMass=0.0,
            baseCollisionShapeIndex=self._client.createCollisionShape(
                pb.GEOM_BOX, halfExtents=half
            ),
            basePosition=pose_in_world.position_m,
            baseOrientation=pose_in_world.orientation_quat,
        )

    # --- every round ----------------------------------------------------

    def put_part(self, pose_in_world: Pose) -> None:
        """Puts the part at the same pose in the twin.

        The part is a single collision box in sim/scene.py; holes and screw heads are
        visual child shapes only (all linkCollisionShapeIndices are -1). So the box
        is exactly the same geometry, not an approximation.
        """
        if self._part is None:
            self._part = self._make_box(
                settings.get(self._part_cfg, "part.body.size_m"), pose_in_world
            )
            self._obstacles["part"] = self._part
        else:
            self._client.resetBasePositionAndOrientation(
                self._part, pose_in_world.position_m, pose_in_world.orientation_quat
            )

    # --- every sample ---------------------------------------------------

    def set_configuration(self, joint_angles_rad: Sequence[float]) -> Pose:
        """Brings the twin to the given posture and returns the flange pose in the twin."""
        for idx, angle in zip(self._joint_indices, joint_angles_rad):
            self._client.resetJointState(self._robot, idx, float(angle))

        state = self._client.getLinkState(self._robot, self._flange_index)
        flange_in_world = Pose(
            position_m=tuple(state[4]), orientation_quat=tuple(state[5])
        )
        # The bracket is not moved: being a URDF link, giving the joint angles puts
        # it in the right place by itself (step 1c). The tool is still a separate
        # body.
        if self._tool is not None:
            tool_in_world = frames.compose(flange_in_world, self._tool_offset_in_flange)
            self._client.resetBasePositionAndOrientation(
                self._tool, tool_in_world.position_m, tool_in_world.orientation_quat
            )
        return flange_in_world

    def _bodies(self) -> list[tuple[str, int, int]]:
        """Every body whose clearance is measured: (name, pybullet body, link index).

        The arm links, camera bracket included, are links of a single body; only the
        tool is a separate body (it is not in the URDF). The distinction changes only
        the form of the query, not what is measured.

        Until 2026-09-06 the bracket was a box added here by hand; when step 1c put it
        into the URDF, this list started getting it from the link names by itself.
        That is why the pair name is "camera_bracket".
        """
        bodies = [
            (name, self._robot, link) for link, name in sorted(self._link_names.items())
        ]
        if self._tool is not None:
            bodies.append(("tool", self._tool, -1))
        return bodies

    def pairs(self) -> list[tuple[str, tuple[int, int], tuple[int, int]]]:
        """All pairs to measure: body-body and body-obstacle."""
        bodies = self._bodies()
        output = []
        for order, (name_a, body_a, link_a) in enumerate(bodies):
            for name_b, body_b, link_b in bodies[order + 1:]:
                output.append(
                    (f"{name_a} <-> {name_b}", (body_a, link_a), (body_b, link_b))
                )
            for obstacle_name, obstacle in self._obstacles.items():
                output.append(
                    (f"{name_a} <-> {obstacle_name}", (body_a, link_a), (obstacle, -1))
                )
        return output

    def find_structural_pairs(
        self,
        limits: Sequence[tuple[float, float]],
        sample_count: int,
        seed: int,
    ) -> dict[str, float]:
        """Finds by measurement the pairs that separate in no posture.

        If the widest clearance a pair sees over random valid postures is still
        negative, the pair is bodies overlapping at the joint; it is not a collision
        and is removed from the measurement.

        Why not by index arithmetic: link_4 and link_5 share a joint centre, so the
        non neighbouring link_3 <-> link_5 comes out structural too (measurement at
        the top of the file). A "skip neighbours" rule would miss it and leave the
        guard a permanent false alarm.

        The part is deliberately left out: it is put somewhere else every round and
        cannot be structural. The scan runs before the part enters the scene.
        """
        picker = random.Random(seed)
        widest: dict[str, float] = {}
        for _ in range(sample_count):
            configuration = [picker.uniform(lower, upper) for lower, upper in limits]
            self.set_configuration(configuration)
            for name, (body_a, link_a), (body_b, link_b) in self.pairs():
                clearance = self._nearest_m(body_a, body_b, link_a, link_b)
                if clearance is None:
                    widest[name] = float("inf")
                elif clearance > widest.get(name, float("-inf")):
                    widest[name] = clearance

        self._structural = {
            name for name, value in widest.items() if value < _STRUCTURAL_THRESHOLD_M
        }
        return {name: widest[name] for name in self._structural}

    @property
    def structural(self) -> set[str]:
        return self._structural

    def clearances(self, scan_distance_m: float) -> list[tuple[str, float]]:
        """Clearances of all non structural pairs. Negative = nested."""
        result: list[tuple[str, float]] = []
        for name, (body_a, link_a), (body_b, link_b) in self.pairs():
            if name in self._structural:
                continue
            clearance = self._nearest_m(
                body_a, body_b, link_a, link_b, scan_distance_m
            )
            if clearance is not None:
                result.append((name, clearance))
        return result

    def _nearest_m(
        self,
        body_a: int,
        body_b: int,
        link_a: int,
        link_b: int,
        distance_m: float = _STRUCTURAL_SCAN_DISTANCE_M,
    ) -> Optional[float]:
        points = self._client.getClosestPoints(
            body_a, body_b, distance_m, linkIndexA=link_a, linkIndexB=link_b
        )
        if not points:
            return None
        return min(float(point[8]) for point in points)

    def disconnect(self) -> None:
        self._client.disconnect()


class Measurement:
    """Narrowest clearances accumulated over the run."""

    def __init__(
        self, twin: Twin, scan_distance_m: float, sampling: int, watched_pair: str
    ) -> None:
        self._twin = twin
        self._scan_distance_m = scan_distance_m
        self._sampling = sampling
        self.sample = 0
        self.skipped_samples = 0
        self.pairs: dict[str, PairRecord] = {}

        # --- motion segment profile (V1b) ---
        # Overshoot and settled error are different things with different fixes:
        # overshoot is the deepest point during motion, settled error the value when
        # the motion ends. Taking both from the same run also removes the error of
        # comparing two separate runs.
        self._watched_pair = watched_pair
        self._segment_deepest_m: Optional[float] = None
        self._segment_last_m: Optional[float] = None
        self.segments: list[Segment] = []

    def sample_once(
        self,
        joint_angles_rad: Sequence[float],
        flange_pose_in_world: Pose,
        tip_pose_in_world: Pose,
    ) -> None:
        self.sample += 1
        if self.sample % self._sampling != 0:
            self.skipped_samples += 1
            return

        twin_flange = self._twin.set_configuration(joint_angles_rad)
        error_m = twin_flange.position_distance_m(flange_pose_in_world)
        if error_m > _TWIN_CONSISTENCY_M:
            raise DriverError(
                f"the twin diverged from the generated scene: flange error {error_m:.3e} m (limit "
                f"{_TWIN_CONSISTENCY_M:.0e}). The "
                "measured scene is wrong."
            )

        for name, clearance_m in self._twin.clearances(self._scan_distance_m):
            if name == self._watched_pair:
                self._segment_last_m = clearance_m
                if (
                    self._segment_deepest_m is None
                    or clearance_m < self._segment_deepest_m
                ):
                    self._segment_deepest_m = clearance_m
            record = self.pairs.get(name)
            if record is None or clearance_m < record.tightest_m:
                self.pairs[name] = PairRecord(
                    name=name,
                    tightest_m=clearance_m,
                    joint_angles_rad=tuple(float(angle) for angle in joint_angles_rad),
                    tip_pose_in_world=tip_pose_in_world.position_m,
                    sample_no=self.sample,
                )

    def close_segment(self) -> None:
        """A motion ended: the deepest and final values of that motion are recorded.

        The wrapper calls this when `is_done()` turns from False to True, that is,
        exactly when the driver says the motion is over.
        """
        if self._segment_deepest_m is None or self._segment_last_m is None:
            return
        self.segments.append(
            Segment(
                deepest_m=self._segment_deepest_m,
                end_value_m=self._segment_last_m,
            )
        )
        self._segment_deepest_m = None
        self._segment_last_m = None

    def pressing_segments(self) -> list["Segment"]:
        """Motions ending below the commanded plane: the contact descents.

        The criterion is the final value of the segment, not its deepest point. The
        difference matters and was found by measurement: since the lift motion starts
        from the already pressed point, its deepest point is negative too, and a
        "deepest < 0" criterion took lifts for contacts (28 segments in 5 rounds,
        while there were 15 descents).

        The final value criterion needs no threshold and separates by itself: a
        descent ends at the bottom (negative), approach and lift end 60 mm above the
        plate (positive). No height threshold has to be made up.
        """
        return [segment for segment in self.segments if segment.end_value_m < 0.0]

    def dip_segment_count(self) -> int:
        """Motions that go below the plane and end above it.

        Today these are the lifts. If the number grows unexpectedly there is a motion
        that misses its descent target, and it should not stay silent.
        """
        return sum(
            1
            for segment in self.segments
            if segment.deepest_m < 0.0 <= segment.end_value_m
        )

    def vertical_report(self) -> dict[str, Any]:
        """Overshoot and settled error taken apart. All in mm."""
        pressers = self.pressing_segments()
        if not pressers:
            return {"contact_descent": 0, "segment": len(self.segments)}
        deepest_values = [-segment.deepest_m * 1000.0 for segment in pressers]
        ends_values = [-segment.end_value_m * 1000.0 for segment in pressers]
        retractions = [
            (segment.end_value_m - segment.deepest_m) * 1000.0 for segment in pressers
        ]
        return {
            "segment": len(self.segments),
            "contact_descent": len(pressers),
            "dipped_ending_above": self.dip_segment_count(),
            # Deepest point reached during the motion: overshoot.
            "overshoot_mean_mm": round(statistics.mean(deepest_values), 3),
            "overshoot_deepest_mm": round(max(deepest_values), 3),
            # Value when the motion ended: settled error.
            "settled_mean_mm": round(statistics.mean(ends_values), 3),
            "settled_deepest_mm": round(max(ends_values), 3),
            # The difference: how far the arm dipped and came back.
            "retreat_mean_mm": round(statistics.mean(retractions), 3),
            "retreat_max_mm": round(max(retractions), 3),
        }

    def report(self) -> dict[str, Any]:
        if not self.pairs:
            return {"status": "no pair came within the scan distance", "sample": self.sample}
        ordered = sorted(self.pairs.values(), key=lambda record: record.tightest_m)
        tightest = ordered[0]
        return {
            "sample": self.sample,
            "measured_samples": self.sample - self.skipped_samples,
            "pair_count": len(self.pairs),
            "min_clearance_mm": round(tightest.tightest_m * 1000.0, 3),
            "closest_pair": tightest.name,
            "overlapping_pair_count": sum(1 for record in ordered if record.tightest_m < 0.0),
        }

    def ordered_pairs(self) -> list[PairRecord]:
        return sorted(self.pairs.values(), key=lambda record: record.tightest_m)


class ProductionReader:
    """Reads the posture from the production scene without stepping it.

    Why it is needed, found by measurement and a bug in the tool itself: the
    driver's `get_state()` advances the simulation one step
    (sim/pybullet_driver.py, the `_advance()` inside `get_state`). When the
    sampler called it, two steps were taken per poll instead of one; since the
    motion loop is `while not is_done()`, arrival was checked every two steps
    instead of every step, and the arm overshot its target more.

    So the measurement was spoiling the trajectory it measured, the very thing
    this tool rejects at the top of the file. The posture is therefore read
    straight from the production client: getJointStates and getLinkState do not
    advance the simulation.

    The robot body is found by name; no private field of the driver is reached
    into.
    """

    def __init__(self, client: Any, robot_name: str, tip_link_name: str) -> None:
        self._client = client
        self._body = self._find_body(robot_name)
        self._joint_indices = [
            idx
            for idx in range(client.getNumJoints(self._body))
            if client.getJointInfo(self._body, idx)[2]
            in (pb.JOINT_REVOLUTE, pb.JOINT_PRISMATIC)
        ]
        self._flange_index = self._link_index(tip_link_name)

    def _find_body(self, robot_name: str) -> int:
        for order in range(self._client.getNumBodies()):
            identity = self._client.getBodyUniqueId(order)
            if self._client.getBodyInfo(identity)[1].decode() == robot_name:
                return identity
        raise DriverError(f"robot body not found in the generated scene: {robot_name}")

    def _link_index(self, name: str) -> int:
        for idx in range(self._client.getNumJoints(self._body)):
            if self._client.getJointInfo(self._body, idx)[12].decode() == name:
                return idx
        raise DriverError(f"link not found in the generated scene: {name}")

    def configuration(self) -> tuple[tuple[float, ...], Pose]:
        """Joint angles and the world pose of the flange. Does not advance the simulation."""
        states = self._client.getJointStates(self._body, self._joint_indices)
        angles = tuple(float(state[0]) for state in states)
        link = self._client.getLinkState(
            self._body, self._flange_index, computeForwardKinematics=1
        )
        return angles, Pose(position_m=tuple(link[4]), orientation_quat=tuple(link[5]))


class SampledArm(RobotDriver):
    """Wraps the driver and takes a sample at every poll.

    Why a wrapper: `is_done()` is called in a tight loop inside the motion loop and
    advances the simulation one step (in a run without real time). So every call is
    one sim step and exactly that is the sampling point. Production code does not
    change.

    No method of the driver is called while sampling (see ProductionReader): even
    `get_state()` advances the simulation and would change the trajectory.
    """

    def __init__(
        self,
        arm: RobotDriver,
        measurement: Measurement,
        reader: ProductionReader,
        tool_offset_in_flange: Pose,
    ) -> None:
        self._arm = arm
        self._measurement = measurement
        self._reader = reader
        self._tool_offset_in_flange = tool_offset_in_flange
        self._previous_done = True

    def is_done(self) -> bool:
        rounds_done = self._arm.is_done()
        angles, flange_in_world = self._reader.configuration()
        self._measurement.sample_once(
            angles,
            flange_in_world,
            frames.compose(flange_in_world, self._tool_offset_in_flange),
        )
        # The False -> True transition is the moment a motion ends. The sample is
        # taken first, so that the last posture of the motion enters the segment.
        if rounds_done and not self._previous_done:
            self._measurement.close_segment()
        self._previous_done = rounds_done
        return rounds_done

    # --- everything else is passed through unchanged ---------------------

    def connect(self) -> None:
        self._arm.connect()

    def disconnect(self) -> None:
        self._arm.disconnect()

    def get_state(self) -> RobotState:
        return self._arm.get_state()

    def move_joints(self, target_joint_angles_rad, speed_scale=None) -> None:
        self._arm.move_joints(target_joint_angles_rad, speed_scale)

    def move_to_pose(self, target_pose_in_robot_base, speed_scale=None) -> None:
        self._arm.move_to_pose(target_pose_in_robot_base, speed_scale)

    def move_linear(self, target_pose_in_robot_base, speed_scale=None) -> None:
        self._arm.move_linear(target_pose_in_robot_base, speed_scale)

    def stop(self) -> None:
        self._arm.stop()

    def set_tip_offset(self, offset_pose_in_flange_frame) -> None:
        self._arm.set_tip_offset(offset_pose_in_flange_frame)

    def forward_kinematics(self, joint_angles_rad) -> Pose:
        return self._arm.forward_kinematics(joint_angles_rad)

    def inverse_kinematics(self, target_pose_in_robot_base, seed_angles_rad=None):
        return self._arm.inverse_kinematics(target_pose_in_robot_base, seed_angles_rad)

    def joint_limits_rad(self):
        return self._arm.joint_limits_rad()


def _obstacles_to_boxes(
    cell_cfg: dict[str, Any], part_cfg: dict[str, Any], part_pose_in_world: Pose
) -> list["collision.Box"]:
    """Furniture and part, in the robot base frame the portable model expects.

    The model works in the base frame (the kinematics/analytic.py chain starts
    there); twin and scene are in the world frame. The transform is done once
    here so that the two frames do not mix (docs/CODING_RULES.md: every
    coordinate carries its frame in its name).
    """
    base = _pose_from_settings(settings.get(cell_cfg, "cell.robot_base_in_world"))
    obstacles = []
    for box in settings.if_present(cell_cfg, "cell.boxes", []):
        pose_in_world = _pose_from_settings(settings.get(box, "pose_in_world"))
        obstacles.append(
            collision.Box.from_pose(
                str(settings.get(box, "name")),
                frames.express_in_frame(pose_in_world, base),
                settings.get(box, "size_m"),
            )
        )
    obstacles.append(
        collision.Box.from_pose(
            "part",
            frames.express_in_frame(part_pose_in_world, base),
            settings.get(part_cfg, "part.body.size_m"),
        )
    )
    return obstacles


def _pair_key(name: str) -> frozenset:
    """Makes a pair name independent of order.

    The twin names pairs by link index, the model by its own body order;
    "a <-> b" and "b <-> a" are the same pair.
    """
    return frozenset(part.strip() for part in name.split("<->"))


def validate_model(
    twin: Twin,
    model: "collision.ArmModel",
    obstacles: Sequence["collision.Box"],
    limits: Sequence[tuple[float, float]],
    start_angles: Sequence[float],
    options: argparse.Namespace,
) -> int:
    """Tests the portable model against PyBullet: acceptance of phase 10 step 2.

    The criterion is one way: the model may not call clean any posture PyBullet
    calls a collision (zero false cleans). The other direction is free and is
    measured: the model is pessimistic (box section links are wrapped with the
    circumscribed radius, and the sampling margin is subtracted from the
    capsule-box distance), so it is expected to give numbers smaller than the true
    clearance. How much is measured, not assumed.
    """
    picker = random.Random(options.seed)
    structural = model.structural_pairs(start_angles) | collision.bolted_pairs(
        model, start_angles, obstacles[0], options.model_step
    )
    twin.find_structural_pairs(limits, options.structural_samples, options.seed)

    # Split by region, and measurement made that necessary. In deep
    # penetrations that both call a collision, the model can report a shallower
    # penetration than PyBullet (measured: 14.1 mm), because the point-box
    # measure is "distance to the nearest face" while PyBullet's is the
    # separation distance along the contact normal. In the negative region the
    # two are different quantities.
    #
    # This is harmless, but looking at one number the model would seem
    # "optimistic". The region that decides is around zero: if the sign flips
    # there, the guard calls dirty clean. Measured (500 postures): the largest
    # optimism in the decision region is -0.021 mm, so the model is never above
    # PyBullet there.
    _DECISION_BAND_M = 0.005
    false_clear: list[tuple[str, float, float]] = []
    most_optimistic_in_band = (-math.inf, "")
    most_optimistic_deep = (-math.inf, "")
    pessimism_values: list[float] = []
    band_samples = 0
    compared = 0

    for sample in range(options.model_sample):
        configuration = [picker.uniform(lower, upper) for lower, upper in limits]
        twin.set_configuration(configuration)
        actual = {
            _pair_key(name): clearance
            for name, clearance in twin.clearances(options.scan_distance)
        }
        estimate = collision.clearances(
            model, configuration, obstacles, options.model_step, structural
        )
        for name, model_m in estimate.items():
            key = _pair_key(name)
            if key not in actual:
                continue
            pybullet_m = actual[key]
            compared += 1
            difference = model_m - pybullet_m
            pessimism_values.append(-difference)
            if pybullet_m > -_DECISION_BAND_M:
                band_samples += 1
                if difference > most_optimistic_in_band[0]:
                    most_optimistic_in_band = (difference, name)
            elif difference > most_optimistic_deep[0]:
                most_optimistic_deep = (difference, name)
            if pybullet_m < 0.0 <= model_m:
                false_clear.append((name, pybullet_m, model_m))

    log.event(
        _logger, "model_validation",
        configuration=options.model_sample,
        compared_pairs=compared,
        false_clear=len(false_clear),
        band_samples=band_samples,
        most_optimistic_in_band_mm=round(most_optimistic_in_band[0] * 1000.0, 4),
        most_optimistic_in_band_pair=most_optimistic_in_band[1],
        most_optimistic_deep_mm=round(most_optimistic_deep[0] * 1000.0, 4)
        if most_optimistic_deep[0] > -math.inf else None,
        pessimism_mean_mm=round(statistics.mean(pessimism_values) * 1000.0, 3)
        if pessimism_values else None,
        pessimism_max_mm=round(max(pessimism_values) * 1000.0, 3)
        if pessimism_values else None,
        sampling_step_mm=options.model_step * 1000.0,
    )
    for name, pybullet_m, model_m in false_clear[:10]:
        log.error(
            _logger, "false_clear",
            pair=name,
            pybullet_mm=round(pybullet_m * 1000.0, 3),
            model_mm=round(model_m * 1000.0, 3),
        )
    return 1 if false_clear else 0


def main(argv: Optional[list[str]] = None) -> int:
    options = _read_options(argv)

    robot_cfg = settings.load("robot.yaml")
    cell_cfg = settings.load("cell.yaml")
    vision_cfg = settings.load("vision.yaml")
    scenario_cfg = settings.load(options.scenario)
    log.setup(settings.get(cell_cfg, "log"))

    # The measurement run has no window and no real time: every is_done() takes
    # one sim step, and sampling does not depend on the wall clock.
    cell_cfg["simulation"]["gui"] = False
    cell_cfg["simulation"]["real_time"] = False

    for assignment in options.setting:
        _override_setting(robot_cfg, assignment)
        log.event(_logger, "setting_overridden", assignment=assignment)

    arm = factory.make_robot_driver(robot_cfg, cell_cfg)
    arm.connect()
    camera = factory.make_camera(cell_cfg, arm)
    camera.connect()
    part_scene = factory.make_part_scene(cell_cfg, arm)
    if part_scene is None:
        log.error(_logger, "measurement_not_possible", reason="no_twin_on_a_real_cell")
        return 1

    part_cfg = settings.load(
        options.part or settings.get(scenario_cfg, "scenario.part")
    )

    twin = Twin(robot_cfg, cell_cfg, part_cfg)

    if options.validate_model:
        # The validation does not run the cycle: what is compared is geometry, not
        # trajectory. The part is placed once and postures are drawn at random
        # within the joint limits, the same source and seed as the step 0 scan in
        # which 42.1% collided.
        part_pose = part_scene.place()
        twin.put_part(part_pose)
        tool_path = settings.if_present(cell_cfg, "tool.definition_file")
        model = collision.ArmModel.from_settings(
            settings.load(str(settings.get(robot_cfg, "robot.design_file"))),
            settings.load(str(tool_path)) if tool_path else None,
        )
        obstacles = _obstacles_to_boxes(cell_cfg, part_cfg, part_pose)
        try:
            return validate_model(
                twin, model, obstacles, arm.joint_limits_rad(),
                settings.get(robot_cfg, "robot.start_joint_angles_rad"),
                options,
            )
        finally:
            camera.disconnect()
            arm.disconnect()
            twin.disconnect()

    measurement = Measurement(
        twin, options.scan_distance, options.sampling, options.watched_pair
    )
    reader = ProductionReader(
        arm.client(),
        str(settings.get(robot_cfg, "robot.name")),
        str(settings.get(robot_cfg, "robot.tip_link_name")),
    )

    cell = Cell(
        arm=SampledArm(arm, measurement, reader, factory.tool_offset(cell_cfg)),
        camera=camera,
        detector=factory.make_detector(vision_cfg, part_cfg, cell_cfg),
        model=part_model.load(part_cfg),
        robot_cfg=robot_cfg,
        cell_cfg=cell_cfg,
        vision_cfg=vision_cfg,
    )

    # Structural pairs are removed first. The part is not in the scene yet: it is
    # put somewhere else every round and cannot be structural.
    structural = twin.find_structural_pairs(
        arm.joint_limits_rad(), options.structural_samples, options.seed
    )
    log.event(
        _logger, "structural_pairs_removed",
        count=len(structural), sample=options.structural_samples, seed=options.seed,
    )
    for name, widest_m in sorted(structural.items(), key=lambda item: -item[1]):
        log.event(
            _logger, "structural_pair",
            pair=name, widest_clearance_mm=round(widest_m * 1000.0, 3),
        )

    log.event(
        _logger, "collision_measurement_started",
        rounds=options.rounds, sampling=options.sampling,
        scan_distance_mm=options.scan_distance * 1000.0,
        measured_pair=len(twin.pairs()) - len(structural),
    )

    try:
        for round_index in range(options.rounds):
            part_pose = part_scene.place()
            twin.put_part(part_pose)
            outcome = cycle.run_one_round(cell, scenario_cfg)
            if outcome.failed_scan is not None:
                log.warning(
                    _logger, "round_left_unfinished",
                    round_no=round_index + 1, reason=outcome.failed_scan.reason,
                )
    except DriverError as error_of:
        log.error(
            _logger, "measurement_interrupted",
            reason=type(error_of).__name__, message=str(error_of),
        )
        return 1
    finally:
        camera.disconnect()
        arm.disconnect()

    guard_module.clearance_report(cell.guard)
    report = measurement.report()
    log.event(_logger, "collision_measurement_done", **report)
    _write_pairs(measurement, options.pair_count)
    log.event(
        _logger, "vertical_profile", pair=options.watched_pair, **measurement.vertical_report()
    )
    return 0


def _write_pairs(measurement: Measurement, how_many: int) -> None:
    """Writes the narrowest pairs one by one: which geometry is tight in which posture."""
    for record in measurement.ordered_pairs()[:how_many]:
        log.event(
            _logger, "closest_pair_report",
            pair=record.name,
            clearance_mm=round(record.tightest_m * 1000.0, 3),
            joint_rad=[round(angle, 4) for angle in record.joint_angles_rad],
            tip_in_base_m=[round(value, 4) for value in record.tip_pose_in_world],
        )


def _override_setting(source: dict[str, Any], assignment: str) -> None:
    """Overrides a single setting given as `a.b.c=value`.

    Why it exists, for sieving causes (PROJECT.md §3, vertical error): "is it
    overshoot, arc sagitta or torque" can only be answered by changing one variable
    at a time. Editing and restoring the settings file by hand across some seven
    runs is error prone, and a measurement run with an edited file is silently
    mislabelled.

    Only the measurement tool has it. Production code does not take settings from
    here.
    """
    key, _, raw_value = assignment.partition("=")
    if not _:
        raise DriverError(f"a setting override must be written as 'a.b.c=value': {assignment!r}")

    pieces = key.split(".")
    node: Any = source
    for name in pieces[:-1]:
        if not isinstance(node, dict) or name not in node:
            raise DriverError(f"no setting key to override: {key}")
        node = node[name]
    if not isinstance(node, dict) or pieces[-1] not in node:
        raise DriverError(f"no setting key to override: {key}")

    # The type is taken from the current value: whatever the setting is. That
    # avoids the surprise of "1" becoming int and "1.0" float.
    existing = node[pieces[-1]]
    node[pieces[-1]] = type(existing)(raw_value) if existing is not None else raw_value


def _pose_from_settings(record: dict[str, Any]) -> Pose:
    return Pose.from_rpy(settings.get(record, "position_m"), settings.get(record, "rpy_rad"))


def _urdf_path(source: str, path: str) -> str:
    """Resolves the URDF path, by the same rule as sim/pybullet_driver.py."""
    if str(source) == "pybullet_data":
        return str(path)
    return str(Path(__file__).resolve().parent.parent / str(path))


def _read_options(argv: Optional[list[str]]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Collision clearance measurement (phase 10, step 0); fixes nothing"
    )
    parser.add_argument(
        "--rounds", type=int, default=5, help="number of rounds",
    )
    parser.add_argument(
        "--scenario", default="scenarios/hole_tour.yaml", help="scenario recipe file",
    )
    parser.add_argument("--part", help="take the part recipe from here")
    parser.add_argument(
        "--sampling", type=int, default=1,
        help="do a full scan every this many sim steps (1 = every step)",
    )
    parser.add_argument(
        "--scan-distance", type=float, default=0.05,
        help=(
            "pairs farther apart than this are not reported (m). This limits the measurement and "
            "is not a physical threshold; increasing it only slows the run"
        ),
    )
    parser.add_argument(
        "--pair-count", type=int, default=12,
        help="how many pairs to list individually in the report",
    )
    parser.add_argument(
        "--setting", action="append", default=[], metavar="a.b.c=value",
        help=(
            "override a single setting from robot.yaml (for the reason filter); may be given "
            "more than once"
        ),
    )
    parser.add_argument(
        "--watched-pair", default="tool <-> part",
        help=(
            "pair to take the vertical profile of; its clearance is the signed position of the "
            "tip relative to the commanded plane"
        ),
    )
    parser.add_argument(
        "--validate-model", action="store_true",
        help=(
            "test kinematics/collision.py against PyBullet (phase 10, step 2). No cycle is run; "
            "the acceptance criterion is zero false clears"
        ),
    )
    parser.add_argument(
        "--model-sample", type=int, default=500,
        help="number of random poses used for validation",
    )
    parser.add_argument(
        "--model-step", type=float, default=0.002,
        help=(
            "segment sampling step for the capsule-box distance (m). Half of it is subtracted "
            "from the result as margin; smaller sharpens the model, larger makes it more "
            "pessimistic"
        ),
    )
    parser.add_argument(
        "--structural-samples", type=int, default=200,
        help="number of random poses used to remove structural pairs",
    )
    parser.add_argument(
        "--seed", type=int,
        default=int(settings.get(settings.load("robot.yaml"), "ik.verification.random_seed")),
        help="random seed of the structural scan (default: the measurement seed in robot.yaml)",
    )
    return parser.parse_args(argv)


if __name__ == "__main__":
    sys.exit(main())
