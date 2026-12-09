"""Collision guard before motion (phase 10, step 3).

Why it exists, in a measured number: the only check the driver makes before a
motion is the joint limit, and inside the limits 42.1% of 5000 postures
collide, the deepest by -157.7 mm (PROJECT.md §3, phase 10 step 0). Nothing had
been keeping the task path clean; it was only luck of where the targets fell.

Before the command is given
---------------------------

The guard scans the path in advance, and if it is risky the arm does not move at
all; it does not watch during motion. The reason: stopping after a motion has
started is late on a real arm by the braking distance, which is not modelled.
Not starting is the only guarantee that can be measured.

Two classes of pairs, because contact is the task
-------------------------------------------------

`descent_depth_m: 0.0` means the tip touches the plate surface (§2, no screw is
driven). So a single rule "clearance ≥ margin" cannot be written:

  1. Must never touch: link↔furniture, link↔link, bracket↔everything,
     tool↔table.
  2. Touching is the task: tool↔part. The pair is not removed from the scan,
     though: the plate is modelled with holes, and the exemption is only the
     cylinder of the commanded target hole.

The reason for the second is a blind spot: had the pair been exempted entirely,
then when the fit drifted or a target landed on solid surface the guard would
say "that pair is exempt anyway" and the tool would dive into the plate. With
the holed model that case is caught before motion.

What it does not cover (and software does not pretend to)
---------------------------------------------------------

A foreign object on the table, the plate slipping and a motor stalling are not
prevented by this guard: a check before motion only knows the world it models.
Their safeguard is current or force measurement, which belongs to the
electronics of §5 (phases 13/14).
"""

from __future__ import annotations

import logging
import math
from dataclasses import dataclass
from typing import Any, Optional, Sequence

import numpy as np

from common import log, settings
from common.part_model import PartModel
from driver.base import DriverError, Pose, RobotDriver
from kinematics import collision, frames

_logger = logging.getLogger(__name__)


@dataclass(frozen=True)
class AllowedHole:
    """The only place the tool is allowed to touch the plate: the commanded hole.

    To touch, not to enter, and that difference was learned by measurement. The
    first design assumed the tool went through the hole and computed the allowance
    radius as `hole/2 - tool/2`. The real numbers:

        hole diameter 12 mm  -> radius 6.0 mm
        tool diameter 16 mm  -> radius 8.0 mm

    So the tip does not fit into the hole, and that is correct: §2 drives no screw,
    the tip stops at the hole mouth (`descent_depth_m: 0.0`). The formula gave a
    negative radius, which switched the exemption off entirely, and the guard
    rejected every descent.

    The right criterion is where the tip touches: as long as the tool axis stays
    within the hole mouth, contact is the task. If it touches elsewhere on the plate
    (the fit drifted, the target landed on solid surface, the taught pose is wrong),
    that contact is not the task and the motion is rejected.

    Depth is not this class's job: the press budget measures it (skills/motion.py),
    because pressing arises during motion and cannot be seen by scanning the path
    beforehand.
    """

    center_in_base: np.ndarray
    radius_m: float


@dataclass(frozen=True)
class GuardResult:
    """Result of one path scan."""

    safe: bool
    pair: str
    clearance_m: float
    waypoint: int


class Guard:
    """Scans a path with the portable model. Knows neither PyBullet nor the driver."""

    def __init__(
        self,
        model: collision.ArmModel,
        furniture: Sequence[collision.Box],
        margin_m: float,
        sampling_step_m: float,
        joint_step_rad: float,
        mount_box_name: Optional[str],
        start_angles: Sequence[float],
    ) -> None:
        self._model = model
        self._furniture = list(furniture)
        self._margin_m = margin_m
        self._sampling_step_m = sampling_step_m
        self._joint_step_rad = joint_step_rad
        self._part: Optional[collision.Box] = None
        self._part_pose_in_base: Optional[Pose] = None
        self._part_model: Optional[PartModel] = None

        self._skipped = model.structural_pairs(start_angles)
        mount = next(
            (k for k in self._furniture if k.name == mount_box_name), None
        )
        if mount is not None:
            self._skipped |= collision.bolted_pairs(
                model, start_angles, mount, sampling_step_m
            )

        # The tightest clearance actually seen on the task path, accumulated so
        # the margin can be chosen from measurement rather than assumption.
        self.observed_tightest_m = math.inf
        self.observed_tightest_pair = ""
        self.checked_moves = 0
        self.rejected_moves = 0

    @classmethod
    def from_settings(
        cls,
        robot_cfg: dict[str, Any],
        cell_cfg: dict[str, Any],
    ) -> Optional["Guard"]:
        """Builds from settings; returns None if `collision.enabled` is off.

        None means "no guard", and the caller meets that knowingly: a guard that is
        silently disabled is worse than no guard.
        """
        collision_cfg = settings.if_present(robot_cfg, "collision")
        if collision_cfg is None:
            # The settings section is missing altogether. Since `if_present()` silently
            # returns None, this gives the same result whether the section was deleted
            # or its name misspelt, and until 2026-09-21 not even one log line came out:
            # the guard switched off, every motion ran unguarded, and it showed nowhere.
            # That contradicted this docstring's own sentence, "a guard that is
            # silently disabled is worse than no guard".
            log.warning(
                _logger,
                "guard_setup_failed",
                reason="no_collision_section",
                effect="moves will run unguarded",
            )
            return None
        if not bool(settings.if_present(collision_cfg, "enabled", True)):
            # Deliberately switched off. Still logged: which measurement was taken
            # unguarded is a question that gets asked later.
            log.warning(
                _logger,
                "guard_disabled",
                reason="collision.enabled=false",
                effect="moves will run unguarded",
            )
            return None

        tool_path = settings.if_present(cell_cfg, "tool.definition_file")
        model = collision.ArmModel.from_settings(
            settings.load(str(settings.get(robot_cfg, "robot.design_file"))),
            settings.load(str(tool_path)) if tool_path else None,
        )

        base = _pose_from_settings(settings.get(cell_cfg, "cell.robot_base_in_world"))
        furniture = [
            collision.Box.from_pose(
                str(settings.get(box, "name")),
                frames.express_in_frame(
                    _pose_from_settings(settings.get(box, "pose_in_world")), base
                ),
                settings.get(box, "size_m"),
            )
            for box in settings.if_present(cell_cfg, "cell.boxes", [])
        ]

        return cls(
            model=model,
            furniture=furniture,
            margin_m=float(settings.get(collision_cfg, "guard_margin_m")),
            sampling_step_m=float(settings.get(collision_cfg, "model_sampling_step_m")),
            joint_step_rad=float(settings.get(collision_cfg, "joint_waypoint_spacing_rad")),
            mount_box_name=settings.if_present(
                cell_cfg, "cell.robot_base_in_world.mounted_on_box"
            ),
            start_angles=settings.get(robot_cfg, "robot.start_joint_angles_rad"),
        )

    @property
    def tool_radius_m(self) -> float:
        return self._model.tool_radius_m

    # --- scene knowledge -------------------------------------------------

    def report_part(
        self,
        part_pose_in_base: Optional[Pose],
        size_m: Optional[Sequence[float]],
        model: Optional[PartModel] = None,
    ) -> None:
        """Takes the part position from the fit, not from the truth the sim knows.

        Same principle as the screen's rule (PROJECT.md §4): the guard relies only on a
        number that can be obtained in a real cell. Without a fit the part is not in
        the obstacle list either, on purpose: an invented part pose is worse than not
        guarding against an obstacle that is not there.
        """
        self._part_pose_in_base = part_pose_in_base
        self._part_model = model
        if part_pose_in_base is None or size_m is None:
            self._part = None
            return
        self._part = collision.Box.from_pose("part", part_pose_in_base, size_m)

    def _obstacles(self) -> list[collision.Box]:
        return self._furniture + ([self._part] if self._part is not None else [])

    # --- path scan -------------------------------------------------------

    def joint_path(
        self, start_angles: Sequence[float], target_angles: Sequence[float]
    ) -> list[tuple[float, ...]]:
        """Waypoints of a free motion, straight in joint space.

        The driver drives all joints to the target at once (POSITION_CONTROL), so the
        path followed is close to a straight line in joint space. The number of
        waypoints comes from the joint that moves most: no joint turns more than
        `joint_waypoint_spacing_rad` between two waypoints.
        """
        if target_angles is None:
            raise DriverError("the guard cannot build a path to an unsolvable target")
        start = np.asarray(start_angles, dtype=float)
        target = np.asarray(target_angles, dtype=float)
        largest = float(np.max(np.abs(target - start))) if target.size else 0.0
        step = max(2, int(math.ceil(largest / self._joint_step_rad)) + 1)
        return [
            tuple(start + (target - start) * ratio)
            for ratio in np.linspace(0.0, 1.0, step)
        ]

    def inspect(
        self,
        configurations: Sequence[Sequence[float]],
        allowed_hole: Optional[AllowedHole] = None,
    ) -> GuardResult:
        """Scans a sequence of postures. Stops at the first risky waypoint and reports it.

        The early exit is deliberate: the decision is already made (no motion) and what
        there is to report is the first violation; the arm will not even get that far.
        """
        self.checked_moves += 1
        obstacles = self._obstacles()
        for order, angles in enumerate(configurations):
            bodies = {g.name: g for g in self._model.bodies(angles)}
            clearances = collision.clearances(
                self._model, angles, obstacles, self._sampling_step_m, self._skipped
            )
            for pair, clearance_m in clearances.items():
                if clearance_m < self.observed_tightest_m and not self._task_contact(
                    pair, bodies, allowed_hole
                ):
                    self.observed_tightest_m = clearance_m
                    self.observed_tightest_pair = pair
                if clearance_m >= self._margin_m:
                    continue
                if self._task_contact(pair, bodies, allowed_hole):
                    continue
                self.rejected_moves += 1
                return GuardResult(False, pair, clearance_m, order)
        return GuardResult(True, "", math.inf, 0)

    def _task_contact(
        self,
        pair: str,
        bodies: dict[str, collision.Capsule],
        allowed_hole: Optional[AllowedHole],
    ) -> bool:
        """Whether this approach is the task itself: is the tool inside the allowed hole.

        Applies only to the `tool <-> part` pair, and only while the tool tip stays in
        the cylinder of the hole. If the tool approaches elsewhere on the plate (the
        fit drifted, the target landed on solid surface) this returns False and the
        motion is rejected; the guard's blind spot was exactly here.
        """
        if allowed_hole is None:
            return False
        if {"tool", "part"} != {part.strip() for part in pair.split("<->")}:
            return False
        tool = bodies.get("tool")
        if tool is None:
            return False
        # Horizontal distance of the tip (the segment end facing the plate) from the hole axis.
        end = tool.end_b_m if tool.end_b_m[2] <= tool.end_a_m[2] else tool.end_a_m
        horizontal = float(np.linalg.norm(end[:2] - allowed_hole.center_in_base[:2]))
        return horizontal <= allowed_hole.radius_m

    def allowed_hole(self, model_name: str, fit_margin_m: float) -> Optional[AllowedHole]:
        """Builds the exemption cylinder on the fitted hole.

        The centre is not taken from the commanded target, and this is critical: built
        around the target, the cylinder would move with it and the check could catch
        nothing, since wherever you commanded would count as "the hole". The centre is
        computed from the part pose found by the fit and the hole pattern of the model;
        the exemption belongs to where the hole really is, not to where the arm was
        told to go.

        That distinction catches three cases: the taught pose is wrong, the target list
        has shifted, or the fit settled on another hole. In all three the tool would
        descend onto the solid surface of the plate.

        Returns None if the hole is not in the model or the part was never fitted: no
        exemption, so the plate counts as a box without holes and the tool may not
        touch it at all. Rejecting the motion is better than exempting an unknown
        target.

        The radius is the hole mouth narrowed by the fit margin; the tool radius is not
        subtracted (see AllowedHole). The margin is subtracted, never added: widening
        the exemption is the unsafe direction.
        """
        if self._part_model is None or self._part_pose_in_base is None:
            return None
        try:
            hole = self._part_model.hole(model_name)
        except Exception:  # noqa: BLE001 - no exemption if the model name is unknown
            return None
        radius = hole.diameter_m / 2.0 - fit_margin_m
        if radius <= 0.0:
            return None
        center_in_part = (
            float(hole.center_xy_in_part_m[0]),
            float(hole.center_xy_in_part_m[1]),
            0.0,
        )
        return AllowedHole(
            center_in_base=np.asarray(
                frames.transform_point(self._part_pose_in_base, center_in_part),
                dtype=float,
            ),
            radius_m=radius,
        )


def target_configuration(
    arm: RobotDriver, target_pose_in_base: Pose, seed: Sequence[float]
) -> Optional[tuple[float, ...]]:
    """Joint counterpart of the target, from the driver's own solver.

    The guard does not write its own IK: the path must be scanned for whichever
    solution the driver will pick. A second solver would be checking a path the arm
    will not take.
    """
    try:
        return tuple(arm.inverse_kinematics(target_pose_in_base, seed))
    except DriverError:
        return None


def _pose_from_settings(record: dict[str, Any]) -> Pose:
    return Pose.from_rpy(settings.get(record, "position_m"), settings.get(record, "rpy_rad"))


@dataclass(frozen=True)
class GuardSummary:
    """The guard in a form that can be shown to the operator.

    Its fields match `clearance_report`, as a rule rather than by chance: the same
    numbers go both to the log and to the screen, and if they diverged there would
    be two answers to "why did it refuse last night". `clearance_report` logs this
    object.

    Why `installed` is a separate field: `Cell.guard` stays None silently if the
    `collision:` block is missing or misspelt (skills/cell.py), and in that cell
    every motion is unguarded. Counters at zero and a guard that was never set up
    must not look the same on screen; tests/test_guard.py states it as "a guard
    that is silently disabled is worse than no guard".

    The counters accumulate over the whole session and are not reset per round: the
    number to choose the margin by is the tightest clearance seen over a session,
    not in one round.
    """

    installed: bool
    checked_moves: int = 0
    rejected_moves: int = 0
    # None if nothing was measured: converting math.inf to millimetres and
    # showing it would claim "there is infinite clearance".
    observed_tightest_mm: Optional[float] = None
    observed_tightest_pair: str = ""


def summary(guard: Optional[Guard]) -> GuardSummary:
    """Turns the guard counters into a summary independent of presentation.

    `guard is None` → `installed=False`. Keeping that path from being silent is the
    screen's job; only the fact is reported here.
    """
    if guard is None:
        return GuardSummary(installed=False)
    return GuardSummary(
        installed=True,
        checked_moves=guard.checked_moves,
        rejected_moves=guard.rejected_moves,
        observed_tightest_mm=round(guard.observed_tightest_m * 1000.0, 3)
        if guard.observed_tightest_m < math.inf else None,
        observed_tightest_pair=guard.observed_tightest_pair,
    )


def clearance_report(guard: Optional[Guard]) -> None:
    """Tightest clearance observed on the task path, for choosing the margin.

    Its signature and log line did not change (app/scenario.py and
    app/measure_collision.py call it); the numbers now come from `summary()`, so
    the number on screen and the number in the log come from one place.
    """
    if guard is None:
        return
    report = summary(guard)
    log.event(
        _logger,
        "guard_summary",
        checked_moves=report.checked_moves,
        rejected_moves=report.rejected_moves,
        observed_tightest_mm=report.observed_tightest_mm,
        observed_tightest_pair=report.observed_tightest_pair,
    )
