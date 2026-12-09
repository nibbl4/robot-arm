"""J2 saturation and pressing: the measuring tool of the torque lower bound of §5.

--- Why it was written ---

PROJECT.md §5 gives a measured lower bound of 3.5 Nm for the J2 drive: below it J2
saturates throughout the descent and the arm cannot brake.

That line is the number that will choose motor and gearing in phases 12/13. It has
two problems:

1. The sweep it rests on ran before the bolted contact fix. That fix (PROJECT.md §3,
   2026-09-06) brought the deepest press from 3.124 mm down to 0.810 mm. So "the
   point where torque stops binding" may have been measured on top of an artefact
   that no longer exists. The residue of the bolted contact scaled with flange
   load, and the torque margin sat in the same constraint set of the solver that
   fed that residue: all or part of the relation may have come from there.

2. The tool that did the sweep never entered the repository. §5 had recorded the
   same mistake once before: the measuring tool was not in the repository and there
   was nothing repeatable to measure again with. app/measure_torque.py was written
   for exactly that, but it measures static gravity torque (inverse dynamics, no
   scene runs). Saturation and overshoot are dynamic quantities and had no
   counterpart.

This tool closes the second gap: the sweep is now in the repository and can be
rerun with one command.

--- What it measures ---

`limits.force_margin_ratio` is swept, and for each value three numbers are
reported:

    J2 saturation ratio   share of samples during the descent in which the applied
                          motor torque sits at the ceiling: the mechanism
    transient overshoot   how far at most the tip dips below the commanded descent
                          plane: the "overshoot" column of the old table in §3
    settled error         vertical error measured when the descent ends
                          (TouchResult), signed: negative = pressing

All three are needed. Saturation alone says "the arm is struggling" without saying
the price; overshoot alone says the price but not the cause.

--- There are two sweep axes and their difference is physical (2026-09-07, phase 12 step 0c) ---

`--margin`  changes `limits.force_margin_ratio`: raises torque independently of
            speed. Physically it is "buying a bigger motor", and the price is
            money, mass, current and heat, none of which shows in this tool.

`--ratio`   changes `drive.gear_ratio`: raises torque while lowering speed in the
            same proportion. Physically it is "driving the same motor with more
            reduction", and the price is speed, which does show in this tool.

The §5 torque table of 2026-09-06 had been run with `--margin` only, so it priced
torque as something that can be raised for free. Yet speed was measured to be able
to bind: at 0.6 rad/s the arm could not reach the scan poses within the 15 s
timeout. `--ratio` fills this gap and adds three columns to the report (joint speed
ceiling, completed rounds, round time), because that is exactly where the price of
reduction shows.

The ratio goes through the URDF's own generator (`kinematics/generate_urdf`):
torque and speed are derived there from one formula, so this tool carries no second
drive model.

--- The measurement does not spoil what it measures ---

Posture and torque are read from the production client without stepping
(`getJointStates` does not advance the simulation). The driver's `get_state()`
advances the simulation one step; had the sampler called it, two steps would be
taken per poll and the measured trajectory spoiled. This is the artefact
app/measure_collision.py found by measurement in step 0 (PROJECT.md §3), and its
reader is used from there.

--- Running ---

    .venv/bin/python app/measure_dynamic_torque.py --rounds 5
    .venv/bin/python app/measure_dynamic_torque.py --rounds 20 --margin 0.80 --margin 3.00
    .venv/bin/python app/measure_dynamic_torque.py --rounds 20 --margin 0.80 \\
        --ratio 8 --ratio 12 --ratio 16 --ratio 20

Settings files are not changed; the margin is overridden in the loaded dictionary.
The motor decision is the job of phases 12/13 (PROJECT.md §14, 2026-09-06): this
tool measures and does not choose.
"""

from __future__ import annotations

import argparse
import itertools
import logging
import statistics
import sys
import tempfile
from pathlib import Path
from typing import Any, Optional, Sequence

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from app.measure_collision import ProductionReader, SampledArm  # noqa: E402
from common import (  # noqa: E402
    factory,
    log,  # noqa: E402
    part_model,
    settings,
)
from driver.base import DriverError, Pose  # noqa: E402
from kinematics import frames, generate_urdf  # noqa: E402
from skills import cycle  # noqa: E402
from skills.cell import Cell  # noqa: E402

_logger = logging.getLogger("app.dynamic_torque")

# The default points of the sweep were chosen to match the old table of §3
# (0.40 / 0.80 / 1.00 / 1.40 / 2.00 / 3.00) so that new numbers can be put right
# next to the old ones. 0.80 is today's setting.
_DEFAULT_MARGINS = (0.40, 0.80, 1.00, 1.40, 2.00, 3.00)


class TorqueReader(ProductionReader):
    """Also reads the applied motor torque from the production scene, without stepping.

    A subclass of ProductionReader because the place read, the way the body is found
    and the ban on advancing are identical; only which field is taken changes.
    `getJointStates` returns per joint (position, velocity, reaction forces, applied
    motor torque), and in POSITION_CONTROL the fourth is already clipped to the
    ceiling: saturation is exactly the moment that clipping happens.

    The ceiling is recomputed here, not read from a private field of the driver: the
    `effort` value per joint in the URDF (getJointInfo[10]) times
    `force_margin_ratio` from settings. The rule is the same line as in
    sim/pybullet_driver.py; it is written twice so that the measuring tool does not
    reach into the driver (the "body is found by name" principle of
    app/measure_collision.py). The chance of divergence is closed by a check at
    sampling time.
    """

    def __init__(
        self, client: Any, robot_name: str, tip_link_name: str, force_margin_ratio: float
    ) -> None:
        super().__init__(client, robot_name, tip_link_name)
        self.joint_names = tuple(
            client.getJointInfo(self._body, idx)[1].decode()
            for idx in self._joint_indices
        )
        self.force_ceilings_nm = tuple(
            float(client.getJointInfo(self._body, idx)[10]) * force_margin_ratio
            for idx in self._joint_indices
        )
        # Speed is read from the URDF too (getJointInfo[11]) and stands next to
        # torque in the report. Every Nm gained by reduction is paid in rad/s in the
        # same proportion; writing the ceiling without the speed would show torque as
        # free. Written without the margin applied: the reader of the report knows
        # the driver's speed_margin_ratio, and two different margins would mix in one
        # column.
        self.speed_ceilings_rad_s = tuple(
            float(client.getJointInfo(self._body, idx)[11])
            for idx in self._joint_indices
        )

    def torque_and_configuration(self) -> tuple[tuple[float, ...], Any]:
        """Applied motor torques and the world pose of the flange. Does not advance."""
        states = self._client.getJointStates(self._body, self._joint_indices)
        torques = tuple(abs(float(state[3])) for state in states)
        link = self._client.getLinkState(
            self._body, self._flange_index, computeForwardKinematics=1
        )
        return torques, Pose(position_m=tuple(link[4]), orientation_quat=tuple(link[5]))


class SaturationMeasurement:
    """One sample per sim step: saturation flags and TCP height.

    Overshoot is grouped as "excursions below the plane", not by segment. A descent
    is an uninterrupted run of samples in which the tip goes below the commanded
    plane and comes back; grouped by motion segment the same descent splits in two
    (the descent segment shows the deep part, the lift segment the settled error)
    and the mean is diluted. One deepest point is taken per excursion.
    """

    # The test of the ceiling derivation. PyBullet clips the applied torque to
    # maxForce in POSITION_CONTROL; if the ceiling was derived right, no sample
    # can exceed it. If one does, the derivation (URDF effort x
    # force_margin_ratio) has diverged from what the driver actually applies and
    # the saturation ratio would silently be wrong, so the measurement stops
    # instead of passing with a warning.
    _CEILING_TOLERANCE = 1.001

    def __init__(
        self,
        target_z_m: float,
        ceilings_nm: Sequence[float],
        saturation_threshold: float,
        merge_radius_m: float = 0.0,
    ):
        self._target_z_m = float(target_z_m)
        self._ceilings_nm = list(ceilings_nm)
        self._saturation_limits_nm = [ceiling * saturation_threshold for ceiling in ceilings_nm]
        self._merge_radius_m = float(merge_radius_m)

        self.sample = 0
        self.saturated_samples = [0] * len(ceilings_nm)
        self.peak_torque_nm = [0.0] * len(ceilings_nm)
        # Deepest point of every descent below the plane (m, positive = penetration).
        self.excursions_m: list[float] = []
        self._excursion_deepest_m: Optional[float] = None
        self._excursion_xy_m: Optional[tuple[float, float]] = None
        self._last_closed_xy_m: Optional[tuple[float, float]] = None

    def sample_once(
        self,
        torques_nm: Sequence[float],
        tcp_z_m: float,
        tcp_xy_m: tuple[float, float] = (0.0, 0.0),
    ) -> None:
        self.sample += 1
        for order, torque in enumerate(torques_nm):
            if torque > self._ceilings_nm[order] * self._CEILING_TOLERANCE:
                raise DriverError(
                    f"applied torque exceeded the derived ceiling (joint {order}): {torque:.4f} > "
                    f"{self._ceilings_nm[order]:.4f} Nm"
                )
            if torque >= self._saturation_limits_nm[order]:
                self.saturated_samples[order] += 1
            if torque > self.peak_torque_nm[order]:
                self.peak_torque_nm[order] = torque

        penetration_m = self._target_z_m - tcp_z_m
        if penetration_m > 0.0:
            if self._excursion_deepest_m is None or penetration_m > self._excursion_deepest_m:
                self._excursion_deepest_m = penetration_m
                self._excursion_xy_m = tcp_xy_m
        elif self._excursion_deepest_m is not None:
            self._close_excursion()

    def _close_excursion(self) -> None:
        """Consecutive dips at the same target count as one descent.

        Measured: the arm dips into the target, comes above the plane and may dip once
        more before settling. Raw grouping counted this as two descents (77 excursions
        for 60 descents in 20 rounds), and each extra small excursion pulled the mean
        down: the measurement showed what it measured as better than it was.

        The merge criterion is not a time constant but a physical length: the arrival
        position tolerance (`motion.position_tolerance_m`). If two dips are horizontally
        within it, the arm is at the same commanded point, so it is the same descent.
        Dips of different holes are a hole spacing apart and never merge.
        """
        depth_m = self._excursion_deepest_m
        xy_m = self._excursion_xy_m
        self._excursion_deepest_m = None
        self._excursion_xy_m = None
        if depth_m is None:
            return

        same_target = (
            self.excursions_m
            and xy_m is not None
            and self._last_closed_xy_m is not None
            and self._horizontal_distance_m(xy_m, self._last_closed_xy_m)
            <= self._merge_radius_m
        )
        if same_target:
            self.excursions_m[-1] = max(self.excursions_m[-1], depth_m)
        else:
            self.excursions_m.append(depth_m)
        self._last_closed_xy_m = xy_m

    @staticmethod
    def _horizontal_distance_m(
        left_side: tuple[float, float], right_side: tuple[float, float]
    ) -> float:
        return ((left_side[0] - right_side[0]) ** 2 + (left_side[1] - right_side[1]) ** 2) ** 0.5

    def shut_down(self) -> None:
        """Records the excursion left open when the run ends (the last descent)."""
        if self._excursion_deepest_m is not None:
            self._close_excursion()

    def saturation_ratio_value(self, order: int) -> Optional[float]:
        return self.saturated_samples[order] / self.sample if self.sample else None


class TorqueSampledArm(SampledArm):
    """Torque sibling of SampledArm: samples at the same point and moment.

    It is a subclass because the sampling point is the same: `is_done()` is called
    exactly once per sim step inside the motion loop (skills/motion.py). Passing the
    rest of the driver through is already written once. Only what is read changes:
    applied motor torque and TCP height instead of geometry.
    """

    def is_done(self) -> bool:
        rounds_done = self._arm.is_done()
        torques_nm, flange_in_world = self._reader.torque_and_configuration()
        tool_in_world = frames.compose(flange_in_world, self._tool_offset_in_flange)
        position_m = tool_in_world.position_m
        self._measurement.sample_once(torques_nm, position_m[2], (position_m[0], position_m[1]))
        return rounds_done


def target_height_m(
    cell_cfg: dict[str, Any], part_cfg: dict[str, Any], scenario_cfg: dict[str, Any]
) -> float:
    """World z of the commanded descent plane: the zero from which overshoot is measured.

    The plate sits on the work surface; the hole mouth is the top surface of the
    plate (PROJECT.md §3: the detector reports pose in the mouth plane). Since the
    descent depth in the recipe is 0.0, the plane is exactly that surface, and any
    penetration found is the arm overshooting its command, not the command itself.

    The derived number is checked against the real targets at the end of the run
    (`_verify_target`); if they diverge, the measurement stops.
    """
    surface_m = float(settings.get(cell_cfg, "cell.work_surface_height_m"))
    thickness_m = float(settings.get(part_cfg, "part.body.size_m")[2])
    touch_cfg = _touch_setting(scenario_cfg)
    descent_depth_m = float(settings.get(touch_cfg, "descent_depth_m"))
    return surface_m + thickness_m - descent_depth_m


def _touch_setting(scenario_cfg: dict[str, Any]) -> dict[str, Any]:
    """Setting of the `touch` step in the recipe: the same lookup as app/measure_torque.py."""
    for step in settings.get(scenario_cfg, "scenario.steps"):
        at_each_target = settings.if_present(step, "at_each_target")
        if at_each_target and str(settings.get(at_each_target, "skill")) == "touch":
            return at_each_target
    raise DriverError("the recipe has no 'touch' step; overshoot cannot be measured")


def _verify_target(touches: Sequence[Any], target_z_m: float, tolerance_m: float) -> None:
    """Whether the plane derived from settings equals the targets actually given to the arm.

    If they diverged, overshoot would silently be measured against the wrong zero, and
    the number would be meaningless while looking measured.
    """
    for touch_record in touches:
        if touch_record.target_pose_in_world is None:
            continue
        difference_m = abs(touch_record.target_pose_in_world.position_m[2] - target_z_m)
        if difference_m > tolerance_m:
            raise DriverError(
                "the derived descent plane does not match the commanded target: difference "
                f"{difference_m * 1000.0:.3f} "
                f"mm > {tolerance_m * 1000.0:.3f} mm"
            )


def _parse_ratios(text: str) -> tuple[str, dict[str, float]]:
    """"16" -> all joints 16:1 · "j2=16,j3=12" -> only those named.

    "from_settings" uses the config values. The label is the raw text
    itself: the reader of the report should not have to guess which ratio was
    measured.
    """
    raw = text.strip()
    if raw in ("", "from_settings"):
        return ("from_settings", {})
    if "=" not in raw:
        ratio = float(raw)
        return (f"all-{raw}", {name: ratio for name in ("j1", "j2", "j3", "j4", "j5", "j6")})
    ratios: dict[str, float] = {}
    for part in raw.split(","):
        joint, value = (p.strip() for p in part.split("=", 1))
        ratios[joint] = float(value)
    return (raw.replace(",", "_").replace("=", "-"), ratios)


def _write_scaled_urdf(ratios: dict[str, float], label: str, folder: Path) -> str:
    """Produces a temporary URDF with the given reduction; the repository file is not touched.

    The ratio goes through the URDF's own generator (kinematics/generate_urdf):
    torque and speed are derived there from a single formula, so this tool carries
    no second drive model. Otherwise tool and generator could diverge and the sweep
    would measure an arm that will not be built.
    """
    cfg = settings.load("arm_design.yaml")
    if ratios:
        cfg["design"]["drive"]["gear_ratio"].update(ratios)
    path = folder / f"arm_ratio_{label}.urdf"
    path.write_text(generate_urdf.generate(cfg), encoding="utf-8")
    return str(path)


def run_one_margin(
    force_margin_ratio: float,
    options: argparse.Namespace,
    ratio_label: str = "from_settings",
    urdf_path: Optional[str] = None,
) -> dict[str, Any]:
    """Runs with a single `force_margin_ratio` value and returns the three numbers.

    The scene is rebuilt for every value. It has to be: joint force ceilings are
    read once at connection (`_read_limits` in sim/pybullet_driver.py), so changing
    the margin mid run would change nothing. Rebuilding has a side benefit: the part
    placement generator is rebuilt from the seed in the recipe file too
    (sim/scene.py), so every margin sees the same sequence of placements and the
    numbers stay comparable.
    """
    robot_cfg = settings.load("robot.yaml")
    cell_cfg = settings.load("cell.yaml")
    vision_cfg = settings.load("vision.yaml")
    scenario_cfg = settings.load(options.scenario)

    # The loaded dictionary is overridden, not the settings file: no changed file
    # is left in the repository when the run ends (the `--setting` principle of
    # app/measure_collision.py).
    robot_cfg["limits"]["force_margin_ratio"] = float(force_margin_ratio)
    if urdf_path is not None:
        # Absolute path: `_resolve_urdf_path` in sim/pybullet_driver joins with the
        # repository root, and an absolute path swallows the join by itself.
        robot_cfg["robot"]["urdf"]["path"] = urdf_path
    cell_cfg["simulation"]["gui"] = False
    cell_cfg["simulation"]["real_time"] = False

    part_cfg = settings.load(
        options.part or settings.get(scenario_cfg, "scenario.part")
    )
    target_z_m = target_height_m(cell_cfg, part_cfg, scenario_cfg)

    arm = factory.make_robot_driver(robot_cfg, cell_cfg)
    arm.connect()
    camera = factory.make_camera(cell_cfg, arm)
    camera.connect()
    part_scene = factory.make_part_scene(cell_cfg, arm)
    if part_scene is None:
        camera.disconnect()
        arm.disconnect()
        raise DriverError("this measurement is not possible on a real cell: there is no part scene")

    reader = TorqueReader(
        arm.client(),
        str(settings.get(robot_cfg, "robot.name")),
        str(settings.get(robot_cfg, "robot.tip_link_name")),
        float(force_margin_ratio),
    )
    measurement = SaturationMeasurement(
        target_z_m,
        reader.force_ceilings_nm,
        options.saturation_threshold,
        # Radius for merging consecutive dips at the same target: the arrival
        # position tolerance of the arm. Dips of different holes are much further
        # apart than this.
        float(settings.get(robot_cfg, "motion.position_tolerance_m")),
    )

    cell = Cell(
        arm=TorqueSampledArm(arm, measurement, reader, factory.tool_offset(cell_cfg)),
        camera=camera,
        detector=factory.make_detector(vision_cfg, part_cfg, cell_cfg),
        model=part_model.load(part_cfg),
        robot_cfg=robot_cfg,
        cell_cfg=cell_cfg,
        vision_cfg=vision_cfg,
    )

    touches: list[Any] = []
    rounds: list[Any] = []
    try:
        for _ in range(options.rounds):
            part_scene.place()
            outcome = cycle.run_one_round(cell, scenario_cfg)
            rounds.append(outcome)
            for record in outcome.tours:
                touches.extend(record.tour.touches)
    finally:
        measurement.shut_down()
        camera.disconnect()
        arm.disconnect()

    _verify_target(touches, target_z_m, options.target_tolerance_m)
    return _report(
        force_margin_ratio, reader, measurement, touches, options.watched_joint,
        ratio_label, rounds,
    )


def _report(
    force_margin_ratio: float,
    reader: TorqueReader,
    measurement: SaturationMeasurement,
    touches: Sequence[Any],
    watched_joint: str,
    ratio_label: str = "from_settings",
    rounds: Sequence[Any] = (),
) -> dict[str, Any]:
    """The three numbers of one margin: mechanism, transient price, settled price.

    Overshoot is not reported if no descent was ever completed, which is not
    pedantry but a trap found by measurement. With the ceiling very low (margin
    0.40, i.e. 1.0 Nm) the arm cannot hold its own weight: it cannot reach the scan
    pose, no target is produced, no descent happens, but because the collapsing arm
    goes below the plane the sampler sees it as an excursion and reported an
    overshoot of 12.46 mm. That number is not a press but the arm falling; in the
    overshoot column it would make the effect of torque look larger than it is.

    The `0.40 -> 25.703 mm` row of the old table in §3 is of the same class, and that
    table carries no such warning.
    """
    order = reader.joint_names.index(watched_joint)
    successful_ones = [d for d in touches if d.success]
    # The sign is kept (skills/results.py): negative = pressing. With an
    # absolute value, pressing and never touching the target would give the
    # same number.
    settled_mm = [d.vertical_error_m * 1000.0 for d in successful_ones]
    excursions_mm = [excursion * 1000.0 for excursion in measurement.excursions_m]
    measurable = bool(successful_ones)

    # The price in speed is on the same row. Every Nm gained by reduction is
    # paid in rad/s in the same proportion; writing the ceiling without the
    # speed would show torque as free, which is exactly the mistake of §5
    # corrected on 2026-09-07.
    completed_count = [t for t in rounds if t.completed]
    report = {
        "gear_ratio": ratio_label,
        "force_margin_ratio": round(force_margin_ratio, 3),
        f"{watched_joint}_ceiling_nm": round(reader.force_ceilings_nm[order], 4),
        f"{watched_joint}_speed_rad_s": round(reader.speed_ceilings_rad_s[order], 4),
        "round": len(rounds),
        "completed_rounds": len(completed_count),
        "failed_scans": sum(1 for t in rounds if t.failed_scan is not None),
        "round_time_s": (
            round(statistics.mean([t.round_duration_s for t in completed_count]), 2)
            if completed_count else None
        ),
        f"{watched_joint}_max_torque_nm": round(measurement.peak_torque_nm[order], 4),
        f"{watched_joint}_saturated_samples": measurement.saturated_samples[order],
        f"{watched_joint}_saturation_ratio": _round_one(measurement.saturation_ratio_value(order)),
        "sample": measurement.sample,
        "descent": len(touches),
        "successful_descents": len(successful_ones),
        "failed_descents": len(touches) - len(successful_ones),
        # --- transient overshoot: deepest points of the excursions below the plane ---
        "tour_count": len(excursions_mm) if measurable else None,
        "overshoot_mean_mm": _rounded(excursions_mm, statistics.mean) if measurable else None,
        "overshoot_deepest_mm": _rounded(excursions_mm, max) if measurable else None,
        # --- settled error: read when the descent ends (signed) ---
        "settled_mean_mm": _rounded(settled_mm, statistics.mean),
        "settled_deepest_mm": _rounded(settled_mm, min),
        # The claim "only J2 saturates" is rewritten on every run, not assumed.
        "saturation_all_joints": _dependent_joints(reader, measurement),
    }
    if not measurable:
        report["not_measured"] = "no_descent_completed"
    elif len(excursions_mm) != len(successful_ones):
        # Every successful descent should produce exactly one excursion. A
        # mismatch says that the grouping or the trajectory is unexpected; the
        # number is still written but flagged, so it does not slip into the mean.
        report["tour_descent_mismatch"] = len(excursions_mm) - len(successful_ones)
    return report


def _dependent_joints(reader: TorqueReader, measurement: SaturationMeasurement) -> dict[str, float]:
    """Whether another joint saturates: the test of the claim "only J2 saturates".

    §3 measured this on 2026-09-06 ("J3 at most 74%, J4 7%, J1 and J5 zero"). Whether
    it still holds after the fix is not assumed: it is written again on every run.
    """
    return {
        name: round(measurement.saturation_ratio_value(order) or 0.0, 4)
        for order, name in enumerate(reader.joint_names)
    }


def main(argv: Optional[list[str]] = None) -> int:
    options = _read_options(argv)
    log.setup(settings.get(settings.load("cell.yaml"), "log"))

    log.event(
        _logger, "torque_sweep_started",
        margin=list(options.margin), ratio=list(options.ratio), rounds=options.rounds,
        watched_joint=options.watched_joint,
    )

    reports: list[dict[str, Any]] = []
    ratios = [_parse_ratios(o) for o in options.ratio]
    with tempfile.TemporaryDirectory(prefix="dynamic_torque_") as temporary:
        folder = Path(temporary)
        for margin, (ratio_label, ratio) in itertools.product(options.margin, ratios):
            urdf_path = _write_scaled_urdf(ratio, ratio_label, folder) if ratio else None
            try:
                report = run_one_margin(margin, options, ratio_label, urdf_path)
            except DriverError as error_of:
                log.error(
                    _logger, "margin_not_measured",
                    force_margin_ratio=margin, gear_ratio=ratio_label,
                    reason=type(error_of).__name__, message=str(error_of),
                )
                return 1
            reports.append(report)
            log.event(_logger, "margin_measured", **report)

    _series_report(reports, options.watched_joint)
    return 0


def _series_report(reports: Sequence[dict[str, Any]], watched_joint: str) -> None:
    """The sweep itself: where the knee is only shows side by side.

    No single threshold is declared as "the knee": the margin where saturation drops
    to zero and where overshoot levels off are written, and a person writes the
    interpretation into §5. The tool measures and does not decide.
    """
    unsaturated = [r for r in reports if r[f"{watched_joint}_saturated_samples"] == 0]
    log.event(
        _logger, "sweep_done",
        measured_margin=len(reports),
        first_unsaturated_margin=unsaturated[0]["force_margin_ratio"] if unsaturated else None,
        first_unsaturated_ceiling_nm=(
            unsaturated[0][f"{watched_joint}_ceiling_nm"] if unsaturated else None
        ),
        min_overshoot_mm=min(
            (r["overshoot_deepest_mm"] for r in reports if r["overshoot_deepest_mm"] is not None),
            default=None,
        ),
    )


def _rounded(values: Sequence[float], function, digits: int = 4):
    """None for an empty list, so that "not measured" and "zero" do not mix."""
    return round(function(values), digits) if values else None


def _round_one(value: Optional[float], digits: int = 4):
    return round(value, digits) if value is not None else None


def _read_options(argv: Optional[list[str]]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="J2 saturation and press-down; measures the lower torque bound of §5"
    )
    parser.add_argument(
        "--margin",
        type=float,
        action="append",
        help=(
            "force_margin_ratio values to sweep; may be given more than once (default: "
            f"{' '.join(str(p) for p in _DEFAULT_MARGINS)})"
        ),
    )
    parser.add_argument(
        "--ratio", action="append",
        help=(
            "gear ratios to sweep: '16' (all joints) or 'j2=16,j3=12'; may be given more than "
            "once. 'from_settings' uses the configured value (default). Unlike --margin this is "
            "physical: the ratio changes torque and speed together, --margin changes torque only"
        ),
    )
    parser.add_argument(
        "--rounds", type=int, default=5, help="number of rounds for each margin or ratio",
    )
    parser.add_argument(
        "--scenario", default="scenarios/hole_tour.yaml", help="scenario recipe file",
    )
    parser.add_argument("--part", help="take the part recipe from here")
    parser.add_argument(
        "--watched-joint", default="j2",
        help="joint whose saturation is reported (name in the URDF)",
    )
    parser.add_argument(
        "--saturation-threshold", type=float, default=0.999,
        help="applied torque above this fraction of the ceiling counts as saturation",
    )
    parser.add_argument(
        "--target-tolerance-m", type=float, default=0.001,
        help=(
            "largest allowed difference between the descent plane derived from the settings and "
            "the commanded target"
        ),
    )
    options = parser.parse_args(argv)
    if not options.ratio:
        options.ratio = ["from_settings"]
    if not options.margin:
        options.margin = list(_DEFAULT_MARGINS)
    return options


if __name__ == "__main__":
    sys.exit(main())
