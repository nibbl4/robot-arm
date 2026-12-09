"""FK/IK verification: turns PROJECT.md §8 step 2 into numbers.

The question: given a pose known to be reachable, how closely does the solver hit
it, how often does it give up and with which posture does it answer?

Method, per round:

1. A random posture is drawn within the joint limits.
2. The TCP pose of that posture is computed by forward kinematics: this is the
   target. That guarantees the target is reachable. Drawing a random cartesian pose
   mostly falls outside the workspace, and what is measured then is not the
   solver's error but "the target was unreachable anyway".
3. Inverse kinematics solves that pose.
4. The solution is computed back with forward kinematics and compared with the
   target.

Two seeding policies are measured on the same targets, because the solver's error
is not a single number: it depends on where it starts.

- far seed: the arm is in the start posture, unrelated to the target. This is the
  first trip to a pose at the other end of the workspace; the hard case.
- near seed: the arm is near the target posture (within the noise in settings). This
  is the moment of fine approach; the 0.073 mm "arm component" of §3 comes from
  here.

Seeding with the target posture itself is not measured: that would be telling the
solver the answer.

This number is from simulation. It measures the self consistency of the PyBullet
solver. The kinematic error of the real arm does not come out of this; it is
measured in phase 7 with calibrated link lengths (PROJECT.md §9). The number here is
a lower bound.

The arm does not move: all computation is done on the kinematic twin.
"""

from __future__ import annotations

import argparse
import logging
import random
import statistics
import sys
from pathlib import Path
from typing import Any, Sequence

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from common import (  # noqa: E402
    factory,
    log,  # noqa: E402
    settings,
)
from driver.base import DriverError, IKUnsolvable, Pose, RobotDriver  # noqa: E402

_logger = logging.getLogger("app.measure_kinematics")

# Names of the seeding policies. The report keys use them too.
FAR_SEED = "far_seed"
NEAR_SEED = "near_seed"

# How many bands in the workspace breakdown. The band limits are not constants: they
# are derived from quantiles of the sampled radii, so the bands form by themselves
# for this arm and these limits.
BAND_COUNT = 3


class Strategy:
    """Accumulated results of one seeding policy."""

    def __init__(self, name: str) -> None:
        self.name = name
        self.position_errors_mm: list[float] = []
        self.orientation_errors_mrad: list[float] = []
        self.configuration_jumps_rad: list[float] = []
        # Radius of the target, kept in the same order as the errors for the breakdown.
        self.radii_m: list[float] = []
        self.unsolved = 0
        self.trials = 0

    def record_success(
        self,
        position_error_m: float,
        orientation_error_rad: float,
        configuration_jump_rad: float,
        radius_m: float,
    ) -> None:
        self.trials += 1
        self.position_errors_mm.append(position_error_m * 1000.0)
        self.orientation_errors_mrad.append(orientation_error_rad * 1000.0)
        self.configuration_jumps_rad.append(configuration_jump_rad)
        self.radii_m.append(radius_m)

    def record_unsolved(self) -> None:
        self.trials += 1
        self.unsolved += 1

    def unsolved_ratio(self) -> float:
        return self.unsolved / self.trials if self.trials else 0.0

    def report(self) -> dict[str, Any]:
        report: dict[str, Any] = {
            "round": self.trials,
            "unsolved": self.unsolved,
            "unsolved_ratio": round(self.unsolved_ratio(), 4),
        }
        report.update(_distribution("position_mm", self.position_errors_mm))
        report.update(_distribution("orientation_mrad", self.orientation_errors_mrad))
        report.update(_distribution("posture_jump_rad", self.configuration_jumps_rad))
        return report

    def bands(self) -> list[dict[str, Any]]:
        """Splits the error into bands by target radius.

        A single mean hides where the solver degrades: a few bad poses at the edge of
        the workspace vanish among thousands of good ones.
        """
        if len(self.radii_m) < BAND_COUNT:
            return []

        ordered = sorted(self.radii_m)
        # The band limits come from the sampled data; there are no constant distances in code.
        bounds = [
            ordered[len(ordered) * (order + 1) // BAND_COUNT - 1]
            for order in range(BAND_COUNT)
        ]

        buckets: list[list[float]] = [[] for _ in range(BAND_COUNT)]
        for radius, deviation in zip(self.radii_m, self.position_errors_mm):
            for order, limit in enumerate(bounds):
                if radius <= limit:
                    buckets[order].append(deviation)
                    break

        output: list[dict[str, Any]] = []
        lower = ordered[0]
        for order, bucket in enumerate(buckets):
            if bucket:
                output.append(
                    {
                        "radius_low_m": round(lower, 3),
                        "radius_high_m": round(bounds[order], 3),
                        "count": len(bucket),
                        "mean_mm": round(statistics.fmean(bucket), 5),
                        "worst_mm": round(max(bucket), 5),
                    }
                )
            lower = bounds[order]
        return output


def _distribution(prefix: str, values: Sequence[float]) -> dict[str, float]:
    """Mean / p95 / worst. The mean alone is misleading."""
    if not values:
        return {}
    ordered = sorted(values)
    # Index for p95: clipped so that at least one element remains.
    p95_index = min(len(ordered) - 1, int(len(ordered) * 0.95))
    return {
        f"{prefix}_mean": round(statistics.fmean(ordered), 5),
        f"{prefix}_p95": round(ordered[p95_index], 5),
        f"{prefix}_worst": round(ordered[-1], 5),
    }


def _random_configuration(
    limits: Sequence[tuple[float, float]], maker: random.Random
) -> list[float]:
    """Random posture, uniform within the joint limits."""
    return [maker.uniform(lower, upper) for lower, upper in limits]


def _near_seed(
    configuration: Sequence[float],
    limits: Sequence[tuple[float, float]],
    noise_rad: float,
    maker: random.Random,
) -> list[float]:
    """A seed near the target posture. Does not leave the limits."""
    return [
        min(upper, max(lower, angle + maker.uniform(-noise_rad, noise_rad)))
        for angle, (lower, upper) in zip(configuration, limits)
    ]


def _configuration_jump_rad(solution: Sequence[float], generated: Sequence[float]) -> float:
    """Largest per joint difference of the solution from the posture that produced the target.

    It is not an error: several postures can solve the same pose, and the solver
    finding another one is not wrong. But it matters on the real arm, which could
    move into an unexpected posture and hit its surroundings.
    """
    return max(abs(a - b) for a, b in zip(solution, generated))


def _radius_m(pose: Pose) -> float:
    """Horizontal distance from the robot base axis."""
    x, y, _ = pose.position_m
    return (x * x + y * y) ** 0.5


def _measure_round(
    arm: RobotDriver,
    target: Pose,
    generated_configuration: Sequence[float],
    seed: Sequence[float],
    strategy: Strategy,
) -> None:
    """Solves one target with one seeding policy and accumulates the result."""
    try:
        solution = arm.inverse_kinematics(target, seed_angles_rad=seed)
    except IKUnsolvable:
        # The target is certainly reachable, we produced it from a posture. Every
        # count here is the solver's own failure.
        strategy.record_unsolved()
        return

    reached = arm.forward_kinematics(solution)
    strategy.record_success(
        position_error_m=reached.position_distance_m(target),
        orientation_error_rad=reached.angle_distance_rad(target),
        configuration_jump_rad=_configuration_jump_rad(solution, generated_configuration),
        radius_m=_radius_m(target),
    )


def perform_scan(
    arm: RobotDriver,
    robot_cfg: dict[str, Any],
    round_count: int,
    random_seed: int,
) -> dict[str, Strategy]:
    """Runs the sweep and returns the results by policy name.

    Separate from main() so that a test can call it too: the same measurement runs
    in the tool and in the regression test, not two implementations.
    """
    limits = arm.joint_limits_rad()
    start_configuration = list(settings.get(robot_cfg, "robot.start_joint_angles_rad"))
    noise_rad = float(settings.get(robot_cfg, "ik.verification.near_seed_noise_rad"))

    maker = random.Random(random_seed)
    strategies = {FAR_SEED: Strategy(FAR_SEED), NEAR_SEED: Strategy(NEAR_SEED)}

    for _ in range(round_count):
        generated_configuration = _random_configuration(limits, maker)
        target = arm.forward_kinematics(generated_configuration)

        # Both policies are measured on the same target; only the seed differs.
        _measure_round(
            arm, target, generated_configuration, start_configuration, strategies[FAR_SEED]
        )
        _measure_round(
            arm,
            target,
            generated_configuration,
            _near_seed(generated_configuration, limits, noise_rad, maker),
            strategies[NEAR_SEED],
        )

    return strategies


def evaluate_thresholds(strategies: dict[str, Strategy], robot_cfg: dict[str, Any]) -> list[str]:
    """Returns the measures exceeding the threshold. An empty list means passed.

    Thresholds are separate per policy: the unsolved rates of far and near seed
    differ fivefold, and a shared threshold would make one of them useless.

    If no threshold is defined the measurement is still reported and counts as
    passed: thresholds are written after measuring for the first time.
    """
    thresholds = settings.if_present(robot_cfg, "ik.verification.thresholds", None)
    if not thresholds:
        log.warning(_logger, "threshold_undefined", reason="ik.verification.thresholds is empty")
        return []

    exceeding: list[str] = []
    for name, strategy in strategies.items():
        strategy_threshold = settings.get(thresholds, name)
        report = strategy.report()
        measured_ones = (
            ("position_mm_worst", report.get("position_mm_worst", 0.0),
             float(settings.get(strategy_threshold, "max_position_error_m")) * 1000.0),
            ("orientation_mrad_worst", report.get("orientation_mrad_worst", 0.0),
             float(settings.get(strategy_threshold, "max_orientation_error_rad")) * 1000.0),
            ("unsolved_ratio", report["unsolved_ratio"],
             float(settings.get(strategy_threshold, "max_unsolved_ratio"))),
        )
        for dimension, measured, limit in measured_ones:
            if measured > limit:
                exceeding.append(f"{name}.{dimension}: {measured} > {limit}")
                log.error(
                    _logger,
                    "threshold_exceeded",
                    strategy=name,
                    dimension=dimension,
                    measured=measured,
                    limit=limit,
                )
    return exceeding


def main() -> int:
    parser = argparse.ArgumentParser(description="FK/IK verification (PROJECT.md §8, step 2)")
    parser.add_argument("--rounds", type=int, default=None, help=(
        "number of rounds (overrides the setting)"
    ))
    parser.add_argument("--seed", type=int, default=None, help=(
        "random seed (overrides the setting)"
    ))
    options = parser.parse_args()

    robot_cfg = settings.load("robot.yaml")
    cell_cfg = settings.load("cell.yaml")
    log.setup(settings.get(cell_cfg, "log"))

    # The measurement runs without window or real time; the arm never moves anyway.
    cell_cfg["simulation"]["gui"] = False
    cell_cfg["simulation"]["real_time"] = False

    round_count = options.rounds or int(settings.get(robot_cfg, "ik.verification.round_count"))
    random_seed = (
        options.seed
        if options.seed is not None
        else int(settings.get(robot_cfg, "ik.verification.random_seed"))
    )

    arm = factory.make_robot_driver(robot_cfg, cell_cfg)
    arm.connect()
    log.event(
        _logger, "kinematics_measurement_started", rounds=round_count, random_seed=random_seed
    )

    try:
        strategies = perform_scan(arm, robot_cfg, round_count, random_seed)
    except DriverError as error_of:
        log.error(
            _logger,
            "kinematics_measurement_interrupted",
            reason=type(error_of).__name__,
            message=str(error_of),
        )
        return 1
    finally:
        arm.disconnect()

    for name in (FAR_SEED, NEAR_SEED):
        strategy = strategies[name]
        log.event(_logger, "principle_result", strategy=name, **strategy.report())
        for band in strategy.bands():
            log.event(_logger, "band_result", strategy=name, **band)

    return 1 if evaluate_thresholds(strategies, robot_cfg) else 0


if __name__ == "__main__":
    raise SystemExit(main())
