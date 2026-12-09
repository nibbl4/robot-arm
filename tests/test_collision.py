"""Does the portable collision model see the same truth as PyBullet (phase 10, step 2).

What it protects. `kinematics/collision.py` is the only source of knowledge of the
guard (step 3), and since there will be no PyBullet on the real arm it will work
there alone. The model being silently wrong means the guard saying "the path is
clear" and driving the arm into something, which is worse than having no guard at
all, because it is trusted.

The acceptance criterion is one sided: the model may not call any posture clear
that PyBullet calls a collision. The other direction (the model being more
pessimistic than needed) is free and is measured; the model is deliberately
pessimistic (box sections are wrapped with their circumradius, and the sampling
margin is subtracted from the capsule-box distance).
"""

from __future__ import annotations

import math
import random

import numpy as np
import pytest

from app.measure_collision import Twin, _obstacles_to_boxes, _pair_key
from common import factory, settings
from driver.base import Pose
from kinematics import collision

# This file is heavy: it opens a PyBullet connection and/or renders frames
# (phase 18 PR 6g). It can be left out with `pytest -m "not heavy"`.
pytestmark = pytest.mark.heavy



# Decision band: the region where PyBullet's clearance is this close to zero. The
# guard's decision is made here, and this is also where the model must not rise
# above PyBullet. In deep penetrations the two measures are different quantities
# (point-box "nearest face" versus separation along the contact normal) and the
# difference is harmless there: both say collision.
_DECISION_BAND_M = 0.005

_SEED = 20260904


@pytest.fixture(scope="module")
def setup_state(robot_cfg, cell_cfg):
    # Settings come from tests/conftest.py (phase 18 PR 6g). This file used to modify
    # the loaded dictionary without copying; the fixture now copies.
    part_cfg = settings.load(str(settings.get(cell_cfg, "cell.part.definition_file")))

    arm = factory.make_robot_driver(robot_cfg, cell_cfg)
    arm.connect()
    scene = factory.make_part_scene(cell_cfg, arm)
    part_pose = scene.place()

    twin = Twin(robot_cfg, cell_cfg, part_cfg)
    twin.put_part(part_pose)
    model = collision.ArmModel.from_settings(
        settings.load(str(settings.get(robot_cfg, "robot.design_file"))),
        settings.load(str(settings.get(cell_cfg, "tool.definition_file"))),
    )
    obstacles = _obstacles_to_boxes(cell_cfg, part_cfg, part_pose)
    limits = arm.joint_limits_rad()
    start = settings.get(robot_cfg, "robot.start_joint_angles_rad")
    try:
        yield {
            "twin": twin, "model": model, "obstacles": obstacles,
            "limits": limits, "start": start,
        }
    finally:
        arm.disconnect()
        twin.disconnect()


def _model_structural(setup_state) -> set:
    """The structural + bolted pairs the model derives itself."""
    mount = next(e for e in setup_state["obstacles"] if e.name == "table")
    return setup_state["model"].structural_pairs(setup_state["start"]) | collision.bolted_pairs(
        setup_state["model"], setup_state["start"], mount, 0.002
    )


def test_structural_pairs_match_pybullet_measurement(setup_state) -> None:
    """The model derives from the chain, PyBullet measures by sweeping 200 postures.

    The two coming out equal is no coincidence but not guaranteed either: that the
    rule "skip neighbours" is not enough had been found by measuring (link_4 and
    link_5 share the same joint centre, so the non neighbouring link_3 <-> link_5 is
    structural too). The model looks at shared end points; this test pins that the
    rule gives the same set as the measurement.

    `link_1 <-> table` is in this set too, and it means this: the pedestal column
    never separates from the table in any posture, because the robot is bolted to it.
    PyBullet had measured it in step 0; that the same fact stood in the production
    scene as a contact constraint was found in phase 10 step 1c (PROJECT.md §3).
    """
    measured = set(
        setup_state["twin"].find_structural_pairs(setup_state["limits"], 200, _SEED).keys()
    )
    derived = _model_structural(setup_state)
    assert {_pair_key(a) for a in derived} == {_pair_key(a) for a in measured}


def test_model_gives_no_false_clear_against_pybullet(setup_state) -> None:
    """Acceptance criterion of the phase: zero false clears, no optimism in the decision band.

    The full sweep stays in the tool (`app/measure_collision.py --validate-model`,
    500 postures); the small version here fits the budget of the suite and catches
    degradation. Measured (500 postures): false clear 0, most optimistic in the
    decision band -0.012 mm, mean pessimism 12.9 mm.
    """
    setup_state["twin"].find_structural_pairs(setup_state["limits"], 200, _SEED)
    structural = _model_structural(setup_state)
    picker = random.Random(_SEED)

    false_clear = []
    most_optimistic = -math.inf
    compared = 0
    for _ in range(120):
        configuration = [picker.uniform(lower, upper) for lower, upper in setup_state["limits"]]
        setup_state["twin"].set_configuration(configuration)
        actual = {
            _pair_key(name): clearance
            for name, clearance in setup_state["twin"].clearances(0.05)
        }
        estimate = collision.clearances(
            setup_state["model"], configuration, setup_state["obstacles"], 0.002, structural
        )
        for name, model_m in estimate.items():
            key = _pair_key(name)
            if key not in actual:
                continue
            compared += 1
            pybullet_m = actual[key]
            if pybullet_m < 0.0 <= model_m:
                false_clear.append((name, pybullet_m, model_m))
            if pybullet_m > -_DECISION_BAND_M:
                most_optimistic = max(most_optimistic, model_m - pybullet_m)

    assert compared > 100, "no pair to compare; the test is running empty"
    assert not false_clear, f"the model called a dirty pose clean: {false_clear[:3]}"
    assert most_optimistic <= 1e-6, (
        f"in the decision band the model is {most_optimistic * 1000:.4f} mm above PyBullet; the "
        "guard could call a dirty "
        "pose clean"
    )


def test_capsule_capsule_hand_computed_cases() -> None:
    """The closed form is verified in three cases that can be solved by hand.

    Disjoint cases were chosen on purpose: parallel segments (the denominator goes to
    zero), a zero length segment (can happen in the wrist links) and crossing
    segments.
    """
    def unit(a, b, r):
        return collision.Capsule("x", np.array(a, float), np.array(b, float), r)

    # Parallel, 3 m apart, radii 0.5 + 0.25 -> clearance 2.25
    assert collision.capsule_capsule_distance_m(
        unit([0, 0, 0], [1, 0, 0], 0.5), unit([0, 3, 0], [1, 3, 0], 0.25)
    ) == pytest.approx(2.25)

    # Zero length (point) and a segment: perpendicular distance 4, radii 1 -> 2
    assert collision.capsule_capsule_distance_m(
        unit([0, 0, 0], [0, 0, 0], 1.0), unit([-5, 4, 0], [5, 4, 0], 1.0)
    ) == pytest.approx(2.0)

    # Crossing segments: distance 0, negative by the sum of the radii
    assert collision.capsule_capsule_distance_m(
        unit([-1, 0, 0], [1, 0, 0], 0.1), unit([0, -1, 0], [0, 1, 0], 0.2)
    ) == pytest.approx(-0.3)


def test_capsule_box_sampling_never_exceeds_truth() -> None:
    """Coarse sampling must not give a larger clearance than fine sampling does.

    That is why the sampling margin (step/2) is subtracted: since the distance
    function is 1-Lipschitz along a line segment, the true minimum between two
    samples is at most step/2 below the smallest of the samples. So sampling cannot
    make a dirty posture look clean. This test checks that argument by comparing
    coarse (5 mm) with very fine (0.05 mm) sampling.
    """
    box = collision.Box.from_pose(
        "table", Pose.from_rpy([0.0, 0.0, 0.0], [0.0, 0.3, 0.0]), [0.4, 0.4, 0.1]
    )
    picker = random.Random(_SEED)
    for _ in range(200):
        a = np.array([picker.uniform(-0.5, 0.5) for _ in range(3)])
        b = np.array([picker.uniform(-0.5, 0.5) for _ in range(3)])
        capsule = collision.Capsule("link", a, b, picker.uniform(0.005, 0.05))
        coarse = collision.capsule_box_distance_m(capsule, box, 0.005)
        thin = collision.capsule_box_distance_m(capsule, box, 0.00005)
        assert coarse <= thin + 1e-12, (
            f"coarse sampling {coarse:.6f} > fine {thin:.6f}: the margin is not enough"
        )
