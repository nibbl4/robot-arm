"""Whether the `arm:` block of config/arm_design.yaml can still be derived today.

This file too had been promised and not written (found on 2026-09-05):
`app/derive_design.py` and `config/arm_design.yaml` said "tests/test_design.py
verifies that the tool still produces the same numbers".

What it protects is the file's own rule: `design.*` is input (written by hand),
`arm.*` is output (not changed by hand). The only thing keeping that separation
standing was this, and it did not exist. If the output block is "nudged" by hand,
or the input changes and the tool is not rerun, then reach, link lengths and joint
limits are no longer the answer to any task envelope. The number still looks
reasonable; nowhere does it say that it has drifted.

The claim that reach is not an input but an output (PROJECT.md §3, §5) becomes
measurable with exactly this test.
"""

from __future__ import annotations

import math

import pytest

from app.derive_design import JOINT_NAMES, derive
from common import settings

# The derivation is floating point and is written rounded into the settings file.
# design.links.rounding_m is 1 mm; the comparison is one order tighter so that the
# rounding itself does not hide a drift.
_LINK_TOLERANCE_M = 1e-4
# Limits are written in radians, rounded to four digits.
_LIMIT_TOLERANCE_RAD = 1e-4


@pytest.fixture(scope="module")
def design_cfg() -> dict:
    return settings.load("arm_design.yaml")


@pytest.fixture(scope="module")
def derived(design_cfg: dict) -> dict:
    """Runs the tool with the same inputs as in production.

    The inputs are not listed by hand; which files are read is the tool's own default
    (app/derive_design.py, main).
    """
    return derive(
        design_cfg,
        settings.load("cell.yaml"),
        settings.load("scenarios/hole_tour.yaml"),
        settings.load("robot.yaml"),
    )


def test_link_lengths_have_not_drifted(design_cfg: dict, derived: dict) -> None:
    """The written link lengths must equal those derived today."""
    written_text = settings.get(design_cfg, "arm.links")
    geom = derived["geometry"]

    for key, computed in (
        ("pedestal_m", geom.pedestal_m),
        ("upper_arm_m", geom.upper_arm_m),
        ("forearm_m", geom.forearm_m),
        ("wrist_m", geom.wrist_m),
    ):
        assert float(settings.get(written_text, key)) == pytest.approx(
            computed, abs=_LINK_TOLERANCE_M
        ), (
            f"{key} has drifted: written {settings.get(written_text, key)}, derived "
            f"{computed:.6f}. Fix: .venv/bin/python "
            "app/derive_design.py"
        )


def test_reach_is_an_output(design_cfg: dict, derived: dict) -> None:
    """Reach is not an input but the output of the derivation (PROJECT.md §5).

    The reach computed from the written links must equal the one derived from the
    task envelope. If they drift apart, "the 0.376 m small machine decision" is no
    longer the answer to any task, only a number sitting in a file.
    """
    written_text = settings.get(design_cfg, "arm.links")
    written_reach = sum(
        float(settings.get(written_text, name)) for name in ("upper_arm_m", "forearm_m", "wrist_m")
    )
    assert written_reach == pytest.approx(
        derived["geometry"].reach_m, abs=_LINK_TOLERANCE_M
    )

    # Reach must also satisfy the design's reach band rule: no target may be farther
    # from the shoulder than upper_ratio of the two link lengths.
    band = settings.get(design_cfg, "design.reach_band")
    placement = derived["placement"]
    usage = placement["farthest_m"] / placement["two_links_m"]
    assert usage <= float(settings.get(band, "upper_ratio")) + 1e-9
    assert placement["nearest_m"] / placement["two_links_m"] >= float(
        settings.get(band, "lower_ratio")
    ) - 1e-9


def test_joint_limits_have_not_drifted(design_cfg: dict, derived: dict) -> None:
    """The written limits must equal the measured range + margin.

    Limits are the most fragile output of the derivation: the `scan_side` pose asks
    105.1 degrees of j4, and a limit written without accounting for the margin was
    narrowed by the driver's position_margin_ratio (0.98) and left the pose
    unsolvable (the note in config/arm_design.yaml). That failure happened once; this
    test keeps it from happening silently a second time.
    """
    arm = settings.get(design_cfg, "arm")
    wrist_kind = str(settings.get(arm, "wrist"))
    written_text = {
        str(settings.get(e, "name")): e
        for e in list(settings.get(arm, "joints"))
        + list(settings.get(settings.get(arm, "wrist_joints"), wrist_kind))
    }

    for name, (lower, upper) in zip(JOINT_NAMES, derived["limits_rad"]):
        assert name in written_text, f"{name} is missing from arm_design.yaml"
        assert float(settings.get(written_text[name], "lower_limit_rad")) == pytest.approx(
            lower, abs=_LIMIT_TOLERANCE_RAD
        ), f"the lower limit of {name} has drifted"
        assert float(settings.get(written_text[name], "upper_limit_rad")) == pytest.approx(
            upper, abs=_LIMIT_TOLERANCE_RAD
        ), f"the upper limit of {name} has drifted"


def test_derivation_is_deterministic(design_cfg: dict, derived: dict) -> None:
    """If the same input does not produce the same number, regression cannot be measured.

    The derivation includes a sweep; if instability of ordering or floating point
    creeps in, two runs produce different arms and the tests above fail at random.
    """
    recheck = derive(
        design_cfg,
        settings.load("cell.yaml"),
        settings.load("scenarios/hole_tour.yaml"),
        settings.load("robot.yaml"),
    )
    assert recheck["geometry"] == derived["geometry"]
    assert recheck["limits_rad"] == derived["limits_rad"]
    assert recheck["camera_distance_m"] == derived["camera_distance_m"]


def test_scale_consistent_with_scan_poses(derived: dict) -> None:
    """The viewing distance the derivation assumes must agree with the cell's scan poses.

    The derivation sizes the arm saying "the camera will see the envelope from this
    distance"; the scan poses in cell.yaml put the camera at a distance too. If the
    two drift apart, the arm has been sized for a viewing geometry that is not
    actually used, and this raises no error anywhere.

    The bound is kept loose (20%): scan poses are chosen with further criteria such
    as bracket clearance and pixel margin (cell.yaml), so exact equality is not
    expected. What is looked for is the same order of magnitude.
    """
    cell_cfg = settings.load("cell.yaml")
    surface_z = 0.0  # scan poses are in the base frame; the base is on the work surface
    tool_z = float(
        settings.get(
            settings.load(settings.get(cell_cfg, "tool.definition_file")),
            "tool.tip_offset.position_m",
        )[2]
    )

    distances = [
        float(settings.get(pose, "position_m")[2]) - surface_z + tool_z
        for pose in settings.get(cell_cfg, "scan.poses")
    ]
    derived_m = derived["camera_distance_m"]
    for distance in distances:
        assert distance == pytest.approx(derived_m, rel=0.20), (
            f"the scan pose puts the camera at {distance:.3f} m but the arm was sized for "
            f"{derived_m:.3f} m"
        )


def test_j5_range_covers_scan_yaws(design_cfg: dict) -> None:
    """The J5 limit must cover the yaw variety the scan poses ask for.

    The yaw of the scan poses is chosen by bracket clearance (cell.yaml), and that
    choice asks a certain range of J5. If the limit narrows, a scan pose silently
    becomes unsolvable.
    """
    cell_cfg = settings.load("cell.yaml")
    yaws = [
        float(settings.get(pose, "rpy_rad")[2])
        for pose in settings.get(cell_cfg, "scan.poses")
    ]
    requested_rad = max(yaws) - min(yaws)

    wrist = settings.get(
        settings.get(design_cfg, "arm.wrist_joints"),
        str(settings.get(design_cfg, "arm.wrist")),
    )
    j5 = next(e for e in wrist if str(settings.get(e, "name")) == "j5")
    interval = float(settings.get(j5, "upper_limit_rad")) - float(
        settings.get(j5, "lower_limit_rad")
    )
    assert interval >= requested_rad, (
        f"j5 range is {math.degrees(interval):.1f} deg but the scan poses need "
        f"{math.degrees(requested_rad):.1f} deg"
    )
