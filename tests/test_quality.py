"""Quality verdict tests: without a simulator, with synthetic parts of known defects.

Every test puts one defect on the part and verifies that the verdict catches it by
name. That a healthy part is passed is a separate test: a check that fails
everything misses no defect but is also useless.
"""

from __future__ import annotations

import pytest

from common import settings
from driver.base import Pose
from skills import quality
from tests.test_matcher import TOP_SURFACE_Z_M, _detection, _model, _move_points
from vision import matcher
from vision.detector import KIND_HOLE, Detection


@pytest.fixture(scope="module")
def vision_cfg() -> dict:
    return settings.load("vision.yaml")


def _measured_diameter_m(vision_cfg, diameter_m=0.012):
    """The detector measures a healthy hole larger by the factor in settings."""
    return diameter_m * float(settings.get(vision_cfg, "quality.diameter_measurement_factor"))


def _healthy(model, vision_cfg, x=0.55, y=0.0, yaw=0.1):
    """Healthy part: pin hole filled (pin fitted), screw holes empty."""
    detections = _move_points(model, x, y, yaw)
    for order, hole in enumerate(model.holes):
        detections[order] = _modify(
            detections[order],
            state="filled" if hole.kind == "pin" else None,
            diameter_m=_measured_diameter_m(vision_cfg),
        )
    return detections


def _modify(t: Detection, state=None, diameter_m=None, dx=0.0, dy=0.0) -> Detection:
    nit = dict(t.attributes)
    if state is not None:
        nit["status"] = state
    if diameter_m is not None:
        nit["diameter_m"] = diameter_m
    x, y, z = t.pose_in_world.position_m
    return Detection(
        kind=KIND_HOLE,
        pose_in_world=Pose(position_m=(x + dx, y + dy, z), orientation_quat=(0.0, 0.0, 0.0, 1.0)),
        confidence=t.confidence,
        attributes=nit,
    )


def _verdict(vision_cfg, model, detections):
    pose_fit = matcher.fit_pose(detections, model, vision_cfg)
    return quality.evaluate(pose_fit, model, vision_cfg)


def test_healthy_part_passes(vision_cfg):
    model = _model(off_target="hole_0_0")  # part with a pin: a filled pin hole passes too
    h = _verdict(vision_cfg, model, _healthy(model, vision_cfg))
    assert h.verdict == quality.VERDICT_PASS
    assert h.defects() == ()


def test_undrilled_hole_caught(vision_cfg):
    model = _model()
    t = _healthy(model, vision_cfg)
    del t[4]
    h = _verdict(vision_cfg, model, t)
    assert h.verdict == quality.VERDICT_FAIL
    assert [(b.name, b.finding) for b in h.defects()] == [
        (model.holes[4].name, quality.FINDING_NOT_DRILLED)
    ]


def test_missing_pin_caught(vision_cfg):
    model = _model(off_target="hole_0_0")  # this hole is of pin type
    t = _healthy(model, vision_cfg)
    order = [d.kind for d in model.holes].index("pin")
    t[order] = _modify(t[order], state="empty")
    h = _verdict(vision_cfg, model, t)
    assert h.verdict == quality.VERDICT_FAIL
    assert h.defects()[0].finding == quality.FINDING_WRONG_CONTENT


def test_filled_screw_hole_caught(vision_cfg):
    """A screw hole is waiting to be screwed; if it is filled there is a foreign body or
    a screw already fitted.
    """
    model = _model()
    t = _healthy(model, vision_cfg)
    t[3] = _modify(t[3], state="filled")
    h = _verdict(vision_cfg, model, t)
    assert h.verdict == quality.VERDICT_FAIL
    assert h.defects()[0].finding == quality.FINDING_WRONG_CONTENT


def test_oversized_hole_caught(vision_cfg):
    model = _model()
    t = _healthy(model, vision_cfg)
    t[5] = _modify(t[5], diameter_m=_measured_diameter_m(vision_cfg, 0.016))  # 12 -> 16 mm
    h = _verdict(vision_cfg, model, t)
    assert h.verdict == quality.VERDICT_FAIL
    assert h.defects()[0].finding == quality.FINDING_BAD_DIAMETER


@pytest.mark.parametrize("shift_m", [0.002, 0.004])
def test_shifted_hole_called_shifted_not_undrilled(vision_cfg, shift_m):
    """2 mm: it matches and exceeds the shift threshold (1.5 mm). 4 mm: the matcher
    (3 mm) drops it, and 'shifted' is deduced from the leftover blob nearby.
    """
    model = _model()
    t = _healthy(model, vision_cfg)
    t[2] = _modify(t[2], dx=shift_m)
    h = _verdict(vision_cfg, model, t)
    assert h.verdict == quality.VERDICT_FAIL
    assert [b.finding for b in h.defects()] == [quality.FINDING_SHIFTED]


def test_uncertain_detection_says_recheck(vision_cfg):
    model = _model()
    t = _healthy(model, vision_cfg)
    t[1] = _modify(t[1], state="faulty")
    h = _verdict(vision_cfg, model, t)
    assert h.verdict == quality.VERDICT_RECHECK


def test_unfitted_part_says_recheck(vision_cfg):
    model = _model()
    h = _verdict(vision_cfg, model, _healthy(model, vision_cfg)[:1])
    assert h.verdict == quality.VERDICT_RECHECK
    assert h.reason == quality.REASON_INVALID_FIT


def test_definite_defect_outweighs_uncertainty(vision_cfg):
    model = _model()
    t = _healthy(model, vision_cfg)
    t[1] = _modify(t[1], state="faulty")
    del t[4]
    h = _verdict(vision_cfg, model, t)
    assert h.verdict == quality.VERDICT_FAIL


def test_summary_is_readable(vision_cfg):
    model = _model()
    t = _healthy(model, vision_cfg)
    del t[4]
    assert _verdict(vision_cfg, model, t).summary().startswith("FAIL: hole_1_1")


def test_scene_defects_read_and_unknown_kind_rejected():
    from sim.scene import _read_defects

    read_values = _read_defects([{"row_col": [1, 1], "type": "shifted", "value": 0.002}])
    assert read_values == {(1, 1): ("shifted", 0.002)}
    with pytest.raises(ValueError):
        _read_defects([{"row_col": [0, 0], "type": "wrong_type"}])


# --- phase 20 stage 2: "not sure" under degradation -----------------------


def test_high_saturation_says_recheck(vision_cfg):
    """On a glaring surface an empty hole looks filled; instead of a verdict, look again."""
    model = _model(off_target="hole_0_0")
    pose_fit = matcher.fit_pose(_healthy(model, vision_cfg), model, vision_cfg)
    threshold_value = float(settings.get(vision_cfg, "quality.max_saturation_ratio"))
    h = quality.evaluate(pose_fit, model, vision_cfg, saturation_ratio=threshold_value * 2)
    assert h.verdict == quality.VERDICT_RECHECK
    assert h.reason == quality.REASON_SATURATION
    # Below the threshold, and when not given at all, the verdict does not change.
    assert (
        quality.evaluate(pose_fit, model, vision_cfg, saturation_ratio=0.0).verdict
        == quality.VERDICT_PASS
    )
    assert quality.evaluate(pose_fit, model, vision_cfg).verdict == quality.VERDICT_PASS


def test_half_the_holes_wrong_means_suspect_measurement(vision_cfg):
    """Three of six holes defective at once = not the part but the measurement
    (uncalibrated lens, blur). Look again instead of scrapping the part.
    """
    model = _model(off_target="hole_0_0")
    t = _healthy(model, vision_cfg)
    for order in (1, 2, 3):
        t[order] = _modify(t[order], state="filled")  # the screw hole was read as "filled"
    h = _verdict(vision_cfg, model, t)
    assert h.verdict == quality.VERDICT_RECHECK
    assert h.reason == quality.REASON_GLOBAL_ERROR


def test_two_filled_screw_holes_still_a_real_defect(vision_cfg):
    model = _model(off_target="hole_0_0")
    t = _healthy(model, vision_cfg)
    for order in (1, 2):
        t[order] = _modify(t[order], state="filled")
    assert _verdict(vision_cfg, model, t).verdict == quality.VERDICT_FAIL


def test_uniform_swelling_does_not_reject_healthy_part(vision_cfg):
    """Blur makes every hole measure larger by the same ratio; the median of the
    neighbours cancels it. As long as it stays under the absolute limit (25%) the part
    passes.
    """
    model = _model(off_target="hole_0_0")
    t = _healthy(model, vision_cfg)
    factor = 1.12
    for order, hole in enumerate(model.holes):
        t[order] = _modify(t[order], diameter_m=_measured_diameter_m(vision_cfg) * factor)
    assert _verdict(vision_cfg, model, t).verdict == quality.VERDICT_PASS


def test_single_oversized_hole_caught_against_peers(vision_cfg):
    model = _model(off_target="hole_0_0")
    t = _healthy(model, vision_cfg)
    t[4] = _modify(t[4], diameter_m=_measured_diameter_m(vision_cfg) * 1.10)
    h = _verdict(vision_cfg, model, t)
    assert h.verdict == quality.VERDICT_FAIL
    assert [b.finding for b in h.defects()] == [quality.FINDING_BAD_DIAMETER]


def test_sim_scenario_finding_names_match_quality_constants():
    """The sim layer does not import the skill layer; the plain text must not drift apart."""
    from sim import defect_scenarios

    valid = {quality.FINDING_NOT_DRILLED, quality.FINDING_SHIFTED, quality.FINDING_BAD_DIAMETER,
               quality.FINDING_WRONG_CONTENT}
    for name, _, _, expected in defect_scenarios.SCENARIOS:
        assert expected is None or expected in valid, name
