"""Correctness of the dynamic torque measuring tool itself (app/measure_dynamic_torque.py).

What it protects. This tool measures the torque lower bound of §5 again, and that
number will choose the motor in phases 12/13. The tool silently measuring wrong
means buying the wrong motor: a class of error that does not show in sim and
surfaces after the money is spent.

PyBullet is not run. What is tested is not physics but the measurement logic: where
the plane is derived from, how "excursions below the plane" are grouped, how
saturation is counted, what happens when the ceiling is exceeded. All of it can and
should be tested with synthetic arrays; putting a 20 round run into the test would
take it into minutes and lose the place it points at the error.
"""

from __future__ import annotations

import pytest

from app.measure_dynamic_torque import (
    SaturationMeasurement,
    _touch_setting,
    _verify_target,
    target_height_m,
)
from common import settings
from driver.base import DriverError, Pose

# --- derivation of the descent plane ------------------------------------


def test_target_height_is_surface_plus_thickness():
    """Plane = work surface + plate thickness − descent depth.

    The hole mouth is the top surface of the plate (PROJECT.md §3). Derived wrongly, the
    overshoot is measured against a wrong zero and the number is meaningless although it
    looks "measured".
    """
    cell_cfg = {"cell": {"work_surface_height_m": 0.30}}
    part_cfg = {"part": {"body": {"size_m": [0.12, 0.08, 0.006]}}}
    scenario_cfg = {
        "scenario": {
            "steps": [
                {"skill": "scan_part"},
                {"skill": "tour_targets",
                 "at_each_target": {"skill": "touch", "descent_depth_m": 0.0}},
            ]
        }
    }
    assert target_height_m(cell_cfg, part_cfg, scenario_cfg) == pytest.approx(0.306)

    # Given a descent depth the plane goes that much lower: the commanded path itself
    # goes into the plate and the overshoot is measured against it.
    scenario_cfg["scenario"]["steps"][1]["at_each_target"]["descent_depth_m"] = 0.002
    assert target_height_m(cell_cfg, part_cfg, scenario_cfg) == pytest.approx(0.304)


def test_missing_touch_step_stops_measurement():
    """In a recipe without 'touch' the overshoot is undefined; it does not silently return zero."""
    scenario_cfg = {"scenario": {"steps": [{"skill": "scan_part"}]}}
    with pytest.raises(DriverError):
        _touch_setting(scenario_cfg)


def test_derivation_consistent_with_real_recipe_and_cell():
    """The plane derived from the real settings in the repository equals the z of the holes.

    No constant is written: two independent routes (cell+part settings and the part's
    own hole definition) have to give the same plane.
    """
    cell_cfg = settings.load("cell.yaml")
    scenario_cfg = settings.load("scenarios/hole_tour.yaml")
    part_cfg = settings.load(str(settings.get(scenario_cfg, "scenario.part")))

    plane_m = target_height_m(cell_cfg, part_cfg, scenario_cfg)
    surface_m = float(settings.get(cell_cfg, "cell.work_surface_height_m"))
    thickness_m = float(settings.get(part_cfg, "part.body.size_m")[2])
    assert plane_m == pytest.approx(surface_m + thickness_m)


def test_derived_plane_checked_against_commanded_target():
    """If the derivation and the target actually given to the arm differ, measurement stops."""
    def _touch_record(z_m):
        class _D:
            target_pose_in_world = Pose(position_m=(0.2, 0.0, z_m), orientation_quat=(0, 0, 0, 1))
        return _D()

    _verify_target([_touch_record(0.306)], 0.306, 0.001)          # agrees
    with pytest.raises(DriverError):
        _verify_target([_touch_record(0.310)], 0.306, 0.001)      # 4 mm apart


# --- grouping of excursions below the plane ------------------------------


_MERGE_RADIUS_M = 0.0015  # motion.position_tolerance_m


def _measurement(target_z_m=0.306, ceiling_nm=2.0, saturation_threshold=0.999,
           merge_m=_MERGE_RADIUS_M):
    return SaturationMeasurement(target_z_m, [ceiling_nm], saturation_threshold, merge_m)


def _give_sequence(measurement, z_sequence, torque_nm=0.0, xy_m=(0.0, 0.0)):
    for z in z_sequence:
        measurement.sample_once([torque_nm], z, xy_m)
    measurement.shut_down()


def test_one_dive_counts_one_descent():
    """One descent = an unbroken run that goes below the plane and comes back up."""
    measurement = _measurement()
    _give_sequence(measurement, [0.310, 0.307, 0.3055, 0.3040, 0.3055, 0.307, 0.310])
    assert len(measurement.excursions_m) == 1
    assert measurement.excursions_m[0] == pytest.approx(0.002, abs=1e-9)  # 0.306 - 0.304


def test_dives_into_separate_holes_counted_separately():
    """Two dives into different holes are not merged."""
    measurement = _measurement()
    measurement.sample_once([0.0], 0.310, (0.20, 0.0))
    measurement.sample_once([0.0], 0.305, (0.20, 0.0))
    measurement.sample_once([0.0], 0.310, (0.20, 0.0))
    measurement.sample_once([0.0], 0.303, (0.24, 0.0))   # 40 mm away: another hole
    measurement.sample_once([0.0], 0.310, (0.24, 0.0))
    measurement.shut_down()
    assert len(measurement.excursions_m) == 2
    assert measurement.excursions_m[0] == pytest.approx(0.001, abs=1e-9)
    assert measurement.excursions_m[1] == pytest.approx(0.003, abs=1e-9)


def test_two_dives_on_same_target_count_once():
    """Found by measuring: the arm dives, comes up above the plane and dives again.

    Raw grouping counted that as two descents (77 excursions / 60 descents over 20
    rounds), and every extra small excursion pulled the mean down: the measurement
    showed what it measured as better than it was. The depth is the larger of the two.
    """
    measurement = _measurement()
    _give_sequence(measurement, [0.310, 0.3030, 0.3065, 0.3050, 0.310], xy_m=(0.20, 0.0))
    assert len(measurement.excursions_m) == 1
    assert measurement.excursions_m[0] == pytest.approx(0.003, abs=1e-9)


def test_open_descent_recorded_at_end():
    """If the run ends while the last descent is below the plane, that descent is not lost."""
    measurement = _measurement()
    _give_sequence(measurement, [0.310, 0.304])
    assert measurement.excursions_m == [pytest.approx(0.002, abs=1e-9)]


def test_trace_above_plane_gives_no_overshoot():
    """A path that never touches produces no overshoot: zero is not confused with 'none'."""
    measurement = _measurement()
    _give_sequence(measurement, [0.330, 0.320, 0.310, 0.3061])
    assert measurement.excursions_m == []


# --- saturation count ----------------------------------------------------


def test_saturation_counts_samples_at_ceiling():
    measurement = _measurement(ceiling_nm=2.0, saturation_threshold=0.999)
    for torque in (0.5, 1.9, 2.0, 1.999, 0.0):
        measurement.sample_once([torque], 0.400)
    # 2.0 and 1.999 pass the threshold (1.998); 1.9 does not.
    assert measurement.saturated_samples[0] == 2
    assert measurement.saturation_ratio_value(0) == pytest.approx(2 / 5)
    assert measurement.peak_torque_nm[0] == pytest.approx(2.0)


def test_torque_over_ceiling_stops_measurement():
    """Test of the ceiling derivation: PyBullet clips the applied torque to maxForce.

    If it is exceeded, the derivation (URDF effort x force_margin_ratio) has drifted
    from what the driver actually applies and the saturation ratio would silently come
    out wrong.
    """
    measurement = _measurement(ceiling_nm=2.0)
    with pytest.raises(DriverError):
        measurement.sample_once([2.5], 0.400)


def test_no_saturation_ratio_without_samples():
    """With no samples the ratio is None: no division by zero and no fake '0%'."""
    assert _measurement().saturation_ratio_value(0) is None
