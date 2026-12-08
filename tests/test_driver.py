"""Tests that the simulation driver implements the RobotDriver interface correctly.

The tests open no GUI (gui: false) and do not run in real time; every poll takes a
single sim step, so the run is fast and deterministic.

This file deliberately looks at the interface contract and not at the internals of
the concrete class. When a real hardware driver is written, the same tests should
be applicable to it.
"""

from __future__ import annotations

import copy
import math

import pytest

from common import factory, settings
from driver.base import (
    IKUnsolvable,
    LimitViolation,
    Pose,
    RobotDriver,
    RobotState,
    StatusCode,
)
from driver.camera import Camera, Frame, Intrinsics
from kinematics import frames

# This file is heavy: it opens a PyBullet connection and/or renders frames
# (phase 18 PR 6g). It can be left out with `pytest -m "not heavy"`.
pytestmark = pytest.mark.heavy



# Not a constant of the test itself; a safety limit against polling a motion for
# ever. The driver's timeout setting is far smaller than this.
_MAX_POLLS = 200_000


# `robot_cfg` and `cell_cfg` come from tests/conftest.py (phase 18 PR 6g).


@pytest.fixture
def arm(robot_cfg: dict, cell_cfg: dict) -> RobotDriver:
    driver = factory.make_robot_driver(robot_cfg, cell_cfg)
    driver.connect()
    yield driver
    driver.disconnect()


def _finish_move(driver: RobotDriver) -> None:
    """Polls until the motion is done. The way the is_done() contract is used."""
    for _ in range(_MAX_POLLS):
        if driver.is_done():
            return
    pytest.fail("motion did not finish within a reasonable number of polls")


# --- interface conformance -----------------------------------------------


def test_driver_implements_abstract_interface(robot_cfg: dict, cell_cfg: dict) -> None:
    """The factory gives an object of the abstract type and no method is missing."""
    driver = factory.make_robot_driver(robot_cfg, cell_cfg)
    assert isinstance(driver, RobotDriver)
    for method_name in (
        "connect",
        "disconnect",
        "get_state",
        "move_joints",
        "move_to_pose",
        "move_linear",
        "stop",
        "is_done",
        "set_tip_offset",
    ):
        assert callable(getattr(driver, method_name))


def test_motion_without_connection_raises(robot_cfg: dict, cell_cfg: dict) -> None:
    driver = factory.make_robot_driver(robot_cfg, cell_cfg)
    with pytest.raises(Exception):
        driver.move_joints([0.0] * 7)


def test_connect_disconnect_state(arm: RobotDriver) -> None:
    assert arm.get_state().state is StatusCode.READY
    arm.disconnect()
    arm.disconnect()  # disconnecting a second time is not an error


# --- state ---------------------------------------------------------------


def test_get_state_types(arm: RobotDriver) -> None:
    state = arm.get_state()
    assert isinstance(state, RobotState)
    assert len(state.joint_angles_rad) == len(state.joint_velocities_rad_s)
    assert len(state.joint_angles_rad) > 0
    assert isinstance(state.tip_pose_in_robot_base, Pose)
    assert len(state.tip_pose_in_robot_base.position_m) == 3
    assert len(state.tip_pose_in_robot_base.orientation_quat) == 4
    assert isinstance(state.state, StatusCode)


def test_timestamp_increases(arm: RobotDriver) -> None:
    before = arm.get_state().timestamp_s
    after = arm.get_state().timestamp_s
    assert after > before


def test_start_configuration_comes_from_config(arm: RobotDriver, robot_cfg: dict) -> None:
    expected = settings.get(robot_cfg, "robot.start_joint_angles_rad")
    current = arm.get_state().joint_angles_rad
    tolerance = settings.get(robot_cfg, "motion.joint_tolerance_rad")
    assert len(current) == len(expected)
    for actual, target in zip(current, expected):
        assert abs(actual - target) <= tolerance


# --- joint motion --------------------------------------------------------


def test_move_joints_reaches_target(arm: RobotDriver, robot_cfg: dict) -> None:
    target = list(arm.get_state().joint_angles_rad)
    target[0] += 0.3
    arm.move_joints(target)

    assert not arm.is_done(), "motion looks finished while it has only just started"
    _finish_move(arm)

    state = arm.get_state()
    assert state.state is StatusCode.READY
    tolerance = settings.get(robot_cfg, "motion.joint_tolerance_rad")
    for actual, requested in zip(state.joint_angles_rad, target):
        assert abs(actual - requested) <= tolerance


def test_is_done_true_without_command(arm: RobotDriver) -> None:
    assert arm.is_done()


def test_joint_count_mismatch_raises(arm: RobotDriver) -> None:
    with pytest.raises(Exception):
        arm.move_joints([0.0])


def test_out_of_limit_target_rejected(arm: RobotDriver) -> None:
    target = list(arm.get_state().joint_angles_rad)
    target[0] = 100.0  # far beyond every joint limit
    with pytest.raises(LimitViolation):
        arm.move_joints(target)
    assert arm.get_state().state is StatusCode.ERROR


def test_limits_not_exceeded(arm: RobotDriver) -> None:
    """Since the driver reads the limits from the URDF and narrows them, no joint overflows."""
    target = list(arm.get_state().joint_angles_rad)
    target[1] += 0.5
    arm.move_joints(target)
    _finish_move(arm)
    for angle in arm.get_state().joint_angles_rad:
        assert abs(angle) < math.pi


# --- cartesian motion ----------------------------------------------------


def _demo_pose(cell_cfg: dict, name: str) -> Pose:
    """Reads the named pose in the demo settings, so there is no coordinate constant in the test."""
    for pose_cfg in settings.get(cell_cfg, "demo.poses"):
        if pose_cfg["name"] == name:
            return Pose.from_rpy(pose_cfg["position_m"], pose_cfg["rpy_rad"])
    raise AssertionError(f"demo pose not found: {name}")


def test_move_to_pose_reaches_target(arm: RobotDriver, robot_cfg: dict, cell_cfg: dict) -> None:
    target_pose_in_robot_base = _demo_pose(cell_cfg, "above_table")
    arm.move_to_pose(target_pose_in_robot_base)
    _finish_move(arm)

    state = arm.get_state()
    assert state.state is StatusCode.READY
    error_m = state.tip_pose_in_robot_base.position_distance_m(target_pose_in_robot_base)
    assert error_m <= settings.get(robot_cfg, "motion.position_tolerance_m")


def test_unreachable_pose_raises_ik_error(arm: RobotDriver) -> None:
    far_pose_in_robot_base = Pose.from_rpy([5.0, 0.0, 5.0], [0.0, 0.0, 0.0])
    with pytest.raises(IKUnsolvable):
        arm.move_to_pose(far_pose_in_robot_base)
    assert arm.get_state().state is StatusCode.ERROR


def test_move_linear_stays_on_line(
    arm: RobotDriver, robot_cfg: dict, cell_cfg: dict
) -> None:
    """The tip must not deviate markedly from the straight line between start and target."""
    arm.move_to_pose(_demo_pose(cell_cfg, "above_hole"))
    _finish_move(arm)

    start = arm.get_state().tip_pose_in_robot_base
    target = _demo_pose(cell_cfg, "descent")
    arm.move_linear(target)

    max_error_m = 0.0
    for _ in range(_MAX_POLLS):
        if arm.is_done():
            break
        current = arm.get_state().tip_pose_in_robot_base
        max_error_m = max(max_error_m, _direct_error_m(start, target, current))
    else:
        pytest.fail("linear motion did not finish")

    assert arm.get_state().state is StatusCode.READY
    # The waypoint tolerance is the upper bound of the deviation the path allows.
    assert max_error_m <= settings.get(robot_cfg, "motion.linear_path_tolerance_m")


def _direct_error_m(start: Pose, target: Pose, point: Pose) -> float:
    """Perpendicular distance of the point to the start-target segment."""
    direction = [s - b for b, s in zip(start.position_m, target.position_m)]
    length_m = math.sqrt(sum(component * component for component in direction))
    if length_m == 0.0:
        return point.position_distance_m(target)
    unit = [component / length_m for component in direction]
    difference = [n - b for b, n in zip(start.position_m, point.position_m)]
    projected = sum(f * b for f, b in zip(difference, unit))
    perpendicular = [f - projected * b for f, b in zip(difference, unit)]
    return math.sqrt(sum(component * component for component in perpendicular))


# --- stop and tip offset -------------------------------------------------


def test_stop_cancels_motion(arm: RobotDriver) -> None:
    """The target is derived from j1's own limits; no constant angle is written.

    It used to be +1.0 rad, which was no problem on the KUKA iiwa (j1 ±2.96). On our
    own arm j1 is ±0.968, and the test fell with LimitViolation before it could test
    stop() at all: the behaviour under test had not broken, the test's number had been
    carried over.
    """
    start = list(arm.get_state().joint_angles_rad)
    lower, upper = arm.joint_limits_rad()[0]
    # Go to the wide side of the range, a little short of the limit: the motion must be
    # long enough not to finish before stop() is called.
    margin_rad = 0.05
    target = list(start)
    target[0] = (
        upper - margin_rad if (upper - start[0]) >= (start[0] - lower) else lower + margin_rad
    )
    assert abs(target[0] - start[0]) > margin_rad, (
        "the j1 range is too narrow for the test to mean anything"
    )
    arm.move_joints(target)
    assert not arm.is_done()

    arm.stop()
    assert arm.is_done(), "is_done() must be True immediately after stop()"
    assert arm.get_state().state is StatusCode.READY

    # The arm is stopping: after a few steps the speeds fall below the rest threshold.
    for _ in range(_MAX_POLLS):
        state = arm.get_state()
        if all(abs(speed) < 1e-3 for speed in state.joint_velocities_rad_s):
            break
    else:
        pytest.fail("the arm did not stop after stop()")

    # Since it was stopped before reaching the target, the first joint must be short of it.
    assert abs(arm.get_state().joint_angles_rad[0] - target[0]) > 0.0


def test_tip_offset_shifts_reported_pose(arm: RobotDriver) -> None:
    """The offset is the difference between flange and TCP in a snapshot of the same instant.

    It cannot be measured with two separate get_state() calls, and this was measured:
    get_state() advances the simulation one step and the arm moves 0.25 mm between the
    two reads. The old form did exactly that and read 0.10010 m instead of 0.10000,
    while the offset computation was flawless. RobotState already carries flange and
    TCP in the same packet (driver/base.py); measure from there.
    """
    shift_by_m = 0.10
    arm.set_tip_offset(Pose.from_rpy([0.0, 0.0, shift_by_m], [0.0, 0.0, 0.0]))
    state = arm.get_state()

    # The TCP expressed in the flange frame is the reported offset itself.
    measured = frames.express_in_frame(
        state.tip_pose_in_robot_base, state.flange_pose_in_robot_base
    )
    assert measured.position_m[0] == pytest.approx(0.0, abs=1e-7)
    assert measured.position_m[1] == pytest.approx(0.0, abs=1e-7)
    assert measured.position_m[2] == pytest.approx(shift_by_m, abs=1e-7)
    assert measured.angle_distance_rad(Pose.from_rpy([0, 0, 0], [0, 0, 0])) == pytest.approx(
        0.0, abs=1e-7
    )

    # At zero offset the TCP coincides with the flange: the default behaviour.
    arm.set_tip_offset(Pose.from_rpy([0.0, 0.0, 0.0], [0.0, 0.0, 0.0]))
    state = arm.get_state()
    assert state.tip_pose_in_robot_base.position_distance_m(
        state.flange_pose_in_robot_base
    ) == pytest.approx(0.0, abs=1e-9)


def test_tip_offset_applied_to_pose_target(
    arm: RobotDriver, robot_cfg: dict, cell_cfg: dict
) -> None:
    """With the offset fitted, what goes to the target must be the TCP, not the tip itself."""
    arm.set_tip_offset(Pose.from_rpy([0.0, 0.0, 0.05], [0.0, 0.0, 0.0]))
    target_pose_in_robot_base = _demo_pose(cell_cfg, "above_table")
    arm.move_to_pose(target_pose_in_robot_base)
    _finish_move(arm)

    error_m = arm.get_state().tip_pose_in_robot_base.position_distance_m(
        target_pose_in_robot_base
    )
    assert error_m <= settings.get(robot_cfg, "motion.position_tolerance_m")


# --- virtual camera ------------------------------------------------------


@pytest.fixture
def camera(arm: RobotDriver, cell_cfg: dict) -> Camera:
    device = factory.make_camera(cell_cfg, arm)
    device.connect()
    yield device
    device.disconnect()


def test_camera_implements_abstract_interface(camera: Camera) -> None:
    assert isinstance(camera, Camera)


def test_frame_resolution_matches_config(camera: Camera, cell_cfg: dict) -> None:
    frame = camera.capture_frame()
    assert isinstance(frame, Frame)
    width = settings.get(cell_cfg, "camera.resolution.width")
    height = settings.get(cell_cfg, "camera.resolution.height")
    assert frame.color.shape == (height, width, 3)
    assert frame.color.dtype.name == "uint8"
    assert frame.depth_m is not None
    assert frame.depth_m.shape == (height, width)


def test_intrinsics_consistent_with_fov(camera: Camera, cell_cfg: dict) -> None:
    intrinsics = camera.intrinsics_of()
    assert isinstance(intrinsics, Intrinsics)

    height = settings.get(cell_cfg, "camera.resolution.height")
    view_angle = settings.get(cell_cfg, "camera.vertical_fov_deg")
    expected_fy = (height / 2.0) / math.tan(math.radians(view_angle) / 2.0)

    assert intrinsics.fy == pytest.approx(expected_fy)

    # The principal point is the image centre plus the measured shift in settings. The
    # shift would ideally be zero, but the row layout of the render shifts it one pixel
    # vertically (the comment in cell.yaml). The test verifies the setting, not the
    # ideal; otherwise it would count a measured fact as an "error".
    offset_u, offset_v = settings.get(cell_cfg, "camera.principal_point_offset_px")
    width = settings.get(cell_cfg, "camera.resolution.width")
    assert intrinsics.cx == pytest.approx(width / 2.0 + offset_u)
    assert intrinsics.cy == pytest.approx(height / 2.0 + offset_v)
    assert intrinsics.matrix().shape == (3, 3)


def test_on_tip_camera_follows_arm(arm: RobotDriver, cell_cfg: dict) -> None:
    """The camera on the arm must produce a different image when the arm moves."""
    on_tip_cfg = copy.deepcopy(cell_cfg)
    on_tip_cfg["camera"]["mode"] = "on_tip"

    device = factory.make_camera(on_tip_cfg, arm)
    device.connect()
    try:
        before = device.capture_frame().color.copy()

        target = list(arm.get_state().joint_angles_rad)
        target[0] += 0.6
        arm.move_joints(target)
        _finish_move(arm)

        after = device.capture_frame().color
        assert not (before == after).all(), "the image did not change although the arm moved"
    finally:
        device.disconnect()


def test_fixed_camera_produces_frame(arm: RobotDriver, cell_cfg: dict) -> None:
    """Fixed mode works whatever the default mode in settings is."""
    fixed_cfg = copy.deepcopy(cell_cfg)
    fixed_cfg["camera"]["mode"] = "fixed"

    device = factory.make_camera(fixed_cfg, arm)
    device.connect()
    try:
        before = device.capture_frame()
        target = list(arm.get_state().joint_angles_rad)
        target[0] += 0.4
        arm.move_joints(target)
        _finish_move(arm)
        after = device.capture_frame()

        assert before.color.shape == after.color.shape
        assert after.timestamp_s >= before.timestamp_s
    finally:
        device.disconnect()


def test_on_tip_camera_approaches_target_as_it_lowers(arm: RobotDriver, cell_cfg: dict) -> None:
    """The camera on the arm descends with it: depth at the image centre shrinks."""
    on_tip_cfg = copy.deepcopy(cell_cfg)
    on_tip_cfg["camera"]["mode"] = "on_tip"

    device = factory.make_camera(on_tip_cfg, arm)
    device.connect()
    try:
        high = _demo_pose(cell_cfg, "above_hole")
        arm.move_to_pose(high)
        _finish_move(arm)
        far_m = _center_depth_m(device)

        low = _demo_pose(cell_cfg, "descent")
        arm.move_linear(low)
        _finish_move(arm)
        near_m = _center_depth_m(device)

        # Depth must shrink by as much as the arm descended.
        descent_m = high.position_m[2] - low.position_m[2]
        assert near_m < far_m
        assert (far_m - near_m) == pytest.approx(descent_m, abs=0.01)
    finally:
        device.disconnect()


def _center_depth_m(camera: Camera) -> float:
    frame = camera.capture_frame()
    assert frame.depth_m is not None
    intrinsics = camera.intrinsics_of()
    return float(frame.depth_m[int(intrinsics.cy), int(intrinsics.cx)])
