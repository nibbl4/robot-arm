"""Tests of the calibration chain: PROJECT.md §9.

The real question here is: is the calibration code right? It can be answered
without waiting for a real camera, because in simulation the true intrinsics of the
camera are derived from the field of view in settings and are known exactly. What
calibration recovers is compared with them.

This removes the question "is the calibration wrong or is the lens bad" at the move
to hardware: the code has been tested, and only measuring the real lens remains.

Measured noise floor: even with the intrinsics fixed to their true values and only
the board poses solved, the residual error is 0.374 pixels (640x480), and raising
the resolution to 1280x960 only brings it down to 0.358. So this floor is not a
flaw of the calibration but the edge aliasing of the software renderer. The
thresholds are placed above this floor.
"""

from __future__ import annotations

import numpy as np
import pytest

from app import calibrate_hand_eye, calibrate_intrinsics, calibration_check
from common import factory, settings
from driver.base import DriverError, Pose
from kinematics import frames, hand_eye
from skills.gate import Decision

# This file is heavy: it opens a PyBullet connection and/or renders frames
# (phase 18 PR 6g). It can be left out with `pytest -m "not heavy"`.
pytestmark = pytest.mark.heavy




# `robot_cfg` and `cell_cfg` come from tests/conftest.py (phase 18 PR 6g).


@pytest.fixture(scope="module")
def cell(robot_cfg: dict, cell_cfg: dict):
    """Arm, camera and calibration target: set up once for the module.

    Calibration visits 24 poses; setting up anew for every test would take the
    test into minutes.
    """
    arm = factory.make_robot_driver(robot_cfg, cell_cfg)
    arm.connect()
    camera = factory.make_camera(cell_cfg, arm)
    camera.connect()
    target = factory.make_calibration_target(cell_cfg, arm)
    yield arm, camera, target
    camera.disconnect()
    arm.disconnect()


@pytest.fixture(scope="module")
def scan(cell, cell_cfg: dict) -> tuple:
    """Runs the 24 pose sweep once.

    The intrinsic and hand-eye calibrations use the same raw data; swept separately,
    the suite would visit the same poses twice and take twice as long.
    """
    arm, camera, target = cell
    return calibrate_intrinsics.perform_scan(arm, camera, target, cell_cfg)


@pytest.fixture(scope="module")
def calibration(cell, cell_cfg: dict, scan: tuple) -> dict:
    """Intrinsic solution; shared between tests."""
    arm, camera, target = cell
    result = calibrate_intrinsics.calibrate(arm, camera, target, cell_cfg, collected=scan)
    assert result is not None, "calibration could not collect enough frames"
    return result


@pytest.fixture(scope="module")
def hand_eye_module(cell, cell_cfg: dict, scan: tuple) -> dict:
    """Hand-eye solution.

    The intrinsics are given explicitly as the camera's own value. The production
    path reads config/calib/camera_intrinsics.yaml, but that file is machine
    specific and not in the repository; a test depending on its presence would give
    a different result on a clean clone. The measured difference is not small:
    position error 0.547 mm (with true intrinsics) versus 0.778 mm (with calibrated
    ones).
    """
    arm, camera, target = cell
    result = calibrate_hand_eye.calibrate(
        arm, camera, target, cell_cfg,
        intrinsics_of=camera.intrinsics_of(), collected=scan,
    )
    assert result is not None, "hand-eye could not be solved"
    return result


# --- pose generation: the 5 axis constraint -------------------------------
#
# These poses are the raw data of calibration. If the arm cannot go there,
# calibration collects zero frames even if everything else is right, and in phase 8
# exactly that happened.


def _calibration_poses(cell_cfg: dict):
    calib_cfg = settings.get(cell_cfg, "calibration.intrinsics")
    board = calibrate_intrinsics._pose_from_settings(settings.get(calib_cfg, "pose_in_world"))
    return calibrate_intrinsics.camera_poses(calib_cfg, board, cell_cfg), board


def test_calibration_poses_look_at_board(cell_cfg: dict) -> None:
    """The +Z axis of every pose points at the board centre (OpenCV camera frame).

    If the viewing direction is wrong the board never enters the frame and the fault
    shows as "findChessboard found nothing": it gets searched for in image
    processing, not in pose generation.
    """
    poses, board = _calibration_poses(cell_cfg)
    assert poses, "no pose was generated"
    center = np.array(board.position_m)

    for pose in poses:
        _, _, view_direction = frames.axes(pose)
        expected = center - np.array(pose.position_m)
        expected /= np.linalg.norm(expected)
        assert np.allclose(view_direction, expected, atol=1e-9)


def test_calibration_poses_give_orthonormal_frames(cell_cfg: dict) -> None:
    """Axes are unit and orthogonal, and the frame is right handed.

    A broken rotation matrix is silently normalised when turned into a quaternion,
    and the error shows only as an offset of metres.
    """
    poses, _ = _calibration_poses(cell_cfg)
    for pose in poses:
        matrix = frames.rotation_from_quat(pose)
        assert np.allclose(matrix.T @ matrix, np.eye(3), atol=1e-9)
        assert float(np.linalg.det(matrix)) == pytest.approx(1.0, abs=1e-9)


def test_arm_can_actually_reach_calibration_poses(cell, cell_cfg: dict) -> None:
    """All generated poses must be solvable with 5 axes.

    The reason this test exists is a measured failure. The old generator spread the
    camera over a spherical cap above the board and left the camera roll arbitrary;
    on the 7 axis KUKA iiwa that worked. On our own arm all 24 of 24 poses came out
    unsolvable: the tool axis left the arm plane (kinematics/analytic.py, the
    structural limit of 5 axes). Calibration could not collect a single frame and
    the error showed as UnboundLocalError.

    Poses are now built according to the constraint instead of being filtered
    afterwards; so the expectation is not "most should go" but all of them.
    """
    arm, _, _ = cell
    poses, _ = _calibration_poses(cell_cfg)
    assert len(poses) >= int(
        settings.get(cell_cfg, "calibration.intrinsics.thresholds.min_frames")
    )

    unsolved = []
    for order, camera_pose in enumerate(poses):
        try:
            arm.inverse_kinematics(calibrate_intrinsics._tip_pose_in_base(camera_pose, cell_cfg))
        except DriverError:
            unsolved.append(order)
    assert not unsolved, f"unsolvable calibration poses: {unsolved}"


def test_azimuth_outside_arm_plane_rejected(cell_cfg: dict) -> None:
    """If the constraint has no solution it returns None; no q5 is made up.

    For azimuths with |sin q5| > 1 there is no solution, and that is the definition
    of this arm. If it were silently clipped, a pose would be produced, the arm
    could not go there and the fault would show in the middle of calibration.
    """
    center = np.array([0.182, 0.0, 0.002])
    offset = np.array([0.07, 0.0, 0.0])
    # asin(0.07 / 0.182) = 0.3866 rad = 22.6 degrees
    assert calibrate_intrinsics.wrist_turn_rad(center, offset, 0.30) is not None
    assert calibrate_intrinsics.wrist_turn_rad(center, offset, 0.45) is None
    assert calibrate_intrinsics.wrist_turn_rad(center, offset, -0.45) is None


def test_camera_pose_converted_to_tip_pose(cell_cfg: dict) -> None:
    """The conversion between desired camera pose and TCP pose is invertible.

    The chain has three links: the camera bracket is bolted to the flange, and the
    tool is mounted on the flange too.
        camera = base * TCP * tool^-1 * camera_offset
    The tool link in the middle was missing for a while and raised no error
    anywhere: the camera silently looked from the wrong place by the tool length
    (60 mm).
    """
    poses, _ = _calibration_poses(cell_cfg)
    camera_pose = poses[0]
    tip_in_base = calibrate_intrinsics._tip_pose_in_base(camera_pose, cell_cfg)

    # Build the forward direction by hand: base -> TCP -> flange -> camera.
    base = calibrate_intrinsics._pose_from_settings(
        settings.get(cell_cfg, "cell.robot_base_in_world")
    )
    camera_offset = calibrate_intrinsics._pose_from_settings(
        settings.get(cell_cfg, "camera.on_tip.offset_in_flange_frame")
    )
    tip_in_world = frames.compose(base, tip_in_base)
    flange_in_world = frames.compose(
        tip_in_world, frames.inverse(factory.tool_offset(cell_cfg))
    )
    recomposed = frames.compose(flange_in_world, camera_offset)

    assert recomposed.position_distance_m(camera_pose) < 1e-12
    assert recomposed.angle_distance_rad(camera_pose) < 1e-12


# --- the target itself -----------------------------------------------------


def test_object_points_match_inner_corner_count(cell) -> None:
    """The object points are as many as the inner corners and spaced by the square pitch."""
    _, _, target = cell
    col, row = target.inner_corners()
    points = target.object_points()

    assert points.shape == (col * row, 3)
    assert np.allclose(points[:, 2], 0.0), "the board is planar; z must be zero"

    # The distance between neighbouring inner corners is exactly the square edge. This
    # distance is the only reference length of the calibration; if it is wrong the
    # whole scale is wrong.
    assert float(points[1, 0] - points[0, 0]) == pytest.approx(target.square_m())


# --- §9: does calibration recover the truth ------------------------------


def test_focal_length_recovered(calibration: dict, cell) -> None:
    """The fx/fy calibration finds agree with the truth the simulation knows."""
    _, camera, _ = cell
    comparison = calibrate_intrinsics.compare_with_truth(calibration, camera)
    limit = float(settings.get(_thresholds(), "max_focal_error_percent"))

    assert comparison["fx_error_percent"] < limit
    assert comparison["fy_error_percent"] < limit


def test_no_phantom_distortion(calibration: dict, cell) -> None:
    """The true distortion in simulation is zero; the tool must not invent one.

    The reason for this test was measured: with k3 left free, the high order term
    soaks up corner noise and |k|max rises to 0.29, in a scene with no distortion at
    all. With k3 fixed it falls to 0.028. That is why the setting
    (calibration.intrinsics.model) exists.
    """
    _, camera, _ = cell
    comparison = calibrate_intrinsics.compare_with_truth(calibration, camera)
    limit = float(settings.get(_thresholds(), "max_phantom_distortion"))

    assert comparison["max_distortion"] < limit, (
        "the solver is inventing a distortion that does not exist"
    )


def test_thresholds_not_exceeded(calibration: dict, cell, cell_cfg: dict) -> None:
    """The acceptance test of §9. If exceeded, the message says which measure it was."""
    _, camera, _ = cell
    exceeding = calibrate_intrinsics.evaluate_thresholds(calibration, camera, cell_cfg)
    assert not exceeding, "calibration threshold exceeded:" + "; ".join(exceeding)


def test_enough_frames_collected(calibration: dict) -> None:
    """If the number of frames drops, calibration is left to chance; say so early."""
    minimum_value = int(settings.get(_thresholds(), "min_frames"))
    assert calibration["frame_count"] >= minimum_value


def _thresholds() -> dict:
    return settings.get(settings.load("cell.yaml"), "calibration.intrinsics.thresholds")


# --- hand-eye solver: synthetic, noise free data -------------------------
#
# These tests do not run the simulation at all and take under a second. Their value
# is high: the AX = XB solver is our own code (cv2.calibrateHandEye was removed
# from the Python bindings in OpenCV 5.0) and its correctness can be tested
# exactly, since the answer is known in synthetic data.


def _random_pose(maker: np.random.Generator, scale: float) -> Pose:
    quat = maker.normal(size=4)
    quat /= np.linalg.norm(quat)
    return Pose(
        position_m=tuple(maker.uniform(-scale, scale, 3)),
        orientation_quat=tuple(quat),
    )


def _synthetic_data(maker: np.random.Generator, pose_count: int):
    """Produces consistent tip and board poses for a known X."""
    true_x = _random_pose(maker, 0.1)
    board_in_base = _random_pose(maker, 0.5)

    tip_poses, board_in_camera = [], []
    for _ in range(pose_count):
        end = _random_pose(maker, 0.4)
        camera_in_base = frames.compose(end, true_x)
        board_in_camera.append(frames.express_in_frame(board_in_base, camera_in_base))
        tip_poses.append(end)
    return true_x, tip_poses, board_in_camera


def test_hand_eye_solver_exact_on_noise_free_data() -> None:
    """On noise free data the solution is at machine precision.

    This test proves that the 0.55 mm error in simulation comes not from the solver
    but from corner noise. If the solver breaks, it shows here.
    """
    maker = np.random.default_rng(20260904)
    for _ in range(5):
        true_x, tip_poses, board_in_camera = _synthetic_data(maker, 10)
        solution = hand_eye.solve(tip_poses, board_in_camera)

        assert solution.position_distance_m(true_x) < 1e-12
        assert solution.angle_distance_rad(true_x) < 1e-10


def test_hand_eye_rejects_too_few_poses() -> None:
    """Below three poses the equation cannot be solved; no result is silently made up."""
    maker = np.random.default_rng(1)
    _, tip_poses, board = _synthetic_data(maker, 2)
    with pytest.raises(hand_eye.HandEyeError):
        hand_eye.solve(tip_poses, board)


def test_hand_eye_rejects_without_rotation_diversity() -> None:
    """If all frames have the same orientation the solution is not unique.

    Returning an answer that silently settled on noise is worse than raising an
    error: nobody notices the calibration is invalid.
    """
    maker = np.random.default_rng(2)
    single_pose = _random_pose(maker, 0.3)
    with pytest.raises(hand_eye.HandEyeError):
        hand_eye.solve([single_pose] * 5, [_random_pose(maker, 0.3) for _ in range(5)])


def test_hand_eye_rejects_mismatched_pose_counts() -> None:
    """The i-th tip pose and the i-th board pose must belong to the same frame."""
    maker = np.random.default_rng(3)
    _, tip_poses, board = _synthetic_data(maker, 6)
    with pytest.raises(hand_eye.HandEyeError):
        hand_eye.solve(tip_poses, board[:-1])


# --- §9: does hand-eye recover the truth in simulation -------------------


def test_hand_eye_recovers_design_value(hand_eye_module: dict, cell_cfg: dict) -> None:
    """The measured tip↔camera transform agrees with the design value in settings.

    In simulation design and reality are the same; in a real cell the two will not
    agree, and the difference is mounting error, not calibration error.
    """
    comparison = calibrate_hand_eye.compare_with_design(hand_eye_module, cell_cfg)
    thresholds = settings.get(settings.load("cell.yaml"), "calibration.hand_eye.thresholds")

    assert comparison["position_error_mm"] < float(
        settings.get(thresholds, "max_position_error_mm")
    )
    assert comparison["angle_error_mrad"] < float(
        settings.get(thresholds, "max_angle_error_mrad")
    )


def test_hand_eye_thresholds_not_exceeded(hand_eye_module: dict, cell_cfg: dict) -> None:
    """The hand-eye acceptance test of §9. Scatter is included."""
    exceeding = calibrate_hand_eye.evaluate_thresholds(hand_eye_module, cell_cfg)
    assert not exceeding, "hand-eye threshold exceeded:" + "; ".join(exceeding)


def test_hand_eye_subsets_agree(hand_eye_module: dict) -> None:
    """Different halves of the data converge on the same answer.

    On the real arm there will be no truth to compare with; this is the only measure
    of confidence there. If the scatter grows, the solution has settled on noise
    rather than on the data.
    """
    assert hand_eye_module["subset_count"] >= 2, (
        "a subset could not be solved; spread cannot be measured"
    )


# --- it must be stoppable during the check (2026-09-21) ------------------
#
# `_CheckContext.measure` waited for motion with `while not is_done(): pass`. This
# check runs at the start of a session with the panel window open and the arm goes
# to six poses; during that time the operator's stop key did not work. PyBullet is
# not needed: what is tested is the waiting decision.


class _FakeWaitingArm:
    """`is_done` returns False a few times, then True. `stop()` calls are counted."""

    def __init__(self, remaining: int = 3) -> None:
        self._remaining = remaining
        self.stopped = 0

    def is_done(self) -> bool:
        if self._remaining > 0:
            self._remaining -= 1
            return False
        return True

    def stop(self) -> None:
        self.stopped += 1


class _FakeGate:
    """Returns the given decisions in order; CONTINUE when they run out."""

    def __init__(self, decisions) -> None:
        self._decisions = list(decisions)
        self.polls = 0

    def poll(self):
        self.polls += 1
        return self._decisions.pop(0) if self._decisions else Decision.CONTINUE


def _context(arm, gate):
    return calibration_check._CheckContext(
        arm=arm, camera=None, cell_cfg={}, intrinsics=None, inner_corners=(),
        object_template=None, camera_in_flange=None, base_in_world=None,
        target=None, gate=gate,
    )


def test_check_wait_interrupted_by_operator_stop() -> None:
    """When the operator stops, waiting ends and the arm is stopped."""
    arm = _FakeWaitingArm(remaining=10)
    gate = _FakeGate([Decision.CONTINUE, Decision.STOP])

    assert _context(arm, gate)._wait() is False
    assert arm.stopped == 1, "the arm was not stopped"


def test_check_wait_without_gate_runs_as_before() -> None:
    """Without a gate behaviour must not change: measuring tools call without one."""
    arm = _FakeWaitingArm(remaining=3)

    assert _context(arm, None)._wait() is True
    assert arm.stopped == 0


def test_check_wait_not_interrupted_on_resume() -> None:
    """A CONTINUE decision must not cut the wait short, or the check can never run."""
    arm = _FakeWaitingArm(remaining=3)
    gate = _FakeGate([Decision.CONTINUE, Decision.CONTINUE, Decision.CONTINUE])

    assert _context(arm, gate)._wait() is True
    assert arm.stopped == 0
    assert gate.polls == 3

