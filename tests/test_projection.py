"""Tests of the conversion between pixel and world coordinates.

The real question here is: do the image the virtual camera produces and our
projection model describe the same camera? If they diverge, the detector finds the
hole correctly but sends the arm to the wrong place; the fault is searched for in
the vision code and weeks are lost.

The criterion is millimetres: errors are produced as numbers, nobody says "it
seems to fit" (PROJECT.md §3).
"""

from __future__ import annotations

import copy
import math

import numpy as np
import pybullet as pb
import pytest

from common import factory, settings
from driver.base import Pose, RobotDriver
from vision import projection
from vision.projection import ProjectionError

# This file is heavy: it opens a PyBullet connection and/or renders frames
# (phase 18 PR 6g). It can be left out with `pytest -m "not heavy"`.
pytestmark = pytest.mark.heavy



# Threshold for the internal consistency of the projection chain. The real
# measurement target (§3) is of millimetre order; the round trip here must stay
# negligible beside it.
_ROUND_TRIP_THRESHOLD_M = 1e-9

# Agreement threshold between render and model. Measured: du = 0.00, dv = +0.01
# pixels, spread per sample 0.07 pixels (120 samples, three scan poses). The
# threshold is seven times that; a real model error would be of the order of whole
# pixels.
_RENDER_THRESHOLD_PX = 0.5


@pytest.fixture(scope="module")
def robot_cfg() -> dict:
    return settings.load("robot.yaml")


@pytest.fixture(scope="module")
def cell_cfg(cell_setting) -> dict:
    """Windowless cell setting in fixed camera mode.

    The fixed camera is chosen because the accuracy of the projection model must be
    independent of where the arm is; the camera on the arm uses the same mathematics.
    """
    cfg = cell_setting()
    cfg["camera"]["mode"] = "fixed"
    return cfg


@pytest.fixture
def scene_and_camera(robot_cfg: dict, cell_cfg: dict):
    """A scene with its part placed and a camera looking at it."""
    arm: RobotDriver = factory.make_robot_driver(robot_cfg, cell_cfg)
    arm.connect()
    part_scene = factory.make_part_scene(cell_cfg, arm)
    part_scene.place()
    camera = factory.make_camera(cell_cfg, arm)
    camera.connect()

    yield part_scene, camera

    camera.disconnect()
    arm.disconnect()


@pytest.fixture
def scan_scene(robot_cfg: dict, cell_cfg: dict):
    """Camera on the arm, at the first scan pose in settings; part placed.

    This is the condition the detector really works in: the arm goes to the scan pose
    and the camera looks from there. The fixed camera cannot be used for this
    measurement because the arm in its park posture stands in its line of sight and
    its shadow falls on the holes, enlarging the dark blob.
    """
    cfg = copy.deepcopy(cell_cfg)
    cfg["camera"]["mode"] = "on_tip"

    arm: RobotDriver = factory.make_robot_driver(robot_cfg, cfg)
    arm.connect()
    camera = factory.make_camera(cfg, arm)
    camera.connect()
    part_scene = factory.make_part_scene(cfg, arm)

    # The scan pose is approached from the start posture: inverse kinematics is a
    # local solver and is seeded from the current joint state (the note in cell.yaml).
    arm.move_joints(settings.get(robot_cfg, "robot.start_joint_angles_rad"))
    while not arm.is_done():
        pass
    scan = settings.get(cfg, "scan.poses")[0]
    arm.move_to_pose(Pose.from_rpy(settings.get(scan, "position_m"), settings.get(scan, "rpy_rad")))
    while not arm.is_done():
        pass

    part_scene.place()
    yield part_scene, camera

    camera.disconnect()
    arm.disconnect()


# --- self consistency of the model ---------------------------------------


def test_round_trip_gives_same_point(scene_and_camera) -> None:
    """The world -> pixel -> world round trip returns to where it started.

    The true positions of the holes are used; so the test also verifies that the points
    to be used in measurement are exactly those points.
    """
    part_scene, camera = scene_and_camera
    intrinsics = camera.intrinsics_of()
    camera_pose_in_world = camera.get_pose_in_world()
    plane_z = part_scene.top_surface_height_m()

    for hole in part_scene.holes():
        actual = hole.center_pose_in_world.position_m
        pixel = projection.project_to_pixel(intrinsics, camera_pose_in_world, actual)
        restored = projection.project_to_plane(intrinsics, camera_pose_in_world, pixel, plane_z)
        error_m = math.dist(actual, restored)
        assert error_m < _ROUND_TRIP_THRESHOLD_M, (
            f"{hole.name}: round-trip error {error_m * 1000:.6f} mm"
        )


def test_center_pixel_on_optical_axis(scene_and_camera) -> None:
    """The ray leaving the image centre is the viewing axis of the camera."""
    _, camera = scene_and_camera
    intrinsics = camera.intrinsics_of()
    direction = projection.pixel_ray(intrinsics, (intrinsics.cx, intrinsics.cy))
    assert np.allclose(direction, [0.0, 0.0, 1.0], atol=1e-12)


def test_down_looking_camera_center_lands_below(scene_and_camera) -> None:
    """With a camera looking straight down, the image centre is the point right below it."""
    part_scene, camera = scene_and_camera
    intrinsics = camera.intrinsics_of()
    camera_pose_in_world = camera.get_pose_in_world()
    plane_z = part_scene.top_surface_height_m()

    point = projection.project_to_plane(
        intrinsics, camera_pose_in_world, (intrinsics.cx, intrinsics.cy), plane_z
    )
    # The threshold is of micron order: the rpy=pi orientation of the camera does not
    # settle exactly onto a unit quaternion in double precision, leaving a nanometre
    # residual.
    assert np.allclose(point[:2], camera_pose_in_world.position_m[:2], atol=1e-6)
    assert math.isclose(point[2], plane_z, abs_tol=1e-12)


def test_plane_behind_camera_raises(scene_and_camera) -> None:
    """No wild coordinate is returned silently; an error is raised."""
    _, camera = scene_and_camera
    intrinsics = camera.intrinsics_of()
    camera_pose_in_world = camera.get_pose_in_world()
    above_camera_m = camera_pose_in_world.position_m[2] + 1.0

    with pytest.raises(ProjectionError):
        projection.project_to_plane(
            intrinsics, camera_pose_in_world, (intrinsics.cx, intrinsics.cy), above_camera_m
        )


def test_point_behind_camera_cannot_be_projected(scene_and_camera) -> None:
    _, camera = scene_and_camera
    intrinsics = camera.intrinsics_of()
    camera_pose_in_world = camera.get_pose_in_world()
    behind = (
        camera_pose_in_world.position_m[0],
        camera_pose_in_world.position_m[1],
        camera_pose_in_world.position_m[2] + 0.5,
    )

    with pytest.raises(ProjectionError):
        projection.project_to_pixel(intrinsics, camera_pose_in_world, behind)


# --- agreement of model and render ---------------------------------------


def test_intrinsics_match_render_matrix(cell_cfg: dict, scene_and_camera) -> None:
    """Do our intrinsics describe the projection matrix the render really uses?

    This is the most critical link of the projection chain. We compute fx from the
    field of view, while Bullet produces the image with its own matrix; if the two
    diverge, the detector finds the hole correctly but sends the arm to the wrong
    place, and the fault is searched for in the vision code.

    The comparison looks not at the render but directly at the matrix: with lighting,
    shadow and hole geometry out of the picture, the result is exact. In the OpenGL
    projection matrix P[0][0] = 2*fx/width and P[1][1] = 2*fy/height.
    """
    _, camera = scene_and_camera
    intrinsics = camera.intrinsics_of()

    matrix = np.array(
        pb.computeProjectionMatrixFOV(
            fov=float(settings.get(cell_cfg, "camera.vertical_fov_deg")),
            aspect=intrinsics.width / intrinsics.height,
            nearVal=float(settings.get(cell_cfg, "camera.near_plane_m")),
            farVal=float(settings.get(cell_cfg, "camera.far_plane_m")),
        )
    ).reshape(4, 4, order="F")

    assert math.isclose(intrinsics.fx, (intrinsics.width / 2.0) * matrix[0, 0], abs_tol=1e-3)
    assert math.isclose(intrinsics.fy, (intrinsics.height / 2.0) * matrix[1, 1], abs_tol=1e-3)
    # Principal point: image centre plus the measured shift in settings. Bullet
    # produces an ideal pinhole (no distortion), but the row layout of the image it
    # returns is off by one pixel vertically; the shift stands measured in cell.yaml.
    offset_u, offset_v = settings.get(cell_cfg, "camera.principal_point_offset_px")
    assert math.isclose(intrinsics.cx, intrinsics.width / 2.0 + offset_u)
    assert math.isclose(intrinsics.cy, intrinsics.height / 2.0 + offset_v)
    assert not any(intrinsics.distortion)


def test_holes_appear_where_model_says(scan_scene) -> None:
    """Does the model put the hole where the hole really is in the image?

    Unlike the previous one this test looks at the render; it tests the whole chain.
    This test has no right to be loose: the measured agreement is 0.01 pixels.

    This threshold was violated once and a real bug came out. The render was exactly
    one pixel off vertically from the model (du = 0.00, dv = -0.99); the cause was an
    off by one while flipping OpenGL's bottom up row layout. The measured shift was
    written into cell.yaml as a principal point correction. This test is the guard of
    that correction: if the camera implementation or the renderer changes and the
    shift comes back, it is caught here.
    """
    part_scene, camera = scan_scene
    intrinsics = camera.intrinsics_of()
    camera_pose_in_world = camera.get_pose_in_world()
    gray = camera.capture_frame().color.mean(axis=2)

    scale_m = projection.metres_per_pixel(
        intrinsics, camera_pose_in_world, part_scene.top_surface_height_m()
    )
    empty_holes = part_scene.empty_holes()
    assert empty_holes, "the settings have no empty hole; the test is meaningless"

    for hole in empty_holes:
        expected = projection.project_to_pixel(
            intrinsics, camera_pose_in_world, hole.center_pose_in_world.position_m
        )
        found = _dark_blob_center(gray, expected, (hole.diameter_m / 2.0) / scale_m)
        error_px = math.dist(expected, found)
        assert error_px <= _RENDER_THRESHOLD_PX, (
            f"{hole.name}: model {expected}, image {found}, error {error_px:.2f} px"
        )


def test_hole_diameter_in_image_as_expected(scene_and_camera) -> None:
    """Is the scale right: how many pixels is a 12 mm hole in the image?

    The two edges of the hole mouth are dropped from world coordinates to pixels and
    the distance between them is compared with the diameter expected from the scale. If
    fx and fy had drifted apart (an error in field of view or aspect ratio), this test
    would fail.
    """
    part_scene, camera = scene_and_camera
    intrinsics = camera.intrinsics_of()
    camera_pose_in_world = camera.get_pose_in_world()
    scale_m = projection.metres_per_pixel(
        intrinsics, camera_pose_in_world, part_scene.top_surface_height_m()
    )

    hole = part_scene.empty_holes()[0]
    center = hole.center_pose_in_world.position_m
    radius = hole.diameter_m / 2.0

    left_side = projection.project_to_pixel(
        intrinsics, camera_pose_in_world, (center[0] - radius, center[1], center[2])
    )
    right_side = projection.project_to_pixel(
        intrinsics, camera_pose_in_world, (center[0] + radius, center[1], center[2])
    )

    measured_px = math.dist(left_side, right_side)
    expected_px = hole.diameter_m / scale_m
    # The hole is not at the image centre; because of perspective a few percent of
    # deviation is normal. A scale error would be many times that.
    assert math.isclose(measured_px, expected_px, rel_tol=0.05)


def test_true_part_pose_visible_in_image(scene_and_camera) -> None:
    """The part is in the camera's field of view; otherwise the detector tests are meaningless."""
    part_scene, camera = scene_and_camera
    intrinsics = camera.intrinsics_of()
    camera_pose_in_world = camera.get_pose_in_world()

    for hole in part_scene.holes():
        u, v = projection.project_to_pixel(
            intrinsics, camera_pose_in_world, hole.center_pose_in_world.position_m
        )
        assert 0 <= u < intrinsics.width, f"{hole.name} outside the image (u={u:.1f})"
        assert 0 <= v < intrinsics.height, f"{hole.name} outside the image (v={v:.1f})"


def _dark_blob_center(
    gray: np.ndarray,
    center_pixel: tuple[float, float],
    radius_pixels: float,
) -> tuple[float, float]:
    """Finds the centroid of the dark blob in the given window.

    First threshold, then take the centre of the pixels past the threshold. Darkness
    weighting is not used directly: the lighting gradient on the plate surface pulls
    the centroid towards the dark side, and the error grows as the window grows; seen
    by measuring.

    The window is as large as the hole radius; neighbouring holes (the nearest 43
    pixels away) do not get in.
    """
    radius = max(2, int(math.ceil(radius_pixels)))
    u_mid, v_mid = int(round(center_pixel[0])), int(round(center_pixel[1]))
    u_first, u_last = max(0, u_mid - radius), min(gray.shape[1], u_mid + radius + 1)
    v_first, v_last = max(0, v_mid - radius), min(gray.shape[0], v_mid + radius + 1)

    window_obj = gray[v_first:v_last, u_first:u_last]
    threshold_value = (float(window_obj.min()) + float(window_obj.max())) / 2.0
    mask = (window_obj < threshold_value).astype(np.float64)
    if mask.sum() <= 0:
        raise AssertionError("no dark pixel in the window; the hole was not found in the image")

    v_grid, u_grid = np.mgrid[v_first:v_last, u_first:u_last]
    return (
        float((mask * u_grid).sum() / mask.sum()),
        float((mask * v_grid).sum() / mask.sum()),
    )


# --- lens distortion -----------------------------------------------------
#
# The simulation's camera is ideal with zero coefficients. On a real lens they will
# not be zero, and without correction the error eats the budget on its own
# (PROJECT.md §3). The tests here check that the model is ready for a real camera,
# while the zero coefficient test guarantees that the simulation numbers did not
# change.

# The order of an ordinary USB camera. Not made up: with k1 = -0.10 the shift at
# the frame corner comes out analytically as 30.1 pixels, measured 29.8.
_TYPICAL_DISTORTION = (-0.10, 0.02, 0.001, -0.001, 0.0)

# Worst measured round trip error with _TYPICAL_DISTORTION: 0.00065 pixels (a
# 16x12 grid over the image). The threshold is ~15 times that: the inverse in
# cv2.undistortPoints is iterative, not closed form.
_DISTORTED_ROUND_TRIP_THRESHOLD_PX = 0.01


def _intrinsics(distortion) -> "object":
    """Hand built camera independent of the scene, so the coefficient can vary freely."""
    from driver.camera import Intrinsics

    return Intrinsics(
        fx=461.0, fy=461.0, cx=320.0, cy=240.0,
        width=640, height=480, distortion=distortion,
    )


def test_zero_distortion_is_ideal_pinhole() -> None:
    """With zero coefficients the ray is exactly the ideal pinhole formula.

    All simulation measurements rest on this: when distortion correction was added the
    sim numbers should not have moved, and they did not. This test makes that
    guarantee permanent.
    """
    intrinsics = _intrinsics((0.0,) * 5)
    for u, v in ((320.0, 240.0), (0.0, 0.0), (639.0, 479.0), (123.4, 456.7)):
        expected = np.array(
            [(u - intrinsics.cx) / intrinsics.fx, (v - intrinsics.cy) / intrinsics.fy, 1.0]
        )
        expected /= np.linalg.norm(expected)
        assert np.allclose(projection.pixel_ray(intrinsics, (u, v)), expected, atol=1e-15)


def test_distortion_really_shifts_ray() -> None:
    """The correction is not silently skipped: its size is pinned.

    This test closes the blind spot of the round trip test: if both functions ignore
    distortion, the round trip still comes out perfect and the error goes unnoticed.
    What is measured here is the absolute shift.
    """
    ideal = _intrinsics((0.0,) * 5)
    distorted = _intrinsics((-0.10, 0.0, 0.0, 0.0, 0.0))

    # At the optical centre radial distortion is zero by definition.
    center_difference = projection.angle_distance_rad(
        projection.pixel_ray(ideal, (ideal.cx, ideal.cy)),
        projection.pixel_ray(distorted, (distorted.cx, distorted.cy)),
    )
    assert center_difference < 1e-12

    # Measured at the corner: 47.1 mrad. The order of magnitude is pinned; the exact
    # value depends on the tolerance of cv2's inverse.
    corner_difference = projection.angle_distance_rad(
        projection.pixel_ray(ideal, (639.0, 479.0)),
        projection.pixel_ray(distorted, (639.0, 479.0)),
    )
    assert 0.040 < corner_difference < 0.055, f"corner error {corner_difference * 1000:.1f} mrad"


def test_distorted_round_trip_gives_same_point() -> None:
    """With non zero coefficients the forward and inverse models describe the same camera.

    The earlier round trip test was blind to distortion: it would keep passing even
    with coefficients given, because the model did not use them at all.
    """
    intrinsics = _intrinsics(_TYPICAL_DISTORTION)
    camera_pose_in_world = Pose.from_rpy([0.0, 0.0, 0.40], [math.pi, 0.0, 0.0])
    plane_z = 0.0

    worst = 0.0
    for u in range(0, intrinsics.width, 40):
        for v in range(0, intrinsics.height, 40):
            point = projection.project_to_plane(intrinsics, camera_pose_in_world, (u, v), plane_z)
            restored = projection.project_to_pixel(intrinsics, camera_pose_in_world, point)
            worst = max(worst, math.dist((u, v), restored))

    assert worst < _DISTORTED_ROUND_TRIP_THRESHOLD_PX, (
        f"worst round trip {worst:.5f} px"
    )
