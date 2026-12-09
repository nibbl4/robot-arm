"""Decision paths of the detector: synthetic frame, no render, no simulator.

tests/test_detector.py is expensive: it builds PyBullet and renders at ~0.65 s per
frame, so it tries few placements. What is tested here is not image quality but the
decision paths, so the frame is drawn by hand; the whole file runs in under a
second and in every test it is known exactly where the plate is.

Because the frame is drawn by hand, this file does not answer "does it really look
like that"; that is the job of the other file, which renders. What the tests here
cover are cases that are expensive or impossible to produce by rendering: a plate
overflowing the frame, a plate not found at all and non zero lens distortion (the
simulation is an ideal pinhole, so there the coefficients are always zero).
"""

from __future__ import annotations

import copy
import math

import cv2
import numpy as np
import pytest

from common import factory, settings
from driver.base import Pose
from driver.camera import Frame, Intrinsics
from vision import projection
from vision.detector import KIND_HOLE, KIND_PART
from vision.diagnostics import DiagnosticsProvider

# Measured grey values (config/vision.yaml, comment of blob_threshold_ratio):
# plate surface 174, empty hole 17. The table is darker than the plate.
_PLATE_GRAY = 174
_HOLE_GRAY = 17
_TABLE_GRAY = 60

# Numbers of the real setup: 640x480, 55 degree vertical field of view and the
# 0.250 m viewing distance of scan_center (config/cell.yaml). The scale then comes
# out as the real 0.542 mm/pixel, which is required for the thresholds to stay
# meaningful.
_WIDTH = 640
_HEIGHT = 480
_FOV_DEG = 55.0
_VIEW_DISTANCE_M = 0.250


@pytest.fixture(scope="module")
def cell_cfg() -> dict:
    return settings.load("cell.yaml")


@pytest.fixture(scope="module")
def part_cfg(cell_cfg: dict) -> dict:
    return settings.load(settings.get(cell_cfg, "cell.part.definition_file"))


@pytest.fixture(scope="module")
def vision_cfg() -> dict:
    return settings.load("vision.yaml")


@pytest.fixture(scope="module")
def plane_z(cell_cfg: dict, part_cfg: dict) -> float:
    """Top surface of the plate: the plane the detector intersects the ray with."""
    return float(settings.get(cell_cfg, "cell.work_surface_height_m")) + float(
        settings.get(part_cfg, "part.body.size_m")[2]
    )


def _intrinsics(distortion: tuple[float, ...] = (0.0,) * 5) -> Intrinsics:
    focal = (_HEIGHT / 2.0) / math.tan(math.radians(_FOV_DEG) / 2.0)
    return Intrinsics(
        fx=focal,
        fy=focal,
        cx=_WIDTH / 2.0,
        cy=_HEIGHT / 2.0,
        width=_WIDTH,
        height=_HEIGHT,
        distortion=distortion,
    )


def _camera_pose(plane_z: float) -> Pose:
    """Camera looking straight down at the plane; +Z viewing direction downwards."""
    return Pose.from_rpy([0.0, 0.0, plane_z + _VIEW_DISTANCE_M], [math.pi, 0.0, 0.0])


def _hole_centers_m(part_cfg: dict, center_m, yaw_rad: float) -> list[tuple]:
    """World positions of the holes in the grid, derived from the recipe file."""
    grid = settings.get(part_cfg, "part.holes.grid")
    row = int(settings.get(grid, "row"))
    col = int(settings.get(grid, "col"))
    row_spacing = float(settings.get(grid, "row_spacing_m"))
    col_spacing = float(settings.get(grid, "col_spacing_m"))

    centers = []
    for i in range(row):
        for j in range(col):
            x = (j - (col - 1) / 2.0) * col_spacing
            y = (i - (row - 1) / 2.0) * row_spacing
            centers.append(
                (
                    center_m[0] + x * math.cos(yaw_rad) - y * math.sin(yaw_rad),
                    center_m[1] + x * math.sin(yaw_rad) + y * math.cos(yaw_rad),
                )
            )
    return centers


def _draw_test_frame(
    intrinsics_of: Intrinsics,
    camera_pose: Pose,
    plane_z: float,
    part_cfg: dict,
    center_m,
    yaw_rad: float = 0.0,
    draw_plate: bool = True,
) -> tuple[Frame, list[tuple]]:
    """Draws the plate and its holes; returns (frame, hole centres in the world).

    World points are dropped to pixels with projection.project_to_pixel, that is, with
    the very model the detector uses. That leaves no difference of interpretation
    between the position the test expects and the position the frame shows.
    """
    image = np.full((_HEIGHT, _WIDTH, 3), _TABLE_GRAY, dtype=np.uint8)
    size_m = settings.get(part_cfg, "part.body.size_m")
    diameter_m = float(settings.get(part_cfg, "part.holes.diameter_m"))

    def to_pixel(x: float, y: float) -> tuple[float, float]:
        return projection.project_to_pixel(
            intrinsics_of, camera_pose, (x, y, plane_z)
        )

    if draw_plate:
        half_x, half_y = float(size_m[0]) / 2.0, float(size_m[1]) / 2.0
        corners = []
        for mark_x, mark_y in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
            local_x, local_y = mark_x * half_x, mark_y * half_y
            corners.append(
                to_pixel(
                    center_m[0]
                    + local_x * math.cos(yaw_rad)
                    - local_y * math.sin(yaw_rad),
                    center_m[1]
                    + local_x * math.sin(yaw_rad)
                    + local_y * math.cos(yaw_rad),
                )
            )
        cv2.fillPoly(
            image,
            [np.round(np.array(corners)).astype(np.int32)],
            (_PLATE_GRAY,) * 3,
        )
    else:
        image[:] = _PLATE_GRAY

    centers = _hole_centers_m(part_cfg, center_m, yaw_rad)
    for x, y in centers:
        center_px = to_pixel(x, y)
        edge_px = to_pixel(x + diameter_m / 2.0, y)
        radius_px = math.dist(center_px, edge_px)
        cv2.circle(
            image,
            (int(round(center_px[0])), int(round(center_px[1]))),
            int(round(radius_px)),
            (_HOLE_GRAY,) * 3,
            thickness=cv2.FILLED,
            lineType=cv2.LINE_AA,
        )

    return Frame(color=image, depth_m=None, timestamp_s=0.0), centers


def _error_mm(detection, center_m) -> float:
    return math.dist(detection.pose_in_world.position_m[:2], center_m) * 1000.0


def _nearest_error_mm(detections, center_m) -> float:
    holes = [t for t in detections if t.kind == KIND_HOLE]
    return min((_error_mm(t, center_m) for t in holes), default=float("inf"))


# --- reference: does the synthetic frame really work ----------------------


def test_synthetic_frame_all_holes_found(
    vision_cfg, part_cfg, cell_cfg, plane_z
) -> None:
    """The rest of the file rests on this: the frame is drawn right and gets detected."""
    intrinsics = _intrinsics()
    pose = _camera_pose(plane_z)
    frame, centers = _draw_test_frame(intrinsics, pose, plane_z, part_cfg, (0.0, 0.0))

    detector = factory.make_detector(vision_cfg, part_cfg, cell_cfg)
    detections = detector.find(frame, intrinsics, pose)

    assert sum(1 for t in detections if t.kind == KIND_PART) == 1
    assert sum(1 for t in detections if t.kind == KIND_HOLE) == len(centers)
    for center in centers:
        assert _nearest_error_mm(detections, center) < 0.5


# --- clipped blob --------------------------------------------------------


def test_hole_outside_frame_not_reported(
    vision_cfg, part_cfg, cell_cfg, plane_z
) -> None:
    """A hole cut by the image edge must not be returned as a detection.

    A clipped blob passed both existing filters: the area filter (min_area_ratio
    0.30) does not reject until 63% of the blob is cut off, and solidity cannot at
    all: cutting a circle with a straight edge leaves a piece that is still convex
    (measured: solidity 0.959 even at 63% clipping).

    Had it been reported, its centre would be off by millimetres, and that is the
    insidious part: as long as the shift stays under the matcher's max_residual_m
    limit (3 mm) the detection counts as a valid inlier, corrupts the fit from the
    inside and never shows in the error statistics.
    """
    intrinsics = _intrinsics()
    pose = _camera_pose(plane_z)

    # Shift the plate left so that the two holes of the left column overflow the frame.
    # The shift is given in metres, not pixels, and derived from the scale.
    scale_m = projection.metres_per_pixel(intrinsics, pose, plane_z)
    half_width_m = (_WIDTH / 2.0) * scale_m
    col_spacing = float(
        settings.get(part_cfg, "part.holes.grid.col_spacing_m")
    )
    center = (-(half_width_m - col_spacing), 0.0)

    frame, centers = _draw_test_frame(intrinsics, pose, plane_z, part_cfg, center)
    detector = factory.make_detector(vision_cfg, part_cfg, cell_cfg)
    detections = detector.find(frame, intrinsics, pose)

    clipped = [m for m in centers if m[0] < center[0]]
    healthy = [m for m in centers if m[0] > center[0]]
    assert clipped and healthy, "the placement makes the test meaningless"

    for center_m in clipped:
        assert _nearest_error_mm(detections, center_m) > 3.0, (
            f"hole {center_m} outside the frame was reported"
        )
    for center_m in healthy:
        assert _nearest_error_mm(detections, center_m) < 0.5, (
            f"good hole {center_m} was lost; the filter is too wide"
        )


# --- when the plate is not found -----------------------------------------


def _frame_without_plate(intrinsics, pose, plane_z, part_cfg):
    """A frame in which the plate contour cannot be found: the surface fills the frame.

    The contour area far exceeds max_area_ratio (2.5) times the expected, so the
    plate does not pass the filter: the same situation as the plate filling the frame
    or overflowing its edge in a real cell.
    """
    return _draw_test_frame(intrinsics, pose, plane_z, part_cfg, (0.0, 0.0), draw_plate=False)


def test_missing_plate_searches_whole_image(
    vision_cfg, part_cfg, cell_cfg, plane_z
) -> None:
    """With search_whole_image_if_missing: true the holes must still be found."""
    intrinsics = _intrinsics()
    pose = _camera_pose(plane_z)
    frame, centers = _frame_without_plate(intrinsics, pose, plane_z, part_cfg)

    detector = factory.make_detector(vision_cfg, part_cfg, cell_cfg)
    detections = detector.find(frame, intrinsics, pose)

    assert not [t for t in detections if t.kind == KIND_PART], "no plate should have been found"
    assert len([t for t in detections if t.kind == KIND_HOLE]) == len(centers)
    for center in centers:
        assert _nearest_error_mm(detections, center) < 0.5


def test_missing_plate_no_detection_when_disabled(
    vision_cfg, part_cfg, cell_cfg, plane_z
) -> None:
    """With the setting false the detector returns early: the other half of the branch.

    This branch had never run until 2026-09-08. The incident in which the chessboard
    produced 10 false blobs (PROJECT.md §14) came from exactly here: when the plate is
    not found the whole image is searched and every dark thing on the table becomes a
    candidate.
    """
    closed = copy.deepcopy(vision_cfg)
    closed["detector"]["plate"]["search_whole_image_if_missing"] = False

    intrinsics = _intrinsics()
    pose = _camera_pose(plane_z)
    frame, _ = _frame_without_plate(intrinsics, pose, plane_z, part_cfg)

    detector = factory.make_detector(closed, part_cfg, cell_cfg)
    assert detector.find(frame, intrinsics, pose) == []


# --- lens distortion -----------------------------------------------------
#
# This path never runs in simulation: sim/pybullet_camera.py derives the intrinsics
# from the render field of view and gives distortion (0,0,0,0,0). So the
# undistortPoints call of vision/projection.py had only been tested with zero
# coefficients. At the move to a real camera (PROJECT.md phase 15) this is the first
# place to break; the two tests below run that path in advance.

_K1 = -0.10  # order of magnitude of an ordinary USB lens (projection.py)


def _frame_corner_m(intrinsics_of, camera_pose, plane_z, part_cfg):
    """The most extreme centre position that keeps the plate in the frame.

    Distortion is almost nil at the image centre and grows with the square of the
    radius. With the plate in the middle of the frame even k1 = -0.10 shifts a hole by
    only 0.30 mm (measured), so a test done in the middle cannot tell whether the
    correction works. So the plate is pushed to the corner while staying entirely in
    the frame. The bound is derived from the scale, not written by hand: half the
    frame minus half the plate minus one hole diameter of margin.
    """
    scale_m = projection.metres_per_pixel(
        intrinsics_of, camera_pose, plane_z
    )
    size_m = settings.get(part_cfg, "part.body.size_m")
    diameter_m = float(settings.get(part_cfg, "part.holes.diameter_m"))
    return (
        (_WIDTH / 2.0) * scale_m - float(size_m[0]) / 2.0 - diameter_m,
        (_HEIGHT / 2.0) * scale_m - float(size_m[1]) / 2.0 - diameter_m,
    )


def test_distorted_camera_positions_correct(
    vision_cfg, part_cfg, cell_cfg, plane_z
) -> None:
    """The hole position must come out right with non zero coefficients too."""
    intrinsics = _intrinsics((_K1, 0.0, 0.0, 0.0, 0.0))
    pose = _camera_pose(plane_z)
    center = _frame_corner_m(intrinsics, pose, plane_z, part_cfg)
    frame, centers = _draw_test_frame(intrinsics, pose, plane_z, part_cfg, center)

    detector = factory.make_detector(vision_cfg, part_cfg, cell_cfg)
    detections = detector.find(frame, intrinsics, pose)

    assert len([t for t in detections if t.kind == KIND_HOLE]) == len(centers)
    for center in centers:
        assert _nearest_error_mm(detections, center) < 0.5


def test_ignoring_distortion_exceeds_error_budget(
    vision_cfg, part_cfg, cell_cfg, plane_z
) -> None:
    """Control test: without the correction the error must really grow.

    Without this the test above proves nothing: it could keep passing even if the
    correction were silently removed. Here the same distorted frame is solved with
    ideal (distortion free) intrinsics, and the error is shown to exceed the 3.0 mm
    error budget of §3.
    """
    distorted_intrinsics = _intrinsics((_K1, 0.0, 0.0, 0.0, 0.0))
    ideal_intrinsics = _intrinsics()
    pose = _camera_pose(plane_z)
    center = _frame_corner_m(distorted_intrinsics, pose, plane_z, part_cfg)
    frame, centers = _draw_test_frame(distorted_intrinsics, pose, plane_z, part_cfg, center)

    detector = factory.make_detector(vision_cfg, part_cfg, cell_cfg)
    detections = detector.find(frame, ideal_intrinsics, pose)

    worst = max(_nearest_error_mm(detections, m) for m in centers)
    assert worst > 3.0, (
        f"with distortion ignored the worst error is {worst:.2f} mm; the check test cannot tell "
        "them apart"
    )


# --- surface brightness is a spatial field (2026-09-22) -------------------
#
# `_surface_brightness` returned a single 75th percentile over the whole mask and
# fed both thresholding and the empty/filled classification. Under a gradient, one
# end of the plate darker than the other, the number of holes stayed right but the
# positions shifted: 2.48 mm measured in §3, 83% of the error budget. That was the
# insidious part: an operator looking at the count thought nothing had gone wrong.
#
# There is no render here: the gradient is applied to the frame by hand and the
# tests run in under a second.


def _apply_gradient(frame: Frame, severity: float) -> Frame:
    """Linear darkening from left to right, the same form as
    `vision/degradation.brightness_gradient`; but that module does not run on the
    production path (enforced by an AST test) and cannot be imported from a test
    either, so it is built here.
    """
    image = frame.color.astype(np.float32)
    width = image.shape[1]
    factor = np.linspace(1.0, 1.0 - severity, width, dtype=np.float32)
    image *= factor[None, :, None]
    return Frame(
        color=np.clip(image, 0, 255).astype(np.uint8),
        depth_m=frame.depth_m,
        timestamp_s=frame.timestamp_s,
    )


def test_brightness_field_equals_global_in_flat_light(
    cell_cfg, part_cfg, vision_cfg, plane_z
) -> None:
    """Under flat lighting the local estimate must equal the global percentile.

    This is the real proof that the fix is right: nothing may change in an
    undegraded scene. If this does not hold, what was done is not a fix but a silent
    shift of the thresholds.
    """
    intrinsics = _intrinsics()
    camera_pose = _camera_pose(plane_z)
    # The camera looks straight down at (0,0) (`_camera_pose`); the plate goes there.
    frame, _ = _draw_test_frame(intrinsics, camera_pose, plane_z, part_cfg, (0.0, 0.0))

    gray = cv2.cvtColor(frame.color, cv2.COLOR_BGR2GRAY)
    mask = np.zeros(gray.shape, dtype=np.uint8)
    mask[gray > (_TABLE_GRAY + _PLATE_GRAY) // 2] = 255

    detector = factory.make_detector(vision_cfg, part_cfg, cell_cfg)
    global_value = detector._surface_brightness(gray, mask)
    area = detector._surface_brightness_region(gray, mask, 40.0, global_value)

    inside_plate = area[mask > 0]
    assert np.allclose(inside_plate, global_value, atol=1.0), (
        "under flat light the field departed from the global value: "
        f"{inside_plate.min():.1f}..{inside_plate.max():.1f} vs {global_value:.1f}"
    )


def test_brightness_field_follows_gradient(
    cell_cfg, part_cfg, vision_cfg, plane_z
) -> None:
    """Under a gradient the field must vary spatially: it cannot be a single number."""
    intrinsics = _intrinsics()
    camera_pose = _camera_pose(plane_z)
    frame, _ = _draw_test_frame(intrinsics, camera_pose, plane_z, part_cfg, (0.0, 0.0))
    frame = _apply_gradient(frame, 0.4)

    gray = cv2.cvtColor(frame.color, cv2.COLOR_BGR2GRAY)
    mask = np.zeros(gray.shape, dtype=np.uint8)
    mask[gray > _TABLE_GRAY + 10] = 255

    detector = factory.make_detector(vision_cfg, part_cfg, cell_cfg)
    global_value = detector._surface_brightness(gray, mask)
    area = detector._surface_brightness_region(gray, mask, 40.0, global_value)

    inside = area[mask > 0]
    scatter = float(inside.max() - inside.min())
    assert scatter > 10.0, (
        f"the field does not follow the gradient; spread is only {scatter:.1f} grey levels"
    )


# Note: the position test under a gradient is not here but in
# `tests/test_detector.py`.
#
# It was tried here first and did not work: on a hand drawn frame the old code and
# the new code give the same error (0.2548 mm, unchanged between gradient 0.0 and
# 0.8). The cause is not a flaw of the synthetic frame but its nature: the plate is
# painted a flat 174 and the hole a flat 17, so the transition between them is over
# in one pixel. Where the threshold falls moves nothing on that ramp. In a rendered
# frame the transition, with shadow, spreads over a few pixels, and the 2.48 mm shift
# is born exactly there.
#
# It would have been possible to draw a frame that fails, and it was not done: that
# would not be the test catching the bug but a frame made up to imitate it.



# --- diagnostics: measured and reported, enters no decision --------------
#
# Phase 18 PR 4. No number in this section feeds a threshold; the tests prove that
# separately too (the first test below).


def test_find_with_diagnostics_gives_same_detections(
    vision_cfg, part_cfg, cell_cfg, plane_z
) -> None:
    """`find()` and `find_with_diagnostics()[0]` must be equal to the last float bit.

    The guard of the refactor: `find()` is now a thin wrapper of
    `find_with_diagnostics`, and surface brightness moved up out of `_find_holes`. An
    approximate comparison would make this test useless: the shift it has to catch is
    born in the last digits anyway.
    """
    intrinsics = _intrinsics()
    pose = _camera_pose(plane_z)
    frame, _ = _draw_test_frame(intrinsics, pose, plane_z, part_cfg, (0.0, 0.0))

    detector = factory.make_detector(vision_cfg, part_cfg, cell_cfg)
    plain = detector.find(frame, intrinsics, pose)
    with_diagnostics, diagnostics = detector.find_with_diagnostics(frame, intrinsics, pose)

    assert len(plain) == len(with_diagnostics)
    for a, b in zip(plain, with_diagnostics):
        assert a.kind == b.kind
        assert a.pose_in_world.position_m == b.pose_in_world.position_m
        assert a.confidence == b.confidence
    assert diagnostics.plate_found is True


def test_diagnostics_provider_contract(vision_cfg, part_cfg, cell_cfg) -> None:
    """The detector must really declare the optional diagnostics capability.

    The caller asks with `isinstance(..., DiagnosticsProvider)`; if protocol and
    implementation drift apart, diagnostics are silently never produced.
    """
    detector = factory.make_detector(vision_cfg, part_cfg, cell_cfg)
    assert isinstance(detector, DiagnosticsProvider)


def test_saturation_ratio_measured(
    vision_cfg, part_cfg, cell_cfg, plane_z
) -> None:
    """A known fraction of the plate is pushed to saturation; the ratio must find it."""
    intrinsics = _intrinsics()
    pose = _camera_pose(plane_z)
    frame, _ = _draw_test_frame(intrinsics, pose, plane_z, part_cfg, (0.0, 0.0))

    detector = factory.make_detector(vision_cfg, part_cfg, cell_cfg)
    _, clean = detector.find_with_diagnostics(frame, intrinsics, pose)
    assert clean.saturation_ratio == pytest.approx(0.0, abs=1e-6)

    # Saturate the left half of the plate. The plate centre is in the middle of the
    # frame, so the left half cuts the left half of the plate too.
    bright = frame.color.copy()
    bright[:, : _WIDTH // 2] = np.where(
        bright[:, : _WIDTH // 2] == _PLATE_GRAY, 255, bright[:, : _WIDTH // 2]
    )
    _, saturated = detector.find_with_diagnostics(
        Frame(color=bright, depth_m=None, timestamp_s=0.0), intrinsics, pose
    )

    assert saturated.saturation_ratio > 0.3, (
        f"half the plate is at 255 but the ratio is only {saturated.saturation_ratio:.3f}"
    )
    assert saturated.saturation_ratio < 0.7


def test_saturation_measured_from_plate_not_search_region(
    vision_cfg, part_cfg, cell_cfg, plane_z
) -> None:
    """The ratio must be measured on the undilated plate mask, not on the search region.

    The search mask deliberately spills outside the plate so as not to clip a hole at
    the edge (`mask_margin_hole_diameters`). The pixels there say nothing about
    whether the light on the plate is clipped. The same distinction had been measured
    for the surface brightness field in PR 2, and overlooking it produced 13 false
    detections in 10 rounds.

    The test compares the two masks directly (the same pattern as the brightness field
    test in this file): the spill region is saturated and the ratios from the two
    masks must differ. Drawing the frame that way from the start was not possible:
    putting a band of 255 around the plate changes the cluster Otsu separates and
    would also enlarge the plate contour.
    """
    intrinsics = _intrinsics()
    pose = _camera_pose(plane_z)
    frame, _ = _draw_test_frame(intrinsics, pose, plane_z, part_cfg, (0.0, 0.0))

    detector = factory.make_detector(vision_cfg, part_cfg, cell_cfg)
    gray = cv2.cvtColor(frame.color, cv2.COLOR_BGR2GRAY)
    scale_m = projection.metres_per_pixel(intrinsics, pose, plane_z)

    search_result = detector._find_plate(gray, scale_m)
    assert search_result.box is not None

    search_mask = detector._hole_search_mask(gray.shape, search_result.box, scale_m)
    reference_mask = detector._plate_mask(gray.shape, search_result.box)

    overflow = (search_mask > 0) & (reference_mask == 0)
    assert overflow.any(), "the search mask never extends beyond the plate"
    gray[overflow] = 255

    from_plate = detector._saturation_ratio(gray, reference_mask)
    from_search = detector._saturation_ratio(gray, search_mask)

    assert from_plate == pytest.approx(0.0, abs=1e-6), (
        f"the overflow region was counted as plate: {from_plate:.3f}"
    )
    assert from_search > 0.2, (
        "the test does not test itself: the overflow region is not in the search mask either"
    )


def test_scale_mm_per_pixel_reported(
    vision_cfg, part_cfg, cell_cfg, plane_z
) -> None:
    """The reported scale must equal the independent computation of the projection."""
    intrinsics = _intrinsics()
    pose = _camera_pose(plane_z)
    frame, _ = _draw_test_frame(intrinsics, pose, plane_z, part_cfg, (0.0, 0.0))

    detector = factory.make_detector(vision_cfg, part_cfg, cell_cfg)
    _, diagnostics = detector.find_with_diagnostics(frame, intrinsics, pose)

    expected = projection.metres_per_pixel(intrinsics, pose, plane_z)
    assert diagnostics.scale_m == pytest.approx(expected, rel=1e-12)


def test_plate_corners_reported_in_world(
    vision_cfg, part_cfg, cell_cfg, plane_z
) -> None:
    """The four corners must come in world coordinates; no pixels may leak.

    The proof is in z: in pixels there would be no third component. The z of every
    corner is the plane the ray intersects, that is, the top surface of the plate.
    """
    intrinsics = _intrinsics()
    pose = _camera_pose(plane_z)
    center_m = (0.0, 0.0)
    frame, _ = _draw_test_frame(intrinsics, pose, plane_z, part_cfg, center_m)

    detector = factory.make_detector(vision_cfg, part_cfg, cell_cfg)
    detections = detector.find(frame, intrinsics, pose)
    plate = next(t for t in detections if t.kind == KIND_PART)

    corners = plate.attributes["corners_in_world"]
    assert len(corners) == 4
    for corner in corners:
        assert len(corner) == 3
        assert corner[2] == pytest.approx(plane_z, abs=1e-9)

    size_m = settings.get(part_cfg, "part.body.size_m")
    half_x, half_y = float(size_m[0]) / 2.0, float(size_m[1]) / 2.0
    for corner in corners:
        assert abs(abs(corner[0] - center_m[0]) - half_x) < 0.002
        assert abs(abs(corner[1] - center_m[1]) - half_y) < 0.002


def test_diagnostics_produced_without_plate(
    vision_cfg, part_cfg, cell_cfg, plane_z
) -> None:
    """Diagnostics must not go quiet when the plate is not found.

    This is exactly when the operator needs numbers most: if the screen shows nothing
    but "no plate", it is not said whether the framing, the light or the declaration
    is wrong.
    """
    intrinsics = _intrinsics()
    pose = _camera_pose(plane_z)
    # No plate is drawn: the whole frame is flat plate grey, no contour.
    frame, _ = _draw_test_frame(intrinsics, pose, plane_z, part_cfg, (0.0, 0.0), draw_plate=False)

    detector = factory.make_detector(vision_cfg, part_cfg, cell_cfg)
    _, diagnostics = detector.find_with_diagnostics(frame, intrinsics, pose)

    assert diagnostics.plate_found is False
    assert diagnostics.scale_m > 0.0
    assert diagnostics.surface_brightness > 0.0
    assert 0.0 <= diagnostics.saturation_ratio <= 1.0


def test_rejected_candidate_edges_reported(
    vision_cfg, part_cfg, cell_cfg, plane_z
) -> None:
    """With a declaration 10x too large the plate is rejected, and the rejected
    candidate must be reported.

    This is the gap ui/form.py points at: there is no cross check for the plate size;
    if 12 is typed instead of 0.12 the detector cannot pass the area filter and "the
    reason is never told to the operator". The world size of the rejected candidate is
    the only number that can build that sentence.
    """
    intrinsics = _intrinsics()
    pose = _camera_pose(plane_z)
    frame, _ = _draw_test_frame(intrinsics, pose, plane_z, part_cfg, (0.0, 0.0))

    true_size_m = settings.get(part_cfg, "part.body.size_m")
    inflated = copy.deepcopy(part_cfg)
    inflated["part"]["body"]["size_m"] = [
        float(true_size_m[0]) * 10.0,
        float(true_size_m[1]) * 10.0,
        float(true_size_m[2]),
    ]

    detector = factory.make_detector(vision_cfg, inflated, cell_cfg)
    detections, diagnostics = detector.find_with_diagnostics(frame, intrinsics, pose)

    assert not [t for t in detections if t.kind == KIND_PART], (
        "with a 10x inflated declaration no plate should be found"
    )
    assert diagnostics.plate_found is False
    assert diagnostics.largest_candidate_edges_m is not None

    long_m, short_m = diagnostics.largest_candidate_edges_m
    assert long_m == pytest.approx(float(true_size_m[0]), abs=0.004)
    assert short_m == pytest.approx(float(true_size_m[1]), abs=0.004)


# --- rejection counters (phase 18 PR 6a) ---------------------------------
#
# The counters are diagnostics: none is fed back into a threshold. That is what the
# tests check too: is the number right, and are the detections the same after the
# counter was added.


def test_filtering_counters_add_up_on_clean_scene(
    vision_cfg, part_cfg, cell_cfg, plane_z
) -> None:
    """The four gates + accepted must equal the raw contour count.

    If the total does not add up, a rejection path is not being counted and the
    problem 6a solved (a silently dropped candidate) is back.
    """
    intrinsics = _intrinsics()
    pose = _camera_pose(plane_z)
    frame, centers = _draw_test_frame(intrinsics, pose, plane_z, part_cfg, (0.0, 0.0))

    detector = factory.make_detector(vision_cfg, part_cfg, cell_cfg)
    _detections, diagnostics = detector.find_with_diagnostics(frame, intrinsics, pose)

    filtering = diagnostics.hole_filtering
    assert filtering is not None
    total = (
        filtering.out_of_area
        + filtering.clipped
        + filtering.no_center
        + filtering.projection_error
        + filtering.accepted
    )
    assert total == filtering.contour, f"filter totals do not add up: {filtering}"
    assert filtering.accepted == len(centers)


def test_no_plate_leaves_filtering_none(
    vision_cfg, part_cfg, cell_cfg, plane_z
) -> None:
    """"Never searched" and "searched, all rejected" are different things.

    Showing zero would say the second, and the operator would think the holes were
    looked for and not found; with no plate the holes are not looked for at all.
    """
    cfg = copy.deepcopy(vision_cfg)
    cfg["detector"]["plate"]["search_whole_image_if_missing"] = False
    intrinsics = _intrinsics()
    pose = _camera_pose(plane_z)
    frame, _ = _frame_without_plate(intrinsics, pose, plane_z, part_cfg)

    detector = factory.make_detector(cfg, part_cfg, cell_cfg)
    _detections, diagnostics = detector.find_with_diagnostics(frame, intrinsics, pose)

    assert diagnostics.plate_found is False
    assert diagnostics.hole_filtering is None


def test_wrong_declared_diameter_shows_area_gate(
    vision_cfg, part_cfg, cell_cfg, plane_z
) -> None:
    """The moment the counters earn their keep: the operator declared the diameter wrong.

    In a real cell what shows would be "no holes found", with no way to say why. With
    the diameter quadrupled the expected area grows 16x, the real holes are caught by
    the area filter and the counter says so by name.
    """
    intrinsics = _intrinsics()
    pose = _camera_pose(plane_z)
    frame, _ = _draw_test_frame(intrinsics, pose, plane_z, part_cfg, (0.0, 0.0))

    wrong_part = copy.deepcopy(part_cfg)
    true_diameter = float(settings.get(part_cfg, "part.holes.diameter_m"))
    wrong_part["part"]["holes"]["diameter_m"] = true_diameter * 4.0

    detector = factory.make_detector(vision_cfg, wrong_part, cell_cfg)
    _detections, diagnostics = detector.find_with_diagnostics(frame, intrinsics, pose)

    filtering = diagnostics.hole_filtering
    assert filtering is not None
    assert filtering.accepted == 0, "a hole of the wrong diameter should not have been accepted"
    assert filtering.out_of_area > 0, f"the rejection does not show at the area gate: {filtering}"


def test_filtering_summary_logged_once_per_frame(
    vision_cfg, part_cfg, cell_cfg, plane_z, caplog
) -> None:
    """One line per candidate would make the log unusable.

    Even in an undegraded scene dozens of blobs are rejected per frame; what is tested
    is that the summary is a single line.
    """
    intrinsics = _intrinsics()
    pose = _camera_pose(plane_z)
    frame, _ = _draw_test_frame(intrinsics, pose, plane_z, part_cfg, (0.0, 0.0))
    detector = factory.make_detector(vision_cfg, part_cfg, cell_cfg)

    with caplog.at_level("INFO", logger="vision.plate_detector"):
        detector.find_with_diagnostics(frame, intrinsics, pose)

    lines = [k for k in caplog.records if "hole_filtering" in k.message]
    assert len(lines) == 1, f"expected one line per frame: {lines}"
    assert "accepted=" in lines[0].message and "projection_error=" in lines[0].message
