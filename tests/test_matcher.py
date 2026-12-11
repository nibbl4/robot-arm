"""Matcher tests: without opening a simulator, with synthetic point sets.

These tests deliberately run without PyBullet: the matcher does pure geometry, and
being testable without building the whole image chain is the evidence that it has a
good interface. It also lets cases that are hard to produce in simulation, such as
outliers, missing holes and symmetry, be set up under full control.
"""

from __future__ import annotations

import math

import pytest

from common import settings
from common.part_model import HoleModel, PartModel
from driver.base import Pose
from vision import matcher
from vision.detector import KIND_HOLE, KIND_PART, Detection

# The model being the same size as the real plate is deliberate: the thresholds
# (max_residual_m) are tuned to the real hole pitches; if the synthetic model were
# at another scale, the test would be checking numbers it made up instead of the
# settings.
ROW_SPACING_M = 0.08
COL_SPACING_M = 0.07
TOP_SURFACE_Z_M = 0.306
THICKNESS_M = 0.006


@pytest.fixture(scope="module")
def vision_cfg() -> dict:
    return settings.load("vision.yaml")


def _model(yaw_range=(-0.5, 0.5), off_target: str = "pin_0_0") -> PartModel:
    """2x3 grid: the pattern of the real plate."""
    holes = []
    for row in range(2):
        for col in range(3):
            name = f"hole_{row}_{col}"
            holes.append(
                HoleModel(
                    name=name,
                    row=row,
                    col=col,
                    center_xy_in_part_m=(
                        (col - 1) * COL_SPACING_M,
                        (row - 0.5) * ROW_SPACING_M,
                    ),
                    diameter_m=0.012,
                    kind="pin" if name == off_target else "screw",
                    target=name != off_target,
                )
            )
    return PartModel(
        name="synthetic_plate",
        holes=tuple(holes),
        body_size_m=(0.24, 0.16, THICKNESS_M),
        yaw_range_rad=yaw_range,
    )


def _detection(x: float, y: float, state: str = "empty", confidence: float = 0.9) -> Detection:
    return Detection(
        kind=KIND_HOLE,
        pose_in_world=Pose(
            position_m=(x, y, TOP_SURFACE_Z_M), orientation_quat=(0.0, 0.0, 0.0, 1.0)
        ),
        confidence=confidence,
        attributes={"status": state, "diameter_m": 0.012},
    )


def _move_points(model: PartModel, x: float, y: float, yaw: float, noise=None) -> list[Detection]:
    """Moves the model to a known pose and produces a list of detections."""
    cosine, sinus = math.cos(yaw), math.sin(yaw)
    detections = []
    for order, hole in enumerate(model.holes):
        mx, my = hole.center_xy_in_part_m
        gx, gy = (noise[order] if noise else (0.0, 0.0))
        detections.append(
            _detection(x + cosine * mx - sinus * my + gx, y + sinus * mx + cosine * my + gy)
        )
    return detections


# --- basic solution ------------------------------------------------------


@pytest.mark.parametrize("yaw", [0.0, 0.3, -0.45])
def test_known_transform_recovered(vision_cfg: dict, yaw: float) -> None:
    """On noise free data the solution must be exact: a test of the mathematics itself."""
    model = _model()
    pose_fit = matcher.fit_pose(_move_points(model, 0.55, 0.02, yaw), model, vision_cfg)

    assert pose_fit.valid
    assert not pose_fit.ambiguous
    assert len(pose_fit.matches) == len(model.holes)
    assert pose_fit.residual_rms_m < 1e-9
    position = pose_fit.part_pose_in_world.position_m
    assert position[0] == pytest.approx(0.55, abs=1e-9)
    assert position[1] == pytest.approx(0.02, abs=1e-9)
    # z is not measured; it is derived by subtracting half the thickness from the hole mouth.
    assert position[2] == pytest.approx(TOP_SURFACE_Z_M - THICKNESS_M / 2.0, abs=1e-9)


def test_identities_assigned_correctly(vision_cfg: dict) -> None:
    """The real gain: which hole each blob is."""
    model = _model()
    detections = _move_points(model, 0.55, 0.0, 0.25)
    pose_fit = matcher.fit_pose(detections, model, vision_cfg)

    for matched in pose_fit.matches:
        expected = detections[[d.name for d in model.holes].index(matched.model.name)]
        assert matched.detection is expected, f"{matched.model.name} was bound to the wrong blob"


def test_residual_at_noise_level_under_noise(vision_cfg: dict) -> None:
    model = _model()
    noise = [(0.0002, -0.0001), (-0.0001, 0.0002), (0.0001, 0.0001),
               (-0.0002, 0.0), (0.0, -0.0002), (0.0001, -0.0001)]
    pose_fit = matcher.fit_pose(_move_points(model, 0.55, 0.0, 0.1, noise), model, vision_cfg)

    assert pose_fit.valid
    assert pose_fit.residual_rms_m < 0.0005, "the residual came out larger than the noise"


# --- robustness to outliers (the real test of the plan) ------------------


def test_false_blob_does_not_break_solution(vision_cfg: dict) -> None:
    """The light reflection scenario.

    This test is the reason the hypothesis score is now the inlier count and not the
    RMS: RMS listens to all points equally, and a single fake blob pulls the solution
    towards itself and spoils the angle. An outlier cannot contribute to a vote count.
    """
    model = _model()
    clean = _move_points(model, 0.55, 0.0, 0.2)
    dirty = list(clean) + [_detection(0.62, 0.09)]

    clean_fit = matcher.fit_pose(clean, model, vision_cfg)
    dirty_fit = matcher.fit_pose(dirty, model, vision_cfg)

    assert dirty_fit.valid
    assert len(dirty_fit.unmatched_detections) == 1
    assert len(dirty_fit.matches) == len(model.holes)
    # The solution must not be affected by the fake blob: same as the clean solution.
    clean_position = clean_fit.part_pose_in_world.position_m
    dirty_position = dirty_fit.part_pose_in_world.position_m
    assert dirty_position[0] == pytest.approx(clean_position[0], abs=1e-9)
    assert dirty_position[1] == pytest.approx(clean_position[1], abs=1e-9)


def test_missing_hole_reported(vision_cfg: dict) -> None:
    """A hole not drilled / blocked. In a chain without a model this is never noticed."""
    model = _model()
    detections = _move_points(model, 0.55, 0.0, 0.15)
    missing_name = model.holes[2].name
    del detections[2]

    pose_fit = matcher.fit_pose(detections, model, vision_cfg)

    assert pose_fit.valid, "the fit must not be rejected because one hole is missing"
    assert pose_fit.missing_model_holes == (missing_name,)
    assert len(pose_fit.matches) == len(model.holes) - 1


def test_missing_and_false_together(vision_cfg: dict) -> None:
    model = _model()
    detections = _move_points(model, 0.55, 0.0, -0.3)
    missing_name = model.holes[4].name
    del detections[4]
    detections.append(_detection(0.50, -0.06))

    pose_fit = matcher.fit_pose(detections, model, vision_cfg)

    assert pose_fit.valid
    assert pose_fit.missing_model_holes == (missing_name,)
    assert len(pose_fit.unmatched_detections) == 1
    assert pose_fit.part_pose_in_world.position_m[0] == pytest.approx(0.55, abs=1e-9)


# --- symmetry and orientation prior --------------------------------------


def test_orientation_prior_removes_180_degree_twin(vision_cfg: dict) -> None:
    """A regular 2x3 grid maps onto itself under a 180° turn.

    With a prior only one solution remains and identity is unique.
    """
    model = _model(yaw_range=(-0.5, 0.5))
    pose_fit = matcher.fit_pose(_move_points(model, 0.55, 0.0, 0.2), model, vision_cfg)

    assert pose_fit.valid
    assert not pose_fit.ambiguous, "no ambiguity should remain with a prior"


def test_without_prior_symmetry_ambiguity_reported(vision_cfg: dict) -> None:
    """Without a prior the matcher does not make one up; it reports the ambiguity.

    If the part is physically symmetric the camera sees it symmetric too; there is no
    solution from the image. The right behaviour is to report, not to guess.
    """
    model = _model(yaw_range=None)
    pose_fit = matcher.fit_pose(_move_points(model, 0.55, 0.0, 0.2), model, vision_cfg)

    assert pose_fit.ambiguous, "ambiguity must be caught on a symmetric part"


def test_pose_outside_prior_rejected(vision_cfg: dict) -> None:
    """If the part arrives outside the expected feed direction, the fit is invalid."""
    model = _model(yaw_range=(-0.5, 0.5))
    pose_fit = matcher.fit_pose(_move_points(model, 0.55, 0.0, 1.2), model, vision_cfg)

    assert not pose_fit.valid


# --- invalid paths -------------------------------------------------------


def test_different_pattern_is_wrong_part(vision_cfg: dict) -> None:
    """The fit residual is also a wrong product detector (it comes for free)."""
    model = _model()
    detections = [_detection(0.50 + 0.03 * order, 0.0) for order in range(6)]

    pose_fit = matcher.fit_pose(detections, model, vision_cfg)

    assert not pose_fit.valid
    assert pose_fit.reason in (
        matcher.REASON_TOO_FEW_INLIERS,
        matcher.REASON_RESIDUAL_TOO_LARGE,
        matcher.REASON_NO_HYPOTHESIS,
    )


def test_single_detection_does_not_crash(vision_cfg: dict) -> None:
    """Orientation cannot be solved from one point: not an error but an invalid result."""
    model = _model()
    pose_fit = matcher.fit_pose([_detection(0.55, 0.0)], model, vision_cfg)

    assert not pose_fit.valid
    assert pose_fit.reason == matcher.REASON_TOO_FEW_DETECTIONS
    assert pose_fit.part_pose_in_world is None


def test_empty_list_does_not_crash(vision_cfg: dict) -> None:
    model = _model()
    pose_fit = matcher.fit_pose([], model, vision_cfg)
    assert not pose_fit.valid


def test_plate_detection_ignored(vision_cfg: dict) -> None:
    """The matcher only looks at hole detections; a plate detection does not mix into the input."""
    model = _model()
    detections = _move_points(model, 0.55, 0.0, 0.1)
    plate = Detection(
        kind=KIND_PART,
        pose_in_world=Pose(
            position_m=(0.55, 0.0, TOP_SURFACE_Z_M), orientation_quat=(0.0, 0.0, 0.0, 1.0)
        ),
        confidence=1.0,
    )

    pose_fit = matcher.fit_pose([plate] + detections, model, vision_cfg)

    assert pose_fit.valid
    assert len(pose_fit.matches) == len(model.holes)
    assert not pose_fit.unmatched_detections


# --- cross check against the literature standard -------------------------


def test_solution_matches_opencv(vision_cfg: dict) -> None:
    """Does our own closed form mathematics give the same result as cv2.

    cv2.estimateAffinePartial2D is not used in production: it does not solve the
    matching itself (it wants pairs already matched in order) and leaves scale free; a
    1% scale error over a 144 mm half diagonal hides 1.44 mm of position error. But
    with the matching given by hand it must give the same answer; that is the
    independent check of our mathematics.
    """
    cv2 = pytest.importorskip("cv2")
    import numpy as np

    model = _model()
    detections = _move_points(model, 0.55, 0.02, 0.31)
    pose_fit = matcher.fit_pose(detections, model, vision_cfg)

    source = np.array([d.center_xy_in_part_m for d in model.holes], dtype=np.float64)
    target = np.array(
        [
            pose_fit.hole(d.name).detection.pose_in_world.position_m[:2]
            for d in model.holes
        ],
        dtype=np.float64,
    )
    matrix, _ = cv2.estimateAffinePartial2D(source, target, method=cv2.LMEDS)

    cv_yaw = math.atan2(matrix[1, 0], matrix[0, 0])
    our_yaw = math.atan2(
        2.0 * pose_fit.part_pose_in_world.orientation_quat[2]
        * pose_fit.part_pose_in_world.orientation_quat[3],
        1.0 - 2.0 * pose_fit.part_pose_in_world.orientation_quat[2] ** 2,
    )
    assert cv_yaw == pytest.approx(our_yaw, abs=1e-6)
    assert matrix[0, 2] == pytest.approx(pose_fit.part_pose_in_world.position_m[0], abs=1e-6)
    assert matrix[1, 2] == pytest.approx(pose_fit.part_pose_in_world.position_m[1], abs=1e-6)
