"""Degradation functions and the breakdown criterion: no render, under a second.

The actual sweep is the job of `app/measure_robustness.py` and takes minutes. What
is tested here is whether the measurement measures correctly: is the degradation
really applied, does it spoil its input, what does the breakdown criterion say in
which case.

If the measuring tool itself is wrong, the table it produces is wrong, and that
table goes into §3 and becomes the basis of decisions in phase 15.
"""

from __future__ import annotations

import ast
import pathlib

import numpy as np
import pytest

from app.measure_robustness import LevelResult, is_breakdown
from common import settings
from vision import degradation

_ROOT = pathlib.Path(__file__).resolve().parent.parent


@pytest.fixture(scope="module")
def vision_cfg() -> dict:
    return settings.load("vision.yaml")


def _frame_view(value: int = 128, size=(40, 60)) -> np.ndarray:
    return np.full((*size, 3), value, dtype=np.uint8)


# --- are the degradations really applied ---------------------------------


def test_gradient_darkens_one_end_only() -> None:
    distorted = degradation.brightness_gradient(_frame_view(), 0.5)
    assert int(distorted[0, 0, 0]) == 128, "the left edge must not change"
    assert int(distorted[0, -1, 0]) == pytest.approx(64, abs=1)


def test_gamma_works_both_directions() -> None:
    """>1 darkens, <1 brightens, 1.0 does nothing."""
    basis = _frame_view()
    assert np.array_equal(degradation.gamma(basis, 1.0), basis)
    assert degradation.gamma(basis, 2.0).mean() < basis.mean()
    assert degradation.gamma(basis, 0.5).mean() > basis.mean()


def test_zero_gamma_rejected() -> None:
    with pytest.raises(ValueError):
        degradation.gamma(_frame_view(), 0.0)


def test_glare_brightens_center_most() -> None:
    distorted = degradation.glare(_frame_view(100), 100.0)
    height, width = distorted.shape[:2]
    assert int(distorted[height // 2, width // 2, 0]) > int(distorted[0, 0, 0])


def test_noise_same_seed_same_result() -> None:
    """Repeatability is required: a random seed would move the breaking point from run to
    run and the number could not be compared.
    """
    first = degradation.gaussian_noise(_frame_view(), 20.0)
    second = degradation.gaussian_noise(_frame_view(), 20.0)
    assert np.array_equal(first, second)
    assert first.std() > _frame_view().std()


def test_occlusion_darkens_frame() -> None:
    distorted = degradation.occlusion(_frame_view(), 0.5)
    assert int(distorted.min()) == 0
    edge = round(min(_frame_view().shape[:2]) * 0.5)
    assert int((distorted[:, :, 0] == 0).sum()) == edge * edge


def test_zero_severity_no_occlusion() -> None:
    assert np.array_equal(degradation.occlusion(_frame_view(), 0.0), _frame_view())


@pytest.mark.parametrize("name", degradation.IMAGE_DEGRADATIONS)
def test_degradation_does_not_modify_input(name: str) -> None:
    """If it modified in place, degradations would accumulate and the sweep would lose its meaning.

    The same frame is degraded at one severity and reused at the next; if the input is
    polluted, "broke at 0.4" would really be "broke at 0.2+0.4 together".
    """
    basis = _frame_view()
    duplicate = basis.copy()
    severity = 1.5 if "gamma" in name else 0.5
    degradation.apply(basis, name, severity)
    assert np.array_equal(basis, duplicate)


def test_framing_shift_is_not_an_image_degradation() -> None:
    """Framing shift is not applied to pixels; the part is moved in the world.

    Translating the image would mean making up content that does not exist for the
    emptied area.
    """
    assert degradation.FRAMING_SHIFT not in degradation.IMAGE_DEGRADATIONS
    with pytest.raises(ValueError):
        degradation.apply(_frame_view(), degradation.FRAMING_SHIFT, 0.05)


# --- breakdown criterion --------------------------------------------------


def _level(**fields) -> LevelResult:
    level = LevelResult(severity=fields.pop("severity", 1.0))
    level.true_holes = fields.pop("true_holes", 6)
    level.missed = fields.pop("missed", 0)
    level.false_detections = fields.pop("false_detections", 0)
    level.errors_mm = fields.pop("errors_mm", [0.05])
    assert not fields
    return level


def test_clean_level_is_not_breakdown() -> None:
    assert is_breakdown(_level(), 0, 0, 1.0, 1.5) == ""


def test_missed_hole_is_breakdown() -> None:
    """A missed hole never shows in the error figure: the arm never goes to it and the
    remaining detections come out spotless.
    """
    assert "missed" in is_breakdown(_level(missed=1), 0, 0, 1.0, 1.5)


def test_loss_under_invisibility_is_not_breakdown() -> None:
    """An occluded hole really is not visible; the detector did not break for not finding it.

    The question for those two degradations is different: are the holes still visible
    still read correctly, and are non existent holes made up.
    """
    level = _level(missed=3)
    assert is_breakdown(level, 0, 0, 1.0, 1.5, invisibility_expected=True) == ""
    with_false = _level(missed=3, false_detections=1)
    assert "false_detections" in is_breakdown(
        with_false, 0, 0, 1.0, 1.5, invisibility_expected=True
    )


def test_error_over_target_is_breakdown() -> None:
    level = _level(errors_mm=[0.1, 2.0])
    assert "mean_error" in is_breakdown(level, 0, 0, 1.0, 1.5)
    # The mean is below the threshold (0.85 < 1.0) but the worst is above (1.6 > 1.5):
    # unless the two criteria are looked at separately such a breakdown is overlooked.
    level = _level(errors_mm=[0.1, 1.6])
    assert level.mean_error_mm < 1.0, "the test setup is broken"
    assert "worst_error" in is_breakdown(level, 0, 0, 1.0, 1.5)


# --- do settings and code say the same thing ------------------------------


def test_every_configured_degradation_can_be_applied(vision_cfg: dict) -> None:
    """Every name in the sweep list is either an image degradation or the framing shift.

    A typo would bring the tool down only while running, and the sweep takes minutes.
    """
    known = set(degradation.IMAGE_DEGRADATIONS) | {degradation.FRAMING_SHIFT}
    names = set(settings.get(vision_cfg, "robustness.degradations"))
    assert names == known, f"settings and code differ: {names ^ known}"

    for name in names:
        severities = settings.get(vision_cfg, f"robustness.degradations.{name}")
        assert len(severities) >= 2, f"{name}: a sweep needs at least two levels"

    expected = set(settings.get(vision_cfg, "robustness.invisibility_expected"))
    assert expected <= names, "the invisibility list contains an undefined degradation"


def test_degradation_not_run_in_production_path() -> None:
    """Only the measuring tool may import `vision/degradation.py`.

    The module docstring says it does not run on the production path; unless a test
    binds that claim, one day someone puts it into the detector and synthetic
    degradation is silently applied to a production frame.
    """
    allowed = {"app/measure_robustness.py", "tests/test_robustness.py"}
    leaks = []
    for folder in ("app", "ui", "common", "driver", "kinematics", "sim",
                   "vision", "skill", "tests"):
        for source in sorted((_ROOT / folder).rglob("*.py")):
            relative = source.relative_to(_ROOT).as_posix()
            if relative in allowed:
                continue
            tree = ast.parse(source.read_text(encoding="utf-8"))
            for node in ast.walk(tree):
                if isinstance(node, ast.ImportFrom) and node.module and (
                    "degradation" in node.module
                ):
                    leaks.append(relative)
                elif isinstance(node, ast.Import) and any(
                    "degradation" in name.name for name in node.names
                ):
                    leaks.append(relative)
    assert not leaks, f"degradation leaked into production code: {sorted(set(leaks))}"


# --- phase 20: real camera flaws (blur, JPEG, lens distortion) ------------


def test_blur_zero_severity_keeps_frame() -> None:
    # A flat coloured frame is unaffected by blur; a textured one is needed.
    basis = np.random.default_rng(2).integers(0, 255, size=(48, 48, 3), dtype=np.uint8)
    assert np.array_equal(degradation.blur(basis, 0.0), basis)
    assert not np.array_equal(degradation.blur(basis, 2.0), basis)


def test_jpeg_zero_severity_unchanged_and_loss_grows() -> None:
    basis = np.random.default_rng(1).integers(0, 255, size=(64, 64, 3), dtype=np.uint8)
    assert np.array_equal(degradation.jpeg_compression(basis, 0.0), basis)
    light_imports = np.abs(degradation.jpeg_compression(basis, 20.0).astype(int) - basis).mean()
    heavy = np.abs(degradation.jpeg_compression(basis, 90.0).astype(int) - basis).mean()
    assert 0.0 < light_imports < heavy


def test_lens_distortion_reversible_with_same_k1() -> None:
    """A point in the distorted image must land exactly where OpenCV's forward model
    computes it: the degradation and the detector's projection model use the same
    mathematics.
    """
    import cv2

    from driver.camera import Intrinsics

    intrinsics = Intrinsics(fx=300.0, fy=300.0, cx=160.0, cy=120.0,
                        width=320, height=240, distortion=(0.0,) * 5)
    ideal = np.zeros((240, 320, 3), dtype=np.uint8)
    ideal[40:44, 280:284] = 255  # a small bright dot near the top right corner
    severity = 0.2
    distorted = degradation.lens_distortion(ideal, severity, intrinsics)

    # Expected place: the ideal point distorted by OpenCV's forward model.
    point = np.array([[[282.0, 42.0]]], dtype=np.float64)
    normal = cv2.undistortPoints(point, intrinsics.matrix(), None)
    x, y = normal[0, 0]
    r2 = x * x + y * y
    k1 = -severity
    expected_u = intrinsics.fx * x * (1 + k1 * r2) + intrinsics.cx
    expected_v = intrinsics.fy * y * (1 + k1 * r2) + intrinsics.cy
    ys, xs = np.nonzero(distorted[..., 0] > 128)
    assert abs(xs.mean() - expected_u) < 1.0
    assert abs(ys.mean() - expected_v) < 1.0


def test_lens_distortion_zero_severity_keeps_frame() -> None:
    basis = _frame_view()
    assert np.array_equal(degradation.lens_distortion(basis, 0.0), basis)
