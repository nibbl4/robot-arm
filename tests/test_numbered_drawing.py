"""Numbered marks in the frame (`Mark.number`, `vision/drawing.py: _draw_number`).

Why they exist: the quality inspection screen drew a written label on every hole,
and since the labels of neighbouring holes (~80 px) were long compared with the
hole pitch (~96 px), they overlapped (seen in a real screenshot). A numbered badge
is small (20 px) and draws no label text; the name is read in the hole table.

Without `number` the old behaviour continues unchanged (the teaching and cycle
screens work with written labels and must not be affected by this change).
"""

from __future__ import annotations

import numpy as np
import pytest

from common import settings
from driver.base import Pose
from driver.camera import Intrinsics
from vision import drawing


@pytest.fixture(scope="module")
def drawing_cfg() -> dict:
    return settings.get(settings.load("cell.yaml"), "operator")


@pytest.fixture(scope="module")
def intrinsics() -> Intrinsics:
    return Intrinsics(
        fx=600.0, fy=600.0, cx=320.0, cy=240.0,
        width=640, height=480, distortion=(0.0, 0.0, 0.0, 0.0, 0.0),
    )


def _camera() -> Pose:
    return Pose.from_rpy([0.55, 0.0, 0.9], [3.14159265, 0.0, 0.0])


def _frame_view() -> np.ndarray:
    return np.zeros((480, 640, 3), dtype=np.uint8)


def _draw(intrinsics, cfg, marks) -> np.ndarray:
    return drawing.draw_marks(_frame_view(), intrinsics, _camera(), marks, cfg)


def _painted_box(drawn: np.ndarray):
    """Bounding box (x0, y0, x1, y1) of the painted pixels."""
    ys, xs = np.nonzero(drawn.any(axis=2))
    return int(xs.min()), int(ys.min()), int(xs.max()), int(ys.max())


def test_numbered_mark_has_no_label_and_stays_small(intrinsics, drawing_cfg) -> None:
    position = (0.55, 0.0, 0.3)
    written_text = _draw(
        intrinsics,
        drawing_cfg,
        [drawing.Mark(position, "screw_1_1 shifted", drawing.CLASS_QUALITY_DEFECT)],
    )
    numbered = _draw(
        intrinsics,
        drawing_cfg,
        [drawing.Mark(position, "screw_1_1 shifted", drawing.CLASS_QUALITY_DEFECT, number=2)],
    )

    ya, cb, cc, yd = _painted_box(written_text)
    na, pb, pc, nd = _painted_box(numbered)
    assert (pc - na) < (cc - ya), "the numbered mark is wider than the text label"
    # Ring + badge: ~ ring diameter + badge offset + badge diameter, far below 80 px.
    assert (pc - na) <= 60 and (nd - pb) <= 60, (pc - na, nd - pb)


def test_without_number_old_text_label_remains(intrinsics, drawing_cfg) -> None:
    position = (0.55, 0.0, 0.3)
    previous = _draw(
        intrinsics, drawing_cfg, [drawing.Mark(position, "screw_0", drawing.CLASS_TARGET)]
    )
    same = _draw(
        intrinsics, drawing_cfg,
        [drawing.Mark(position, "screw_0", drawing.CLASS_TARGET, number=None)],
    )
    assert np.array_equal(previous, same)


def test_badge_diameter_smaller_than_hole_spacing(intrinsics, drawing_cfg) -> None:
    """A check of the setting, not a drawing test: the badge diameter must stay smaller
    than the distance between neighbouring holes so that two badges cannot overlap. The
    pitch (~96 px) is measured from a real screenshot; the width of a written label
    (~80 px) is close to it, which is why they overlapped. If someone enlarges the
    radius in settings, this test stops them at that point.
    """
    r = int(settings.get(drawing_cfg, "mark.number_radius_px"))
    measured_hole_spacing_px = 96
    assert 2 * r < measured_hole_spacing_px / 2, "the badge exceeds half the hole spacing"


@pytest.mark.parametrize(
    "category, expected_digit_color",
    [
        (drawing.CLASS_QUALITY_UNCERTAIN, "number_dark"),   # yellow: a white digit is unreadable
        (drawing.CLASS_QUALITY_DEFECT, "number_light"),       # red
        (drawing.CLASS_QUALITY_OK, "number_dark"),       # light green
    ],
)
def test_digit_color_follows_background_brightness(
    intrinsics, drawing_cfg, category, expected_digit_color
) -> None:
    color = settings.get(drawing_cfg, f"colors.{category}")
    brightness = 0.114 * color[0] + 0.587 * color[1] + 0.299 * color[2]
    setting_name = "number_dark" if brightness > 150 else "number_light"
    assert setting_name == expected_digit_color, (category, color, brightness)

    drawn = _draw(
        intrinsics, drawing_cfg, [drawing.Mark((0.55, 0.0, 0.3), "v", category, number=7)]
    )
    digit_bgr = tuple(int(v) for v in settings.get(drawing_cfg, f"colors.{setting_name}"))
    assert (drawn == np.array(digit_bgr, dtype=np.uint8)).all(axis=2).any(), (
        "the digit was not drawn in the expected colour"
    )
