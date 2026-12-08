"""Metre ↔ pixel conversion of the plate drawing, without opening Qt.

The same pattern as the tests of `ui/form.py`: what is tested is not the drawing of
the window but its decision. This file runs even without PySide6 installed.
"""

from __future__ import annotations

from dataclasses import dataclass

import pytest

from ui import placement


@dataclass(frozen=True)
class _Hole:
    name: str
    center_xy_in_part_m: tuple[float, float]


_SIZE_M = (0.120, 0.080)


def _setup(width=400.0, height=300.0, margin=24.0):
    setup_state = placement.build_placement(width, height, _SIZE_M, margin)
    assert setup_state is not None
    return setup_state


def test_aspect_ratio_preserved() -> None:
    """Scaling the axes separately would fit the plate exactly into the widget but would
    stretch the hole pattern, and that shape is the only thing the operator reads from
    this drawing.
    """
    setup_state = _setup()
    assert setup_state.width_px / setup_state.height_px == pytest.approx(
        _SIZE_M[0] / _SIZE_M[1]
    )


def test_stays_within_margins() -> None:
    setup_state = _setup(width=400.0, height=300.0, margin=24.0)
    assert setup_state.left_px >= 24.0 - 1e-9
    assert setup_state.top_px >= 24.0 - 1e-9
    assert setup_state.left_px + setup_state.width_px <= 400.0 - 24.0 + 1e-9
    assert setup_state.top_px + setup_state.height_px <= 300.0 - 24.0 + 1e-9


def test_plate_is_centered() -> None:
    setup_state = _setup()
    assert setup_state.left_px == pytest.approx(400.0 - setup_state.left_px - setup_state.width_px)
    assert setup_state.top_px == pytest.approx(300.0 - setup_state.top_px - setup_state.height_px)


def test_center_lands_in_plate_middle() -> None:
    setup_state = _setup()
    assert placement.point_to_screen(setup_state, 0.0, 0.0) == pytest.approx((200.0, 150.0))


def test_plus_y_goes_up_on_screen() -> None:
    """Image coordinates grow downwards. Without the flip the drawing would be the mirror
    image of the real pattern, the operator would say "the holes are backwards" and
    think the cause was in the measurement.
    """
    setup_state = _setup()
    _, center_y = placement.point_to_screen(setup_state, 0.0, 0.0)
    _, up_y = placement.point_to_screen(setup_state, 0.0, 0.030)
    assert up_y < center_y


def test_plus_x_goes_right_on_screen() -> None:
    setup_state = _setup()
    center_x, _ = placement.point_to_screen(setup_state, 0.0, 0.0)
    right_x, _ = placement.point_to_screen(setup_state, 0.040, 0.0)
    assert right_x > center_x


def test_screen_and_part_transforms_are_inverses() -> None:
    """Drawing and click hit testing use the same scale; if they diverge it shows on
    screen as "the hole is not there" and the cause is not obvious.
    """
    setup_state = _setup()
    for point_m in ((0.0, 0.0), (0.035, -0.020), (-0.050, 0.030)):
        restored = placement.point_to_part(
            setup_state, *placement.point_to_screen(setup_state, *point_m)
        )
        assert restored == pytest.approx(point_m)


def test_invalid_size_gives_no_placement() -> None:
    """The declaration is not entered yet or is invalid: there is nothing to draw."""
    assert placement.build_placement(400.0, 300.0, (0.0, 0.080), 24.0) is None
    assert placement.build_placement(400.0, 300.0, (0.120, -0.5), 24.0) is None


def test_widget_smaller_than_margin_does_not_crash() -> None:
    """While the window is being shrunk it can for a moment be narrower than the margin."""
    assert placement.build_placement(20.0, 300.0, _SIZE_M, 24.0) is None
    assert placement.build_placement(400.0, 10.0, _SIZE_M, 24.0) is None


# --- click hit testing ---------------------------------------------------

_HOLES = (
    _Hole("hole_0", (-0.035, -0.020)),
    _Hole("hole_1", (0.000, -0.020)),
    _Hole("hole_2", (0.035, 0.020)),
)


def test_click_on_hole_selects_it() -> None:
    setup_state = _setup()
    for hole in _HOLES:
        x_px, y_px = placement.point_to_screen(setup_state, *hole.center_xy_in_part_m)
        assert placement.nearest_hole(setup_state, _HOLES, x_px, y_px, 20.0) == hole.name


def test_click_outside_radius_selects_nothing() -> None:
    """Without a limit, clicking an empty corner of the plate would select a hole metres
    away, and the operator could not see which hole's type they changed.
    """
    setup_state = _setup()
    corner_x, corner_y = placement.point_to_screen(setup_state, 0.055, 0.035)
    assert placement.nearest_hole(setup_state, _HOLES, corner_x, corner_y, 5.0) is None


def test_click_between_two_holes_selects_nearest() -> None:
    setup_state = _setup()
    # Between hole_0 and hole_1; a point slightly closer to hole_1.
    x_px, y_px = placement.point_to_screen(setup_state, -0.010, -0.020)
    assert placement.nearest_hole(setup_state, _HOLES, x_px, y_px, 200.0) == "hole_1"


def test_click_on_empty_drawing_does_not_crash() -> None:
    assert placement.nearest_hole(_setup(), (), 100.0, 100.0, 20.0) is None
