"""Metre ↔ pixel conversion of the plate drawing. There is no Qt here and there must
not be.

The geometric half of the same split as `ui/form.py`: what is tested is not how the
window draws but what it decides: which scale was chosen, which hole a click falls
on, whether +y goes up. Its tests run without opening a window.

Why a separate module: a third consumer arrived. Since 2026-09-09 this conversion
was embedded in the plate drawing's `paintEvent` and had one consumer; extracting
it then would have been speculative generalisation. Phase 18 PR 5 added two more:
the symmetry shadow is drawn at the same scale, and the click hit test inverts the
same scale. Three copies would mean two of them diverging silently: a scale drift
would show on screen as "the hole is not there", with no telling whether the cause
was in drawing or clicking.

Units: input in metres (the core's unit), output in pixels (the screen's). The
conversion is in one place; the twin of the mm/degree rule of `ui/form.py`.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Sequence


@dataclass(frozen=True)
class Placement:
    """Position and scale of the plate on the widget.

    left_px / top_px: top left corner of the plate rectangle.
    scale_px_m: how many pixels one metre is.
    """

    left_px: float
    top_px: float
    width_px: float
    height_px: float
    scale_px_per_m: float


def build_placement(
    widget_width_px: float,
    widget_height_px: float,
    size_m: Sequence[float],
    margin_px: float,
) -> Optional[Placement]:
    """Fits the plate into the widget keeping its aspect ratio, and centres it.

    Returns None if the size is zero or negative: the declaration is not entered yet or
    is invalid and there is nothing to draw. This was a silent `return` inside
    `paintEvent`; separate, it can be tested.

    The smaller of the two axis scales is chosen. Scaling them separately would fill
    the widget exactly but stretch the hole pattern, and the shape of the pattern is
    the one thing the operator reads from this drawing.
    """
    width_m = float(size_m[0])
    height_m = float(size_m[1])
    if width_m <= 0.0 or height_m <= 0.0:
        return None

    usable_w = widget_width_px - 2.0 * margin_px
    usable_h = widget_height_px - 2.0 * margin_px
    if usable_w <= 0.0 or usable_h <= 0.0:
        return None

    scale = min(usable_w / width_m, usable_h / height_m)
    width_px = width_m * scale
    height_px = height_m * scale
    return Placement(
        left_px=(widget_width_px - width_px) / 2.0,
        top_px=(widget_height_px - height_px) / 2.0,
        width_px=width_px,
        height_px=height_px,
        scale_px_per_m=scale,
    )


def point_to_screen(
    layout_math: Placement, x_m: float, y_m: float
) -> tuple[float, float]:
    """Converts a point in the part frame to pixels.

    The centre of the part frame is the middle of the plate. The sign is flipped so
    that +y is up on screen: image coordinates grow downwards, and without the flip the
    drawing would be a mirror image of the real pattern; on an asymmetric part the
    operator would say "the holes are reversed" and think the measurement was wrong.
    """
    return (
        layout_math.left_px + layout_math.width_px / 2.0 + x_m * layout_math.scale_px_per_m,
        layout_math.top_px + layout_math.height_px / 2.0 - y_m * layout_math.scale_px_per_m,
    )


def point_to_part(
    layout_math: Placement, x_px: float, y_px: float
) -> tuple[float, float]:
    """The inverse of `point_to_screen`: the part coordinate a click falls on."""
    return (
        (x_px - layout_math.left_px - layout_math.width_px / 2.0) / layout_math.scale_px_per_m,
        (layout_math.top_px + layout_math.height_px / 2.0 - y_px) / layout_math.scale_px_per_m,
    )


def nearest_hole(
    layout_math: Placement,
    holes: Sequence,
    x_px: float,
    y_px: float,
    hit_radius_px: float,
) -> Optional[str]:
    """Name of the hole nearest to the click, or None if outside the radius.

    The radius limit is required: without it, clicking an empty corner of the plate
    would select a hole far away and the operator could not see which hole's kind they
    changed.

    On a tie the first hole in the list wins; determinism is a requirement of the test,
    and if two holes are exactly on top of each other the measurement is broken anyway.
    """
    best_name: Optional[str] = None
    best_distance = math.inf

    for hole in holes:
        hole_x_px, hole_y_px = point_to_screen(
            layout_math, hole.center_xy_in_part_m[0], hole.center_xy_in_part_m[1]
        )
        dist_value = math.hypot(hole_x_px - x_px, hole_y_px - y_px)
        # Strictly smaller: on a tie the first hole in the list wins.
        if dist_value < best_distance:
            best_name = hole.name
            best_distance = dist_value

    return best_name if best_distance <= hit_radius_px else None
