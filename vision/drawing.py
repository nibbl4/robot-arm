"""Drawing detections on the frame, for the operator's question "what does the system see".

The module is pure: it takes an array and returns a new, drawn array. It does not
call `cv2.imshow`, open a window or wait for a key. So it can be tested without
the simulator, and the same drawing is used for the live window and for saving
to PNG.

It lives under `vision/` because its inputs are the data types of this layer:
frame, `Intrinsics`, camera pose and world coordinates. World to pixel conversion
is done with `projection.project_to_pixel`, whose docstring already foresees this
use.

Layer direction: this does not know the skill layer. Things to draw arrive as
plain `Mark` objects, and panel rows as (label, value) pairs. The application
layer does the translation. A dependency the other way (vision → skills) would
break the layer scheme (PROJECT.md §4).
"""

from __future__ import annotations

import logging
from dataclasses import dataclass
from typing import Any, Optional, Sequence

import cv2
import numpy as np

from common import settings
from driver.base import Pose
from driver.camera import Intrinsics
from vision import projection

_logger = logging.getLogger(__name__)

# Mark classes. Their colours come from the settings file; only names are here.
CLASS_TARGET = "target"
CLASS_SKIPPED = "skipped"
CLASS_MISSING = "missing"
CLASS_UNMATCHED = "unmatched"
# Quality inspection classes (phase 20). Three colours are three answers: good,
# defective, not sure. "None" (hole not drilled) is drawn as a cross: we looked
# there and saw no hole.
CLASS_QUALITY_OK = "quality_ok"
CLASS_QUALITY_DEFECT = "quality_defect"
CLASS_QUALITY_UNCERTAIN = "quality_uncertain"
CLASS_QUALITY_NONE = "quality_none"
# Preview classes (phase 18 PR 4): the operator looks at what the camera sees
# before measuring. The classes of the cycle screen are meaningless there: there
# is no model, target or skip reason yet.
CLASS_PLATE = "plate"
CLASS_CANDIDATE = "candidate"


@dataclass(frozen=True)
class Mark:
    """A single mark to draw on the frame.

    position_in_world: 3D point in the world frame. Converted to pixels here; the
        caller does no pixel arithmetic (PROJECT.md §4: the upper layer never sees the
        image and works with coordinates).
    label: identity of the hole; for skipped ones it includes the reason.
    category: decides which colour it is drawn in.
    number: if given, the mark is drawn with a small numbered badge beside the hole
        instead of a written label (quality inspection screen). The reason is
        measured: labels of neighbouring holes (~80 px) were longer than the hole
        spacing (~96 px), and even drawn in order they overlapped. A badge is 20 px;
        the number points to the same row of the on screen hole table, so the name
        is read in the table and only the mark and number stay in the picture.
        `None` (default) is the old behaviour, and other screens are unaffected.
    """

    position_in_world: tuple[float, float, float]
    label: str
    category: str
    number: Optional[int] = None


@dataclass(frozen=True)
class Polygon:
    """A closed polygon to draw on the frame, such as the plate outline.

    A `Mark` is a single point and says where something is; a polygon says what shape
    it lies in. For the plate the distinction matters: since the four corners are
    projected to the world separately, the drawn quadrilateral carries perspective,
    so the operator can see that the plate lies askew or that a corner leaves the
    frame. A perfect rectangle rebuilt from centre and angle would lose that.
    """

    points_in_world: tuple[tuple[float, float, float], ...]
    label: str
    category: str


def draw_marks(
    frame_color: np.ndarray,
    intrinsics_of: Intrinsics,
    camera_pose_in_world: Pose,
    marks: Sequence[Mark],
    drawing_cfg: dict[str, Any],
    polygons: Sequence[Polygon] = (),
) -> np.ndarray:
    """Draws the marks on a copy of the frame.

    The source frame is not changed, so that the same frame can be used both for
    drawing and measuring. Drawing in place would make a detector that processes the
    frame later detect its own lines.

    A point falling behind the camera cannot be drawn, and that is not an error:
    while the arm moves a hole can leave the frame. That mark is skipped and the
    screen keeps drawing.
    """
    canvas = frame_color.copy()
    radius = int(settings.get(drawing_cfg, "mark.radius_px"))
    thickness_px = int(settings.get(drawing_cfg, "mark.thickness"))
    shift = settings.get(drawing_cfg, "mark.label_offset_px")
    # Placed label boxes; a new one that overlaps is shifted down.
    placed: list[tuple[int, int, int, int]] = []

    # Polygons are drawn first: the plate outline is a frame and the marks sit inside
    # it. Drawn later, the outline would cross the hole circles.
    for polygon in polygons:
        _draw_polygon(
            canvas, intrinsics_of, camera_pose_in_world, polygon,
            _color(drawing_cfg, polygon.category), thickness_px, drawing_cfg, placed, shift,
        )

    for mark in marks:
        try:
            pixel = projection.project_to_pixel(
                intrinsics_of, camera_pose_in_world, mark.position_in_world
            )
        except projection.ProjectionError:
            _logger.debug("mark outside the frame: %s", mark.label)
            continue

        center = (int(round(pixel[0])), int(round(pixel[1])))
        color = _color(drawing_cfg, mark.category)

        if mark.category in (CLASS_MISSING, CLASS_QUALITY_NONE):
            # In the model, not in the image: a filled circle would mislead; it has to
            # show that we looked there and saw nothing.
            _draw_cross(canvas, center, radius, color, thickness_px)
        else:
            cv2.circle(canvas, center, radius, color, thickness_px, lineType=cv2.LINE_AA)

        if mark.number is not None:
            _draw_number(canvas, center, mark.number, color, radius, drawing_cfg)
            continue
        _draw_label(
            canvas,
            mark.label,
            (center[0] + int(shift[0]), center[1] + int(shift[1])),
            color,
            drawing_cfg,
            placed,
        )

    return canvas


def _draw_number(
    canvas: np.ndarray,
    center: tuple[int, int],
    number: int,
    color: tuple[int, int, int],
    ring_radius: int,
    drawing_cfg: dict[str, Any],
) -> None:
    """A small filled, numbered badge in the colour of the mark, at the top right of the ring.

    The text colour of the badge is chosen from the background: white digits cannot
    be read on a light background such as yellow (yellow/white ~1.6:1), dark digits
    can. The decision comes from the background brightness (BT.601), not the colour
    name; if the colour in settings changes, the digit adapts by itself.
    """
    r = int(settings.get(drawing_cfg, "mark.number_radius_px"))
    shift = settings.get(drawing_cfg, "mark.number_offset_px")
    scale = float(settings.get(drawing_cfg, "mark.number_font_scale"))
    thickness_px = int(settings.get(drawing_cfg, "mark.number_font_thickness"))
    centered = (center[0] + int(shift[0]), center[1] + int(shift[1]))

    cv2.circle(canvas, centered, r, color, -1, lineType=cv2.LINE_AA)
    cv2.circle(canvas, centered, r, _color(drawing_cfg, "number_border"), 1, lineType=cv2.LINE_AA)

    brightness = 0.114 * color[0] + 0.587 * color[1] + 0.299 * color[2]
    text_color = _color(drawing_cfg, "number_dark" if brightness > 150 else "number_light")
    text = str(int(number))
    (width, height), base = cv2.getTextSize(
        text, cv2.FONT_HERSHEY_SIMPLEX, scale, thickness_px
    )
    cv2.putText(
        canvas, text,
        (centered[0] - width // 2, centered[1] + height // 2),
        cv2.FONT_HERSHEY_SIMPLEX, scale, text_color, thickness_px, cv2.LINE_AA,
    )


def _draw_label(
    canvas: np.ndarray,
    text: str,
    start: tuple[int, int],
    color: tuple[int, int, int],
    drawing_cfg: dict[str, Any],
    placed: list[tuple[int, int, int, int]],
) -> None:
    """Writes a label legibly: on a contrast strip, without overlapping.

    Both problems were measured in a real run. Hole spacing is 70 mm, ~90 pixels on
    screen; a label is ~80 pixels, so the labels of two neighbouring holes almost
    fully overlapped and neither could be read. Writing text directly on the image
    was a separate problem: the plate is light grey, the holes dark, and on their
    border no colour reads.

    The solution: a dark strip behind the text, and shifting a new label that
    overlaps placed ones down line by line. A label that cannot be read on the
    operator screen is no label.
    """
    scale = float(settings.get(drawing_cfg, "text.scale"))
    thickness_px = int(settings.get(drawing_cfg, "text.thickness"))
    line_h = int(settings.get(drawing_cfg, "text.line_height_px"))
    padding = int(settings.get(drawing_cfg, "mark.label_padding_px"))

    (width, height), base = cv2.getTextSize(
        text, cv2.FONT_HERSHEY_SIMPLEX, scale, thickness_px
    )
    x, y = start

    # Shift an overlapping label down. Limited tries: if all overlap, the last one is
    # drawn where it is; overlapping is better than not drawing the label, since the
    # operator at least sees that there is something.
    for _ in range(len(placed) + 1):
        box = (x - padding, y - height - padding, x + width + padding, y + base + padding)
        if not any(_overlaps(box, other) for other in placed):
            break
        y += line_h

    box = (x - padding, y - height - padding, x + width + padding, y + base + padding)
    placed.append(box)

    _write_with_strip(canvas, text, (x, y), box, color, drawing_cfg, scale, thickness_px)


def _write_with_strip(
    canvas: np.ndarray,
    text: str,
    start: tuple[int, int],
    box: tuple[int, int, int, int],
    color: tuple[int, int, int],
    drawing_cfg: dict[str, Any],
    scale: float,
    thickness_px: int,
) -> None:
    """Writes text on a dark strip; the strip does not leave the frame."""
    y_size, x_size = canvas.shape[:2]
    x1, y1 = max(0, box[0]), max(0, box[1])
    x2, y2 = min(x_size, box[2]), min(y_size, box[3])
    if x2 <= x1 or y2 <= y1:
        return

    opacity = float(settings.get(drawing_cfg, "mark.label_strip_opacity"))
    strip_area = np.full_like(
        canvas[y1:y2, x1:x2],
        np.array(_color(drawing_cfg, "background"), dtype=np.uint8),
    )
    canvas[y1:y2, x1:x2] = cv2.addWeighted(
        canvas[y1:y2, x1:x2], 1.0 - opacity, strip_area, opacity, 0.0
    )
    cv2.putText(
        canvas, text, start, cv2.FONT_HERSHEY_SIMPLEX,
        scale, color, thickness_px, lineType=cv2.LINE_AA,
    )


def _overlaps(a: tuple[int, int, int, int], b: tuple[int, int, int, int]) -> bool:
    return not (a[2] <= b[0] or b[2] <= a[0] or a[3] <= b[1] or b[3] <= a[1])


def needed_height(
    lines: Sequence[tuple[str, str]], drawing_cfg: dict[str, Any], title_text: str = ""
) -> int:
    """Panel height at which all rows fit.

    It counts the same layout as draw_panel(); if the two diverge the panel either
    grows for nothing or hides rows. The caller puts this into max() together with
    the image height (app/panel.py).
    """
    clearance = int(settings.get(drawing_cfg, "text.margin_px"))
    line_h = int(settings.get(drawing_cfg, "text.line_height_px"))
    y = clearance + line_h
    if title_text:
        y += int(line_h * 1.6)
    for label, value in lines:
        y += line_h // 2 if (not label and not value) else line_h
    return y + clearance


def draw_panel(
    height_px: int,
    lines: Sequence[tuple[str, str]],
    drawing_cfg: dict[str, Any],
    title_text: str = "",
) -> np.ndarray:
    """Draws the number panel as a separate canvas.

    Rows are (label, value) pairs; the application layer knows what each number
    means. A row with an empty value is used as a separator.

    A row with an empty value whose label starts with "!" counts as a
    warning and is drawn in the warning colour, so that the operator's eye goes there
    first.
    """
    width_px = int(settings.get(drawing_cfg, "panel_width_px"))
    clearance = int(settings.get(drawing_cfg, "text.margin_px"))
    line_h = int(settings.get(drawing_cfg, "text.line_height_px"))
    scale = float(settings.get(drawing_cfg, "text.scale"))
    thickness_px = int(settings.get(drawing_cfg, "text.thickness"))

    canvas = np.full(
        (height_px, width_px, 3),
        np.array(_color(drawing_cfg, "background"), dtype=np.uint8),
        dtype=np.uint8,
    )

    y = clearance + line_h
    if title_text:
        cv2.putText(
            canvas, title_text, (clearance, y), cv2.FONT_HERSHEY_SIMPLEX,
            scale * 1.15, _color(drawing_cfg, "title"), thickness_px + 1, lineType=cv2.LINE_AA,
        )
        y += int(line_h * 1.6)

    for order, (label, value) in enumerate(lines):
        if y > height_px - clearance:
            # The panel is full. Remaining rows used to drop silently, and that
            # meant warnings were the first thing hidden: warnings are at the end
            # of the list (app/screen.py panel_rows). The row the operator most
            # needs to see was the first one not shown. The caller can grow the
            # panel with needed_height(); if it cannot, the loss itself is written.
            cv2.putText(
                canvas, f"+{len(lines) - order} rows hidden",
                (clearance, height_px - clearance), cv2.FONT_HERSHEY_SIMPLEX,
                scale, _color(drawing_cfg, "warning"), thickness_px, lineType=cv2.LINE_AA,
            )
            break
        if not label and not value:
            y += line_h // 2
            continue

        warning = label.startswith("!")
        color = _color(drawing_cfg, "warning" if warning else "text")
        cv2.putText(
            canvas, label.lstrip("!"), (clearance, y), cv2.FONT_HERSHEY_SIMPLEX,
            scale, color, thickness_px, lineType=cv2.LINE_AA,
        )
        if value:
            (text_width, _), _ = cv2.getTextSize(
                value, cv2.FONT_HERSHEY_SIMPLEX, scale, thickness_px
            )
            cv2.putText(
                canvas, value, (width_px - clearance - text_width, y),
                cv2.FONT_HERSHEY_SIMPLEX, scale, color, thickness_px, lineType=cv2.LINE_AA,
            )
        y += line_h

    return canvas


def side_by_side(left_side: np.ndarray, right_side: np.ndarray) -> np.ndarray:
    """Joins two canvases; if heights differ the shorter one is padded below."""
    height = max(left_side.shape[0], right_side.shape[0])
    return np.hstack([_resize_to_height(left_side, height), _resize_to_height(right_side, height)])


def _resize_to_height(canvas: np.ndarray, height: int) -> np.ndarray:
    if canvas.shape[0] == height:
        return canvas
    padding = np.zeros((height - canvas.shape[0], canvas.shape[1], 3), dtype=canvas.dtype)
    return np.vstack([canvas, padding])


def _draw_polygon(
    canvas: np.ndarray,
    intrinsics_of: Intrinsics,
    camera_pose_in_world: Pose,
    polygon: Polygon,
    color,
    thickness_px: int,
    drawing_cfg: dict[str, Any],
    placed: list,
    shift,
) -> None:
    """Draws the polygon closed; if even one corner drops out, draws nothing.

    For marks, a point outside the frame is skipped silently, which is right: a
    missing mark only loses itself. Doing the same with a polygon would be wrong: a
    shape built from three corners says the plate lies in a way it does not. Not
    showing incomplete information is better than showing wrong information.
    """
    points = []
    for point in polygon.points_in_world:
        try:
            pixel = projection.project_to_pixel(
                intrinsics_of, camera_pose_in_world, point
            )
        except projection.ProjectionError:
            _logger.debug("polygon outside the frame: %s", polygon.label)
            return
        points.append((int(round(pixel[0])), int(round(pixel[1]))))

    if len(points) < 2:
        return

    cv2.polylines(
        canvas, [np.array(points, dtype=np.int32)], True, color, thickness_px,
        lineType=cv2.LINE_AA,
    )
    if polygon.label:
        # The label is written at the topmost corner: the inside of the plate outline
        # is full of holes, and a label sticking outwards stays legible.
        to_corner = min(points, key=lambda n: n[1])
        _draw_label(
            canvas, polygon.label,
            (to_corner[0] + int(shift[0]), to_corner[1] - int(shift[1])),
            color, drawing_cfg, placed,
        )


def _draw_cross(
    canvas: np.ndarray, center: tuple[int, int], radius: int, color, thickness_px: int
) -> None:
    x, y = center
    cv2.line(canvas, (x - radius, y - radius), (x + radius, y + radius), color,
             thickness_px, lineType=cv2.LINE_AA)
    cv2.line(canvas, (x - radius, y + radius), (x + radius, y - radius), color,
             thickness_px, lineType=cv2.LINE_AA)


def _color(drawing_cfg: dict[str, Any], name: str) -> tuple[int, int, int]:
    """BGR triple from settings. Colours are not buried in code (PROJECT.md §4)."""
    value = settings.get(drawing_cfg, f"colors.{name}")
    return (int(value[0]), int(value[1]), int(value[2]))
