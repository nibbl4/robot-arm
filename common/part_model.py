"""A loaded part recipe: identity, position and kind of each hole.

This module holds what is known in production: which holes the part has, what
each is for and which ones to visit. What it does not know is the current
state of a hole (empty, filled, defective); the image tells that.

This split is the backbone of the project (PROJECT.md §4):

    model    → "there is a 12 mm screw hole here, it is a target"
    detector → "there is a dark blob over there, 11.8 mm across"
    matcher  → "that blob is this hole"

Three layers answer three separate questions and none does another's job.

The module is under common/ because three places read it: the simulation when
building the scene, the matcher when fitting the model and the task layer when
picking targets. If each wrote its own recipe reading, a change in one that was
forgotten in the others would silently make the measurement meaningless.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Optional

from common import settings


class PartModelError(Exception):
    """The part recipe could not be read or is inconsistent."""


@dataclass(frozen=True)
class HoleModel:
    """A single hole of the model, in the part frame, the same wherever the part is.

    name: identity used in matching. Unique; logs and reports use it.
    kind: screw | pin | through, from the part recipe.
    target: whether the arm visits this hole. Resolved from kinds[kind].target and
        stored here so that the decision is made in one place.
    row/column: set for holes that come from a grid, None for extra holes.

    There is no state (empty/filled) here, and there must not be: which hole is
    filled is not known beforehand in production, it comes from the image.
    """

    name: str
    row: Optional[int]
    col: Optional[int]
    center_xy_in_part_m: tuple[float, float]
    diameter_m: float
    kind: str
    target: bool


@dataclass(frozen=True)
class PartModel:
    """Full recipe of one part type.

    yaw_range_rad: expected orientation range of the part on the line. The matcher
        uses it to resolve the 180° symmetry ambiguity. None means the feed
        direction is unknown, and the matcher then reports the ambiguity.
    """

    name: str
    holes: tuple[HoleModel, ...]
    body_size_m: tuple[float, float, float]
    yaw_range_rad: Optional[tuple[float, float]]

    def hole(self, name: str) -> HoleModel:
        for hole in self.holes:
            if hole.name == name:
                return hole
        raise PartModelError(f"no such hole in the model: {name}")

    def target_holes(self) -> tuple[HoleModel, ...]:
        """Holes the arm is meant to visit, not yet taking their state into account.

        The final target list is the intersection of these with the state seen in the
        image (a filled hole is skipped even if it is a target). That intersection is
        the task layer's job.
        """
        return tuple(hole for hole in self.holes if hole.target)


def load(part_cfg: dict[str, Any]) -> PartModel:
    """Builds the model from a recipe dictionary and checks its consistency."""
    default_kind = str(settings.get(part_cfg, "part.holes.default_kind"))
    kinds = settings.get(part_cfg, "part.holes.kinds")
    diameter = float(settings.get(part_cfg, "part.holes.diameter_m"))

    special_kinds = {
        (int(record["row_col"][0]), int(record["row_col"][1])): str(record["kind"])
        for record in settings.if_present(part_cfg, "part.holes.special_kinds", []) or []
    }

    holes = [
        _build_hole(
            name=f"{special_kinds.get((row, col), default_kind)}_{row}_{col}",
            row=row,
            col=col,
            center=center,
            diameter_m=diameter,
            kind=special_kinds.get((row, col), default_kind),
            kinds=kinds,
        )
        for row, col, center in _grid_centers(part_cfg)
    ]

    for record in settings.if_present(part_cfg, "part.holes.extra_holes", []) or []:
        center = settings.get(record, "center_in_part_m")
        holes.append(
            _build_hole(
                name=str(settings.get(record, "name")),
                row=None,
                col=None,
                center=(float(center[0]), float(center[1])),
                diameter_m=float(settings.if_present(record, "diameter_m", diameter)),
                kind=str(settings.if_present(record, "kind", default_kind)),
                kinds=kinds,
            )
        )

    size = settings.get(part_cfg, "part.body.size_m")
    model = PartModel(
        name=str(settings.get(part_cfg, "part.name")),
        holes=tuple(holes),
        body_size_m=(float(size[0]), float(size[1]), float(size[2])),
        yaw_range_rad=_yaw_range(part_cfg),
    )
    _validate(model)
    return model


def _build_hole(
    name: str,
    row: Optional[int],
    col: Optional[int],
    center: tuple[float, float],
    diameter_m: float,
    kind: str,
    kinds: dict[str, Any],
) -> HoleModel:
    if kind not in kinds:
        raise PartModelError(
            f"{name}: unknown hole type {kind!r}; not in part.holes.kinds ({sorted(kinds)})"
        )
    return HoleModel(
        name=name,
        row=row,
        col=col,
        center_xy_in_part_m=(float(center[0]), float(center[1])),
        diameter_m=diameter_m,
        kind=kind,
        target=bool(settings.get(kinds[kind], "target")),
    )


def _grid_centers(part_cfg: dict[str, Any]) -> list[tuple[int, int, tuple[float, float]]]:
    """Hole centres of the grid, symmetric about the middle of the plate.

    A grid is a generator, not the only way: its output is an explicit list with
    identities. The teaching mode, where the operator introduces a part, produces
    an explicit list directly, and a recipe without a grid block must go through
    the same path.
    """
    if settings.if_present(part_cfg, "part.holes.grid") is None:
        return []

    row_count = int(settings.get(part_cfg, "part.holes.grid.row"))
    col_count = int(settings.get(part_cfg, "part.holes.grid.col"))
    row_spacing = float(settings.get(part_cfg, "part.holes.grid.row_spacing_m"))
    col_spacing = float(settings.get(part_cfg, "part.holes.grid.col_spacing_m"))

    # The grid spreads into columns along x and rows along y.
    x_start = -(col_count - 1) * col_spacing / 2.0
    y_start = -(row_count - 1) * row_spacing / 2.0

    return [
        (
            row,
            col,
            (x_start + col * col_spacing, y_start + row * row_spacing),
        )
        for row in range(row_count)
        for col in range(col_count)
    ]


def _yaw_range(part_cfg: dict[str, Any]) -> Optional[tuple[float, float]]:
    interval = settings.if_present(part_cfg, "part.orientation_prior.yaw_range_rad")
    if interval is None:
        return None
    lower, upper = float(interval[0]), float(interval[1])
    if lower > upper:
        raise PartModelError(
            f"orientation prior is reversed: low {lower} > high {upper}"
        )
    return (lower, upper)


def _validate(model: PartModel) -> None:
    """Reports recipe errors early and readably.

    All three are here because each has cost hours silently:

      1. Does the hole fit on the plate: a hole that sticks out becomes a cylinder
         floating in the air in the simulation, and time is lost while the
         detector tries to find it.
      2. Is the name unique: the name is the identity used in matching; if two
         holes share it, identities are silently assigned wrongly.
      3. Are there at least two holes: orientation cannot be solved from a single
         hole, so the matcher cannot work. Said early.
    """
    if not model.holes:
        raise PartModelError(f"{model.name}: the model has no holes")

    half_x = model.body_size_m[0] / 2.0
    half_y = model.body_size_m[1] / 2.0

    seen: set[str] = set()
    for hole in model.holes:
        x, y = hole.center_xy_in_part_m
        radius = hole.diameter_m / 2.0
        if abs(x) + radius > half_x or abs(y) + radius > half_y:
            raise PartModelError(
                f"hole does not fit on the plate: {hole.name} centre ({x:.3f}, {y:.3f}) m, radius "
                f"{radius:.3f} m, plate "
                f"{model.body_size_m[0]:.3f}x{model.body_size_m[1]:.3f} m"
            )
        if hole.name in seen:
            raise PartModelError(f"hole name used twice: {hole.name}")
        seen.add(hole.name)
