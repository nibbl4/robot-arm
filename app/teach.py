"""Teaching mode: the operator introduces a new part type.

PROJECT.md §2 item 8: the operator can introduce a new plate type within 10 minutes.
This tool is the command line side of that item.

The logic is not here but in `skills/teaching.py`. This file only reads the flags,
calls the core and logs the result. The split is for phase 17: teaching will be
done from a screen too (PROJECT.md §10), and if the logic stayed buried in argparse
the second presentation would have to copy it. The same split `skills/summary.py`
makes for the operator screen.

Division of labour, measured versus declared:

    The operator declares (measures with a caliper, knows from the product)
      plate size · hole diameter · hole depth · screw head protrusion
      feed direction (yaw range) · the type of every hole

    The system measures (the camera sees)
      the position of every hole in the plate frame

Why this split: plate size and hole diameter are preconditions of detection; the
detector derives its area filters from them and without them nothing can be found.
The hole type is optically invisible: a pin hole and a screw hole look the same.
The system giving a number to something it cannot measure produces a number whose
origin nobody will know six months later.

The tool runs the same code in both environments (the pattern of
app/calibrate_intrinsics.py): in simulation sim/scene.py places the part, in a real
cell the operator puts it on the table. The only thing that changes is where the
part comes from.

Example:

    .venv/bin/python app/teach.py --name plate_v2 \\
        --size 0.12 0.08 0.006 --diameter 0.012 --depth 0.004 \\
        --kind screw_0=pin --measure

The sizes in the example are those of the part in the cell (config/cell.yaml,
cell.part). If the declaration does not match the plate in the scene, the detector
looks for a contour of the wrong size, it does not pass the area filter, and
teaching reports that the plate was not found.
"""

from __future__ import annotations

import argparse
import logging
import sys
import time
from pathlib import Path
from typing import Any, Optional

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from common import (
    log,  # noqa: E402
    settings,  # noqa: E402
)
from driver.base import DriverError  # noqa: E402
from skills import teaching as core  # noqa: E402
from skills.cell import Cell  # noqa: E402

_logger = logging.getLogger("app.teach")


def main(argv: Optional[list[str]] = None) -> int:
    options = _read_options(argv)

    robot_cfg = settings.load("robot.yaml")
    cell_cfg = settings.load("cell.yaml")
    vision_cfg = settings.load("vision.yaml")
    log.setup(settings.get(cell_cfg, "log"))

    cell_cfg["simulation"]["gui"] = options.gui
    cell_cfg["simulation"]["real_time"] = options.gui

    declaration_dict = _build_declaration(options, vision_cfg)
    declaration = core.Declaration.from_dict(declaration_dict, name=options.name)

    # The overwrite check comes before measuring. Measuring for seven seconds and
    # then saying "the file already exists" wastes the operator's time and makes
    # them think the error is tied to the measurement. The interface applies the
    # same rule in declaration validation (ui/teaching_window._read_declaration).
    try:
        output_path = _output_path(options)
    except core.InvalidNameError as error_of:
        # `--name ../cell` meant config/parts/../cell.yaml, that is config/cell.yaml.
        # The overwrite protection of PR 5 narrowed this but did not close it: with
        # `--overwrite` the cell settings really were overwritten. The gate is now in
        # the core (phase 18 PR 6e); here only a readable refusal is written instead of
        # a traceback.
        log.error(
            _logger, "teaching_not_started", reason="invalid_name", message=str(error_of)
        )
        return 1
    state = core.recipe_status(output_path)
    if state != core.RECIPE_ABSENT and not options.overwrite:
        log.error(
            _logger,
            "teaching_not_started",
            reason="recipe_exists",
            state=state,
            output=str(output_path),
            solution="--overwrite",
        )
        return 1

    start_s = time.monotonic()
    log.event(
        _logger, "teaching_started", name=options.name, **_declaration_summary(declaration_dict)
    )

    # Setup is shared with the interface (skills/teaching.build_cell): written
    # separately, one of them could skip placing the temporary recipe or the part
    # in the scene, and that would silently look like "plate not found".
    try:
        with core.build_cell(declaration, robot_cfg, cell_cfg, vision_cfg) as (
            cell,
            part_scene,
        ):
            result = core.measure(cell, declaration)
    except DriverError as error_of:
        log.error(
            _logger, "teaching_interrupted", reason=type(error_of).__name__, message=str(error_of)
        )
        return 1

    if not result.accepted:
        # The core has already logged the threshold rejection as `teaching_rejected`;
        # repeating the same event under a second name would mislead the log.
        if not result.rejected_by_threshold:
            log.error(
                _logger,
                "teaching_failed",
                reason=result.reason,
                yaw_range_rad=declaration_dict["yaw_range_rad"],
            )
        return 1

    recipe = core.to_recipe(declaration, result)
    core.write(
        output_path, recipe, result.teaching, overwrite=options.overwrite
    )

    elapsed_s = time.monotonic() - start_s
    log.event(
        _logger,
        "teaching_done",
        name=options.name,
        hole=len(result.holes),
        rounds=result.round_count,
        rejected_clusters=result.teaching.rejected_clusters,
        max_spread_mm=round(result.max_spread_mm, 4),
        # Cross check: largest difference between the caliper declaration and the measured diameter.
        max_diameter_difference_mm=round(result.max_diameter_difference_mm(declaration), 4),
        # Symmetric pattern with no declared feed direction: identity stays
        # ambiguous and the arm could go to the 180° turned version of the pattern. It
        # does not affect acceptance but has to be on record with the recipe.
        symmetry_warning=result.symmetry_warning,
        # Acceptance test of §2 item 8: "10 minutes" is a claim and is not written
        # without measuring. This duration is the system's share; the time the
        # operator spends measuring with a caliper is not included, and that is the
        # real bottleneck.
        system_duration_s=round(elapsed_s, 2),
        output=str(output_path),
    )

    if options.measure:
        return _measure(result.teaching, part_scene)
    return 0


def _measure(result: Any, part_scene: Any) -> int:
    """Compares the taught positions with the true values of the simulation.

    It does not move into the interface but stays on the command line. It reads the
    true position the simulation knows, and a real cell has no such number: if it
    were known there would be no need to teach. This is the rule `skills/summary.py`
    has applied from the start: the screen the operator sees holds only numbers that
    are obtainable in a real cell too. This is an engineering tool.
    """
    if part_scene is None:
        log.warning(_logger, "measurement_skipped", reason="no_true_position_on_a_real_cell")
        return 0

    truths = [
        (hole.name, hole.center_pose_in_part.position_m[:2])
        for hole in part_scene.holes()
    ]
    errors_mm: list[float] = []
    unmatched = 0

    for measured in result.holes:
        nearest, nearest_dist = None, float("inf")
        for name, true_xy in truths:
            dist_value = (
                (measured.center_xy_in_part_m[0] - true_xy[0]) ** 2
                + (measured.center_xy_in_part_m[1] - true_xy[1]) ** 2
            ) ** 0.5
            if dist_value < nearest_dist:
                nearest, nearest_dist = name, dist_value
        if nearest is None:
            unmatched += 1
            continue
        errors_mm.append(nearest_dist * 1000.0)

    if not errors_mm:
        log.error(_logger, "teaching_measurement_not_possible")
        return 1

    log.event(
        _logger,
        "teaching_accuracy",
        measured_hole=len(result.holes),
        true_holes=len(truths),
        unmatched=unmatched,
        mean_error_mm=round(sum(errors_mm) / len(errors_mm), 4),
        worst_error_mm=round(max(errors_mm), 4),
        max_spread_mm=round(result.max_spread_m * 1000.0, 4),
    )
    return 0


# --- declaration ---------------------------------------------------------


def _build_declaration(options: argparse.Namespace, vision_cfg: dict) -> dict[str, Any]:
    """Everything the operator declares is gathered into one dictionary.

    Type assignments come as `--kind name=type` and are declarations: the camera
    cannot see whether a hole is a pin hole or a screw hole.
    """
    kind_assignments: dict[str, str] = {}
    for record in options.kind or []:
        if "=" not in record:
            raise SystemExit(f"--kind must be written as 'name=type': {record!r}")
        name, kind = record.split("=", 1)
        kind_assignments[name.strip()] = kind.strip()

    # The catalogue comes from settings, not from a constant here: the interface
    # shows the same list, and if two copies diverge, a type name is valid in one
    # place and undefined in another.
    kinds = core.hole_kinds(vision_cfg)
    unknown = set(kind_assignments.values()) - set(kinds)
    if unknown:
        raise SystemExit(f"unknown hole type: {sorted(unknown)}")

    return {
        "size_m": options.size,
        "diameter_m": options.diameter,
        "depth_m": options.depth,
        "filled_protrusion_m": options.filled_protrusion,
        "default_kind": options.default_kind
        or str(settings.get(vision_cfg, "teaching.default_hole_kind")),
        "yaw_range_rad": None if options.no_yaw_range else options.yaw_range,
        "kind_assignments": kind_assignments,
        "kinds": kinds,
    }


def _declaration_summary(declaration: dict) -> dict:
    return {
        "size_m": declaration["size_m"],
        "diameter_m": declaration["diameter_m"],
        "yaw_range_rad": declaration["yaw_range_rad"],
    }


def _output_path(options: argparse.Namespace) -> Path:
    if options.output:
        return Path(options.output)
    return core.output_path(options.name)


# --- bridge to the core ---------------------------------------------------
#
# The three wrappers below are the plain dictionary counterparts of the core.
# Command line flags produce a dictionary (`_build_declaration`), while the core
# wants a typed `Declaration`. The bridge is here so the conversion lives in one
# place.


def _temporary_recipe(declaration: dict[str, Any]) -> dict[str, Any]:
    return core.temporary_recipe(core.Declaration.from_dict(declaration))


def _collect_rounds(
    arm: Any,
    camera: Any,
    detector: Any,
    robot_cfg: dict,
    cell_cfg: dict,
    vision_cfg: dict,
) -> tuple[list[tuple], list]:
    cell = Cell(
        arm=arm,
        camera=camera,
        detector=detector,
        model=None,
        robot_cfg=robot_cfg,
        cell_cfg=cell_cfg,
        vision_cfg=vision_cfg,
    )
    rounds, plate_poses, _reason = core.collect_rounds(cell)
    return rounds, plate_poses


def _write_recipe(
    path: Path, recipe: dict, result: Any, declaration: dict, overwrite: bool = False
) -> None:
    # `declaration` is not used: all numbers in the header come from the
    # measurement. It stays in the signature because callers already have it and
    # removing it would break them.
    core.write(path, recipe, result, overwrite=overwrite)


def _read_options(argv: Optional[list[str]]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Teaching mode: the operator declares the part and the system measures the hole "
            "positions"
        )
    )
    parser.add_argument("--name", required=True, help="name of the new part type")
    parser.add_argument(
        "--size", type=float, nargs=3, required=True, metavar=("X", "Y", "Z"),
        help="full size of the plate in metres (measured with a caliper)",
    )
    parser.add_argument(
        "--diameter", type=float, required=True, help=(
            "hole diameter in metres (measured with a caliper)"
        )
    )
    parser.add_argument(
        "--depth", type=float, required=True, help="hole depth in metres"
    )
    parser.add_argument(
        "--filled-protrusion", type=float, default=0.002,
        help="height of the screw head above the surface in metres",
    )
    parser.add_argument(
        # The default comes from settings: the interface uses the same value, and if
        # they diverged the same part would be taught differently by two routes.
        "--default-kind",
        default=None,
        help="type of holes with no type assigned (default: vision.yaml)",
    )
    parser.add_argument(
        "--yaw-range", type=float, nargs=2, default=[-0.5, 0.5], metavar=("LOW", "HIGH"),
        help="expected orientation range of the part on the line, radians",
    )
    parser.add_argument(
        "--no-yaw-range", action="store_true",
        help="feed direction unknown (the matcher reports the ambiguity)",
    )
    parser.add_argument(
        "--kind", action="append", metavar="NAME=TYPE",
        help="declare the type of one hole, e.g. --kind screw_0=pin (repeatable)",
    )
    parser.add_argument("--output", help="path to write the recipe file to")
    parser.add_argument(
        "--overwrite",
        action="store_true",
        help="overwrite an existing recipe (<name>.yaml.bak is saved first)",
    )
    parser.add_argument("--gui", action="store_true", help="open a window")
    parser.add_argument(
        "--measure", action="store_true",
        help="compare the taught positions with the true values of the simulation",
    )
    return parser.parse_args(argv)


if __name__ == "__main__":
    sys.exit(main())
