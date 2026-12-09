"""Teaching skill: a declaration goes in, measured hole positions come out.

The measuring side of PROJECT.md §2 item 8. It sits next to `skills/scan.py` because
its work is of the same kind: collecting frames with the cell and producing a
result from them.

This module does not know presentation: no argparse, no cv2, no Qt. The reason is
phase 17: teaching is today a command line with 12 flags and will be done from the
screen (PROJECT.md §10). As long as the logic stays inside the tool, writing a second
presentation means copying the logic. The split is the same one
`skills/summary.py` made for the operator screen from the start.

The three steps are separate calls, deliberately:

    temporary_recipe(declaration)   smallest recipe the detector can work with
    measure(cell, declaration)      moves the arm, measures the holes, applies thresholds
    write(path, recipe, result)     writes the recipe to disk

The command line runs all three in a row. The interface puts the operator's
confirmation screen in between, which is the phase 17 item "confirming the measured
hole positions". With a single `teach()` call there would be no place for
confirmation.

Measuring does not write the result. Writing a bad teaching to file spreads the
error to every later run: once written, a recipe becomes the reference and nobody
looks at it with suspicion.
"""

from __future__ import annotations

import contextlib
import logging
import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable, Mapping, Optional, Sequence

import yaml

from common import log, settings
from driver.base import DriverError, Pose
from skills import scan as scan_skill
from skills.cell import Cell
from skills.gate import Decision, OperatorGate
from skills.results import REASON_OK, REASON_OPERATOR_STOPPED
from vision import teaching as teaching_logic
from vision.diagnostics import DiagnosticsProvider

_logger = logging.getLogger("skills.teaching")

# Names reporting which stage the measurement is in. The interface shows them on the
# progress bar; constants so that no text is buried in code.
STAGE_POSE = "pose"
STAGE_FRAME = "frame"

# progress(stage, completed, total): pure Python, no Qt. The measurement goes to
# three poses and takes 12 frames (~7 s) and the interface must not freeze during
# it; this is the only hook needed.
Progress = Callable[[str, int, int], None]


@dataclass(frozen=True)
class Observation:
    """A single look: the frame, the pose at that moment, what was found and the
    diagnostics of the frame.

    The same reason as the frame/camera_pose pair of `ScanResult` in
    skills/results.py: these are not presentation data but the input of the decision,
    the answer to "what did the system look at to say this".

    The `Frame` is not carried whole, only its colour: `depth_m` of the sim camera is
    (480,640) float32, 1.2 MB, and useless to this object, which crosses a process
    boundary to the interface.

    diagnostics can be None: a detector does not have to provide them
    (vision/diagnostics.py).
    """

    pose_name: str
    frame_bgr: Any
    intrinsics_of: Any
    camera_pose_in_world: Pose
    detections: tuple
    diagnostics: Optional[Any] = None


# observer(observation): the twin of the progress hook, pure Python for the same
# reason. It leaks out the frames seen during measurement so that when the
# measurement fails the operator can be shown the last frame: otherwise the screen
# only says "no_plate" and does not tell whether framing, light or declaration is
# wrong.
Observer = Callable[["Observation"], None]


@dataclass(frozen=True)
class Declaration:
    """Everything the operator declares.

    The split between measured and declared is explained in `vision/teaching.py`: the
    camera cannot say plate size and hole diameter (they are preconditions of
    detection), nor see the hole kind (a pin hole and a screw hole are optically
    identical). Every field in this class comes from the operator.

    yaw_range_rad None means the feed direction is unknown; the matcher then reports
    the symmetry ambiguity instead of guessing (§14, 2026-09-04).
    """

    name: str
    size_m: tuple[float, float, float]
    diameter_m: float
    depth_m: float
    filled_protrusion_m: float
    default_kind: str
    yaw_range_rad: Optional[tuple[float, float]]
    kind_assignments: Mapping[str, str] = field(default_factory=dict)
    kinds: Mapping[str, Mapping[str, Any]] = field(default_factory=dict)

    @classmethod
    def from_dict(cls, mapping: Mapping[str, Any], name: str = "") -> "Declaration":
        """Builds from the flat dictionary the command line produces.

        `app/teach.py` first collects the flags into a dictionary, and the tests use that
        form. It is here so that the conversion lives in one place.
        """
        interval = mapping.get("yaw_range_rad")
        return cls(
            name=name,
            size_m=tuple(float(count) for count in mapping["size_m"]),
            diameter_m=float(mapping["diameter_m"]),
            depth_m=float(mapping["depth_m"]),
            filled_protrusion_m=float(mapping["filled_protrusion_m"]),
            default_kind=str(mapping["default_kind"]),
            yaw_range_rad=None if interval is None else tuple(float(s) for s in interval),
            kind_assignments=dict(mapping.get("kind_assignments") or {}),
            kinds=dict(mapping.get("kinds") or {}),
        )


@dataclass(frozen=True)
class DiameterWarning:
    """The measured diameter does not match the operator's caliper value.

    It does not reject, it warns: diameter measurement is area based and shadow at the
    hole edge inflates it (measured in config/vision.yaml: a systematic 11%). The
    operator's value still goes into the recipe. But if the two differ greatly, either
    the wrong part is on the table or the scale is wrong, and the operator should see
    that.
    """

    hole: str
    measured_mm: float
    declared_mm: float
    limit_mm: float


@dataclass(frozen=True)
class MeasurementResult:
    """The full state of a teaching measurement before it is written.

    accepted: whether the recipe may be written. If False, `reason` says why not.
    teaching: raw result of `vision/teaching.py`: holes, spread, discarded clusters.
        The interface draws the confirmation table from it.
    diameter_warnings: do not affect acceptance, only shown (see DiameterWarning).
    plate_poses: poses the yaw check rests on; tests read this too.
    """

    accepted: bool
    reason: str
    teaching: teaching_logic.TeachingResult
    plate_poses: tuple[Pose, ...] = ()
    diameter_warnings: tuple[DiameterWarning, ...] = ()

    # The pattern maps onto itself under 180° and the operator did not declare a feed
    # direction. It does not affect acceptance, it warns: an ambiguity with no
    # solution from the image (`is_symmetric` in vision/teaching.py).
    symmetry_warning: bool = False

    # Whether this module logged the rejection. Event names are a contract the
    # operator sees (PROJECT.md §4), and one rejection must not appear twice under
    # different names: a threshold rejection is logged here as
    # `teaching_rejected`, rejections failing earlier are logged by the caller as
    # `teaching_failed`. The flag carries that boundary.
    rejected_by_threshold: bool = False

    @property
    def holes(self) -> tuple[teaching_logic.MeasuredHole, ...]:
        return self.teaching.holes

    @property
    def round_count(self) -> int:
        return self.teaching.round_count

    @property
    def max_spread_mm(self) -> float:
        return self.teaching.max_spread_m * 1000.0

    def max_diameter_difference_mm(self, declaration: Declaration) -> float:
        """Largest difference between caliper declaration and measured diameter (cross check)."""
        if not self.holes:
            return 0.0
        return max(
            abs(hole.measured_diameter_m - declaration.diameter_m) * 1000.0 for hole in self.holes
        )



# --- plate size cross check (phase 18 PR 5) -------------------------------
#
# The twin of `DiameterWarning`, working by the same rule: it does not reject, it
# warns. `ui/form.py` itself had described the gap: there was a cross check for the
# diameter but none for the plate size, and typing 12 instead of 0.12 made the
# detector say "plate not found" without being able to say why.

SIZE_MATCHES = "match"
SIZE_DECIMAL_SLIP = "decimal_slip"
SIZE_MISMATCH = "mismatch"


@dataclass(frozen=True)
class SizeWarning:
    """Comparison of the declared plate size with the contour found in the frame.

    state: one of three constants. `decimal_slip` is the only diagnosis that can tell
        the operator what they did; `match` rules out the declaration and sends them to
        the right place (framing, light, flatness of the part), which is at least as
        valuable.
    declared_mm / measured_mm: in (long, short) order, not axis order. The reason is
        in the `cross_check_size` docstring.
    ratio: ratio of the long edges (measured / declared).
    """

    state: str
    declared_mm: tuple[float, float]
    measured_mm: tuple[float, float]
    ratio: float


def cross_check_size(
    declared_size_m: Sequence[float],
    measured_edges_m: Optional[Sequence[float]],
    vision_cfg: Mapping[str, Any],
) -> Optional[SizeWarning]:
    """Compares the declared plate size with the contour found in the frame.

    The input is `Diagnostics.largest_candidate_edges_m`, and that field is filled
    only when no plate was found (vision/diagnostics.py), which is the right moment:
    if a plate was found, the detector passed the area filter built from the
    declaration and there is no mismatch left to compare.

    The edges are compared after sorting. The (width, height) order of
    `cv2.minAreaRect` changes with the rotation of the contour; comparing as is would
    show a non existing error to an operator who declared a 120x80 plate with the
    right sizes but swapped axes. Which edge of the part is X is a separate question,
    answered by the feed direction declaration, not by this check.

    Scale independence is deliberate: the ratio is looked at, not the difference. A
    factor of 10 is a decimal error, the same one on a 120 mm plate and a 12 mm plate.
    """
    declaration = sorted((float(declared_size_m[0]), float(declared_size_m[1])), reverse=True)
    if measured_edges_m is None or declaration[0] <= 0.0 or declaration[1] <= 0.0:
        return None

    measured = sorted(
        (float(measured_edges_m[0]), float(measured_edges_m[1])), reverse=True
    )
    if measured[0] <= 0.0 or measured[1] <= 0.0:
        return None

    ratios = (measured[0] / declaration[0], measured[1] / declaration[1])
    ratio_tolerance = float(
        settings.get(vision_cfg, "teaching.thresholds.size_ratio_tolerance")
    )
    match_tolerance = float(
        settings.get(vision_cfg, "teaching.thresholds.size_match_tolerance")
    )

    def _close_to(ratio: float, target: float, tolerance: float) -> bool:
        return abs(ratio - target) <= target * tolerance

    # Both edges must have slipped. One edge being 10 times off is not a decimal
    # error but a wrong part or a wrong measurement.
    if all(_close_to(ratio, 10.0, ratio_tolerance) for ratio in ratios) or all(
        _close_to(ratio, 0.1, ratio_tolerance) for ratio in ratios
    ):
        state = SIZE_DECIMAL_SLIP
    elif all(_close_to(ratio, 1.0, match_tolerance) for ratio in ratios):
        state = SIZE_MATCHES
    else:
        state = SIZE_MISMATCH

    warning = SizeWarning(
        state=state,
        declared_mm=(round(declaration[0] * 1000.0, 3), round(declaration[1] * 1000.0, 3)),
        measured_mm=(round(measured[0] * 1000.0, 3), round(measured[1] * 1000.0, 3)),
        ratio=round(ratios[0], 4),
    )
    log.warning(
        _logger,
        "plate_size_cross_check",
        state=warning.state,
        declared_mm=list(warning.declared_mm),
        measured_mm=list(warning.measured_mm),
        ratio=warning.ratio,
    )
    return warning


def refresh_detector(cell: Cell, declaration: "Declaration") -> None:
    """Rebuilds the detector of the cell from the declaration.

    A long lived measurement process (ui/measurement_process.py) keeps the arm and
    camera connected while the declaration changes: the operator corrects the sizes
    and previews again. Since the detector is built from
    `temporary_recipe(declaration)`, it has to be renewed then; otherwise the preview
    shows what the previous declaration was looking for and the operator thinks they
    corrected it.

    Reconnecting is not needed: making a detector is only constructing an object
    (common/factory.py), while connecting to the arm takes seconds.
    """
    from common import factory

    cell.detector = factory.make_detector(
        cell.vision_cfg, temporary_recipe(declaration), cell.cell_cfg
    )


@contextlib.contextmanager
def open_connection(
    robot_cfg: Mapping[str, Any],
    cell_cfg: Mapping[str, Any],
    vision_cfg: Mapping[str, Any],
    gate: Optional[OperatorGate] = None,
):
    """Builds the arm, camera and part scene, without a detector.

    The base of `build_cell`. It is separate for one reason: the long lived
    measurement process does not know the declaration at startup (the operator has not
    typed it yet) and the detector is built from the declaration. The connection is
    made once and the detector refreshed per request with `refresh_detector`.

    The complete setup is still one call (`build_cell`) and all callers use it. This
    base is derived from it and does not replace it; otherwise the warning of
    `build_cell` below would be void.

    `gate` is the operator's way to stop and is optional (phase 18 PR 5). If not
    given, `Cell` installs `AutoGate` (skills/cell.py) and the behaviour is exactly as
    before gates existed: command line, scenario and tests run this way and the §3
    numbers do not move. If given, the code that stops the arm is not rewritten:
    skills/waiting.py already calls `poll()` inside every motion polling loop.
    """
    from common import factory

    arm = factory.make_robot_driver(robot_cfg, cell_cfg)
    arm.connect()
    try:
        camera = factory.make_camera(cell_cfg, arm)
        camera.connect()
        try:
            # In simulation the scene places the part; in a real cell the operator has
            # put it there and this returns None. The same code runs in both.
            part_scene = factory.make_part_scene(cell_cfg, arm)
            if part_scene is not None:
                # Only once. `place()` advances the random sequence on every call and puts
                # the part somewhere else (sim/scene.py); called per request in a long
                # lived process, preview and measurement would look at two different
                # placements and the §3 numbers would shift.
                part_scene.place()

            yield (
                Cell(
                    arm=arm,
                    camera=camera,
                    detector=None,
                    model=None,
                    robot_cfg=dict(robot_cfg),
                    cell_cfg=dict(cell_cfg),
                    vision_cfg=dict(vision_cfg),
                    gate=gate,
                ),
                part_scene,
            )
        finally:
            camera.disconnect()
    finally:
        arm.disconnect()


@contextlib.contextmanager
def build_cell(
    declaration: "Declaration",
    robot_cfg: Mapping[str, Any],
    cell_cfg: Mapping[str, Any],
    vision_cfg: Mapping[str, Any],
    gate: Optional[OperatorGate] = None,
):
    """Builds arm, camera and detector for teaching; closes them on exit.

    `measure()` does not own the connection and stays that way (see its docstring):
    command line and interface manage lifetimes differently. In the interface the
    whole setup runs in a thread, because connecting to PyBullet takes seconds too and
    the window must not freeze.

    The setup itself is the same in both. Written separately, the interface could
    forget to give the detector the temporary recipe or skip placing the part in the
    scene, and both would silently show as "plate not found". So the setup lives in one
    place and the caller uses it explicitly.

    The part scene is given too: in simulation it knows the true positions
    (`--measure`); in a real cell it returns None and the caller assumes so.
    """
    with open_connection(robot_cfg, cell_cfg, vision_cfg, gate) as (
        cell,
        part_scene,
    ):
        refresh_detector(cell, declaration)
        yield (cell, part_scene)


def hole_kinds(vision_cfg: Mapping[str, Any]) -> dict[str, dict[str, Any]]:
    """Catalogue of hole kinds for a new part, from settings, not code.

    Until 2026-09-09 it was a constant dictionary in `app/teach.py`. Since the
    interface's drop down shows the same catalogue, a second copy would have appeared;
    if they diverged, the same kind name would be valid in one place and undefined in
    another.

    The target field says whether the arm goes to that hole and is a recipe decision,
    not the detector's: a pin hole and a screw hole are optically identical
    (sim/scene.py deliberately draws them the same).
    """
    catalog = settings.get(vision_cfg, "teaching.hole_kinds")
    return {str(name): dict(fields) for name, fields in catalog.items()}


def temporary_recipe(declaration: Declaration) -> dict[str, Any]:
    """The smallest recipe the detector needs to work.

    The hole list is empty, deliberately: that is what teaching will find.
    `part_model.load` is not called; it requires at least two holes and we have zero
    when teaching starts.

    The four fields the detector actually reads are here: plate size (contour area
    filter), hole diameter (blob area filter and mask margin), hole depth and screw
    head protrusion (plane the ray is cut with). All four are numbers the operator
    measures with a caliper, which is the precondition of teaching.
    """
    return {
        "part": {
            "name": "teaching_temp",
            "body": {"size_m": list(declaration.size_m)},
            "holes": {
                "diameter_m": declaration.diameter_m,
                "depth_m": declaration.depth_m,
                "filled_protrusion_m": declaration.filled_protrusion_m,
                "grid": None,
                "default_kind": declaration.default_kind,
                "kinds": dict(declaration.kinds),
                "special_kinds": [],
                "extra_holes": [],
            },
            "orientation_prior": {
                "yaw_range_rad": (
                    None
                    if declaration.yaw_range_rad is None
                    else list(declaration.yaw_range_rad)
                )
            },
        }
    }


def look(cell: Cell, pose_name: str = "") -> Observation:
    """Takes one frame and produces detections and diagnostics. Does not move the arm.

    Pose and frame are taken at the same moment; with a gap the coordinates shift (the
    `get_pose_in_world` contract of driver/camera.py). The rule was repeated in three
    places; on the teaching path it now lives in one.

    Diagnostics are an optional ability: if the detector cannot give them it stays
    None and the caller assumes so (vision/diagnostics.py).
    """
    camera_pose_in_world = cell.camera.get_pose_in_world()
    frame = cell.camera.capture_frame()
    intrinsics_of = cell.camera.intrinsics_of()

    if isinstance(cell.detector, DiagnosticsProvider):
        detections, diagnostics = cell.detector.find_with_diagnostics(
            frame, intrinsics_of, camera_pose_in_world
        )
    else:
        detections = cell.detector.find(frame, intrinsics_of, camera_pose_in_world)
        diagnostics = None

    return Observation(
        pose_name=pose_name,
        frame_bgr=frame.color,
        intrinsics_of=intrinsics_of,
        camera_pose_in_world=camera_pose_in_world,
        detections=tuple(detections),
        diagnostics=diagnostics,
    )


def preview_frame(cell: Cell) -> Observation:
    """Takes the arm to one scan pose and grabs one frame, before measuring.

    The measurement goes to three poses, takes 12 frames and lasts ~7.2 s. The preview
    is one pose and one frame: the operator sees framing and light before starting the
    measurement.

    Not a live image but a single frame on request. In simulation a 640x480 frame
    takes 565 ms (PROJECT.md §8, measured); streaming would require lowering the working
    camera's resolution, which changes the detector input and means rerunning all the
    tables of §3.

    The pose is chosen by name, not as "first in the list": if the order of scan poses
    changed one day, the preview would silently start looking from another angle.
    """
    pose_name = str(settings.get(cell.vision_cfg, "teaching.preview_pose"))
    scan_poses = list(settings.get(cell.cell_cfg, "scan.poses"))
    chosen = next(
        (p for p in scan_poses if str(settings.get(p, "name")) == pose_name), None
    )
    if chosen is None:
        # A settings error, not a runtime condition: scan poses were renamed and the
        # preview setting was not updated.
        raise settings.SettingsError(
            f"teaching.preview_pose '{pose_name}' is not in scan.poses"
        )

    reason = scan_skill.go_to_scan_pose(cell, chosen)
    if reason != REASON_OK:
        log.warning(
            _logger, "preview_pose_not_reached", pose=pose_name, reason=reason
        )
        raise DriverError(
            f"could not move to the preview scan pose: {pose_name} ({reason})"
        )

    observation = look(cell, pose_name)
    log.event(
        _logger, "preview_frame_taken",
        pose=pose_name, detection=len(observation.detections),
    )
    return observation


def collect_rounds(
    cell: Cell,
    progress: Optional[Progress] = None,
    observer: Optional[Observer] = None,
) -> tuple[list[tuple], list[Pose], str]:
    """Takes several frames from every scan pose and brings the holes into the plate frame.

    Several scan poses for the same reason as in the scan skill: not to be blinded by
    one viewing geometry. It matters even more in teaching, because the number coming
    out is written into the recipe and becomes the reference of every later run; the
    systematic bias of one angle would become permanent.

    The third return value is a reason (phase 18 PR 5): `ok` or
    `stopped_by_operator`. When the operator stops, the whole pose loop breaks, and
    this is kept apart from failing to reach a pose: not reaching is a fault and the
    next pose is tried, whereas stopping is a decision. An operator who pressed "Stop"
    watching the arm go to the next pose would mean the button lied.
    """
    frame_count = int(settings.get(cell.vision_cfg, "teaching.frames_per_pose"))
    scan_poses = list(settings.get(cell.cell_cfg, "scan.poses"))

    rounds: list[tuple] = []
    plate_poses: list[Pose] = []

    for pose_number, scan_pose in enumerate(scan_poses, start=1):
        name = str(settings.get(scan_pose, "name"))
        _notify(progress, STAGE_POSE, pose_number, len(scan_poses))

        reason = scan_skill.go_to_scan_pose(cell, scan_pose)
        if reason == REASON_OPERATOR_STOPPED:
            log.event(_logger, "teaching_stopped", pose=name, rounds=len(rounds))
            return rounds, plate_poses, REASON_OPERATOR_STOPPED
        if reason != REASON_OK:
            log.warning(_logger, "scan_pose_not_reached", pose=name, reason=reason)
            continue

        for frame_number in range(1, frame_count + 1):
            # The gate is polled in the frame loop too. skills/waiting.py only polls
            # inside motion waits; taking a frame is not motion and four frames per
            # pose take ~2.4 s. Without the poll here, a stop would only be caught at
            # the next pose transition (measured: 1.204 s, 2026-09-24). A camera call
            # cannot be cut in the middle, so the limit is one frame (~0.6 s).
            #
            # In a cell without a gate `AutoGate` always returns CONTINUE: this line is
            # inert on the command line path and the §3 numbers do not move.
            if cell.gate.poll() is not Decision.CONTINUE:
                log.event(
                    _logger, "teaching_stopped",
                    pose=name, frame=frame_number, rounds=len(rounds),
                )
                return rounds, plate_poses, REASON_OPERATOR_STOPPED

            _notify(progress, STAGE_FRAME, frame_number, frame_count)

            observation = look(cell, name)
            if observer is not None:
                observer(observation)
            detections = observation.detections

            reduced = teaching_logic.to_plate_frame(detections)
            if reduced is None:
                log.warning(_logger, "plate_not_found", pose=name)
                continue
            plate_pose_in_world, points = reduced
            plate_poses.append(plate_pose_in_world)
            rounds.append(points)

        log.event(_logger, "teaching_pose_done", pose=name, rounds=len(rounds))

    return rounds, plate_poses, REASON_OK


def measure(
    cell: Cell,
    declaration: Declaration,
    progress: Optional[Progress] = None,
    observer: Optional[Observer] = None,
) -> MeasurementResult:
    """Moves the arm, measures the holes, applies the acceptance thresholds. Does not write.

    Connecting and disconnecting arm and camera is the caller's job: command line and
    interface manage lifetimes differently (in the interface the measurement runs in a
    thread). If this module owned the connection, one of the two would be wrong.
    """
    rounds, plate_poses, reason = collect_rounds(cell, progress, observer)

    # A stop is handled before a missing plate. A measurement stopped at the
    # first pose has collected no plate pose; in the reverse order the operator
    # would be shown "plate not seen" as the result of their own button press.
    if reason == REASON_OPERATOR_STOPPED:
        return _rejected(REASON_OPERATOR_STOPPED, plate_poses=tuple(plate_poses))

    if not plate_poses:
        return _rejected(teaching_logic.REASON_NO_PLATE)

    # Yaw check: whether the plate lies in the declared feed direction.
    interval = declaration.yaw_range_rad
    if not all(teaching_logic.yaw_accepted(pose, interval) for pose in plate_poses):
        return _rejected(
            teaching_logic.REASON_YAW_OUT_OF_RANGE, plate_poses=tuple(plate_poses)
        )

    raw = teaching_logic.merge(
        rounds,
        max_residual_m=float(settings.get(cell.vision_cfg, "matcher.max_residual_m")),
        min_sighting_ratio=float(
            settings.get(cell.vision_cfg, "teaching.min_sighting_ratio")
        ),
    )
    if not raw.valid:
        return _rejected(raw.reason, raw=raw, plate_poses=tuple(plate_poses))

    accepted, reason = _apply_thresholds(raw, cell.vision_cfg)

    # The symmetry warning only means something without a prior: if a feed
    # direction was declared, the ambiguity is already broken.
    symmetry = declaration.yaw_range_rad is None and teaching_logic.is_symmetric(
        raw.holes,
        float(settings.get(cell.vision_cfg, "matcher.max_residual_m")),
    )
    if symmetry:
        log.event(
            _logger, "teaching_symmetry_warning",
            name=declaration.name, hole=len(raw.holes),
        )

    return MeasurementResult(
        accepted=accepted,
        reason=reason,
        teaching=raw,
        plate_poses=tuple(plate_poses),
        diameter_warnings=_diameter_warnings(raw, declaration, cell.vision_cfg),
        rejected_by_threshold=not accepted,
        symmetry_warning=symmetry,
    )


# First line of the header of a generated recipe. Used both when writing and when
# reading to tell whether a file came from teaching; two copies would mean a check
# that takes a hand written file for a "taught" one.
GENERATED_MARKER = "# TAUGHT PART RECIPE"

RECIPE_ABSENT = "none"
RECIPE_TAUGHT = "taught"
RECIPE_HAND_WRITTEN = "hand_written"


class OverwriteError(Exception):
    """Writing over an existing recipe without explicit permission was requested."""


class InvalidNameError(Exception):
    """The part name cannot be put into a file path safely."""


# The part name goes straight into a file path (`output_path`). Dot and slash are
# excluded: `--name ../cell` produces `config/parts/../cell.yaml`, which is
# config/cell.yaml itself.
#
# The pattern is here, not in presentation (phase 18 PR 6e). The form had a copy
# that protected only the form; the command line (`app/teach.py --name`) was
# unprotected. The overwrite protection of `write()` narrowed the hole but did not
# close it: with `--overwrite` the target file really was clobbered. Three parties
# write (command line, interface and a third one written tomorrow), and the door
# has to stand where all of them pass.
NAME_PATTERN = re.compile(r"^[A-Za-z0-9_-]+$")


def recipe_status(path: Path) -> str:
    """What is at this path: nothing, a taught recipe, or a hand written one.

    The distinction sets how strong the warning shown to the operator is, not the
    behaviour (a backup is taken in both cases). The reason a hand written file weighs
    more is concrete: `config/parts/plate.yaml` is the reference of the scenario and
    has a `simulation` section that teaching does not produce (the header written by
    `write` says so itself). Writing a taught recipe over it silently deletes that
    section and `app/scenario.py` no longer runs.

    An unreadable file counts as hand written: in doubt the heavier side is chosen.
    """
    path = Path(path)
    if not path.exists():
        return RECIPE_ABSENT
    try:
        first_line = path.read_text(encoding="utf-8").lstrip().splitlines()[0]
    except (OSError, UnicodeDecodeError, IndexError):
        return RECIPE_HAND_WRITTEN
    return RECIPE_TAUGHT if first_line.startswith(GENERATED_MARKER) else RECIPE_HAND_WRITTEN


def backup_path(path: Path) -> Path:
    """Where the old version goes before overwriting: `<name>.yaml.bak`."""
    path = Path(path)
    return path.with_name(path.name + ".bak")


def to_recipe(declaration: Declaration, result: MeasurementResult) -> dict[str, Any]:
    """Turns the measurement result into a part recipe; delegates to `vision/teaching.py`."""
    return teaching_logic.to_recipe(
        declaration.name, result.teaching, _logic_declaration(declaration), dict(declaration.kinds)
    )


def write(
    path: Path,
    recipe: dict,
    result: teaching_logic.TeachingResult,
    overwrite: bool = False,
) -> Path:
    """Writes the recipe to disk; the header records where each number came from.

    Someone looking at this file six months later has to know how far to trust each
    number. Measured positions are written with their spread; caliper values have no
    measure of their own, they are the operator's hand.

    An existing file is not overwritten without permission (phase 18 PR 5). Until
    2026-09-24 this function overwrote silently, and an operator typing the reference
    plate's name deleted the scenario's reference recipe irreversibly. The protection
    is here and not in presentation: there it would protect only that path, while
    three parties write (command line, interface and a third one written tomorrow).

    When permitted, a backup is taken first (`backup_path`). The taught/hand written
    distinction changes only how strong the operator warning is, not the behaviour
    here: two behaviours would mean one of them left untested.
    """
    path = Path(path)
    if path.exists():
        if not overwrite:
            raise OverwriteError(
                f"recipe already exists: {path} (status: {recipe_status(path)})"
            )
        backup = backup_path(path)
        backup.write_bytes(path.read_bytes())
        log.warning(
            _logger,
            "recipe_overwritten",
            path=str(path),
            state=recipe_status(path),
            backup=str(backup),
        )
    path.parent.mkdir(parents=True, exist_ok=True)

    body = yaml.safe_dump(
        recipe, allow_unicode=True, sort_keys=False, default_flow_style=False
    )

    spread_lines = "\n".join(
        f"#   {hole.name:<16} spread {hole.spread_m * 1000.0:6.3f} mm · worst "
        f"{hole.worst_error_m * 1000.0:6.3f} mm · seen in {hole.sightings}/{result.round_count} "
        "rounds"
        for hole in result.holes
    )

    title_text = (
        f"{GENERATED_MARKER}: generated by app/teach.py, not written by hand.\n#\n# Where each "
        "number came from "
        "(PROJECT.md §2, item 8):\n#\n#   Measured  holes.extra_holes[].center_in_part_m\n"
        f"#             {result.round_count} frames, {len(result.holes)} holes. Each position is "
        "the mean over\n#             the "
        "rounds; a single frame is noisy.\n#\n#   Declared  body.size_m · holes.diameter_m · "
        "depth_m · filled_protrusion_m\n#             holes.extra_holes[].kind · "
        "orientation_prior\n"
        "#             Measured with a caliper by the operator or taken from product\n"
        "#             data. The camera cannot provide these: plate size and hole\n#             "
        "diameter are prerequisites of detection, and the hole type is\n#             optically "
        "invisible (a pin hole and a screw hole look alike).\n#\n# Measurement quality. This is "
        f"what the mean hides; check it before trusting:\n{spread_lines}\n#\n#   Discarded "
        f"clusters: {result.rejected_clusters} (blobs "
        "not seen in most rounds; possibly a\n#   reflection or shadow, not a hole).\n#\n# 'grid' "
        "is null: the positions were measured, not derived from a grid. On a\n# real plate the "
        "holes need not lie on one.\n#\n# There is no 'simulation' section: teaching measures a "
        "real part and does\n# not invent scene decoration. Add that section by hand to simulate "
        "it.\n\n"
    )
    path.write_text(title_text + body, encoding="utf-8")
    return path


def output_path(name: str) -> Path:
    """Default location of the recipe: config/parts/<name>.yaml.

    The name is validated here so that there is a single gate. It goes straight into
    the file path, and unvalidated, `../` could target any file under config/.
    """
    if not NAME_PATTERN.match(str(name)):
        raise InvalidNameError(
            f"a part name may contain letters, digits, underscores and hyphens: {name!r}"
        )
    return settings.CONFIG_ROOT / "parts" / f"{name}.yaml"


# --- internal helpers ----------------------------------------------------


def _rejected(
    reason: str,
    raw: Optional[teaching_logic.TeachingResult] = None,
    plate_poses: tuple[Pose, ...] = (),
) -> MeasurementResult:
    return MeasurementResult(
        accepted=False,
        reason=reason,
        teaching=raw
        if raw is not None
        else teaching_logic.TeachingResult(valid=False, reason=reason),
        plate_poses=plate_poses,
    )


def _apply_thresholds(
    raw: teaching_logic.TeachingResult, vision_cfg: dict
) -> tuple[bool, str]:
    """Acceptance checks of teaching; if they fail the recipe is not written."""
    thresholds = settings.get(vision_cfg, "teaching.thresholds")

    min_holes = int(settings.get(thresholds, "min_holes"))
    if len(raw.holes) < min_holes:
        log.error(
            _logger,
            "teaching_rejected",
            reason=teaching_logic.REASON_NO_HOLES,
            found=len(raw.holes),
            minimum_value=min_holes,
        )
        return False, teaching_logic.REASON_NO_HOLES

    max_spread_mm = float(settings.get(thresholds, "max_spread_mm"))
    measured_spread_mm = raw.max_spread_m * 1000.0
    if measured_spread_mm > max_spread_mm:
        log.error(
            _logger,
            "teaching_rejected",
            reason=teaching_logic.REASON_SPREAD_TOO_LARGE,
            measured_mm=round(measured_spread_mm, 4),
            limit_mm=max_spread_mm,
        )
        return False, teaching_logic.REASON_SPREAD_TOO_LARGE

    return True, REASON_OK


def _diameter_warnings(
    raw: teaching_logic.TeachingResult, declaration: Declaration, vision_cfg: dict
) -> tuple[DiameterWarning, ...]:
    """Cross check: does the measured diameter match the operator's caliper value."""
    limit_mm = float(
        settings.get(vision_cfg, "teaching.thresholds.max_diameter_difference_mm")
    )
    warnings: list[DiameterWarning] = []
    for hole in raw.holes:
        difference_mm = abs(hole.measured_diameter_m - declaration.diameter_m) * 1000.0
        if difference_mm > limit_mm:
            warning = DiameterWarning(
                hole=hole.name,
                measured_mm=round(hole.measured_diameter_m * 1000.0, 3),
                declared_mm=round(declaration.diameter_m * 1000.0, 3),
                limit_mm=limit_mm,
            )
            log.warning(
                _logger,
                "diameter_differs_from_declared",
                hole=warning.hole,
                measured_mm=warning.measured_mm,
                declared_mm=warning.declared_mm,
                limit_mm=warning.limit_mm,
            )
            warnings.append(warning)
    return tuple(warnings)


def _logic_declaration(declaration: Declaration) -> dict[str, Any]:
    """The dictionary form `vision/teaching.py` expects."""
    return {
        "size_m": list(declaration.size_m),
        "diameter_m": declaration.diameter_m,
        "depth_m": declaration.depth_m,
        "filled_protrusion_m": declaration.filled_protrusion_m,
        "default_kind": declaration.default_kind,
        "yaw_range_rad": (
            None if declaration.yaw_range_rad is None else list(declaration.yaw_range_rad)
        ),
        "kind_assignments": dict(declaration.kind_assignments),
        "kinds": dict(declaration.kinds),
    }


def _notify(
    progress: Optional[Progress], stage: str, completed_count: int, total: int
) -> None:
    if progress is not None:
        progress(stage, completed_count, total)
