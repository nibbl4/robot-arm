"""Placing parts into the simulated scene.

The driver does not know this module. One of the forbidden patterns in
PROJECT.md §4 is "robot code knowing the part": PyBulletDriver does not know
which product is being processed, it only builds the cell furniture (ground,
table). The part belongs here.

The module does two things:
  1. generates the body procedurally from a config/parts/*.yaml recipe
  2. puts the part at a random pose and reports the true hole positions

The second is the basis of measurement: the difference between a hole found by
the detector and the true hole returned here is the primary success criterion
in PROJECT.md §3. These values are for testing and measurement only; the
detector never looks at them.
"""

from __future__ import annotations

import logging
import random
from dataclasses import dataclass
from typing import Any, Optional, Sequence

import numpy as np
import pybullet as pb
from pybullet_utils import bullet_client

from common import calibration, log, settings
from common import part_model as part_model_module
from common.part_model import HoleModel, PartModel
from driver.base import DriverError, Pose
from kinematics import frames

_logger = logging.getLogger(__name__)

STATE_EMPTY = "empty"
STATE_FILLED = "filled"


@dataclass(frozen=True)
class Hole:
    """The true (ground truth) description of one hole.

    center_pose_in_world: centre of the hole mouth, on the top face of the plate.
        The tip descends onto this point and the error is measured against it.
    center_pose_in_part: the same point in the part frame. It does not change
        wherever the part is put; combined with the plate pose the detector has to
        find, it gives the world coordinate.
    kind: screw | pin | through. Comes from the model. The detector cannot produce
        it (they look the same optically); it is assigned by matching. It is kept
        here as a true value so that the correctness of identity assignment can be
        measured.
    state: empty | filled
    row/col: set for holes from the grid, None for extra holes.
    """

    name: str
    row: Optional[int]
    col: Optional[int]
    center_pose_in_world: Pose
    center_pose_in_part: Pose
    diameter_m: float
    kind: str
    state: str


DEFECT_NOT_DRILLED = "not_drilled"
DEFECT_SHIFTED = "shifted"  # value: shift along the part x axis in metres
DEFECT_OVERSIZED = "oversized"  # value: radius multiplier


def _read_defects(
    records: Sequence[dict[str, Any]],
) -> dict[tuple[int, int], tuple[str, float]]:
    """[{row_col: [r, c], type: ..., value: ...}] -> {(r, c): (type, value)}."""
    result: dict[tuple[int, int], tuple[str, float]] = {}
    for record in records:
        defect_type = str(record["type"])
        if defect_type not in (DEFECT_NOT_DRILLED, DEFECT_SHIFTED, DEFECT_OVERSIZED):
            raise ValueError(f"unknown defect type: {defect_type}")
        row, col = record["row_col"]
        result[(int(row), int(col))] = (defect_type, float(record.get("value", 0.0)))
    return result


class PartScene:
    """Puts the part into the simulation and reports the true positions."""

    def __init__(
        self,
        part_cfg: dict[str, Any],
        cell_cfg: dict[str, Any],
        client: bullet_client.BulletClient,
    ) -> None:
        # Two separate settings are read and not mixed:
        #   part_cfg  physical facts of the part plus the simulation.* drawing block
        #   cell_cfg  height of the work surface (a fact of the cell, not of the
        #             part; the same plate can go on another table)
        self._cfg = part_cfg
        self._cell_cfg = cell_cfg
        self._client = client
        # The model is read in one place (common/part_model.py), and the matcher
        # and task layer see the same one. The scene only adds the sim specific
        # true values (state, world pose) on top.
        self._model = part_model_module.load(part_cfg)
        self._filled_set = {
            (int(row), int(col))
            for row, col in settings.if_present(
                part_cfg, "simulation.holes.filled_ones", []
            )
        }
        # Deliberate defects: test data the quality check has to catch. Like the
        # filled holes it belongs to the simulation only; in a real cell the part
        # brings the defect, we do not draw it.
        self._defects = _read_defects(
            settings.if_present(part_cfg, "simulation.defects", []) or []
        )
        self._body_id: Optional[int] = None
        self._part_pose_in_world: Optional[Pose] = None
        self._holes: list[Hole] = []

        # The generator is created once. If it were reseeded on every place()
        # call, the part would go to the same spot each time, and a measurement
        # running a hundred rounds would measure one placement a hundred times.
        # Since the seed is given here, repeatability is kept: the same seed
        # produces the same sequence.
        self._picker = random.Random(
            settings.if_present(part_cfg, "simulation.placement.seed")
        )

    # --- sim settings ----------------------------------------------------

    def _sim_setting(self, path: str):
        """The recipe's simulation.* field, or the cell default.

        A taught recipe has no such block, and that is correct: teaching measures a
        real part, it does not produce scene decoration (vision/teaching.py). An
        operator cannot measure colour or mass with a caliper.

        But while the block was read as required, a taught recipe could not be made
        part of the scene: all six fields raised SettingsError and the operator had to
        edit YAML by hand, which plainly contradicts the "operator who does not
        program" condition of §2 item 8.

        Keeping the defaults in the cell is deliberate: they are knowledge of the
        simulator, not of the part. So is the touring envelope: where the arm can reach
        is a fact of the cell, not of the plate. The numbers are not buried in code; if
        missing, cell.yaml gives SettingsError, there is no silent default.
        """
        value = settings.if_present(self._cfg, f"simulation.{path}")
        if value is not None:
            return value
        return settings.get(
            self._cell_cfg, f"cell.part.simulation_defaults.{path}"
        )

    def set_defects(
        self,
        filled_ones: Sequence[tuple[int, int]],
        defects: Sequence[dict[str, Any]] = (),
    ) -> None:
        """Which holes the next `place()` draws filled or defective.

        For measurement tools: builds a defective part without editing the recipe file.
        The true positions (`holes()`) stay where the recipe has them; a defect only
        changes the drawing, so the scene never tells the detector about it.
        """
        self._filled_set = {(int(r), int(c)) for r, c in filled_ones}
        self._defects = _read_defects(defects)

    # --- setup -----------------------------------------------------------

    def place(self, pose_in_world: Optional[Pose] = None) -> Pose:
        """Puts the part into the scene and returns its pose in the world frame.

        Without a pose, one is chosen at random from the ranges in settings: this is
        the part being put on the table by hand, differently each time. Calling again
        removes the previous body.
        """
        self.remove_part()

        self._part_pose_in_world = pose_in_world or self._random_pose()
        self._body_id = self._make_body(self._part_pose_in_world)
        self._holes = self._make_holes(self._part_pose_in_world)

        log.event(
            _logger,
            "part_placed",
            name=settings.get(self._cfg, "part.name"),
            position_m=self._part_pose_in_world.position_m,
            hole_count=len(self._holes),
            empty_hole=len(self.empty_holes()),
        )
        return self._part_pose_in_world

    def remove_part(self) -> None:
        """Removes the part from the scene. Not an error if none is there."""
        if self._body_id is not None:
            self._client.removeBody(self._body_id)
            self._body_id = None
        self._part_pose_in_world = None
        self._holes = []

    # --- true values (for measurement) ------------------------------------

    def part_pose_in_world(self) -> Pose:
        """The true pose of the part, compared with the pose the detector found."""
        if self._part_pose_in_world is None:
            raise DriverError("the part has not been placed yet")
        return self._part_pose_in_world

    def model(self) -> PartModel:
        """The part recipe, the model the matcher fits.

        This is not a true value: it is known in production too (it comes from the
        recipe file), so giving it to the detection pipeline is legitimate. The true
        values are holes() and part_pose_in_world().
        """
        return self._model

    def holes(self) -> tuple[Hole, ...]:
        """True description of all holes."""
        return tuple(self._holes)

    def empty_holes(self) -> tuple[Hole, ...]:
        """Holes the arm is expected to visit."""
        return tuple(hole for hole in self._holes if hole.state == STATE_EMPTY)

    # --- generation ------------------------------------------------------

    def _random_pose(self) -> Pose:
        """Picks a placement from the ranges in settings.

        Successive calls give different placements; with a fixed seed the sequence is
        repeatable. The plate sits on the surface, and z is derived from the thickness,
        not written a second time in settings.
        """
        picker = self._picker

        x_min, x_max = self._sim_setting("placement.random.x_range_m")
        y_min, y_max = self._sim_setting("placement.random.y_range_m")
        # The yaw range is knowledge of the part, not of the placement (feed
        # direction), and the matcher uses the same range as its prior. If the same
        # number lived in two places, one would be updated and the other forgotten,
        # and the measurement would silently become meaningless.
        yaw_min, yaw_max = settings.get(self._cfg, "part.orientation_prior.yaw_range_rad")

        return Pose.from_rpy(
            [
                picker.uniform(float(x_min), float(x_max)),
                picker.uniform(float(y_min), float(y_max)),
                self._center_height_m(),
            ],
            [0.0, 0.0, picker.uniform(float(yaw_min), float(yaw_max))],
        )

    def _make_body(self, pose_in_world: Pose) -> int:
        half_size = [
            dimension / 2.0 for dimension in settings.get(self._cfg, "part.body.size_m")
        ]
        collision = self._client.createCollisionShape(pb.GEOM_BOX, halfExtents=half_size)
        visual = self._client.createVisualShape(
            pb.GEOM_BOX,
            halfExtents=half_size,
            rgbaColor=self._sim_setting("body.color_rgba"),
        )

        # Holes and screw heads are child shapes of the body; placed as one body,
        # they move together when the part moves.
        child_visuals, child_positions = self._hole_visuals()

        return self._client.createMultiBody(
            baseMass=float(self._sim_setting("body.mass_kg")),
            baseCollisionShapeIndex=collision,
            baseVisualShapeIndex=visual,
            basePosition=pose_in_world.position_m,
            baseOrientation=pose_in_world.orientation_quat,
            linkMasses=[0.0] * len(child_visuals),
            linkCollisionShapeIndices=[-1] * len(child_visuals),
            linkVisualShapeIndices=child_visuals,
            linkPositions=child_positions,
            linkOrientations=[(0.0, 0.0, 0.0, 1.0)] * len(child_visuals),
            linkInertialFramePositions=[(0.0, 0.0, 0.0)] * len(child_visuals),
            linkInertialFrameOrientations=[(0.0, 0.0, 0.0, 1.0)] * len(child_visuals),
            linkParentIndices=[0] * len(child_visuals),
            linkJointTypes=[pb.JOINT_FIXED] * len(child_visuals),
            linkJointAxis=[(0.0, 0.0, 0.0)] * len(child_visuals),
        )

    def _hole_visuals(self) -> tuple[list[int], list[tuple[float, float, float]]]:
        """Produces a visual shape and its place in the part frame for each hole.

        Empty hole: a dark cylinder sunk into the surface (looks like a hole mouth).
        Filled hole: a light cylinder sticking out of the surface (a screw head).

        Note that a pin hole and a screw hole are drawn the same. This is deliberate:
        in reality they cannot be told apart optically either; what separates them is
        the part model, not the image. Had the scene drawn them in different colours,
        the detector would get a clue that does not exist in real life, and we would be
        fooling identity assignment instead of testing it.
        """
        depth = float(settings.get(self._cfg, "part.holes.depth_m"))
        protrusion = float(settings.get(self._cfg, "part.holes.filled_protrusion_m"))
        empty_color = self._sim_setting("holes.color_rgba")
        filled_color = self._sim_setting("holes.filled_color_rgba")
        top_surface_z = self._body_thickness_m() / 2.0

        visuals: list[int] = []
        positions: list[tuple[float, float, float]] = []
        for recipe in self._model.holes:
            filled = self._state(recipe) == STATE_FILLED
            height = protrusion if filled else depth
            defect = self._defects.get((recipe.row, recipe.col))
            radius = recipe.diameter_m / 2.0
            color = filled_color if filled else empty_color
            shift_x = 0.0
            if defect is not None:
                defect_type, value = defect
                if defect_type == DEFECT_NOT_DRILLED:
                    # The hole was never drilled. A full size cylinder in body colour was
                    # tried: shading left a dark ring on the surface and the detector saw
                    # half a hole (measured, 8.3 mm, 'defective'). The child shape list has
                    # to stay aligned, so the shape remains, at a thousandth of the radius.
                    color = self._sim_setting("body.color_rgba")
                    filled = False
                    height = depth
                    radius *= 0.001
                elif defect_type == DEFECT_OVERSIZED:
                    radius *= value
                elif defect_type == DEFECT_SHIFTED:
                    shift_x = value
            visuals.append(
                self._client.createVisualShape(
                    pb.GEOM_CYLINDER,
                    radius=radius,
                    length=height,
                    rgbaColor=color,
                )
            )
            # An empty hole is sunk below the surface, a filled one sticks out.
            center_z = top_surface_z + (height / 2.0 if filled else -height / 2.0)
            positions.append(
                (
                    recipe.center_xy_in_part_m[0] + shift_x,
                    recipe.center_xy_in_part_m[1],
                    center_z,
                )
            )
        return visuals, positions

    def _make_holes(self, part_pose_in_world: Pose) -> list[Hole]:
        """Computes the true positions of the holes.

        The hole mouth is on the top face of the plate, where the tip descends. The
        orientation is that of the part: the hole axis is the plate normal.
        """
        top_surface_z = self._body_thickness_m() / 2.0

        holes: list[Hole] = []
        for recipe in self._model.holes:
            center_pose_in_part = Pose(
                position_m=(
                    recipe.center_xy_in_part_m[0],
                    recipe.center_xy_in_part_m[1],
                    top_surface_z,
                ),
                orientation_quat=(0.0, 0.0, 0.0, 1.0),
            )
            holes.append(
                Hole(
                    name=recipe.name,
                    row=recipe.row,
                    col=recipe.col,
                    center_pose_in_world=frames.compose(
                        part_pose_in_world, center_pose_in_part
                    ),
                    center_pose_in_part=center_pose_in_part,
                    diameter_m=recipe.diameter_m,
                    kind=recipe.kind,
                    state=self._state(recipe),
                )
            )
        return holes

    def _state(self, hole: HoleModel) -> str:
        """True state of a hole in the sim: empty | filled.

        The state does not belong to the model and is deliberately not kept there: in
        real production which hole is filled is not known beforehand, it comes from the
        image. simulation.holes.filled_ones is test data of the scene and has no
        counterpart in a real cell, much like teleporting the part. That is why it
        lives in the simulation.* block of the part recipe.
        """
        if hole.row is None or hole.col is None:
            return STATE_EMPTY
        return STATE_FILLED if (hole.row, hole.col) in self._filled_set else STATE_EMPTY

    # --- small helpers ---------------------------------------------------

    def _body_thickness_m(self) -> float:
        return float(settings.get(self._cfg, "part.body.size_m")[2])

    def _center_height_m(self) -> float:
        """World z of the plate centre: work surface plus half thickness.

        The surface height comes from the cell settings, not the part recipe: the same
        plate can go on a table of another height. The detector intersects the ray with
        the plane read from the same key (vision/plate_detector.py); the number lives
        in one place, so the two cannot diverge.
        """
        surface = float(
            settings.get(self._cell_cfg, "cell.work_surface_height_m")
        )
        return surface + self._body_thickness_m() / 2.0

    def top_surface_height_m(self) -> float:
        """World z of the top face of the plate.

        This is the plane the ray is intersected with in pixel to world projection
        (vision/projection.py). Derived from settings, not a constant in code.
        """
        return self._center_height_m() + self._body_thickness_m() / 2.0


class Chessboard:
    """Puts the calibration target into the simulation (simulation only).

    In a real cell the operator puts a printed board on the table; there is no
    software counterpart. `app/calibrate_intrinsics.py` runs the same code in both
    environments: grab a frame, find the corners, pass them to
    cv2.calibrateCamera. The only difference is where the board comes from.

    The board is made of a white base with dark squares on top. No texture file is
    used: procedural generation guarantees that the square size matches the metre
    value in the settings file exactly. With a texture the real square size would
    depend on the texture scale, and the reference length of the calibration could
    be silently wrong; in calibration a scale error is directly a distance error.
    """

    def __init__(
        self,
        calibration_cfg: dict[str, Any],
        client: bullet_client.BulletClient,
    ) -> None:
        self._cfg = calibration_cfg
        self._client = client
        self._body_id_of: Optional[int] = None

        inner_corners = settings.get(calibration_cfg, "inner_corners")
        self._inner_corners = (int(inner_corners[0]), int(inner_corners[1]))
        self._square_m = float(settings.get(calibration_cfg, "square_m"))
        # The inner corner count is one less than the square count: 9x6 = 10x7.
        self._square_count = (self._inner_corners[0] + 1, self._inner_corners[1] + 1)

    # --- interface -------------------------------------------------------

    def inner_corners(self) -> tuple[int, int]:
        """The (col, row) inner corner count that cv2.findChessboardCorners expects."""
        return self._inner_corners

    def square_m(self) -> float:
        return self._square_m

    def object_points(self) -> np.ndarray:
        """3D positions of the inner corners in the board frame (z = 0).

        The computation is in common/calibration.py: a real cell has no board object
        (the operator puts it on the table) and the measurement tools take the same
        numbers from there. Two copies could diverge, and the result would be an error
        of the order of metres (see the note in that file).
        """
        return calibration.object_points(self._cfg)

    def place(self, pose_in_world: Pose) -> Pose:
        """Puts the board into the scene. Calling again removes the previous one."""
        self.remove_part()

        width_m = self._square_count[0] * self._square_m
        height_m = self._square_count[1] * self._square_m
        thickness_m = float(settings.get(self._cfg, "base_thickness_m"))

        base = self._client.createVisualShape(
            pb.GEOM_BOX,
            halfExtents=[width_m / 2.0, height_m / 2.0, thickness_m / 2.0],
            rgbaColor=settings.get(self._cfg, "light_color_rgba"),
        )
        visuals, positions = self._square_visuals(width_m, height_m, thickness_m)

        self._body_id_of = self._client.createMultiBody(
            baseMass=0.0,
            baseCollisionShapeIndex=-1,
            baseVisualShapeIndex=base,
            basePosition=pose_in_world.position_m,
            baseOrientation=pose_in_world.orientation_quat,
            linkMasses=[0.0] * len(visuals),
            linkCollisionShapeIndices=[-1] * len(visuals),
            linkVisualShapeIndices=visuals,
            linkPositions=positions,
            linkOrientations=[(0.0, 0.0, 0.0, 1.0)] * len(visuals),
            linkInertialFramePositions=[(0.0, 0.0, 0.0)] * len(visuals),
            linkInertialFrameOrientations=[(0.0, 0.0, 0.0, 1.0)] * len(visuals),
            linkParentIndices=[0] * len(visuals),
            linkJointTypes=[pb.JOINT_FIXED] * len(visuals),
            linkJointAxis=[(0.0, 0.0, 0.0)] * len(visuals),
        )
        log.event(
            _logger,
            "calibration_target_placed",
            inner_corners=list(self._inner_corners),
            square_m=self._square_m,
            position_m=pose_in_world.position_m,
        )
        return pose_in_world

    def remove_part(self) -> None:
        if self._body_id_of is not None:
            self._client.removeBody(self._body_id_of)
            self._body_id_of = None

    # --- generation ------------------------------------------------------

    def _square_visuals(
        self, width_m: float, height_m: float, thickness_m: float
    ) -> tuple[list[int], list[tuple[float, float, float]]]:
        """Dark squares sit on the base in a checkerboard pattern."""
        dark_color = settings.get(self._cfg, "dark_color_rgba")
        relief = float(settings.get(self._cfg, "square_relief_m"))

        visuals: list[int] = []
        positions: list[tuple[float, float, float]] = []
        for col in range(self._square_count[0]):
            for row in range(self._square_count[1]):
                if (col + row) % 2 == 0:
                    continue
                visuals.append(
                    self._client.createVisualShape(
                        pb.GEOM_BOX,
                        halfExtents=[
                            self._square_m / 2.0,
                            self._square_m / 2.0,
                            relief / 2.0,
                        ],
                        rgbaColor=dark_color,
                    )
                )
                positions.append(
                    (
                        (col + 0.5) * self._square_m - width_m / 2.0,
                        (row + 0.5) * self._square_m - height_m / 2.0,
                        (thickness_m + relief) / 2.0,
                    )
                )
        return visuals, positions
