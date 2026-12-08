"""Whether the cell layout still satisfies its own design rule (phase 10).

The constraint this file protects was found by measuring, and when it was found its
margin was 0.168 mm, 0.8% of the requested clearance:

    guaranteed worst clearance of the plate placement envelope   20.168 mm
    clearance the design asks for (body_plate_clearance_m)       20.000 mm

So the layout satisfies the rule, but right at its edge. The four numbers deciding
the constraint live in three separate files and until now none checked another:

    config/parts/*.yaml     simulation.placement.random.x/y_range_m
    config/parts/*.yaml     part.body.size_m
    config/parts/*.yaml     part.orientation_prior.yaw_range_rad
    config/arm_design.yaml  design.placement.body_radius_m
                            design.placement.body_plate_clearance_m

When any of these moves (a bigger plate, a wider feed direction range, an envelope
closer to the base, a thicker pedestal) the plate goes into the pedestal column.
Nothing blows up: in sim the plate passes through the column (there is no collision
check), in a real cell the operator physically cannot put the plate there and the
system cannot say why.

Why the 100 round measurement is not enough and this test is also needed:
app/measure_collision.py measured the narrowest clearance over 100 rounds as
+22.124 mm. That number is chance: the worst of the random numbers drawn in those
rounds. The guarantee of the envelope is a separate question and is answered
analytically as here, independent of the draw.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from common import settings

# The envelope is swept in a continuous space; the grid step count was chosen
# generous so that the minimum sought does not slip through the grid. Measured: the
# difference between 61x91x51 and 121x181x101 is under 0.001 mm, so the result is
# not sensitive to grid density.
_GRID_X = 61
_GRID_Y = 91
_GRID_YAW = 51

# The heights have to be the same number; the tolerance only leaves room for the
# floating point noise of the decimal notation in YAML.
_HEIGHT_TOLERANCE_M = 1e-9


@pytest.fixture(scope="module")
def cell_cfg() -> dict:
    return settings.load("cell.yaml")


@pytest.fixture(scope="module")
def design_cfg() -> dict:
    return settings.load("arm_design.yaml")


@pytest.fixture(scope="module")
def part_cfg(cell_cfg: dict) -> dict:
    """The part actually put in the scene.

    The name is not written by hand: the cell says which part is placed (the lesson
    of phase 8, where contradicting recipes brought down 17 tests).
    """
    return settings.load(str(settings.get(cell_cfg, "cell.part.definition_file")))


def _distance_to_box_m(
    center_xy_m: tuple[float, float],
    yaw_rad: float,
    half_size_m: np.ndarray,
) -> float:
    """Horizontal distance of the pedestal axis (origin) to the given rectangle.

    The point is taken into the box's own frame, clipped to the box and the distance
    measured: the closed form of the distance to a rotated rectangle.
    """
    cosine, sinus = math.cos(yaw_rad), math.sin(yaw_rad)
    rotation_matrix = np.array([[cosine, -sinus], [sinus, cosine]])
    local = rotation_matrix.T @ (-np.asarray(center_xy_m, dtype=float))
    return float(np.linalg.norm(local - np.clip(local, -half_size_m, half_size_m)))


def _envelope_tightest_clearance_m(part_cfg: dict, design_cfg: dict) -> tuple[float, dict]:
    """Narrowest clearance to the pedestal column over every placement the plate can take."""
    x_range = settings.get(part_cfg, "simulation.placement.random.x_range_m")
    y_range = settings.get(part_cfg, "simulation.placement.random.y_range_m")
    yaw_range = settings.get(part_cfg, "part.orientation_prior.yaw_range_rad")
    size = settings.get(part_cfg, "part.body.size_m")
    half = np.array([float(size[0]) / 2.0, float(size[1]) / 2.0])
    pedestal_radius_m = float(settings.get(design_cfg, "design.body.pedestal_radius_m"))

    tightest_m = float("inf")
    worst: dict = {}
    for x_m in np.linspace(float(x_range[0]), float(x_range[1]), _GRID_X):
        for y_m in np.linspace(float(y_range[0]), float(y_range[1]), _GRID_Y):
            for yaw_rad in np.linspace(
                float(yaw_range[0]), float(yaw_range[1]), _GRID_YAW
            ):
                clearance_m = _distance_to_box_m((x_m, y_m), yaw_rad, half) - pedestal_radius_m
                if clearance_m < tightest_m:
                    tightest_m = clearance_m
                    worst = {"x_m": x_m, "y_m": y_m, "yaw_rad": yaw_rad}
    return tightest_m, worst


def test_plate_envelope_stays_off_pedestal_column(part_cfg: dict, design_cfg: dict) -> None:
    """No placement of the plate may cut the pedestal column.

    This is the coarse constraint that comes before whether the margin is met: with
    negative clearance the plate physically cannot be put there.
    """
    tightest_m, worst = _envelope_tightest_clearance_m(part_cfg, design_cfg)
    assert tightest_m > 0.0, (
        f"the plate placement envelope cuts the pedestal column: {tightest_m * 1000:.3f} mm, "
        f"worst placement {worst}"
    )


def test_plate_envelope_keeps_design_margin(
    part_cfg: dict, design_cfg: dict
) -> None:
    """At every point of the envelope clearance >= body_plate_clearance_m.

    Measured (2026-09-05): 20.168 mm, requested 20.000 mm, margin 0.168 mm. The
    threshold is not fitted to the measurement here: the rule itself is read from the
    design file. If the rule changes the test changes with it; if the envelope
    changes the test fails. The two drifting apart is exactly what is to be
    prevented.
    """
    required_margin_m = float(
        settings.get(design_cfg, "design.placement.body_plate_clearance_m")
    )
    tightest_m, worst = _envelope_tightest_clearance_m(part_cfg, design_cfg)
    assert tightest_m >= required_margin_m, (
        "the plate envelope does not keep the margin the design asks for: "
        f"{tightest_m * 1000:.3f} mm < {required_margin_m * 1000:.3f} mm, worst "
        f"placement {worst}"
    )


def test_envelope_stays_on_table(part_cfg: dict, cell_cfg: dict) -> None:
    """The plate may not overhang the table in any placement.

    If it overhangs it falls to the floor in a real cell; in simulation it hangs in
    the air and nobody notices (the table also works as a purely visual box).
    """
    x_range = settings.get(part_cfg, "simulation.placement.random.x_range_m")
    y_range = settings.get(part_cfg, "simulation.placement.random.y_range_m")
    size = settings.get(part_cfg, "part.body.size_m")
    # Since yaw is free the widest spread is the half diagonal; it is independent of
    # yaw and a bound that is always on the safe side.
    half_diagonal_m = math.hypot(float(size[0]), float(size[1])) / 2.0

    table_surface = _table_box(cell_cfg)
    table_center = settings.get(settings.get(table_surface, "pose_in_world"), "position_m")
    table_size = settings.get(table_surface, "size_m")

    for axis, interval in ((0, x_range), (1, y_range)):
        part_farthest_m = max(
            abs(float(interval[0]) - float(table_center[axis])),
            abs(float(interval[1]) - float(table_center[axis])),
        ) + half_diagonal_m
        table_half_m = float(table_size[axis]) / 2.0
        assert part_farthest_m <= table_half_m, (
            f"the plate envelope overflows the table (axis {axis}): {part_farthest_m * 1000:.1f} "
            f"mm > {table_half_m * 1000:.1f} mm"
        )


def test_robot_base_at_work_surface_height(cell_cfg: dict) -> None:
    """Robot base z, work surface and table top must be the same number.

    The same height lives in three places:
        cell.work_surface_height_m               the explicit value
        table box position_m[2] + size_m[2]/2    derived from geometry
        cell.robot_base_in_world.position_m[2]   where the robot is bolted

    tests/test_detector.py tied the first two; the third was free. If they drift
    apart nothing blows up and the fault is silent: the robot is mounted inside the
    table or in the air, the arm stands that much closer to or farther from all
    targets, and all the error measurements of §3 shift.

    Mounting the robot on the work surface is a measured decision of phase 8
    (cell.yaml: reaching 0.988 m from the floor versus 0.376 m from the surface).
    """
    surface_m = float(settings.get(cell_cfg, "cell.work_surface_height_m"))
    base_m = float(
        settings.get(settings.get(cell_cfg, "cell.robot_base_in_world"), "position_m")[2]
    )
    table_surface = _table_box(cell_cfg)
    table_top_m = float(
        settings.get(settings.get(table_surface, "pose_in_world"), "position_m")[2]
    ) + float(settings.get(table_surface, "size_m")[2]) / 2.0

    assert abs(base_m - surface_m) <= _HEIGHT_TOLERANCE_M, (
        f"robot base is not on the work surface: {base_m} != {surface_m}"
    )
    assert abs(base_m - table_top_m) <= _HEIGHT_TOLERANCE_M, (
        f"robot base is not on the top face of the table: {base_m} != {table_top_m}"
    )


def _table_box(cell_cfg: dict) -> dict:
    tables = [
        box
        for box in settings.if_present(cell_cfg, "cell.boxes", [])
        if settings.get(box, "name") == "table"
    ]
    assert len(tables) == 1, "the cell is expected to have exactly one 'table' box"
    return tables[0]


# --- camera bracket: the same number in three files (phase 10, step 1c) ---


def test_bracket_radius_matches_urdf_and_camera_offset(
    cell_cfg: dict, design_cfg: dict
) -> None:
    """The camera's lateral offset and the design radius of the bracket must be the same number.

    They live in two files, and until 2026-09-06 neither checked the other:

        config/cell.yaml        camera.on_tip.offset_in_flange_frame.position_m
        config/arm_design.yaml  design.camera_bracket.lateral_radius_m

    The bracket is now a link of the URDF (kinematics/generate_urdf.py) and takes its
    position from the second; the code computing the camera pose
    (sim/pybullet_camera.py) takes it from the first. If they drift apart the camera
    is in one place in the model and the collision body in another, and nothing blows
    up: the hand-eye calibration verifies a number that is consistent in itself and
    unrelated to the real mounting, and the bracket clearance measurements measure a
    geometry that does not exist.

    The y and z components are tied too: the bracket is beside the tool axis (+x
    only) and on the flange face (z=0). The generator assumes this arrangement when
    writing the joint origin as [radius, 0, 0].
    """
    offset = settings.get(cell_cfg, "camera.on_tip.offset_in_flange_frame")
    position = [float(v) for v in settings.get(offset, "position_m")]
    radius = float(settings.get(design_cfg, "design.camera_bracket.lateral_radius_m"))

    assert position[0] == pytest.approx(radius, abs=1e-12), (
        f"camera offset {position[0]} m, bracket design radius {radius} m: the bracket in the "
        "URDF and the "
        "camera position have diverged"
    )
    assert position[1:] == pytest.approx([0.0, 0.0], abs=1e-12)
    assert [float(v) for v in settings.get(offset, "rpy_rad")] == pytest.approx(
        [0.0, 0.0, 0.0], abs=1e-12
    )


def test_camera_setback_consistent_with_tool_length(
    cell_cfg: dict, design_cfg: dict
) -> None:
    """`axial_setback_m` must equal the TCP offset of the tool.

    The camera is on the flange face (the test above) and the tool extends
    `tip_offset.position_m[2]` forward of the flange, so the camera is exactly that
    far behind the TCP. The design derivation (app/derive_design.py, tcp_cloud)
    places the scan points with this number: if they drift apart the arm looks at the
    plate from the wrong distance at the scan pose and the scale shifts, so all the
    mm/pixel numbers of §3 are silently wrong.
    """
    tool_cfg = settings.load(str(settings.get(cell_cfg, "tool.definition_file")))
    tool_length = float(settings.get(tool_cfg, "tool.tip_offset.position_m")[2])
    setback_m = float(settings.get(design_cfg, "design.camera_bracket.axial_setback_m"))
    assert setback_m == pytest.approx(tool_length, abs=1e-12), (
        f"the design assumes the camera {setback_m} m behind the TCP but the tool is "
        f"{tool_length} m long; scan "
        "distance and scale would shift"
    )
