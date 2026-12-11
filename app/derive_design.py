"""Derives the arm geometry from the task envelope: phase 8 step 8.3.

Reach is not an input but the output of this script. What is fixed is the task: the
hole pattern of the part, the operator's hand placement tolerance, the field of
view and edge margin of the camera, and the condition that the body does not hit
the plate. Link lengths and joint ranges are solved backwards from these.

Why: the figure 0.34 m had earlier been derived from the cell layout, and that
layout (robot on the floor, table 30 cm up) wanted a needlessly long arm. The same
task is done with a much shorter arm once the base is placed right; this script
measures both side by side.

Its output is written into the `arm:` section of config/arm_design.yaml.
tests/test_design.py verifies that the numbers there equal what this script
produces today, so they cannot be edited by hand and drift.

Run:  .venv/bin/python app/derive_design.py
      .venv/bin/python app/derive_design.py --part parts/plate.yaml
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path
from typing import Any, Sequence

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from common import settings  # noqa: E402
from driver.base import Pose  # noqa: E402
from kinematics.analytic import AXIS_COUNT, ArmGeometry, inverse  # noqa: E402

JOINT_NAMES = ("j1", "j2", "j3", "j4", "j5")


def _angle_difference(left_side: float, right_side: float) -> float:
    """Shortest difference between two angles, (-pi, pi]."""
    return (left_side - right_side + math.pi) % (2.0 * math.pi) - math.pi


# --- task envelope --------------------------------------------------------


def hole_envelope_m(part_cfg: dict[str, Any]) -> tuple[float, float]:
    """Half sizes (x, y) of the area the hole centres can cover.

    The hole pattern is measured, not the outer contour of the plate: what the camera
    has to see is the holes. The distinction is a measured difference: for today's
    scan_center pose, computed from the outer contour it seems not to fit the frame,
    while from the hole pattern there is 59.9 px of margin and the measured value is
    59.0 px.
    """
    grid = settings.get(part_cfg, "part.holes.grid")
    pattern_x = float(settings.get(grid, "col_spacing_m")) * (
        int(settings.get(grid, "col")) - 1
    )
    pattern_y = float(settings.get(grid, "row_spacing_m")) * (
        int(settings.get(grid, "row")) - 1
    )
    yaw = max(abs(a) for a in settings.get(part_cfg, "part.orientation_prior.yaw_range_rad"))
    travel_x, travel_y = placement_widths_m(part_cfg)
    c, s = math.cos(yaw), math.sin(yaw)
    return (
        (pattern_x * c + pattern_y * s + travel_x) / 2.0,
        (pattern_x * s + pattern_y * c + travel_y) / 2.0,
    )


def plate_envelope_half_x_m(part_cfg: dict[str, Any]) -> float:
    """Half size in x covered by the outer contour of the plate.

    This decides where the body cannot go: the camera sees holes, but the base column
    would hit the plate itself.
    """
    bx, by, _ = settings.get(part_cfg, "part.body.size_m")
    yaw = max(abs(a) for a in settings.get(part_cfg, "part.orientation_prior.yaw_range_rad"))
    travel_x, _ = placement_widths_m(part_cfg)
    return (float(bx) * math.cos(yaw) + float(by) * math.sin(yaw) + travel_x) / 2.0


def placement_widths_m(part_cfg: dict[str, Any]) -> tuple[float, float]:
    """The operator's hand placement tolerance: the width of the range, not its place.

    The place is the cell's knowledge and comes from the output of this script; the
    width is knowledge of the part/job and is an input.
    """
    rand = settings.get(part_cfg, "simulation.placement.random")
    x0, x1 = settings.get(rand, "x_range_m")
    y0, y1 = settings.get(rand, "y_range_m")
    return (abs(float(x1) - float(x0)), abs(float(y1) - float(y0)))


# --- camera ---------------------------------------------------------------


def camera_distance_m(
    half_x: float, half_y: float, cell_cfg: dict[str, Any], margin_px: float
) -> float:
    """Viewing distance needed for the whole envelope to fit in the frame with margin.

    The constraint is applied independently of camera yaw: the circumscribed radius of
    the envelope has to fit within the margin in both image axes. Reason in
    arm_design.yaml.
    """
    height = int(settings.get(cell_cfg, "camera.resolution.height"))
    fov_vertical = math.radians(float(settings.get(cell_cfg, "camera.vertical_fov_deg")))
    half_vertical = math.tan(fov_vertical / 2.0)
    usable = (height / 2.0 - margin_px) / (height / 2.0)
    return math.hypot(half_x, half_y) / (half_vertical * usable)


def scale_mm_px(distance_m: float, cell_cfg: dict[str, Any]) -> float:
    height = int(settings.get(cell_cfg, "camera.resolution.height"))
    fov_vertical = math.radians(float(settings.get(cell_cfg, "camera.vertical_fov_deg")))
    return 2.0 * distance_m * math.tan(fov_vertical / 2.0) / height * 1000.0


# --- point cloud the arm has to reach -------------------------------------


def tcp_cloud(
    half_x: float,
    half_y: float,
    camera_d: float,
    design: dict[str, Any],
    approach_m: float,
) -> list[tuple[float, float, float]]:
    """Points the TCP has to go to, relative to the envelope centre. z=0 is the plate
    surface.

    Three sets: descent (on the surface), approach (above it) and scan. The scan points
    are a circle, not one point: the camera bracket is beside the tool axis, so with
    the camera at the envelope centre the TCP is a bracket radius to the side, and where
    depends on the tool yaw. Since the yaw is not chosen yet, the whole circle is
    required.
    """
    r_lateral = float(settings.get(design, "camera_bracket.lateral_radius_m"))
    setback_m = float(settings.get(design, "camera_bracket.axial_setback_m"))
    points = []
    for sx in (-1, 0, 1):
        for sy in (-1, 0, 1):
            points.append((sx * half_x, sy * half_y, 0.0))
            points.append((sx * half_x, sy * half_y, approach_m))
    scan_z = camera_d - setback_m
    for k in range(24):
        a = 2.0 * math.pi * k / 24.0
        points.append((-r_lateral * math.cos(a), -r_lateral * math.sin(a), scan_z))
    return points


def solve_placement(
    points: Sequence[tuple[float, float, float]],
    plate_half_x: float,
    design: dict[str, Any],
) -> dict[str, float] | None:
    """Sweeps the base and finds the placement giving the shortest arm.

    Variables: horizontal distance of the base from the envelope centre (Rc) and the
    shoulder height. The constraints are physical: the base column cannot hit the
    plate, no target may be inside the dead cylinder, and every target must be within
    the reach band from the shoulder.

    Note that the point measured is not the TCP but the wrist. What the two link part
    (upper arm + forearm) has to reach is the J4 axis; the wrist link extends from there
    to the TCP. With the tool pointing straight down, the wrist point is a wrist length
    above the TCP, so further from the shoulder than the TCP. The first version missed
    this and the derived arm could not reach two points; the error was caught by the
    script's own consistency check.
    """
    r_body = float(settings.get(design, "placement.body_radius_m"))
    clearance = float(settings.get(design, "placement.body_plate_clearance_m"))
    z_base = float(settings.get(design, "placement.min_shoulder_height_m"))
    wrist = float(settings.get(design, "links.wrist_m"))
    lower = float(settings.get(design, "reach_band.lower_ratio"))
    upper = float(settings.get(design, "reach_band.upper_ratio"))

    # Tool straight down: the wrist point is a wrist length above the TCP.
    wrists = [(p[0], p[1], p[2] + wrist) for p in points]

    rc_min = plate_half_x + r_body + clearance
    best: dict[str, float] | None = None
    for i in range(0, 260):
        rc = rc_min + i * 0.002
        for j in range(0, 160):
            zs = z_base + j * 0.002
            shoulder = (-rc, 0.0, zs)
            dist_value = [math.dist(w, shoulder) for w in wrists]
            horizontal = [math.hypot(p[0] - shoulder[0], p[1] - shoulder[1]) for p in points]
            two_link = max(dist_value) / upper          # ust_kol + on_kol
            if min(dist_value) < lower * two_link:
                continue
            if min(horizontal) < r_body:
                continue
            if best is None or two_link < best["two_links_m"]:
                best = {
                    "two_links_m": two_link,
                    "reach_m": two_link + wrist,
                    "base_distance_m": rc,
                    "shoulder_height_m": zs,
                    "nearest_m": min(dist_value),
                    "farthest_m": max(dist_value),
                }
    return best


# --- splitting into links and joint ranges --------------------------------


def split_into_links(
    two_link_m: float, shoulder_height_m: float, design: dict[str, Any]
) -> ArmGeometry:
    wrist = float(settings.get(design, "links.wrist_m"))
    ratio = float(settings.get(design, "links.upper_fore_ratio"))
    step = float(settings.get(design, "links.rounding_m"))
    remaining = two_link_m
    forearm = remaining / (1.0 + ratio)
    upper_arm = remaining - forearm

    def round_to(value: float) -> float:
        return round(round(value / step) * step, 6)

    return ArmGeometry(
        pedestal_m=round_to(shoulder_height_m),
        upper_arm_m=round_to(upper_arm),
        forearm_m=round_to(forearm),
        wrist_m=round_to(wrist),
    )


def joint_ranges(
    geom: ArmGeometry,
    points: Sequence[tuple[float, float, float]],
    base_distance_m: float,
    design: dict[str, Any],
    position_margin_ratio: float = 1.0,
) -> list[tuple[float, float]]:
    """Measures the joint ranges needed to reach the whole cloud.

    For each point a target pose is built (tool straight down, yaw along the reach
    direction, the same convention skills/motion.py uses), the closed form is solved and
    the branch the arm will actually use is chosen. The limits are written with margin
    on top of this measured range; writing the limit first and fitting the measurement
    to it would be making numbers up.
    """
    margin = float(settings.get(design, "joint_margin.angle_margin_rad"))
    j5_min = float(settings.get(design, "joint_margin.j5_min_rad"))

    # Branch policy: the measurement only means something on a single branch.
    # The closed form returns four branches per target (2 base directions x 2
    # elbows). Switching branch from point to point would make the measured
    # "range" the union of two posture families and far too wide (measured: j3
    # 289 degrees instead of 86).
    #
    # Chosen: the arm reaches forward (q1 = azimuth of the target) and the elbow
    # bends one way (q3 >= 0). In the other (q3 <= 0) j2 comes out [99.5, 188.9]
    # degrees, meaning the upper arm tips behind the base: it reaches the same
    # points but sweeps the body.
    at_least = [math.inf] * AXIS_COUNT
    most = [-math.inf] * AXIS_COUNT
    unreachable_count = 0
    for px, py, pz in points:
        # The envelope centre is base_distance_m from the base in +x.
        x = px + base_distance_m
        y = py
        yaw = math.atan2(y, x)
        target = Pose.from_rpy([x, y, pz], [math.pi, 0.0, yaw])
        chosen = None
        for solution in inverse(geom, target):
            reaching_forward = abs(_angle_difference(solution[0], yaw)) < 1e-6
            if reaching_forward and solution[2] >= 0.0:
                chosen = solution
                break
        if chosen is None:
            unreachable_count += 1
            continue
        for idx, angle in enumerate(chosen):
            at_least[idx] = min(at_least[idx], angle)
            most[idx] = max(most[idx], angle)

    if unreachable_count:
        raise SystemExit(
            f"ERROR: {unreachable_count} points could not be solved on the chosen branch. The "
            "link lengths or the "
            "placement are inconsistent."
        )

    # The driver's margin is taken back. position_margin_ratio (0.98) in
    # config/robot.yaml narrows the URDF limits towards zero, so the number written
    # into the URDF is not the number actually usable. Without dividing, the
    # derived limit is silently clipped by 2% and the edge of the measured working
    # range stays outside.
    #
    # Measured, not theoretical: the `scan_side` pose wants 105.1 degrees from j4;
    # the derived URDF limit was 105.5 degrees, and clipped by 0.98 to 103.4 the
    # pose became unsolvable. The test said "scan failed: not reached" and the
    # cause appeared nowhere in the settings file.
    limits = []
    for idx in range(AXIS_COUNT):
        lower, upper = at_least[idx] - margin, most[idx] + margin
        if JOINT_NAMES[idx] == "j5":
            lower, upper = min(lower, -j5_min), max(upper, j5_min)
        limits.append(
            (round(lower / position_margin_ratio, 4), round(upper / position_margin_ratio, 4))
        )
    return limits


# --- report ---------------------------------------------------------------


def derive(
    design_cfg: dict[str, Any],
    cell_cfg: dict[str, Any],
    scenario_cfg: dict[str, Any],
    robot_cfg: dict[str, Any] | None = None,
) -> dict[str, Any]:
    design = settings.get(design_cfg, "design")
    part_cfg = settings.load(str(settings.get(design, "part_file")))
    margin_px = float(settings.get(design, "view_requirements.min_edge_margin_px"))
    approach = float(
        settings.get(scenario_cfg, "scenario.steps")[1]["at_each_target"]["approach_height_m"]
    )

    half_x, half_y = hole_envelope_m(part_cfg)
    camera_d = camera_distance_m(half_x, half_y, cell_cfg, margin_px)
    points = tcp_cloud(half_x, half_y, camera_d, design, approach)
    placement = solve_placement(points, plate_envelope_half_x_m(part_cfg), design)
    if placement is None:
        raise SystemExit("ERROR: no placement satisfies the constraints.")

    geom = split_into_links(placement["two_links_m"], placement["shoulder_height_m"], design)
    margin_ratio = (
        float(settings.get(robot_cfg, "limits.position_margin_ratio")) if robot_cfg else 1.0
    )
    limits = joint_ranges(
        geom, points, placement["base_distance_m"], design, margin_ratio
    )
    return {
        "envelope_half_m": (half_x, half_y),
        "camera_distance_m": camera_d,
        "scale_mm_px": scale_mm_px(camera_d, cell_cfg),
        "placement": placement,
        "geometry": geom,
        "limits_rad": limits,
        "approach_m": approach,
    }


def print_report(result: dict[str, Any]) -> None:
    half_x, half_y = result["envelope_half_m"]
    y = result["placement"]
    g: ArmGeometry = result["geometry"]
    print("--- task envelope ---")
    print(f"  hole envelope (half)    : {half_x*1000:.1f} x {half_y*1000:.1f} mm")
    print(f"  camera view distance    : {result['camera_distance_m']:.3f} m")
    print(f"  scale                   : {result['scale_mm_px']:.3f} mm/px")
    print("--- placement (derived) ---")
    print(f"  base -> envelope centre : {y['base_distance_m']:.3f} m")
    print(f"  shoulder height         : {y['shoulder_height_m']:.3f} m (above the work surface)")
    print(f"  shoulder -> wrist, near : {y['nearest_m']:.3f} m")
    print(f"  shoulder -> wrist, far  : {y['farthest_m']:.3f} m")
    print(
        f"  two-link band used      : {y['nearest_m'] / y['two_links_m']:.3f} .. "
        f"{y['farthest_m'] / y['two_links_m']:.3f}"
    )
    print("--- arm (derived) ---")
    print(f"  REACH                   : {g.reach_m:.3f} m")
    print(f"  pedestal (base -> J2)   : {g.pedestal_m:.3f} m")
    print(f"  upper arm (J2 -> J3)    : {g.upper_arm_m:.3f} m")
    print(f"  forearm   (J3 -> J4)    : {g.forearm_m:.3f} m")
    print(f"  wrist     (J4 -> tool0) : {g.wrist_m:.3f} m")
    print("--- joint ranges (measured + margin, driver margin added back) ---")
    for name, (lower, upper) in zip(JOINT_NAMES, result["limits_rad"]):
        print(
            f"  {name}: [{lower:+.4f}, {upper:+.4f}] rad  =  [{math.degrees(lower):+7.1f}, "
            f"{math.degrees(upper):+7.1f}] deg"
        )


def main() -> int:
    parser = argparse.ArgumentParser(description="Derive the arm geometry from the task envelope")
    parser.add_argument("--design", default="arm_design.yaml")
    parser.add_argument("--cell", default="cell.yaml")
    parser.add_argument("--scenario", default="scenarios/hole_tour.yaml")
    parser.add_argument("--robot", default="robot.yaml")
    parser.add_argument(
        "--part",
        default=None,
        help="override the part in the design file (for comparison)",
    )
    options = parser.parse_args()

    design_cfg = settings.load(options.design)
    if options.part is not None:
        design_cfg["design"]["part_file"] = options.part
        print(f"(part overridden: {options.part})")

    result = derive(
        design_cfg,
        settings.load(options.cell),
        settings.load(options.scenario),
        settings.load(options.robot),
    )
    print_report(result)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
