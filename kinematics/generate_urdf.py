"""Generator from config/arm_design.yaml to urdf/arm.urdf.

Why it is generated. docs/CODING_RULES.md: "No numeric constants in code. Every
tunable value lives in a YAML file under config/." A hand written URDF breaks
exactly that, and worse, keeps the same link length both in the URDF and in the
design file. A number kept in two places diverges sooner or later. xacro is not
an option: we do not use ROS 2.

The generated file is committed: PyBullet reads it, and making CI run the
generator on every build would be a needless dependency. What stops it being
edited by hand is tests/test_urdf.py: the committed file must be identical to
the generator's current output.

Inertias are derived, not made up. Each link is modelled as a primitive (box or
cylinder), its mass is volume times effective density and its inertia the
closed form inertia of the primitive. Motors are added as point masses and the
combined inertia follows from the parallel axis theorem. When the CAD exists in
phase 12 they will be replaced by measured values (PROJECT.md §8).

Where a motor sits is separate from the joint it drives and comes from config
(design.drive.motor_placement). Until 2026-09-07 every motor sat at the centre
of the joint it drove, while PROJECT.md §5 says "motors as close to the base as
possible, driven through a belt reduction". Several motors may gather at the
start of one link; that is the whole point of remote drive.

Wrist type:
  pr  -> J4 pitch + J5 roll             = 5 axes (what is being built)
  rpr -> J4 roll + J5 pitch + J6 roll   = 6 axes (spherical wrist)

Run:  .venv/bin/python -m kinematics.generate_urdf          (prints to screen)
      .venv/bin/python -m kinematics.generate_urdf --write  (urdf/arm.urdf)
"""

from __future__ import annotations

import argparse
import math
from typing import Any, Sequence

from common import settings

OUTPUT_PATH = "urdf/arm.urdf"

# Fixed rotation between link_5 and tool0. Not arbitrary; see the module
# description of kinematics/analytic.py: without it the case "tool yaw along
# the reach direction" puts J5 at the end of its range, with it in the middle.
FLANGE_RPY = (0.0, 0.0, math.pi)


class UrdfError(Exception):
    """The design file could not be turned into a URDF."""


# --- inertia --------------------------------------------------------------


def _box_inertia(mass: float, dimensions: Sequence[float]) -> tuple[float, float, float]:
    x, y, z = (float(o) for o in dimensions)
    k = mass / 12.0
    return (k * (y * y + z * z), k * (x * x + z * z), k * (x * x + y * y))


def _cylinder_inertia(mass: float, radius: float, length: float) -> tuple[float, float, float]:
    horizontal = mass * (3.0 * radius * radius + length * length) / 12.0
    return (horizontal, horizontal, mass * radius * radius / 2.0)


def _combine(
    body_mass: float,
    body_center_z: float,
    body_inertia: tuple[float, float, float],
    point_mass: float,
    point_z: float,
) -> tuple[float, float, tuple[float, float, float]]:
    """Body plus a motor point mass at the start of the link. Parallel axis theorem.

    The links extend along z, so the combined centre of mass is on z too; the shift
    only increases the x and y inertias.
    """
    total = body_mass + point_mass
    if total <= 0.0:
        return (0.0, 0.0, (0.0, 0.0, 0.0))
    center = (body_mass * body_center_z + point_mass * point_z) / total
    ixx, iyy, izz = body_inertia
    ixx += body_mass * (body_center_z - center) ** 2
    iyy += body_mass * (body_center_z - center) ** 2
    ixx += point_mass * (point_z - center) ** 2
    iyy += point_mass * (point_z - center) ** 2
    return (total, center, (ixx, iyy, izz))


def _motor_point_masses(
    expected: Sequence[str],
    placement_cfg: dict[str, Any],
    motor: float,
    wrist_motor: float,
) -> dict[str, float]:
    """Motor point masses accumulated at the start of each link.

    The key is the URDF link name, and link_N is the link driven by jN. Several
    motors may gather on one link; that is the whole point of remote drive.

    Two rules are checked, both physical:
      - the named joint must exist (a typo must not silently fall back to identity),
      - a motor cannot sit beyond the joint it drives. "j2: j4" would mean the
        motor driving J2 is mounted on a link carried by J2; it would be trying to
        lift itself.
    """
    order = {name: i for i, name in enumerate(expected)}
    masses = {f"link_{i + 1}": 0.0 for i in range(len(expected))}
    for driven in expected:
        seated = str(settings.get(placement_cfg, driven))
        if seated not in order:
            raise UrdfError(
                f"motor_placement.{driven}: unknown joint {seated!r} (options: "
                f"{', '.join(expected)})"
            )
        if order[seated] > order[driven]:
            raise UrdfError(
                f"motor_placement.{driven}: the motor cannot sit in the frame of {seated}, which "
                "is beyond "
                "the joint it drives"
            )
        # Wrist axes are driven more lightly (design.body.wrist_motor_mass_kg);
        # which motor is fitted depends on the joint it drives, not on where the
        # motor sits.
        masses[f"link_{order[seated] + 1}"] += motor if order[driven] < 3 else wrist_motor
    return masses


def _drive_limits(
    expected: Sequence[str], drive_cfg: dict[str, Any]
) -> dict[str, tuple[float, float]]:
    """(speed rad/s, effort Nm) per joint, derived from the motor and gear ratio.

    Until 2026-09-07 these were two independent hand written numbers. They come
    from the same physical choice and move in opposite directions: getting more
    torque from the same motor means losing speed by the same ratio. As separate
    numbers a contradictory pair could be written and nothing would object
    (config/arm_design.yaml, drive block).

        effort(j) = round(motor_torque_nm * gear_ratio[j])
        speed(j)  = min(round(2*pi * motor_max_rev_s / gear_ratio[j]),
                        max_speed_limit_rad_s)

    The speed limit is an unmeasured margin and is marked as such in the settings
    file; it is applied here, not defended.
    """
    motor_nm = float(settings.get(drive_cfg, "motor_torque_nm"))
    turn_s = float(settings.get(drive_cfg, "motor_max_rev_s"))
    step_nm = float(settings.get(drive_cfg, "rounding_nm"))
    step_rad_s = float(settings.get(drive_cfg, "rounding_rad_s"))
    speed_limit = float(settings.get(drive_cfg, "max_speed_limit_rad_s"))
    gear_ratio = settings.get(drive_cfg, "gear_ratio")

    def round_to(value: float, step: float) -> float:
        return round(round(value / step) * step, 6)

    limits: dict[str, tuple[float, float]] = {}
    for name in expected:
        ratio = float(settings.get(gear_ratio, name))
        if ratio <= 0.0:
            raise UrdfError(f"drive.gear_ratio.{name}: the ratio must be positive, got {ratio}")
        effort = round_to(motor_nm * ratio, step_nm)
        speed = min(round_to(2.0 * math.pi * turn_s / ratio, step_rad_s), speed_limit)
        if effort <= 0.0 or speed <= 0.0:
            raise UrdfError(
                f"{name}: derived drive rounded to zero (force {effort} Nm, speed {speed} rad/s); "
                "the "
                "rounding step is too coarse"
            )
        limits[name] = (speed, effort)
    return limits


# --- XML pieces -----------------------------------------------------------


def _number(value: float) -> str:
    return f"{value:.9g}"


def _triple(values: Sequence[float]) -> str:
    return " ".join(_number(float(d)) for d in values)


def _inertia_block(mass: float, center_z: float, inertia: tuple[float, float, float]) -> str:
    ixx, iyy, izz = inertia
    return (
        f'    <inertial>\n'
        f'      <origin xyz="0 0 {_number(center_z)}" rpy="0 0 0"/>\n'
        f'      <mass value="{_number(mass)}"/>\n'
        f'      <inertia ixx="{_number(ixx)}" ixy="0" ixz="0" '
        f'iyy="{_number(iyy)}" iyz="0" izz="{_number(izz)}"/>\n'
        f'    </inertial>\n'
    )


def _shape_block(label: str, shape: str, center_z: float, color: str | None = None) -> str:
    color_line = f'      <material name="{color}"/>\n' if color else ""
    return (
        f'    <{label}>\n'
        f'      <origin xyz="0 0 {_number(center_z)}" rpy="0 0 0"/>\n'
        f'      <geometry>{shape}</geometry>\n'
        f'{color_line}'
        f'    </{label}>\n'
    )


def _empty_inertia(name: str) -> str:
    """A massless frame link: explicitly zero, not empty.

    base_link and tool0 are frames, not physical bodies. Leaving an empty <link>
    turns into 1 kg in PyBullet (see the note above).
    """
    return (
        f'  <link name="{name}">\n'
        f'    <inertial>\n'
        f'      <origin xyz="0 0 0" rpy="0 0 0"/>\n'
        f'      <mass value="0"/>\n'
        f'      <inertia ixx="0" ixy="0" ixz="0" iyy="0" iyz="0" izz="0"/>\n'
        f'    </inertial>\n'
        f'  </link>\n'
    )


def _box_link(name: str, dimensions: Sequence[float], length: float, mass: float,
               inertia: tuple[float, float, float], center_z: float, color: str) -> str:
    shape = f'<box size="{_triple(dimensions[:2])} {_number(length)}"/>'
    return (
        f'  <link name="{name}">\n'
        + _inertia_block(mass, center_z, inertia)
        + _shape_block("visual", shape, length / 2.0, color)
        + _shape_block("collision", shape, length / 2.0)
        + '  </link>\n'
    )


def _cylinder_link(name: str, radius: float, length: float, mass: float,
                   inertia: tuple[float, float, float], center_z: float, color: str) -> str:
    shape = f'<cylinder radius="{_number(radius)}" length="{_number(length)}"/>'
    return (
        f'  <link name="{name}">\n'
        + _inertia_block(mass, center_z, inertia)
        + _shape_block("visual", shape, length / 2.0, color)
        + _shape_block("collision", shape, length / 2.0)
        + '  </link>\n'
    )


def _joint(name: str, upper: str, lower: str, xyz: Sequence[float], axis: Sequence[float],
           lower_limit: float, upper_limit: float, speed: float, effort: float,
           rpy: Sequence[float] = (0.0, 0.0, 0.0)) -> str:
    return (
        f'  <joint name="{name}" type="revolute">\n'
        f'    <parent link="{upper}"/>\n'
        f'    <child link="{lower}"/>\n'
        f'    <origin xyz="{_triple(xyz)}" rpy="{_triple(rpy)}"/>\n'
        f'    <axis xyz="{_triple(axis)}"/>\n'
        f'    <limit lower="{_number(lower_limit)}" upper="{_number(upper_limit)}" '
        f'velocity="{_number(speed)}" effort="{_number(effort)}"/>\n'
        f'  </joint>\n'
    )


# --- camera bracket -------------------------------------------------------


def _camera_bracket(bracket_cfg: dict[str, Any]) -> str:
    """Rough box of the camera body, bolted to tool0.

    Why it is in the robot description: the bracket is bolted to the flange, not to
    the tool. Changing the tool does not move the camera (that is also why
    driver/base.py separates flange_pose and tip_pose). So the tool geometry stays
    in config/tools/*.yaml while the bracket goes into the URDF.

    Frame: the joint origin is the same number as
    camera.on_tip.offset_in_flange_frame in config/cell.yaml, in the same frame
    (the fixed Rz(pi) at tool0 is already applied). tests/test_cell_layout.py ties
    the two copies together; if they diverged, the camera would be in one place in
    the model and another in the URDF, and nothing would blow up.

    The centre of the box is the lens point, the layout assumed by all bracket
    clearance measurements in phase 8 and phase 10 step 0
    (config/arm_design.yaml, comment on camera_bracket.body_size_m). The size order
    is [radial, lateral, axial], that is x, y, z in the tool frame.

    There is no visual body, only collision. This is a measured failure, not a
    preference: the camera's own origin is exactly at the centre of this box, so a
    visual body would put the camera inside its own mesh. The Linux build of
    TinyRenderer locks up in getCameraImage in that arrangement. That was the fault
    that froze CI for 20 minutes, and moving the near plane from 0.05 to 0.15 m had
    not fixed it (PROJECT.md §3). A collision body is invisible to the renderer and
    therefore safe.

    Mass was added on 2026-09-06 (phase 10 step 1c). Before that the bracket only
    existed as a massless box in the measurement twin of app/measure_collision.py,
    so the production scene had neither its body nor its weight and the load table
    of §5 ignored a mass the arm actually carried.
    """
    size = [float(o) for o in settings.get(bracket_cfg, "body_size_m")]
    mass = float(settings.get(bracket_cfg, "mass_kg"))
    radius = float(settings.get(bracket_cfg, "lateral_radius_m"))
    shape = f'<box size="{_triple(size)}"/>'
    return (
        "  <!-- Camera bracket: its body and mass. There is no visual; the reason is\n       "
        "given in the docstring of _camera_bracket in kinematics/generate_urdf.py:\n       the "
        "camera sits at the centre of this box and a visual body would put\n       it inside its "
        'own mesh. -->\n  <joint name="camera_bracket_joint" type="fixed">\n    <parent '
        'link="tool0"/>\n    <child link="camera_bracket"/>\n    <origin '
        f'xyz="{_triple([radius, 0.0, 0.0])}" rpy="0 0 0"/>\n  '
        '</joint>\n  <link name="camera_bracket">\n'
        + _inertia_block(mass, 0.0, _box_inertia(mass, size))
        + _shape_block("collision", shape, 0.0)
        + "  </link>\n"
    )


# --- generator ------------------------------------------------------------


def generate(design_cfg: dict[str, Any]) -> str:
    """Generates the full URDF text from the design settings."""
    design = settings.get(design_cfg, "design")
    arm = settings.get(design_cfg, "arm")
    body = settings.get(design, "body")
    drive = settings.get(design, "drive")
    link = settings.get(arm, "links")

    wrist_kind = str(settings.get(arm, "wrist"))
    if wrist_kind not in ("pr", "rpr"):
        raise UrdfError(f"unknown wrist type: {wrist_kind} (must be pr or rpr)")

    # The arm joints (j1-j3) are shared by both wrist types; the wrist joints
    # come from the module. The split is deliberate: going to 6 axes is not an
    # axis added on the flange but a replacement of the whole wrist, and the
    # axes change too (j4 is pitch in pr and roll in rpr). One list cannot
    # carry both.
    joints = {str(settings.get(e, "name")): e for e in settings.get(arm, "joints")}
    wrist_module = settings.get(settings.get(arm, "wrist_joints"), wrist_kind)
    joints.update({str(settings.get(e, "name")): e for e in wrist_module})

    expected = ("j1", "j2", "j3", "j4", "j5") if wrist_kind == "pr" else (
        "j1", "j2", "j3", "j4", "j5", "j6"
    )
    missing = [name for name in expected if name not in joints]
    if missing:
        raise UrdfError(f"missing joint definition for wrist type {wrist_kind}: {missing}")

    density = float(settings.get(body, "effective_density_kg_m3"))
    motor = float(settings.get(body, "motor_mass_kg"))
    wrist_motor = float(settings.get(body, "wrist_motor_mass_kg"))
    drive_limits = _drive_limits(expected, drive)
    point = _motor_point_masses(
        expected, settings.get(drive, "motor_placement"), motor, wrist_motor
    )

    pedestal = float(settings.get(link, "pedestal_m"))
    upper_arm = float(settings.get(link, "upper_arm_m"))
    forearm = float(settings.get(link, "forearm_m"))
    wrist = float(settings.get(link, "wrist_m"))

    r_pedestal = float(settings.get(body, "pedestal_radius_m"))
    section_upper = [float(v) for v in settings.get(body, "upper_arm_section_m")]
    section_fore = [float(v) for v in settings.get(body, "forearm_section_m")]
    r_wrist = float(settings.get(body, "wrist_radius_m"))

    # The J4 body is a short pitch housing; the wrist length is in the J5 tube.
    pitch_length = round(min(0.025, wrist / 3.0), 6)

    def box(dimensions: Sequence[float], length: float, point: float):
        mass = float(dimensions[0]) * float(dimensions[1]) * length * density
        return _combine(
            mass, length / 2.0, _box_inertia(mass, [*dimensions[:2], length]), point, 0.0
        )

    def cylinder(radius: float, length: float, point: float):
        mass = math.pi * radius * radius * length * density
        return _combine(mass, length / 2.0, _cylinder_inertia(mass, radius, length), point, 0.0)

    lines: list[str] = [
        '<?xml version="1.0"?>',
        "<!-- GENERATED FILE. Do not edit by hand.",
        "     Source: config/arm_design.yaml",
        "     Generator: kinematics/generate_urdf.py  (.venv/bin/python -m "
        "kinematics.generate_urdf --write)",
        "     tests/test_urdf.py checks that this file matches the generator output. -->",
        f'<robot name="{settings.get(arm, "name")}">',
        '  <material name="body"><color rgba="0.30 0.32 0.36 1.0"/></material>',
        '  <material name="link"><color rgba="0.82 0.55 0.15 1.0"/></material>',
        '  <material name="wrist"><color rgba="0.55 0.57 0.60 1.0"/></material>',
        "",
        "  <!-- Base: the surface the robot is bolted to, in the same plane as the work",
        "       surface (config/arm_design.yaml, pedestal_m is the shoulder height above it).",
        "",
        "       Inertia blocks must not be left empty. PyBullet silently gives a link with",
        "       no inertial tag mass=1 and inertia=(1,1,1). For tool0 that is a phantom",
        "       kilogram on the flange; measured: gravity torque on J2 came out as 5.35 Nm",
        "       when the correct value is 1.66 Nm. An explicit zero-mass block prevents it. -->",
        _empty_inertia("base_link"),
        "",
    ]

    def add(text: str) -> None:
        lines.append(text.rstrip("\n"))

    def limits_of(name: str) -> tuple[float, float, list[float], float, float]:
        """Angle limits, axis and derived drive limits of a joint."""
        e = joints[name]
        speed, effort = drive_limits[name]
        return (
            float(settings.get(e, "lower_limit_rad")),
            float(settings.get(e, "upper_limit_rad")),
            [float(v) for v in settings.get(e, "axis")],
            speed,
            effort,
        )

    # J1 + pedestal column
    lower, upper, axis, speed, effort = limits_of("j1")
    add(_joint("j1", "base_link", "link_1", (0, 0, 0), axis, lower, upper, speed, effort))
    k, mz, at = cylinder(r_pedestal, pedestal, point["link_1"])
    add(_cylinder_link("link_1", r_pedestal, pedestal, k, at, mz, "body"))

    # J2 + upper arm
    lower, upper, axis, speed, effort = limits_of("j2")
    add(_joint("j2", "link_1", "link_2", (0, 0, pedestal), axis, lower, upper, speed, effort))
    k, mz, at = box(section_upper, upper_arm, point["link_2"])
    add(_box_link("link_2", section_upper, upper_arm, k, at, mz, "link"))

    # J3 + forearm
    lower, upper, axis, speed, effort = limits_of("j3")
    add(_joint("j3", "link_2", "link_3", (0, 0, upper_arm), axis, lower, upper, speed, effort))
    k, mz, at = box(section_fore, forearm, point["link_3"])
    add(_box_link("link_3", section_fore, forearm, k, at, mz, "link"))

    # Wrist module
    if wrist_kind == "pr":
        lower, upper, axis, speed, effort = limits_of("j4")
        add(_joint("j4", "link_3", "link_4", (0, 0, forearm), axis, lower, upper, speed, effort))
        k, mz, at = cylinder(r_wrist, pitch_length, point["link_4"])
        add(_cylinder_link("link_4", r_wrist, pitch_length, k, at, mz, "wrist"))

        lower, upper, axis, speed, effort = limits_of("j5")
        add(_joint("j5", "link_4", "link_5", (0, 0, 0), axis, lower, upper, speed, effort))
        k, mz, at = cylinder(r_wrist, wrist, point["link_5"])
        add(_cylinder_link("link_5", r_wrist, wrist, k, at, mz, "wrist"))
        last_link = "link_5"
    else:
        # Spherical wrist: roll - pitch - roll. The three axes intersect at one
        # point, which the closed form inverse kinematics (Pieper) requires. The
        # difference from the 5 axis version is that J4 is not an axis added on
        # the flange but one that goes inside the wrist.
        roll_length = round(wrist / 2.0, 6)
        lower, upper, axis, speed, effort = limits_of("j4")
        add(_joint("j4", "link_3", "link_4", (0, 0, forearm), axis, lower, upper, speed, effort))
        k, mz, at = cylinder(r_wrist, roll_length, point["link_4"])
        add(_cylinder_link("link_4", r_wrist, roll_length, k, at, mz, "wrist"))

        lower, upper, axis, speed, effort = limits_of("j5")
        add(
            _joint("j5", "link_4", "link_5", (0, 0, roll_length), axis, lower, upper, speed, effort)
        )
        k, mz, at = cylinder(r_wrist, pitch_length, point["link_5"])
        add(_cylinder_link("link_5", r_wrist, pitch_length, k, at, mz, "wrist"))

        lower, upper, axis, speed, effort = limits_of("j6")
        add(_joint("j6", "link_5", "link_6", (0, 0, 0), axis, lower, upper, speed, effort))
        k, mz, at = cylinder(r_wrist, wrist - roll_length, point["link_6"])
        add(_cylinder_link("link_6", r_wrist, wrist - roll_length, k, at, mz, "wrist"))
        last_link = "link_6"

    wrist_remainder = wrist if wrist_kind == "pr" else wrist - round(wrist / 2.0, 6)
    lines.append("")
    lines.append("  <!-- Flange face. The URDF ends here: tool geometry is not part of the robot")
    lines.append("       description, it lives in config/tools/*.yaml. The camera bracket is also")
    lines.append((
        "       attached to tool0 rather than the TCP, so changing tools does not move the"
    ))
    lines.append(
        "       camera. The pi in rpy is not arbitrary: see kinematics/analytic.py. -->"
    )
    lines.append(
        f'  <joint name="flange_joint" type="fixed">\n'
        f'    <parent link="{last_link}"/>\n'
        f'    <child link="tool0"/>\n'
        f'    <origin xyz="0 0 {_number(wrist_remainder)}" rpy="{_triple(FLANGE_RPY)}"/>\n'
        f'  </joint>'
    )
    lines.append(_empty_inertia("tool0").rstrip("\n"))
    lines.append("")
    lines.append(_camera_bracket(settings.get(design, "camera_bracket")).rstrip("\n"))
    lines.append("</robot>")
    return "\n".join(lines) + "\n"


def main() -> int:
    parser = argparse.ArgumentParser(description="config/arm_design.yaml -> urdf/arm.urdf")
    parser.add_argument("--design", default="arm_design.yaml")
    parser.add_argument("--write", action="store_true", help=f"write the {OUTPUT_PATH} file")
    options = parser.parse_args()

    text = generate(settings.load(options.design))
    if options.write:
        path = settings.REPO_ROOT / OUTPUT_PATH
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text, encoding="utf-8")
        print(f"written: {path}")
    else:
        print(text, end="")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
