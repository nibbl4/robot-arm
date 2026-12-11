"""Is urdf/arm.urdf identical to the generator's output: the basic claim of phase 8.

This file had been promised in four places and not written (found on 2026-09-05):
`config/robot.yaml`, `config/arm_design.yaml`, `kinematics/generate_urdf.py` and the
header of the generated URDF itself said "tests/test_urdf.py verifies that it has
not drifted". The promised guarantee did not exist.

What it protects: docs/CODING_RULES.md says no numeric constants in code, and a hand
written URDF violates exactly that; besides, it would hold the same link length a
second time next to robot.yaml. Even with a generator the file can be "quickly"
edited by hand, and from that moment two sources silently diverge:
`kinematics/analytic.py` reads arm_design.yaml, PyBullet reads urdf/arm.urdf. If the
two diverge, the closed form IK and the kinematics of the simulation describe two
different arms, and no error shows anywhere: only the error figure grows.
"""

from __future__ import annotations

import copy
import math
import re
from xml.etree import ElementTree

import pytest

from common import settings
from kinematics import generate_urdf


@pytest.fixture(scope="module")
def design_cfg() -> dict:
    return settings.load("arm_design.yaml")


def _urdf_on_disk() -> str:
    return (settings.REPO_ROOT / generate_urdf.OUTPUT_PATH).read_text(encoding="utf-8")


def test_urdf_matches_generator_output(design_cfg: dict) -> None:
    """The URDF in the repository must be identical to what is generated today.

    If this fails there are two possibilities, both to be resolved by hand: either the
    file was edited by hand (revert it), or the design changed and the URDF was not
    regenerated (`.venv/bin/python -m kinematics.generate_urdf --write`).
    """
    generated = generate_urdf.generate(design_cfg)
    on_disk = _urdf_on_disk()

    if generated != on_disk:
        generated_lines = generated.splitlines()
        disk_lines = on_disk.splitlines()
        for order, (u, d) in enumerate(zip(generated_lines, disk_lines), 1):
            if u != d:
                pytest.fail(
                    f"urdf/arm.urdf has drifted from the generator output (line {order}):\n  "
                    f"generated: {u}\n  on disk: {d}\nFix: .venv/bin/python -m "
                    "kinematics.generate_urdf --write"
                )
        pytest.fail(
            f"line counts differ: generated {len(generated_lines)}, on disk {len(disk_lines)}"
        )


def test_urdf_warns_against_hand_edits() -> None:
    """The header of the file must point the reader to the generator.

    Without the warning, whoever opens the file takes it for the source and edits it by
    hand.
    """
    head = _urdf_on_disk()[:600]
    assert "GENERATED FILE" in head
    assert "config/arm_design.yaml" in head
    assert "generate_urdf" in head


def test_urdf_joint_limits_match_design(design_cfg: dict) -> None:
    """The raw limits in the URDF are the derived values of arm_design.yaml.

    This tests nothing the text comparison would miss, but it makes the failure message
    readable: instead of "line 32 differs" it says "the upper limit of j2 has drifted".
    """
    on_disk = _urdf_on_disk()
    arm = settings.get(design_cfg, "arm")
    wrist_kind = str(settings.get(arm, "wrist"))
    joints = list(settings.get(arm, "joints")) + list(
        settings.get(settings.get(arm, "wrist_joints"), wrist_kind)
    )

    for joint in joints:
        lower = float(settings.get(joint, "lower_limit_rad"))
        upper = float(settings.get(joint, "upper_limit_rad"))
        # The generator writes numbers in its own format; we pass both through the same
        # format before searching, so the comparison does not trip on a format difference.
        expected = f'lower="{generate_urdf._number(lower)}" upper="{generate_urdf._number(upper)}"'
        assert expected in on_disk, (
            f"limit {settings.get(joint, 'name')} not found in the URDF: {expected}"
        )


def test_five_axes_and_tool0_exist(design_cfg: dict) -> None:
    """The driver looks the tip link up by name; if the name changes nothing works.

    `config/robot.yaml` says `robot.tip_link_name: tool0`. Without that name in the URDF
    the driver cannot connect; the job of this test is to pin that contract.
    """
    on_disk = _urdf_on_disk()
    robot_cfg = settings.load("robot.yaml")
    tip_name = str(settings.get(robot_cfg, "robot.tip_link_name"))
    assert f'<link name="{tip_name}"' in on_disk

    joint_count = len(settings.get(robot_cfg, "robot.start_joint_angles_rad"))
    returned_value = on_disk.count('type="revolute"')
    assert returned_value == joint_count, (
        f"the URDF has {returned_value} revolute joints, robot.yaml expects {joint_count} axes"
    )


def test_tool0_has_explicit_inertia() -> None:
    """The <inertial> block of tool0 must be written explicitly: a measured failure.

    PyBullet silently assigns mass=1, inertia=(1,1,1) to a link without an inertial tag.
    For tool0 that means a phantom kilogram on the flange: the gravity torque of J2 came
    out 5.35 Nm where the measured truth is 1.66 Nm. So drive sizing would be wrong by 3
    times and the error would show nowhere.
    """
    on_disk = _urdf_on_disk()
    for link_name in ("base_link", "tool0"):
        head = on_disk.index(f'<link name="{link_name}"')
        last = on_disk.index("</link>", head)
        assert "<inertial>" in on_disk[head:last], (
            f"{link_name} has no inertia block; PyBullet silently puts 1 kg there"
        )


# --- camera bracket (phase 10, step 1c) -----------------------------------


def _tree():
    """Parses the URDF as XML, dropping the comments.

    The file is not strict XML, and that is deliberate: the run line in the header
    carries the `--write` flag, and XML forbids a double hyphen inside a comment.
    PyBullet's parser (tinyxml) accepts it and is the only consumer of the file. Since
    the test only looks at tags, dropping the comments is enough; the header itself is
    tested separately by test_urdf_warns_against_hand_edits.
    """
    import re
    import xml.etree.ElementTree as ET

    return ET.fromstring(re.sub(r"<!--.*?-->", "", _urdf_on_disk(), flags=re.S))


def _bracket_link():
    """Parses the `camera_bracket` link out of the generated URDF."""
    root = _tree()
    for link in root.findall("link"):
        if link.get("name") == "camera_bracket":
            return link
    pytest.fail("no camera_bracket link in the URDF")


def _bracket_joint():
    root = _tree()
    for joint in root.findall("joint"):
        if joint.get("name") == "camera_bracket_joint":
            return joint
    pytest.fail("no camera_bracket_joint in the URDF")


def test_camera_bracket_attached_to_tool0(design_cfg: dict) -> None:
    """The bracket is bolted to the flange (tool0), not to the TCP.

    The difference is measurable: attached to the TCP, a tool setting such as "move the
    screwdriver tip from 60 mm to 200 mm" would move the camera by 140 mm too, while in
    reality the bracket stays put. The same distinction explains why flange_pose and
    tip_pose are two separate things in driver/base.py.
    """
    joint = _bracket_joint()
    assert joint.get("type") == "fixed"
    assert joint.find("parent").get("link") == "tool0"
    assert joint.find("child").get("link") == "camera_bracket"

    radius = float(settings.get(design_cfg, "design.camera_bracket.lateral_radius_m"))
    xyz = [float(v) for v in joint.find("origin").get("xyz").split()]
    assert xyz == pytest.approx([radius, 0.0, 0.0], abs=1e-12)


def test_camera_bracket_mass_and_box_from_config(design_cfg: dict) -> None:
    """Mass and box size must be the numbers in the settings file.

    The mass was added on 2026-09-06 and its effect was measured: the geometry of the
    bracket touches nothing (clearances measured with a massless bracket came out bit
    identical to those without one), but its 0.08 kg of mass makes 6 of 9 descents
    fail: the arm cannot follow the linear path. So the number here is not decoration
    but the direct counterpart of the load margin of §5.
    """
    bracket = settings.get(design_cfg, "design.camera_bracket")
    link = _bracket_link()

    mass = float(link.find("inertial/mass").get("value"))
    assert mass == pytest.approx(float(settings.get(bracket, "mass_kg")), abs=1e-12)

    size = [float(v) for v in settings.get(bracket, "body_size_m")]
    box = [float(v) for v in link.find("collision/geometry/box").get("size").split()]
    assert box == pytest.approx(size, abs=1e-12)


def test_camera_bracket_has_no_visual_body() -> None:
    """The bracket must have no `<visual>`: a measured failure, not a style preference.

    The camera's own origin is exactly at the centre of this box (the same point as
    camera.on_tip.offset_in_flange_frame in cell.yaml). With a visual body the camera
    would sit inside its own mesh, and the Linux build of TinyRenderer locks up in
    getCameraImage in that arrangement: that was the failure that froze CI for 20
    minutes (PROJECT.md §3). Growing the near plane from 0.05 to 0.15 m was tried and did
    not solve it; so "move the camera away a bit" is not a solution.

    The collision body is invisible to the renderer, so the measurement is unaffected.
    """
    link = _bracket_link()
    assert link.find("visual") is None, (
        "a <visual> was added to camera_bracket; the camera sits at the centre of that box and "
        "TinyRenderer freezes in that arrangement (CI hung for 20 minutes)"
    )
    assert link.find("collision") is not None


# --- motor placement (phase 12 step 0a) -----------------------------------


def _link_masses(text: str) -> dict[str, float]:
    """Link name -> mass in the URDF text. Looks at the name, not at the order.

    Comments are dropped: the file is not strict XML, for the reason written in
    `_tree()` (the `--write` flag in the header carries a double hyphen, which is
    forbidden in an XML comment).
    """
    root = ElementTree.fromstring(re.sub(r"<!--.*?-->", "", text, flags=re.S))
    return {
        link.get("name"): float(link.find("inertial/mass").get("value"))
        for link in root.findall("link")
    }


def _change_placement(design_cfg: dict, **new: str) -> dict:
    duplicate = copy.deepcopy(design_cfg)
    settings.get(duplicate, "design.drive.motor_placement").update(new)
    return duplicate


def test_motor_placement_moves_mass_conserving_it(design_cfg: dict) -> None:
    """Moving a motor back carries mass; it neither creates nor destroys it.

    The job of this test is to protect a boundary, not a computation: placement must not
    change what the arm carries, only where it carries it. If the total mass drifted,
    the torque of J2 would look "improved", but the cause would be an accounting error
    and not mechanics, exactly the class of error PROJECT.md §5 was written to correct.
    """
    identity = _link_masses(generate_urdf.generate(design_cfg))
    relocated = _link_masses(
        generate_urdf.generate(_change_placement(design_cfg, j3="j2", j4="j2"))
    )

    # The tolerance is derived, not chosen: masses are written into the URDF as text and
    # the format of generate_urdf._number is "%.9g", so for a value of ~1 kg the
    # absolute error is ~1e-9. Over the sum of eight links ~1e-8. A narrower tolerance
    # would make text rounding look like a mechanical fault.
    assert sum(identity.values()) == pytest.approx(sum(relocated.values()), abs=1e-8)

    body = settings.get(design_cfg, "design.body")
    motor = float(settings.get(body, "motor_mass_kg"))
    wrist_motor = float(settings.get(body, "wrist_motor_mass_kg"))

    # The j3 motor must leave link_3 and the j4 motor link_4, and both be added to link_2.
    assert relocated["link_2"] - identity["link_2"] == pytest.approx(motor + wrist_motor, abs=1e-9)
    assert identity["link_3"] - relocated["link_3"] == pytest.approx(motor, abs=1e-9)
    assert identity["link_4"] - relocated["link_4"] == pytest.approx(wrist_motor, abs=1e-9)


def test_identity_placement_gives_old_urdf(design_cfg: dict) -> None:
    """The identity placement ("j3: j3") must be exactly as before 2026-09-07.

    The mechanism was deliberately added without changing the measurements: all numbers
    of §3 were measured with the identity placement and must stay comparable. The job of
    this test is to pin that the identity branch of the generator does not drift even
    when the placement setting changes later.

    Note: `test_urdf_matches_generator_output` says the same today via the file on disk,
    but only as long as `config` says identity. The day the placement is changed and the
    URDF regenerated, that test verifies the new file and nobody tests the identity
    branch any more. This test closes that gap.
    """
    identity = _change_placement(
        design_cfg, **{f"j{n}": f"j{n}" for n in range(1, 7)}
    )
    expected = _link_masses(generate_urdf.generate(identity))

    # Masses of the URDF generated before phase 12: written by hand, and deliberately:
    # taken from the generator's own output the test would be verifying itself.
    assert expected["link_1"] == pytest.approx(0.992513214, abs=1e-9)
    assert expected["link_2"] == pytest.approx(0.40852, abs=1e-9)
    assert expected["link_3"] == pytest.approx(0.38178784, abs=1e-9)
    assert expected["link_4"] == pytest.approx(0.12413714, abs=1e-9)
    assert expected["link_5"] == pytest.approx(0.172412454, abs=1e-9)


def test_motor_cannot_sit_beyond_its_joint(design_cfg: dict) -> None:
    """"j2: j4" must be refused: a motor cannot lift itself.

    Silently accepted, the model would describe a physically impossible mounting and the
    torque of J2 would come out smaller than it is: the motor's mass would be written
    onto a link J2 carries, although what drives J2 cannot sit there.
    """
    with pytest.raises(generate_urdf.UrdfError, match="beyond"):
        generate_urdf.generate(_change_placement(design_cfg, j2="j4"))


def test_placement_typo_does_not_fall_back_silently(design_cfg: dict) -> None:
    """An unknown joint name must raise, not fall back to a default.

    A silent default is especially dangerous here: whoever writes "j3: j@" thinks they
    moved the motor, the model does not move it, and the difference shows only in the
    torque measurement, as a number 0.42 Nm higher than expected.
    """
    with pytest.raises(generate_urdf.UrdfError, match="unknown joint"):
        generate_urdf.generate(_change_placement(design_cfg, j3="j9"))


# --- derived drive (phase 12 step 0b) -------------------------------------


def _joint_drive(text: str, name: str) -> tuple[float, float]:
    """The (velocity, effort) pair of a joint in the URDF."""
    block = re.search(rf'<joint name="{name}".*?</joint>', text, re.S)
    assert block is not None, f"no joint {name} in the URDF"
    speed = re.search(r'velocity="([^"]+)"', block.group())
    effort = re.search(r'effort="([^"]+)"', block.group())
    assert speed is not None and effort is not None
    return (float(speed.group(1)), float(effort.group(1)))


def test_drive_derived_into_urdf_from_config(design_cfg: dict) -> None:
    """Every `effort`/`velocity` in the URDF must be the result of the drive block's formula.

    The job of this test is to protect a chain, not a number: it guarantees that when
    motor and reduction change, the URDF follows by itself. If the chain broke, choosing
    a motor in phase 13 would again mean updating two separate numbers by hand, and
    nothing would object when one was forgotten.
    """
    drive = settings.get(design_cfg, "design.drive")
    motor_nm = float(settings.get(drive, "motor_torque_nm"))
    turn_s = float(settings.get(drive, "motor_max_rev_s"))
    step_nm = float(settings.get(drive, "rounding_nm"))
    step_rad_s = float(settings.get(drive, "rounding_rad_s"))
    limit_of = float(settings.get(drive, "max_speed_limit_rad_s"))
    on_disk = _urdf_on_disk()

    for name in ("j1", "j2", "j3", "j4", "j5"):
        ratio = float(settings.get(drive, f"gear_ratio.{name}"))
        expected_effort = round(round(motor_nm * ratio / step_nm) * step_nm, 6)
        expected_speed = min(
            round(round(2.0 * math.pi * turn_s / ratio / step_rad_s) * step_rad_s, 6), limit_of
        )
        speed, effort = _joint_drive(on_disk, name)
        assert effort == pytest.approx(expected_effort, abs=1e-9), f"{name} effort"
        assert speed == pytest.approx(expected_speed, abs=1e-9), f"{name} velocity"


def test_gear_ratio_moves_torque_and_speed_oppositely(design_cfg: dict) -> None:
    """Raising the ratio must raise torque and lower speed: the sole reason of this block.

    Before 2026-09-07 torque and speed were two independent hand written numbers and a
    contradictory pair could be written (e.g. "the torque of 8:1, the speed of 4:1").
    Worse, the torque sweep of §5 priced torque as if independent of speed: in reality
    every Nm gained by reduction is paid for with rad/s at the same ratio. The test pins
    that trade.
    """
    duplicate = copy.deepcopy(design_cfg)
    duplicate["design"]["drive"]["gear_ratio"]["j2"] = 20.0
    # The speed limit is raised too so that it does not stay active; the aim is to see
    # the trade, not a number the limit clipped.
    duplicate["design"]["drive"]["max_speed_limit_rad_s"] = 1000.0
    basis = copy.deepcopy(design_cfg)
    basis["design"]["drive"]["max_speed_limit_rad_s"] = 1000.0

    speed_8, effort_8 = _joint_drive(generate_urdf.generate(basis), "j2")
    speed_20, effort_20 = _joint_drive(generate_urdf.generate(duplicate), "j2")

    assert effort_20 > effort_8, "the ratio grew but the torque did not"
    assert speed_20 < speed_8, "the ratio grew but the speed did not drop; the trade-off is broken"
    # The product is conserved: it is the same motor (within rounding).
    assert effort_20 * speed_20 == pytest.approx(effort_8 * speed_8, rel=0.02)


def test_speed_limit_clips_derived_ceiling(design_cfg: dict) -> None:
    """When `max_speed_limit_rad_s` is binding, that number must be written into the URDF.

    The limit is an unmeasured margin (marked so in the settings file) and today it is
    actually binding at 8:1: the ceiling derived from the motor is 7.9 rad/s, the
    written one 6.0. If it silently stopped applying, the arm would run above the speed
    the unmeasured margin was assumed to protect.
    """
    drive = settings.get(design_cfg, "design.drive")
    limit_of = float(settings.get(drive, "max_speed_limit_rad_s"))
    turn_s = float(settings.get(drive, "motor_max_rev_s"))
    ratio = float(settings.get(drive, "gear_ratio.j2"))

    assert 2.0 * math.pi * turn_s / ratio > limit_of, (
        "this test is meaningful in a setting where the limit binds; if the setting changed, so "
        "has its basis"
    )
    speed, _ = _joint_drive(_urdf_on_disk(), "j2")
    assert speed == pytest.approx(limit_of, abs=1e-9)


def test_invalid_gear_ratio_rejected(design_cfg: dict) -> None:
    """A zero or negative ratio must raise, not silently produce infinite torque."""
    duplicate = copy.deepcopy(design_cfg)
    duplicate["design"]["drive"]["gear_ratio"]["j2"] = 0.0
    with pytest.raises(generate_urdf.UrdfError, match="must be positive"):
        generate_urdf.generate(duplicate)


# --- ratio sweep tool (phase 12 step 0c) ----------------------------------


def test_ratio_sweep_goes_through_generator() -> None:
    """`--ratio` must not build its own drive model but call the generator.

    If a second copy were written, tool and generator could silently diverge and the
    sweep would measure an arm that will never be built: the class of error §5 records
    twice (the measuring tool itself is part of the measurement).

    Checked from the source tree: the pattern in `tests/test_detector.py` and
    `tests/test_screen.py`.
    """
    source = (settings.REPO_ROOT / "app" / "measure_dynamic_torque.py").read_text(
        encoding="utf-8"
    )
    assert "generate_urdf.generate(" in source, (
        "the ratio sweep does not pass the URDF through the generator; a second drive model may "
        "have been written"
    )
    # The drive formula must not have been copied into the tool.
    assert "motor_torque_nm" not in source, (
        "the drive formula was copied into the tool; the single source is kinematics/generate_urdf"
    )
