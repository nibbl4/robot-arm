"""Inspector integration test: with the real simulation scene, camera and detector.

Heavy: it renders PyBullet frames. The child process and Qt are not in this test;
those were tested with `tests/test_inspection_window.py` (fake worker) and with
screenshots by hand. What is tested here is that the core says PASS for a healthy
part and FAIL for a defective one, and that the packet is picklable.
"""

from __future__ import annotations

import pickle

import pytest

from common import factory, part_model, settings
from driver.base import StatusCode
from sim import defect_scenarios
from skills import quality
from skills.inspection import Inspector
from ui import inspection_process

pytestmark = pytest.mark.heavy


@pytest.fixture(scope="module")
def environment(robot_cfg, cell_cfg):
    vision_cfg = settings.load("vision.yaml")
    arm = factory.make_robot_driver(robot_cfg, cell_cfg)
    arm.connect()
    camera = factory.make_camera(cell_cfg, arm)
    camera.connect()
    scene = factory.make_part_scene(cell_cfg, arm)
    arm.move_joints(settings.get(robot_cfg, "robot.start_joint_angles_rad"))
    while not arm.is_done():
        pass
    from driver.base import Pose

    scan = settings.get(cell_cfg, "scan.poses")[0]
    arm.move_to_pose(Pose.from_rpy(settings.get(scan, "position_m"), settings.get(scan, "rpy_rad")))
    while not arm.is_done():
        pass
    assert arm.get_state().state is StatusCode.READY
    part_cfg = settings.load(settings.get(cell_cfg, "cell.part.definition_file"))
    inspector = Inspector(
        camera,
        factory.make_detector(vision_cfg, part_cfg, cell_cfg),
        part_model.load(part_cfg),
        vision_cfg,
        cell_cfg,
    )
    yield inspector, scene
    camera.disconnect()
    arm.disconnect()


def _inspect_button(environment, scenario, cell_cfg):
    inspector, scene = environment
    _, filled, defects, _ = defect_scenarios.find(scenario)
    scene.set_defects([tuple(d) for d in filled], defects)
    scene.place()
    return inspection_process.drawn_packet(inspector.inspect(), cell_cfg)


def test_healthy_part_passes(environment, cell_cfg):
    packet = _inspect_button(environment, "intact", cell_cfg)
    assert packet.verdict == quality.VERDICT_PASS
    assert packet.annotated_frame_bgr.ndim == 3 and packet.annotated_frame_bgr.shape[2] == 3


@pytest.mark.parametrize(
    "scenario,expected",
    [
        ("screw_not_drilled", quality.FINDING_NOT_DRILLED),
        ("shift_2mm", quality.FINDING_SHIFTED),
        ("diameter_x1.25", quality.FINDING_BAD_DIAMETER),
        ("pin_missing", quality.FINDING_WRONG_CONTENT),
    ],
)
def test_defective_part_fails_and_names_defect(environment, cell_cfg, scenario, expected):
    packet = _inspect_button(environment, scenario, cell_cfg)
    assert packet.verdict == quality.VERDICT_FAIL
    assert [b.finding for b in packet.findings if b.finding != quality.FINDING_OK] == [expected]


def test_packet_is_picklable(environment, cell_cfg):
    """It crosses a queue from the child; if it cannot be pickled the process dies silently.
    """
    packet = _inspect_button(environment, "screw_not_drilled", cell_cfg)
    restored = pickle.loads(pickle.dumps(packet))
    assert restored.verdict == packet.verdict
    assert (restored.annotated_frame_bgr == packet.annotated_frame_bgr).all()
