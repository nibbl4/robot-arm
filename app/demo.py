"""Simülasyon iskeleti demosu.

Sahneyi kurar, kolu ayar dosyasındaki pozlara sırayla gönderir ve sanal
kamera görüntüsünü ikinci bir pencerede gösterir.

Bu dosyada tek bir koordinat, tolerans ya da süre sabiti yoktur; hepsi
config/cell.yaml içindedir. Somut sürücü sınıfı da geçmez — nesneler
fabrikadan soyut tip olarak alınır. İkinci uygulamaya geçerken bu dosyanın
değişmemesi hedeftir (PROJE.md §16).
"""

from __future__ import annotations

import logging
import sys
from pathlib import Path
from typing import Any

import cv2

# "python app/demo.py" biçiminde doğrudan çalıştırıldığında depo kökü içe
# aktarma yolunda olmaz; buradan eklenir. "python -m app.demo" da çalışır.
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from common import (  # noqa: E402
    factory,
    log,  # noqa: E402
    settings,
)
from driver.base import DriverError, Pose, RobotDriver, StatusCode  # noqa: E402
from driver.camera import Camera  # noqa: E402

_logger = logging.getLogger("app.demo")

# Tuş adı -> OpenCV kodu. Ayar değeri değil, isim tablosudur.
_SPECIAL_KEYS = {"esc": 27}

_KIND_JOINT = "joint"
_KIND_POSE = "pose"
_KIND_LINEAR = "linear"


def main() -> int:
    robot_cfg = settings.load("robot.yaml")
    cell_cfg = settings.load("cell.yaml")
    log.setup(settings.get(cell_cfg, "log"))

    arm = factory.make_robot_driver(robot_cfg, cell_cfg)
    arm.connect()
    camera = factory.make_camera(cell_cfg, arm)
    camera.connect()

    # Simülasyonda parçayı sahneye biz koyarız; gerçek hücrede operatör koyar
    # ve fabrika None döner. Parça her koşuda ayar dosyasındaki aralıklardan
    # seçilen bir poza konur — fikstürsüz senaryonun ta kendisi.
    part_scene = factory.make_part_scene(cell_cfg, arm)
    if part_scene is not None:
        part_scene.place()

    window_name = str(settings.get(cell_cfg, "demo.window_name"))
    exit_codes = _exit_codes(settings.get(cell_cfg, "demo.exit_keys"))
    wait_s = float(settings.get(cell_cfg, "demo.pose_wait_s"))

    log.event(
        _logger,
        "demo_started",
        pose_count=len(settings.get(cell_cfg, "demo.poses")),
        camera_mode=settings.get(cell_cfg, "camera.mode"),
    )

    try:
        for order, pose_cfg in enumerate(settings.get(cell_cfg, "demo.poses"), start=1):
            if not _go_to_pose(arm, camera, pose_cfg, order, window_name, exit_codes):
                break
            if not _wait(arm, camera, wait_s, window_name, exit_codes):
                break
    except DriverError as error_of:
        log.error(_logger, (
            "demo_interrupted"
        ), reason=type(error_of).__name__, message=str(error_of))
        return 1
    finally:
        camera.disconnect()
        arm.disconnect()
        cv2.destroyAllWindows()

    log.event(_logger, "demo_done")
    return 0


def _go_to_pose(
    arm: RobotDriver,
    camera: Camera,
    pose_cfg: dict[str, Any],
    order: int,
    window_name: str,
    exit_codes: set[int],
) -> bool:
    """Bir hedefe gider ve varana kadar kamerayı göstermeye devam eder.

    Kullanıcı çıkış tuşuna bastıysa False döner.
    """
    name = str(settings.get(pose_cfg, "name"))
    kind = str(settings.get(pose_cfg, "kind"))
    log.event(_logger, "pose_started", order=order, name=name, kind=kind)

    if kind == _KIND_JOINT:
        arm.move_joints(settings.get(pose_cfg, "joint_angles_rad"))
    elif kind in (_KIND_POSE, _KIND_LINEAR):
        target_pose_in_robot_base = Pose.from_rpy(
            settings.get(pose_cfg, "position_m"), settings.get(pose_cfg, "rpy_rad")
        )
        if kind == _KIND_POSE:
            arm.move_to_pose(target_pose_in_robot_base)
        else:
            arm.move_linear(target_pose_in_robot_base)
    else:
        raise DriverError(f"unknown demo pose type: {kind}")

    start_s = arm.get_state().timestamp_s
    while not arm.is_done():
        if not _show_frame(camera, window_name, exit_codes):
            arm.stop()
            return False

    state = arm.get_state()
    measurement = {
        "order": order,
        "name": name,
        "status": state.state.value,
        "duration_s": state.timestamp_s - start_s,
        "tip_position_in_robot_base_m": state.tip_pose_in_robot_base.position_m,
    }
    if state.state is StatusCode.READY:
        log.event(_logger, "pose_done", **measurement)
    else:
        log.warning(_logger, "pose_failed", **measurement)
    return True


def _wait(
    arm: RobotDriver,
    camera: Camera,
    duration_s: float,
    window_name: str,
    exit_codes: set[int],
) -> bool:
    """Pozlar arasında bekler; bu sırada simülasyon ve görüntü akmaya devam eder."""
    start_s = arm.get_state().timestamp_s
    while arm.get_state().timestamp_s - start_s < duration_s:
        if not _show_frame(camera, window_name, exit_codes):
            return False
    return True


def _show_frame(camera: Camera, window_name: str, exit_codes: set[int]) -> bool:
    """Bir kare alıp gösterir. Çıkış tuşuna basıldıysa False döner."""
    frame = camera.capture_frame()
    cv2.imshow(window_name, frame.color)
    # waitKey olmadan pencere çizilmez; 1 ms bekleme olay döngüsünü çevirir.
    button = cv2.waitKey(1) & 0xFF
    if button in exit_codes:
        log.event(_logger, "quit_by_user", button=button)
        return False
    return True


def _exit_codes(key_names: list[str]) -> set[int]:
    return {_SPECIAL_KEYS.get(str(name).lower(), ord(str(name)[:1])) for name in key_names}


if __name__ == "__main__":
    sys.exit(main())
