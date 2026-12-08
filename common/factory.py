"""Somut uygulamaların seçildiği tek yer.

Üst katmanlar sim.pybullet_driver gibi bir adı asla import etmez; buradan
soyut tipte nesne alır. Gerçek kol geldiğinde değişecek olan yer burasıdır:
cell.yaml içindeki 'driver.kind' değeri ve aşağıdaki eşleme.

PROJE.md §3'teki mimari ölçütünün kod karşılığı budur: aynı uygulama kodu,
yalnız ayar dosyası değişerek hem simülasyonda hem gerçek kolda çalışır.
"""

from __future__ import annotations

from typing import TYPE_CHECKING, Any, Optional

from common import settings
from driver.base import DriverError, Pose, RobotDriver
from driver.camera import Camera
from vision.detector import Detector

if TYPE_CHECKING:  # yalnız tip denetimi için; çalışırken pybullet yüklenmez
    from sim.scene import Chessboard, PartScene

_KIND_SIM = "sim"
_KIND_PHONE = "phone"
_KIND_PLATE_OPENCV = "plate_opencv"


def make_robot_driver(
    robot_cfg: dict[str, Any],
    cell_cfg: dict[str, Any],
) -> RobotDriver:
    """Ayar dosyasının söylediği robot sürücüsünü kurar (bağlamaz)."""
    kind = str(settings.get(cell_cfg, "driver.kind"))
    if kind == _KIND_SIM:
        # İçe aktarma burada yapılır: gerçek donanımda pybullet kurulu
        # olmayabilir, sim uygulaması hiç yüklenmemelidir.
        from sim.pybullet_driver import PyBulletDriver

        driver: RobotDriver = PyBulletDriver(robot_cfg, cell_cfg)
    else:
        raise DriverError(f"bilinmeyen surucu tipi: {kind}")

    _attach_tool(driver, cell_cfg)
    return driver


# TCP flanşla çakışık: alet bildirilmediğinde geçerli olan ofset.
_NO_OFFSET = Pose(position_m=(0.0, 0.0, 0.0), orientation_quat=(0.0, 0.0, 0.0, 1.0))


def tool_offset(cell_cfg: dict[str, Any]) -> Pose:
    """Hücrede flanşa takılı aletin TCP ofseti, flanş çerçevesinde.

    `alet` bölümü yoksa sıfır ofset döner, yani TCP flanşla çakışır. Bu
    bilinçli bir varsayılandır: kalibrasyon ve ölçüm araçları çıplak kolla
    da koşabilmeli.

    SÜRÜCÜNÜN DIŞINDA DA GEREKİYOR ve tek kaynak burasıdır. Flanşa
    cıvatalanmış bir şeyin (kamera braketi) pozunu, kola verilebilecek bir
    TCP hedefine çevirmek isteyen her araç bu ofseti bilmek zorunda —
    ör. app/calibrate_intrinsics.py. İkinci bir yerde okunsaydı alet değiştiği
    gün biri güncellenip diğeri unutulurdu ve fark 60 mm'lik sessiz bir
    kaymadır.
    """
    tool_path = settings.if_present(cell_cfg, "tool.definition_file")
    if tool_path is None:
        return _NO_OFFSET
    offset = settings.get(settings.load(str(tool_path)), "tool.tip_offset")
    return Pose.from_rpy(settings.get(offset, "position_m"), settings.get(offset, "rpy_rad"))


def _attach_tool(driver: RobotDriver, cell_cfg: dict[str, Any]) -> None:
    """Hücrede flanşa takılı olan aletin TCP ofsetini sürücüye bildirir.

    ALETİN YERİ BURASI, robot.yaml DEĞİL. Tornavida ucu robotun bir özelliği
    değildir; aynı kola yarın vantuz takılır. Hangi aletin takılı olduğunu
    cell.yaml söyler, ölçüsünü config/tools/*.yaml taşır, sürücü ikisini de
    bilmez — yalnız kendisine söylenen ofseti uygular (PROJE.md §4).
    """
    driver.set_tip_offset(tool_offset(cell_cfg))


def make_part_scene(
    cell_cfg: dict[str, Any],
    arm: RobotDriver,
) -> Optional["PartScene"]:
    """İşlenecek parçayı sahneye koyan nesneyi kurar — yalnız simülasyonda.

    Gerçek hücrede parçayı operatör masaya koyar; orada bu işin yazılım
    karşılığı yoktur ve None döner. Çağıran taraf None gelebileceğini varsayar,
    böylece aynı uygulama kodu iki ortamda da çalışır.

    Dönen nesne ölçüm için gerçek (ground truth) delik konumlarını da bilir;
    dedektörün sapması bunlara karşı ölçülür (PROJE.md §3).
    """
    if str(settings.get(cell_cfg, "driver.kind")) != _KIND_SIM:
        return None

    from sim.pybullet_driver import PyBulletDriver
    from sim.scene import PartScene

    if not isinstance(arm, PyBulletDriver):
        raise DriverError("parca sahnesi ayni simulasyonu paylasan bir sim surucusu ister")

    part_cfg = settings.load(settings.get(cell_cfg, "cell.part.definition_file"))
    return PartScene(part_cfg, cell_cfg, arm.client())


def make_calibration_target(
    cell_cfg: dict[str, Any],
    arm: RobotDriver,
) -> Optional["Chessboard"]:
    """Kalibrasyon tahtasını sahneye koyan nesneyi kurar — yalnız simülasyonda.

    Gerçek hücrede tahtayı operatör masaya koyar ve None döner; kalibrasyon
    aracı iki ortamda da aynı kodu koşar, yalnız tahtanın nereden geldiği
    değişir (parca_sahnesi_yap ile aynı kalıp).
    """
    if str(settings.get(cell_cfg, "driver.kind")) != _KIND_SIM:
        return None

    from sim.pybullet_driver import PyBulletDriver
    from sim.scene import Chessboard

    if not isinstance(arm, PyBulletDriver):
        raise DriverError(
            "kalibrasyon hedefi ayni simulasyonu paylasan bir sim surucusu ister"
        )

    return Chessboard(settings.get(cell_cfg, "calibration.intrinsics"), arm.client())


def make_camera(
    cell_cfg: dict[str, Any],
    arm: RobotDriver | None = None,
) -> Camera:
    """Ayar dosyasının söylediği kamerayı kurar (bağlamaz).

    'ucta' modundaki sanal kamera, uç pozunu okumak için kola ihtiyaç duyar;
    kol soyut tip olarak geçilir.
    """
    kind = str(settings.get(cell_cfg, "camera_driver.kind"))
    if kind == _KIND_SIM:
        from sim.pybullet_camera import PyBulletCamera
        from sim.pybullet_driver import PyBulletDriver

        if not isinstance(arm, PyBulletDriver):
            raise DriverError(
                "sanal kamera ayni simulasyonu paylasan bir sim surucusu ister"
            )
        return PyBulletCamera(cell_cfg, arm.client(), arm)
    if kind == _KIND_PHONE:
        # Tripoda sabit, kola bagli degil: kol gerekmez.
        from driver.phone_camera import PhoneCamera

        return PhoneCamera(cell_cfg)
    raise DriverError(f"bilinmeyen kamera tipi: {kind}")


def make_detector(
    vision_cfg: dict[str, Any],
    part_cfg: dict[str, Any],
    cell_cfg: dict[str, Any],
) -> Detector:
    """Ayar dosyasının söylediği dedektörü kurar.

    Üst katman hangi algoritmanın bağlı olduğunu bilmez; öğrenme tabanlı bir
    dedektör eklendiğinde değişecek yer yalnızca vision.yaml'daki tip değeri
    ve aşağıdaki eşlemedir.

    Üç ayar da gerekir: nasıl bakılacağı (vision), ne aranacağı (parca) ve
    hangi düzlemde aranacağı (cell.work_surface_height_m).
    """
    kind = str(settings.get(vision_cfg, "detector.kind"))
    if kind == _KIND_PLATE_OPENCV:
        from vision.plate_detector import PlateDetector

        return PlateDetector(vision_cfg, part_cfg, cell_cfg)
    raise DriverError(f"bilinmeyen dedektor tipi: {kind}")
