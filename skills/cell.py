"""Yeteneklerin çalıştığı bağlam: kol, kamera, dedektör, model ve çerçeveler.

Her yeteneğe altı ayrı nesne ve üç ayar sözlüğü geçirmek yerine tek bir
bağlam verilir. Asıl kazancı parametre sayısı değil, **çerçeve
dönüşümünün tek yerde durması** (PROJE.md §4: "Dönüşümler tek merkezi yerde
tutulur").

Dönüşüm neden burada: dedektör dünya çerçevesinde koordinat üretir, sürücü
ise robot tabanı çerçevesinde poz ister. Aradaki çeviriyi yapan katman
yetenek katmanıdır — dedektör robotu tanımaz, sürücü de parçayı tanımaz.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Optional

from common import settings
from common.part_model import PartModel
from driver.base import Pose, RobotDriver
from driver.camera import Camera
from kinematics import frames
from skills.gate import AutoGate, OperatorGate
from skills.guard import Guard
from vision.detector import Detector


@dataclass
class Cell:
    """Bir çevrimi koşmak için gereken her şey."""

    arm: RobotDriver
    camera: Optional[Camera]
    detector: Optional[Detector]
    model: Optional[PartModel]
    robot_cfg: dict[str, Any]
    cell_cfg: dict[str, Any]
    vision_cfg: dict[str, Any]

    # Çarpışma koruması (Faz 10 adım 3). Ayardan kendisi kurulur; `carpisma`
    # bölümü yoksa None kalır ve yetenekler korumasız koşar — testlerin
    # elle kurmak zorunda kalmaması için. None olması SESSİZ değildir:
    # skills/motion.py korumasız koştuğunu bilir ve öyle davranır.
    guard: Optional["Guard"] = None

    # Operatör kapısı (Faz 11). None ise OtomatikKapi takılır: hiç bloklamaz,
    # hiç durdurmaz — yani kapısız hücrenin davranışı bugünküyle birebir aynı
    # kalır. app/scenario.py, CI ve testler bu yoldan koşar; pencereli koşuda
    # app/panel.py kendi kapısını verir.
    gate: Optional["OperatorGate"] = None

    # Parçanın OTURTMADAN gelen pozu — simülasyonun bildiği gerçek poz değil.
    # Çevrim her taramadan sonra yazar (skills/cycle.py).
    part_pose_in_world: Optional[Pose] = None

    def __post_init__(self) -> None:
        if self.guard is None:
            self.guard = Guard.from_settings(self.robot_cfg, self.cell_cfg)
        if self.gate is None:
            self.gate = AutoGate()

    def report_part(self, part_pose_in_world: Optional[Pose]) -> None:
        """Oturtmanın bulduğu parça pozunu korumaya taşır.

        Poz DÜNYA çerçevesinde gelir (dedektörün çerçevesi), korumaya TABAN
        çerçevesinde verilir (modelin çerçevesi). Dönüşümün burada olması
        Hucre'nin var oluş sebebidir (modül açıklaması).
        """
        self.part_pose_in_world = part_pose_in_world
        if self.guard is None:
            return
        self.guard.report_part(
            self.world_to_base(part_pose_in_world) if part_pose_in_world else None,
            self.model.body_size_m if self.model is not None else None,
            self.model,
        )

    def robot_base_in_world(self) -> Pose:
        record = settings.get(self.cell_cfg, "cell.robot_base_in_world")
        return Pose.from_rpy(settings.get(record, "position_m"), settings.get(record, "rpy_rad"))

    def world_to_base(self, pose_in_world: Pose) -> Pose:
        return frames.express_in_frame(pose_in_world, self.robot_base_in_world())

    def base_to_world(self, pose_in_robot_base: Pose) -> Pose:
        return frames.collides(self.robot_base_in_world(), pose_in_robot_base)

    def tip_pose_in_world(self) -> Pose:
        """Ucun (TCP) FİİLİ pozu, dünya çerçevesinde.

        Komutlanan hedef değil, kolun gerçekten durduğu yer. İkisinin farkı
        kol doğruluğudur ve ölçülen şey odur.
        """
        return self.base_to_world(self.arm.get_state().tip_pose_in_robot_base)
