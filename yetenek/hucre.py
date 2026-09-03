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

from common import ayarlar
from common.parca_modeli import ParcaModeli
from driver.base import Poz, RobotDriver
from driver.camera import Camera
from kinematics import cerceveler
from vision.detector import Detector


@dataclass
class Hucre:
    """Bir çevrimi koşmak için gereken her şey."""

    kol: RobotDriver
    kamera: Optional[Camera]
    dedektor: Optional[Detector]
    model: Optional[ParcaModeli]
    robot_cfg: dict[str, Any]
    hucre_cfg: dict[str, Any]
    vision_cfg: dict[str, Any]

    def robot_tabani_dunyada(self) -> Poz:
        kayit = ayarlar.al(self.hucre_cfg, "hucre.robot_tabani_dunyada")
        return Poz.rpy_den(ayarlar.al(kayit, "konum_m"), ayarlar.al(kayit, "rpy_rad"))

    def dunyadan_tabana(self, poz_dunyada: Poz) -> Poz:
        return cerceveler.cerceveye_al(poz_dunyada, self.robot_tabani_dunyada())

    def tabandan_dunyaya(self, poz_robot_tabaninda: Poz) -> Poz:
        return cerceveler.carp(self.robot_tabani_dunyada(), poz_robot_tabaninda)

    def uc_pozu_dunyada(self) -> Poz:
        """Ucun (TCP) FİİLİ pozu, dünya çerçevesinde.

        Komutlanan hedef değil, kolun gerçekten durduğu yer. İkisinin farkı
        kol doğruluğudur ve ölçülen şey odur.
        """
        return self.tabandan_dunyaya(self.kol.durum_al().uc_pozu_robot_tabaninda)
