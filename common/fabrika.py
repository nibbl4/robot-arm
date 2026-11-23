"""Somut uygulamaların seçildiği tek yer.

Üst katmanlar sim.pybullet_driver gibi bir adı asla import etmez; buradan
soyut tipte nesne alır. Gerçek kol geldiğinde değişecek olan yer burasıdır:
cell.yaml içindeki 'surucu.tip' değeri ve aşağıdaki eşleme.

PROJE.md §3'teki mimari ölçütünün kod karşılığı budur: aynı uygulama kodu,
yalnız ayar dosyası değişerek hem simülasyonda hem gerçek kolda çalışır.
"""

from __future__ import annotations

from typing import TYPE_CHECKING, Any, Optional

from common import ayarlar
from driver.base import Poz, RobotDriver, SurucuHatasi
from driver.camera import Camera
from vision.detector import Detector

if TYPE_CHECKING:  # yalnız tip denetimi için; çalışırken pybullet yüklenmez
    from sim.sahne import ParcaSahnesi, SatrancTahtasi

_TIP_SIM = "sim"
_TIP_TELEFON = "telefon"
_TIP_PLAKA_OPENCV = "plaka_opencv"


def robot_surucusu_yap(
    robot_cfg: dict[str, Any],
    hucre_cfg: dict[str, Any],
) -> RobotDriver:
    """Ayar dosyasının söylediği robot sürücüsünü kurar (bağlamaz)."""
    tip = str(ayarlar.al(hucre_cfg, "surucu.tip"))
    if tip == _TIP_SIM:
        # İçe aktarma burada yapılır: gerçek donanımda pybullet kurulu
        # olmayabilir, sim uygulaması hiç yüklenmemelidir.
        from sim.pybullet_driver import PyBulletDriver

        surucu: RobotDriver = PyBulletDriver(robot_cfg, hucre_cfg)
    else:
        raise SurucuHatasi(f"bilinmeyen surucu tipi: {tip}")

    _aleti_tak(surucu, hucre_cfg)
    return surucu


# TCP flanşla çakışık: alet bildirilmediğinde geçerli olan ofset.
_OFSETSIZ = Poz(konum_m=(0.0, 0.0, 0.0), yonelim_quat=(0.0, 0.0, 0.0, 1.0))


def alet_ofseti(hucre_cfg: dict[str, Any]) -> Poz:
    """Hücrede flanşa takılı aletin TCP ofseti, flanş çerçevesinde.

    `alet` bölümü yoksa sıfır ofset döner, yani TCP flanşla çakışır. Bu
    bilinçli bir varsayılandır: kalibrasyon ve ölçüm araçları çıplak kolla
    da koşabilmeli.

    SÜRÜCÜNÜN DIŞINDA DA GEREKİYOR ve tek kaynak burasıdır. Flanşa
    cıvatalanmış bir şeyin (kamera braketi) pozunu, kola verilebilecek bir
    TCP hedefine çevirmek isteyen her araç bu ofseti bilmek zorunda —
    ör. app/kalibrasyon_ic.py. İkinci bir yerde okunsaydı alet değiştiği
    gün biri güncellenip diğeri unutulurdu ve fark 60 mm'lik sessiz bir
    kaymadır.
    """
    alet_yolu = ayarlar.varsa(hucre_cfg, "alet.tanim_dosyasi")
    if alet_yolu is None:
        return _OFSETSIZ
    ofset = ayarlar.al(ayarlar.yukle(str(alet_yolu)), "alet.uc_ofseti")
    return Poz.rpy_den(ayarlar.al(ofset, "konum_m"), ayarlar.al(ofset, "rpy_rad"))


def _aleti_tak(surucu: RobotDriver, hucre_cfg: dict[str, Any]) -> None:
    """Hücrede flanşa takılı olan aletin TCP ofsetini sürücüye bildirir.

    ALETİN YERİ BURASI, robot.yaml DEĞİL. Tornavida ucu robotun bir özelliği
    değildir; aynı kola yarın vantuz takılır. Hangi aletin takılı olduğunu
    cell.yaml söyler, ölçüsünü config/tools/*.yaml taşır, sürücü ikisini de
    bilmez — yalnız kendisine söylenen ofseti uygular (PROJE.md §4).
    """
    surucu.uc_ofseti_ayarla(alet_ofseti(hucre_cfg))


def parca_sahnesi_yap(
    hucre_cfg: dict[str, Any],
    kol: RobotDriver,
) -> Optional["ParcaSahnesi"]:
    """İşlenecek parçayı sahneye koyan nesneyi kurar — yalnız simülasyonda.

    Gerçek hücrede parçayı operatör masaya koyar; orada bu işin yazılım
    karşılığı yoktur ve None döner. Çağıran taraf None gelebileceğini varsayar,
    böylece aynı uygulama kodu iki ortamda da çalışır.

    Dönen nesne ölçüm için gerçek (ground truth) delik konumlarını da bilir;
    dedektörün sapması bunlara karşı ölçülür (PROJE.md §3).
    """
    if str(ayarlar.al(hucre_cfg, "surucu.tip")) != _TIP_SIM:
        return None

    from sim.pybullet_driver import PyBulletDriver
    from sim.sahne import ParcaSahnesi

    if not isinstance(kol, PyBulletDriver):
        raise SurucuHatasi("parca sahnesi ayni simulasyonu paylasan bir sim surucusu ister")

    parca_cfg = ayarlar.yukle(ayarlar.al(hucre_cfg, "hucre.parca.tanim_dosyasi"))
    return ParcaSahnesi(parca_cfg, hucre_cfg, kol.istemci())


def kalibrasyon_hedefi_yap(
    hucre_cfg: dict[str, Any],
    kol: RobotDriver,
) -> Optional["SatrancTahtasi"]:
    """Kalibrasyon tahtasını sahneye koyan nesneyi kurar — yalnız simülasyonda.

    Gerçek hücrede tahtayı operatör masaya koyar ve None döner; kalibrasyon
    aracı iki ortamda da aynı kodu koşar, yalnız tahtanın nereden geldiği
    değişir (parca_sahnesi_yap ile aynı kalıp).
    """
    if str(ayarlar.al(hucre_cfg, "surucu.tip")) != _TIP_SIM:
        return None

    from sim.pybullet_driver import PyBulletDriver
    from sim.sahne import SatrancTahtasi

    if not isinstance(kol, PyBulletDriver):
        raise SurucuHatasi(
            "kalibrasyon hedefi ayni simulasyonu paylasan bir sim surucusu ister"
        )

    return SatrancTahtasi(ayarlar.al(hucre_cfg, "kalibrasyon.ic"), kol.istemci())


def kamera_yap(
    hucre_cfg: dict[str, Any],
    kol: RobotDriver | None = None,
) -> Camera:
    """Ayar dosyasının söylediği kamerayı kurar (bağlamaz).

    'ucta' modundaki sanal kamera, uç pozunu okumak için kola ihtiyaç duyar;
    kol soyut tip olarak geçilir.
    """
    tip = str(ayarlar.al(hucre_cfg, "kamera_surucusu.tip"))
    if tip == _TIP_SIM:
        from sim.pybullet_camera import PyBulletCamera
        from sim.pybullet_driver import PyBulletDriver

        if not isinstance(kol, PyBulletDriver):
            raise SurucuHatasi(
                "sanal kamera ayni simulasyonu paylasan bir sim surucusu ister"
            )
        return PyBulletCamera(hucre_cfg, kol.istemci(), kol)
    if tip == _TIP_TELEFON:
        # Tripoda sabit, kola bagli degil: kol gerekmez.
        from driver.telefon_kamera import TelefonKamera

        return TelefonKamera(hucre_cfg)
    raise SurucuHatasi(f"bilinmeyen kamera tipi: {tip}")


def dedektor_yap(
    vision_cfg: dict[str, Any],
    parca_cfg: dict[str, Any],
    hucre_cfg: dict[str, Any],
) -> Detector:
    """Ayar dosyasının söylediği dedektörü kurar.

    Üst katman hangi algoritmanın bağlı olduğunu bilmez; öğrenme tabanlı bir
    dedektör eklendiğinde değişecek yer yalnızca vision.yaml'daki tip değeri
    ve aşağıdaki eşlemedir.

    Üç ayar da gerekir: nasıl bakılacağı (vision), ne aranacağı (parca) ve
    hangi düzlemde aranacağı (hucre.calisma_yuzeyi_yuksekligi_m).
    """
    tip = str(ayarlar.al(vision_cfg, "dedektor.tip"))
    if tip == _TIP_PLAKA_OPENCV:
        from vision.plaka_dedektoru import PlakaDedektoru

        return PlakaDedektoru(vision_cfg, parca_cfg, hucre_cfg)
    raise SurucuHatasi(f"bilinmeyen dedektor tipi: {tip}")
