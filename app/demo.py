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

from common import ayarlar, fabrika  # noqa: E402
from common import log as loglama  # noqa: E402
from driver.base import DurumKodu, Poz, RobotDriver, SurucuHatasi  # noqa: E402
from driver.camera import Camera  # noqa: E402

_kayitci = logging.getLogger("app.demo")

# Tuş adı -> OpenCV kodu. Ayar değeri değil, isim tablosudur.
_OZEL_TUSLAR = {"esc": 27}

_TIP_EKLEM = "eklem"
_TIP_POZ = "poz"
_TIP_DOGRUSAL = "dogrusal"


def main() -> int:
    robot_cfg = ayarlar.yukle("robot.yaml")
    hucre_cfg = ayarlar.yukle("cell.yaml")
    loglama.kur(ayarlar.al(hucre_cfg, "log"))

    kol = fabrika.robot_surucusu_yap(robot_cfg, hucre_cfg)
    kol.baglan()
    kamera = fabrika.kamera_yap(hucre_cfg, kol)
    kamera.baglan()

    # Simülasyonda parçayı sahneye biz koyarız; gerçek hücrede operatör koyar
    # ve fabrika None döner. Parça her koşuda ayar dosyasındaki aralıklardan
    # seçilen bir poza konur — fikstürsüz senaryonun ta kendisi.
    parca_sahnesi = fabrika.parca_sahnesi_yap(hucre_cfg, kol)
    if parca_sahnesi is not None:
        parca_sahnesi.yerlestir()

    pencere_adi = str(ayarlar.al(hucre_cfg, "demo.pencere_adi"))
    cikis_kodlari = _cikis_kodlari(ayarlar.al(hucre_cfg, "demo.cikis_tuslari"))
    bekleme_s = float(ayarlar.al(hucre_cfg, "demo.poz_bekleme_s"))

    loglama.olay(
        _kayitci,
        "demo_basladi",
        poz_sayisi=len(ayarlar.al(hucre_cfg, "demo.pozlar")),
        kamera_modu=ayarlar.al(hucre_cfg, "kamera.mod"),
    )

    try:
        for sira, poz_cfg in enumerate(ayarlar.al(hucre_cfg, "demo.pozlar"), start=1):
            if not _poza_git(kol, kamera, poz_cfg, sira, pencere_adi, cikis_kodlari):
                break
            if not _bekle(kol, kamera, bekleme_s, pencere_adi, cikis_kodlari):
                break
    except SurucuHatasi as hatasi:
        loglama.hata(_kayitci, "demo_kesildi", sebep=type(hatasi).__name__, mesaj=str(hatasi))
        return 1
    finally:
        kamera.kes()
        kol.kes()
        cv2.destroyAllWindows()

    loglama.olay(_kayitci, "demo_bitti")
    return 0


def _poza_git(
    kol: RobotDriver,
    kamera: Camera,
    poz_cfg: dict[str, Any],
    sira: int,
    pencere_adi: str,
    cikis_kodlari: set[int],
) -> bool:
    """Bir hedefe gider ve varana kadar kamerayı göstermeye devam eder.

    Kullanıcı çıkış tuşuna bastıysa False döner.
    """
    ad = str(ayarlar.al(poz_cfg, "ad"))
    tip = str(ayarlar.al(poz_cfg, "tip"))
    loglama.olay(_kayitci, "poz_basladi", sira=sira, ad=ad, tip=tip)

    if tip == _TIP_EKLEM:
        kol.eklem_git(ayarlar.al(poz_cfg, "eklem_acilari_rad"))
    elif tip in (_TIP_POZ, _TIP_DOGRUSAL):
        hedef_poz_robot_tabaninda = Poz.rpy_den(
            ayarlar.al(poz_cfg, "konum_m"), ayarlar.al(poz_cfg, "rpy_rad")
        )
        if tip == _TIP_POZ:
            kol.poz_git(hedef_poz_robot_tabaninda)
        else:
            kol.dogrusal_git(hedef_poz_robot_tabaninda)
    else:
        raise SurucuHatasi(f"bilinmeyen demo poz tipi: {tip}")

    baslangic_s = kol.durum_al().zaman_damgasi_s
    while not kol.bitti_mi():
        if not _kareyi_goster(kamera, pencere_adi, cikis_kodlari):
            kol.dur()
            return False

    durum = kol.durum_al()
    olcum = {
        "sira": sira,
        "ad": ad,
        "durum": durum.durum.value,
        "sure_s": durum.zaman_damgasi_s - baslangic_s,
        "uc_konumu_robot_tabaninda_m": durum.uc_pozu_robot_tabaninda.konum_m,
    }
    if durum.durum is DurumKodu.HAZIR:
        loglama.olay(_kayitci, "poz_bitti", **olcum)
    else:
        loglama.uyari(_kayitci, "poz_basarisiz", **olcum)
    return True


def _bekle(
    kol: RobotDriver,
    kamera: Camera,
    sure_s: float,
    pencere_adi: str,
    cikis_kodlari: set[int],
) -> bool:
    """Pozlar arasında bekler; bu sırada simülasyon ve görüntü akmaya devam eder."""
    baslangic_s = kol.durum_al().zaman_damgasi_s
    while kol.durum_al().zaman_damgasi_s - baslangic_s < sure_s:
        if not _kareyi_goster(kamera, pencere_adi, cikis_kodlari):
            return False
    return True


def _kareyi_goster(kamera: Camera, pencere_adi: str, cikis_kodlari: set[int]) -> bool:
    """Bir kare alıp gösterir. Çıkış tuşuna basıldıysa False döner."""
    kare = kamera.kare_al()
    cv2.imshow(pencere_adi, kare.renk)
    # waitKey olmadan pencere çizilmez; 1 ms bekleme olay döngüsünü çevirir.
    tus = cv2.waitKey(1) & 0xFF
    if tus in cikis_kodlari:
        loglama.olay(_kayitci, "kullanici_cikisi", tus=tus)
        return False
    return True


def _cikis_kodlari(tus_adlari: list[str]) -> set[int]:
    return {_OZEL_TUSLAR.get(str(ad).lower(), ord(str(ad)[:1])) for ad in tus_adlari}


if __name__ == "__main__":
    sys.exit(main())
