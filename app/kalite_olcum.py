"""Kalite kontrol ölçümü — kusurlu parçaları yakalıyor mu, sağlamı atıyor mu?

ÜRETİM KODU DEĞİŞMEZ. Simülasyon sahnesine bilerek kusur çizdirir
(`ParcaSahnesi.kusur_ayarla`), dedektör + eşleştirici + kalite hükmü hattından
geçirir ve sayar.

Okunacak sayılar:
  KALDI sütunu kusurlu senaryoda büyük olmalı (yakalama).
  GECTI sütunu kusurlu senaryoda SIFIR olmalı: kusurlu parçayı salmak en
  pahalı hatadır.
  "saglam" satırında KALDI sıfır olmalı (yanlış alarm).
  TEKRAR sütunu ikisine de sayılmaz; "emin değilim" demektir.
  dogru_bulgu: kusurlu delikte hükmün doğru ADI koyduğu tur sayısı.

    .venv/bin/python app/kalite_olcum.py
    .venv/bin/python app/kalite_olcum.py --tur 10
"""

from __future__ import annotations

import argparse
import logging
import statistics
import sys
from pathlib import Path
from typing import Optional

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from app.dayaniklilik_olcum import _tarama_pozuna_git  # noqa: E402
from common import ayarlar, fabrika  # noqa: E402
from common import log as loglama  # noqa: E402
from common import parca_modeli  # noqa: E402
from driver.base import SurucuHatasi  # noqa: E402
from vision import eslestirici  # noqa: E402
from vision.detector import TIP_DELIK  # noqa: E402
from yetenek import kalite  # noqa: E402

_kayitci = logging.getLogger("app.kalite_olcum")

# (ad, dolu_olanlar, kusurlar, beklenen bulgu | None = sağlam)
_PIM = [0, 0]
_VIDA = [1, 1]
SENARYOLAR: list[tuple[str, list, list, Optional[str]]] = [
    ("saglam", [_PIM], [], None),
    ("acilmamis_vida", [_PIM], [{"satir_sutun": _VIDA, "tur": "acilmamis"}],
     kalite.BULGU_ACILMAMIS),
    ("kayma_0.5mm", [_PIM], [{"satir_sutun": _VIDA, "tur": "kaymis", "deger": 0.0005}],
     kalite.BULGU_KAYMIS),
    ("kayma_1mm", [_PIM], [{"satir_sutun": _VIDA, "tur": "kaymis", "deger": 0.001}],
     kalite.BULGU_KAYMIS),
    ("kayma_2mm", [_PIM], [{"satir_sutun": _VIDA, "tur": "kaymis", "deger": 0.002}],
     kalite.BULGU_KAYMIS),
    ("kayma_4mm", [_PIM], [{"satir_sutun": _VIDA, "tur": "kaymis", "deger": 0.004}],
     kalite.BULGU_KAYMIS),
    ("cap_x1.10", [_PIM], [{"satir_sutun": _VIDA, "tur": "buyuk", "deger": 1.10}],
     kalite.BULGU_CAP_HATALI),
    ("cap_x1.25", [_PIM], [{"satir_sutun": _VIDA, "tur": "buyuk", "deger": 1.25}],
     kalite.BULGU_CAP_HATALI),
    ("cap_x1.50", [_PIM], [{"satir_sutun": _VIDA, "tur": "buyuk", "deger": 1.50}],
     kalite.BULGU_CAP_HATALI),
    ("pim_eksik", [], [], kalite.BULGU_ICI_YANLIS),
    ("vida_dolu", [_PIM, _VIDA], [], kalite.BULGU_ICI_YANLIS),
]


def main(argv: Optional[list[str]] = None) -> int:
    ayristirici = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ayristirici.add_argument("--tur", type=int, default=10, help="senaryo basina tur")
    secenekler = ayristirici.parse_args(argv)

    robot_cfg = ayarlar.yukle("robot.yaml")
    hucre_cfg = ayarlar.yukle("cell.yaml")
    vision_cfg = ayarlar.yukle("vision.yaml")
    loglama.kur(ayarlar.al(hucre_cfg, "log"))
    hucre_cfg["simulasyon"]["gui"] = False
    hucre_cfg["simulasyon"]["gercek_zamanli"] = False

    kol = fabrika.robot_surucusu_yap(robot_cfg, hucre_cfg)
    kol.baglan()
    kamera = fabrika.kamera_yap(hucre_cfg, kol)
    kamera.baglan()
    sahne = fabrika.parca_sahnesi_yap(hucre_cfg, kol)
    if sahne is None:
        loglama.hata(_kayitci, "olcum_yapilamaz", sebep="sahne_yok")
        return 1
    parca_cfg = ayarlar.yukle(ayarlar.al(hucre_cfg, "hucre.parca.tanim_dosyasi"))
    dedektor = fabrika.dedektor_yap(vision_cfg, parca_cfg, hucre_cfg)
    model = parca_modeli.yukle(parca_cfg)

    try:
        if not _tarama_pozuna_git(kol, robot_cfg, hucre_cfg):
            loglama.hata(_kayitci, "tarama_pozuna_gidilemedi")
            return 1
        print(f"{'senaryo':<16}{'tur':>4} {'GECTI':>6} {'KALDI':>6} {'TEKRAR':>7} "
              f"{'dogru_bulgu':>12} {'masum_isaret':>13}")
        saglam_artik: list[float] = []
        saglam_cap: list[float] = []
        for ad, dolu, kusurlar, beklenen in SENARYOLAR:
            sahne.kusur_ayarla([tuple(d) for d in dolu], kusurlar)
            sayac = {kalite.HUKUM_GECTI: 0, kalite.HUKUM_KALDI: 0,
                     kalite.HUKUM_TEKRAR_BAK: 0}
            dogru = 0
            masum = 0
            for _ in range(secenekler.tur):
                sahne.yerlestir()
                kare = kamera.kare_al()
                tespitler = dedektor.bul(
                    kare, kamera.ic_parametreler(), kamera.poz_al_dunyada()
                )
                delikler = [t for t in tespitler if t.tip == TIP_DELIK]
                oturtma = eslestirici.oturt(delikler, model, vision_cfg)
                hukum = kalite.degerlendir(oturtma, model, vision_cfg)
                sayac[hukum.hukum] += 1
                # Kusur deliği: pim senaryosunda pim, ötekilerde vida.
                kusurlu_ad = "pim_0_0" if ad == "pim_eksik" else "vida_1_1"
                # Kusursuz bir deliğe kusur yazıldıysa o "masum işaret"tir;
                # hüküm doğru olsa bile operatörü yanlış deliğe yöneltir.
                masum += sum(
                    1 for b in hukum.kusurlar()
                    if b.ad != kusurlu_ad
                    and not (ad == "vida_dolu" and b.ad == "pim_0_0")
                )
                if beklenen is not None and any(
                    b.bulgu == beklenen and b.ad == kusurlu_ad
                    for b in hukum.bulgular
                ):
                    dogru += 1
                if ad == "saglam":
                    for b in hukum.bulgular:
                        if b.sapma_mm is not None:
                            saglam_artik.append(b.sapma_mm)
                        if b.cap_mm is not None:
                            saglam_cap.append(b.cap_mm)
            print(f"{ad:<16}{secenekler.tur:>4} {sayac['gecti']:>6} {sayac['kaldi']:>6} "
                  f"{sayac['tekrar_bak']:>7} "
                  f"{(str(dogru) if beklenen else '-'):>12} {masum:>13}")
        if saglam_artik:
            print(f"\nsaglam parca gurultusu: artik ort {statistics.mean(saglam_artik):.3f} mm, "
                  f"en kotu {max(saglam_artik):.3f} mm; "
                  f"cap ort {statistics.mean(saglam_cap):.3f} mm "
                  f"(min {min(saglam_cap):.3f}, max {max(saglam_cap):.3f})")
    except SurucuHatasi as hatasi:
        loglama.hata(_kayitci, "kalite_olcum_kesildi", mesaj=str(hatasi))
        return 1
    finally:
        kamera.kes()
        kol.kes()
    return 0


if __name__ == "__main__":
    sys.exit(main())
