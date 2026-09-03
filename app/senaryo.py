"""Senaryo koşucusu — tarifteki yetenekleri dizer ve sapmayı ölçer.

Bu dosyada **tek bir koordinat sayısı yoktur**. Nereye gidileceği görüntüden,
nasıl gidileceği tariften gelir. PROJE.md §4'ün "uygulama kodunda sabit
koordinat" yasağının sınavı budur: `git(0.3, 0.2, 0.1)` yazıldığı an ikinci
müşteride kod forklanmış olur.

Ölçtüğü şey §3'ün BİRİNCİL ölçütüdür: uç indiğinde delik merkezinden sapma.
Sayı tek başına yetmez, bileşenlerine ayrılır:

    toplam  = uç TCP'si (fiili)  ↔ gerçek delik merkezi
    ├─ hedef bileşeni = hedef poz ↔ gerçek delik merkezi   (görüntü hatası)
    └─ kol bileşeni   = uç TCP'si ↔ hedef poz              (kinematik+kontrol)

Ayrım olmazsa sapma büyüdüğünde nereye bakılacağı bilinmez.

Gerçek delik konumları YALNIZCA ölçüm içindir; senaryonun kendisi onları
görmez (sim/sahne.py dosya başındaki nota bakınız).
"""

from __future__ import annotations

import argparse
import logging
import math
import statistics
import sys
from collections import Counter
from pathlib import Path
from typing import Any, Optional

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from common import ayarlar, fabrika, parca_modeli  # noqa: E402
from common import log as loglama  # noqa: E402
from driver.base import SurucuHatasi  # noqa: E402
from yetenek import tarama as tarama_yetenegi  # noqa: E402
from yetenek.dolasma import hedefleri_dolas  # noqa: E402
from yetenek.hucre import Hucre  # noqa: E402

_kayitci = logging.getLogger("app.senaryo")


class Sonuc:
    """Bir senaryo koşusunun biriktirilmiş ölçümleri."""

    def __init__(self) -> None:
        self.tur = 0
        self.tamamlanan_tur = 0
        self.tarama_basarisiz = 0

        # §3 birincil ölçüt ve bileşenleri (mm)
        self.toplam_sapmalar: list[float] = []
        self.hedef_bilesenleri: list[float] = []
        self.kol_bilesenleri: list[float] = []

        self.delik_sureleri_s: list[float] = []
        self.tur_sureleri_s: list[float] = []
        self.dokunus = 0
        self.basarisiz_dokunus = 0
        self.sebepler: Counter = Counter()
        # Hedef olmaması gereken bir deliğe gidildi mi — sapma ölçüsünde
        # ASLA görünmeyecek, ama üretimde parçayı bozacak hata.
        self.yanlis_delige_gidildi = 0

    def rapor(self) -> dict[str, Any]:
        if not self.toplam_sapmalar:
            return {"durum": "hicbir delige inilmedi", "tur": self.tur}
        return {
            "tur": self.tur,
            "tamamlanan_tur": self.tamamlanan_tur,
            "tarama_basarisiz": self.tarama_basarisiz,
            "dokunus": self.dokunus,
            "basarisiz_dokunus": self.basarisiz_dokunus,
            "yanlis_delige_gidildi": self.yanlis_delige_gidildi,
            "sebepler": dict(self.sebepler),
            # --- §3 birincil ölçüt ---
            "toplam_ortalama_sapma_mm": _yuvarla(self.toplam_sapmalar, statistics.mean),
            "toplam_medyan_sapma_mm": _yuvarla(self.toplam_sapmalar, statistics.median),
            "toplam_en_kotu_sapma_mm": _yuvarla(self.toplam_sapmalar, max),
            # --- bileşenler ---
            "hedef_ortalama_mm": _yuvarla(self.hedef_bilesenleri, statistics.mean),
            "hedef_en_kotu_mm": _yuvarla(self.hedef_bilesenleri, max),
            "kol_ortalama_mm": _yuvarla(self.kol_bilesenleri, statistics.mean),
            "kol_en_kotu_mm": _yuvarla(self.kol_bilesenleri, max),
            # --- ikincil ölçütler (§3) ---
            "delik_basina_sure_s": _yuvarla(self.delik_sureleri_s, statistics.mean, 2),
            "tur_suresi_s": _yuvarla(self.tur_sureleri_s, statistics.mean, 2),
            # Dağılım: --sabit-parca ile koşulduğunda tekrarlanabilirliktir.
            "sapma_std_mm": round(statistics.pstdev(self.toplam_sapmalar), 4)
            if len(self.toplam_sapmalar) > 1
            else None,
        }


def main(argv: Optional[list[str]] = None) -> int:
    secenekler = _secenekleri_oku(argv)

    robot_cfg = ayarlar.yukle("robot.yaml")
    hucre_cfg = ayarlar.yukle("cell.yaml")
    vision_cfg = ayarlar.yukle("vision.yaml")
    senaryo_cfg = ayarlar.yukle(secenekler.senaryo)
    loglama.kur(ayarlar.al(hucre_cfg, "log"))

    # Senaryo penceresiz koşar; GUI istenirse ayardan değil bayraktan gelir
    # çünkü bu bir ölçüm koşusudur, gösteri değil.
    hucre_cfg["simulasyon"]["gui"] = secenekler.gui
    hucre_cfg["simulasyon"]["gercek_zamanli"] = secenekler.gui

    kol = fabrika.robot_surucusu_yap(robot_cfg, hucre_cfg)
    kol.baglan()
    kamera = fabrika.kamera_yap(hucre_cfg, kol)
    kamera.baglan()
    parca_sahnesi = fabrika.parca_sahnesi_yap(hucre_cfg, kol)
    if parca_sahnesi is None:
        loglama.hata(_kayitci, "olcum_yapilamaz", sebep="gercek_hucrede_gercek_konum_yok")
        return 1

    parca_cfg = ayarlar.yukle(ayarlar.al(senaryo_cfg, "senaryo.parca"))
    hucre = Hucre(
        kol=kol,
        kamera=kamera,
        dedektor=fabrika.dedektor_yap(vision_cfg, parca_cfg),
        model=parca_modeli.yukle(parca_cfg),
        robot_cfg=robot_cfg,
        hucre_cfg=hucre_cfg,
        vision_cfg=vision_cfg,
    )

    sonuc = Sonuc()
    loglama.olay(
        _kayitci,
        "senaryo_basladi",
        ad=ayarlar.al(senaryo_cfg, "senaryo.ad"),
        tur=secenekler.tur,
    )

    try:
        # Tekrarlanabilirlik ölçümünde parça SABİT durur. Doğruluk ile
        # tekrarlanabilirlik farklı şeylerdir (PROJE.md §15): kamera
        # doğruluğu düzeltir, tekrarlanabilirliği DÜZELTEMEZ. Parça
        # oynarken ölçülen dağılım ikisinin toplamıdır; ayırmak için
        # fikstürsüzlüğü kapatmak gerekir.
        sabit_poz = parca_sahnesi.yerlestir() if secenekler.sabit_parca else None
        for _ in range(secenekler.tur):
            sonuc.tur += 1
            parca_sahnesi.yerlestir(sabit_poz)
            _turu_kos(hucre, senaryo_cfg, parca_sahnesi, sonuc)
    except SurucuHatasi as hatasi:
        loglama.hata(
            _kayitci, "senaryo_kesildi", sebep=type(hatasi).__name__, mesaj=str(hatasi)
        )
        return 1
    finally:
        kamera.kes()
        kol.kes()

    rapor = sonuc.rapor()
    loglama.olay(_kayitci, "senaryo_bitti", **rapor)
    return _hedefi_degerlendir(rapor, vision_cfg)


def _turu_kos(hucre: Hucre, senaryo_cfg: dict, parca_sahnesi: Any, sonuc: Sonuc) -> None:
    """Tarifteki adımları sırayla koşar ve turu ölçer."""
    tur_baslangici_s = hucre.kol.durum_al().zaman_damgasi_s
    hata_davranisi = str(ayarlar.al(senaryo_cfg, "senaryo.hata_davranisi"))
    tarama_sonucu = None

    for adim in ayarlar.al(senaryo_cfg, "senaryo.adimlar"):
        yetenek_adi = str(ayarlar.al(adim, "yetenek"))

        if yetenek_adi == "tara":
            tarama_sonucu = tarama_yetenegi.tara(hucre, adim)
            if not tarama_sonucu.basarili:
                sonuc.tarama_basarisiz += 1
                sonuc.sebepler[tarama_sonucu.sebep] += 1
                return

        elif yetenek_adi == "hedefleri_dolas":
            if tarama_sonucu is None:
                raise SurucuHatasi("tarifte 'hedefleri_dolas' oncesinde 'tara' yok")
            dolasma = hedefleri_dolas(
                hucre,
                tarama_sonucu.hedefler,
                ayarlar.al(adim, "her_hedefte"),
                hata_davranisi,
            )
            _dokunuslari_olc(dolasma, tarama_sonucu, parca_sahnesi, sonuc)

        else:
            raise SurucuHatasi(f"tarifte bilinmeyen yetenek: {yetenek_adi!r}")

    if bool(ayarlar.varsa(senaryo_cfg, "senaryo.tur_sonunda_baslangica_don", True)):
        tarama_yetenegi.baslangic_durusuna_don(hucre)

    sonuc.tamamlanan_tur += 1
    sonuc.tur_sureleri_s.append(
        hucre.kol.durum_al().zaman_damgasi_s - tur_baslangici_s
    )


def _dokunuslari_olc(
    dolasma: Any, tarama_sonucu: Any, parca_sahnesi: Any, sonuc: Sonuc
) -> None:
    """Her inişi §3'ün birincil ölçütüne çevirir.

    Gerçek delik konumları buradan okunur — senaryonun kendisi onları
    görmez. Bu ayrım şart: ölçüm için gereken bilgiyi karar yoluna sokmak,
    simülasyonda çalışıp gerçekte çalışmayan bir sistem üretir.
    """
    gercekler = {delik.ad: delik for delik in parca_sahnesi.delikler()}
    hedef_pozlari = {hedef.model_adi: hedef.poz_dunyada for hedef in tarama_sonucu.hedefler}

    for dokunus in dolasma.dokunuslar:
        sonuc.dokunus += 1
        sonuc.sebepler[dokunus.sebep] += 1
        if not dokunus.basarili:
            sonuc.basarisiz_dokunus += 1
            continue

        gercek = gercekler.get(dokunus.model_adi)
        if gercek is None:
            continue

        # Hedef olmaması gereken bir deliğe gidildi mi.
        if gercek.durum != "bos" or gercek.tip != "vida":
            sonuc.yanlis_delige_gidildi += 1

        gercek_xy = gercek.merkez_pozu_dunyada.konum_m[:2]
        uc_xy = dokunus.uc_pozu_dunyada.konum_m[:2]
        hedef_poz = hedef_pozlari.get(dokunus.model_adi)

        sonuc.toplam_sapmalar.append(math.dist(uc_xy, gercek_xy) * 1000.0)
        sonuc.kol_bilesenleri.append(dokunus.sapma_m * 1000.0)
        if hedef_poz is not None:
            sonuc.hedef_bilesenleri.append(
                math.dist(hedef_poz.konum_m[:2], gercek_xy) * 1000.0
            )
        sonuc.delik_sureleri_s.append(dokunus.sure_s)


def _hedefi_degerlendir(rapor: dict[str, Any], vision_cfg: dict) -> int:
    """Hedefe ulaşıldı mı — çıkış kodu bunu bildirir."""
    if "toplam_ortalama_sapma_mm" not in rapor:
        return 1

    hedef_ort = float(ayarlar.al(vision_cfg, "olcum.hedef_ortalama_sapma_mm"))
    hedef_kotu = float(ayarlar.al(vision_cfg, "olcum.hedef_en_kotu_sapma_mm"))
    tuttu = (
        rapor["toplam_ortalama_sapma_mm"] <= hedef_ort
        and rapor["toplam_en_kotu_sapma_mm"] <= hedef_kotu
        and rapor["basarisiz_dokunus"] == 0
        and rapor["tarama_basarisiz"] == 0
        and rapor["yanlis_delige_gidildi"] == 0
    )
    loglama.olay(
        _kayitci,
        "hedef_degerlendirmesi",
        tuttu=tuttu,
        hedef_ortalama_mm=hedef_ort,
        hedef_en_kotu_mm=hedef_kotu,
    )
    return 0 if tuttu else 1


def _yuvarla(degerler: list[float], islev, basamak: int = 4):
    """Boş listede None — "ölçülmedi" ile "sıfır çıktı" karışmasın."""
    return round(islev(degerler), basamak) if degerler else None


def _secenekleri_oku(argv: Optional[list[str]]) -> argparse.Namespace:
    ayristirici = argparse.ArgumentParser(description="Senaryo koşucusu ve sapma ölçümü")
    ayristirici.add_argument(
        "--tur", type=int, default=5,
        help="kaç tur koşulacak (her tur parçayı yeni bir poza koyar)",
    )
    ayristirici.add_argument(
        "--senaryo", default="senaryo/delik_dolasma.yaml", help="senaryo tarif dosyası",
    )
    ayristirici.add_argument(
        "--gui", action="store_true", help="pencere aç ve gerçek zamanlı koş (gösteri)",
    )
    ayristirici.add_argument(
        "--sabit-parca", action="store_true",
        help="parçayı her turda aynı poza koy (TEKRARLANABİLİRLİK ölçümü: "
             "fikstürsüzlük kapatılır, yalnız kol ölçülür)",
    )
    return ayristirici.parse_args(argv)


if __name__ == "__main__":
    sys.exit(main())
