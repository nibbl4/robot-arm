"""Dedektör nerede kopuyor — sentetik bozunum süpürmesi (PROJE.md §3, Faz 15).

ÜRETİM KODU DEĞİŞMEZ. Bu araç, kamera ile dedektör ARASINA girip kareyi
bozar ve şiddeti artırarak kopma noktasını arar. Dedektör bozunumdan
habersizdir; ölçtüğümüz şey bugünkü hâlinin dayanıklılığıdır.

NEDEN ŞİMDİ: bugünkü bütün eşikler PyBullet'ın gürültüsüz, gölgesiz, tek
parçalı sahnesine göre ayarlı. Gerçek kamera geldiğinde hangi sürprizin
çıkacağını önceden bilmek, o gün "kalibrasyon mu yanlış, mercek mi kötü, kod
mu eksik" sorusunu aynı anda sormaktan ucuzdur.

ÇIKTI KAYITTIR, DÜZELTME DEĞİL. Hangi bozunumun düzeltileceği ayrı ve
sonraki bir karardır — ölçmeden düzeltmek, simülasyonda kazanıp gerçekte
kaybetmektir.

    .venv/bin/python app/dayaniklilik_olcum.py
    .venv/bin/python app/dayaniklilik_olcum.py --bozunum gama parlama
"""

from __future__ import annotations

import argparse
import dataclasses
import logging
import statistics
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Optional

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from common import ayarlar, fabrika  # noqa: E402
from common import log as loglama  # noqa: E402
from driver.base import DurumKodu, Poz, SurucuHatasi  # noqa: E402
from driver.camera import Kare  # noqa: E402
from vision import bozunum as bozunum_modulu  # noqa: E402
from vision.detector import TIP_DELIK  # noqa: E402

_kayitci = logging.getLogger("app.dayaniklilik")


@dataclass
class SeviyeSonucu:
    """Bir bozunum şiddetinde toplanan sayılar."""

    siddet: float
    gercek_delik: int = 0
    kacirilan: int = 0
    yanlis_tespit: int = 0
    sapmalar_mm: list[float] = field(default_factory=list)

    @property
    def ortalama_sapma_mm(self) -> float:
        return statistics.mean(self.sapmalar_mm) if self.sapmalar_mm else 0.0

    @property
    def en_kotu_sapma_mm(self) -> float:
        return max(self.sapmalar_mm) if self.sapmalar_mm else 0.0

    @property
    def bulunma_orani(self) -> float:
        if self.gercek_delik == 0:
            return 0.0
        return (self.gercek_delik - self.kacirilan) / self.gercek_delik


def kopma_mu(
    seviye: SeviyeSonucu,
    azami_kacirilan: int,
    azami_yanlis: int,
    hedef_ortalama_mm: float,
    hedef_en_kotu_mm: float,
    gorunmezlik_bekleniyor: bool = False,
) -> str:
    """Bu şiddet kopma sayılır mı; sayılıyorsa SEBEBİ döner, yoksa boş dize.

    Sebep döndürmek kasıtlı: "koptu" demek yetmez, ölçümü okuyan kişi neyin
    koptuğunu bilmeli. Kaçırılan delik ile büyüyen sapma bambaşka iki
    arızadır — biri kolu deliğe hiç göndermez, öteki yanlış yere gönderir.

    `gorunmezlik_bekleniyor`: örtüşme ve kadraj kaymasında delik KAYBI
    beklenen sonuçtur, kusur değil — delik gerçekten görünmüyor ve
    görünmeyeni bulmadı diye dedektöre "koptu" demek yanlış olur. O iki
    bozunumda sorulan soru şudur: görünmeye devam eden delikler hâlâ doğru
    okunuyor mu, ve olmayan delik uyduruluyor mu.
    """
    if not gorunmezlik_bekleniyor and seviye.kacirilan > azami_kacirilan:
        return f"kacirilan={seviye.kacirilan}"
    if seviye.yanlis_tespit > azami_yanlis:
        return f"yanlis_tespit={seviye.yanlis_tespit}"
    if seviye.ortalama_sapma_mm > hedef_ortalama_mm:
        return f"ortalama_sapma={seviye.ortalama_sapma_mm:.3f}mm"
    if seviye.en_kotu_sapma_mm > hedef_en_kotu_mm:
        return f"en_kotu_sapma={seviye.en_kotu_sapma_mm:.3f}mm"
    return ""


def _bozuk_kare(kare: Kare, ad: str, siddet: float, ic_parametreler=None) -> Kare:
    """Kareyi bozar. Kadraj kayması burada UYGULANMAZ — parça dünyada kayar."""
    if siddet == 0.0 and ad not in (
        bozunum_modulu.GAMA_KARARTMA,
        bozunum_modulu.GAMA_AYDINLATMA,
    ):
        return kare
    return Kare(
        renk=bozunum_modulu.uygula(kare.renk, ad, siddet, ic_parametreler),
        derinlik_m=kare.derinlik_m,
        zaman_damgasi_s=kare.zaman_damgasi_s,
    )


def _turu_olc(
    dedektor,
    kamera,
    parca_sahnesi,
    seviye: SeviyeSonucu,
    ad: str,
    eslesme_kati: float,
) -> None:
    kamera_pozu_dunyada = kamera.poz_al_dunyada()
    kare = kamera.kare_al()
    ic_parametreler = kamera.ic_parametreler()
    if ad in bozunum_modulu.GORUNTU_BOZUNUMLARI:
        kare = _bozuk_kare(kare, ad, seviye.siddet, ic_parametreler)
    if ad == bozunum_modulu.MERCEK_BUKULMESI_KALIBRELI:
        # Kalibrasyon bükülmeyi BİLİYOR: dedektöre aynı k1 verilir. Bilmeyen
        # durum (`mercek_bukulmesi`) iç parametrelere dokunmaz.
        ic_parametreler = dataclasses.replace(
            ic_parametreler, distorsiyon=(-seviye.siddet, 0.0, 0.0, 0.0, 0.0)
        )

    tespitler = dedektor.bul(kare, ic_parametreler, kamera_pozu_dunyada)
    delik_tespitleri = [t for t in tespitler if t.tip == TIP_DELIK]

    gercek_delikler = list(parca_sahnesi.delikler())
    seviye.gercek_delik += len(gercek_delikler)
    eslesenler: set[str] = set()

    for tespit in delik_tespitleri:
        en_yakin, uzaklik_m = None, float("inf")
        for delik in gercek_delikler:
            fark = _yatay_uzaklik_m(tespit.poz_dunyada, delik.merkez_pozu_dunyada)
            if fark < uzaklik_m:
                en_yakin, uzaklik_m = delik, fark
        if en_yakin is None or uzaklik_m > (en_yakin.cap_m / 2.0) * eslesme_kati:
            seviye.yanlis_tespit += 1
            continue
        eslesenler.add(en_yakin.ad)
        seviye.sapmalar_mm.append(uzaklik_m * 1000.0)

    seviye.kacirilan += sum(1 for d in gercek_delikler if d.ad not in eslesenler)


def _yatay_uzaklik_m(sol: Poz, sag: Poz) -> float:
    return float(
        ((sol.konum_m[0] - sag.konum_m[0]) ** 2
         + (sol.konum_m[1] - sag.konum_m[1]) ** 2) ** 0.5
    )


def _yerlesim_pozu(parca_sahnesi, hucre_cfg, parca_cfg, kayma_m: float) -> Optional[Poz]:
    """Kadraj kayması için parçanın dünyadaki yeri — zarf merkezinden itilmiş.

    Görüntüyü ötelemek yerine parça kaydırılıyor: boşalan piksellere olmayan
    bir içerik uydurmak ölçümü yalancı yapardı. Parçayı gerçekten kadrajın
    dışına itmek ise kameranın göreceği şeyin ta kendisidir.
    """
    if kayma_m == 0.0:
        return None
    aralik = ayarlar.varsa(parca_cfg, "simulasyon.yerlesim.rastgele")
    if aralik is None:
        aralik = ayarlar.al(
            hucre_cfg, "hucre.parca.simulasyon_varsayilanlari.yerlesim.rastgele"
        )
    x_alt, x_ust = (float(d) for d in ayarlar.al(aralik, "x_araligi_m"))
    y_alt, y_ust = (float(d) for d in ayarlar.al(aralik, "y_araligi_m"))
    z = float(ayarlar.al(hucre_cfg, "hucre.calisma_yuzeyi_yuksekligi_m")) + float(
        ayarlar.al(parca_cfg, "parca.govde.boyut_m")[2]
    ) / 2.0
    # Kayma +y yönünde: tarama_merkez pozunda kamera oraya bakıyor ve parça
    # o eksende kadrajdan çıkıyor.
    return Poz.rpy_den(
        [(x_alt + x_ust) / 2.0, (y_alt + y_ust) / 2.0 + kayma_m, z],
        [0.0, 0.0, 0.0],
    )


def _bozunumu_supur(
    ad: str,
    siddetler: list[float],
    hucre: dict[str, Any],
    ayar: dict[str, Any],
) -> list[tuple[SeviyeSonucu, str]]:
    satirlar: list[tuple[SeviyeSonucu, str]] = []
    for siddet in siddetler:
        seviye = SeviyeSonucu(siddet=float(siddet))
        for _ in range(ayar["tur_sayisi"]):
            poz = None
            if ad == bozunum_modulu.KADRAJ_KAYMASI:
                poz = _yerlesim_pozu(
                    hucre["sahne"], hucre["hucre_cfg"], hucre["parca_cfg"], float(siddet)
                )
            hucre["sahne"].yerlestir(poz)
            _turu_olc(
                hucre["dedektor"], hucre["kamera"], hucre["sahne"],
                seviye, ad, ayar["eslesme_kati"],
            )
        sebep = kopma_mu(
            seviye, ayar["azami_kacirilan"], ayar["azami_yanlis_tespit"],
            ayar["hedef_ortalama_mm"], ayar["hedef_en_kotu_mm"],
            gorunmezlik_bekleniyor=ad in ayar["gorunmezlik_bekleniyor"],
        )
        satirlar.append((seviye, sebep))
        loglama.olay(
            _kayitci, "dayaniklilik_seviyesi", bozunum=ad, siddet=float(siddet),
            bulunma_orani=round(seviye.bulunma_orani, 3),
            kacirilan=seviye.kacirilan, yanlis_tespit=seviye.yanlis_tespit,
            ortalama_sapma_mm=round(seviye.ortalama_sapma_mm, 3),
            en_kotu_sapma_mm=round(seviye.en_kotu_sapma_mm, 3),
            kopma=sebep or "-",
        )
        if sebep:
            # Kopma noktası bulundu; daha yüksek şiddet yeni bilgi vermez.
            break
    return satirlar


def _tabloyu_yaz(ad: str, satirlar: list[tuple[SeviyeSonucu, str]]) -> None:
    print(f"\n### {ad}")
    print(f"{'siddet':>8} {'bulunma':>8} {'kacirilan':>10} {'yanlis':>7} "
          f"{'ort_mm':>8} {'en_kotu_mm':>11}  kopma")
    for seviye, sebep in satirlar:
        print(
            f"{seviye.siddet:8.2f} {seviye.bulunma_orani:7.0%} "
            f"{seviye.kacirilan:10d} {seviye.yanlis_tespit:7d} "
            f"{seviye.ortalama_sapma_mm:8.3f} {seviye.en_kotu_sapma_mm:11.3f}"
            f"  {sebep or '-'}"
        )
    kopan = [s for s, sebep in satirlar if sebep]
    if kopan:
        print(f"  -> KOPMA {kopan[0].siddet:g} seviyesinde")
    else:
        print(f"  -> denenen en yuksek seviyede ({satirlar[-1][0].siddet:g}) KOPMADI")


def main(argv: Optional[list[str]] = None) -> int:
    secenekler = _secenekleri_oku(argv)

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
    parca_sahnesi = fabrika.parca_sahnesi_yap(hucre_cfg, kol)
    if parca_sahnesi is None:
        loglama.hata(_kayitci, "olcum_yapilamaz", sebep="gercek_konum_bilinmiyor")
        return 1

    parca_cfg = ayarlar.yukle(ayarlar.al(hucre_cfg, "hucre.parca.tanim_dosyasi"))
    dedektor = fabrika.dedektor_yap(vision_cfg, parca_cfg, hucre_cfg)

    tarife = ayarlar.al(vision_cfg, "dayaniklilik")
    ayar = {
        "tur_sayisi": int(ayarlar.al(tarife, "tur_sayisi")),
        "azami_kacirilan": int(ayarlar.al(tarife, "azami_kacirilan")),
        "azami_yanlis_tespit": int(ayarlar.al(tarife, "azami_yanlis_tespit")),
        # Sapma sınırı §3'ün hedefinden gelir, burada tekrar yazılmaz.
        "hedef_ortalama_mm": float(ayarlar.al(vision_cfg, "olcum.hedef_ortalama_sapma_mm")),
        "hedef_en_kotu_mm": float(ayarlar.al(vision_cfg, "olcum.hedef_en_kotu_sapma_mm")),
        "eslesme_kati": float(ayarlar.al(vision_cfg, "olcum.eslesme_yaricap_kati")),
        "gorunmezlik_bekleniyor": set(ayarlar.al(tarife, "gorunmezlik_bekleniyor")),
    }
    bozunumlar = ayarlar.al(tarife, "bozunumlar")
    secilen = secenekler.bozunum or list(bozunumlar)

    hucre = {
        "dedektor": dedektor, "kamera": kamera, "sahne": parca_sahnesi,
        "hucre_cfg": hucre_cfg, "parca_cfg": parca_cfg,
    }

    try:
        if not _tarama_pozuna_git(kol, robot_cfg, hucre_cfg):
            loglama.hata(_kayitci, "tarama_pozuna_gidilemedi")
            return 1
        loglama.olay(
            _kayitci, "dayaniklilik_basladi",
            bozunum=len(secilen), tur=ayar["tur_sayisi"],
        )
        ozet = {}
        for ad in secilen:
            if ad not in bozunumlar:
                loglama.hata(_kayitci, "bilinmeyen_bozunum", bozunum=ad)
                return 1
            satirlar = _bozunumu_supur(
                ad, list(ayarlar.al(bozunumlar, ad)), hucre, ayar
            )
            _tabloyu_yaz(ad, satirlar)
            kopan = [s for s, sebep in satirlar if sebep]
            ozet[ad] = kopan[0].siddet if kopan else None
    except SurucuHatasi as hatasi:
        loglama.hata(
            _kayitci, "dayaniklilik_kesildi",
            sebep=type(hatasi).__name__, mesaj=str(hatasi),
        )
        return 1
    finally:
        kamera.kes()
        kol.kes()

    loglama.olay(
        _kayitci, "dayaniklilik_bitti",
        **{ad: ("kopmadi" if siddet is None else siddet) for ad, siddet in ozet.items()},
    )
    return 0


def _tarama_pozuna_git(kol, robot_cfg: dict, hucre_cfg: dict) -> bool:
    kol.eklem_git(ayarlar.al(robot_cfg, "robot.baslangic_eklem_acilari_rad"))
    while not kol.bitti_mi():
        pass
    tarama = ayarlar.al(hucre_cfg, "tarama.pozlar")[0]
    kol.poz_git(
        Poz.rpy_den(ayarlar.al(tarama, "konum_m"), ayarlar.al(tarama, "rpy_rad"))
    )
    while not kol.bitti_mi():
        pass
    return kol.durum_al().durum is DurumKodu.HAZIR


def _secenekleri_oku(argv: Optional[list[str]]) -> argparse.Namespace:
    ayristirici = argparse.ArgumentParser(
        description="Dedektörün sentetik bozunumlar altında kopma noktalarını ölçer"
    )
    ayristirici.add_argument(
        "--bozunum", nargs="+",
        help="yalnız bu bozunumlar süpürülür (varsayılan: hepsi)",
    )
    return ayristirici.parse_args(argv)


if __name__ == "__main__":
    sys.exit(main())
