"""Öğretme modu — operatör yeni bir parça tipini tanıtır.

PROJE.md §2 madde 8: *"Operatör yeni bir plaka tipini 10 dakika içinde
tanıtabilir."* Bu araç o maddenin komut satırı tarafıdır.

**Mantık burada DEĞİL, `yetenek/ogretme.py`'dedir.** Bu dosya yalnız
bayrakları okur, çekirdeği çağırır ve sonucu loglar. Ayrım Faz 17 içindir:
öğretme ekrandan da yapılacak (PROJE.md §10, "Faz 17 neden ayrı bir faz") ve
mantık argparse'a gömülü kalsaydı ikinci sunum onu kopyalamak zorunda
kalırdı. `yetenek/ozet.py`'nin operatör ekranı için yaptığı ayrımın aynısı.

**İş bölümü — ölçülen ile beyan edilen:**

    OPERATÖR BEYAN EDER (kumpasla ölçer, ürün bilgisinden bilir)
      plaka boyu · delik çapı · delik derinliği · vida başı çıkıntısı
      besleme yönü (yaw aralığı) · her deliğin TİPİ

    SİSTEM ÖLÇER (kamera görür)
      her deliğin plaka çerçevesindeki KONUMU

Neden bu ayrım: plaka boyu ve delik çapı tespitin ÖN KOŞULUDUR — dedektör
alan filtrelerini onlardan türetir, bilinmeden hiçbir şey bulunamaz. Delik
tipi ise optik olarak görünmez: pim deliği ile vida deliği aynıdır. Sistemin
ölçemediği bir şeye sayı vermesi, altı ay sonra kimsenin nereden geldiğini
bilemeyeceği bir sayı üretir.

Araç iki ortamda da AYNI kodu koşar (app/kalibrasyon_ic.py'nin kalıbı):
simülasyonda parçayı sim/sahne.py koyar, gerçek hücrede operatör masaya
koyar. Değişen tek şey parçanın nereden geldiğidir.

Örnek:

    .venv/bin/python app/ogretme.py --ad plaka_v2 \\
        --boy 0.12 0.08 0.006 --cap 0.012 --derinlik 0.004 \\
        --tip vida_0=pim --olc

Örnekteki ölçüler HÜCREDEKİ parçanındır (config/cell.yaml, hucre.parca).
Beyan sahnedeki plakayla uyuşmazsa dedektör yanlış ölçüde bir kontur arar,
alan süzgecini geçemez ve öğretme "plaka_bulunamadi" der.
"""

from __future__ import annotations

import argparse
import logging
import sys
import time
from pathlib import Path
from typing import Any, Optional

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from common import ayarlar  # noqa: E402
from common import log as loglama  # noqa: E402
from driver.base import SurucuHatasi  # noqa: E402
from yetenek import ogretme as cekirdek  # noqa: E402
from yetenek.hucre import Hucre  # noqa: E402

_kayitci = logging.getLogger("app.ogretme")


def main(argv: Optional[list[str]] = None) -> int:
    secenekler = _secenekleri_oku(argv)

    robot_cfg = ayarlar.yukle("robot.yaml")
    hucre_cfg = ayarlar.yukle("cell.yaml")
    vision_cfg = ayarlar.yukle("vision.yaml")
    loglama.kur(ayarlar.al(hucre_cfg, "log"))

    hucre_cfg["simulasyon"]["gui"] = secenekler.gui
    hucre_cfg["simulasyon"]["gercek_zamanli"] = secenekler.gui

    beyan_sozlugu = _beyani_kur(secenekler, vision_cfg)
    beyan = cekirdek.Beyan.sozlukten(beyan_sozlugu, ad=secenekler.ad)

    # ÜZERİNE YAZMA KONTROLÜ ÖLÇÜMDEN ÖNCE. Yedi saniye ölçüp sonunda
    # "dosya zaten var" demek, operatörün zamanını harcamanın yanında
    # hatayı ölçüme bağlı sanmasına yol açar. Arayüz aynı kuralı beyan
    # doğrulamasında uyguluyor (arayuz/ogretme_penceresi._beyani_oku).
    try:
        cikti_yolu = _cikti_yolu(secenekler)
    except cekirdek.GecersizAdHatasi as hatasi:
        # `--ad ../cell` config/parts/../cell.yaml, yani config/cell.yaml
        # demekti. PR 5'in üzerine yazma koruması bunu daralttı ama
        # kapatmadı: `--uzerine-yaz` ile birlikte hücre ayarı gerçekten
        # eziliyordu. Kapı artık çekirdekte (Faz 18 PR 6e); burada yalnız
        # yığın izi yerine anlaşılır bir ret yazılıyor.
        loglama.hata(
            _kayitci, "ogretme_baslamadi", sebep="gecersiz_ad", mesaj=str(hatasi)
        )
        return 1
    durum = cekirdek.tarif_durumu(cikti_yolu)
    if durum != cekirdek.TARIF_YOK and not secenekler.uzerine_yaz:
        loglama.hata(
            _kayitci,
            "ogretme_baslamadi",
            sebep="tarif_zaten_var",
            durum=durum,
            cikti=str(cikti_yolu),
            cozum="--uzerine-yaz",
        )
        return 1

    baslangic_s = time.monotonic()
    loglama.olay(
        _kayitci, "ogretme_basladi", ad=secenekler.ad, **_beyan_ozeti(beyan_sozlugu)
    )

    # Kurulum arayüzle ORTAK (yetenek/ogretme.hucre_kur): ayrı yazılsalardı
    # biri geçici tarifi ya da parçayı sahneye koymayı atlayabilir ve bu
    # sessizce "plaka bulunamadi" olarak görünürdü.
    try:
        with cekirdek.hucre_kur(beyan, robot_cfg, hucre_cfg, vision_cfg) as (
            hucre,
            parca_sahnesi,
        ):
            sonuc = cekirdek.olc(hucre, beyan)
    except SurucuHatasi as hatasi:
        loglama.hata(
            _kayitci, "ogretme_kesildi", sebep=type(hatasi).__name__, mesaj=str(hatasi)
        )
        return 1

    if not sonuc.kabul:
        # Eşik reddini çekirdek `ogretme_reddedildi` diye zaten yazdı; aynı
        # olayı ikinci bir adla tekrarlamak günlüğü yanıltır.
        if not sonuc.esikte_reddedildi:
            loglama.hata(
                _kayitci,
                "ogretme_basarisiz",
                sebep=sonuc.sebep,
                yaw_araligi_rad=beyan_sozlugu["yaw_araligi_rad"],
            )
        return 1

    tarif = cekirdek.tarife_cevir(beyan, sonuc)
    cekirdek.yaz(
        cikti_yolu, tarif, sonuc.ogretme, uzerine_yaz=secenekler.uzerine_yaz
    )

    gecen_s = time.monotonic() - baslangic_s
    loglama.olay(
        _kayitci,
        "ogretme_bitti",
        ad=secenekler.ad,
        delik=len(sonuc.delikler),
        tur=sonuc.tur_sayisi,
        elenen_kume=sonuc.ogretme.elenen_kume,
        azami_sacilma_mm=round(sonuc.azami_sacilma_mm, 4),
        # Kumpas beyanı ile ölçülen çapın en büyük farkı — çapraz kontrol.
        azami_cap_farki_mm=round(sonuc.azami_cap_farki_mm(beyan), 4),
        # Simetrik örüntü + besleme yönü beyan edilmemiş: kimlik belirsiz
        # kalır ve kol örüntünün 180° dönmüş hâline gidebilir. Kabulü
        # etkilemez ama tarifle birlikte kayda geçmesi şart.
        simetri_uyarisi=sonuc.simetri_uyarisi,
        # §2 madde 8'in kabul testi: "10 dakika" bir iddiadır, ölçülmeden
        # yazılmaz. Bu süre sistemin payıdır; operatörün kumpasla ölçme
        # süresi buna dahil DEĞİLDİR ve asıl darboğaz odur.
        sistem_suresi_s=round(gecen_s, 2),
        cikti=str(cikti_yolu),
    )

    if secenekler.olc:
        return _olc(sonuc.ogretme, parca_sahnesi)
    return 0


def _olc(sonuc: Any, parca_sahnesi: Any) -> int:
    """Öğretilen konumları simülasyonun GERÇEK değerleriyle karşılaştırır.

    **Arayüze GEÇMEZ, komut satırında kalır.** Simülasyonun bildiği gerçek
    konumu okur ve gerçek hücrede öyle bir sayı yoktur — bilinseydi öğretmeye
    gerek olmazdı. `yetenek/ozet.py`'nin baştan beri uyguladığı kural budur:
    operatörün gördüğü ekranda yalnız gerçek hücrede de elde edilebilen sayı
    durur. Bu bir mühendis aracıdır.
    """
    if parca_sahnesi is None:
        loglama.uyari(_kayitci, "olcum_atlandi", sebep="gercek_hucrede_gercek_konum_yok")
        return 0

    gercekler = [
        (delik.ad, delik.merkez_pozu_parcada.konum_m[:2])
        for delik in parca_sahnesi.delikler()
    ]
    sapmalar_mm: list[float] = []
    eslesmeyen = 0

    for olculen in sonuc.delikler:
        en_yakin, en_yakin_uzaklik = None, float("inf")
        for ad, gercek_xy in gercekler:
            uzaklik = (
                (olculen.merkez_xy_parcada_m[0] - gercek_xy[0]) ** 2
                + (olculen.merkez_xy_parcada_m[1] - gercek_xy[1]) ** 2
            ) ** 0.5
            if uzaklik < en_yakin_uzaklik:
                en_yakin, en_yakin_uzaklik = ad, uzaklik
        if en_yakin is None:
            eslesmeyen += 1
            continue
        sapmalar_mm.append(en_yakin_uzaklik * 1000.0)

    if not sapmalar_mm:
        loglama.hata(_kayitci, "ogretme_olcumu_yapilamadi")
        return 1

    loglama.olay(
        _kayitci,
        "ogretme_dogrulugu",
        olculen_delik=len(sonuc.delikler),
        gercek_delik=len(gercekler),
        eslesmeyen=eslesmeyen,
        ortalama_sapma_mm=round(sum(sapmalar_mm) / len(sapmalar_mm), 4),
        en_kotu_sapma_mm=round(max(sapmalar_mm), 4),
        azami_sacilma_mm=round(sonuc.azami_sacilma_m * 1000.0, 4),
    )
    return 0


# --- beyan ---------------------------------------------------------------


def _beyani_kur(secenekler: argparse.Namespace, vision_cfg: dict) -> dict[str, Any]:
    """Operatörün beyan ettiği her şey tek sözlükte toplanır.

    Tip atamaları `--tip ad=tip` biçiminde gelir ve BEYANDIR: kamera bir
    deliğin pim mi vida mı olduğunu göremez.
    """
    tip_atamalari: dict[str, str] = {}
    for kayit in secenekler.tip or []:
        if "=" not in kayit:
            raise SystemExit(f"--tip 'ad=tip' biciminde olmali: {kayit!r}")
        ad, tip = kayit.split("=", 1)
        tip_atamalari[ad.strip()] = tip.strip()

    # Katalog ayardan gelir, burada sabit durmaz: arayüz de aynı listeyi
    # gösteriyor ve iki kopya ayrışırsa aynı tip adı bir yerde geçerli, bir
    # yerde tanımsız olur.
    tipler = cekirdek.delik_tipleri(vision_cfg)
    bilinmeyen = set(tip_atamalari.values()) - set(tipler)
    if bilinmeyen:
        raise SystemExit(f"tanimsiz delik tipi: {sorted(bilinmeyen)}")

    return {
        "boyut_m": secenekler.boy,
        "cap_m": secenekler.cap,
        "derinlik_m": secenekler.derinlik,
        "dolu_cikinti_m": secenekler.dolu_cikinti,
        "varsayilan_tip": secenekler.varsayilan_tip
        or str(ayarlar.al(vision_cfg, "ogretme.varsayilan_delik_tipi")),
        "yaw_araligi_rad": None if secenekler.yaw_araligi_yok else secenekler.yaw_araligi,
        "tip_atamalari": tip_atamalari,
        "tipler": tipler,
    }


def _beyan_ozeti(beyan: dict) -> dict:
    return {
        "boyut_m": beyan["boyut_m"],
        "cap_m": beyan["cap_m"],
        "yaw_araligi_rad": beyan["yaw_araligi_rad"],
    }


def _cikti_yolu(secenekler: argparse.Namespace) -> Path:
    if secenekler.cikti:
        return Path(secenekler.cikti)
    return cekirdek.cikti_yolu(secenekler.ad)


# --- çekirdeğe köprü -----------------------------------------------------
#
# Aşağıdaki üç sarmalayıcı çekirdeğin düz sözlük biçimindeki karşılığıdır.
# Komut satırı bayrakları sözlük üretir (`_beyani_kur`); çekirdek ise tipli
# `Beyan` ister. Dönüşümün tek yerde durması için köprü burada.


def _gecici_tarif(beyan: dict[str, Any]) -> dict[str, Any]:
    return cekirdek.gecici_tarif(cekirdek.Beyan.sozlukten(beyan))


def _turlari_topla(
    kol: Any,
    kamera: Any,
    dedektor: Any,
    robot_cfg: dict,
    hucre_cfg: dict,
    vision_cfg: dict,
) -> tuple[list[tuple], list]:
    hucre = Hucre(
        kol=kol,
        kamera=kamera,
        dedektor=dedektor,
        model=None,
        robot_cfg=robot_cfg,
        hucre_cfg=hucre_cfg,
        vision_cfg=vision_cfg,
    )
    turlar, plaka_pozlari, _sebep = cekirdek.turlari_topla(hucre)
    return turlar, plaka_pozlari


def _tarifi_yaz(
    yol: Path, tarif: dict, sonuc: Any, beyan: dict, uzerine_yaz: bool = False
) -> None:
    # `beyan` kullanılmıyor: başlıktaki bütün sayılar ölçümden gelir. İmzada
    # duruyor çünkü çağıranların elinde zaten var ve çıkarmak onları bozar.
    cekirdek.yaz(yol, tarif, sonuc, uzerine_yaz=uzerine_yaz)


def _secenekleri_oku(argv: Optional[list[str]]) -> argparse.Namespace:
    ayristirici = argparse.ArgumentParser(
        description="Öğretme modu: operatör beyan eder, sistem delik konumlarını ölçer"
    )
    ayristirici.add_argument("--ad", required=True, help="yeni parça tipinin adı")
    ayristirici.add_argument(
        "--boy", type=float, nargs=3, required=True, metavar=("X", "Y", "Z"),
        help="plakanın tam boyu, metre (kumpasla ölçülür)",
    )
    ayristirici.add_argument(
        "--cap", type=float, required=True, help="delik çapı, metre (kumpasla ölçülür)"
    )
    ayristirici.add_argument(
        "--derinlik", type=float, required=True, help="delik derinliği, metre"
    )
    ayristirici.add_argument(
        "--dolu-cikinti", type=float, default=0.002,
        help="vida başının yüzeyden çıkıntısı, metre",
    )
    ayristirici.add_argument(
        # Varsayılan ayardan gelir: arayüz de aynı değeri kullanıyor ve
        # ayrışsalardı aynı parça iki yoldan farklı öğretilirdi.
        "--varsayilan-tip",
        default=None,
        help="tip atanmayan deliklerin tipi (varsayilan: vision.yaml)",
    )
    ayristirici.add_argument(
        "--yaw-araligi", type=float, nargs=2, default=[-0.5, 0.5], metavar=("ALT", "UST"),
        help="parçanın hattaki beklenen yönelim aralığı, radyan",
    )
    ayristirici.add_argument(
        "--yaw-araligi-yok", action="store_true",
        help="besleme yönü bilinmiyor (eşleştirici belirsizliği raporlar)",
    )
    ayristirici.add_argument(
        "--tip", action="append", metavar="AD=TIP",
        help="bir deliğin tipini beyan eder, ör. --tip vida_0=pim (tekrarlanabilir)",
    )
    ayristirici.add_argument("--cikti", help="tarif dosyasının yazılacağı yol")
    ayristirici.add_argument(
        "--uzerine-yaz",
        action="store_true",
        help="var olan tarifin üstüne yaz (önce <ad>.yaml.yedek alınır)",
    )
    ayristirici.add_argument("--gui", action="store_true", help="pencere aç")
    ayristirici.add_argument(
        "--olc", action="store_true",
        help="öğretilen konumları simülasyonun gerçek değerleriyle karşılaştır",
    )
    return ayristirici.parse_args(argv)


if __name__ == "__main__":
    sys.exit(main())
