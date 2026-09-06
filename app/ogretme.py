"""Öğretme modu — operatör yeni bir parça tipini tanıtır.

PROJE.md §2 madde 8: *"Operatör yeni bir plaka tipini 10 dakika içinde
tanıtabilir."* Bu araç o maddenin karşılığıdır.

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

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from common import ayarlar, fabrika  # noqa: E402
from common import log as loglama  # noqa: E402
from driver.base import Poz, SurucuHatasi  # noqa: E402
from vision import ogretme  # noqa: E402
from yetenek import tarama as tarama_yetenegi  # noqa: E402
from yetenek.hareket import git  # noqa: E402
from yetenek.hucre import Hucre  # noqa: E402
from yetenek.sonuclar import SEBEP_TAMAM  # noqa: E402

_kayitci = logging.getLogger("app.ogretme")


def main(argv: Optional[list[str]] = None) -> int:
    secenekler = _secenekleri_oku(argv)

    robot_cfg = ayarlar.yukle("robot.yaml")
    hucre_cfg = ayarlar.yukle("cell.yaml")
    vision_cfg = ayarlar.yukle("vision.yaml")
    loglama.kur(ayarlar.al(hucre_cfg, "log"))

    hucre_cfg["simulasyon"]["gui"] = secenekler.gui
    hucre_cfg["simulasyon"]["gercek_zamanli"] = secenekler.gui

    beyan = _beyani_kur(secenekler, hucre_cfg)
    gecici_tarif = _gecici_tarif(beyan)

    kol = fabrika.robot_surucusu_yap(robot_cfg, hucre_cfg)
    kol.baglan()
    kamera = fabrika.kamera_yap(hucre_cfg, kol)
    kamera.baglan()
    dedektor = fabrika.dedektor_yap(vision_cfg, gecici_tarif, hucre_cfg)

    # Simülasyonda parçayı sahne koyar; gerçek hücrede operatör koymuştur ve
    # bu None döner. Aynı kod iki ortamda da koşar.
    parca_sahnesi = fabrika.parca_sahnesi_yap(hucre_cfg, kol)
    if parca_sahnesi is not None:
        parca_sahnesi.yerlestir()

    baslangic_s = time.monotonic()
    loglama.olay(_kayitci, "ogretme_basladi", ad=secenekler.ad, **_beyan_ozeti(beyan))

    try:
        turlar, plaka_pozlari = _turlari_topla(
            kol, kamera, dedektor, robot_cfg, hucre_cfg, vision_cfg
        )
    except SurucuHatasi as hatasi:
        loglama.hata(
            _kayitci, "ogretme_kesildi", sebep=type(hatasi).__name__, mesaj=str(hatasi)
        )
        return 1
    finally:
        kamera.kes()
        kol.kes()

    if not plaka_pozlari:
        loglama.hata(_kayitci, "ogretme_basarisiz", sebep=ogretme.SEBEP_PLAKA_YOK)
        return 1

    # Yaw kontrolü: plaka beyan edilen besleme yönünde mi durmuş.
    aralik = beyan["yaw_araligi_rad"]
    if not all(ogretme.yaw_kabul(poz, aralik) for poz in plaka_pozlari):
        loglama.hata(
            _kayitci,
            "ogretme_basarisiz",
            sebep=ogretme.SEBEP_YAW_ARALIK_DISI,
            yaw_araligi_rad=aralik,
        )
        return 1

    sonuc = ogretme.birlestir(
        turlar,
        azami_artik_m=float(ayarlar.al(vision_cfg, "eslestirici.azami_artik_m")),
        asgari_gorulme_orani=float(
            ayarlar.al(vision_cfg, "ogretme.asgari_gorulme_orani")
        ),
    )
    if not sonuc.gecerli:
        loglama.hata(_kayitci, "ogretme_basarisiz", sebep=sonuc.sebep)
        return 1

    if not _esikleri_gecti(sonuc, beyan, vision_cfg):
        return 1

    tarif = ogretme.tarife_cevir(secenekler.ad, sonuc, beyan, beyan["tipler"])
    cikti_yolu = _cikti_yolu(secenekler)
    _tarifi_yaz(cikti_yolu, tarif, sonuc, beyan)

    gecen_s = time.monotonic() - baslangic_s
    loglama.olay(
        _kayitci,
        "ogretme_bitti",
        ad=secenekler.ad,
        delik=len(sonuc.delikler),
        tur=sonuc.tur_sayisi,
        elenen_kume=sonuc.elenen_kume,
        azami_sacilma_mm=round(sonuc.azami_sacilma_m * 1000.0, 4),
        # Kumpas beyanı ile ölçülen çapın en büyük farkı — çapraz kontrol.
        azami_cap_farki_mm=round(
            max(
                abs(delik.olculen_cap_m - beyan["cap_m"]) * 1000.0
                for delik in sonuc.delikler
            ),
            4,
        ),
        # §2 madde 8'in kabul testi: "10 dakika" bir iddiadır, ölçülmeden
        # yazılmaz. Bu süre sistemin payıdır; operatörün kumpasla ölçme
        # süresi buna dahil DEĞİLDİR ve asıl darboğaz odur.
        sistem_suresi_s=round(gecen_s, 2),
        cikti=str(cikti_yolu),
    )

    if secenekler.olc:
        return _olc(sonuc, parca_sahnesi)
    return 0


def _turlari_topla(
    kol: Any, kamera: Any, dedektor: Any, robot_cfg: dict, hucre_cfg: dict, vision_cfg: dict
) -> tuple[list[tuple], list]:
    """Her tarama pozundan birkaç kare alır, delikleri plaka çerçevesine indirir.

    Birden çok tarama pozu kullanılmasının sebebi tarama yeteneğindekiyle
    aynı: tek bir bakış geometrisine körleşmemek. Öğretmede bu daha da
    önemlidir, çünkü buradan çıkan sayı tarife YAZILIR ve sonraki bütün
    koşuların referansı olur; tek açının sistematik yanlılığı kalıcı olur.
    """
    kare_sayisi = int(ayarlar.al(vision_cfg, "ogretme.poz_basina_kare"))
    hucre = Hucre(
        kol=kol,
        kamera=kamera,
        dedektor=dedektor,
        model=None,
        robot_cfg=robot_cfg,
        hucre_cfg=hucre_cfg,
        vision_cfg=vision_cfg,
    )

    turlar: list[tuple] = []
    plaka_pozlari: list = []

    for tarama_pozu in ayarlar.al(hucre_cfg, "tarama.pozlar"):
        ad = str(ayarlar.al(tarama_pozu, "ad"))
        if not _tarama_pozuna_git(hucre, tarama_pozu):
            loglama.uyari(_kayitci, "tarama_pozuna_gidilemedi", poz=ad)
            continue

        for _ in range(kare_sayisi):
            # Poz ve kare AYNI ANDA alınır; arası açılırsa koordinatlar kayar.
            kamera_pozu_dunyada = kamera.poz_al_dunyada()
            kare = kamera.kare_al()
            tespitler = dedektor.bul(kare, kamera.ic_parametreler(), kamera_pozu_dunyada)

            indirilen = ogretme.plaka_cercevesine_indir(tespitler)
            if indirilen is None:
                loglama.uyari(_kayitci, "plaka_bulunamadi", poz=ad)
                continue
            plaka_pozu_dunyada, noktalar = indirilen
            plaka_pozlari.append(plaka_pozu_dunyada)
            turlar.append(noktalar)

        loglama.olay(_kayitci, "ogretme_pozu_tamam", poz=ad, tur=len(turlar))

    return turlar, plaka_pozlari


def _tarama_pozuna_git(hucre: Hucre, tarama_pozu: dict) -> bool:
    """Kolu tarama pozuna götürür — tarama yeteneğiyle aynı yol.

    Önce başlangıç duruşundan geçilir: ters kinematik yerel bir çözücüdür ve
    bir tarama pozundan diğerine doğrudan geçildiğinde bilek limite dayanıp
    çözüm bulunamayabiliyor (config/cell.yaml'daki ölçülmüş not).
    """
    if tarama_yetenegi.baslangic_durusuna_don(hucre) != SEBEP_TAMAM:
        return False
    hedef = Poz.rpy_den(
        ayarlar.al(tarama_pozu, "konum_m"), ayarlar.al(tarama_pozu, "rpy_rad")
    )
    return git(hucre, hucre.tabandan_dunyaya(hedef)).basarili


def _esikleri_gecti(sonuc: Any, beyan: dict, vision_cfg: dict) -> bool:
    """Öğretmenin kabul kontrolleri — geçmezse tarif YAZILMAZ.

    Kötü bir öğretmeyi dosyaya yazmak, hatayı sonraki bütün koşulara
    bulaştırmak demektir: tarif bir kez yazıldıktan sonra referans olur ve
    kimse ona şüpheyle bakmaz.
    """
    esikler = ayarlar.al(vision_cfg, "ogretme.esikler")

    asgari_delik = int(ayarlar.al(esikler, "asgari_delik"))
    if len(sonuc.delikler) < asgari_delik:
        loglama.hata(
            _kayitci,
            "ogretme_reddedildi",
            sebep=ogretme.SEBEP_DELIK_YOK,
            bulunan=len(sonuc.delikler),
            asgari=asgari_delik,
        )
        return False

    azami_sacilma_mm = float(ayarlar.al(esikler, "azami_sacilma_mm"))
    olculen_sacilma_mm = sonuc.azami_sacilma_m * 1000.0
    if olculen_sacilma_mm > azami_sacilma_mm:
        loglama.hata(
            _kayitci,
            "ogretme_reddedildi",
            sebep=ogretme.SEBEP_SACILMA_BUYUK,
            olculen_mm=round(olculen_sacilma_mm, 4),
            sinir_mm=azami_sacilma_mm,
        )
        return False

    # Çapraz kontrol: ölçülen çap operatörün kumpas değerini tutuyor mu.
    # Reddetmez, UYARIR — çap ölçümü alan tabanlıdır ve delik kenarındaki
    # gölge onu şişirebilir. Tarife yine operatörün değeri girer.
    azami_cap_farki_mm = float(ayarlar.al(esikler, "azami_cap_farki_mm"))
    for delik in sonuc.delikler:
        fark_mm = abs(delik.olculen_cap_m - beyan["cap_m"]) * 1000.0
        if fark_mm > azami_cap_farki_mm:
            loglama.uyari(
                _kayitci,
                "cap_beyanla_uyusmuyor",
                delik=delik.ad,
                olculen_mm=round(delik.olculen_cap_m * 1000.0, 3),
                beyan_mm=round(beyan["cap_m"] * 1000.0, 3),
                sinir_mm=azami_cap_farki_mm,
            )
    return True


def _olc(sonuc: Any, parca_sahnesi: Any) -> int:
    """Öğretilen konumları simülasyonun GERÇEK değerleriyle karşılaştırır.

    Yalnız simülasyonda anlamlıdır: gerçek hücrede delik konumlarının doğrusu
    zaten bilinmez — bilinseydi öğretmeye gerek olmazdı. Faz A'daki
    kalibrasyon araçlarının kalıbı budur: simülasyonda gerçek biliniyor,
    araç ona karşı sınanıyor, sonra gerçek donanıma aynı kod gidiyor.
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


# --- beyan ve tarif ------------------------------------------------------


def _beyani_kur(secenekler: argparse.Namespace, hucre_cfg: dict) -> dict[str, Any]:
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

    tipler = {
        "vida": {"hedef": True},
        "pim": {"hedef": False},
        "gecis": {"hedef": False},
    }
    bilinmeyen = set(tip_atamalari.values()) - set(tipler)
    if bilinmeyen:
        raise SystemExit(f"tanimsiz delik tipi: {sorted(bilinmeyen)}")

    return {
        "boyut_m": secenekler.boy,
        "cap_m": secenekler.cap,
        "derinlik_m": secenekler.derinlik,
        "dolu_cikinti_m": secenekler.dolu_cikinti,
        "varsayilan_tip": secenekler.varsayilan_tip,
        "yaw_araligi_rad": None if secenekler.yaw_araligi_yok else secenekler.yaw_araligi,
        "tip_atamalari": tip_atamalari,
        "tipler": tipler,
    }


def _gecici_tarif(beyan: dict[str, Any]) -> dict[str, Any]:
    """Dedektörün çalışabilmesi için gereken en küçük tarif.

    Delik listesi BOŞTUR ve bu bilinçlidir: öğretmenin bulacağı şey odur.
    common/parca_modeli.yukle çağrılmaz — o en az iki delik şart koşar ve
    öğretme başlarken elimizde sıfır delik vardır.

    Dedektörün gerçekten okuduğu dört alan burada: plaka boyu (kontur alan
    filtresi), delik çapı (leke alan filtresi ve maske payı), delik derinliği
    ve vida başı çıkıntısı (ışının kesileceği düzlem). Dördü de operatörün
    kumpasla ölçtüğü sayılardır — öğretmenin ön koşulu budur.
    """
    return {
        "parca": {
            "ad": "ogretme_gecici",
            "govde": {"boyut_m": list(beyan["boyut_m"])},
            "delikler": {
                "cap_m": beyan["cap_m"],
                "derinlik_m": beyan["derinlik_m"],
                "dolu_cikinti_m": beyan["dolu_cikinti_m"],
                "izgara": None,
                "varsayilan_tip": beyan["varsayilan_tip"],
                "tipler": beyan["tipler"],
                "ozel_tipler": [],
                "ek_delikler": [],
            },
            "yonelim_onceli": {"yaw_araligi_rad": beyan["yaw_araligi_rad"]},
        }
    }


def _cikti_yolu(secenekler: argparse.Namespace) -> Path:
    if secenekler.cikti:
        return Path(secenekler.cikti)
    return ayarlar.CONFIG_KOKU / "parts" / f"{secenekler.ad}.yaml"


def _tarifi_yaz(yol: Path, tarif: dict, sonuc: Any, beyan: dict) -> None:
    """Tarifi diske yazar — hangi sayının nereden geldiği başlıkta durur.

    Altı ay sonra bu dosyaya bakan biri hangi sayıya ne kadar güveneceğini
    bilmelidir. Ölçülen konumların yanında saçılması da yazılır; kumpasla
    girilen değerlerin ise ölçüsü yoktur, operatörün elidir.
    """
    yol.parent.mkdir(parents=True, exist_ok=True)

    govde = yaml.safe_dump(tarif, allow_unicode=True, sort_keys=False, default_flow_style=False)

    sacilma_satirlari = "\n".join(
        f"#   {delik.ad:<16} sacilma {delik.sacilma_m * 1000.0:6.3f} mm · "
        f"en kotu {delik.en_kotu_sapma_m * 1000.0:6.3f} mm · "
        f"{delik.gorulme}/{sonuc.tur_sayisi} turda goruldu"
        for delik in sonuc.delikler
    )

    baslik = f"""# ÖĞRETİLMİŞ PARÇA TARİFİ — app/ogretme.py üretti, elle yazılmadı.
#
# HANGİ SAYI NEREDEN GELDİ (PROJE.md §2 madde 8):
#
#   ÖLÇÜLDÜ   delikler.ek_delikler[].merkez_parcada_m
#             {sonuc.tur_sayisi} kare, {len(sonuc.delikler)} delik. Her konum turların
#             ortalamasıdır; tek kareden okumak gürültülüdür.
#
#   BEYAN     govde.boyut_m · delikler.cap_m · derinlik_m · dolu_cikinti_m
#             delikler.ek_delikler[].tip · yonelim_onceli
#             Operatör kumpasla ölçtü ya da ürün bilgisinden bildirdi.
#             Kamera bunları söyleyemez: plaka boyu ve delik çapı tespitin
#             ÖN KOŞULUDUR, delik tipi ise optik olarak görünmez (pim deliği
#             ile vida deliği aynıdır).
#
# ÖLÇÜM KALİTESİ — ortalamanın gizlediği şey budur, bakılmadan güvenilmez:
{sacilma_satirlari}
#
#   Elenen küme: {sonuc.elenen_kume} (turların çoğunda görülmeyen leke; yansıma
#   ya da gölge olabilir, delik değil).
#
# 'izgara' null: konumlar ÖLÇÜLDÜ, ızgaradan türetilmedi. Gerçek plakada
# delikler ızgarada olmak zorunda değildir.
#
# 'simulasyon' bölümü YOK: öğretme gerçek bir parçayı ölçer, sahne süslemesi
# üretmez. Bu tarifle simülasyon koşulacaksa o bölüm elle eklenir.

"""
    yol.write_text(baslik + govde, encoding="utf-8")


def _beyan_ozeti(beyan: dict) -> dict:
    return {
        "boyut_m": beyan["boyut_m"],
        "cap_m": beyan["cap_m"],
        "yaw_araligi_rad": beyan["yaw_araligi_rad"],
    }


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
        "--varsayilan-tip", default="vida", help="tip atanmayan deliklerin tipi",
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
    ayristirici.add_argument("--gui", action="store_true", help="pencere aç")
    ayristirici.add_argument(
        "--olc", action="store_true",
        help="öğretilen konumları simülasyonun gerçek değerleriyle karşılaştır",
    )
    return ayristirici.parse_args(argv)


if __name__ == "__main__":
    sys.exit(main())
