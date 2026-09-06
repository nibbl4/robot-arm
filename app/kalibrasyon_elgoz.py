"""El-göz kalibrasyonu — PROJE.md §9, kalibrasyonun 3. işi.

Sorulan soru: **kamera, FLANŞIN neresinde?** Görüntüden çıkan her dünya
koordinatı bu dönüşümden geçer; yanlışsa dedektör deliği doğru bulur ama kol
yanlış yere gider ve hata görüntü kodunda aranır.

Kurulum "göz elde" (eye-in-hand): tahta masada sabit durur, kamera kolla
birlikte hareket eder. Her karede iki şey bilinir — FLANŞIN robot tabanındaki
pozu (koldan) ve tahtanın kameradaki pozu (solvePnP'den). AX = XB denklemi
bu iki zincirden flanş ↔ kamera dönüşümünü verir; çözücü kinematics/el_goz.py'de
(OpenCV 5.0'da cv2.calibrateHandEye Python bağlarından kaldırılmış).

ZİNCİRE FLANŞ GİRER, TCP DEĞİL (2026-09-05'te düzeltildi). Braket flanşa
cıvatalıdır; uçtaki alet değiştiğinde kamera kıpırdamaz. TCP verilseydi
çözüm kameranın TCP'ye göre pozu olurdu ve cell.yaml'daki flanş çerçevesindeki
tasarım değeriyle karşılaştırılamazdı — aradaki fark alet boyudur (60 mm).

NEDEN ŞİMDİ: simülasyonda doğru cevap biliniyor —
cell.yaml'daki `kamera.ucta.ofset_flans_cercevesinde`. Kalibrasyonun bulduğu
değer onunla karşılaştırılır. Gerçek kolda karşılaştırılacak bir doğru
olmayacak; orada güven ölçütü pozlar arası saçılmadır.

ÖNEMLİ AYRIM: cell.yaml'daki ofset **tasarımdır** (kamera nereye monte
edilecek), bu aracın ürettiği el_goz.yaml ise **ölçümdür** (fiilen nereye
monte edilmiş). Gerçek hücrede ikisi tutmaz ve doğru olan ölçümdür.
"""

from __future__ import annotations

import argparse
import logging
import sys
from pathlib import Path
from typing import Any, Optional

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from app import kalibrasyon_ic  # noqa: E402
from common import ayarlar, fabrika, kalibrasyon  # noqa: E402
from common import log as loglama  # noqa: E402
from driver.base import Poz, RobotDriver, SurucuHatasi  # noqa: E402
from driver.camera import Camera, IcParametreler  # noqa: E402
from kinematics import cerceveler, el_goz  # noqa: E402

_kayitci = logging.getLogger("app.kalibrasyon_elgoz")

# Güven ölçütü için kaç alt küme çözülecek. Gerçek kolda karşılaştırılacak
# bir doğru olmadığı için tek ölçüt, aynı verinin farklı parçalarının aynı
# cevabı verip vermediğidir.
_ALT_KUME_SAYISI = 8


def ic_parametreleri_sec(kamera: Camera) -> tuple[IcParametreler, str]:
    """Kalibre edilmiş iç parametreler varsa onlar, yoksa kameranın bildiği.

    Üretimde daima kalibrasyon dosyası kullanılır — gerçek kameranın kendi
    bildiği bir doğrusu yoktur. Simülasyonda dosya yoksa kameranın ideal
    değerleri kullanılır ve bu durum raporlanır: o zaman ölçülen şey saf
    el-göz hatasıdır, iç parametre hatası karışmaz.
    """
    dosyadan = kalibrasyon.ic_parametreler_oku()
    if dosyadan is not None:
        return dosyadan, "kalibrasyon_dosyasi"
    loglama.uyari(
        _kayitci,
        "ic_parametre_dosyasi_yok",
        sebep="once app/kalibrasyon_ic.py --yaz kosulmali",
    )
    return kamera.ic_parametreler(), "kameranin_kendi_degeri"


def tahta_pozu_kamerada(
    nesne_noktalari: np.ndarray, koseler: np.ndarray, ic: IcParametreler
) -> Optional[tuple[np.ndarray, np.ndarray]]:
    """Tahtanın kamera çerçevesindeki pozu (donme_matrisi, oteleme)."""
    basarili, donme_vektoru, oteleme = cv2.solvePnP(
        nesne_noktalari, koseler, ic.matris(), ic.distorsiyon_dizisi()
    )
    if not basarili:
        return None
    return cv2.Rodrigues(donme_vektoru)[0], oteleme


def _alt_kume_saclimasi(
    flans_pozlari: list[Poz], tahta_pozlari: list[Poz], tohum: int
) -> tuple[float, float, int]:
    """Verinin farklı yarılarından çıkan çözümlerin saçılması.

    GERÇEK KOLDAKİ TEK GÜVEN ÖLÇÜTÜ BUDUR: orada karşılaştırılacak bir doğru
    yoktur. Aynı verinin farklı parçaları aynı cevabı vermiyorsa çözüm
    veriye değil gürültüye oturmuştur — genelde sebebi dönme çeşitliliğinin
    azlığıdır.

    Saçılma, çözülebilen alt kümeler arasındaki EN BÜYÜK farktır; ortalama
    değil. Ortalama, tek bir kötü alt kümeyi gizler.
    """
    if len(flans_pozlari) < 6:
        return 0.0, 0.0, 0

    uretici = np.random.default_rng(tohum)
    cozumler: list[Poz] = []
    for _ in range(_ALT_KUME_SAYISI):
        secim = uretici.permutation(len(flans_pozlari))[: max(3, len(flans_pozlari) // 2)]
        try:
            cozumler.append(
                el_goz.coz(
                    [flans_pozlari[i] for i in secim], [tahta_pozlari[i] for i in secim]
                )
            )
        except el_goz.ElGozHatasi:
            continue

    if len(cozumler) < 2:
        return 0.0, 0.0, len(cozumler)

    en_konum = max(
        sol.konum_farki_m(sag)
        for sira, sol in enumerate(cozumler)
        for sag in cozumler[sira + 1 :]
    )
    en_aci = max(
        sol.aci_farki_rad(sag)
        for sira, sol in enumerate(cozumler)
        for sag in cozumler[sira + 1 :]
    )
    return en_konum, en_aci, len(cozumler)


def kalibre_et(
    kol: RobotDriver,
    kamera: Camera,
    hedef,
    hucre_cfg: dict[str, Any],
    ic_parametreler: Optional[IcParametreler] = None,
    toplanan: Optional[tuple] = None,
) -> Optional[dict[str, Any]]:
    """Taramayı koşar ve uç ↔ kamera dönüşümünü çözer. Yetersiz veride None.

    ic_parametreler verilmezse üretim yolu izlenir: kalibrasyon dosyası varsa
    o, yoksa kameranın kendi değeri. Testler bunu AÇIKÇA verir, çünkü
    kalibrasyon dosyası makineye özeldir (.gitignore) ve varlığına bağlı bir
    test temiz bir klonda başka sonuç verir.
    """
    kalib_cfg = ayarlar.al(hucre_cfg, "kalibrasyon.ic")

    if ic_parametreler is None:
        ic, ic_kaynagi = ic_parametreleri_sec(kamera)
    else:
        ic, ic_kaynagi = ic_parametreler, "cagirandan"
    nesne, goruntu, flans_pozlari, _ = toplanan or kalibrasyon_ic.tarama_yap(
        kol, kamera, hedef, hucre_cfg
    )

    # calibrateHandEye en az üç poz ister ve dönme çeşitliliği şarttır;
    # bütün kareler aynı yönelimden alınırsa çözüm tek türlü değildir.
    if len(nesne) < 3:
        loglama.hata(_kayitci, "elgoz_yapilamadi", kare=len(nesne), asgari=3)
        return None

    kullanilan_flans: list[Poz] = []
    tahta_kamerada: list[Poz] = []

    for nesne_noktalari, koseler, flans_pozu in zip(nesne, goruntu, flans_pozlari):
        cozum = tahta_pozu_kamerada(nesne_noktalari, koseler, ic)
        if cozum is None:
            continue
        tahta_kamerada.append(cerceveler.matristen(cozum[0], np.asarray(cozum[1]).ravel()))
        kullanilan_flans.append(flans_pozu)

    if len(kullanilan_flans) < 3:
        loglama.hata(
            _kayitci, "elgoz_yapilamadi", cozulen_poz=len(kullanilan_flans), asgari=3
        )
        return None

    try:
        cozum = el_goz.coz(kullanilan_flans, tahta_kamerada)
    except el_goz.ElGozHatasi as hatasi:
        loglama.hata(_kayitci, "elgoz_cozulemedi", mesaj=str(hatasi))
        return None

    saclima_m, saclima_rad, alt_kume = _alt_kume_saclimasi(
        kullanilan_flans,
        tahta_kamerada,
        int(ayarlar.al(kalib_cfg, "pozlar.rastgele_tohumu")),
    )
    return {
        "kare_sayisi": len(kullanilan_flans),
        "ic_parametre_kaynagi": ic_kaynagi,
        "kamera_pozu_flans_cercevesinde": cozum,
        "saclima_m": saclima_m,
        "saclima_rad": saclima_rad,
        "alt_kume_sayisi": alt_kume,
    }


def tasarimla_karsilastir(sonuc: dict[str, Any], hucre_cfg: dict[str, Any]) -> dict[str, float]:
    """Ölçülen dönüşümü ayar dosyasındaki TASARIM değeriyle karşılaştırır.

    Simülasyonda tasarım ile gerçek aynıdır, dolayısıyla bu karşılaştırma
    kalibrasyonun doğruluğunu ölçer. Gerçek hücrede ikisi tutmaz ve fark
    montaj hatasıdır — kalibrasyonun hatası değil.
    """
    tasarim = kalibrasyon_ic._poz_ayardan(
        ayarlar.al(hucre_cfg, "kamera.ucta.ofset_flans_cercevesinde")
    )
    olculen = sonuc["kamera_pozu_flans_cercevesinde"]
    return {
        "konum_hatasi_mm": 1000.0 * olculen.konum_farki_m(tasarim),
        "aci_hatasi_mrad": 1000.0 * olculen.aci_farki_rad(tasarim),
    }


def esikleri_degerlendir(sonuc: dict[str, Any], hucre_cfg: dict[str, Any]) -> list[str]:
    """Eşiği aşan ölçüleri döndürür. Boş liste = geçti."""
    esikler = ayarlar.varsa(hucre_cfg, "kalibrasyon.el_goz.esikler", None)
    if not esikler:
        loglama.uyari(_kayitci, "esik_tanimsiz", sebep="kalibrasyon.el_goz.esikler bos")
        return []

    karsilastirma = tasarimla_karsilastir(sonuc, hucre_cfg)
    olculenler = (
        ("konum_hatasi_mm", karsilastirma["konum_hatasi_mm"],
         float(ayarlar.al(esikler, "azami_konum_hatasi_mm"))),
        ("aci_hatasi_mrad", karsilastirma["aci_hatasi_mrad"],
         float(ayarlar.al(esikler, "azami_aci_hatasi_mrad"))),
        ("saclima_mm", 1000.0 * sonuc["saclima_m"],
         float(ayarlar.al(esikler, "azami_saclima_mm"))),
    )
    asanlar = [
        f"{olcu}: {olculen:.4f} > {sinir}"
        for olcu, olculen, sinir in olculenler
        if olculen > sinir
    ]
    asgari_kare = int(ayarlar.al(esikler, "asgari_kare"))
    if sonuc["kare_sayisi"] < asgari_kare:
        asanlar.append(f"kare_sayisi: {sonuc['kare_sayisi']} < {asgari_kare}")

    for mesaj in asanlar:
        loglama.hata(_kayitci, "esik_asildi", ayrinti=mesaj)
    return asanlar


def main() -> int:
    ayristirici = argparse.ArgumentParser(description="El-göz kalibrasyonu (§9)")
    ayristirici.add_argument(
        "--yaz", action="store_true", help="sonucu config/calib/el_goz.yaml'a yaz"
    )
    secenekler = ayristirici.parse_args()

    robot_cfg = ayarlar.yukle("robot.yaml")
    hucre_cfg = ayarlar.yukle("cell.yaml")
    loglama.kur(ayarlar.al(hucre_cfg, "log"))
    hucre_cfg["simulasyon"]["gui"] = False
    hucre_cfg["simulasyon"]["gercek_zamanli"] = False

    kol = fabrika.robot_surucusu_yap(robot_cfg, hucre_cfg)
    kol.baglan()
    kamera = fabrika.kamera_yap(hucre_cfg, kol)
    kamera.baglan()
    hedef = fabrika.kalibrasyon_hedefi_yap(hucre_cfg, kol)

    if hedef is None:
        loglama.hata(_kayitci, "hedef_yok", sebep="gercek_hucrede_tahtayi_operator_koyar")
        kamera.kes()
        kol.kes()
        return 1

    try:
        sonuc = kalibre_et(kol, kamera, hedef, hucre_cfg)
        referans_kayitlari = (
            _referansi_olc(kol, kamera, hucre_cfg, sonuc)
            if (secenekler.yaz and sonuc is not None)
            else []
        )
    finally:
        kamera.kes()
        kol.kes()

    if sonuc is None:
        return 1

    olculen = sonuc["kamera_pozu_flans_cercevesinde"]
    loglama.olay(
        _kayitci,
        "elgoz_bitti",
        kare_sayisi=sonuc["kare_sayisi"],
        ic_parametre_kaynagi=sonuc["ic_parametre_kaynagi"],
        konum_m=[round(deger, 6) for deger in olculen.konum_m],
        saclima_mm=round(1000.0 * sonuc["saclima_m"], 4),
        saclima_mrad=round(1000.0 * sonuc["saclima_rad"], 4),
        alt_kume_sayisi=sonuc["alt_kume_sayisi"],
    )
    loglama.olay(_kayitci, "tasarimla_karsilastirma", **tasarimla_karsilastir(sonuc, hucre_cfg))

    if secenekler.yaz:
        yazilan = kalibrasyon.el_goz_yaz(
            olculen,
            artik_m=sonuc["saclima_m"],
            artik_rad=sonuc["saclima_rad"],
            kare_sayisi=sonuc["kare_sayisi"],
        )
        loglama.olay(_kayitci, "yazildi", yol=str(yazilan))

        # Seans başı kontrolünün referansı AYNI GÜN yazılır (§9). Başka bir
        # gün alınsaydı arada gerçekleşmiş bir kayma referansın içine girer
        # ve kontrol onu bir daha göremezdi.
        if referans_kayitlari:
            yazilan = kalibrasyon.kontrol_referansi_yaz(
                referans_kayitlari, el_goz_artik_m=sonuc["saclima_m"]
            )
            loglama.olay(
                _kayitci, "kontrol_referansi_yazildi",
                yol=str(yazilan), poz=len(referans_kayitlari),
            )
        else:
            loglama.uyari(
                _kayitci, "kontrol_referansi_yazilamadi",
                sebep="hicbir kontrol pozunda isaret gorulemedi",
            )

    return 1 if esikleri_degerlendir(sonuc, hucre_cfg) else 0


def _referansi_olc(
    kol: RobotDriver, kamera: Camera, hucre_cfg: dict[str, Any], sonuc
) -> list[dict]:
    """Seans başı kontrolünün referansını ölçer (§9).

    Çözülen el-göz dönüşümü DOSYADAN değil buradan verilir: dosya bu
    fonksiyondan sonra yazılıyor ve okumaya kalkışmak bir önceki
    kalibrasyonun değerini kullanmak olurdu — yani referans, ölçüldüğü
    zincirden BAŞKA bir zincirle hesaplanırdı.

    İçe aktarma fonksiyonun içinde: app/kalibrasyon_kontrol.py bu modülü
    zaten aktarıyor ve tepede yazılsaydı döngüsel olurdu.
    """
    from app import kalibrasyon_kontrol

    if sonuc is None:
        return []
    return kalibrasyon_kontrol.referans_uret(
        kol, kamera, hucre_cfg, sonuc["kamera_pozu_flans_cercevesinde"]
    )


if __name__ == "__main__":
    raise SystemExit(main())
