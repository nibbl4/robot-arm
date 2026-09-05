"""Kameranın iç parametre kalibrasyonu — PROJE.md §9, kalibrasyonun 3. işi.

Kol, satranç tahtasını birçok poz ve eğimden görür; her karede iç köşeler
bulunur ve cv2.calibrateCamera odak uzaklığını, asal noktayı ve **distorsiyon
katsayılarını** çözer. Çıktı `config/calib/kamera_ic.yaml` dosyasıdır.

NEDEN ŞİMDİ, DONANIM YOKKEN: bu aracın doğru olup olmadığı simülasyonda
ispatlanabilir. Sanal kameranın gerçek iç parametreleri ayar dosyasındaki
görüş açısından türetilir ve TAM OLARAK bilinir; kalibrasyonun geri kazandığı
değer onunla karşılaştırılır. Gerçek kamera geldiğinde kodun sınanmış olması,
"kalibrasyon mu yanlış, mercek mi kötü" sorusunu ortadan kaldırır.

Simülasyonda distorsiyon sıfırdır, dolayısıyla geri kazanılan katsayıların da
sıfıra yakın çıkması beklenir. Bu bir zayıflık değil kontroldür: araç, olmayan
bir bozulmayı uydurmamalıdır.

POZ ÇEŞİTLİLİĞİ KRİTİKTİR. Kalibrasyon kötü şartlanmış bir problemdir: bütün
kareler aynı mesafeden ve dik alınırsa odak uzaklığı ile mesafe birbirine
karışır ve çözüm ayrışmaz. Bu yüzden hem yükseklik hem eğim değiştirilir.
"""

from __future__ import annotations

import argparse
import logging
import math
import sys
from pathlib import Path
from typing import Any, Optional

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from common import ayarlar, fabrika, kalibrasyon  # noqa: E402
from common import log as loglama  # noqa: E402
from driver.base import Poz, RobotDriver, SurucuHatasi  # noqa: E402
from driver.camera import Camera, IcParametreler  # noqa: E402
from kinematics import cerceveler  # noqa: E402

_kayitci = logging.getLogger("app.kalibrasyon_ic")

# Alt piksel iyileştirmesinin arama penceresi ve durma ölçütü. Köşe konumu
# kalibrasyonun ham verisidir; tam sayı piksele yuvarlanmış köşelerle
# yapılan kalibrasyon sistematik olarak yanlıştır.
_ALT_PIKSEL_PENCERE = (5, 5)
_ALT_PIKSEL_OLCUT = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)


def bakan_poz(konum_m: np.ndarray, hedef_m: np.ndarray) -> Poz:
    """Verilen noktadan hedefe bakan kamera pozu (OpenCV çerçevesi).

    Kamera çerçevesi OpenCV düzenindedir: +Z bakış yönü, +X sağa, +Y aşağı.
    Yalnız bakış yönü kısıtlanır; ekseni etrafındaki dönme serbesttir ve
    yardımcı bir referansla sabitlenir.
    """
    z = np.asarray(hedef_m, dtype=np.float64) - np.asarray(konum_m, dtype=np.float64)
    uzunluk = float(np.linalg.norm(z))
    if uzunluk < 1e-9:
        raise SurucuHatasi("kamera hedefin tam uzerinde; bakis yonu tanimsiz")
    z /= uzunluk

    # Referans, bakış yönüne paralel olmamalı; dik bakışta dünya x'i, ona da
    # yakınsa dünya y'si kullanılır.
    referans = np.array([1.0, 0.0, 0.0])
    if abs(float(np.dot(referans, z))) > 0.9:
        referans = np.array([0.0, 1.0, 0.0])

    x = np.cross(referans, z)
    x /= float(np.linalg.norm(x))
    y = np.cross(z, x)

    return cerceveler.matristen(np.column_stack([x, y, z]), konum_m)


def kamera_pozlari(kalib_cfg: dict[str, Any], tahta_pozu_dunyada: Poz) -> list[Poz]:
    """Tahtaya bakan, yükseklik ve eğim bakımından çeşitlendirilmiş pozlar.

    Pozlar tahtanın üstündeki bir küre parçası üzerinde dağıtılır. Eğim
    sıfırken kamera tam tepeden bakar; büyüdükçe yana kayar ve tahtayı eğik
    görür. Eğik bakış, odak uzaklığı ile mesafenin ayrışması için şarttır.
    """
    poz_cfg = ayarlar.al(kalib_cfg, "pozlar")
    sayi = int(ayarlar.al(poz_cfg, "sayi"))
    yukseklik_alt, yukseklik_ust = ayarlar.al(poz_cfg, "yukseklik_araligi_m")
    yanal = float(ayarlar.al(poz_cfg, "yanal_kayma_m"))
    egim_alt, egim_ust = ayarlar.al(poz_cfg, "egim_araligi_rad")
    uretici = np.random.default_rng(int(ayarlar.al(poz_cfg, "rastgele_tohumu")))

    merkez = np.asarray(tahta_pozu_dunyada.konum_m, dtype=np.float64)
    pozlar: list[Poz] = []
    for sira in range(sayi):
        # Yükseklik ve eğim düzenli taranır, azimut rastgele: düzenli tarama
        # bütün aralığın kapsandığını garanti eder, rastgele azimut ise
        # pozların tek bir düzlemde hizalanmasını önler.
        pay = sira / max(1, sayi - 1)
        yukseklik = float(yukseklik_alt + pay * (yukseklik_ust - yukseklik_alt))
        egim = float(egim_alt + (egim_ust - egim_alt) * ((sira % 4) / 3.0))
        azimut = float(uretici.uniform(-math.pi, math.pi))

        yaricap = yukseklik * math.tan(egim) + uretici.uniform(0.0, yanal)
        konum = merkez + np.array(
            [yaricap * math.cos(azimut), yaricap * math.sin(azimut), yukseklik]
        )
        pozlar.append(bakan_poz(konum, merkez))
    return pozlar


def _uc_pozu_tabanda(
    kamera_pozu_dunyada: Poz, hucre_cfg: dict[str, Any]
) -> Poz:
    """İstenen kamera pozunu, kola verilebilecek TCP pozuna çevirir.

    Kamera uca monte: kamera_dunyada = uc_dunyada * ofset. Tersi alınır ve
    sonuç robot tabanı çerçevesine taşınır — poz_git orada konuşur.
    """
    ofset = _poz_ayardan(ayarlar.al(hucre_cfg, "kamera.ucta.ofset_flans_cercevesinde"))
    uc_dunyada = cerceveler.carp(kamera_pozu_dunyada, cerceveler.ters(ofset))
    taban = _poz_ayardan(ayarlar.al(hucre_cfg, "hucre.robot_tabani_dunyada"))
    return cerceveler.cerceveye_al(uc_dunyada, taban)


def _poz_ayardan(bolum: dict[str, Any]) -> Poz:
    return Poz.rpy_den(ayarlar.al(bolum, "konum_m"), ayarlar.al(bolum, "rpy_rad"))


def _kose_topla(
    kol: RobotDriver,
    kamera: Camera,
    hedef,
    hucre_cfg: dict[str, Any],
    pozlar: list[Poz],
) -> tuple[list[np.ndarray], list[np.ndarray], list[Poz], tuple[int, int]]:
    """Her poza gidip kareyi alır, iç köşeleri ve UÇ POZUNU kaydeder.

    Uç pozu iç parametre kalibrasyonu için gereksizdir ama el-göz
    kalibrasyonunun ham verisidir; iki araç aynı taramayı iki kez
    koşmasın diye burada toplanır.

    Erişilemeyen ya da tahtanın görünmediği pozlar sessizce atlanmaz —
    sayılır ve raporlanır. Kalibrasyonun kaç kareye dayandığı, sonucun
    ne kadar güvenilir olduğunun ilk göstergesidir.
    """
    ic_kose = hedef.ic_kose()
    nesne_sablonu = hedef.nesne_noktalari()

    nesne_noktalari: list[np.ndarray] = []
    goruntu_noktalari: list[np.ndarray] = []
    uc_pozlari: list[Poz] = []
    erisilemedi = 0
    goremedi = 0

    for sira, kamera_pozu in enumerate(pozlar):
        try:
            kol.poz_git(_uc_pozu_tabanda(kamera_pozu, hucre_cfg))
        except SurucuHatasi:
            erisilemedi += 1
            continue
        while not kol.bitti_mi():
            pass

        # Poz ve görüntü aynı andan alınır; kol sükûnete erdiği için
        # aralarında kayma yoktur.
        uc_pozu = kol.durum_al().uc_pozu_robot_tabaninda
        gri = cv2.cvtColor(kamera.kare_al().renk, cv2.COLOR_BGR2GRAY)
        bulundu, koseler = cv2.findChessboardCorners(gri, ic_kose, None)
        if not bulundu:
            goremedi += 1
            continue

        nesne_noktalari.append(nesne_sablonu.copy())
        goruntu_noktalari.append(
            cv2.cornerSubPix(gri, koseler, _ALT_PIKSEL_PENCERE, (-1, -1), _ALT_PIKSEL_OLCUT)
        )
        uc_pozlari.append(uc_pozu)

    loglama.olay(
        _kayitci,
        "kose_toplama_bitti",
        istenen_poz=len(pozlar),
        kullanilan=len(nesne_noktalari),
        erisilemedi=erisilemedi,
        goremedi=goremedi,
    )
    return nesne_noktalari, goruntu_noktalari, uc_pozlari, (gri.shape[1], gri.shape[0])


def tarama_yap(
    kol: RobotDriver,
    kamera: Camera,
    hedef,
    hucre_cfg: dict[str, Any],
) -> tuple[list[np.ndarray], list[np.ndarray], list[Poz], tuple[int, int]]:
    """Tahtayı koyar, pozları dolaşır ve ham veriyi toplar.

    Çözmeden AYRI durur: iç parametre ve el-göz kalibrasyonları aynı taramayı
    kullanır. Testlerde bir kez koşulup iki çözüme birden verilir; aksi hâlde
    test takımı aynı 24 pozu iki kez dolaşırdı.
    """
    kalib_cfg = ayarlar.al(hucre_cfg, "kalibrasyon.ic")
    tahta_pozu = _poz_ayardan(ayarlar.al(kalib_cfg, "poz_dunyada"))
    hedef.yerlestir(tahta_pozu)
    return _kose_topla(kol, kamera, hedef, hucre_cfg, kamera_pozlari(kalib_cfg, tahta_pozu))


def kalibre_et(
    kol: RobotDriver,
    kamera: Camera,
    hedef,
    hucre_cfg: dict[str, Any],
    toplanan: Optional[tuple] = None,
) -> Optional[dict[str, Any]]:
    """İç parametreleri çözer. Yeterli kare yoksa None.

    toplanan verilirse tarama tekrarlanmaz — tarama_yap()'ın çıktısı beklenir.
    """
    kalib_cfg = ayarlar.al(hucre_cfg, "kalibrasyon.ic")
    nesne, goruntu, _, cozunurluk = toplanan or tarama_yap(kol, kamera, hedef, hucre_cfg)

    # Beş kare altında çözüm sayısal olarak anlamsızdır: dokuz bilinmeyen
    # (fx, fy, cx, cy, beş distorsiyon) ve kare başına altı serbestlik.
    if len(nesne) < 5:
        loglama.hata(_kayitci, "kalibrasyon_yapilamadi", kare=len(nesne), asgari=5)
        return None

    artik, matris, distorsiyon, _, _ = cv2.calibrateCamera(
        nesne, goruntu, cozunurluk, None, None, flags=_model_bayraklari(kalib_cfg)
    )
    return {
        "kare_sayisi": len(nesne),
        "fx": float(matris[0, 0]),
        "fy": float(matris[1, 1]),
        "cx": float(matris[0, 2]),
        "cy": float(matris[1, 2]),
        "distorsiyon": [float(k) for k in np.asarray(distorsiyon).ravel()],
        "genislik": int(cozunurluk[0]),
        "yukseklik": int(cozunurluk[1]),
        "artik_piksel": float(artik),
    }


def _model_bayraklari(kalib_cfg: dict[str, Any]) -> int:
    """Distorsiyon modelinin hangi terimlerinin serbest olduğunu ayardan okur.

    Serbestlik fazlaysa çözücü köşe gürültüsünü distorsiyon sanıp emer:
    ölçüldü, k3 serbestken simülasyonda (gerçek distorsiyon sıfır) |k|max
    0.29 çıkıyor, k3 sabitken 0.028.
    """
    model = ayarlar.varsa(kalib_cfg, "model", {}) or {}
    bayraklar = 0
    if bool(model.get("k3_sabit", True)):
        bayraklar |= cv2.CALIB_FIX_K3
    if bool(model.get("teget_sifir", False)):
        bayraklar |= cv2.CALIB_ZERO_TANGENT_DIST
    return bayraklar


def gercekle_karsilastir(sonuc: dict[str, Any], kamera: Camera) -> dict[str, float]:
    """Geri kazanılan değerleri simülasyonun bildiği gerçekle karşılaştırır.

    Yalnız simülasyonda anlamlıdır; gerçek kamerada karşılaştırılacak bir
    doğru yoktur — orada güven ölçütü artık hatasıdır.
    """
    gercek = kamera.ic_parametreler()
    return {
        "fx_hatasi_yuzde": 100.0 * abs(sonuc["fx"] - gercek.fx) / gercek.fx,
        "fy_hatasi_yuzde": 100.0 * abs(sonuc["fy"] - gercek.fy) / gercek.fy,
        "cx_hatasi_piksel": abs(sonuc["cx"] - gercek.cx),
        "cy_hatasi_piksel": abs(sonuc["cy"] - gercek.cy),
        "en_buyuk_distorsiyon": max(abs(k) for k in sonuc["distorsiyon"]),
    }


def esikleri_degerlendir(
    sonuc: dict[str, Any], kamera: Camera, hucre_cfg: dict[str, Any]
) -> list[str]:
    """Eşiği aşan ölçüleri döndürür. Boş liste = geçti.

    Simülasyonda kalibrasyonun DOĞRULUĞU sınanabilir çünkü gerçek değerler
    biliniyor. Gerçek kamerada karşılaştırılacak bir doğru yoktur; orada
    yalnız artık hata ve kare sayısı anlamlıdır.
    """
    esikler = ayarlar.varsa(hucre_cfg, "kalibrasyon.ic.esikler", None)
    if not esikler:
        loglama.uyari(_kayitci, "esik_tanimsiz", sebep="kalibrasyon.ic.esikler bos")
        return []

    karsilastirma = gercekle_karsilastir(sonuc, kamera)
    olculenler = (
        ("fx_hatasi_yuzde", karsilastirma["fx_hatasi_yuzde"],
         float(ayarlar.al(esikler, "azami_odak_hatasi_yuzde"))),
        ("fy_hatasi_yuzde", karsilastirma["fy_hatasi_yuzde"],
         float(ayarlar.al(esikler, "azami_odak_hatasi_yuzde"))),
        ("cx_hatasi_piksel", karsilastirma["cx_hatasi_piksel"],
         float(ayarlar.al(esikler, "azami_asal_nokta_hatasi_piksel"))),
        ("cy_hatasi_piksel", karsilastirma["cy_hatasi_piksel"],
         float(ayarlar.al(esikler, "azami_asal_nokta_hatasi_piksel"))),
        # Simülasyonda gerçek distorsiyon sıfır; buradaki her katsayı
        # çözücünün gürültüden uydurduğu kadardır.
        ("uydurma_distorsiyon", karsilastirma["en_buyuk_distorsiyon"],
         float(ayarlar.al(esikler, "azami_uydurma_distorsiyonu"))),
        ("artik_piksel", sonuc["artik_piksel"],
         float(ayarlar.al(esikler, "azami_artik_piksel"))),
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
    ayristirici = argparse.ArgumentParser(description="İç parametre kalibrasyonu (§9)")
    ayristirici.add_argument(
        "--yaz", action="store_true", help="sonucu config/calib/kamera_ic.yaml'a yaz"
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
        loglama.hata(
            _kayitci, "hedef_yok", sebep="gercek_hucrede_tahtayi_operator_koyar"
        )
        kamera.kes()
        kol.kes()
        return 1

    try:
        sonuc = kalibre_et(kol, kamera, hedef, hucre_cfg)
    finally:
        kamera.kes()
        kol.kes()

    if sonuc is None:
        return 1

    loglama.olay(_kayitci, "kalibrasyon_bitti", **{
        anahtar: deger for anahtar, deger in sonuc.items() if anahtar != "distorsiyon"
    })
    loglama.olay(_kayitci, "distorsiyon", katsayilar=sonuc["distorsiyon"])
    loglama.olay(_kayitci, "gercekle_karsilastirma", **gercekle_karsilastir(sonuc, kamera))

    if secenekler.yaz:
        yazilan = kalibrasyon.ic_parametreler_yaz(
            IcParametreler(
                fx=sonuc["fx"], fy=sonuc["fy"], cx=sonuc["cx"], cy=sonuc["cy"],
                genislik=sonuc["genislik"], yukseklik=sonuc["yukseklik"],
                distorsiyon=tuple(sonuc["distorsiyon"]),
            ),
            artik_piksel=sonuc["artik_piksel"],
            kare_sayisi=sonuc["kare_sayisi"],
        )
        loglama.olay(_kayitci, "yazildi", yol=str(yazilan))

    return 1 if esikleri_degerlendir(sonuc, kamera, hucre_cfg) else 0


if __name__ == "__main__":
    raise SystemExit(main())
