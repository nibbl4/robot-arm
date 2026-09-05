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


def _rz(aci: float) -> np.ndarray:
    c, s = math.cos(aci), math.sin(aci)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _ry(aci: float) -> np.ndarray:
    c, s = math.cos(aci), math.sin(aci)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


# Flanştaki sabit Rz(pi). kinematics/analitik.py'deki _FLANS_DONMESI ile AYNI
# olmak zorundadır: buradaki poz üretimi kolun kinematiğini taklit ediyor.
_FLANS_DONMESI = _rz(math.pi)


def bilek_donusu_rad(
    tahta_merkezi_tabanda: np.ndarray, kamera_ofseti_m: np.ndarray, q1_rad: float
) -> Optional[float]:
    """5 eksenin kısıtını sağlayan bilek dönüşü (q5); yoksa None.

    KISITIN KENDİSİ. Alet ekseni daima kol düzleminin içindedir (J1'in
    belirlediği düşey düzlem) ve FLANŞ da o düzlemde durmak zorundadır
    (kinematics/analitik.py, "5 EKSENİN YAPISAL SINIRI"). Kamera flanşın
    YANINA monte olduğu için — ofset [0.07, 0, 0] — kameranın tahtaya
    bakması ile flanşın düzlemde kalması BİRBİRİNE BAĞLI iki şart değil,
    tek bir denklemdir:

        -Cx*sin(q1) + Cy*cos(q1) = -ox*sin(q5) - oy*cos(q5)

    Sol taraf tahta merkezinin kol düzlemine olan dik uzaklığı, sağ taraf
    kamera braketinin aynı yöndeki bileşeni. Bilek dönüşü braketi düzleme
    geri getirir; getiremiyorsa (|sol| > braket yarıçapı) O AZİMUTTA ÇÖZÜM
    YOKTUR ve bu bir arıza değil, kolun tanımıdır.

    Bu geometri ile q1 ancak +-22.6 derece arasında çözülebiliyor
    (ölçüldü: 0.182 m tahta uzaklığı, 0.07 m braket yarıçapı,
    asin(0.07/0.182) = 22.6 derece). Eski araç bu kısıtı hiç bilmiyordu:
    kamerayı tahtaya bakan rastgele bir küre parçası üzerine koyuyor ve
    rolü keyfi bırakıyordu. 7 eksenli KUKA iiwa'da işe yarıyordu; kendi
    kolumuzda 24 pozun 24'ü de erişilemez çıktı ve kalibrasyon SIFIR kare
    topladı.

    İki dal vardır (asin'in iki çözümü); tohuma en yakın olan seçilir ki
    bilek aralığının ortasında kalsın.
    """
    yaricap = float(np.hypot(kamera_ofseti_m[0], kamera_ofseti_m[1]))
    if yaricap < 1e-12:
        # Kamera alet ekseninin üstünde: kısıt kendiliğinden sağlanır ama
        # ancak tahta da düzlemdeyse. Bu montaj bugün kullanılmıyor.
        return 0.0

    sol = -float(tahta_merkezi_tabanda[0]) * math.sin(q1_rad) + float(
        tahta_merkezi_tabanda[1]
    ) * math.cos(q1_rad)
    if abs(sol / yaricap) > 1.0:
        return None

    faz = math.atan2(-float(kamera_ofseti_m[1]), -float(kamera_ofseti_m[0]))
    ic = math.asin(sol / yaricap)
    adaylar = (ic - faz, math.pi - ic - faz)
    return min(adaylar, key=lambda aci: abs(math.atan2(math.sin(aci), math.cos(aci))))


def kamera_pozlari(
    kalib_cfg: dict[str, Any],
    tahta_pozu_dunyada: Poz,
    hucre_cfg: dict[str, Any],
) -> list[Poz]:
    """Tahtaya bakan, KOLUN ULAŞABİLECEĞİ kalibrasyon pozları (dünya çerçevesi).

    Kalibrasyon kötü şartlanmış bir problemdir: bütün kareler aynı mesafeden
    ve dik alınırsa odak uzaklığı ile mesafe birbirine karışır ve çözüm
    ayrışmaz. Bu yüzden hem mesafe hem eğim hem de azimut değiştirilir.

    POZLAR 5 EKSENİN KISITINA GÖRE KURULUR, sonradan elenmez. Üç serbest
    parametre kolun kendi parametreleridir:

        q1     kol düzleminin azimutu   (azimut_araligi_rad)
        egim   alet ekseninin düşeyden sapması — aralığı MESAFEYE
               bağlıdır (egim_araligi_yakin_rad / _uzak_rad)
        h      kameranın tahtaya uzaklığı (yukseklik_araligi_m)

    Bilek dönüşü q5 SERBEST DEĞİLDİR; kısıttan çözülür (bilek_donusu_rad).
    Çözülemeyen azimutlar atlanır ve sayılır — sessizce yutulmaz.

    Dönen poz KAMERANIN pozudur, kolun değil; kola verilecek TCP hedefine
    çeviren yer _uc_pozu_tabanda'dır.
    """
    poz_cfg = ayarlar.al(kalib_cfg, "pozlar")
    sayi = int(ayarlar.al(poz_cfg, "sayi"))
    yukseklik_alt, yukseklik_ust = ayarlar.al(poz_cfg, "yukseklik_araligi_m")
    yakin_egim = ayarlar.al(poz_cfg, "egim_araligi_yakin_rad")
    uzak_egim = ayarlar.al(poz_cfg, "egim_araligi_uzak_rad")
    azimut_alt, azimut_ust = ayarlar.al(poz_cfg, "azimut_araligi_rad")
    uretici = np.random.default_rng(int(ayarlar.al(poz_cfg, "rastgele_tohumu")))

    taban = _poz_ayardan(ayarlar.al(hucre_cfg, "hucre.robot_tabani_dunyada"))
    ofset = np.asarray(
        ayarlar.al(hucre_cfg, "kamera.ucta.ofset_flans_cercevesinde.konum_m"),
        dtype=np.float64,
    )
    merkez_tabanda = np.asarray(
        cerceveler.cerceveye_al(tahta_pozu_dunyada, taban).konum_m, dtype=np.float64
    )

    pozlar: list[Poz] = []
    kisit_dis = 0
    for sira in range(sayi):
        # Mesafe ve eğim DÜZENLİ taranır (bütün aralığın kapsandığı garanti
        # olsun), azimut RASTGELE seçilir (pozlar tek bir düzlemde
        # hizalanmasın). Eski araçtaki bölüşümün aynısı; değişen yalnız
        # rastgele bırakılan eksenin hangisi olduğu.
        pay = sira / max(1, sayi - 1)
        yukseklik = float(yukseklik_alt + pay * (yukseklik_ust - yukseklik_alt))
        # EĞİM ARALIĞI MESAFEYE BAĞLIDIR — dikdörtgen bir tarama kolun
        # erişebildiği bölgeye sığmıyor. Ayrıntı ve harita: config/cell.yaml,
        # kalibrasyon.ic.pozlar.
        egim_alt = float(yakin_egim[0] + pay * (uzak_egim[0] - yakin_egim[0]))
        egim_ust = float(yakin_egim[1] + pay * (uzak_egim[1] - yakin_egim[1]))
        egim = float(egim_alt + (egim_ust - egim_alt) * ((sira % 4) / 3.0))
        q1 = float(uretici.uniform(azimut_alt, azimut_ust))

        q5 = bilek_donusu_rad(merkez_tabanda, ofset, q1)
        if q5 is None:
            kisit_dis += 1
            continue

        # t4 = alet ekseninin toplam eğimi. pi = dik aşağı; egim kadar
        # geri alınca kamera tahtaya eğik bakar.
        t4 = math.pi - egim
        donme = _rz(q1) @ _ry(t4) @ _rz(q5) @ _FLANS_DONMESI
        bakis = donme[:, 2]
        konum_tabanda = merkez_tabanda - yukseklik * bakis
        pozlar.append(
            cerceveler.carp(taban, cerceveler.matristen(donme, konum_tabanda))
        )

    loglama.olay(
        _kayitci,
        "kalibrasyon_pozlari_uretildi",
        istenen=sayi,
        uretilen=len(pozlar),
        kisit_disi_azimut=kisit_dis,
    )
    return pozlar


def _uc_pozu_tabanda(
    kamera_pozu_dunyada: Poz, hucre_cfg: dict[str, Any]
) -> Poz:
    """İstenen kamera pozunu, kola verilebilecek TCP pozuna çevirir.

    ZİNCİR ÜÇ HALKADIR ve ortadaki bir süre eksikti (2026-09-05'te bulundu):

        kamera = FLANŞ * kamera_ofseti      (braket flanşa cıvatalı)
        TCP    = FLANŞ * alet_ofseti        (alet flanşa takılı)

    yani  TCP = kamera * kamera_ofseti^-1 * alet_ofseti.

    Ofset anahtarı `ofset_flans_cercevesinde` adını Faz 8'de aldı — o güne
    kadar TCP'ye göreydi. Bu araç yeni adı okuyor ama eski zinciri
    kuruyordu: kameradan flanşa iniyor, sonucu TCP hedefiymiş gibi kola
    veriyordu. Fark tam olarak alet boyudur (60 mm) ve hiçbir yerde hata
    vermez — kamera sessizce 60 mm yanlış yerden bakar.
    """
    kamera_ofseti = _poz_ayardan(
        ayarlar.al(hucre_cfg, "kamera.ucta.ofset_flans_cercevesinde")
    )
    flans_dunyada = cerceveler.carp(kamera_pozu_dunyada, cerceveler.ters(kamera_ofseti))
    uc_dunyada = cerceveler.carp(flans_dunyada, fabrika.alet_ofseti(hucre_cfg))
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
    """Her poza gidip kareyi alır, iç köşeleri ve FLANŞ POZUNU kaydeder.

    Flanş pozu iç parametre kalibrasyonu için gereksizdir ama el-göz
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
    flans_pozlari: list[Poz] = []
    erisilemedi = 0
    goremedi = 0
    cozunurluk: tuple[int, int] | None = None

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
        #
        # KAYDEDİLEN FLANŞTIR, TCP DEĞİL. Kamera braketi flanşa cıvatalıdır
        # (driver/base.py, RobotDurumu). El-göz çözücüsü bu zincirden
        # kameranın ÇÖZÜCÜYE VERİLEN çerçevedeki pozunu çıkarır; TCP
        # verilseydi sonuç kameranın TCP'ye göre pozu olurdu ve
        # cell.yaml'daki flanş çerçevesindeki tasarım değeriyle
        # karşılaştırılamazdı — aradaki fark alet boyudur (60 mm).
        durum = kol.durum_al()
        gri = cv2.cvtColor(kamera.kare_al().renk, cv2.COLOR_BGR2GRAY)
        cozunurluk = (gri.shape[1], gri.shape[0])
        bulundu, koseler = cv2.findChessboardCorners(gri, ic_kose, None)
        if not bulundu:
            goremedi += 1
            continue

        nesne_noktalari.append(nesne_sablonu.copy())
        goruntu_noktalari.append(
            cv2.cornerSubPix(gri, koseler, _ALT_PIKSEL_PENCERE, (-1, -1), _ALT_PIKSEL_OLCUT)
        )
        flans_pozlari.append(durum.flans_pozu_robot_tabaninda)

    loglama.olay(
        _kayitci,
        "kose_toplama_bitti",
        istenen_poz=len(pozlar),
        kullanilan=len(nesne_noktalari),
        erisilemedi=erisilemedi,
        goremedi=goremedi,
    )
    if cozunurluk is None:
        # Hiçbir poza gidilemedi: çözünürlük ayardan okunur. Eskiden burada
        # son karenin boyutuna bakılıyordu ve tek kare bile alınamayınca
        # UnboundLocalError ile patlıyordu — asıl arıza (hiçbir poz
        # erişilemiyor) yukarıdaki logda yazılıyken.
        cozunurluk = (
            int(ayarlar.al(hucre_cfg, "kamera.cozunurluk.genislik")),
            int(ayarlar.al(hucre_cfg, "kamera.cozunurluk.yukseklik")),
        )
    return nesne_noktalari, goruntu_noktalari, flans_pozlari, cozunurluk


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
    return _kose_topla(
        kol, kamera, hedef, hucre_cfg,
        kamera_pozlari(kalib_cfg, tahta_pozu, hucre_cfg),
    )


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
