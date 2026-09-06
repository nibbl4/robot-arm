"""Hücre yerleşimi kendi tasarım kuralını hâlâ sağlıyor mu (Faz 10).

BU DOSYANIN KORUDUĞU KISIT ÖLÇÜLEREK BULUNDU ve bulunduğunda payı
**0.168 mm** idi — istenen payın %0.8'i:

    plaka yerleşim zarfının garantili en kötü boşluğu   20.168 mm
    tasarımın istediği pay (govde_plaka_boslugu_m)      20.000 mm

Yani yerleşim kuralını sağlıyor ama tam sınırında. Kısıtı belirleyen dört
sayı ÜÇ AYRI DOSYADA duruyor ve bugüne kadar hiçbiri diğerini kontrol
etmiyordu:

    config/parts/*.yaml   simulasyon.yerlesim.rastgele.x/y_araligi_m
    config/parts/*.yaml   parca.govde.boyut_m
    config/parts/*.yaml   parca.yonelim_onceli.yaw_araligi_rad
    config/kol_tasarimi.yaml  tasarim.govde.kaide_yaricapi_m
                              tasarim.yerlesim.govde_plaka_boslugu_m

Bunlardan herhangi biri kıpırdadığında — plaka büyüse, besleme yönü aralığı
açılsa, zarf tabana yaklaştırılsa, kaide kalınlaşsa — plaka kaide sütununa
girer. HİÇBİR ŞEY PATLAMAZ: sim'de plaka sütunun içinden geçer (çarpışma
kontrolü yoktur), gerçek hücrede operatör plakayı oraya fiziksel olarak
koyamaz ve sistem sebebini söyleyemez.

NEDEN 100 TURLUK ÖLÇÜM YETMEZ ve bu test ayrıca gerekli: app/carpisma_olcum.py
100 turda en dar boşluğu +22.124 mm ölçtü. O sayı bir TESADÜFTÜR — o turlarda
çekilen rastgele sayıların en kötüsü. Zarfın garantisi ayrı bir sorudur ve
buradaki gibi analitik olarak, çekilişten bağımsız cevaplanır.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from common import ayarlar

# Zarf taraması sürekli bir uzayda yapılıyor; ızgara adım sayısı, aranan
# en küçüğün ızgaraya takılmaması için bol seçildi. Ölçüldü: 61x91x51 ile
# 121x181x101 arasındaki fark 0.001 mm'nin altında, yani sonuç ızgara
# sıklığına duyarlı değil.
_IZGARA_X = 61
_IZGARA_Y = 91
_IZGARA_YAW = 51

# Yüksekliklerin aynı sayı olması gerekiyor; tolerans yalnız YAML'daki
# ondalık yazımın kayan nokta gürültüsüne pay bırakır.
_YUKSEKLIK_TOLERANS_M = 1e-9


@pytest.fixture(scope="module")
def hucre_cfg() -> dict:
    return ayarlar.yukle("cell.yaml")


@pytest.fixture(scope="module")
def tasarim_cfg() -> dict:
    return ayarlar.yukle("kol_tasarimi.yaml")


@pytest.fixture(scope="module")
def parca_cfg(hucre_cfg: dict) -> dict:
    """Sahneye FİİLEN konan parça.

    Ad elle yazılmaz: hangi parçanın konduğunu hücre söyler (Faz 8'de
    öğrenilen ders — tarif çelişkisi 17 testi düşürmüştü).
    """
    return ayarlar.yukle(str(ayarlar.al(hucre_cfg, "hucre.parca.tanim_dosyasi")))


def _kutuya_uzaklik_m(
    merkez_xy_m: tuple[float, float],
    yaw_rad: float,
    yari_boyut_m: np.ndarray,
) -> float:
    """Kaide ekseninin (orijin), verilen dikdörtgene yatay uzaklığı.

    Nokta kutunun kendi çerçevesine alınır, kutuya kırpılır, aradaki mesafe
    ölçülür — dönmüş dikdörtgene uzaklığın kapalı formu.
    """
    kosinus, sinus = math.cos(yaw_rad), math.sin(yaw_rad)
    donme = np.array([[kosinus, -sinus], [sinus, kosinus]])
    yerel = donme.T @ (-np.asarray(merkez_xy_m, dtype=float))
    return float(np.linalg.norm(yerel - np.clip(yerel, -yari_boyut_m, yari_boyut_m)))


def _zarfin_en_dar_boslugu_m(parca_cfg: dict, tasarim_cfg: dict) -> tuple[float, dict]:
    """Plakanın konabileceği HER yerleşimde kaide sütununa en dar boşluk."""
    x_araligi = ayarlar.al(parca_cfg, "simulasyon.yerlesim.rastgele.x_araligi_m")
    y_araligi = ayarlar.al(parca_cfg, "simulasyon.yerlesim.rastgele.y_araligi_m")
    yaw_araligi = ayarlar.al(parca_cfg, "parca.yonelim_onceli.yaw_araligi_rad")
    boyut = ayarlar.al(parca_cfg, "parca.govde.boyut_m")
    yari = np.array([float(boyut[0]) / 2.0, float(boyut[1]) / 2.0])
    kaide_yaricapi_m = float(ayarlar.al(tasarim_cfg, "tasarim.govde.kaide_yaricapi_m"))

    en_dar_m = float("inf")
    en_kotu: dict = {}
    for x_m in np.linspace(float(x_araligi[0]), float(x_araligi[1]), _IZGARA_X):
        for y_m in np.linspace(float(y_araligi[0]), float(y_araligi[1]), _IZGARA_Y):
            for yaw_rad in np.linspace(
                float(yaw_araligi[0]), float(yaw_araligi[1]), _IZGARA_YAW
            ):
                bosluk_m = _kutuya_uzaklik_m((x_m, y_m), yaw_rad, yari) - kaide_yaricapi_m
                if bosluk_m < en_dar_m:
                    en_dar_m = bosluk_m
                    en_kotu = {"x_m": x_m, "y_m": y_m, "yaw_rad": yaw_rad}
    return en_dar_m, en_kotu


def test_plaka_zarfi_kaide_sutununa_girmiyor(parca_cfg: dict, tasarim_cfg: dict) -> None:
    """Plakanın konabileceği hiçbir yerleşim kaide sütununu kesmemeli.

    Bu, payın sağlanıp sağlanmadığından ÖNCE gelen kaba kısıt: boşluk
    negatifse plaka fiziksel olarak oraya konamaz.
    """
    en_dar_m, en_kotu = _zarfin_en_dar_boslugu_m(parca_cfg, tasarim_cfg)
    assert en_dar_m > 0.0, (
        f"plaka yerlesim zarfi kaide sutununu KESIYOR: {en_dar_m * 1000:.3f} mm, "
        f"en kotu yerlesim {en_kotu}"
    )


def test_plaka_zarfi_tasarimin_istedigi_payi_sagliyor(
    parca_cfg: dict, tasarim_cfg: dict
) -> None:
    """Zarfın her noktasında boşluk >= govde_plaka_boslugu_m olmalı.

    ÖLÇÜLEN (2026-09-05): 20.168 mm, istenen 20.000 mm, **pay 0.168 mm**.
    Eşik burada ölçüme uydurulmadı — tasarım dosyasındaki kuralın kendisi
    okunuyor. Kural değişirse test onunla birlikte değişir; zarf değişirse
    test düşer. İkisinin ayrışması tam olarak engellenmek istenen şey.
    """
    istenen_pay_m = float(
        ayarlar.al(tasarim_cfg, "tasarim.yerlesim.govde_plaka_boslugu_m")
    )
    en_dar_m, en_kotu = _zarfin_en_dar_boslugu_m(parca_cfg, tasarim_cfg)
    assert en_dar_m >= istenen_pay_m, (
        f"plaka zarfi tasarimin istedigi payi saglamiyor: "
        f"{en_dar_m * 1000:.3f} mm < {istenen_pay_m * 1000:.3f} mm, "
        f"en kotu yerlesim {en_kotu}"
    )


def test_zarf_masanin_uzerinde_kaliyor(parca_cfg: dict, hucre_cfg: dict) -> None:
    """Plaka hiçbir yerleşimde masadan taşmamalı.

    Taşarsa gerçek hücrede yere düşer; simülasyonda ise havada durur ve
    kimse fark etmez (masa yalnız görsel bir kutu olarak da iş görür).
    """
    x_araligi = ayarlar.al(parca_cfg, "simulasyon.yerlesim.rastgele.x_araligi_m")
    y_araligi = ayarlar.al(parca_cfg, "simulasyon.yerlesim.rastgele.y_araligi_m")
    boyut = ayarlar.al(parca_cfg, "parca.govde.boyut_m")
    # Yaw serbest olduğu için en geniş yayılım yarı köşegendir; bu, yaw'dan
    # bağımsız ve daima güvenli taraftaki sınırdır.
    yari_kosegen_m = math.hypot(float(boyut[0]), float(boyut[1])) / 2.0

    masa = _masa_kutusu(hucre_cfg)
    masa_merkezi = ayarlar.al(ayarlar.al(masa, "poz_dunyada"), "konum_m")
    masa_boyutu = ayarlar.al(masa, "boyut_m")

    for eksen, aralik in ((0, x_araligi), (1, y_araligi)):
        parca_en_uzak_m = max(
            abs(float(aralik[0]) - float(masa_merkezi[eksen])),
            abs(float(aralik[1]) - float(masa_merkezi[eksen])),
        ) + yari_kosegen_m
        masa_yarisi_m = float(masa_boyutu[eksen]) / 2.0
        assert parca_en_uzak_m <= masa_yarisi_m, (
            f"plaka zarfi masadan tasiyor (eksen {eksen}): "
            f"{parca_en_uzak_m * 1000:.1f} mm > {masa_yarisi_m * 1000:.1f} mm"
        )


def test_robot_tabani_calisma_yuzeyiyle_ayni_yukseklikte(hucre_cfg: dict) -> None:
    """Robot tabanı z'si, çalışma yüzeyi ve masanın üst yüzeyi AYNI sayı olmalı.

    Aynı yükseklik üç ayrı yerde duruyor:
        hucre.calisma_yuzeyi_yuksekligi_m       açık değer
        masa kutusu konum_m[2] + boyut_m[2]/2   geometriden türeyen
        hucre.robot_tabani_dunyada.konum_m[2]   robotun cıvatalandığı yer

    tests/test_dedektor.py ilk ikisini bağlıyordu; ÜÇÜNCÜSÜ SERBESTTİ.
    Ayrışırsa hiçbir şey patlamaz ve arıza sessizdir: robot masanın içine
    ya da havaya monte edilmiş olur, kol bütün hedeflere o kadar yakın ya
    da uzak durur, ve §3'ün bütün sapma ölçümleri kayar.

    Robotun çalışma yüzeyine monte olması Faz 8'in ölçülmüş kararıdır
    (cell.yaml: zeminde 0.988 m erişim isterken yüzeyde 0.376 m).
    """
    yuzey_m = float(ayarlar.al(hucre_cfg, "hucre.calisma_yuzeyi_yuksekligi_m"))
    taban_m = float(
        ayarlar.al(ayarlar.al(hucre_cfg, "hucre.robot_tabani_dunyada"), "konum_m")[2]
    )
    masa = _masa_kutusu(hucre_cfg)
    masa_ustu_m = float(
        ayarlar.al(ayarlar.al(masa, "poz_dunyada"), "konum_m")[2]
    ) + float(ayarlar.al(masa, "boyut_m")[2]) / 2.0

    assert abs(taban_m - yuzey_m) <= _YUKSEKLIK_TOLERANS_M, (
        f"robot tabani calisma yuzeyinde degil: {taban_m} != {yuzey_m}"
    )
    assert abs(taban_m - masa_ustu_m) <= _YUKSEKLIK_TOLERANS_M, (
        f"robot tabani masanin ust yuzeyinde degil: {taban_m} != {masa_ustu_m}"
    )


def _masa_kutusu(hucre_cfg: dict) -> dict:
    masalar = [
        kutu
        for kutu in ayarlar.varsa(hucre_cfg, "hucre.kutular", [])
        if ayarlar.al(kutu, "ad") == "masa"
    ]
    assert len(masalar) == 1, "hucrede tam olarak bir 'masa' kutusu bekleniyor"
    return masalar[0]


# --- kamera braketi: aynı sayı üç dosyada (Faz 10, adım 1c) ---------------


def test_braket_yaricapi_urdf_ve_kamera_ofsetinde_ayni(
    hucre_cfg: dict, tasarim_cfg: dict
) -> None:
    """Kameranın yanal ofseti ile braketin tasarım yarıçapı AYNI sayı olmalı.

    İki dosyada duruyorlar ve 2026-09-06'ya kadar hiçbiri diğerini kontrol
    etmiyordu:

        config/cell.yaml          kamera.ucta.ofset_flans_cercevesinde.konum_m
        config/kol_tasarimi.yaml  tasarim.kamera_braketi.yanal_yaricap_m

    Braket artık URDF'in bir uzvu (kinematics/urdf_uret.py) ve konumunu
    İKİNCİSİNDEN alıyor; kamera pozunu hesaplayan kod (sim/pybullet_camera.py)
    ise BİRİNCİSİNDEN. Ayrışırlarsa kamera modelde bir yerde, çarpışma
    gövdesi başka yerde olur ve HİÇBİR ŞEY PATLAMAZ: el-göz kalibrasyonu
    kendi içinde tutarlı ama gerçek montajla ilgisiz bir sayıyı doğrular,
    braket boşluk ölçümleri var olmayan bir geometriyi ölçer.

    y ve z bileşenleri de bağlanıyor: braket alet ekseninin YANINDADIR
    (yalnız +x) ve flanş YÜZÜNDEDİR (z=0). Üretici bu düzeni varsayarak
    eklem başlangıcını [yaricap, 0, 0] yazıyor.
    """
    ofset = ayarlar.al(hucre_cfg, "kamera.ucta.ofset_flans_cercevesinde")
    konum = [float(v) for v in ayarlar.al(ofset, "konum_m")]
    yaricap = float(ayarlar.al(tasarim_cfg, "tasarim.kamera_braketi.yanal_yaricap_m"))

    assert konum[0] == pytest.approx(yaricap, abs=1e-12), (
        f"kamera ofseti {konum[0]} m, braket tasarim yaricapi {yaricap} m — "
        "URDF'teki braket ile kameranin yeri ayrismis"
    )
    assert konum[1:] == pytest.approx([0.0, 0.0], abs=1e-12)
    assert [float(v) for v in ayarlar.al(ofset, "rpy_rad")] == pytest.approx(
        [0.0, 0.0, 0.0], abs=1e-12
    )


def test_kameranin_tcp_gerisi_alet_boyuyla_tutarli(
    hucre_cfg: dict, tasarim_cfg: dict
) -> None:
    """`eksenel_geri_m`, aletin TCP ofseti kadar olmalı.

    Kamera flanş yüzündedir (yukarıdaki test), alet ise flanştan
    `uc_ofseti.konum_m[2]` kadar ileri uzanır — yani kamera TCP'nin tam o
    kadar gerisindedir. Tasarım türetmesi (app/tasarim_turet.py, tcp_bulutu)
    tarama noktalarını bu sayıyla yerleştiriyor: ayrışırsa kol tarama pozunda
    plakaya yanlış mesafeden bakar ve ÖLÇEK kayar — §3'ün bütün mm/piksel
    sayıları sessizce yanlış olur.
    """
    alet_cfg = ayarlar.yukle(str(ayarlar.al(hucre_cfg, "alet.tanim_dosyasi")))
    alet_boyu = float(ayarlar.al(alet_cfg, "alet.uc_ofseti.konum_m")[2])
    geri = float(ayarlar.al(tasarim_cfg, "tasarim.kamera_braketi.eksenel_geri_m"))
    assert geri == pytest.approx(alet_boyu, abs=1e-12), (
        f"tasarim kamerayi TCP'nin {geri} m gerisinde varsayiyor ama alet "
        f"{alet_boyu} m uzun — tarama mesafesi ve olcek kayar"
    )
