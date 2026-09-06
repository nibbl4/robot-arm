"""Dinamik tork ölçüm aracının kendi doğruluğu (app/tork_dinamik_olcum.py).

NEYİ KORUYOR. Bu araç §5'in tork alt sınırını yeniden ölçüyor ve o sayı
Faz 12/13'te MOTOR SEÇECEK. Aracın sessizce yanlış ölçmesi, yanlış motorun
satın alınması demektir — sim'de görünmeyen, para harcandıktan sonra ortaya
çıkan bir hata sınıfı.

PYBULLET KOŞULMAZ. Sınanan şey fizik değil, ölçüm mantığıdır: düzlem nereden
türetiliyor, "düzlem altı gezi" nasıl gruplanıyor, doyum nasıl sayılıyor,
tavan aşıldığında ne oluyor. Üçü de sentetik diziyle sınanabilir ve öyle
sınanmalıdır — 20 turluk bir koşuyu teste sokmak testi dakikalara çıkarır
ve hatayı gösterdiği yeri kaybettirir.
"""

from __future__ import annotations

import pytest

from app.tork_dinamik_olcum import (
    DoyumOlcumu,
    _dokun_ayari,
    _hedefi_dogrula,
    hedef_yuksekligi_m,
)
from common import ayarlar
from driver.base import Poz, SurucuHatasi


# --- iniş düzleminin türetilmesi ----------------------------------------


def test_hedef_yuksekligi_yuzey_arti_kalinlik():
    """Düzlem = çalışma yüzeyi + plaka kalınlığı − iniş derinliği.

    Delik AĞZI plakanın üst yüzeyidir (PROJE.md §3). Yanlış türetilirse aşma
    yanlış bir sıfır noktasına göre ölçülür ve sayı "ölçülmüş" görünmesine
    rağmen anlamsız olur.
    """
    hucre_cfg = {"hucre": {"calisma_yuzeyi_yuksekligi_m": 0.30}}
    parca_cfg = {"parca": {"govde": {"boyut_m": [0.12, 0.08, 0.006]}}}
    senaryo_cfg = {
        "senaryo": {
            "adimlar": [
                {"yetenek": "tara"},
                {"yetenek": "hedefleri_dolas",
                 "her_hedefte": {"yetenek": "dokun", "inis_derinligi_m": 0.0}},
            ]
        }
    }
    assert hedef_yuksekligi_m(hucre_cfg, parca_cfg, senaryo_cfg) == pytest.approx(0.306)

    # İniş derinliği verilirse düzlem O KADAR aşağı iner: komutlanan yolun
    # kendisi plakanın içine girer ve aşma ona göre ölçülür.
    senaryo_cfg["senaryo"]["adimlar"][1]["her_hedefte"]["inis_derinligi_m"] = 0.002
    assert hedef_yuksekligi_m(hucre_cfg, parca_cfg, senaryo_cfg) == pytest.approx(0.304)


def test_dokun_adimi_yoksa_olcum_durur():
    """'dokun' içermeyen bir tarifte aşma tanımsızdır; sessizce sıfır dönmez."""
    senaryo_cfg = {"senaryo": {"adimlar": [{"yetenek": "tara"}]}}
    with pytest.raises(SurucuHatasi):
        _dokun_ayari(senaryo_cfg)


def test_gercek_tarif_ve_hucre_ile_turetme_tutarli():
    """Depodaki gerçek ayarlarla türetilen düzlem, deliklerin z'siyle aynı.

    Sabit sayı yazılmaz: iki bağımsız yol (hücre+parça ayarı ile parçanın
    kendi delik tanımı) aynı düzlemi vermek zorundadır.
    """
    hucre_cfg = ayarlar.yukle("cell.yaml")
    senaryo_cfg = ayarlar.yukle("senaryo/delik_dolasma.yaml")
    parca_cfg = ayarlar.yukle(str(ayarlar.al(senaryo_cfg, "senaryo.parca")))

    duzlem_m = hedef_yuksekligi_m(hucre_cfg, parca_cfg, senaryo_cfg)
    yuzey_m = float(ayarlar.al(hucre_cfg, "hucre.calisma_yuzeyi_yuksekligi_m"))
    kalinlik_m = float(ayarlar.al(parca_cfg, "parca.govde.boyut_m")[2])
    assert duzlem_m == pytest.approx(yuzey_m + kalinlik_m)


def test_turetilen_duzlem_komutlanan_hedefle_sinaniyor():
    """Türetme ile kola FİİLEN verilen hedef ayrışırsa ölçüm durur."""
    def _dokunus(z_m):
        class _D:
            hedef_poz_dunyada = Poz(konum_m=(0.2, 0.0, z_m), yonelim_quat=(0, 0, 0, 1))
        return _D()

    _hedefi_dogrula([_dokunus(0.306)], 0.306, 0.001)          # tutuyor
    with pytest.raises(SurucuHatasi):
        _hedefi_dogrula([_dokunus(0.310)], 0.306, 0.001)      # 4 mm ayrışma


# --- düzlem altı gezilerin gruplanması ----------------------------------


_BIRLESME_YARICAPI_M = 0.0015  # hareket.konum_tolerans_m


def _olcum(hedef_z_m=0.306, tavan_nm=2.0, doyum_esigi=0.999,
           birlesme_m=_BIRLESME_YARICAPI_M):
    return DoyumOlcumu(hedef_z_m, [tavan_nm], doyum_esigi, birlesme_m)


def _dizi_ver(olcum, z_dizisi, tork_nm=0.0, xy_m=(0.0, 0.0)):
    for z in z_dizisi:
        olcum.ornekle([tork_nm], z, xy_m)
    olcum.kapat()


def test_bir_dalis_bir_inis_sayilir():
    """Bir iniş = düzlemin altına inip geri çıkan kesintisiz bir dizi."""
    olcum = _olcum()
    _dizi_ver(olcum, [0.310, 0.307, 0.3055, 0.3040, 0.3055, 0.307, 0.310])
    assert len(olcum.geziler_m) == 1
    assert olcum.geziler_m[0] == pytest.approx(0.002, abs=1e-9)  # 0.306 - 0.304


def test_ayri_deliklerdeki_dalislar_ayri_sayilir():
    """Farklı deliklere inen iki dalış birleştirilmez."""
    olcum = _olcum()
    olcum.ornekle([0.0], 0.310, (0.20, 0.0))
    olcum.ornekle([0.0], 0.305, (0.20, 0.0))
    olcum.ornekle([0.0], 0.310, (0.20, 0.0))
    olcum.ornekle([0.0], 0.303, (0.24, 0.0))   # 40 mm ötede: baska delik
    olcum.ornekle([0.0], 0.310, (0.24, 0.0))
    olcum.kapat()
    assert len(olcum.geziler_m) == 2
    assert olcum.geziler_m[0] == pytest.approx(0.001, abs=1e-9)
    assert olcum.geziler_m[1] == pytest.approx(0.003, abs=1e-9)


def test_ayni_hedefteki_iki_dalis_tek_inis_sayilir():
    """ÖLÇÜLEREK BULUNDU: kol dalıp düzlemin üstüne çıkıyor ve yeniden dalıyor.

    Ham gruplama bunu iki iniş sayıyordu (20 turda 77 gezi / 60 iniş) ve her
    fazladan küçük gezi ortalamayı aşağı çekiyordu — ölçüm, ölçtüğü şeyi
    olduğundan İYİ gösteriyordu. Derinlik ikisinin büyüğüdür.
    """
    olcum = _olcum()
    _dizi_ver(olcum, [0.310, 0.3030, 0.3065, 0.3050, 0.310], xy_m=(0.20, 0.0))
    assert len(olcum.geziler_m) == 1
    assert olcum.geziler_m[0] == pytest.approx(0.003, abs=1e-9)


def test_kosu_sonunda_acik_kalan_inis_kaydedilir():
    """Son iniş düzlemin altındayken koşu biterse o iniş kaybolmaz."""
    olcum = _olcum()
    _dizi_ver(olcum, [0.310, 0.304])
    assert olcum.geziler_m == [pytest.approx(0.002, abs=1e-9)]


def test_duzlemin_ustunde_kalan_iz_asma_uretmez():
    """Hiç değmeyen bir yol aşma üretmez — sıfır ile 'yok' karışmaz."""
    olcum = _olcum()
    _dizi_ver(olcum, [0.330, 0.320, 0.310, 0.3061])
    assert olcum.geziler_m == []


# --- doyum sayımı --------------------------------------------------------


def test_doyum_tavana_dayanan_ornekleri_sayar():
    olcum = _olcum(tavan_nm=2.0, doyum_esigi=0.999)
    for tork in (0.5, 1.9, 2.0, 1.999, 0.0):
        olcum.ornekle([tork], 0.400)
    # 2.0 ve 1.999 esigi (1.998) geciyor; 1.9 gecmiyor.
    assert olcum.doyum_ornegi[0] == 2
    assert olcum.doyum_orani(0) == pytest.approx(2 / 5)
    assert olcum.en_buyuk_tork_nm[0] == pytest.approx(2.0)


def test_tavani_asan_tork_olcumu_durdurur():
    """Tavan türetmesinin sınavı — PyBullet uygulanan torku maxForce'a kırpar.

    Aşılıyorsa türetme (URDF effort x kuvvet_pay_orani) sürücünün fiilen
    uyguladığından ayrışmış demektir ve doyum oranı sessizce yanlış çıkardı.
    """
    olcum = _olcum(tavan_nm=2.0)
    with pytest.raises(SurucuHatasi):
        olcum.ornekle([2.5], 0.400)


def test_ornek_sayilmadan_doyum_orani_yok():
    """Hiç örnek yokken oran None — sıfır bölmesi ya da sahte '%0' olmaz."""
    assert _olcum().doyum_orani(0) is None
