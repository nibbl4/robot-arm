"""Kalibrasyon hattının testleri — PROJE.md §9.

Buradaki asıl soru şu: kalibrasyon kodu DOĞRU mu? Bu soru gerçek kamerayı
beklemeden cevaplanabilir, çünkü simülasyonda kameranın gerçek iç
parametreleri ayar dosyasındaki görüş açısından türetilir ve tam olarak
bilinir. Kalibrasyonun geri kazandığı değer onunla karşılaştırılır.

Bu, donanıma geçişte "kalibrasyon mu yanlış, mercek mi kötü" sorusunu ortadan
kaldırır: kod sınanmış olur, geriye yalnız gerçek merceğin ölçülmesi kalır.

ÖLÇÜLEN GÜRÜLTÜ TABANI: iç parametreler gerçek değerlerine SABİTLENİP yalnız
tahta pozları çözüldüğünde bile artık hata 0.374 piksel çıkıyor (640x480) ve
çözünürlük 1280x960'a çıkarılınca 0.358'e ancak iniyor. Yani bu taban
kalibrasyonun kusuru değil, yazılım oluşturucunun kenar kırıklığıdır.
Eşikler bu tabanın üstüne konur.
"""

from __future__ import annotations

import copy
import math

import numpy as np
import pytest

from app import kalibrasyon_ic
from common import ayarlar, fabrika
from driver.base import Poz, RobotDriver
from kinematics import cerceveler


@pytest.fixture(scope="module")
def robot_cfg() -> dict:
    return ayarlar.yukle("robot.yaml")


@pytest.fixture(scope="module")
def hucre_cfg() -> dict:
    cfg = copy.deepcopy(ayarlar.yukle("cell.yaml"))
    cfg["simulasyon"]["gui"] = False
    cfg["simulasyon"]["gercek_zamanli"] = False
    return cfg


@pytest.fixture(scope="module")
def hucre(robot_cfg: dict, hucre_cfg: dict):
    """Kol, kamera ve kalibrasyon hedefi — modül boyunca tek kurulum.

    Kalibrasyon 24 poz dolaşır; her test için yeniden kurmak testi
    dakikalara çıkarırdı.
    """
    kol = fabrika.robot_surucusu_yap(robot_cfg, hucre_cfg)
    kol.baglan()
    kamera = fabrika.kamera_yap(hucre_cfg, kol)
    kamera.baglan()
    hedef = fabrika.kalibrasyon_hedefi_yap(hucre_cfg, kol)
    yield kol, kamera, hedef
    kamera.kes()
    kol.kes()


@pytest.fixture(scope="module")
def kalibrasyon(hucre, hucre_cfg: dict) -> dict:
    """Kalibrasyonu bir kez koşar; sonuç testler arasında paylaşılır."""
    kol, kamera, hedef = hucre
    sonuc = kalibrasyon_ic.kalibre_et(kol, kamera, hedef, hucre_cfg)
    assert sonuc is not None, "kalibrasyon yeterli kare toplayamadi"
    return sonuc


# --- bakan_poz: kalibrasyonun poz üretiminin temeli ----------------------


def test_bakan_poz_hedefe_bakiyor() -> None:
    """Üretilen pozun +Z ekseni hedefi gösterir (OpenCV kamera çerçevesi)."""
    for konum, hedef_m in (
        ([0.0, 0.0, 0.5], [0.0, 0.0, 0.0]),          # tam tepeden
        ([0.3, -0.2, 0.6], [0.56, 0.0, 0.3]),        # eğik
        ([0.5, 0.5, 0.1], [0.0, 0.0, 0.0]),          # neredeyse yatay
    ):
        poz = kalibrasyon_ic.bakan_poz(np.array(konum), np.array(hedef_m))
        _, _, bakis = cerceveler.eksenler(poz)

        beklenen = np.array(hedef_m) - np.array(konum)
        beklenen /= np.linalg.norm(beklenen)
        assert np.allclose(bakis, beklenen, atol=1e-12)


def test_bakan_poz_dik_cerceve_uretir() -> None:
    """Eksenler birim ve dik, çerçeve sağ el kuralına uyuyor.

    Bozuk bir dönme matrisi kuaterniyona çevrilirken sessizce normalize
    edilir ve hata ancak metrelerce sapma olarak görünür.
    """
    poz = kalibrasyon_ic.bakan_poz(np.array([0.3, -0.2, 0.6]), np.array([0.56, 0.0, 0.3]))
    matris = cerceveler.donme_matrisi(poz)

    assert np.allclose(matris.T @ matris, np.eye(3), atol=1e-12)
    assert float(np.linalg.det(matris)) == pytest.approx(1.0, abs=1e-12)


def test_kamera_pozu_uc_pozuna_dogru_cevriliyor(hucre_cfg: dict) -> None:
    """İstenen kamera pozu ile TCP pozu arasındaki çevrim tersinir.

    Kamera uca monte: kamera = uc * ofset. Araç bu bağıntıyı ters çevirip
    kola komut veriyor; ters çevrim yanlışsa kol her karede yanlış yerden
    bakar ve kalibrasyon sessizce bozulur.
    """
    kamera_pozu = kalibrasyon_ic.bakan_poz(
        np.array([0.56, 0.0, 0.62]), np.array([0.56, 0.0, 0.30])
    )
    uc_tabanda = kalibrasyon_ic._uc_pozu_tabanda(kamera_pozu, hucre_cfg)

    # İleri yönü elle kur: taban -> dünya, sonra uç ofseti.
    taban = kalibrasyon_ic._poz_ayardan(ayarlar.al(hucre_cfg, "hucre.robot_tabani_dunyada"))
    ofset = kalibrasyon_ic._poz_ayardan(
        ayarlar.al(hucre_cfg, "kamera.ucta.ofset_uc_cercevesinde")
    )
    geri = cerceveler.carp(cerceveler.carp(taban, uc_tabanda), ofset)

    assert geri.konum_farki_m(kamera_pozu) < 1e-12
    assert geri.aci_farki_rad(kamera_pozu) < 1e-12


# --- hedefin kendisi -----------------------------------------------------


def test_nesne_noktalari_ic_kose_sayisinca(hucre) -> None:
    """Nesne noktaları iç köşe sayısı kadar ve kare aralığıyla dizili."""
    _, _, hedef = hucre
    sutun, satir = hedef.ic_kose()
    noktalar = hedef.nesne_noktalari()

    assert noktalar.shape == (sutun * satir, 3)
    assert np.allclose(noktalar[:, 2], 0.0), "tahta düzlemdir; z sıfır olmalı"

    # Komşu iç köşeler arası uzaklık tam olarak kare kenarıdır. Bu uzaklık
    # kalibrasyonun TEK referans ölçüsüdür; yanlışsa bütün ölçek yanlış olur.
    assert float(noktalar[1, 0] - noktalar[0, 0]) == pytest.approx(hedef.kare_m())


# --- §9: kalibrasyon gerçeği geri kazanıyor mu ---------------------------


def test_odak_uzakligi_geri_kazaniliyor(kalibrasyon: dict, hucre) -> None:
    """Kalibrasyonun bulduğu fx/fy, simülasyonun bildiği gerçekle örtüşüyor."""
    _, kamera, _ = hucre
    karsilastirma = kalibrasyon_ic.gercekle_karsilastir(kalibrasyon, kamera)
    sinir = float(ayarlar.al(_esikler(), "azami_odak_hatasi_yuzde"))

    assert karsilastirma["fx_hatasi_yuzde"] < sinir
    assert karsilastirma["fy_hatasi_yuzde"] < sinir


def test_olmayan_distorsiyon_uydurulmuyor(kalibrasyon: dict, hucre) -> None:
    """Simülasyonda gerçek distorsiyon sıfırdır; araç bozulma icat etmemeli.

    Bu testin gerekçesi ölçüldü: k3 serbest bırakıldığında yüksek dereceli
    terim köşe gürültüsünü emiyor ve |k|max 0.29'a çıkıyor — hiç distorsiyon
    olmayan bir sahnede. k3 sabitlenince 0.028'e iniyor. Ayar
    (kalibrasyon.ic.model) bu yüzden var.
    """
    _, kamera, _ = hucre
    karsilastirma = kalibrasyon_ic.gercekle_karsilastir(kalibrasyon, kamera)
    sinir = float(ayarlar.al(_esikler(), "azami_uydurma_distorsiyonu"))

    assert karsilastirma["en_buyuk_distorsiyon"] < sinir, (
        "colucu olmayan bir distorsiyonu uyduruyor"
    )


def test_esikler_asilmiyor(kalibrasyon: dict, hucre, hucre_cfg: dict) -> None:
    """§9'un kabul testi. Aşılırsa mesaj hangi ölçü olduğunu söyler."""
    _, kamera, _ = hucre
    asanlar = kalibrasyon_ic.esikleri_degerlendir(kalibrasyon, kamera, hucre_cfg)
    assert not asanlar, "kalibrasyon esigi asildi: " + "; ".join(asanlar)


def test_yeterli_kare_toplaniyor(kalibrasyon: dict) -> None:
    """Kare sayısı düşerse kalibrasyon şansa kalır; erken söylenir."""
    asgari = int(ayarlar.al(_esikler(), "asgari_kare"))
    assert kalibrasyon["kare_sayisi"] >= asgari


def _esikler() -> dict:
    return ayarlar.al(ayarlar.yukle("cell.yaml"), "kalibrasyon.ic.esikler")
