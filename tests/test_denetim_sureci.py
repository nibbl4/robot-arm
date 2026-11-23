"""Denetim sürecinin tarif değiştirme isteği — süreç ve fizik DOĞMADAN.

`_istekleri_karsila` kuyruktan okuyup kuyruğa yazıyor; sıradan `queue.Queue`
yeter. Gerçek bağlantıyla uçtan uca deneme elle ekran görüntüsüyle yapıldı.
"""

from __future__ import annotations

import queue

import pytest

from arayuz import denetim_sureci
from common import ayarlar
from common.ayarlar import AyarHatasi


@pytest.fixture(scope="module")
def cfgler():
    return ayarlar.yukle("vision.yaml"), ayarlar.yukle("cell.yaml")


def test_denetci_kur_tariften_ad_ve_delik_adedini_verir(cfgler):
    vision_cfg, hucre_cfg = cfgler
    denetci, ad, adet = denetim_sureci._denetci_kur(
        None, "parts/plaka_kucuk.yaml", vision_cfg, hucre_cfg
    )
    assert denetci is not None and ad and adet == 6


def test_denetci_kur_olmayan_tarifte_ayar_hatasi_verir(cfgler):
    vision_cfg, hucre_cfg = cfgler
    with pytest.raises(AyarHatasi):
        denetim_sureci._denetci_kur(None, "parts/yok.yaml", vision_cfg, hucre_cfg)


def _kos(istekler, cfgler, denetci="ESKI"):
    vision_cfg, hucre_cfg = cfgler
    gelen, giden = queue.Queue(), queue.Queue()
    for i in istekler:
        gelen.put(i)
    gelen.put((denetim_sureci.ISTEK_KAPAN,))
    denetim_sureci._istekleri_karsila(gelen, giden, denetci, None, hucre_cfg, None, vision_cfg)
    cevaplar = []
    while not giden.empty():
        cevaplar.append(giden.get())
    return cevaplar


def test_tarif_istegi_tarif_mesaji_doner(cfgler):
    cevaplar = _kos([(denetim_sureci.ISTEK_TARIF, "parts/plaka_kucuk.yaml")], cfgler)
    assert cevaplar[0][0] == denetim_sureci.MESAJ_TARIF and cevaplar[0][2] == 6


def test_bozuk_tarif_hata_doner_ve_surec_yasamaya_devam_eder(cfgler):
    cevaplar = _kos(
        [
            (denetim_sureci.ISTEK_TARIF, "parts/yok.yaml"),
            (denetim_sureci.ISTEK_TARIF, "parts/plaka_kucuk.yaml"),
        ],
        cfgler,
    )
    assert [c[0] for c in cevaplar] == [denetim_sureci.MESAJ_HATA, denetim_sureci.MESAJ_TARIF]
