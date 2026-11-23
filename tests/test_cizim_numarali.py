"""Kadrajdaki NUMARALI işaretler (`Isaret.no`, `vision/cizim.py: _numara_ciz`).

Neden var: kalite denetimi ekranında her deliğe yazılı etiket çiziliyordu ve
komşu deliklerin etiketleri (~80 px) delik aralığından (~96 px) uzun olduğu
için üst üste biniyordu (gerçek ekran görüntüsünde görüldü). Numaralı rozet
küçük (20 px) ve etiket yazısı çizmiyor; ad delik tablosunda okunuyor.

`no` verilmezse eski davranış AYNEN sürer (öğretme ve çevrim ekranları
yazılı etiketle çalışıyor, onları bu değişiklik etkilememeli).
"""

from __future__ import annotations

import numpy as np
import pytest

from common import ayarlar
from driver.base import Poz
from driver.camera import IcParametreler
from vision import cizim


@pytest.fixture(scope="module")
def cizim_cfg() -> dict:
    return ayarlar.al(ayarlar.yukle("cell.yaml"), "operator")


@pytest.fixture(scope="module")
def ic() -> IcParametreler:
    return IcParametreler(
        fx=600.0, fy=600.0, cx=320.0, cy=240.0,
        genislik=640, yukseklik=480, distorsiyon=(0.0, 0.0, 0.0, 0.0, 0.0),
    )


def _kamera() -> Poz:
    return Poz.rpy_den([0.55, 0.0, 0.9], [3.14159265, 0.0, 0.0])


def _kare() -> np.ndarray:
    return np.zeros((480, 640, 3), dtype=np.uint8)


def _ciz(ic, cfg, isaretler) -> np.ndarray:
    return cizim.isaretleri_ciz(_kare(), ic, _kamera(), isaretler, cfg)


def _boyali_kutu(cizili: np.ndarray):
    """Boyanmış piksellerin (x0, y0, x1, y1) sınır kutusu."""
    ys, xs = np.nonzero(cizili.any(axis=2))
    return int(xs.min()), int(ys.min()), int(xs.max()), int(ys.max())


def test_numarali_isaret_yaziyi_cizmiyor_ve_kucuk_kaliyor(ic, cizim_cfg) -> None:
    konum = (0.55, 0.0, 0.3)
    yazili = _ciz(ic, cizim_cfg, [cizim.Isaret(konum, "vida_1_1 kaymis", cizim.SINIF_KALITE_KUSUR)])
    numarali = _ciz(ic, cizim_cfg, [cizim.Isaret(konum, "vida_1_1 kaymis", cizim.SINIF_KALITE_KUSUR, no=2)])

    ya, yb, yc, yd = _boyali_kutu(yazili)
    na, nb, nc, nd = _boyali_kutu(numarali)
    assert (nc - na) < (yc - ya), "numarali isaret yazili etiketten genis"
    # Halka + rozet: ~ halka çapı + rozet kayması + rozet çapı, 80 px'in çok altında.
    assert (nc - na) <= 60 and (nd - nb) <= 60, (nc - na, nd - nb)


def test_no_verilmezse_eski_yazili_etiket_aynen_suruyor(ic, cizim_cfg) -> None:
    konum = (0.55, 0.0, 0.3)
    onceki = _ciz(ic, cizim_cfg, [cizim.Isaret(konum, "vida_0", cizim.SINIF_HEDEF)])
    ayni = _ciz(ic, cizim_cfg, [cizim.Isaret(konum, "vida_0", cizim.SINIF_HEDEF, no=None)])
    assert np.array_equal(onceki, ayni)


def test_rozet_capi_delik_araligindan_kucuk(ic, cizim_cfg) -> None:
    """AYAR KONTROLÜ, çizim testi değil: rozetin çapı, komşu delikler arası
    uzaklıktan küçük kalmalı ki iki rozet birbirine binemesin. Aralık
    (~96 px) gerçek ekran görüntüsünden ölçülen sayı; yazılı etiketin
    genişliği (~80 px) o aralığa yakın olduğu için biniyordu. Biri ayardaki
    yarıçapı büyütürse bu test o noktada durdurur."""
    r = int(ayarlar.al(cizim_cfg, "isaret.numara_yaricap_px"))
    olculen_delik_araligi_px = 96
    assert 2 * r < olculen_delik_araligi_px / 2, "rozet delik aralığının yarısını aşıyor"


@pytest.mark.parametrize(
    "sinif, beklenen_rakam_rengi",
    [
        (cizim.SINIF_KALITE_BELIRSIZ, "numara_koyu"),   # sarı: beyaz rakam okunmaz
        (cizim.SINIF_KALITE_KUSUR, "numara_acik"),       # kırmızı
        (cizim.SINIF_KALITE_TAMAM, "numara_koyu"),       # açık yeşil
    ],
)
def test_rakam_rengi_zeminin_parlakligina_gore_seciliyor(
    ic, cizim_cfg, sinif, beklenen_rakam_rengi
) -> None:
    renk = ayarlar.al(cizim_cfg, f"renkler.{sinif}")
    parlaklik = 0.114 * renk[0] + 0.587 * renk[1] + 0.299 * renk[2]
    ayar_adi = "numara_koyu" if parlaklik > 150 else "numara_acik"
    assert ayar_adi == beklenen_rakam_rengi, (sinif, renk, parlaklik)

    cizili = _ciz(ic, cizim_cfg, [cizim.Isaret((0.55, 0.0, 0.3), "v", sinif, no=7)])
    rakam_bgr = tuple(int(v) for v in ayarlar.al(cizim_cfg, f"renkler.{ayar_adi}"))
    assert (cizili == np.array(rakam_bgr, dtype=np.uint8)).all(axis=2).any(), (
        "rakam beklenen renkte cizilmedi"
    )
