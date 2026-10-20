"""Plaka çiziminin metre ↔ piksel dönüşümü — Qt AÇMADAN.

`arayuz/form.py`'nin testleriyle aynı kalıp: sınanan şey pencerenin çizimi
değil KARARIDIR. Bu dosya PySide6 kurulu olmasa da koşar.
"""

from __future__ import annotations

from dataclasses import dataclass

import pytest

from arayuz import yerlesim


@dataclass(frozen=True)
class _Delik:
    ad: str
    merkez_xy_parcada_m: tuple[float, float]


_BOYUT_M = (0.120, 0.080)


def _kurulum(genislik=400.0, yukseklik=300.0, pay=24.0):
    kurulum = yerlesim.yerlesim_kur(genislik, yukseklik, _BOYUT_M, pay)
    assert kurulum is not None
    return kurulum


def test_en_boy_orani_KORUNUYOR() -> None:
    """Eksenleri ayrı ölçeklemek plakayı widget'a tam oturturdu ama delik
    örüntüsünü GERERDİ — operatörün bu çizimden okuduğu tek şey o biçim."""
    kurulum = _kurulum()
    assert kurulum.genislik_px / kurulum.yukseklik_px == pytest.approx(
        _BOYUT_M[0] / _BOYUT_M[1]
    )


def test_paylar_disina_tasmiyor() -> None:
    kurulum = _kurulum(genislik=400.0, yukseklik=300.0, pay=24.0)
    assert kurulum.sol_px >= 24.0 - 1e-9
    assert kurulum.ust_px >= 24.0 - 1e-9
    assert kurulum.sol_px + kurulum.genislik_px <= 400.0 - 24.0 + 1e-9
    assert kurulum.ust_px + kurulum.yukseklik_px <= 300.0 - 24.0 + 1e-9


def test_plaka_ORTALANIYOR() -> None:
    kurulum = _kurulum()
    assert kurulum.sol_px == pytest.approx(400.0 - kurulum.sol_px - kurulum.genislik_px)
    assert kurulum.ust_px == pytest.approx(300.0 - kurulum.ust_px - kurulum.yukseklik_px)


def test_merkez_plakanin_ortasina_dusuyor() -> None:
    kurulum = _kurulum()
    assert yerlesim.noktayi_ekrana(kurulum, 0.0, 0.0) == pytest.approx((200.0, 150.0))


def test_arti_y_EKRANDA_YUKARI_gidiyor() -> None:
    """Görüntü koordinatı aşağı büyür. Çevrilmeseydi çizim gerçek örüntünün
    AYNA görüntüsü olur, operatör "delikler ters" der ve sebebi ölçümde
    sanırdı."""
    kurulum = _kurulum()
    _, merkez_y = yerlesim.noktayi_ekrana(kurulum, 0.0, 0.0)
    _, yukari_y = yerlesim.noktayi_ekrana(kurulum, 0.0, 0.030)
    assert yukari_y < merkez_y


def test_arti_x_EKRANDA_SAGA_gidiyor() -> None:
    kurulum = _kurulum()
    merkez_x, _ = yerlesim.noktayi_ekrana(kurulum, 0.0, 0.0)
    saga_x, _ = yerlesim.noktayi_ekrana(kurulum, 0.040, 0.0)
    assert saga_x > merkez_x


def test_ekran_ve_parca_donusumu_BIRBIRININ_TERSI() -> None:
    """Çizim ile tıklama isabet testi aynı ölçeği kullanıyor; ayrışırlarsa
    ekranda "delik orada değil" diye görünür ve sebebi belli olmaz."""
    kurulum = _kurulum()
    for nokta_m in ((0.0, 0.0), (0.035, -0.020), (-0.050, 0.030)):
        geri = yerlesim.noktayi_parcaya(
            kurulum, *yerlesim.noktayi_ekrana(kurulum, *nokta_m)
        )
        assert geri == pytest.approx(nokta_m)


def test_gecersiz_boyut_yerlesim_URETMIYOR() -> None:
    """Beyan henüz girilmemiş ya da geçersiz: çizecek bir şey yok."""
    assert yerlesim.yerlesim_kur(400.0, 300.0, (0.0, 0.080), 24.0) is None
    assert yerlesim.yerlesim_kur(400.0, 300.0, (0.120, -0.5), 24.0) is None


def test_paydan_kucuk_widget_cokmuyor() -> None:
    """Pencere küçültülürken bir an için paydan dar kalabiliyor."""
    assert yerlesim.yerlesim_kur(20.0, 300.0, _BOYUT_M, 24.0) is None
    assert yerlesim.yerlesim_kur(400.0, 10.0, _BOYUT_M, 24.0) is None


# --- tıklama isabet testi ------------------------------------------------

_DELIKLER = (
    _Delik("delik_0", (-0.035, -0.020)),
    _Delik("delik_1", (0.000, -0.020)),
    _Delik("delik_2", (0.035, 0.020)),
)


def test_delik_uzerindeki_tiklama_onu_seciyor() -> None:
    kurulum = _kurulum()
    for delik in _DELIKLER:
        x_px, y_px = yerlesim.noktayi_ekrana(kurulum, *delik.merkez_xy_parcada_m)
        assert yerlesim.en_yakin_delik(kurulum, _DELIKLER, x_px, y_px, 20.0) == delik.ad


def test_YARICAP_DISINDAKI_tiklama_hicbirini_secmiyor() -> None:
    """Sınırsız olsaydı plakanın boş bir köşesine tıklamak metrelerce
    uzaktaki bir deliği seçerdi ve operatör hangi deliğin tipini
    değiştirdiğini göremezdi."""
    kurulum = _kurulum()
    kose_x, kose_y = yerlesim.noktayi_ekrana(kurulum, 0.055, 0.035)
    assert yerlesim.en_yakin_delik(kurulum, _DELIKLER, kose_x, kose_y, 5.0) is None


def test_iki_delik_arasindaki_tiklama_YAKINI_seciyor() -> None:
    kurulum = _kurulum()
    # delik_0 ile delik_1'in arası; delik_1'e biraz daha yakın bir nokta.
    x_px, y_px = yerlesim.noktayi_ekrana(kurulum, -0.010, -0.020)
    assert yerlesim.en_yakin_delik(kurulum, _DELIKLER, x_px, y_px, 200.0) == "delik_1"


def test_deliksiz_cizimde_tiklama_cokmuyor() -> None:
    assert yerlesim.en_yakin_delik(_kurulum(), (), 100.0, 100.0, 20.0) is None
