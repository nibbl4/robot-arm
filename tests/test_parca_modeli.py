"""Parça tarifi okuma testleri.

Tarif dosyası "ustabaşının 10 dakikada yeni parça tanıtması" hedefinin
(PROJE.md §2, adım 8) taşıyıcısıdır. Elle yazılan bir dosyadaki hatanın
sessiz kalması, saatlerce yanlış yere giden bir kol demektir; bu yüzden
doğrulamanın kendisi test edilir.
"""

from __future__ import annotations

import copy

import pytest

from common import ayarlar, parca_modeli
from common.parca_modeli import ParcaModeliHatasi


@pytest.fixture
def cfg() -> dict:
    return copy.deepcopy(ayarlar.yukle("parts/plaka.yaml"))


def test_gercek_tarif_okunuyor(cfg: dict) -> None:
    model = parca_modeli.yukle(cfg)

    assert len(model.delikler) == 6
    assert {d.ad for d in model.delikler} == {
        "pim_0_0", "vida_0_1", "vida_0_2", "vida_1_0", "vida_1_1", "vida_1_2",
    }
    assert model.yaw_araligi_rad == (-0.5, 0.5)


def test_ozel_tip_uygulaniyor(cfg: dict) -> None:
    """Izgaradaki bir delik pim yapılabiliyor — parçaya hiçbir şey eklemeden."""
    model = parca_modeli.yukle(cfg)

    pim = model.delik("pim_0_0")
    assert pim.tip == "pim"
    assert not pim.hedef
    assert all(d.tip == "vida" for d in model.delikler if d.ad != "pim_0_0")


def test_hedef_delikler_pimi_disarida_birakir(cfg: dict) -> None:
    model = parca_modeli.yukle(cfg)
    assert len(model.hedef_delikler()) == 5
    assert "pim_0_0" not in {d.ad for d in model.hedef_delikler()}


def test_ek_delik_izgara_disinda_eklenebiliyor(cfg: dict) -> None:
    cfg["parca"]["delikler"]["ek_delikler"] = [
        {"ad": "gecis_a", "merkez_parcada_m": [0.10, 0.06], "tip": "gecis", "cap_m": 0.008}
    ]
    model = parca_modeli.yukle(cfg)

    ek = model.delik("gecis_a")
    assert len(model.delikler) == 7
    assert ek.satir is None and ek.sutun is None
    assert ek.cap_m == 0.008
    assert not ek.hedef


def test_izgarasiz_tarif_de_okunuyor(cfg: dict) -> None:
    """Izgara bir ÜRETİCİDİR, tek yol değil.

    Öğretme modu ileride doğrudan açık delik listesi üretecek; o gün ızgara
    bloğu olmayan bir tarif de aynı yoldan geçmelidir.
    """
    del cfg["parca"]["delikler"]["izgara"]
    cfg["parca"]["delikler"]["ek_delikler"] = [
        {"ad": "vida_a", "merkez_parcada_m": [-0.05, 0.0], "tip": "vida"},
        {"ad": "vida_b", "merkez_parcada_m": [0.05, 0.0], "tip": "vida"},
    ]

    model = parca_modeli.yukle(cfg)

    assert [d.ad for d in model.delikler] == ["vida_a", "vida_b"]


def test_tanimsiz_tip_hata_verir(cfg: dict) -> None:
    cfg["parca"]["delikler"]["ozel_tipler"] = [{"satir_sutun": [0, 0], "tip": "perde"}]

    with pytest.raises(ParcaModeliHatasi, match="tanimsiz delik tipi"):
        parca_modeli.yukle(cfg)


def test_ayni_ad_iki_kez_hata_verir(cfg: dict) -> None:
    """Ad eşleştirme kimliğidir; tekrar ederse kimlik sessizce yanlış olur."""
    cfg["parca"]["delikler"]["ek_delikler"] = [
        {"ad": "vida_1_1", "merkez_parcada_m": [0.10, 0.06], "tip": "vida"}
    ]

    with pytest.raises(ParcaModeliHatasi, match="iki kez"):
        parca_modeli.yukle(cfg)


def test_plakaya_sigmayan_delik_hata_verir(cfg: dict) -> None:
    cfg["parca"]["delikler"]["ek_delikler"] = [
        {"ad": "tasan", "merkez_parcada_m": [0.20, 0.0], "tip": "vida"}
    ]

    with pytest.raises(ParcaModeliHatasi, match="sigmiyor"):
        parca_modeli.yukle(cfg)


def test_izgara_plakaya_sigmiyorsa_hata(cfg: dict) -> None:
    cfg["parca"]["delikler"]["izgara"]["sutun_araligi_m"] = 0.20

    with pytest.raises(ParcaModeliHatasi, match="sigmiyor"):
        parca_modeli.yukle(cfg)


def test_yonelim_onceli_kaldirilabilir(cfg: dict) -> None:
    """Besleme yönü bilinmiyorsa öncel null olur; bu geçerli bir tariftir."""
    del cfg["parca"]["yonelim_onceli"]

    model = parca_modeli.yukle(cfg)

    assert model.yaw_araligi_rad is None


def test_ters_yonelim_araligi_hata_verir(cfg: dict) -> None:
    cfg["parca"]["yonelim_onceli"]["yaw_araligi_rad"] = [0.5, -0.5]

    with pytest.raises(ParcaModeliHatasi, match="ters"):
        parca_modeli.yukle(cfg)


def test_deliksiz_tarif_hata_verir(cfg: dict) -> None:
    del cfg["parca"]["delikler"]["izgara"]
    cfg["parca"]["delikler"]["ek_delikler"] = []

    with pytest.raises(ParcaModeliHatasi, match="hic delik yok"):
        parca_modeli.yukle(cfg)
