"""Parça tarifi okuma testleri.

Tarif dosyası "ustabaşının 10 dakikada yeni parça tanıtması" hedefinin
(PROJE.md §2, adım 8) taşıyıcısıdır. Elle yazılan bir dosyadaki hatanın
sessiz kalması, saatlerce yanlış yere giden bir kol demektir; bu yüzden
doğrulamanın kendisi test edilir.
"""

from __future__ import annotations

import copy

import pytest

from common import part_model, settings
from common.part_model import PartModelError


@pytest.fixture
def cfg() -> dict:
    return copy.deepcopy(settings.load("parts/plaka.yaml"))


def test_real_recipe_loads(cfg: dict) -> None:
    model = part_model.load(cfg)

    assert len(model.holes) == 6
    assert {d.name for d in model.holes} == {
        "pim_0_0", "vida_0_1", "vida_0_2", "vida_1_0", "vida_1_1", "vida_1_2",
    }
    assert model.yaw_range_rad == (-0.5, 0.5)


def test_special_kind_applied(cfg: dict) -> None:
    """Izgaradaki bir delik pim yapılabiliyor — parçaya hiçbir şey eklemeden."""
    model = part_model.load(cfg)

    pin = model.hole("pim_0_0")
    assert pin.kind == "pim"
    assert not pin.target
    assert all(d.kind == "vida" for d in model.holes if d.name != "pim_0_0")


def test_target_holes_exclude_pin(cfg: dict) -> None:
    model = part_model.load(cfg)
    assert len(model.target_holes()) == 5
    assert "pim_0_0" not in {d.name for d in model.target_holes()}


def test_extra_hole_can_be_added_outside_grid(cfg: dict) -> None:
    cfg["parca"]["delikler"]["ek_delikler"] = [
        {"ad": "gecis_a", "merkez_parcada_m": [0.10, 0.06], "tip": "gecis", "cap_m": 0.008}
    ]
    model = part_model.load(cfg)

    extra = model.hole("gecis_a")
    assert len(model.holes) == 7
    assert extra.row is None and extra.col is None
    assert extra.diameter_m == 0.008
    assert not extra.target


def test_recipe_without_grid_loads(cfg: dict) -> None:
    """Izgara bir ÜRETİCİDİR, tek yol değil.

    Öğretme modu ileride doğrudan açık delik listesi üretecek; o gün ızgara
    bloğu olmayan bir tarif de aynı yoldan geçmelidir.
    """
    del cfg["parca"]["delikler"]["izgara"]
    cfg["parca"]["delikler"]["ek_delikler"] = [
        {"ad": "vida_a", "merkez_parcada_m": [-0.05, 0.0], "tip": "vida"},
        {"ad": "vida_b", "merkez_parcada_m": [0.05, 0.0], "tip": "vida"},
    ]

    model = part_model.load(cfg)

    assert [d.name for d in model.holes] == ["vida_a", "vida_b"]


def test_undefined_kind_raises(cfg: dict) -> None:
    cfg["parca"]["delikler"]["ozel_tipler"] = [{"satir_sutun": [0, 0], "tip": "perde"}]

    with pytest.raises(PartModelError, match="tanimsiz delik tipi"):
        part_model.load(cfg)


def test_duplicate_name_raises(cfg: dict) -> None:
    """Ad eşleştirme kimliğidir; tekrar ederse kimlik sessizce yanlış olur."""
    cfg["parca"]["delikler"]["ek_delikler"] = [
        {"ad": "vida_1_1", "merkez_parcada_m": [0.10, 0.06], "tip": "vida"}
    ]

    with pytest.raises(PartModelError, match="iki kez"):
        part_model.load(cfg)


def test_hole_not_fitting_plate_raises(cfg: dict) -> None:
    cfg["parca"]["delikler"]["ek_delikler"] = [
        {"ad": "tasan", "merkez_parcada_m": [0.20, 0.0], "tip": "vida"}
    ]

    with pytest.raises(PartModelError, match="sigmiyor"):
        part_model.load(cfg)


def test_grid_not_fitting_plate_raises(cfg: dict) -> None:
    cfg["parca"]["delikler"]["izgara"]["sutun_araligi_m"] = 0.20

    with pytest.raises(PartModelError, match="sigmiyor"):
        part_model.load(cfg)


def test_orientation_prior_can_be_removed(cfg: dict) -> None:
    """Besleme yönü bilinmiyorsa öncel null olur; bu geçerli bir tariftir."""
    del cfg["parca"]["yonelim_onceli"]

    model = part_model.load(cfg)

    assert model.yaw_range_rad is None


def test_reversed_orientation_range_raises(cfg: dict) -> None:
    cfg["parca"]["yonelim_onceli"]["yaw_araligi_rad"] = [0.5, -0.5]

    with pytest.raises(PartModelError, match="ters"):
        part_model.load(cfg)


def test_recipe_without_holes_raises(cfg: dict) -> None:
    del cfg["parca"]["delikler"]["izgara"]
    cfg["parca"]["delikler"]["ek_delikler"] = []

    with pytest.raises(PartModelError, match="hic delik yok"):
        part_model.load(cfg)
