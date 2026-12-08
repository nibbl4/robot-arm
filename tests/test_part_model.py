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
    return copy.deepcopy(settings.load("parts/plate.yaml"))


def test_real_recipe_loads(cfg: dict) -> None:
    model = part_model.load(cfg)

    assert len(model.holes) == 6
    assert {d.name for d in model.holes} == {
        "pin_0_0", "screw_0_1", "screw_0_2", "screw_1_0", "screw_1_1", "screw_1_2",
    }
    assert model.yaw_range_rad == (-0.5, 0.5)


def test_special_kind_applied(cfg: dict) -> None:
    """Izgaradaki bir delik pim yapılabiliyor — parçaya hiçbir şey eklemeden."""
    model = part_model.load(cfg)

    pin = model.hole("pin_0_0")
    assert pin.kind == "pin"
    assert not pin.target
    assert all(d.kind == "screw" for d in model.holes if d.name != "pin_0_0")


def test_target_holes_exclude_pin(cfg: dict) -> None:
    model = part_model.load(cfg)
    assert len(model.target_holes()) == 5
    assert "pin_0_0" not in {d.name for d in model.target_holes()}


def test_extra_hole_can_be_added_outside_grid(cfg: dict) -> None:
    cfg["part"]["holes"]["extra_holes"] = [
        {
            "name": "through_a",
            "center_in_part_m": [0.10, 0.06],
            "kind": "through",
            "diameter_m": 0.008,
        }
    ]
    model = part_model.load(cfg)

    extra = model.hole("through_a")
    assert len(model.holes) == 7
    assert extra.row is None and extra.col is None
    assert extra.diameter_m == 0.008
    assert not extra.target


def test_recipe_without_grid_loads(cfg: dict) -> None:
    """Izgara bir ÜRETİCİDİR, tek yol değil.

    Öğretme modu ileride doğrudan açık delik listesi üretecek; o gün ızgara
    bloğu olmayan bir tarif de aynı yoldan geçmelidir.
    """
    del cfg["part"]["holes"]["grid"]
    cfg["part"]["holes"]["extra_holes"] = [
        {"name": "screw_a", "center_in_part_m": [-0.05, 0.0], "kind": "screw"},
        {"name": "screw_b", "center_in_part_m": [0.05, 0.0], "kind": "screw"},
    ]

    model = part_model.load(cfg)

    assert [d.name for d in model.holes] == ["screw_a", "screw_b"]


def test_undefined_kind_raises(cfg: dict) -> None:
    cfg["part"]["holes"]["special_kinds"] = [{"row_col": [0, 0], "kind": "curtain"}]

    with pytest.raises(PartModelError, match="unknown hole type"):
        part_model.load(cfg)


def test_duplicate_name_raises(cfg: dict) -> None:
    """Ad eşleştirme kimliğidir; tekrar ederse kimlik sessizce yanlış olur."""
    cfg["part"]["holes"]["extra_holes"] = [
        {"name": "screw_1_1", "center_in_part_m": [0.10, 0.06], "kind": "screw"}
    ]

    with pytest.raises(PartModelError, match="used twice"):
        part_model.load(cfg)


def test_hole_not_fitting_plate_raises(cfg: dict) -> None:
    cfg["part"]["holes"]["extra_holes"] = [
        {"name": "overflowing", "center_in_part_m": [0.20, 0.0], "kind": "screw"}
    ]

    with pytest.raises(PartModelError, match="does not fit"):
        part_model.load(cfg)


def test_grid_not_fitting_plate_raises(cfg: dict) -> None:
    cfg["part"]["holes"]["grid"]["col_spacing_m"] = 0.20

    with pytest.raises(PartModelError, match="does not fit"):
        part_model.load(cfg)


def test_orientation_prior_can_be_removed(cfg: dict) -> None:
    """Besleme yönü bilinmiyorsa öncel null olur; bu geçerli bir tariftir."""
    del cfg["part"]["orientation_prior"]

    model = part_model.load(cfg)

    assert model.yaw_range_rad is None


def test_reversed_orientation_range_raises(cfg: dict) -> None:
    cfg["part"]["orientation_prior"]["yaw_range_rad"] = [0.5, -0.5]

    with pytest.raises(PartModelError, match="reversed"):
        part_model.load(cfg)


def test_recipe_without_holes_raises(cfg: dict) -> None:
    del cfg["part"]["holes"]["grid"]
    cfg["part"]["holes"]["extra_holes"] = []

    with pytest.raises(PartModelError, match="has no holes"):
        part_model.load(cfg)
