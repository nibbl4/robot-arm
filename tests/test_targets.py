"""Hedef seçimi testleri — "kol nereye gider" kararının sınavı.

Buradaki her test bir üretim hatası senaryosudur: pim deliğine vida sıkmak,
dolu deliğe ikinci vida sıkmak, kimliği karışmış bir plakada körlemesine
devam etmek. Hepsi sessizce olur ve hiçbiri simülasyonda gözle görülmez.
"""

from __future__ import annotations

import pytest

from common import settings
from common.part_model import HoleModel, PartModel
from driver.base import Pose
from skills import targets
from vision.detector import KIND_HOLE, Detection
from vision.matcher import Fit, MatchedHole

TOP_SURFACE_Z_M = 0.306
THICKNESS_M = 0.006


@pytest.fixture(scope="module")
def vision_cfg() -> dict:
    return settings.load("vision.yaml")


def _hole(name: str, kind: str, target: bool, x: float) -> HoleModel:
    return HoleModel(
        name=name, row=0, col=0, center_xy_in_part_m=(x, 0.0),
        diameter_m=0.012, kind=kind, target=target,
    )


def _model(holes) -> PartModel:
    return PartModel(
        name="synthetic", holes=tuple(holes),
        body_size_m=(0.24, 0.16, THICKNESS_M), yaw_range_rad=(-0.5, 0.5),
    )


def _fit(model, states, confidences=None, missing=(), valid=True, ambiguous=False) -> Fit:
    matches = []
    for order, hole in enumerate(model.holes):
        if hole.name in missing:
            continue
        matches.append(
            MatchedHole(
                model=hole,
                detection=Detection(
                    kind=KIND_HOLE,
                    pose_in_world=Pose(
                        position_m=(0.55 + hole.center_xy_in_part_m[0], 0.0, TOP_SURFACE_Z_M),
                        orientation_quat=(0.0, 0.0, 0.0, 1.0),
                    ),
                    confidence=(confidences or {}).get(hole.name, 0.9),
                    attributes={"status": states.get(hole.name, "empty")},
                ),
                residual_m=0.0001,
            )
        )
    return Fit(
        part_pose_in_world=Pose(
            position_m=(0.55, 0.0, 0.303), orientation_quat=(0.0, 0.0, 0.0, 1.0)
        ),
        matches=tuple(matches),
        missing_model_holes=tuple(missing),
        unmatched_detections=(),
        residual_rms_m=0.0001,
        ambiguous=ambiguous,
        valid=valid,
        reason="ok" if valid else "residual_too_large",
    )


def test_pin_hole_is_not_a_target(vision_cfg: dict) -> None:
    """Projenin bu adımdaki asıl kazancı: her delik vida deliği değil.

    Pim deliği boş görünür, doğru sınıflanır, ama kol oraya GİTMEZ. Bu ayrımı
    dedektör yapamaz — pim ile vida deliği optik olarak aynıdır.
    """
    model = _model([
        _hole("screw_a", "screw", True, -0.07),
        _hole("pin_a", "pin", False, 0.0),
        _hole("through_a", "through", False, 0.07),
    ])

    items_list = targets.select(_fit(model, {}), model, vision_cfg)

    assert [h.model_name for h in items_list.targets] == ["screw_a"]
    skipped = {a.model_name: a.reason for a in items_list.skipped_items}
    assert skipped["pin_a"] == targets.REASON_KIND_NOT_TARGET
    assert skipped["through_a"] == targets.REASON_KIND_NOT_TARGET


def test_filled_hole_skipped_with_reason(vision_cfg: dict) -> None:
    model = _model([_hole("screw_a", "screw", True, -0.07), _hole("screw_b", "screw", True, 0.07)])

    items_list = targets.select(_fit(model, {"screw_b": "filled"}), model, vision_cfg)

    assert [h.model_name for h in items_list.targets] == ["screw_a"]
    assert items_list.skipped_items == (targets.Skipped("screw_b", targets.REASON_FILLED),)


def test_faulty_hole_skipped(vision_cfg: dict) -> None:
    model = _model([_hole("screw_a", "screw", True, 0.0)])
    items_list = targets.select(_fit(model, {"screw_a": "faulty"}), model, vision_cfg)

    assert not items_list.targets
    assert items_list.skipped_items[0].reason == targets.REASON_FAULTY


def test_low_confidence_detection_skipped(vision_cfg: dict) -> None:
    """Eşiğin altındaki tespit bildirilir ama hedef listesine girmez."""
    model = _model([_hole("screw_a", "screw", True, 0.0)])
    items_list = targets.select(_fit(model, {}, confidences={"screw_a": 0.1}), model, vision_cfg)

    assert not items_list.targets
    assert items_list.skipped_items[0].reason == targets.REASON_LOW_CONFIDENCE


def test_missing_target_hole_reported(vision_cfg: dict) -> None:
    """Delik açılmamış ya da tıkanmış — modelsiz bir hatta hiç fark edilmez."""
    model = _model([_hole("screw_a", "screw", True, -0.07), _hole("screw_b", "screw", True, 0.07)])

    items_list = targets.select(_fit(model, {}, missing=("screw_b",)), model, vision_cfg)

    assert [h.model_name for h in items_list.targets] == ["screw_a"]
    assert items_list.skipped_items == (targets.Skipped("screw_b", targets.REASON_NOT_FOUND),)


def test_missing_pin_hole_not_counted_as_skipped(vision_cfg: dict) -> None:
    """Zaten gidilmeyecek bir delik bulunamadıysa bu bir eksiklik değildir."""
    model = _model([_hole("screw_a", "screw", True, -0.07), _hole("pin_a", "pin", False, 0.07)])

    items_list = targets.select(_fit(model, {}, missing=("pin_a",)), model, vision_cfg)

    assert [h.model_name for h in items_list.targets] == ["screw_a"]
    assert not items_list.skipped_items


def test_ambiguous_fit_produces_no_targets(vision_cfg: dict) -> None:
    """Kimlikler karışmış olabilir; "muhtemelen doğrudur" diye kol gönderilmez."""
    model = _model([_hole("screw_a", "screw", True, 0.0)])
    items_list = targets.select(_fit(model, {}, ambiguous=True), model, vision_cfg)

    assert not items_list.valid
    assert not items_list.targets
    assert items_list.reason == "ambiguous_fit"


def test_invalid_fit_produces_no_targets(vision_cfg: dict) -> None:
    """Yanlış parça geldiyse hat durur, kol hareket etmez."""
    model = _model([_hole("screw_a", "screw", True, 0.0)])
    items_list = targets.select(_fit(model, {}, valid=False), model, vision_cfg)

    assert not items_list.valid
    assert not items_list.targets


def test_target_position_derived_from_fit(vision_cfg: dict) -> None:
    """Ham tespit değil, oturtulmuş model kullanılır.

    Ölçüldü: ham tespit 0.078 mm ort / 0.297 mm en kötü, oturtulmuş
    0.033 / 0.101 mm. Kazanç sqrt(n)'den gelir.
    """
    model = _model([_hole("screw_a", "screw", True, 0.05)])
    pose_fit = _fit(model, {})
    # Ham tespiti bilerek kaydır: hedef konumu ondan etkilenmemeli.
    shifted_hole = MatchedHole(
        model=pose_fit.matches[0].model,
        detection=Detection(
            kind=KIND_HOLE,
            pose_in_world=Pose(
                position_m=(9.0, 9.0, TOP_SURFACE_Z_M), orientation_quat=(0.0, 0.0, 0.0, 1.0)
            ),
            confidence=0.9,
            attributes={"status": "empty"},
        ),
        residual_m=0.0001,
    )
    pose_fit = Fit(
        part_pose_in_world=pose_fit.part_pose_in_world, matches=(shifted_hole,),
        missing_model_holes=(), unmatched_detections=(), residual_rms_m=0.0001,
        ambiguous=False, valid=True, reason="ok",
    )

    items_list = targets.select(pose_fit, model, vision_cfg)

    target = items_list.targets[0]
    assert target.pose_in_world.position_m[0] == pytest.approx(0.60, abs=1e-9)
    assert target.pose_in_world.position_m[1] == pytest.approx(0.0, abs=1e-9)
    # Delik ağzı üst yüzeydedir: parça merkezi + yarım kalınlık.
    assert target.pose_in_world.position_m[2] == pytest.approx(0.303 + THICKNESS_M / 2.0, abs=1e-9)


def test_ordering_is_deterministic(vision_cfg: dict) -> None:
    model = _model([
        _hole("screw_c", "screw", True, 0.07),
        _hole("screw_a", "screw", True, -0.07),
        _hole("screw_b", "screw", True, 0.0),
    ])

    items_list = targets.select(_fit(model, {}), model, vision_cfg)

    assert [h.model_name for h in items_list.targets] == ["screw_a", "screw_b", "screw_c"]
