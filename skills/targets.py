"""Oturtulmuş modelden sıralı hedef listesi — "kol nereye gidecek" kararı.

Katman ayrımı burada netleşir (PROJE.md §4):

    vision/matcher → "bu leke pim_0_0, parça şurada duruyor"
    skills/targets   → "pim_0_0'a GİDİLMEZ; sıra vida_1_0, screw_1_1, ..."

Dedektör bu kararı veremez ve vermemelidir: pim deliği ile vida deliği optik
olarak aynıdır, aradaki fark ürün bilgisidir. Görüntü koduna ürün bilgisi
gömmek §4'ün yasakladığı kalıptır — ikinci müşteride dedektörü forklamak
zorunda kalırsınız.

Yetenek katmanının parçasıdır: `tara()` bu modülü kullanarak ham
tespitlerden sıralı hedef listesi üretir. Uygulama kodu yalnız listeyi görür.
"""

from __future__ import annotations

import logging
from dataclasses import dataclass
from typing import Any

from common import log, settings
from common.part_model import HoleModel, PartModel
from driver.base import Pose
from kinematics import frames
from vision.detector import STATE_EMPTY
from vision.matcher import Fit

_logger = logging.getLogger(__name__)

# Bir deliğin neden atlandığı. Operatör ekranında sebebiyle gösterilir
# (PROJE.md §2, adım 7: "atlanan ve sebebi").
REASON_KIND_NOT_TARGET = "kind_not_target"
REASON_FILLED = "filled"
REASON_FAULTY = "faulty"
REASON_LOW_CONFIDENCE = "low_confidence"
REASON_NOT_FOUND = "not_found"


@dataclass(frozen=True)
class Target:
    """Kolun gideceği tek bir nokta."""

    model_name: str
    pose_in_world: Pose
    confidence: float


@dataclass(frozen=True)
class Skipped:
    """Hedef olabilecekken atlanan delik ve sebebi."""

    model_name: str
    reason: str


@dataclass(frozen=True)
class TargetList:
    targets: tuple[Target, ...]
    skipped_items: tuple[Skipped, ...]
    valid: bool
    reason: str


def select(pose_fit: Fit, model: PartModel, vision_cfg: dict[str, Any]) -> TargetList:
    """Oturtmadan sıralı hedef listesi üretir.

    Bir delik hedeftir ancak ve ancak:
      1. modelde tipi hedef ise (vida; pim ve geçiş değil),
      2. görüntüde bulunmuşsa,
      3. durumu boş ise (dolu delik hedef tipinde olsa da atlanır),
      4. tespitin güveni eşiği geçiyorsa.

    Oturtma geçersiz ya da belirsizse hedef üretilmez. Belirsiz oturtmada
    kimlikler karışmış olabilir; "muhtemelen doğrudur" diye kol göndermek,
    yanlış deliğe vida sıkmaktır.
    """
    if not pose_fit.valid or pose_fit.part_pose_in_world is None:
        return TargetList((), (), False, pose_fit.reason)
    if pose_fit.ambiguous:
        log.warning(_logger, "hedef_uretilmedi", reason="ambiguous_fit")
        return TargetList((), (), False, "ambiguous_fit")

    min_confidence = float(settings.get(vision_cfg, "detector.hole.min_confidence"))
    top_surface_z_in_part = model.body_size_m[2] / 2.0

    targets: list[Target] = []
    skipped_items: list[Skipped] = []

    for matched in pose_fit.matches:
        hole = matched.model
        if not hole.target:
            skipped_items.append(Skipped(hole.name, REASON_KIND_NOT_TARGET))
            continue

        state = matched.detection.state()
        if state != STATE_EMPTY:
            skipped_items.append(
                Skipped(hole.name, REASON_FILLED if state == "filled" else REASON_FAULTY)
            )
            continue

        if matched.detection.confidence < min_confidence:
            skipped_items.append(Skipped(hole.name, REASON_LOW_CONFIDENCE))
            continue

        targets.append(
            Target(
                model_name=hole.name,
                # Konum HAM TESPİTTEN DEĞİL, oturtmadan türetilir. Ölçüldü:
                # ham tespit 0.078 mm ort / 0.297 mm en kötü, oturtulmuş
                # 0.033 / 0.101 mm. Kazanç sqrt(n)'den geliyor — tek deliğin
                # gürültüsü yerine bütün deliklerin ortalaması kullanılıyor.
                pose_in_world=hole_pose(
                    pose_fit.part_pose_in_world, hole, top_surface_z_in_part
                ),
                confidence=matched.detection.confidence,
            )
        )

    # Modelde olup görüntüde bulunamayan hedef tipi delikler: delik
    # açılmamış, tıkanmış ya da kapanmış olabilir. Modelsiz bir hatta bu
    # bilgi HİÇ elde edilemez — eksik delik sessizce atlanırdı.
    not_found = set(pose_fit.missing_model_holes)
    for hole in model.holes:
        if hole.name in not_found and hole.target:
            skipped_items.append(Skipped(hole.name, REASON_NOT_FOUND))

    sort_field = str(settings.get(vision_cfg, "targets.sort_by"))
    targets.sort(key=lambda target: _order_key(target, sort_field))

    log.event(
        _logger,
        "hedefler_secildi",
        target=len(targets),
        skipped=len(skipped_items),
        reasons=sorted({skipped.reason for skipped in skipped_items}),
    )
    return TargetList(tuple(targets), tuple(skipped_items), True, "ok")


def hole_pose(part_pose_in_world: Pose, hole: HoleModel, top_surface_z_in_part: float) -> Pose:
    """Model deliğini parça pozuyla dünyaya taşır — delik ağzının merkezi."""
    hole_pose_in_part = Pose(
        position_m=(
            hole.center_xy_in_part_m[0],
            hole.center_xy_in_part_m[1],
            top_surface_z_in_part,
        ),
        orientation_quat=(0.0, 0.0, 0.0, 1.0),
    )
    return frames.collides(part_pose_in_world, hole_pose_in_part)


def _order_key(target: Target, area: str):
    if area == "model_name":
        return target.model_name
    if area == "position":
        return (target.pose_in_world.position_m[0], target.pose_in_world.position_m[1])
    raise ValueError(f"bilinmeyen siralama alani: {area}")
