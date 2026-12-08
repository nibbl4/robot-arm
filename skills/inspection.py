"""Denetim: kameradan bir kare alıp parçanın kalite hükmünü üretir.

Kol bu yolda HAREKET ETTİRİLMEZ. Kamera kolun ucundaysa kol oturumun başında
bir kez tarama pozuna götürülür (çağıran yapar) ve denetim boyunca orada
durur; parçalar kameranın önüne gelir. Gerçek hücrede kamera sabitse bu yol
aynen kalır. Böylece "denetim modu" için ayrı bir kamera kodu yazılmıyor.

`DenetimPaketi` TURŞULANABİLİRDİR ve öyle kalmak zorundadır: ekran süreci bunu
çocuk süreçten kuyrukla alır (ui/measurement_process.py'deki gerekçe). Alanlar
yalnız ndarray, str, float, int ve bunların demetleridir.
"""

from __future__ import annotations

import logging
import time
from dataclasses import dataclass
from typing import Any, Mapping, Optional

from common import log
from common.part_model import PartModel
from skills import quality
from skills.targets import hole_pose
from vision import matcher
from vision.detector import KIND_HOLE, Detector

_logger = logging.getLogger(__name__)

@dataclass(frozen=True)
class FindingRow:
    """Bir deliğin ekranda gösterilecek bulgusu — yalnız sade türler."""

    name: str
    kind: str
    finding: str
    error_mm: Optional[float]
    diameter_mm: Optional[float]
    description_text: str


@dataclass(frozen=True)
class InspectionPacket:
    """Bir parçanın denetim sonucu.

    kare_cizilmis_bgr: delikleri renkli işaretlenmiş kare (H, W, 3) uint8 BGR.
    hukum: kalite.HUKUM_* değerlerinden biri.
    sebep: hüküm TEKRAR_BAK ise nedeni (kalite.SEBEP_*), yoksa "tamam".
    doygunluk_orani: plakanın ne kadarı beyaza dayanmış (0..1).
    sure_s: kareyi alıp hükmü vermenin toplam süresi, saniye. Küçük iyi.
    """

    annotated_frame_bgr: Any
    verdict: str
    reason: str
    summary: str
    findings: tuple[FindingRow, ...]
    saturation_ratio: float
    duration_s: float


@dataclass(frozen=True)
class MarkData:
    """Bir deliğin kare üzerine işaretlenmesi için gereken bilgi (dünya çerçevesinde).

    Çizimi YAPMAZ: `skills/` cv2 görmez (tests/test_architecture.py). Çizimi
    çağıran yapar (ui/inspection_process.py).
    """

    position_in_world: tuple[float, float, float]
    label: str
    finding: str


@dataclass(frozen=True)
class InspectionResult:
    """`denetle()`nin çıktısı: paket + çizime yetecek ham girdiler."""

    packet: InspectionPacket
    frame_color: Any
    intrinsics_of: Any
    camera_pose_in_world: Any
    marks: tuple[MarkData, ...]


class Inspector:
    """Bir hücrenin kamerasıyla parça denetler. Durumu yalnız dedektör ve modeldir."""

    def __init__(
        self,
        camera,
        detector: Detector,
        model: PartModel,
        vision_cfg: Mapping[str, Any],
        cell_cfg: Mapping[str, Any],
    ) -> None:
        self._camera = camera
        self._detector = detector
        self._model = model
        self._vision_cfg = dict(vision_cfg)
        self._cell_cfg = dict(cell_cfg)

    def inspect(self) -> InspectionResult:
        start = time.monotonic()
        frame = self._camera.capture_frame()
        intrinsics = self._camera.intrinsics_of()
        camera_pose = self._camera.get_pose_in_world()

        detections, diagnostics = self._detector.find_with_diagnostics(
            frame, intrinsics, camera_pose
        )
        holes = [t for t in detections if t.kind == KIND_HOLE]
        pose_fit = matcher.fit_pose(holes, self._model, self._vision_cfg)
        verdict = quality.evaluate(
            pose_fit, self._model, self._vision_cfg,
            saturation_ratio=diagnostics.saturation_ratio,
        )

        marks = self._marks(pose_fit, verdict)

        duration_s = time.monotonic() - start
        packet = InspectionPacket(
            annotated_frame_bgr=None,  # çağıran çizip doldurur
            verdict=verdict.verdict,
            reason=verdict.reason,
            summary=verdict.summary(),
            findings=tuple(
                FindingRow(b.name, b.kind, b.finding, b.error_mm, b.diameter_mm, b.description_text)
                for b in verdict.findings
            ),
            saturation_ratio=float(diagnostics.saturation_ratio),
            duration_s=round(duration_s, 3),
        )
        log.event(
            _logger, "inspection_done", verdict=packet.verdict, reason=packet.reason,
            defect=len(verdict.defects()), duration_s=packet.duration_s,
        )
        return InspectionResult(packet, frame.color, intrinsics, camera_pose, tuple(marks))

    def _marks(self, pose_fit, verdict) -> list[MarkData]:
        """Her model deliği için bir işaret. Bulgusu olmayan delik çizilmez."""
        if pose_fit.part_pose_in_world is None:
            return []
        z = self._top_surface_z(pose_fit)
        marks: list[MarkData] = []
        for finding in verdict.findings:
            hole = self._model.hole(finding.name)
            position = hole_pose(pose_fit.part_pose_in_world, hole, 0.0).position_m
            label = finding.name if finding.finding == quality.FINDING_OK else (
                f"{finding.name} {finding.finding}"
            )
            marks.append(MarkData((position[0], position[1], z), label, finding.finding))
        return marks

    @staticmethod
    def _top_surface_z(pose_fit) -> float:
        """Delik ağzının dünya yüksekliği: eşleşen herhangi bir tespitinki."""
        if pose_fit.matches:
            return float(pose_fit.matches[0].detection.pose_in_world.position_m[2])
        return float(pose_fit.part_pose_in_world.position_m[2])
