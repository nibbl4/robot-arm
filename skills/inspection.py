"""Inspection: takes one camera frame and produces the quality verdict of the part.

The arm is not moved on this path. If the camera is on the arm tip, the arm is
taken to the scan pose once at the start of the session (by the caller) and
stays there during inspection; parts come in front of the camera. With a fixed
camera in a real cell this path stays as it is, so no separate camera code is
written for an "inspection mode".

`InspectionPacket` is picklable and has to stay so: the screen process receives
it from the child process over a queue (reason in ui/measurement_process.py).
The fields are only ndarray, str, float, int and tuples of these.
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
    """Finding for one hole to show on screen, plain types only."""

    name: str
    kind: str
    finding: str
    error_mm: Optional[float]
    diameter_mm: Optional[float]
    description_text: str


@dataclass(frozen=True)
class InspectionPacket:
    """Inspection result of one part.

    annotated_frame_bgr: frame with the holes marked in colour, (H, W, 3) uint8 BGR.
    verdict: one of the quality.VERDICT_* values.
    reason: why, if the verdict is RECHECK (quality.REASON_*), otherwise "ok".
    saturation_ratio: how much of the plate is clipped to white (0..1).
    duration_s: total time to grab the frame and decide, in seconds. Lower is better.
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
    """What is needed to mark one hole on the frame (world frame).

    It does not draw: `skills/` does not see cv2 (tests/test_architecture.py). The
    caller draws (ui/inspection_process.py).
    """

    position_in_world: tuple[float, float, float]
    label: str
    finding: str


@dataclass(frozen=True)
class InspectionResult:
    """Output of `inspect()`: the packet plus the raw inputs needed for drawing."""

    packet: InspectionPacket
    frame_color: Any
    intrinsics_of: Any
    camera_pose_in_world: Any
    marks: tuple[MarkData, ...]


class Inspector:
    """Inspects parts with the camera of a cell. Its only state is detector and model."""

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
            annotated_frame_bgr=None,  # the caller draws and fills it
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
        """One mark per model hole. A hole without a finding is not drawn."""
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
        """World height of the hole mouth: that of any matched detection."""
        if pose_fit.matches:
            return float(pose_fit.matches[0].detection.pose_in_world.position_m[2])
        return float(pose_fit.part_pose_in_world.position_m[2])
