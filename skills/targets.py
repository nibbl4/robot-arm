"""Ordered target list from the fitted model: the decision "where will the arm go".

The layer split becomes clear here (PROJECT.md §4):

    vision/matcher → "this blob is pin_0_0, the part is over there"
    skills/targets → "do not go to pin_0_0; the order is screw_1_0, screw_1_1, ..."

The detector cannot and must not make this decision: a pin hole and a screw hole
are optically the same, and the difference is product knowledge. Burying product
knowledge in vision code is the pattern §4 forbids; with a second customer you
would have to fork the detector.

It is part of the skill layer: `scan_part()` uses this module to turn raw
detections into an ordered target list. Application code sees only the list.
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

# Why a hole was skipped. Shown on the operator screen with the reason
# (PROJECT.md §2, step 7: "skipped and why").
REASON_KIND_NOT_TARGET = "kind_not_target"
REASON_FILLED = "filled"
REASON_FAULTY = "faulty"
REASON_LOW_CONFIDENCE = "low_confidence"
REASON_NOT_FOUND = "not_found"


@dataclass(frozen=True)
class Target:
    """A single point the arm will go to."""

    model_name: str
    pose_in_world: Pose
    confidence: float


@dataclass(frozen=True)
class Skipped:
    """A hole that could have been a target but was skipped, and why."""

    model_name: str
    reason: str


@dataclass(frozen=True)
class TargetList:
    targets: tuple[Target, ...]
    skipped_items: tuple[Skipped, ...]
    valid: bool
    reason: str


def select(pose_fit: Fit, model: PartModel, vision_cfg: dict[str, Any]) -> TargetList:
    """Produces the ordered target list from the fit.

    A hole is a target if and only if:
      1. its kind in the model is a target (screw; not pin or through),
      2. it was found in the image,
      3. its state is empty (a filled hole is skipped even if of a target kind),
      4. the confidence of the detection passes the threshold.

    An invalid or ambiguous fit produces no targets. With an ambiguous fit the
    identities may be mixed up; sending the arm because it is "probably right" means
    driving a screw into the wrong hole.
    """
    if not pose_fit.valid or pose_fit.part_pose_in_world is None:
        return TargetList((), (), False, pose_fit.reason)
    if pose_fit.ambiguous:
        log.warning(_logger, "no_target_produced", reason="ambiguous_fit")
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
                # The position is derived from the fit, not from the raw detection.
                # Measured: raw detection 0.078 mm mean / 0.297 mm worst, fitted
                # 0.033 / 0.101 mm. The gain comes from sqrt(n): the average over all
                # holes is used instead of the noise of one.
                pose_in_world=hole_pose(
                    pose_fit.part_pose_in_world, hole, top_surface_z_in_part
                ),
                confidence=matched.detection.confidence,
            )
        )

    # Target kind holes that are in the model but not in the image: the hole may
    # not be drilled, or may be blocked or closed. On a line without a model
    # this information can never be had; a missing hole would be passed over
    # silently.
    not_found = set(pose_fit.missing_model_holes)
    for hole in model.holes:
        if hole.name in not_found and hole.target:
            skipped_items.append(Skipped(hole.name, REASON_NOT_FOUND))

    sort_field = str(settings.get(vision_cfg, "targets.sort_by"))
    targets.sort(key=lambda target: _order_key(target, sort_field))

    log.event(
        _logger,
        "targets_selected",
        target=len(targets),
        skipped=len(skipped_items),
        reasons=sorted({skipped.reason for skipped in skipped_items}),
    )
    return TargetList(tuple(targets), tuple(skipped_items), True, "ok")


def hole_pose(part_pose_in_world: Pose, hole: HoleModel, top_surface_z_in_part: float) -> Pose:
    """Takes a model hole into the world with the part pose: centre of the hole mouth."""
    hole_pose_in_part = Pose(
        position_m=(
            hole.center_xy_in_part_m[0],
            hole.center_xy_in_part_m[1],
            top_surface_z_in_part,
        ),
        orientation_quat=(0.0, 0.0, 0.0, 1.0),
    )
    return frames.compose(part_pose_in_world, hole_pose_in_part)


def _order_key(target: Target, field: str):
    if field == "model_name":
        return target.model_name
    if field == "position":
        return (target.pose_in_world.position_m[0], target.pose_in_world.position_m[1])
    raise ValueError(f"unknown sort field: {field}")
