"""Diagnostic numbers the detector produces while looking at a frame.

Detection and diagnostics are different things and are deliberately separate:

  - `Detection` is an object found in the frame. The upper layer works with it.
  - `Diagnostics` describes the frame itself. It enters no decision; it answers
    the operator's question "what did the system look at to say this".

The practical consequence: when no plate is found there is no `Detection` to
hang anything on, and that is exactly when the operator needs the numbers most.
Diagnostics are produced in that case too.

This module measures, it does not act (phase 18 PR 4 decision). No number here
is fed back into a threshold, a filter or a classification. Having the
saturation ratio change the detector's behaviour is a separate job (PR 3: ratio
compression under lighting), and that job has to choose a threshold; diagnostics
come first so that it can be chosen from measurement instead of made up.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Protocol, Sequence, Tuple, runtime_checkable

from driver.base import Pose
from driver.camera import Frame, Intrinsics
from vision.detector import Detection


@dataclass(frozen=True)
class HoleFiltering:
    """How many hole candidates in a frame were dropped at which gate.

    Phase 18 PR 6a. The detector can drop a hole candidate at four places, and three
    of them left no trace; the fourth (clipping) was counted but logged at DEBUG, so
    it was never printed at the INFO setting. In a real cell the answer to "why was
    the hole not found" got lost right there.

    The numbers are diagnostics, not decisions: none is fed back into a threshold
    (rule in the module header). Knowing which gate counted tells whether to fix the
    threshold or the scene:

    contour: raw contour count from the blob mask, before filtering.
    out_of_area: outside the lower or upper bound of the expected hole area. If
        dominant, the declared diameter does not match the hole in the scene.
    clipped: blobs touching the edge of the search region, seen incompletely. If
        dominant, the plate does not fit in the frame.
    no_center: degenerate contours whose centroid cannot be computed.
    projection_error: the ray did not intersect the hole plane. If dominant, suspect
        the camera pose or calibration, not the scene.
    accepted: holes that left as a Detection.
    """

    contour: int
    out_of_area: int
    clipped: int
    no_center: int
    projection_error: int
    accepted: int


@dataclass(frozen=True)
class Diagnostics:
    """Diagnostic numbers of a single frame. All in world or physical units.

    surface_brightness: reference brightness of the plate surface in 0..255, a
        single 75th percentile of the whole mask. It is not recomputed
        independently; it is the number `_surface_brightness` returns.

        Until 2026-10-20 this line said "the 75th percentile the detector actually
        uses", and since PR 2 half of that was wrong. Thresholding and empty/filled
        classification moved to the spatial (H,W) field produced by
        `_surface_brightness_region` (array broadcasting in `_find_holes`, sampling
        at the contour centre); the two jobs left to the scalar are the "plate not
        visible at all" gate and filling the empty blocks of the field.

        A second difference is the mask: the scalar is measured from the dilated
        search mask, the field and `saturation_ratio` from the undilated plate mask.

        The reported number was not changed, because changing it moves §3 and which
        statistic serves the operator correctly has not been measured; that is the
        question of PR 3. What was fixed here is the statement, not the number.

    saturation_ratio: how much of the plate mask, in 0..1, reaches the saturation
        threshold. If no plate was found it is measured on the whole frame and
        `plate_found` says so; silently returning zero would be a lie.

    scale_m: how many metres one pixel is on the plate surface. Converted to
        millimetres on screen (unit rule of ui/form.py).

    plate_candidate_count: number of contours passing the plate area filter, not the
        hole count. Holes are already returned as `Detection` and counted there;
        this field is the second piece of evidence next to "why was the plate not
        found" (0 means no contour matched the size).

    hole_filtering: at which gate hole candidates were dropped (HoleFiltering). If
        no plate was found, holes are not searched for and it stays None.

    largest_candidate_edges_m: when no plate is found, the world size edges of the
        largest contour caught by the area filter. This is the only diagnosis of a
        declaration error: if the operator types 12 instead of 0.12, the detector
        says "no plate" and cannot say why (ui/form.py). None if a plate was found.
    """

    surface_brightness: float
    saturation_ratio: float
    scale_m: float
    plate_found: bool
    plate_candidate_count: int
    largest_candidate_edges_m: Optional[Tuple[float, float]] = None
    # If holes were never searched for (no plate found) this stays None: "never
    # searched" and "searched, all dropped" are different things, and showing zero
    # would claim the second.
    hole_filtering: Optional[HoleFiltering] = None


@runtime_checkable
class DiagnosticsProvider(Protocol):
    """Detector that can produce diagnostics, an optional ability.

    It was not added to the `Detector` interface and should not be: "surface
    brightness" or "saturation ratio" are concepts specific to classical
    thresholding. A learned detector has no counterpart, and a required method would
    force it to make these numbers up. The caller asks with
    `isinstance(detector, DiagnosticsProvider)` and otherwise works without.
    """

    def find_with_diagnostics(
        self,
        frame: Frame,
        intrinsics_of: Intrinsics,
        camera_pose_in_world: Pose,
    ) -> Tuple[Sequence[Detection], Diagnostics]:
        """Returns the detections and the diagnostics of that frame together."""
        ...
