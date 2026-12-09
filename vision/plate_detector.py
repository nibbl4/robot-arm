"""Drilled plate detector, classical OpenCV.

First implementation of the Detector interface. It finds the plate and holes in
the image, takes each into world coordinates and returns them as Detections.

Two rules shaped this file (PROJECT.md §4):

  - Nothing returned contains pixels. Pixels stay inside this module.
  - There is no information here about what the robot will do. Which hole to go
    to and in what order is not this module's subject.

The detector knowing the part is necessary and allowed: there is no detector
that does not know what it looks for. Part dimensions come from
config/parts/*.yaml.

Design note, why hole positions are not derived from the plate contour: the plate
is 6 mm thick. In a tilted view its side wall joins the silhouette and the contour
shifts ~2.5 mm outwards at the far edge. So that this bias is not carried from the
plate to the holes, the plate contour is used only as the "where to look for
holes" mask; each hole is taken to the world independently with its own ray.
"""

from __future__ import annotations

import logging
import math
from typing import Any, NamedTuple, Optional

import cv2
import numpy as np

from common import log, settings
from driver.base import Pose
from driver.camera import Frame, Intrinsics
from vision import projection
from vision.detector import (
    KIND_HOLE,
    KIND_PART,
    STATE_EMPTY,
    STATE_FAULTY,
    STATE_FILLED,
    Detection,
    Detector,
    DetectorError,
)
from vision.diagnostics import Diagnostics, HoleFiltering

_logger = logging.getLogger(__name__)

_PLANE_BOTTOM = "bottom"
_PLANE_MOUTH = "mouth"

_THRESHOLD_OTSU = "otsu"


class _PlateSearch(NamedTuple):
    """Result of the plate search: the box found and the search itself.

    rejected_box is filled when box is None: the largest contour caught by the area
    filter. The two are never filled at once.
    """

    box: Optional[np.ndarray]
    plate_candidate_count: int
    rejected_box: Optional[np.ndarray]


def _empty_filtering() -> HoleFiltering:
    """The state where the hole search never started: surface brightness not measurable."""
    return HoleFiltering(
        contour=0, out_of_area=0, clipped=0, no_center=0,
        projection_error=0, accepted=0,
    )


class _HoleSearch(NamedTuple):
    """Result of the hole search: what was found and what was dropped.

    The twin of `_PlateSearch`, existing for the same reason: if a search does not
    report itself, the answer to "why was it not found" stays inside the function.
    Until phase 18 PR 6a, three of the four filtering gates left no trace.
    """

    detections: list
    filtering: HoleFiltering


class PlateDetector(Detector):
    """Classical detector finding dark holes on a light plate."""

    def __init__(
        self,
        vision_cfg: dict[str, Any],
        part_cfg: dict[str, Any],
        cell_cfg: dict[str, Any],
    ) -> None:
        # Three settings answer three separate questions and are not mixed:
        #   vision_cfg  detection thresholds (how to look)
        #   part_cfg    physical dimensions of the part (what to look for); only
        #               part.* is read, the simulation.* section is not looked at
        #   cell_cfg    height of the work surface (where to look)
        self._cfg = vision_cfg
        self._part_cfg = part_cfg
        self._cell_cfg = cell_cfg

        self._projection_plane = str(
            settings.get(vision_cfg, "detector.hole.projection_plane")
        )
        if self._projection_plane not in (_PLANE_BOTTOM, _PLANE_MOUTH):
            raise DetectorError(
                f"unknown hole projection plane: {self._projection_plane}"
            )

        # The thresholding method has a single option but is verified from settings.
        # If it were not read, someone writing 'thresholding: adaptive' would silently
        # run with Otsu and only learn that the setting lies when results do not add up.
        self._thresholding = str(settings.get(vision_cfg, "detector.plate.thresholding"))
        if self._thresholding != _THRESHOLD_OTSU:
            raise DetectorError(
                f"unknown plate thresholding method: {self._thresholding}"
            )

    # --- interface -------------------------------------------------------

    def find(
        self,
        frame: Frame,
        intrinsics_of: Intrinsics,
        camera_pose_in_world: Pose,
    ) -> list[Detection]:
        """The Detector contract: a thin wrapper that drops the diagnostics.

        The real path is `find_with_diagnostics`. Diagnostics being an optional ability
        (vision/diagnostics.py), the interface method stays plain.
        """
        return self.find_with_diagnostics(frame, intrinsics_of, camera_pose_in_world)[0]

    def find_with_diagnostics(
        self,
        frame: Frame,
        intrinsics_of: Intrinsics,
        camera_pose_in_world: Pose,
    ) -> tuple[list[Detection], Diagnostics]:
        """Produces the detections and the diagnostic numbers of the frame together.

        Diagnostics are produced but enter no decision (phase 18 PR 4). The
        `Diagnostics` returned here only goes to the operator screen; it feeds no
        threshold, filter or classification. That the decision does not change is also
        why the §3 numbers do not move at the bit level.
        """
        if frame.color is None or frame.color.size == 0:
            raise DetectorError("empty frame")

        gray = cv2.cvtColor(frame.color, cv2.COLOR_BGR2GRAY)
        top_surface_z = self._top_surface_height_m()

        # Scale: how many metres one pixel corresponds to on the plate surface. All
        # size thresholds are derived from it; no pixels are written in settings.
        scale_m = projection.metres_per_pixel(
            intrinsics_of, camera_pose_in_world, top_surface_z
        )

        search_result = self._find_plate(gray, scale_m)
        plate_box = search_result.box
        detections: list[Detection] = []

        if plate_box is not None:
            detections.append(
                self._plate_detection(
                    plate_box, intrinsics_of, camera_pose_in_world, top_surface_z
                )
            )
        elif not bool(settings.get(self._cfg, "detector.plate.search_whole_image_if_missing")):
            # Holes will not be searched for; diagnostics are produced anyway. This is
            # exactly when the operator needs the numbers most.
            return detections, self._make_diagnostics(
                gray, None, search_result, scale_m, intrinsics_of,
                camera_pose_in_world, top_surface_z,
            )

        mask = self._hole_search_mask(gray.shape, plate_box, scale_m)
        # The brightness reference comes from a mask separate from the search
        # region: the search mask deliberately extends beyond the plate so as not
        # to clip a hole at the edge (`mask_margin_hole_diameters`), but the dark
        # table there does not describe the brightness of the surface.
        reference_mask = self._plate_mask(gray.shape, plate_box)
        # Surface brightness was moved here from `_find_holes`: the number the
        # diagnostics report has to be the one the detector actually uses.
        # Argument identity and call order were kept: the search mask, not the
        # reference mask (the reason for the two uses below is given there).
        surface_brightness = self._surface_brightness(gray, mask)
        hole_search = self._find_holes(
            gray, mask, reference_mask, surface_brightness, scale_m,
            intrinsics_of, camera_pose_in_world, top_surface_z,
        )
        detections.extend(hole_search.detections)

        # One summary line per frame (phase 18 PR 6a). A line per candidate
        # would make the log unusable: even in an undegraded scene dozens of
        # blobs are dropped per frame. Totals tell at a glance at which gate
        # the filtering concentrates.
        filtering = hole_search.filtering
        log.event(
            _logger, "hole_filtering",
            contour=filtering.contour,
            out_of_area=filtering.out_of_area,
            clipped=filtering.clipped,
            no_center=filtering.no_center,
            projection_error=filtering.projection_error,
            accepted=filtering.accepted,
        )

        return detections, self._make_diagnostics(
            gray, reference_mask, search_result, scale_m, intrinsics_of,
            camera_pose_in_world, top_surface_z, surface_brightness, filtering,
        )

    # --- plate -----------------------------------------------------------

    def _find_plate(self, gray: np.ndarray, scale_m: float) -> "_PlateSearch":
        """Searches for the corner points of the plate (4x2 pixels) and reports the search.

        The plate is lighter than the table; Otsu separates the two clusters.

        When not found it used to return only None, and the largest contour caught by the
        area filter was silently thrown away. Yet that is the only evidence of an
        operator declaration error: if the plate size is typed as 12 instead of 0.12, the
        expected area grows 10000x, the real plate is caught by the filter and the system
        can say nothing but "no plate" (ui/form.py). The candidate is no longer thrown
        away; it goes into the diagnostics.
        """
        _, binary = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        contours, _ = cv2.findContours(binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return _PlateSearch(None, 0, None)

        size_m = settings.get(self._part_cfg, "part.body.size_m")
        expected_area_px = (float(size_m[0]) / scale_m) * (float(size_m[1]) / scale_m)
        minimum_value = expected_area_px * float(
            settings.get(self._cfg, "detector.plate.min_area_ratio")
        )
        maximum_value = expected_area_px * float(
            settings.get(self._cfg, "detector.plate.max_area_ratio")
        )

        suitable = [k for k in contours if minimum_value <= cv2.contourArea(k) <= maximum_value]
        if not suitable:
            _logger.debug("plate contour not found (candidates %d)", len(contours))
            rejected = max(contours, key=cv2.contourArea)
            return _PlateSearch(
                None, 0, cv2.boxPoints(cv2.minAreaRect(rejected))
            )

        largest = max(suitable, key=cv2.contourArea)
        return _PlateSearch(
            cv2.boxPoints(cv2.minAreaRect(largest)), len(suitable), None
        )

    def _plate_detection(
        self,
        corner_pixels: np.ndarray,
        intrinsics_of: Intrinsics,
        camera_pose_in_world: Pose,
        top_surface_z: float,
    ) -> Detection:
        """Produces the plate pose in the world frame.

        The angle is computed without dealing with the angle conventions of OpenCV's
        minAreaRect: the four corners are taken to the world and the direction of the
        longest edge gives the yaw. That also accounts for perspective correctly.
        """
        corners_in_world = [
            projection.project_to_plane(
                intrinsics_of, camera_pose_in_world, corner, top_surface_z
            )
            for corner in corner_pixels
        ]
        center = np.mean(np.array(corners_in_world), axis=0)

        longest, longest_length = (1.0, 0.0), -1.0
        for idx in range(4):
            head = corners_in_world[idx]
            last = corners_in_world[(idx + 1) % 4]
            edge = (last[0] - head[0], last[1] - head[1])
            length = math.hypot(*edge)
            if length > longest_length:
                longest, longest_length = edge, length

        yaw = math.atan2(longest[1], longest[0])
        # The plate rectangle is 180 degree symmetric; yaw is reduced to half a turn
        # so that comparison with the true value is meaningful.
        yaw = (yaw + math.pi / 2.0) % math.pi - math.pi / 2.0

        return Detection(
            kind=KIND_PART,
            pose_in_world=Pose.from_rpy(center, [0.0, 0.0, yaw]),
            confidence=1.0,
            attributes={
                "long_edge_m": longest_length,
                # The four corners are reported in the world frame, not pixels, so the
                # "nothing returned contains pixels" rule at the top of the file holds.
                # They were computed above anyway and thrown away.
                #
                # A rectangle rebuilt from centre, yaw and edge lengths is not enough: it
                # would be a perfect rectangle in the world plane. The real contour is
                # the perspective quadrilateral whose corners were projected one by one,
                # and the difference is exactly what the operator needs from the preview:
                # is the plate lying askew, does a corner leave the frame.
                "corners_in_world": tuple(
                    (float(corner[0]), float(corner[1]), float(corner[2]))
                    for corner in corners_in_world
                ),
                # The plate pose is informative; hole positions are not derived from
                # it (design note at the top of the file).
                "not_used_in_hole_computation": True,
            },
        )

    @staticmethod
    def _plate_mask(
        size: tuple[int, int], plate_box: Optional[np.ndarray]
    ) -> np.ndarray:
        """Only the region the plate covers, undilated.

        The reason it is separate from the search mask was measured (2026-09-22): when
        the brightness field was computed from the dilated mask, the percentile of edge
        blocks fell between table and plate, the dark table ring that used to be one piece
        caught by the area filter broke apart, and the pieces came down to hole size. In
        an undegraded scene 13 false detections appeared in 10 rounds (63-65 mm from the
        centre, that is outside the plate; solidity 0.92, brightness ratio 0.76, while
        real holes are 0.09 / 0.55).

        This showed that the search region and the brightness reference are different
        things: one is "where do I look", the other "how bright is the surface". With no
        plate there is no reference and None is returned.
        """
        if plate_box is None:
            return None
        mask = np.zeros(size, dtype=np.uint8)
        cv2.fillPoly(mask, [plate_box.astype(np.int32)], 255)
        return mask

    def _hole_search_mask(
        self,
        size: tuple[int, int],
        plate_box: Optional[np.ndarray],
        scale_m: float,
    ) -> np.ndarray:
        """Region to search for holes. The whole image if there is no plate."""
        mask = np.zeros(size, dtype=np.uint8)
        if plate_box is None:
            mask[:] = 255
            return mask

        cv2.fillPoly(mask, [plate_box.astype(np.int32)], 255)

        # The mask is widened a little so that a hole at the edge is not clipped.
        diameter_m = float(settings.get(self._part_cfg, "part.holes.diameter_m"))
        margin_px = int(
            round(
                (diameter_m / scale_m)
                * float(settings.get(self._cfg, "detector.plate.mask_margin_hole_diameters"))
            )
        )
        if margin_px > 0:
            kernel = cv2.getStructuringElement(
                cv2.MORPH_ELLIPSE, (2 * margin_px + 1, 2 * margin_px + 1)
            )
            mask = cv2.dilate(mask, kernel)
        return mask

    # --- holes -----------------------------------------------------------

    def _find_holes(
        self,
        gray: np.ndarray,
        mask: np.ndarray,
        reference_mask: Optional[np.ndarray],
        surface_brightness: float,
        scale_m: float,
        intrinsics_of: Intrinsics,
        camera_pose_in_world: Pose,
        top_surface_z: float,
    ) -> "_HoleSearch":
        # `surface_brightness` now comes from the caller (see `find_with_diagnostics`);
        # its computation and use are unchanged.
        if surface_brightness <= 0.0:
            return _HoleSearch([], _empty_filtering())

        # Surface brightness is not a single number but a spatial field. Reason and
        # measurement are in the `_surface_brightness_region` docstring.
        diameter_px = float(settings.get(self._part_cfg, "part.holes.diameter_m")) / scale_m
        window_px = diameter_px * float(
            settings.get(self._cfg, "detector.hole.brightness_window_hole_diameters")
        )
        # The field is measured from the plate, not the search region. With no plate
        # there is no reference, and the old behaviour (single number) is kept.
        surface_region = self._surface_brightness_region(
            gray,
            mask if reference_mask is None else reference_mask,
            window_px,
            surface_brightness,
        )

        blob_threshold = surface_region * float(
            settings.get(self._cfg, "detector.hole.blob_threshold_ratio")
        )
        # `blob_threshold` is now an array; the comparison broadcasts pixel by pixel.
        blobs = ((gray < blob_threshold) & (mask > 0)).astype(np.uint8) * 255
        # RETR_LIST, not RETR_EXTERNAL: because the mask extends a little beyond the
        # plate, the dark table around it forms a ring blob enclosing the plate.
        # RETR_EXTERNAL takes only the outermost contour and drops every hole inside
        # the ring. RETR_LIST gives them all; the area filter removes the ring anyway.
        contours, _ = cv2.findContours(blobs, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)

        # To drop clipped blobs, a one pixel edge of the search region is taken off;
        # a contour touching it has been seen incompletely.
        inner_region = self._unclipped_region(mask)

        diameter_m = float(settings.get(self._part_cfg, "part.holes.diameter_m"))
        expected_area_px = math.pi * (diameter_m / 2.0 / scale_m) ** 2
        min_area = expected_area_px * float(
            settings.get(self._cfg, "detector.hole.min_area_ratio")
        )
        max_area = expected_area_px * float(
            settings.get(self._cfg, "detector.hole.max_area_ratio")
        )
        min_solidity = float(settings.get(self._cfg, "detector.hole.min_solidity"))
        empty_ratio = float(settings.get(self._cfg, "detector.hole.empty_brightness_ratio"))

        detections: list[Detection] = []
        # All four filtering gates are counted (phase 18 PR 6a). Three left no
        # trace until here; clipping was counted but logged at DEBUG, so it was
        # never printed at INFO. The counters enter no threshold, and neither
        # order nor conditions changed: filtering behaves exactly as before.
        out_of_area = 0
        clipped = 0
        no_center = 0
        projection_error = 0
        for contour in contours:
            area = cv2.contourArea(contour)
            if not min_area <= area <= max_area:
                out_of_area += 1
                continue

            # A clipped blob passes the area filter and its centre shifts; it is
            # dropped here, right after the area check.
            if self._is_clipped(contour, inner_region):
                clipped += 1
                continue

            solidity = self._solidity(contour, area)
            center_pixel = self._centroid(contour)
            if center_pixel is None:
                no_center += 1
                continue

            # The denominator is local too: the surface brightness where the blob
            # is. With a single number, a filled hole at the dark end of a
            # gradient would be taken for empty and the arm would go down onto the
            # screw (the most expensive error of §3).
            sample_x = min(max(int(round(center_pixel[0])), 0), gray.shape[1] - 1)
            sample_y = min(max(int(round(center_pixel[1])), 0), gray.shape[0] - 1)
            local_surface = float(surface_region[sample_y, sample_x])
            if local_surface <= 0.0:
                local_surface = surface_brightness
            brightness_ratio = self._blob_brightness(gray, contour) / local_surface
            state = self._state(brightness_ratio, solidity, min_solidity, empty_ratio)

            plane_z = self._plane_height_m(state, top_surface_z)
            try:
                intersection = projection.project_to_plane(
                    intrinsics_of, camera_pose_in_world, center_pixel, plane_z
                )
            except projection.ProjectionError:
                # This line was the starting point of 6a: the candidate dropped
                # without any trace, and in a real cell the answer to "why was
                # the hole not found" got lost here.
                projection_error += 1
                continue

            # Whatever plane the ray is intersected with, the reported point is the
            # mouth of the hole: the arm goes there and the error is measured against
            # it. The intersection plane is only a tool to get the right x-y; leaking
            # its z would make the upper layer think the hole is below the surface.
            position_in_world = (intersection[0], intersection[1], top_surface_z)

            detections.append(
                Detection(
                    kind=KIND_HOLE,
                    pose_in_world=Pose(
                        position_m=position_in_world, orientation_quat=(0.0, 0.0, 0.0, 1.0)
                    ),
                    confidence=self._confidence(area, expected_area_px, solidity),
                    attributes={
                        "status": state,
                        "diameter_m": 2.0 * math.sqrt(area / math.pi) * scale_m,
                        "solidity": solidity,
                        "brightness_ratio": brightness_ratio,
                        # Circularity is reported for diagnosis only; it filters
                        # nothing and cannot be switched off: contour perimeter is
                        # overestimated through discretisation and even a perfect
                        # circle drops to 0.8. There used to be a setting to toggle
                        # it but the code never read it; the setting was deleted and
                        # the behaviour left as it is.
                        "circularity": self._circularity(contour, area),
                    },
                )
            )
        # The DEBUG line that was here is gone: the same number is now written in
        # the per frame summary line, at INFO level and side by side with the
        # other three gates (`find_with_diagnostics`). Reporting one gate alone
        # could not say at which gate the filtering concentrates anyway.
        return _HoleSearch(
            detections,
            HoleFiltering(
                contour=len(contours),
                out_of_area=out_of_area,
                clipped=clipped,
                no_center=no_center,
                projection_error=projection_error,
                accepted=len(detections),
            ),
        )

    # --- clipping ---------------------------------------------------------

    @staticmethod
    def _unclipped_region(mask: np.ndarray) -> np.ndarray:
        """The search region with its edge taken off.

        borderValue=0 is deliberate: erosion also treats the image border as the region
        edge, so a blob running out of the frame is caught too. When the mask is the whole
        image (the no plate branch) that is the only edge there is.
        """
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
        return cv2.erode(mask, kernel, borderValue=0)

    @staticmethod
    def _is_clipped(contour: np.ndarray, inner_region: np.ndarray) -> bool:
        """Whether the contour touches the edge of the search region, i.e. was seen incompletely.

        Why it is needed: a clipped blob passes both existing filters. The area filter,
        with `min_area_ratio: 0.30`, does not drop it until 63% of the blob is cut;
        solidity can never drop it, because cutting a circle with a straight edge leaves
        a part that is still convex. Measured (0.542 mm/pixel, 12 mm hole = 22.1 pixels):

            clipped   area ratio   solidity   centroid shift
              27%        0.735       0.979        1.08 mm
              45%        0.525       0.976        2.17 mm
              63%        0.306       0.959        3.36 mm   <- still passes

        3.36 mm is the whole of the total error budget of §3 (3.0 mm). Worse, as long as
        the shift stays below the matcher's `max_residual_m` (3 mm), the detection counts
        as a valid inlier, spoils the fit from inside and never appears in the error
        statistics.

        There is no threshold and there should not be one. The rule at the top of
        vision.yaml forbids pixel thresholds, and the question here is not one of size:
        the contour either touches the region edge or does not. A hole just tangent to it
        (not clipped) is dropped too, but that costs nothing: its shift is 0.02 mm, and
        the scan poses leave 89 pixels of margin even at the corner of the placement
        envelope (cell.yaml, scan.poses), so a sound hole does not touch the edge anyway.
        """
        points = contour.reshape(-1, 2)
        return bool(np.any(inner_region[points[:, 1], points[:, 0]] == 0))

    # --- measurement helpers ----------------------------------------------

    # --- diagnostics ------------------------------------------------------

    def _make_diagnostics(
        self,
        gray: np.ndarray,
        reference_mask: Optional[np.ndarray],
        search_result: "_PlateSearch",
        scale_m: float,
        intrinsics_of: Intrinsics,
        camera_pose_in_world: Pose,
        top_surface_z: float,
        surface_brightness: Optional[float] = None,
        hole_filtering: Optional[HoleFiltering] = None,
    ) -> Diagnostics:
        """Collects the diagnostic numbers of the frame. Enters no decision.

        If `surface_brightness` is not given (holes were never searched for) it is
        measured on the whole frame. That path runs only when no plate was found, so it
        never touches the measurement path.
        """
        if surface_brightness is None:
            surface_brightness = self._surface_brightness(
                gray, np.ones(gray.shape[:2], dtype=np.uint8)
            )

        edges_m = None
        if search_result.rejected_box is not None:
            edges_m = self._box_edges_m(
                search_result.rejected_box, intrinsics_of, camera_pose_in_world, top_surface_z
            )

        return Diagnostics(
            surface_brightness=float(surface_brightness),
            saturation_ratio=self._saturation_ratio(gray, reference_mask),
            scale_m=float(scale_m),
            plate_found=search_result.box is not None,
            plate_candidate_count=search_result.plate_candidate_count,
            largest_candidate_edges_m=edges_m,
            # Stays None if holes were never searched for: "not searched" and
            # "searched, all dropped" are different things.
            hole_filtering=hole_filtering,
        )

    def _saturation_ratio(
        self, gray: np.ndarray, reference_mask: Optional[np.ndarray]
    ) -> float:
        """How much of the plate surface reaches saturation, 0..1.

        The mask is the undilated plate mask, not the search mask. The distinction is
        measured in `_plate_mask`: the search mask deliberately extends beyond the plate
        so as not to clip a hole at the edge, and the dark table pixels there say nothing
        about whether the light on the plate is clipped. With no mask (no plate found) it
        is measured on the whole frame and `plate_found` says so; silently returning zero
        would be a lie.

        The channel measured is `gray`, the array the detector actually thresholds. A
        pixel clipped in one channel can hide inside grey; that asymmetry is real but is
        the question of PR 3 (ratio compression under lighting). What is measured here is
        what the detector sees.
        """
        threshold_value = float(
            settings.get(self._cfg, "detector.diagnostics.saturation_threshold")
        )
        values = gray if reference_mask is None else gray[reference_mask > 0]
        if values.size == 0:
            return 0.0
        return float(np.count_nonzero(values >= threshold_value)) / float(values.size)

    @staticmethod
    def _box_edges_m(
        box: np.ndarray,
        intrinsics_of: Intrinsics,
        camera_pose_in_world: Pose,
        top_surface_z: float,
    ) -> Optional[tuple[float, float]]:
        """(long, short) edge of a pixel box in world size.

        No pixels leak out: the edges are converted to metres here, and what is returned
        is two physical lengths.
        """
        try:
            corners = [
                projection.project_to_plane(
                    intrinsics_of, camera_pose_in_world, corner, top_surface_z
                )
                for corner in box
            ]
        except projection.ProjectionError:
            # The camera looks parallel to the plane; scale is undefined. Saying
            # no diagnosis could be produced is better than saying it crashed.
            return None

        edges = sorted(
            math.hypot(
                corners[(i + 1) % 4][0] - corners[i][0],
                corners[(i + 1) % 4][1] - corners[i][1],
            )
            for i in range(4)
        )
        # The four edges of a rectangle are equal in pairs; the middle two are one
        # example each of the short and the long edge.
        return (float(edges[3]), float(edges[0]))

    @staticmethod
    def _surface_brightness(gray: np.ndarray, mask: np.ndarray) -> float:
        """Single number reference brightness of the plate surface.

        The upper quartile rather than the median: there are holes inside the mask too,
        and the median is affected by them. The surface is the light part inside the mask.

        Now used in only two places: filling the empty blocks of the field and the "plate
        not visible at all" check. Thresholding and classification moved to
        `_surface_brightness_region`; the reason is there.
        """
        values = gray[mask > 0]
        if values.size == 0:
            return 0.0
        return float(np.percentile(values, 75))

    @staticmethod
    def _surface_brightness_region(
        gray: np.ndarray, mask: np.ndarray, window_px: float, global_value: float
    ) -> np.ndarray:
        """Spatial field of surface brightness: a separate value for every pixel.

        Why one number is not enough (measured 2026-09-09, §3 robustness table): at a
        brightness gradient of 0.4, one edge of the plate 40% darker, the hole count stays
        right but positions shift by 2.48 mm. That is 83% of the error budget, and an
        operator looking at the count thinks nothing is wrong. This was the cause: a
        single 75th percentile cannot describe a plate whose one end is clearly darker
        than the other. At the dark end the threshold stays too high and blobs swell, at
        the bright end too low and blobs thin; the centroid shifts in two directions at
        the two ends.

        This is not a patch for that particular degradation. The assumption "the plate is
        equally bright everywhere" is wrong in a real cell too: all lighting is somewhat
        one sided. What is fixed is the model, not the degradation.

        Method: the image is divided into blocks of side `window_px`, the 75th percentile
        of the mask pixels is taken in each block, and the coarse grid is upsampled
        bilinearly to full size. Upsampling is required: with steps left at block borders
        the threshold would jump there and split a blob falling on the border in two.

        A block with no mask pixel gets the global value (outside the plate). No separate
        "enough samples" threshold was added, deliberately: the 75th percentile already
        withstands dark pixels, and with a window a few hole diameters wide, holes can
        cover only about a fifth of a block. A threshold would mean one more unmeasured
        setting.
        """
        height, width = gray.shape[:2]
        block_y = max(1, int(round(height / max(window_px, 1.0))))
        block_x = max(1, int(round(width / max(window_px, 1.0))))

        y_bounds = np.linspace(0, height, block_y + 1).astype(int)
        x_bounds = np.linspace(0, width, block_x + 1).astype(int)

        coarse = np.full((block_y, block_x), global_value, dtype=np.float32)
        inside = mask > 0
        for iy in range(block_y):
            for ix in range(block_x):
                chunk = (
                    slice(y_bounds[iy], y_bounds[iy + 1]),
                    slice(x_bounds[ix], x_bounds[ix + 1]),
                )
                values = gray[chunk][inside[chunk]]
                if values.size:
                    coarse[iy, ix] = np.percentile(values, 75)

        if coarse.shape == (height, width):
            return coarse
        return cv2.resize(
            coarse, (width, height), interpolation=cv2.INTER_LINEAR
        )

    @staticmethod
    def _solidity(contour: np.ndarray, area: float) -> float:
        hull = cv2.convexHull(contour)
        hull_area = cv2.contourArea(hull)
        return float(area / hull_area) if hull_area > 0 else 0.0

    @staticmethod
    def _circularity(contour: np.ndarray, area: float) -> float:
        perimeter = cv2.arcLength(contour, True)
        return float(4.0 * math.pi * area / (perimeter * perimeter)) if perimeter > 0 else 0.0

    @staticmethod
    def _centroid(contour: np.ndarray) -> Optional[tuple[float, float]]:
        moments_of = cv2.moments(contour)
        if moments_of["m00"] <= 0.0:
            return None
        return (
            moments_of["m10"] / moments_of["m00"],
            moments_of["m01"] / moments_of["m00"],
        )

    @staticmethod
    def _blob_brightness(gray: np.ndarray, contour: np.ndarray) -> float:
        mask = np.zeros(gray.shape, dtype=np.uint8)
        cv2.drawContours(mask, [contour], -1, 255, thickness=cv2.FILLED)
        values = gray[mask > 0]
        return float(np.mean(values)) if values.size else 0.0

    @staticmethod
    def _state(
        brightness_ratio: float,
        solidity: float,
        min_solidity: float,
        empty_ratio: float,
    ) -> str:
        """State of the blob. One failing the shape test counts as 'faulty'.

        Taking a hole it cannot classify for 'empty' sends the arm to a filled hole; an
        unknown state is rounded to the safe side.
        """
        if solidity < min_solidity:
            return STATE_FAULTY
        return STATE_EMPTY if brightness_ratio < empty_ratio else STATE_FILLED

    def _plane_height_m(self, state: str, top_surface_z: float) -> float:
        """Plane the ray is intersected with: where the systematic error is removed.

        The dark blob in the image is not the mouth of the hole but its bottom. Since the
        bottom is 4 mm below the surface, in a tilted view it shifts towards the image
        centre (1.73 mm at 120 mm off axis). But the centre of the bottom has the same
        x-y as the centre of the mouth; intersecting the ray with the bottom plane cancels
        the shift exactly.

        In a filled hole the visible blob is the top of the screw head, which sits above
        the surface; by the same logic it is projected onto its own plane.
        """
        if state == STATE_FILLED:
            return top_surface_z + float(
                settings.get(self._part_cfg, "part.holes.filled_protrusion_m")
            )
        if self._projection_plane == _PLANE_BOTTOM:
            return top_surface_z - float(
                settings.get(self._part_cfg, "part.holes.depth_m")
            )
        return top_surface_z

    @staticmethod
    def _confidence(area: float, expected_area: float, solidity: float) -> float:
        """Confidence in 0..1: how well size and shape match expectation.

        The size ratio is judged logarithmically; being twice as large and half as small
        are equally large deviations.
        """
        if expected_area <= 0 or area <= 0:
            return 0.0
        size_match = max(0.0, 1.0 - abs(math.log(area / expected_area)) / math.log(3.0))
        return float(max(0.0, min(1.0, 0.5 * size_match + 0.5 * solidity)))

    def _top_surface_height_m(self) -> float:
        """World z of the top surface of the plate, the main plane the ray is cut with.

        It is derived from two sources, deliberately separate: the surface height belongs
        to the cell (how high the table is), the thickness to the part. The same plate can
        be put on a table of another height; that day only cell.yaml changes, not the
        part recipe.

        sim/scene.py places the part at the height it reads from the same key. Since the
        number lives in one place, the two cannot diverge; if they did, the ray would be
        cut with the wrong plane and every hole position would shift silently.
        """
        surface = float(
            settings.get(self._cell_cfg, "cell.work_surface_height_m")
        )
        thickness_m = float(settings.get(self._part_cfg, "part.body.size_m")[2])
        return surface + thickness_m
