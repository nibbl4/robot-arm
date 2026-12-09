"""Result objects returned by skills, and the failure reasons.

Skills do not raise. In industrial software a hole failing is an ordinary event,
not an exceptional one: the arm skips, counts and carries on. Raising would
bury the caller in try/except and leave "how many holes were skipped and why"
unanswered.

The reason constants appear as they are on the operator screen and in the log
(PROJECT.md §2 item 7: "skipped and why").
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional

from driver.base import Pose

# --- failure reasons ------------------------------------------------------

REASON_OK = "ok"
REASON_IK_UNSOLVABLE = "ik_unsolvable"
REASON_LIMIT_VIOLATION = "limit_violation"
REASON_TIMEOUT = "timeout"
REASON_DRIVER_ERROR = "driver_error"
REASON_NOT_REACHED = "not_reached"
REASON_NO_DETECTION = "no_detection"
REASON_INVALID_FIT = "invalid_fit"
REASON_NO_TARGET = "no_target"
REASON_COULD_NOT_RETRACT = "could_not_retract"

# The guard (phase 10 step 3) refused the motion before it started: at some
# waypoint of the scanned path a pair came below the margin. The arm never
# moved.
REASON_COLLISION_RISK = "collision_risk"

# The operator stopped in the middle of a motion (phase 11). It is a decision,
# not a fault, and is reported as one: the arm was stopped, the tool retracted
# to a safe height and the round ended there. `skip_and_continue` does not
# apply to this reason: going to the next hole after the operator stopped
# would destroy the meaning of the key (skills/tour.py).
REASON_OPERATOR_STOPPED = "stopped_by_operator"

# The tip pressed into the plate more than the budget. The guard cannot see
# this in advance (pressing happens during motion); the vertical error measured
# after the descent is compared with the budget, so that it shows before moving
# on to the next hole.
REASON_PRESS_BUDGET = "press_budget_exceeded"


@dataclass(frozen=True)
class MoveResult:
    """Result of an attempt to go to a point.

    reached_pose_in_world: where the arm actually is, not the commanded target.
        The difference is the arm accuracy, which is what gets measured.
    duration_s: time on the driver's own time base (sim time or controller time),
        not wall clock time.
    """

    success: bool
    reason: str
    reached_pose_in_world: Optional[Pose] = None
    duration_s: float = 0.0


@dataclass(frozen=True)
class TouchResult:
    """Result of going down to a hole and back: the source of the primary criterion.

    error_m: horizontal distance from the commanded target when the tip is down. It
        is the arm component of the primary criterion in PROJECT.md §3. The distance
        to the true hole centre (total error) cannot be computed here: the skill
        layer does not know the true values and must not; that measurement is the
        job of app/scenario.py.

    vertical_error_m: the vertical component at the same moment. It is signed and
        has to stay so:

            negative  tip below the commanded plane, pressing into the plate
            positive  tip above the plane, never touched the target

        These are entirely different faults. Pressing bends the arm on a real cell,
        moves the plate or stalls a motor; not touching means the job was not done.
        Taking the absolute value loses the distinction and lets two faults cancel
        in one number, so no `abs()` is applied.

        Why it is a separate field: `error_m` has to stay horizontal. All the
        historical measurements in §3 are horizontal, and changing the criterion
        would make none comparable. So the vertical component is placed beside it,
        not instead of it (PROJECT.md §14).

        This component was not measured at all until 2026-09-06, and when it was,
        the deepest press came out at 3.124 mm, six times the worst horizontal arm
        component (0.488 mm). It is the component that sets the contact force.
    """

    success: bool
    reason: str
    model_name: str = ""
    target_pose_in_world: Optional[Pose] = None
    tip_pose_in_world: Optional[Pose] = None
    error_m: float = 0.0
    vertical_error_m: float = 0.0
    duration_s: float = 0.0


@dataclass(frozen=True)
class ScanResult:
    """Result of a scan: the target list and how it was obtained.

    frame / camera_pose_in_world: the image the decision came from and the camera
        pose at that moment. Not presentation data but the input of the decision,
        the answer to "what did the system look at to say this". The operator screen
        draws the detections on this frame (app/screen.py), and it is the first
        place to look when an error grows.

        The decision is not derived from these: targets and fit are already
        computed, and these two only travel along. Both can be None: if the scan
        never reached a pose there is no frame.

    diagnostics: diagnostic numbers of that frame (`Diagnostics` in
        vision/diagnostics.py), a passenger of the same kind as `frame` that does not
        enter the decision. Producing diagnostics is an optional ability of a
        detector (`DiagnosticsProvider`), so it can be None and that is normal.

        Its most valuable branch is `REASON_NO_DETECTION`: the answer to "why was no
        hole found" (surface brightness, saturation, scale, how many candidates were
        dropped at which gate) was produced right there and until now only went to
        the log.
    """

    success: bool
    reason: str
    targets: tuple = ()
    skipped_items: tuple = ()
    used_scan_pose: str = ""
    tried_pose_count: int = 0
    pose_fit: object = None
    duration_s: float = 0.0
    frame: object = None
    camera_pose_in_world: object = None
    diagnostics: object = None


@dataclass(frozen=True)
class TourResult:
    """Visiting the whole target list."""

    success: bool
    reason: str
    touches: tuple[TouchResult, ...] = field(default_factory=tuple)
    failed_count: int = 0
    duration_s: float = 0.0
