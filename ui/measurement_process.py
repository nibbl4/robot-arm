"""The half of the measurement that runs in a separate process. There is no Qt in
this file and there must not be.

When `multiprocessing` starts a child with "spawn", it reimports the module of the
target function. If the target sat in a module importing Qt, every measurement
would load PySide6 in the child too: a 318 MB library in a process that will never
open a window.

Why a process and not a thread, measured (2026-09-09):

The measurement first ran in a `QThread` and the interface still froze. The cause
is the GIL: PyBullet's software renderer (TinyRenderer) does not release it during
`getCameraImage`, so the main thread cannot run at all while rendering. The
heartbeat of the event loop was measured (target 10 ms):

    12 frames x ~545 ms blocking = 6.56 s of a 7.2 s measurement
    longest blocks: 567 · 565 · 550 · 549 · 548 · 547 ... ms

So the thread did not solve what it was written for. In a separate process the GIL
is not shared.

The second gain matters at least as much: the measurement became interruptible.
There is no safe way to kill a running `QThread`; a thread cut in the middle of a
PyBullet call corrupts the process. A process can be terminated.

Stopping has two stages (phase 18 PR 5), and the first is not `terminate()`:

  1. Soft: the main process sets an event and the child sees it through
     `FlagGate` (skills/gate.py). The code that stops the arm was not rewritten:
     since phase 11 skills/waiting.py calls `cell.gate.poll()` inside every motion
     polling loop and issues `stop()` there. The connection lives and the
     measurement ends as `stopped_by_operator`.
  2. Force: if the soft stop does not answer within the time in settings,
     `terminate()`. For the middle of a camera render (565 ms) or a stuck driver.

This corrects a reason written in this file in PR 4, which said that cooperative
cancel would only take hold at pose boundaries (with ~2.5 s delay) and would need
cancel checks scattered through the `skills/` layer. Neither was true: the checks
were already there (skills/waiting.py was written for exactly this) and the delay
is one driver step, not a pose boundary.

The process is long lived (phase 18 PR 4). It used to be born and die with every
measurement. Once preview was added, that pattern got expensive: the operator
corrects the declaration and previews again and again, and every preview would pay
the setup anew (arm connection + URDF + camera + scene). Now the process is born
once when the window opens and serves both preview and full measurement requests
from the request queue.

The part is placed in the scene only at startup. `place()` advances the random
sequence on every call and puts the part somewhere else (sim/scene.py); called per
request, preview and measurement would look at two different placements. The reason
and the door are in `skills/teaching.open_connection`.

The cost of a frame crossing the process boundary was measured (2026-09-23) and is
not worth shrinking: 640x480x3 = 921 600 bytes, pickling and unpickling 0.05 ms
(median of 20 runs, worst also 0.05). Rendering the same frame takes 565 ms
(PROJECT.md §8), so transport is 0.01% of production. Shared memory or JPEG would
bring more problems than they solve next to that number: a terminated child leaks
the shared segment, and JPEG brings cv2 into the interface and puts lossy artefacts
on a diagnostic image.

What crosses the queue is the drawn frame, not the raw one. Drawing here is a
deliberate decision (PROJECT.md §14): cv2 is already in this process, and
vision/drawing.py is written and tested (label overlap handling, contrast strip,
colours from settings). Writing the same drawing again in Qt would produce an
abstraction with no second consumer today.
"""

from __future__ import annotations

import time
from typing import Any, Mapping, Optional

from common import log, settings
from skills import teaching as core
from skills.gate import FlagGate
from vision import drawing
from vision.detector import KIND_HOLE, KIND_PART

# --- requests: main process -> child -------------------------------------
REQUEST_PREVIEW = "preview_request"
REQUEST_MEASURE = "measure"
REQUEST_SHUTDOWN = "shutdown"

# --- replies: child -> main process --------------------------------------
MESSAGE_READY = "ready"
MESSAGE_PROGRESS = "progress"
MESSAGE_PREVIEW = "preview"
MESSAGE_RESULT = "result"
MESSAGE_ERROR = "error"


class Preview:
    """Preview packet going to the interface. It has to be picklable.

    A plain class rather than a `dataclass`: this object is pickled when crossing to a
    "spawn" child, and if a cv2 object, lambda or open file leaks in, the process dies
    silently; the main side gets nothing from the queue and the window stays on
    "measuring". So the fields are only ndarray, str, float and None.

    annotated_frame_bgr: frame with the plate outline and hole candidates drawn,
        (H,W,3) uint8, BGR. The interface shows it as is.

    size_warning: `skills/teaching.SizeWarning` or None. A frozen `dataclass` carrying
        only `str`/`float`, so the picklability rule holds;
        `test_preview_packet_is_picklable` covers it.
    """

    def __init__(
        self,
        annotated_frame_bgr,
        pose_name: str,
        hole_candidates: int,
        surface_brightness: Optional[float],
        saturation_ratio: Optional[float],
        scale_m: Optional[float],
        plate_found: bool,
        largest_candidate_edges_m: Optional[tuple],
        size_warning: Optional[Any] = None,
        setup_s: float = 0.0,
        motion_s: float = 0.0,
        frame_s: float = 0.0,
    ) -> None:
        self.annotated_frame_bgr = annotated_frame_bgr
        self.pose_name = pose_name
        self.hole_candidates = hole_candidates
        self.surface_brightness = surface_brightness
        self.saturation_ratio = saturation_ratio
        self.scale_m = scale_m
        self.plate_found = plate_found
        self.largest_candidate_edges_m = largest_candidate_edges_m
        self.size_warning = size_warning
        self.setup_s = setup_s
        self.motion_s = motion_s
        self.frame_s = frame_s


def make_preview(
    observation: "core.Observation",
    cell_cfg: Mapping[str, Any],
    declaration: Optional["core.Declaration"] = None,
    vision_cfg: Optional[Mapping[str, Any]] = None,
) -> Preview:
    """Turns an observation into a drawn preview packet. Pure: does not use the arm.

    It is separate for the tests: drawing and label decisions can be tested without
    rendering or opening a process.

    Labels are short. A long label covers the neighbouring hole (found by looking at
    the generated PNG); what the operator needs from the preview is "six holes, two
    rows of three, all found", which unobstructed marks say, while the count is in the
    panel.

    The reason once given for keeping labels ASCII, that cv2 cannot print non ASCII
    letters, was wrong (measured 2026-10-22): `opencv-python==5.0.0.93` renders them
    correctly with `cv2.FONT_HERSHEY_SIMPLEX`. In old OpenCV the Hershey tables were
    ASCII only, and the reason dated from then.
    """
    operator_cfg = settings.get(cell_cfg, "operator")

    marks = []
    polygons = []
    for detection in observation.detections:
        if detection.kind == KIND_PART:
            corners = detection.attributes.get("corners_in_world")
            if corners:
                polygons.append(
                    drawing.Polygon(tuple(corners), "plate", drawing.CLASS_PLATE)
                )
        elif detection.kind == KIND_HOLE:
            marks.append(
                drawing.Mark(
                    tuple(detection.pose_in_world.position_m),
                    detection.state(),
                    drawing.CLASS_CANDIDATE,
                )
            )

    drawn_image = drawing.draw_marks(
        observation.frame_bgr,
        observation.intrinsics_of,
        observation.camera_pose_in_world,
        marks,
        operator_cfg,
        polygons=polygons,
    )

    diagnostics = observation.diagnostics

    # The plate size cross check runs here, not in the interface: the decision is
    # the core's (`skills/teaching.cross_check_size`) and only the result goes to
    # the Qt side. If declaration or settings are not given (the drawing path of
    # tests) the check is skipped and the preview is still produced.
    size_warning = None
    if declaration is not None and vision_cfg is not None and diagnostics is not None:
        size_warning = core.cross_check_size(
            declaration.size_m, diagnostics.largest_candidate_edges_m, vision_cfg
        )

    return Preview(
        annotated_frame_bgr=drawn_image,
        pose_name=observation.pose_name,
        hole_candidates=len(marks),
        surface_brightness=None if diagnostics is None else diagnostics.surface_brightness,
        saturation_ratio=None if diagnostics is None else diagnostics.saturation_ratio,
        scale_m=None if diagnostics is None else diagnostics.scale_m,
        plate_found=bool(polygons) if diagnostics is None else diagnostics.plate_found,
        largest_candidate_edges_m=(
            None if diagnostics is None else diagnostics.largest_candidate_edges_m
        ),
        size_warning=size_warning,
    )


def run(
    request_queue,
    reply_queue,
    stop_signal,
    robot_cfg: Mapping[str, Any],
    cell_cfg: Mapping[str, Any],
    vision_cfg: Mapping[str, Any],
) -> None:
    """Child process: connects once and serves requests in order.

    `stop_event` is the operator's "Stop" and does not go through the queue: while
    processing a request the child cannot read the queue (it is inside `measure()` for
    seconds). A separate event is the only channel that can be polled from inside the
    motion loop.

    The child does not clear the event; clearing is done on the main side
    (ui/worker.py, when a request is sent). If the child cleared its own flag it would
    race with a stop request and sometimes lose.

    No exception leaks out: if one did, the child would die silently, the main side
    would get nothing from the queue and the window would stay on "measuring". An
    error is a result too and goes through the queue.

    It is caught per request, not per process: a preview blowing up must not kill the
    process, so the operator can correct a size and retry. Only a setup exception is
    fatal; without a connection there is nothing to do.
    """
    # No window is opened, and this is enforced at the child's own boundary.
    #
    # Measured leak (2026-10-22): app/panel.py writes `--gui` into
    # `_cell_cfg["simulation"]` and passes the same dictionary to the teaching
    # window. No link in the chain turned it back, so teaching measurement under
    # `panel.py --gui` opened `pb.GUI` too: a second PyBullet window the operator
    # did not expect, in a process where they could not see the arm.
    #
    # app/teach_ui.py already enforced it on the standalone path; this closes both
    # paths. The child must not open a window under any circumstances: the surface
    # the operator looks at is the Qt window, and the image goes through it.
    #
    # Before log setup: not opening a window is a safety decision and must not be
    # skippable because of a broken `log:` section. `setdefault` so that it counts
    # as closed even without the section: reading it with `settings.get` and
    # writing would kill the child on a missing `simulation:` section, so the line
    # added to close the window would be why the process fell over.
    cell_cfg.setdefault("simulation", {})["gui"] = False
    cell_cfg["simulation"]["real_time"] = False

    # Logging is set up again in this process. A child born with `spawn` does not
    # inherit the logging state of the main process: the root logger has no
    # handler and Python's `lastResort` takes over (level WARNING, unformatted).
    # Measured (2026-09-25, fresh interpreter): INFO and DEBUG do not pass,
    # WARNING comes out without timestamp or source name. So until this line was
    # written, all INFO telemetry of the measurement was dropped silently, on the
    # very path the operator uses.
    #
    # The setting is already at hand: `cell_cfg` arrives as a parameter, no new
    # channel was needed.
    log.setup(settings.get(cell_cfg, "log"))

    start = time.monotonic()
    try:
        gate = FlagGate(stop_signal.is_set)
        with core.open_connection(robot_cfg, cell_cfg, vision_cfg, gate) as (
            cell,
            _part_scene,
        ):
            setup_s = time.monotonic() - start
            reply_queue.put((MESSAGE_READY, round(setup_s, 3)))
            _serve_requests(
                request_queue, reply_queue, cell, cell_cfg, setup_s
            )
    except BaseException as error:  # noqa: BLE001 — reason in the docstring
        reply_queue.put((MESSAGE_ERROR, f"{type(error).__name__}: {error}", None))


def _serve_requests(
    request_queue, reply_queue, cell, cell_cfg, setup_s: float
) -> None:
    while True:
        request = request_queue.get()
        kind = request[0]
        if kind == REQUEST_SHUTDOWN:
            return

        try:
            # The declaration comes with every request and the detector is renewed each
            # time. We do not ask "did the declaration change": keeping no state means
            # synchronising no state.
            core.refresh_detector(cell, request[1])

            if kind == REQUEST_PREVIEW:
                _serve_preview(
                    reply_queue, cell, cell_cfg, setup_s, request[1]
                )
            elif kind == REQUEST_MEASURE:
                _serve_measurement(reply_queue, cell, cell_cfg, request[1])
            else:
                reply_queue.put((MESSAGE_ERROR, f"unknown request: {kind}", None))
        except BaseException as error:  # noqa: BLE001 — reason in `run`
            reply_queue.put((MESSAGE_ERROR, f"{type(error).__name__}: {error}", None))


def _serve_preview(
    reply_queue, cell, cell_cfg, setup_s: float, declaration
) -> None:
    motion_start = time.monotonic()
    observation = core.preview_frame(cell)
    elapsed_s = time.monotonic() - motion_start

    preview = make_preview(observation, cell_cfg, declaration, cell.vision_cfg)
    preview.setup_s = round(setup_s, 3)
    # Motion and frame cannot be timed separately: `preview_frame` does both, and
    # putting a timer in between would blur the rule of taking the frame at the
    # same moment as the pose. The total is logged; the frame time is known from
    # PROJECT.md §8 (640x480 -> 565 ms).
    preview.motion_s = round(elapsed_s, 3)
    preview.frame_s = 0.0
    reply_queue.put((MESSAGE_PREVIEW, preview))


def _serve_measurement(reply_queue, cell, cell_cfg, declaration) -> None:
    # The last frame is kept in a local variable; writing every frame to the queue
    # would be 12 x 0.9 MB of needless traffic. This is what the operator is shown
    # when the measurement fails.
    last = {"observation": None}

    result = core.measure(
        cell,
        declaration,
        lambda stage, order, total: reply_queue.put(
            (MESSAGE_PROGRESS, stage, order, total)
        ),
        observer=lambda observation: last.__setitem__("observation", observation),
    )

    preview = (
        None
        if last["observation"] is None
        else make_preview(last["observation"], cell_cfg, declaration, cell.vision_cfg)
    )
    reply_queue.put((MESSAGE_RESULT, result, preview))
