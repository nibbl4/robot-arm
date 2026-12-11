"""Child process of the inspection screen: camera, detector and quality verdict run
here.

Sibling of `ui/measurement_process.py` and a separate process for the same
reasons: rendering a frame in PyBullet takes 565 ms (PROJECT.md §8), and in the same
process as the Qt event loop the window would freeze. Drawing is done here too:
what crosses the queue is the drawn frame, not the raw one.

The arm does not move during inspection: at the start of the session it goes once
to the scan pose (the camera is on the arm tip), and then parts come in front of
it. In simulation "a part arriving" is `PartScene.place()`; in a real cell the
operator puts the part there and that call does not exist (`part_scene` is None).

Exceptions are caught per request and the process does not die: one inspection
blowing up must not stop the operator from trying the next. A setup exception is
fatal.
"""

from __future__ import annotations

import dataclasses
import time
from typing import Any, Mapping, Optional

import numpy as np

from common import log, settings
from common import part_model as part_model_module
from skills import quality
from skills import scan as scan_skill
from skills import teaching as core
from skills.gate import FlagGate
from skills.inspection import Inspector
from vision import drawing

REQUEST_INSPECT = "inspect"
REQUEST_SHUTDOWN = "shutdown"
# Changes the inspected part recipe without dropping the connection (request[1]:
# recipe path relative to the config/ root, e.g. "parts/plate_small.yaml").
REQUEST_RECIPE = "recipe"

MESSAGE_READY = "ready"
MESSAGE_RESULT = "result"
MESSAGE_ERROR = "error"
MESSAGE_RECIPE = "recipe"  # (name, hole count)

_CLASS = {
    quality.FINDING_OK: drawing.CLASS_QUALITY_OK,
    quality.FINDING_UNCERTAIN: drawing.CLASS_QUALITY_UNCERTAIN,
    quality.FINDING_NOT_DRILLED: drawing.CLASS_QUALITY_NONE,
    quality.FINDING_SHIFTED: drawing.CLASS_QUALITY_DEFECT,
    quality.FINDING_BAD_DIAMETER: drawing.CLASS_QUALITY_DEFECT,
    quality.FINDING_WRONG_CONTENT: drawing.CLASS_QUALITY_DEFECT,
}


def drawn_packet(result, cell_cfg: Mapping[str, Any]):
    """Fills the packet of the inspection result with the frame with marks drawn."""
    # The number is the position of the hole in the hole table (from 1). Marks
    # and table rows come out of loops in the same order (`Inspector._marks`
    # and `inspect` in skills/inspection.py, both walking the verdict
    # findings), so the i-th mark is the i-th finding. There is no text in
    # the picture; the name is read in the table.
    marks = [
        drawing.Mark(i.position_in_world, i.label, _CLASS[i.finding], number=order)
        for order, i in enumerate(result.marks, start=1)
    ]
    drawn = drawing.draw_marks(
        result.frame_color, result.intrinsics_of, result.camera_pose_in_world,
        marks, settings.get(cell_cfg, "operator"),
    )
    # The frame colour is already BGR (driver/camera.py) and so is the drawing: no
    # conversion.
    return dataclasses.replace(
        result.packet, annotated_frame_bgr=np.ascontiguousarray(drawn)
    )


def run(
    request_queue,
    reply_queue,
    stop_signal,
    robot_cfg: Mapping[str, Any],
    cell_cfg: Mapping[str, Any],
    vision_cfg: Mapping[str, Any],
    recipe_path: Optional[str] = None,
) -> None:
    """Child process: connects once and serves requests in order.

    If `recipe_path` is None, the inspected recipe is `cell.part.definition_file` from
    settings. The plate in the scene (on the table) always comes from that setting: in
    simulation the "physical part" and the "recipe to inspect against" are two
    different things.
    """
    # No window is opened (reason in `run` of measurement_process.py): the only
    # surface the operator looks at is the Qt window.
    cell_cfg.setdefault("simulation", {})["gui"] = False
    cell_cfg["simulation"]["real_time"] = False
    log.setup(settings.get(cell_cfg, "log"))

    start = time.monotonic()
    try:
        gate = FlagGate(stop_signal.is_set)
        with core.open_connection(robot_cfg, cell_cfg, vision_cfg, gate) as (
            cell,
            part_scene,
        ):
            _go_to_scan_pose(cell)
            path = recipe_path or settings.get(cell_cfg, "cell.part.definition_file")
            inspector, _name, _quantity = _build_inspector(cell.camera, path, vision_cfg, cell_cfg)

            scenarios: list[str] = []
            if part_scene is not None:
                from sim import defect_scenarios

                scenarios = [s[0] for s in defect_scenarios.SCENARIOS]
            reply_queue.put(
                (MESSAGE_READY, round(time.monotonic() - start, 3), scenarios)
            )
            _serve_requests(
                request_queue, reply_queue, inspector, part_scene, cell_cfg,
                cell.camera, vision_cfg,
            )
    except BaseException as error:  # noqa: BLE001 — reason in `run` of measurement_process.py
        reply_queue.put((MESSAGE_ERROR, f"{type(error).__name__}: {error}"))


def _go_to_scan_pose(cell) -> None:
    pose = settings.get(cell.cell_cfg, "scan.poses")[0]
    reason = scan_skill.go_to_scan_pose(cell, pose)
    if reason != scan_skill.REASON_OK:
        raise RuntimeError(f"could not move to the scan pose: {reason}")


def _build_inspector(camera, recipe_path, vision_cfg, cell_cfg):
    """Builds detector, model and inspector from the recipe. (inspector, name, hole count)."""
    from common import factory

    part_cfg = settings.load(str(recipe_path))
    detector = factory.make_detector(vision_cfg, part_cfg, cell_cfg)
    model = part_model_module.load(part_cfg)
    return (
        Inspector(camera, detector, model, vision_cfg, cell_cfg),
        model.name,
        len(model.holes),
    )


def _serve_requests(
    request_queue, reply_queue, inspector, part_scene, cell_cfg, camera, vision_cfg
):
    while True:
        request = request_queue.get()
        if request[0] == REQUEST_SHUTDOWN:
            return
        try:
            if request[0] == REQUEST_RECIPE:
                # Build the new one first and switch only if that works: a broken
                # recipe does not break the old one (the exception becomes
                # MESSAGE_ERROR below and the inspector stays in place).
                new, name, quantity = _build_inspector(camera, request[1], vision_cfg, cell_cfg)
                inspector = new
                reply_queue.put((MESSAGE_RECIPE, name, quantity))
                continue
            if request[0] != REQUEST_INSPECT:
                reply_queue.put((MESSAGE_ERROR, f"unknown request: {request[0]}"))
                continue
            _bring_sim_part(part_scene, request[1])
            reply_queue.put((MESSAGE_RESULT, drawn_packet(inspector.inspect(), cell_cfg)))
        except BaseException as error:  # noqa: BLE001
            reply_queue.put((MESSAGE_ERROR, f"{type(error).__name__}: {error}"))


def _bring_sim_part(part_scene, scenario_name) -> None:
    """In simulation, puts the part in front of the camera. Not called in a real cell."""
    if part_scene is None:
        return
    from sim import defect_scenarios

    _, filled, defects, _ = defect_scenarios.find(scenario_name or "intact")
    part_scene.set_defects([tuple(d) for d in filled], defects)
    part_scene.place()
