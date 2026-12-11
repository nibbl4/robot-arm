"""Operator panel: the single entry point of phase 11.

PROJECT.md §10 (why phase 11 is a separate phase) says: today there is a screen but
no interface. This file answers that, and gathers in one place the work the
document promised in four places and had not written:

    §4 layer diagram           the top "operator interface" layer is here
    §4 state machine           session state in the panel, next to the driver's
                               (app/session.py)
    §4 intervention class      the operator is asked about errors
                               (skills/errors.py + gate)
    §9 start of session        the calibration check runs at startup

Added to this is the condition of §14 (2026-08-23): whoever writes a recipe must
not need to be a programmer. A session is no longer six Python scripts but this one
command.

cv2 is only here. The skill layer knows no presentation (§4); the gate contract is
abstract in `skills/gate.py` and its window is here. If the day of FastAPI comes,
this is the only file that changes: the screen data already lives apart from
presentation in `skills/summary.py` (§10).

The calibration and teaching scripts stay where they are. The gap the panel closes
is not "too many tools" but that one session needed six scripts (§10). Calibration
itself is engineering work and is not run at the start of a session; what is run is
its check.
"""

from __future__ import annotations

import argparse
import logging
import sys
import time
from pathlib import Path
from typing import Any, Optional

import cv2

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from app import calibration_check, screen  # noqa: E402
from app.session import Session, SessionState, driver_line  # noqa: E402
from common import (  # noqa: E402
    factory,
    log,  # noqa: E402
    part_model,
    settings,
)
from driver.base import DriverError  # noqa: E402
from skills import cycle  # noqa: E402
from skills import gate as gate_module  # noqa: E402
from skills import guard as guard_module  # noqa: E402
from skills import summary as summary_module
from skills.cell import Cell  # noqa: E402
from skills.gate import Answer, Decision, OperatorGate, Question  # noqa: E402
from vision import drawing  # noqa: E402

_logger = logging.getLogger("app.panel")

# Key name -> OpenCV code (same table as app/demo.py).
_SPECIAL_KEYS = {"esc": 27, "space": 32}


# --- cv2 gate -------------------------------------------------------------


class CvGate(OperatorGate):
    """The `skills/gate.py` contract implemented with a cv2 window.

    Polling is throttled. `poll()` is called from inside the waiting loop and
    `cv2.waitKey(1)` takes ~1 ms per call; calling it every turn would dominate the
    cycle time. The throttle is on the wall clock, not on the driver's time base: the
    operator's finger works in wall clock time and the simulation can run faster or
    slower than real time.

    The price of throttling is latency, and it is measurable: at most
    `poll_interval_s` passes between key press and the arm stopping. The hardware
    emergency stop is not subject to this latency; it is independent of software
    anyway (§5, §13).
    """

    def __init__(self, keys_map: dict[str, set], interval_s: float, draw, teach_part=None) -> None:
        self._buttons = keys_map
        self._interval_s = interval_s
        self._draw = draw
        # Callback that opens the teaching window. The gate calls it only while
        # waiting with the arm stopped (`wait_to_resume`); calling it on the polling
        # path would open a window in the middle of the cycle and the operator
        # would look at the screen without seeing the arm.
        self._teach = teach_part
        self._last_poll = 0.0
        self.last_question: Optional[Question] = None
        self.last_answer: str = ""
        self.exit_requested = False

    # --- contract --------------------------------------------------------

    def poll(self) -> Decision:
        now = time.monotonic()
        if now - self._last_poll < self._interval_s:
            return Decision.CONTINUE
        self._last_poll = now
        # The screen is refreshed here, and that is a requirement, not decoration:
        # `cv2.waitKey` only catches keys while a window is open. Without the
        # refresh the window would not open until the first round ended and the
        # stop key would not work during that round, the opposite of the safety
        # requirement.
        #
        # Only the status panel is refreshed, not the camera frame: drawing the
        # panel takes 0.66 ms, grabbing a frame 565 ms (measured). A live image on
        # this machine means one frame = 5269 physics steps.
        self._draw(None)
        # The arm is moving: with no decision, keep going. It is this context that
        # turns `None` into CONTINUE, not the translation itself.
        decision = self._key_to_decision(cv2.waitKey(1) & 0xFF, arm_stopped=False)
        return Decision.CONTINUE if decision is None else decision

    def wait_to_resume(self) -> Decision:
        """Waits with the arm stopped. It blocks, and blocking is correct.

        Until 2026-09-21 it did not block, and pausing effectively did not exist. The
        cause was one line: `cv2.waitKey` returns -1 when no key is pressed, `& 0xFF`
        turns that into 255, and the translation said CONTINUE for every key it did not
        know. So when the operator pressed space and paused the arm, this loop left with
        CONTINUE ~30 ms later and the motion was commanded again: "pause" was in effect a
        momentary stop and go, and the operator had no time to look at the arm. The
        second effect was worse: an undefined key pressed in a panic also meant "go on".

        The root cause was that the same translation was used in two opposite contexts.
        While the arm is moving, "no key = continue" is right; while it is stopped, it
        has to be "no key = keep waiting". One default cannot serve both, so the
        translation can now say "no decision" (`None`) and the context decides.
        """
        log.event(_logger, "waiting_for_operator")
        option = "resume / quit" + (" / teach" if self._teach is not None else "")
        while True:
            self._draw(("STOPPED", option))
            button = cv2.waitKey(30) & 0xFF
            if self._teach is not None and button in self._buttons["teach"]:
                # The cv2 window is closed while the other window opens: with two window
                # systems in the foreground the operator loses track of which one they are
                # looking at. On return the panel redraws itself.
                cv2.destroyAllWindows()
                cv2.waitKey(1)
                self._teach()
                continue
            decision = self._key_to_decision(button, arm_stopped=True)
            if decision is Decision.CONTINUE or decision is Decision.STOP:
                return decision
            # None (no key / undefined) and PAUSE mean waiting here. Pausing an
            # already paused arm means nothing.

    def ask(self, question: Question) -> Answer:
        """Asks the operator about an intervention class error (PROJECT.md §4).

        The options are numbered: the reason texts are long and alike, and letter
        assignments cannot be memorised. Number keys stay in the same place in every
        list of options.
        """
        self.last_question = question
        log.event(_logger, "asking_operator", reason=question.reason, hole=question.model_name)
        while True:
            self._draw(
                (f"INTERVENTION: {question.reason}", question.model_name or "-"), question.options
            )
            button = cv2.waitKey(30) & 0xFF
            if ord("1") <= button <= ord("9"):
                order = button - ord("1")
                if order < len(question.options):
                    self.last_answer = question.options[order]
                    log.event(_logger, "operator_answered", answer=self.last_answer)
                    return Answer(self.last_answer)

    # --- key translation -------------------------------------------------

    def _key_to_decision(self, button: int, arm_stopped: bool) -> Optional[Decision]:
        """Turns a key into a decision; returns `None` if there is no decision.

        `None` does not mean "go on"; it means "the operator said nothing". The caller
        makes the distinction: while the arm moves, silence means continue; while it
        stands, it means wait. This used to return CONTINUE directly and that is why
        pausing did not work (see `wait_to_resume`).

        `arm_stopped` is needed because the same key has two meanings: the settings put
        space in both the `pause` and the `resume` list (toggle intent,
        config/cell.yaml). While the arm moves, space means "pause", while it is stopped
        "resume". Without the context, the order would always swallow one of them, and it
        did: the space in the `resume` list was never seen.

        Stop and quit are the same in both contexts and are checked first: when the
        operator says stop, no other match should override it.
        """
        if button in self._buttons["quit"]:
            self.exit_requested = True
            return Decision.STOP
        if button in self._buttons["stop"]:
            return Decision.STOP

        if arm_stopped:
            # The arm is stopped: what is looked for is CONTINUE. The pause key is
            # meaningless here (already paused) and becomes waiting through `None`.
            if button in self._buttons["resume"]:
                return Decision.CONTINUE
            return None

        if button in self._buttons["pause"]:
            return Decision.PAUSE
        if button in self._buttons["resume"]:
            return Decision.CONTINUE
        return None


# --- panel ----------------------------------------------------------------


class Panel:
    """What runs the session: state machine + window + cycle."""

    def __init__(self, options, cfgs: dict[str, Any]) -> None:
        self._options = options
        self._robot_cfg = cfgs["robot"]
        self._cell_cfg = cfgs["cell"]
        self._vision_cfg = cfgs["vision"]
        self._scenario_cfg = cfgs["scenario"]
        self._part_cfg = cfgs["part"]
        self._operator_cfg = settings.get(self._cell_cfg, "operator")

        self._session = Session()
        self._window_name = str(settings.get(self._operator_cfg, "window_name"))
        self._last_screen = None
        self._check_result: Optional[calibration_check.CheckResult] = None

        self._arm = None
        self._camera = None
        self._cell = None
        self._gate = None
        # Built inside `_attach()`; it has to be defined here too. If setup fails
        # half way, `_disconnect()` and `_run_rounds` look at this field, and if it
        # were undefined an `AttributeError` would pile on top of the real error.
        self._part_scene = None

    # --- life cycle ------------------------------------------------------

    def run(self) -> int:
        """Runs the session. Connecting is inside try/finally too.

        Until 2026-09-21 `_attach()` and `_open_window()` were outside the try block,
        which was a resource leak: `_attach` first connects the arm and then builds
        camera, detector, part model and scene. If one of those four failed (missing
        setting, broken recipe, no file), `finally: self._disconnect()` never ran.

        In simulation the price is a leaked PyBullet client; in a real cell it is an arm
        left connected and powered, and a traceback on the operator's screen. Since
        `finally` runs for every exception type, the fix is not limited to
        `DriverError`.
        """
        try:
            self._attach()
            self._open_window()
            if not self._check_calibration():
                # The check failed: the session is in ERROR and locked per §4. The
                # screen is still shown, the operator needs to see the reason.
                self._present_screen(None, None, 0)
                self._wait_on_last_screen()
                return 1
            return self._run_rounds()
        except DriverError as error_of:
            self._session.transition(SessionState.ERROR, type(error_of).__name__)
            log.error(
                _logger, "panel_interrupted",
                reason=type(error_of).__name__, message=str(error_of),
            )
            return 1
        finally:
            self._disconnect()

    def _attach(self) -> None:
        self._cell_cfg["simulation"]["gui"] = self._options.gui
        self._cell_cfg["simulation"]["real_time"] = self._options.gui

        self._arm = factory.make_robot_driver(self._robot_cfg, self._cell_cfg)
        self._arm.connect()
        self._camera = factory.make_camera(self._cell_cfg, self._arm)
        self._camera.connect()

        self._gate = self._build_gate()
        self._cell = Cell(
            arm=self._arm,
            camera=self._camera,
            detector=factory.make_detector(
                self._vision_cfg, self._part_cfg, self._cell_cfg
            ),
            model=part_model.load(self._part_cfg),
            robot_cfg=self._robot_cfg,
            cell_cfg=self._cell_cfg,
            vision_cfg=self._vision_cfg,
            gate=self._gate,
        )
        self._part_scene = factory.make_part_scene(self._cell_cfg, self._arm)
        log.event(
            _logger, "panel_started",
            part=self._cell.model.name, rounds=self._options.rounds,
            gate=type(self._gate).__name__,
        )

    def _open_window(self) -> None:
        """Opens the window before the cycle starts.

        Two reasons, both compelling:

        1. `cv2.waitKey` only catches keys while a window is open. If the window opened
           when the first round ended, the arm could not be stopped during that round and
           the safety requirement of phase 11 would not hold on the first round.
        2. The start of session calibration check takes seconds; the operator should not
           look at a blank screen meanwhile but see what is going on.
        """
        if self._options.save:
            return
        self._draw_status_strip(("STARTING", ""))
        cv2.waitKey(1)

    def _build_gate(self):
        """Automatic gate in a headless run: there is no window on the `--save` path.

        Without a window `cv2.waitKey` cannot catch keys; with the cv2 gate in place
        the panel would wait for an operator and CI would hang.
        """
        if self._options.save:
            return gate_module.from_settings(self._scenario_cfg)
        return CvGate(
            self._read_keys(),
            float(settings.get(self._operator_cfg, "poll_interval_s")),
            self._draw_status_strip,
            teach_part=self._open_teaching,
        )

    def _read_keys(self) -> dict[str, set]:
        record = settings.get(self._operator_cfg, "keys")
        return {
            name: _key_codes(record[name])
            for name in ("start", "pause", "stop", "resume", "quit", "teach")
        }

    # --- teaching (phase 17 step 4) --------------------------------------

    def _open_teaching(self) -> None:
        """Opens the teaching window; if a part was taught, the panel switches to it.

        The switch is a requirement, not decoration: if the recipe were written under
        `config/parts/` and stayed there, the operator would have to edit
        `config/cell.yaml` by hand to use it. That is exactly the obstacle §2 item 8
        tries to remove: an operator who cannot program does not open YAML.

        The window blocks (ui.teaching_window.run_window), which is right: the arm is
        stopped and the operator is at the screen.
        """
        # The Qt import is lazy: loading PySide6 when the panel only runs rounds
        # would open a 318 MB library for nothing.
        from ui.teaching_window import run_window

        log.event(_logger, "teaching_window_opening")
        try:
            path = run_window(self._robot_cfg, self._cell_cfg, self._vision_cfg)
        except Exception as error_of:  # noqa: BLE001
            # A crash of the interface must not bring down the session: the arm is
            # waiting stopped and the operator has to be able to go on.
            log.error(
                _logger, "teaching_window_crashed",
                reason=type(error_of).__name__, message=str(error_of),
            )
            path = None

        self._open_window()
        if path is None:
            log.event(_logger, "teaching_window_closed", part_changed=False)
            return
        self._switch_to_part(Path(path))

    def _switch_to_part(self, path: Path) -> None:
        """Switches the panel to the new part recipe: detector, model and scene.

        All three have to change together. If one stayed old nothing would blow up: the
        detector looks for a plate of the wrong size, the contour does not pass the area
        filter and all detection silently comes to nothing (the error described by the
        `part_cfg` fixture of tests/test_detector.py).
        """
        part_cfg = settings.load(path)
        self._part_cfg = part_cfg
        self._cell.detector = factory.make_detector(
            self._vision_cfg, part_cfg, self._cell_cfg
        )
        self._cell.model = part_model.load(part_cfg)

        # The old body in the scene is removed; the new one is built with the cell
        # defaults (a taught recipe has no `simulation:` section).
        if self._part_scene is not None:
            self._part_scene.remove_part()
            self._cell_cfg["cell"]["part"]["definition_file"] = str(path)
            self._part_scene = factory.make_part_scene(
                self._cell_cfg, self._arm
            )
        log.event(
            _logger, "panel_part_changed",
            part=self._cell.model.name, hole=len(self._cell.model.holes),
            recipe=str(path),
        )

    def _disconnect(self) -> None:
        if self._camera is not None:
            self._camera.disconnect()
        if self._arm is not None:
            self._arm.disconnect()
        self._session.transition(SessionState.OFF)
        if not self._options.save:
            cv2.destroyAllWindows()

    # --- start of session check (§9) -------------------------------------

    def _check_calibration(self) -> bool:
        """The start of session routine of §9. If it fails the session does not reach READY."""
        self._session.transition(SessionState.CALIBRATION)
        if self._options.unchecked:
            # Skipping the check is an option but not a silent one: it is logged and
            # the panel line says "skipped". In a real cell this flag means working
            # with a cell whose calibration is off.
            log.warning(_logger, "calibration_check_skipped", reason="--unchecked")
            self._session.transition(SessionState.READY, "check skipped")
            return True

        # The gate is passed in: the arm has to be stoppable during the check too.
        # Behaviour is unchanged when called without a gate (measuring tools,
        # tests).
        self._check_result = calibration_check.check(
            self._arm, self._camera, self._cell_cfg, gate=self._gate
        )
        if self._check_result.passed:
            self._session.transition(SessionState.READY)
            return True

        # §9: if the error has grown, the mechanics have moved; do not look for the
        # fault in software.
        self._session.transition(SessionState.ERROR, self._check_result.state)
        return False

    # --- rounds ----------------------------------------------------------

    def _run_rounds(self) -> int:
        for round_number in range(1, self._options.rounds + 1):
            if self._part_scene is not None:
                self._part_scene.place()

            self._session.transition(SessionState.RUNNING)
            outcome = cycle.run_one_round(self._cell, self._scenario_cfg)
            # Guard status is reported every round: the counters accumulate over the
            # session, so the summary of the last round describes the whole session.
            # `Cell.guard` may be None, and then the screen prints that as a warning
            # line (skills/cell.py).
            summary = summary_module.summarize(
                outcome, guard_module.summary(self._cell.guard)
            )

            # Fatal error, §4: stop and lock. Until 2026-09-21 this check did not
            # exist: a fatal reason only broke the target loop, the round returned
            # "completed", and the panel put the session in READY and entered the next
            # round. So when communication with the driver was lost the system kept
            # running.
            #
            # Locking is done through the session state: the only way out of ERROR is
            # to OFF (app/session.py). The operator removes the cause and restarts the
            # session.
            if outcome.fatal:
                self._session.transition(SessionState.ERROR, summary.reason)
                log.error(
                    _logger, "panel_locked_after_fatal_error",
                    round_no=round_number, reason=summary.reason,
                )
                self._present_screen(outcome, summary, round_number)
                self._wait_on_last_screen()
                return 1

            stopped = _is_stopped(self._gate)
            self._session.transition(
                SessionState.STOPPED if stopped else SessionState.READY,
                summary.reason if not summary.completed else "",
            )
            log.event(
                _logger, "round_done", round_no=round_number, **_log_fields(summary)
            )

            self._present_screen(outcome, summary, round_number)
            if self._has_exited():
                break

        log.event(_logger, "panel_done", state=self._session.state.value)
        return 0

    def _has_exited(self) -> bool:
        if getattr(self._gate, "exit_requested", False):
            log.event(_logger, "quit_by_user")
            return True
        return False

    # --- presentation -----------------------------------------------------------

    def _present_screen(self, outcome, summary, round_number: int) -> None:
        view = None
        if outcome is not None and summary is not None:
            view = screen.draw_screen(
                outcome, summary, self._cell.model, self._camera.intrinsics_of(),
                self._operator_cfg, round_number, self._options.rounds,
                extra_lines=self._status_lines(),
            )
        if view is None:
            # With no frame (the scan never reached its pose, or the check failed) the
            # status panel is still drawn. An empty window raises the question "has the
            # system frozen", while there is a reason that can be told.
            view = self._panel_only(summary, round_number)

        self._last_screen = view
        if self._options.save:
            _save(view, Path(self._options.save), round_number, self._options.rounds)
        else:
            cv2.imshow(self._window_name, view)
            cv2.waitKey(1)

    def _panel_only(self, summary, round_number: int):
        height = int(settings.get(self._cell_cfg, "camera.resolution.height"))
        lines = self._status_lines()
        if summary is not None:
            lines += [("", "")] + screen.panel_lines(
                summary, None, round_number, self._options.rounds
            )
        return drawing.draw_panel(
            max(height, drawing.needed_height(
                lines, self._operator_cfg, self._window_name)),
            lines, self._operator_cfg, title_text=self._window_name,
        )

    def _status_lines(self) -> list[tuple[str, str]]:
        """Session and driver state on two separate lines (app/session.py).

        With the session STOPPED the driver is READY: the arm accepts commands but the
        operator does not want it to. Collapsed into one line, the answer to "why is the
        arm not moving" would be lost.
        """
        prefix = "!" if self._session.state in (SessionState.ERROR, SessionState.STOPPED) else ""
        lines = [
            (f"{prefix}session", self._session.row()),
            ("driver", driver_line(
                self._arm.get_state().state if self._arm is not None else None
            )),
        ]
        if self._check_result is not None:
            lines += [("", "")] + self._check_result.lines()
        elif self._options.unchecked:
            lines.append(("!calibration check", "skipped"))
        if getattr(self._gate, "last_question", None) is not None:
            lines += [
                ("", ""),
                ("last intervention", self._gate.last_question.reason),
                ("  answer", self._gate.last_answer or "-"),
            ]
        return lines

    def _draw_status_strip(self, title_text=None, options=()) -> None:
        """Status strip: title + session/driver lines + options if any.

        It is not drawn over the last screen but placed beside it: the last detection
        image the operator saw must not disappear, that is where they will look for what
        caused the stop.

        Without `title_text` the session's own state is the title. This path runs 20
        times a second during motion (CvGate.poll) and is what keeps the panel alive.
        """
        lines = [title_text or (self._session.state.value.upper(), ""), ("", "")]
        lines += self._status_lines()
        if options:
            lines += [("", ""), ("options", "")]
            lines += [(f"  {order}", name) for order, name in enumerate(options, 1)]

        height = (
            self._last_screen.shape[0] if self._last_screen is not None
            else int(settings.get(self._cell_cfg, "camera.resolution.height"))
        )
        top_line = lines[0][0]
        strip_area = drawing.draw_panel(
            max(height, drawing.needed_height(
                lines, self._operator_cfg, top_line)),
            lines, self._operator_cfg, title_text=top_line,
        )
        view = (
            strip_area
            if self._last_screen is None
            else drawing.side_by_side(self._last_screen, strip_area)
        )
        cv2.imshow(self._window_name, view)

    def _wait_on_last_screen(self) -> None:
        """Keeps the error screen open until the operator presses a key."""
        if self._options.save:
            return
        cv2.waitKey(0)


# --- small helpers --------------------------------------------------------


def _is_stopped(gate) -> bool:
    return bool(getattr(gate, "exit_requested", False))


def _log_fields(summary) -> dict:
    return {
        "found_count": summary.found_holes,
        "processed": summary.processed,
        "skipped": summary.skipped_count(),
        "mean_error_mm": summary.mean_error_mm,
        "duration_s": round(summary.round_duration_s, 2),
        "reasons": dict(summary.reasons),
    }


def _save(view, path: Path, round_number: int, round_count: int) -> None:
    """Writes to disk without opening a window. With several rounds a sequence number is added."""
    target = (
        path if round_count == 1 else path.with_name(f"{path.stem}_{round_number}{path.suffix}")
    )
    target.parent.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(target), view):
        raise DriverError(f"could not write the screen: {target}")
    log.event(_logger, "screen_saved", path=str(target))


def _key_codes(key_names) -> set:
    return {_SPECIAL_KEYS.get(str(name).lower(), ord(str(name)[:1])) for name in key_names}


def _read_options(argv: Optional[list[str]]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Operator panel: start-of-session check, cycle, stop/resume, intervention"
    )
    parser.add_argument("--rounds", type=int, default=5, help="number of cycles to run")
    parser.add_argument(
        "--scenario", default="scenarios/hole_tour.yaml", help="scenario recipe file"
    )
    parser.add_argument(
        "--part", help="take the part recipe from here instead of the scenario"
    )
    parser.add_argument(
        "--gui", action="store_true", help="also open the simulation window"
    )
    parser.add_argument(
        "--save", help="open no window; write the screen to this PNG path (headless / CI)"
    )
    parser.add_argument(
        "--unchecked", action="store_true",
        help="skip the start-of-session calibration check (the §9 routine is not run)",
    )
    return parser.parse_args(argv)


def main(argv: Optional[list[str]] = None) -> int:
    options = _read_options(argv)

    cell_cfg = settings.load("cell.yaml")
    scenario_cfg = settings.load(options.scenario)
    log.setup(settings.get(cell_cfg, "log"))

    return Panel(
        options,
        {
            "robot": settings.load("robot.yaml"),
            "cell": cell_cfg,
            "vision": settings.load("vision.yaml"),
            "scenario": scenario_cfg,
            "part": settings.load(
                options.part or settings.get(scenario_cfg, "scenario.part")
            ),
        },
    ).run()


if __name__ == "__main__":
    sys.exit(main())
