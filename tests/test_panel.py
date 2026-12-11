"""Tests of the operator panel: phase 11.

The tests here open no window and build no simulator: what is tested is not drawing
but the decision paths. Since the gate (skills/gate.py) is an abstract contract,
writing a fake implementation is easy, and that is the evidence that the contract
really is independent of presentation.

What is protected is not a number but a behaviour: the arm must be stoppable while
moving, and after stopping it must not go on to the next job by itself. §13 writes
this as a safety requirement and wants it done before phase 15 (real driver).
"""

from __future__ import annotations

import math
import pathlib

import pytest

from app import calibrate_intrinsics, calibration_check
from app.session import InvalidTransition, Session, SessionState
from common import calibration, settings
from driver.base import IKUnsolvable, Pose, RobotState, StatusCode
from skills import results
from skills import targets as targets_module
from skills.cell import Cell
from skills.errors import CLASS_RECOVERABLE, ErrorClasses
from skills.gate import (
    ANSWER_END_ROUND,
    ANSWER_RETRY,
    ANSWER_SKIP,
    ANSWER_STOP,
    AutoGate,
    ChannelGate,
    Decision,
    FlagGate,
    OperatorChannel,
    OperatorGate,
    Question,
)
from skills.motion import go, touch
from skills.tour import ON_ERROR_SKIP, tour_targets

_REPO_ROOT = pathlib.Path(__file__).resolve().parent.parent

TOP_SURFACE_Z_M = 0.306

TOUCH_CFG = {
    "approach_height_m": 0.06,
    "descent_depth_m": 0.0,
    "contact_dwell_s": 0.0,
    "tip_roll_pitch_rad": [math.pi, 0.0],
    "auto_yaw": True,
}


# --- fakes ----------------------------------------------------------------


class SlowArm:
    """A fake driver whose motion does not finish immediately.

    This is its only difference from the FakeArm of tests/test_skills.py, and the
    reason this file exists: if `is_done()` returned True at once, the waiting loop
    would never turn, the gate would never be polled and "stop in the middle of a
    motion" could not be tested.
    """

    def __init__(self, step_count: int = 5) -> None:
        self.commands: list[tuple[str, Pose | None]] = []
        self.stop_count = 0
        self.pose = Pose(position_m=(0.5, 0.0, 0.5), orientation_quat=(0.0, 0.0, 0.0, 1.0))
        self.time_s = 0.0
        self._step_count = step_count
        self._remaining = 0
        self._target: Pose | None = None
        self._state = StatusCode.READY
        self._configuration = tuple(
            settings.get(settings.load("robot.yaml"), "robot.start_joint_angles_rad")
        )

    def _command(self, name: str, target: Pose | None) -> None:
        self.commands.append((name, target))
        self.time_s += 1.0
        self._remaining = self._step_count
        self._target = target
        self._state = StatusCode.RUNNING

    def move_to_pose(self, target: Pose, speed_scale=None) -> None:
        self._command("move_pose", target)

    def move_linear(self, target: Pose, speed_scale=None) -> None:
        self._command("move_linear", target)

    def move_joints(self, angles, speed_scale=None) -> None:
        self._command("move_joints", None)

    def stop(self) -> None:
        """Contract of the real driver: it cancels the command and returns to READY."""
        self.stop_count += 1
        self._remaining = 0
        self._target = None
        self._state = StatusCode.READY

    def is_done(self) -> bool:
        self.time_s += 0.1
        if self._remaining <= 0:
            return True
        self._remaining -= 1
        if self._remaining == 0:
            # The motion finished by itself: the target was reached.
            if self._target is not None:
                self.pose = self._target
            self._state = StatusCode.READY
            return True
        return False

    def inverse_kinematics(self, target: Pose, seed=None):
        return self._configuration

    def joint_limits_rad(self):
        return tuple((-3.0, 3.0) for _ in self._configuration)

    def get_state(self) -> RobotState:
        return RobotState(
            joint_angles_rad=self._configuration,
            joint_velocities_rad_s=tuple(0.0 for _ in self._configuration),
            tip_pose_in_robot_base=self.pose,
            flange_pose_in_robot_base=self.pose,
            state=self._state,
            timestamp_s=self.time_s,
        )


class ScriptedGate(OperatorGate):
    """A gate with decisions written in advance. When they run out it says CONTINUE."""

    def __init__(self, decisions=(), resume_decisions=(), answers=()) -> None:
        self._decisions = list(decisions)
        self._resume_decisions = list(resume_decisions)
        self._answers = list(answers)
        self.asked_items: list[Question] = []
        self.resume_wait_count = 0

    def poll(self) -> Decision:
        return self._decisions.pop(0) if self._decisions else Decision.CONTINUE

    def wait_to_resume(self) -> Decision:
        self.resume_wait_count += 1
        return self._resume_decisions.pop(0) if self._resume_decisions else Decision.CONTINUE

    def ask(self, question: Question):
        self.asked_items.append(question)
        from skills.gate import Answer

        return Answer(self._answers.pop(0) if self._answers else ANSWER_SKIP)


@pytest.fixture(scope="module")
def cfgs() -> tuple[dict, dict, dict]:
    return (
        settings.load("robot.yaml"),
        settings.load("cell.yaml"),
        settings.load("vision.yaml"),
    )


def _cell(arm, cfgs, gate=None) -> Cell:
    robot_cfg, cell_cfg, vision_cfg = cfgs
    return Cell(
        arm=arm, camera=None, detector=None, model=None,
        robot_cfg=robot_cfg, cell_cfg=cell_cfg, vision_cfg=vision_cfg,
        gate=gate,
    )


def _target_pose(x: float = 0.55) -> Pose:
    return Pose(position_m=(x, 0.02, TOP_SURFACE_Z_M), orientation_quat=(0.0, 0.0, 0.0, 1.0))


class FakeTarget:
    def __init__(self, model_name: str, pose: Pose) -> None:
        self.model_name = model_name
        self.pose_in_world = pose


# --- is the behaviour without a gate preserved ---------------------------


def test_cell_without_gate_gets_auto_gate(cfgs) -> None:
    """Without a gate behaviour must be as before: the measurements of §3 depend on it."""
    cell = _cell(SlowArm(), cfgs)
    assert isinstance(cell.gate, AutoGate)
    assert cell.gate.poll() is Decision.CONTINUE


def test_auto_gate_never_blocks(cfgs) -> None:
    arm = SlowArm()
    result = go(_cell(arm, cfgs), _target_pose())
    assert result.success
    assert arm.stop_count == 0


# --- stop ----------------------------------------------------------------


def test_stop_halts_arm_mid_motion(cfgs) -> None:
    """The safety requirement itself: the key must act before the motion finishes."""
    arm = SlowArm(step_count=5)
    # The first two polls CONTINUE, the third STOP: the motion is still going.
    gate = ScriptedGate(decisions=[Decision.CONTINUE, Decision.CONTINUE, Decision.STOP])
    result = go(_cell(arm, cfgs, gate), _target_pose())

    assert not result.success
    assert result.reason == results.REASON_OPERATOR_STOPPED
    assert arm.stop_count == 1
    # The target was not reached: the arm was stopped on the way.
    assert arm.pose.position_m[0] != pytest.approx(_target_pose().position_m[0])


def test_pause_resume_recommands_motion(cfgs) -> None:
    """`stop()` cancels the command; resuming means commanding again."""
    arm = SlowArm(step_count=5)
    gate = ScriptedGate(
        decisions=[Decision.CONTINUE, Decision.PAUSE],
        resume_decisions=[Decision.CONTINUE],
    )
    result = go(_cell(arm, cfgs, gate), _target_pose())

    assert result.success
    assert arm.stop_count == 1
    assert gate.resume_wait_count == 1
    # The same target was commanded twice: once from the start and once after the pause.
    move_to_pose_commands = [name for name, _ in arm.commands if name == "move_pose"]
    assert len(move_to_pose_commands) == 2


def test_can_stop_while_paused(cfgs) -> None:
    arm = SlowArm(step_count=5)
    gate = ScriptedGate(
        decisions=[Decision.PAUSE],
        resume_decisions=[Decision.STOP],
    )
    result = go(_cell(arm, cfgs, gate), _target_pose())

    assert not result.success
    assert result.reason == results.REASON_OPERATOR_STOPPED
    assert len([name for name, _ in arm.commands if name == "move_pose"]) == 1


def test_stop_ignores_skip_and_continue(cfgs) -> None:
    """If the operator stopped, the next hole is not visited.

    `skip_and_continue` is the right default in industry (one hole failing is normal),
    but an operator stop is not a fault but a decision, and applying it to that would
    leave the key without meaning.
    """
    arm = SlowArm(step_count=3)
    gate = ScriptedGate(decisions=[Decision.STOP])
    targets = [FakeTarget("d1", _target_pose(0.55)), FakeTarget("d2", _target_pose(0.56))]

    result = tour_targets(
        _cell(arm, cfgs, gate), targets, TOUCH_CFG, ON_ERROR_SKIP
    )

    assert not result.success
    assert result.reason == results.REASON_OPERATOR_STOPPED
    # The second hole was never attempted.
    assert len(result.touches) == 1


def test_stopped_touch_retracts_to_safe_height(cfgs) -> None:
    """The tip is not left inside the hole; the existing error path already does that."""
    arm = SlowArm(step_count=4)
    # Approach complete, stop during the descent.
    gate = ScriptedGate(
        decisions=[Decision.CONTINUE, Decision.CONTINUE, Decision.CONTINUE, Decision.STOP]
    )
    cell = _cell(arm, cfgs, gate)
    result = touch(cell, "d1", _target_pose(), TOUCH_CFG)

    assert not result.success
    assert result.reason == results.REASON_OPERATOR_STOPPED

    # The last command is a motion pulling the arm up. The comparison is in the
    # base frame: that is the frame of poses sent to the arm (skills/cell.py), and
    # since the base is mounted on the work surface, comparing with a world number
    # would produce a silent shift of 0.30 m.
    hole_mouth_in_base_z = cell.world_to_base(_target_pose()).position_m[2]
    last_targets = [target for _, target in arm.commands if target is not None]
    assert last_targets[-1].position_m[2] > hole_mouth_in_base_z
    assert last_targets[-1].position_m[2] == pytest.approx(
        hole_mouth_in_base_z + TOUCH_CFG["approach_height_m"]
    )


def test_stop_during_dwell_leaves_no_tool_in_hole(cfgs) -> None:
    """Stopped with the tip inside the plate, the arm is still pulled out.

    This path was found on 2026-09-06 while trying with the real driver: by the
    comment the code should have pulled the arm to a safe height, but it did not; the
    tool stayed in the hole. Left like that, the next round would start from there and
    a single stop would take the whole cycle with it (the reason in the `touch`
    docstring).

    The other stop tests could not see this path: `contact_dwell_s` is zero there and
    the waiting loop is never entered.
    """
    arm = SlowArm(step_count=3)
    touch_cfg = dict(TOUCH_CFG, contact_dwell_s=0.5, descent_depth_m=0.004)
    # Approach consumes 2 polls and descent 2; the fifth is in the contact wait.
    gate = ScriptedGate(decisions=[Decision.CONTINUE] * 4 + [Decision.STOP])
    cell = _cell(arm, cfgs, gate)

    result = touch(cell, "d1", _target_pose(), touch_cfg)

    assert not result.success
    assert result.reason == results.REASON_OPERATOR_STOPPED

    hole_mouth_in_base_z = cell.world_to_base(_target_pose()).position_m[2]
    descent_z = hole_mouth_in_base_z - touch_cfg["descent_depth_m"]
    last_targets = [target for _, target in arm.commands if target is not None]
    assert last_targets[-1].position_m[2] > descent_z, "the tool was left in the hole"
    assert last_targets[-1].position_m[2] == pytest.approx(
        hole_mouth_in_base_z + touch_cfg["approach_height_m"]
    )


# --- the answer of the automatic gate -----------------------------------


def test_auto_gate_gives_configured_answer() -> None:
    from skills import gate as gate_module

    automatic = gate_module.from_settings({"scenario": {"auto_answer": ANSWER_STOP}})
    assert automatic.ask(Question(reason="ik_unsolvable")).choice == ANSWER_STOP


def test_auto_gate_default_is_current_behaviour() -> None:
    """`skip` if the recipe does not say: adding the gate must not change behaviour silently."""
    from skills import gate as gate_module

    assert (
        gate_module.from_settings(None).ask(Question(reason="ik_unsolvable")).choice == ANSWER_SKIP
    )
    assert gate_module.from_settings({}).ask(Question(reason="ik_unsolvable")).choice == ANSWER_SKIP


def test_unknown_auto_answer_rejected() -> None:
    with pytest.raises(ValueError):
        AutoGate("unknown_answer")


# --- error classes (PROJECT.md §4) ----------------------------------------


class DroppingArm(SlowArm):
    """An arm failing on every touch, for testing the classification paths.

    Unsolvable IK is an exception the driver raises; instead of setting the state to
    ERROR here, we imitate the real path so that `go()` translates the reason itself.
    """

    def __init__(self, drop_total: int = 999) -> None:
        super().__init__(step_count=1)
        self._drop_total = drop_total
        self.fall = 0

    def move_to_pose(self, target, speed_scale=None) -> None:
        if self.fall < self._drop_total:
            self.fall += 1
            self.commands.append(("move_pose", target))
            raise IKUnsolvable("test")
        super().move_to_pose(target, speed_scale)


def _classes(**record) -> ErrorClasses:
    return ErrorClasses.from_settings({"scenario": record})


def test_intervention_class_asks_operator(cfgs) -> None:
    gate = ScriptedGate(answers=[ANSWER_SKIP])
    cell = _cell(DroppingArm(), cfgs, gate)
    targets = [FakeTarget("d1", _target_pose())]

    tour_targets(
        cell, targets, TOUCH_CFG, ON_ERROR_SKIP,
        _classes(error_classes={"intervention": ["ik_unsolvable"]}),
    )

    assert len(gate.asked_items) == 1
    assert gate.asked_items[0].reason == results.REASON_IK_UNSOLVABLE
    assert gate.asked_items[0].model_name == "d1"


def test_recoverable_class_does_not_ask(cfgs) -> None:
    """Today's behaviour: skip, count, go on; no question."""
    gate = ScriptedGate()
    targets = [FakeTarget("d1", _target_pose()), FakeTarget("d2", _target_pose(0.56))]

    result = tour_targets(
        _cell(DroppingArm(), cfgs, gate), targets, TOUCH_CFG, ON_ERROR_SKIP,
        _classes(error_classes={"recoverable": ["ik_unsolvable"]}),
    )

    assert gate.asked_items == []
    # Both were attempted: skipped and carried on.
    assert len(result.touches) == 2


def test_fatal_class_stops_tour(cfgs) -> None:
    gate = ScriptedGate()
    targets = [FakeTarget("d1", _target_pose()), FakeTarget("d2", _target_pose(0.56))]

    result = tour_targets(
        _cell(DroppingArm(), cfgs, gate), targets, TOUCH_CFG, ON_ERROR_SKIP,
        _classes(error_classes={"fatal": ["ik_unsolvable"]}),
    )

    assert gate.asked_items == []
    assert len(result.touches) == 1


# --- does a fatal error really lock (2026-09-21) -------------------------
#
# `test_fatal_class_stops_tour` (above) only checked that the target loop breaks,
# and that was half of the "stop and lock" of §4. The other half was cut off: the
# round moved the arm with `return_to_start_after_round` and returned
# `completed=True`, and the panel entered the next round.


def _fatal_round(monkeypatch, cfgs, reason=results.REASON_DRIVER_ERROR):
    """Runs `run_one_round` with a tour that ends fatally.

    Scan and tour are faked: what is tested is not vision but the decision of the
    cycle. Returning to start is faked too, so that "did it move" can be asked: no
    command going to the arm after a fatal error is the real safety requirement.
    """
    from skills import cycle as cycle_module

    returned = {"call": 0}

    def fake_scan(cell, step):
        return results.ScanResult(
            success=True, reason=results.REASON_OK,
            targets=(FakeTarget("d1", _target_pose()),),
        )

    def fake_tour(*args, **kwargs):
        return results.TourResult(
            success=False, reason=reason, touches=(), failed_count=1
        )

    def fake_return(cell):
        returned["call"] += 1
        return results.REASON_OK

    monkeypatch.setattr(cycle_module.scan_skill, "scan_part", fake_scan)
    monkeypatch.setattr(cycle_module, "tour_targets", fake_tour)
    monkeypatch.setattr(
        cycle_module.scan_skill, "return_to_start", fake_return
    )

    scenario_cfg = settings.load("scenarios/hole_tour.yaml")
    scenario_cfg["scenario"]["error_classes"] = {"fatal": [reason]}

    outcome = cycle_module.run_one_round(_cell(SlowArm(), cfgs), scenario_cfg)
    return outcome, returned


def test_fatal_error_cuts_round_and_marks_it(monkeypatch, cfgs) -> None:
    """The round must end fatally: completed=False and fatal=True."""
    outcome, _ = _fatal_round(monkeypatch, cfgs)

    assert outcome.fatal is True, "the fatal flag was not set"
    assert outcome.completed is False, "a round that ended fatally counted as completed"
    assert outcome.reason == results.REASON_DRIVER_ERROR


def test_no_command_to_arm_after_fatal_error(monkeypatch, cfgs) -> None:
    """The real safety requirement: after a fatal error there is no return to start.

    Returning is a motion, and "communication lost" means exactly "do not command this
    arm any more". In the old code this return was run.
    """
    _, returned = _fatal_round(monkeypatch, cfgs)

    assert returned["call"] == 0, (
        f"returned to start after a fatal error ({returned['call']} times)"
    )


def test_non_fatal_error_round_finishes_normally(monkeypatch, cfgs) -> None:
    """Locking is specific to the fatal class: a recoverable error does not cut the round.

    Without this test, "lock on every error" would give the same result and the cycle
    would stop at the first skipped hole.
    """
    from skills import cycle as cycle_module

    outcome, returned = _fatal_round(
        monkeypatch, cfgs, reason=results.REASON_IK_UNSOLVABLE
    )
    # The reason was put in the 'fatal' list; to make it recoverable we empty the
    # classification and run again.
    scenario_cfg = settings.load("scenarios/hole_tour.yaml")
    scenario_cfg["scenario"]["error_classes"] = {"recoverable": ["ik_unsolvable"]}
    outcome = cycle_module.run_one_round(_cell(SlowArm(), cfgs), scenario_cfg)

    assert outcome.fatal is False
    assert outcome.completed is True, "a recoverable error must not cut the round"


def test_session_can_go_from_ready_to_error() -> None:
    """The missing READY -> ERROR masked the original error.

    When a round ends the session goes to READY; if a `DriverError` falls after that,
    `app/panel.py` wants to go to ERROR, and the old table did not have this
    transition: the operator saw `InvalidTransition` instead of the real cause.

    The promise to lock is kept by restricting the way out of ERROR, not the way in; so
    the way out is tested here too.
    """
    from app.session import InvalidTransition, Session, SessionState

    session = Session()
    session.transition(SessionState.CALIBRATION)
    session.transition(SessionState.READY)
    session.transition(SessionState.ERROR, "could not write the screen")
    assert session.state is SessionState.ERROR
    assert session.reason == "could not write the screen"

    with pytest.raises(InvalidTransition):
        session.transition(SessionState.READY)


def test_retry_answer_retries_with_a_limit(cfgs) -> None:
    """Unlimited retries would mean one hole holding up the whole cycle."""
    arm = DroppingArm()
    gate = ScriptedGate(answers=[ANSWER_RETRY] * 10)

    tour_targets(
        _cell(arm, cfgs, gate), [FakeTarget("d1", _target_pose())],
        TOUCH_CFG, ON_ERROR_SKIP,
        _classes(error_classes={"intervention": ["ik_unsolvable"]}, max_retries=2),
    )

    # First attempt + two retries = three touch attempts.
    assert len(gate.asked_items) == 3


def test_end_round_answer_skips_next_hole(cfgs) -> None:
    gate = ScriptedGate(answers=[ANSWER_END_ROUND])
    targets = [FakeTarget("d1", _target_pose()), FakeTarget("d2", _target_pose(0.56))]

    result = tour_targets(
        _cell(DroppingArm(), cfgs, gate), targets, TOUCH_CFG, ON_ERROR_SKIP,
        _classes(error_classes={"intervention": ["ik_unsolvable"]}),
    )

    assert len(result.touches) == 1


def test_without_classification_current_behaviour(cfgs) -> None:
    """Without `error_classes` every reason is recoverable: exactly as before phase 11."""
    gate = ScriptedGate()
    targets = [FakeTarget("d1", _target_pose()), FakeTarget("d2", _target_pose(0.56))]

    result = tour_targets(
        _cell(DroppingArm(), cfgs, gate), targets, TOUCH_CFG, ON_ERROR_SKIP
    )

    assert gate.asked_items == []
    assert len(result.touches) == 2


def test_undefined_reason_counts_as_recoverable() -> None:
    classes = _classes(error_classes={"intervention": ["ik_unsolvable"]})
    assert classes.category("a_reason_added_today") == CLASS_RECOVERABLE


def test_recipe_classification_matches_real_reasons() -> None:
    """Does every reason written in the recipe really exist in the code.

    A typo would silently fall into the recoverable class: a recipe saying
    `ik_unsolvablee` produces a cell in which the operator is never asked, and nothing
    reports it.
    """
    scenario_cfg = settings.load("scenarios/hole_tour.yaml")
    classes = ErrorClasses.from_settings(scenario_cfg)
    known = {
        value for name, value in vars(results).items()
        if name.startswith("REASON_") and isinstance(value, str)
    }
    known |= {
        value for name, value in vars(targets_module).items()
        if name.startswith("REASON_") and isinstance(value, str)
    }
    undefined = sorted(set(classes.match) - known)
    assert undefined == [], f"the recipe has reason(s) not in the code: {undefined}"


# --- session state machine (PROJECT.md §4) --------------------------------


def test_session_starts_closed() -> None:
    assert Session().state is SessionState.OFF


def test_session_normal_flow() -> None:
    session = Session()
    for target in (
        SessionState.CALIBRATION, SessionState.READY, SessionState.RUNNING,
        SessionState.STOPPED, SessionState.RUNNING, SessionState.READY,
    ):
        session.transition(target)
    assert session.state is SessionState.READY


def test_forbidden_transition_rejected() -> None:
    """Silently ignored, the panel would show a state that does not exist."""
    session = Session()
    with pytest.raises(InvalidTransition):
        session.transition(SessionState.RUNNING)
    assert session.state is SessionState.OFF


def test_error_exits_only_to_closed() -> None:
    """§4 says 'stop and lock' for a fatal error."""
    session = Session()
    session.transition(SessionState.CALIBRATION)
    session.transition(SessionState.ERROR, "driver_error")
    assert not session.can_transition(SessionState.READY)
    assert not session.can_transition(SessionState.RUNNING)
    assert session.can_transition(SessionState.OFF)


def test_emergency_stop_is_no_transition_target() -> None:
    """The emergency stop is hardware (§5, §13); software cannot switch into it.

    The operator's stop key leads to STOPPED. If this distinction is lost, the panel
    shows a hardware protection that does not exist as if it did.
    """
    session = Session()
    for state in SessionState:
        if state is SessionState.EMERGENCY_STOP:
            continue
        new = Session()
        new._state = state  # noqa: SLF001 - the transition table itself is what is tested
        assert not new.can_transition(SessionState.EMERGENCY_STOP), state
    assert session.state is SessionState.OFF


def test_session_line_carries_reason() -> None:
    session = Session()
    session.transition(SessionState.CALIBRATION)
    session.transition(SessionState.ERROR, "no_reference")
    assert "no_reference" in session.row()


# --- calibration check (PROJECT.md §9) ------------------------------------


def test_no_reference_never_says_passed(monkeypatch) -> None:
    """Counting an uncalibrated cell as calibrated is worse than not measuring at all."""
    monkeypatch.setattr(calibration, "read_check_reference", lambda: None)
    cell_cfg = settings.load("cell.yaml")

    result = calibration_check.check(None, None, cell_cfg)

    assert result.state == calibration_check.STATUS_NO_REFERENCE
    assert not result.passed


def test_no_hand_eye_file_never_says_passed(monkeypatch) -> None:
    """With the middle of the chain missing there is no fallback to the design value."""
    monkeypatch.setattr(calibration, "read_hand_eye", lambda: None)
    cell_cfg = settings.load("cell.yaml")
    reference = {"hand_eye_residual_m": 0.001, "poses": []}

    result = calibration_check.check(None, None, cell_cfg, reference)

    assert not result.passed


def _run_check(monkeypatch, errors_m, threshold_factor=3.0, residual_m=0.001):
    """Fakes the measurement chain and runs the check, without opening a simulator.

    The only thing faked is `_CheckContext.measure`: driving the arm, camera and
    solvePnP. The rest (threshold computation, minimum poses, budget) is real code.
    """
    cell_cfg = settings.load("cell.yaml")
    cell_cfg["calibration"]["check"]["threshold_factor"] = threshold_factor

    reference_pose = Pose(position_m=(0.2, 0.0, 0.3), orientation_quat=(0.0, 0.0, 0.0, 1.0))
    reference = {
        "hand_eye_residual_m": residual_m,
        "poses": [
            {"camera_pose_in_world": reference_pose, "marker_pose_in_world": reference_pose}
            for _ in errors_m
        ],
    }

    ordered = iter(errors_m)
    monkeypatch.setattr(calibration, "read_hand_eye", lambda: reference_pose)
    def _fake_build(cls, *a, **k):
        context = cls.__new__(cls)
        # The real setup fills this with the calibration target; the test has no scene.
        # Not softened with getattr: if the field is missing there must be an
        # AttributeError, otherwise a real setup error would pass silently.
        context._target = None
        return context

    monkeypatch.setattr(
        calibration_check._CheckContext, "setup", classmethod(_fake_build)
    )
    monkeypatch.setattr(
        calibration_check._CheckContext, "measure",
        lambda self, pose: (
            None if (deviation := next(ordered)) is None
            else Pose(
                position_m=(reference_pose.position_m[0] + deviation, 0.0, 0.3),
                orientation_quat=(0.0, 0.0, 0.0, 1.0),
            )
        ),
    )

    class FixedArm:
        def get_state(self):
            from driver.base import RobotState

            return RobotState((), (), reference_pose, reference_pose, StatusCode.READY, 0.0)

    return calibration_check.check(FixedArm(), None, cell_cfg, reference)


def test_shift_below_threshold_passes(monkeypatch) -> None:
    # Threshold = 1000 * 0.001 * 3.0 = 3.0 mm
    result = _run_check(monkeypatch, [0.001, 0.0012, 0.0009, 0.001])
    assert result.passed
    assert result.worst_mm == pytest.approx(1.2, abs=1e-3)
    assert result.threshold_mm == pytest.approx(3.0)


def test_shift_above_threshold_fails_check(monkeypatch) -> None:
    result = _run_check(monkeypatch, [0.001, 0.005, 0.001, 0.001])
    assert result.state == calibration_check.STATUS_ERROR_GREW
    assert not result.passed


def test_threshold_derived_from_reference_residual(monkeypatch) -> None:
    """The threshold is not a made up number but a multiple of the calibration's own noise."""
    result = _run_check(monkeypatch, [0.001] * 4, threshold_factor=2.0, residual_m=0.0007)
    assert result.threshold_mm == pytest.approx(1.4, abs=1e-3)


def test_marker_not_seen_enough_says_could_not_measure(monkeypatch) -> None:
    """Not being able to see any of them means not "no error" but "no measurement"."""
    result = _run_check(monkeypatch, [None, None, None, 0.001])
    assert result.state == calibration_check.STATUS_MARKER_NOT_SEEN
    assert not result.passed
    assert result.measured_pose == 1


def test_check_poses_chosen_evenly() -> None:
    """Taking the first N would have them all come from the same azimuth region."""
    cell_cfg = settings.load("cell.yaml")
    poses = calibration_check.check_poses(cell_cfg)
    requested = int(settings.get(cell_cfg, "calibration.check.pose_count"))
    assert len(poses) == requested

    calib_cfg = settings.get(cell_cfg, "calibration.intrinsics")
    board = Pose.from_rpy(
        settings.get(calib_cfg, "pose_in_world.position_m"),
        settings.get(calib_cfg, "pose_in_world.rpy_rad"),
    )
    all_items = calibrate_intrinsics.camera_poses(calib_cfg, board, cell_cfg)
    # The chosen ones must not be piled up at the head of the list.
    assert poses[-1] in all_items[len(all_items) // 2:]


# --- key translation and throttling of the cv2 gate ---------------------


def _cv_gate(monkeypatch, keys_map, interval_s=0.0):
    """Builds a CvGate without opening a window; cv2.waitKey is faked."""
    from app import panel as panel_module

    return panel_module.CvGate(keys_map, interval_s, lambda *a, **k: None)


def test_keys_read_from_config() -> None:
    """There must be no key constant in code: the keys are in config/cell.yaml."""
    source = (_REPO_ROOT / "app" / "panel.py").read_text(encoding="utf-8")
    cell_cfg = settings.load("cell.yaml")
    record = settings.get(cell_cfg, "operator.keys")

    for name in ("start", "pause", "stop", "resume", "quit"):
        assert name in record, name
    # The key letters must not appear in the source.
    for letter in ("ord(\'d\')", "ord(\'c\')", "ord(\'q\')"):
        assert letter not in source, letter


def test_stop_key_gives_stop_decision(monkeypatch) -> None:
    gate = _cv_gate(monkeypatch, {
        "quit": set(), "stop": {ord("d")}, "pause": set(), "resume": set(),
    })
    assert gate._key_to_decision(ord("d"), arm_stopped=False) is Decision.STOP
    assert not gate.exit_requested


def test_pause_key_gives_pause_decision(monkeypatch) -> None:
    gate = _cv_gate(monkeypatch, {
        "quit": set(), "stop": set(), "pause": {32}, "resume": set(),
    })
    assert gate._key_to_decision(32, arm_stopped=False) is Decision.PAUSE


def test_exit_key_stops_and_flags(monkeypatch) -> None:
    """Quit must end the session on top of stopping."""
    gate = _cv_gate(monkeypatch, {
        "quit": {ord("q")}, "stop": set(), "pause": set(), "resume": set(),
    })
    assert gate._key_to_decision(ord("q"), arm_stopped=False) is Decision.STOP
    assert gate.exit_requested


def test_no_key_no_decision(monkeypatch) -> None:
    """The translation must be able to say "no decision", not CONTINUE.

    Until 2026-09-21 this test, under the name "an unknown key says continue", pinned
    exactly the opposite: "255 must be CONTINUE". Its reason (otherwise the arm never
    moves) was right while the arm was moving; the error was that the default also
    applied with the arm stopped, which is how pausing stopped working. The contract is
    now at the right layer: the translation says `None` and the context decides.
    """
    gate = _cv_gate(monkeypatch, {
        "quit": {ord("q")}, "stop": {ord("d")}, "pause": {32}, "resume": {ord("c")},
    })
    assert gate._key_to_decision(255, arm_stopped=False) is None
    assert gate._key_to_decision(255, arm_stopped=True) is None


# --- does wait_to_resume really block (2026-09-21) -----------------------
#
# These tests imitate the real behaviour of `cv2.waitKey`: with no key pressed it
# returns -1. The code turns that into 255 with `& 0xFF`. The hole had stayed hidden
# because the panel tests always used `ScriptedGate` (the fake gate) and the real
# `CvGate.wait_to_resume` had never been run; the fake gate never produced the "no
# key pressed" case either.


def _waitkey_sequence(monkeypatch, return_values):
    """Fakes cv2.waitKey to return the given sequence.

    When the sequence ends it keeps returning -1 (real cv2: no key). The number of
    calls is kept too; "did it block" can only be answered with it.
    """
    from app import panel as panel_module

    state = {"order": 0, "call": 0}

    def fake_waitkey(delay_ms):
        state["call"] += 1
        i = state["order"]
        state["order"] += 1
        return return_values[i] if i < len(return_values) else -1

    monkeypatch.setattr(panel_module.cv2, "waitKey", fake_waitkey)
    return state


def test_wait_to_resume_blocks_until_key(monkeypatch) -> None:
    """The real regression test: it must not leave while there is no key.

    Before 2026-09-21 this loop left on the first turn (255 -> CONTINUE) and the
    operator's pause turned back into resume by itself ~30 ms later. Here waitKey
    first returns -1 (no key) five times; the function must wait through all five and
    say CONTINUE only when the resume key arrives.
    """
    keys_map = {
        "quit": {ord("q")}, "stop": {ord("d")},
        "pause": {32}, "resume": {ord("c")},
    }
    gate = _cv_gate(monkeypatch, keys_map)
    state = _waitkey_sequence(monkeypatch, [-1, -1, -1, -1, -1, ord("c")])

    assert gate.wait_to_resume() is Decision.CONTINUE
    assert state["call"] == 6, (
        f"did not wait with no key: waitKey called {state['call']} times"
    )


def test_wait_to_resume_ignores_undefined_key(monkeypatch) -> None:
    """Hitting a random key in a panic does not mean "go on".

    The old translation said CONTINUE for every key it did not know; an operator
    bumping the keyboard while looking at the arm would set it moving. Here STOP comes
    after three undefined keys.
    """
    keys_map = {
        "quit": {ord("q")}, "stop": {ord("d")},
        "pause": {32}, "resume": {ord("c")},
    }
    gate = _cv_gate(monkeypatch, keys_map)
    state = _waitkey_sequence(
        monkeypatch, [ord("x"), ord("z"), ord("1"), ord("d")]
    )

    assert gate.wait_to_resume() is Decision.STOP
    assert state["call"] == 4


def test_wait_to_resume_does_not_treat_pause_as_resume(monkeypatch) -> None:
    """Pausing an already paused arm means keeping on waiting.

    If pause and resume are bound to separate keys (space not a toggle), pressing the
    pause key cannot be a reason to leave.
    """
    keys_map = {
        "quit": {ord("q")}, "stop": {ord("d")},
        "pause": {ord("p")}, "resume": {ord("c")},
    }
    gate = _cv_gate(monkeypatch, keys_map)
    state = _waitkey_sequence(monkeypatch, [ord("p"), ord("p"), ord("c")])

    assert gate.wait_to_resume() is Decision.CONTINUE
    assert state["call"] == 3


def test_space_pauses_when_moving_resumes_when_stopped(monkeypatch) -> None:
    """The toggle intent is tested with the real settings.

    config/cell.yaml puts space in both the `pause` and the `resume` list. In the old
    code, because of the order, space always paused; the space in the `resume` list was
    never seen and the operator could not resume the paused arm with space. The keys
    are not written by hand here but read from settings.
    """
    from app import panel as panel_module

    record = settings.get(settings.load("cell.yaml"), "operator.keys")
    keys_map = {
        name: panel_module._key_codes(record[name])
        for name in ("start", "pause", "stop", "resume", "quit")
    }
    clearance = panel_module._SPECIAL_KEYS["space"]
    assert clearance in keys_map["pause"] and clearance in keys_map["resume"], (
        "the settings do not describe the key as an on/off toggle; this test checks that intent"
    )

    gate = _cv_gate(monkeypatch, keys_map)
    assert gate._key_to_decision(clearance, arm_stopped=False) is Decision.PAUSE
    assert gate._key_to_decision(clearance, arm_stopped=True) is Decision.CONTINUE


def test_stop_and_exit_valid_in_both_contexts(monkeypatch) -> None:
    """When the operator says "stop", no match may override it."""
    keys_map = {
        "quit": {ord("q")}, "stop": {ord("d")},
        "pause": {32}, "resume": {ord("c")},
    }
    for halted in (False, True):
        gate = _cv_gate(monkeypatch, keys_map)
        assert gate._key_to_decision(ord("d"), arm_stopped=halted) is Decision.STOP
        assert gate._key_to_decision(ord("q"), arm_stopped=halted) is Decision.STOP
        assert gate.exit_requested


def test_poll_without_key_says_continue(monkeypatch) -> None:
    """The contract of poll() has not changed: while the arm moves, silence means continue.

    The fix must not break this side, or the arm would never move. waitKey returns -1
    here like real cv2.
    """
    keys_map = {
        "quit": {ord("q")}, "stop": {ord("d")},
        "pause": {32}, "resume": {ord("c")},
    }
    gate = _cv_gate(monkeypatch, keys_map)
    _waitkey_sequence(monkeypatch, [-1])

    assert gate.poll() is Decision.CONTINUE


def test_polling_is_throttled(monkeypatch) -> None:
    """cv2.waitKey must not be called before the interval has passed.

    Without throttling it would dominate the cycle time: waitKey(1) is ~1 ms per call
    and the gate is polled 1370 times per round (measured).
    """
    from app import panel as panel_module

    counter = {"n": 0}

    def _fake_waitkey(_):
        counter["n"] += 1
        return 255

    # The clock is faked too: a test depending on the real monotonic() would depend
    # on how long the machine has been on (the first poll could give
    # `now - 0.0 < interval`) and would sometimes pass and sometimes fail.
    clock = {"t": 1000.0}
    monkeypatch.setattr(panel_module.cv2, "waitKey", _fake_waitkey)
    monkeypatch.setattr(panel_module.time, "monotonic", lambda: clock["t"])
    gate = _cv_gate(monkeypatch, {
        "quit": set(), "stop": set(), "pause": set(), "resume": set(),
    }, interval_s=0.05)

    for _ in range(50):
        assert gate.poll() is Decision.CONTINUE
    assert counter["n"] == 1, "waitKey was called before the interval elapsed"

    clock["t"] += 0.06
    gate.poll()
    assert counter["n"] == 2, "not polled after the interval elapsed"


def test_polling_also_refreshes_screen(monkeypatch) -> None:
    """`poll()` must refresh the screen before waitKey.

    A requirement, not decoration: `cv2.waitKey` only catches keys while a window is
    open. Without the refresh the window would not open until the first round ended and
    the arm could not be stopped during that round, the opposite of the safety
    requirement of phase 11.

    Only the status panel is refreshed: drawing the panel takes 0.66 ms, grabbing a
    camera frame 565 ms (measured).
    """
    from app import panel as panel_module

    calls = []
    clock = {"t": 1000.0}
    monkeypatch.setattr(panel_module.cv2, "waitKey", lambda _: calls.append("waitKey") or 255)
    monkeypatch.setattr(panel_module.time, "monotonic", lambda: clock["t"])

    gate = panel_module.CvGate(
        {"quit": set(), "stop": set(), "pause": set(), "resume": set()},
        0.05,
        lambda *a, **k: calls.append("draw"),
    )

    gate.poll()
    assert calls == ["draw", "waitKey"], calls

    # Before the throttle interval passes there is neither drawing nor waitKey.
    gate.poll()
    assert calls == ["draw", "waitKey"], calls


def test_panel_opens_window_before_cycle() -> None:
    """The window must be opened inside `run()`, before the round loop."""
    source = (_REPO_ROOT / "app" / "panel.py").read_text(encoding="utf-8")
    open_page = source.index("self._open_window()")
    rounds = source.index("self._run_rounds()")
    assert open_page < rounds, "the window opens after the first round"


# --- teach key (phase 17 step 4) -----------------------------------------
#
# Again no window is opened: `cv2.waitKey` is scripted and what is tested is what the
# key does in which state.


def _key_table() -> dict:
    record = settings.get(settings.load("cell.yaml"), "operator.keys")
    from app.panel import _key_codes

    return {name: _key_codes(record[name]) for name in record}


def _build_gate(monkeypatch, key_sequence, teach_part):
    from app import panel as panel_module

    order = iter(key_sequence)
    monkeypatch.setattr(panel_module.cv2, "waitKey", lambda _duration: next(order))
    monkeypatch.setattr(panel_module.cv2, "destroyAllWindows", lambda: None)
    return panel_module.CvGate(
        _key_table(), 0.0, lambda *args, **kwargs: None, teach_part=teach_part
    )


def test_teach_key_opens_window_when_stopped(monkeypatch) -> None:
    """In STOPPED, 't' opens teaching and then the waiting goes on.

    It is critical that the key counts as neither resume nor stop: if it did, the arm
    would start moving by itself when the operator closed the window.
    """
    opened = []
    # The -1 in the sequence: the `cv2.waitKey(1)` refresh after the window closed.
    # In reality it returns no key; it has to be consumed here too so the count does
    # not slip.
    gate = _build_gate(
        monkeypatch, [ord("t"), -1, ord("c")], lambda: opened.append(True)
    )
    assert gate.wait_to_resume() is Decision.CONTINUE
    assert opened == [True], "the teaching window did not open"


def test_teach_key_ignored_mid_cycle(monkeypatch) -> None:
    """On the polling path 't' does nothing.

    `poll()` is called while the arm is moving. If a window opened there, the operator
    would look at the screen without seeing the arm while the arm carried on with its
    motion by itself, the opposite of the safety requirement of phase 11.
    """
    opened = []
    gate = _build_gate(monkeypatch, [ord("t")], lambda: opened.append(True))
    assert gate.poll() is Decision.CONTINUE
    assert opened == [], "the teaching window opened in the middle of a cycle"


def test_teach_key_dead_without_gate(monkeypatch) -> None:
    """Without the callback (headless run) 't' is an ordinary key."""
    gate = _build_gate(monkeypatch, [ord("t"), ord("c")], None)
    assert gate.wait_to_resume() is Decision.CONTINUE


def test_operator_keys_do_not_conflict() -> None:
    """The same key code must not be assigned to two actions.

    With a clash, behaviour would depend on the order of checks in `_key_to_decision`,
    which someone looking at the settings file cannot see. 'resume' and 'pause' share
    space and that is deliberate (space is a toggle), so pairs are what is looked at.
    """
    table = _key_table()
    expected_overlap = {frozenset({"resume", "pause"})}
    names = sorted(table)
    for order, name in enumerate(names):
        for other in names[order + 1 :]:
            shared = table[name] & table[other]
            if shared and frozenset({name, other}) not in expected_overlap:
                raise AssertionError(
                    f"{name} and {other} share a key code: {shared}"
                )


# --- the retry of the recoverable class (§4, 2026-09-09) -----------------
#
# Since 2026-08-17 the document had said "retry, skip"; the code only had "skip". The
# difference does not show in simulation: sim is deterministic, the second attempt is
# a copy of the first and never recovers. So its correctness is pinned by a test, not
# by measurement: the arm fails on the first descent and succeeds on the second.


def test_recoverable_class_retries_and_succeeds(cfgs) -> None:
    """A transient error succeeds on the second attempt: the reason the feature exists.

    On a real arm most recoverable errors are transient: posture sway, vibration not yet
    damped, a slightly shifted part. Skipping without retrying loses that hole for
    nothing.
    """
    gate = ScriptedGate()
    arm = DroppingArm(drop_total=1)
    result = tour_targets(
        _cell(arm, cfgs, gate), [FakeTarget("d1", _target_pose())],
        TOUCH_CFG, ON_ERROR_SKIP,
        _classes(
            error_classes={"recoverable": ["ik_unsolvable"]},
            max_auto_attempts=1,
        ),
    )

    assert arm.fall == 1, "should have failed once"
    assert result.touches[-1].success, "the second attempt should have succeeded"
    assert result.failed_count == 0
    assert gate.asked_items == [], "the operator is not asked for the recoverable class"


def test_auto_retry_count_limited_by_recipe(cfgs) -> None:
    """When the allowance runs out it is skipped. Unlimited, one hole would hold up the whole cycle.
    """
    arm = DroppingArm()  # always fails
    result = tour_targets(
        _cell(arm, cfgs, ScriptedGate()), [FakeTarget("d1", _target_pose())],
        TOUCH_CFG, ON_ERROR_SKIP,
        _classes(
            error_classes={"recoverable": ["ik_unsolvable"]},
            max_auto_attempts=1,
        ),
    )

    assert arm.fall == 2, f"expected 1 attempt + 1 retry, got {arm.fall}"
    assert result.failed_count == 1


def test_zero_auto_retry_is_current_behaviour(cfgs) -> None:
    """With the count at 0 behaviour is exactly as before 2026-09-09: one attempt.

    Staying comparable with the old measurements of §3 depends on this; calls without a
    recipe (tests, direct use of a skill) go this way.
    """
    arm = DroppingArm()
    tour_targets(
        _cell(arm, cfgs, ScriptedGate()), [FakeTarget("d1", _target_pose())],
        TOUCH_CFG, ON_ERROR_SKIP,
        _classes(error_classes={"recoverable": ["ik_unsolvable"]}),
    )
    assert arm.fall == 1
    assert ErrorClasses({}).max_auto_attempts == 0


def test_two_retry_counters_use_separate_budgets(cfgs) -> None:
    """Automatic retry does not use up the operator's "try again".

    If they shared it, the machine would have consumed the allowance of the human who
    looks at the cell and decides. In the intervention class automatic retry never
    comes into play.
    """
    gate = ScriptedGate(answers=[ANSWER_RETRY, ANSWER_SKIP])
    arm = DroppingArm()
    tour_targets(
        _cell(arm, cfgs, gate), [FakeTarget("d1", _target_pose())],
        TOUCH_CFG, ON_ERROR_SKIP,
        _classes(
            error_classes={"intervention": ["ik_unsolvable"]},
            max_retries=2,
            max_auto_attempts=1,
        ),
    )
    # The operator said "retry" once: 2 attempts. Automatic retry was not used at
    # all in the intervention class, otherwise it would be 3.
    assert arm.fall == 2
    assert len(gate.asked_items) == 2


def test_recipe_asks_for_retry_on_recoverable_class() -> None:
    """The shipped scenario must really have switched on the "retry" of §4.

    If it stayed 0 in settings, the code would be written but the behaviour unchanged.
    """
    recipe = settings.load("scenarios/hole_tour.yaml")
    classes = ErrorClasses.from_settings(recipe)
    assert classes.max_auto_attempts >= 1
    assert classes.max_auto_attempts == int(
        settings.get(recipe, "scenario.max_auto_attempts")
    )


# --- FlagGate (phase 18 PR 5) --------------------------------------------
#
# The teaching measurement runs in a separate process, and there is no window there to
# read keys. This gate turns an event in the main process into the contract of the
# skill layer.


def test_flag_gate_without_flag_says_continue() -> None:
    assert FlagGate(lambda: False).poll() is Decision.CONTINUE


def test_flag_gate_says_stop_when_flag_set() -> None:
    assert FlagGate(lambda: True).poll() is Decision.STOP


def test_flag_gate_reads_flag_on_every_poll() -> None:
    """The state is not copied: the flag must be able to rise in the middle of a measurement.

    If the gate read it once in `__init__`, the operator's button would never work: the
    gate is built when the measurement starts and the flag rises later.
    """
    stopped = {"yes": False}
    gate = FlagGate(lambda: stopped["yes"])

    assert gate.poll() is Decision.CONTINUE
    stopped["yes"] = True
    assert gate.poll() is Decision.STOP


def test_flag_gate_wait_says_stop_without_blocking() -> None:
    """In the child there is no channel to get an answer from the operator; waiting means freezing.

    Returning CONTINUE would be worse: after the arm was stopped, the motion would be
    commanded again, so the button the operator pressed would restart the arm
    (skills/motion.py).
    """
    assert FlagGate(lambda: True).wait_to_resume() is Decision.STOP
    assert FlagGate(lambda: False).wait_to_resume() is Decision.STOP


def test_flag_gate_stops_on_intervention_question() -> None:
    """Saying "retry" on a channel with no operator builds a loop nobody watches."""
    assert FlagGate(lambda: True).ask(Question(reason="ik_unsolvable")).choice == ANSWER_STOP


def test_flag_gate_implements_operator_gate_contract() -> None:
    assert isinstance(FlagGate(lambda: False), OperatorGate)


# --- ChannelGate: a gate crossing the process boundary both ways (phase 19) ---
#
# `FlagGate` is one way and its docstring names the limit: in the child process there
# is no channel to get an answer from the operator, so `wait_to_resume()` and `ask()`
# return STOP unconditionally. The Qt panel moves the cycle into a separate process
# (PyBullet does not release the GIL), and building that channel is the heart of the
# move.
#
# These tests open no process: the channel is duck typed and a plain fake stands in.


class _FakeChannel:
    """Smallest object standing in for `OperatorChannel`: no queue, a list."""

    def __init__(self, answers=()) -> None:
        self.sent_items: list[tuple] = []
        self.finished_items: list[tuple[int, str]] = []
        self._answers = list(answers)
        self.poll_count = 0

    def send_waiting(self, token, options) -> None:
        self.sent_items.append(("waiting", token, options))

    def send_question(self, token, reason, model_name, options) -> None:
        self.sent_items.append(("question", token, reason, model_name, options))

    def receive_answer(self, timeout_s):
        self.poll_count += 1
        return self._answers.pop(0) if self._answers else None

    def waiting_done(self, token, decision) -> None:
        self.finished_items.append((token, decision))


def _channel_gate(channel, stopped=False, paused=None):
    return ChannelGate(
        channel,
        is_stopped=lambda: stopped() if callable(stopped) else stopped,
        poll_interval_s=0.001,
        is_paused=paused,
    )


def test_channel_gate_poll_does_not_touch_queue() -> None:
    """`poll()` is called ~1370 times per round; it must not poll the channel at all."""
    channel = _FakeChannel()
    gate = _channel_gate(channel)
    for _ in range(100):
        assert gate.poll() is Decision.CONTINUE
    assert channel.poll_count == 0
    assert channel.sent_items == []


def test_channel_gate_pause_flag() -> None:
    """Pausing is a separate flag: it produces PAUSE, not STOP."""
    channel = _FakeChannel()
    assert _channel_gate(channel, paused=lambda: True).poll() is Decision.PAUSE
    assert _channel_gate(channel, paused=lambda: False).poll() is Decision.CONTINUE


def test_channel_gate_receives_resume_answer() -> None:
    """What `FlagGate` cannot do: the operator can really say "continue"."""
    channel = _FakeChannel(answers=[(1, "resume")])
    assert _channel_gate(channel).wait_to_resume() is Decision.CONTINUE
    assert channel.sent_items[0][0] == "waiting"
    assert channel.finished_items == [(1, "resume")]


def test_channel_gate_receives_stop_answer() -> None:
    channel = _FakeChannel(answers=[(1, "stop")])
    assert _channel_gate(channel).wait_to_resume() is Decision.STOP


def test_timeout_is_a_heartbeat_not_a_failure() -> None:
    """Rounds without an answer do not end the wait: the operator may be looking at the arm.

    There is no overall deadline: saying "decide within N seconds or the arm goes on"
    would be making a decision that is unsafe in both directions with a number nobody
    measured.
    """
    channel = _FakeChannel(answers=[None, None, None, (1, "resume")])
    assert _channel_gate(channel).wait_to_resume() is Decision.CONTINUE
    assert channel.poll_count == 4


def test_stop_flag_interrupts_wait() -> None:
    """If the window closes no answer will ever come; the flag must cut the wait.

    A bare blocking read would hang here for ever.
    """
    channel = _FakeChannel()  # no answer at all
    state = {"stopped": False}

    def _stopped():
        # The window closes after the first poll.
        if channel.poll_count >= 2:
            state["stopped"] = True
        return state["stopped"]

    gate = ChannelGate(
        channel, is_stopped=_stopped, poll_interval_s=0.001
    )
    assert gate.wait_to_resume() is Decision.STOP
    assert channel.finished_items == [(1, "stop")], "the wait would stay on screen"


def test_already_stopped_never_asks() -> None:
    """Showing a question for a moment to an operator who has already decided is confusing."""
    channel = _FakeChannel()
    assert _channel_gate(channel, stopped=True).wait_to_resume() is Decision.STOP
    assert channel.sent_items == []


def test_stale_answer_dropped_and_logged(caplog) -> None:
    """An answer whose token does not match is not consumed.

    Without a token, an answer clicked for question 1 but arriving late would be
    consumed by question 2. The race is not swallowed silently; it is logged.
    """
    channel = _FakeChannel(answers=[(99, "resume"), (1, "stop")])
    with caplog.at_level("WARNING"):
        decision = _channel_gate(channel).wait_to_resume()
    assert decision is Decision.STOP
    assert "stale_operator_answer" in caplog.text


def test_invalid_choice_not_guessed(caplog) -> None:
    """An answer that is not among the options is thrown away; the loop waits for the right one.

    Saying "surely they meant stop" would attribute to the operator a decision they did
    not make.
    """
    channel = _FakeChannel(answers=[(1, "blue"), (1, "resume")])
    with caplog.at_level("WARNING"):
        decision = _channel_gate(channel).wait_to_resume()
    assert decision is Decision.CONTINUE
    assert "invalid_operator_answer" in caplog.text


def test_ask_offers_intervention_options() -> None:
    """`ask()` now really asks; `FlagGate` stopped unconditionally."""
    channel = _FakeChannel(answers=[(1, ANSWER_RETRY)])
    answer = _channel_gate(channel).ask(Question(reason="ik_unsolvable", model_name="screw_3"))
    assert answer.choice == ANSWER_RETRY
    kind, _, reason, model, options = channel.sent_items[0]
    assert (kind, reason, model) == ("question", "ik_unsolvable", "screw_3")
    assert ANSWER_SKIP in options


def test_ask_returns_stop_when_stopped() -> None:
    """If the window closes during a question, the answer must be `stop`."""
    channel = _FakeChannel()
    answer = _channel_gate(channel, stopped=True).ask(Question(reason="ik_unsolvable"))
    assert answer.choice == ANSWER_STOP


def test_token_increases_on_every_wait() -> None:
    """Successive waits must be distinguishable; the token carries that."""
    channel = _FakeChannel(answers=[(1, "resume"), (2, "resume")])
    gate = _channel_gate(channel)
    gate.wait_to_resume()
    gate.wait_to_resume()
    assert [g[1] for g in channel.sent_items] == [1, 2]


def test_channel_gate_implements_contract() -> None:
    """All three methods are there; the `OperatorGate` abstract class forces it."""
    assert isinstance(_channel_gate(_FakeChannel()), OperatorGate)


def test_fake_channel_follows_protocol() -> None:
    """The fake of the test must satisfy the real protocol, otherwise the test lies."""
    assert isinstance(_FakeChannel(), OperatorChannel)
