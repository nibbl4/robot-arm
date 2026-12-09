"""Operator gate: the only contract of the skill layer facing the operator.

The layer diagram in PROJECT.md §4 has "Operator interface" on top, and §10 made
it a separate phase 11 for that reason: today there is only a read-only window
there. Being able to stop the arm while it moves requires the waiting loops of
the skill layer to ask someone.

There is no cv2 in this file and there never will be. The skill layer does not
know about presentation; only the contract is defined here. The cv2 window that
implements it is in app/panel.py. If FastAPI arrives one day, only that file
changes.

Why `stop()` differs from "pause": the driver's `stop()` cancels the active
command (driver/base.py); there is no resuming where it left off. So "continue"
means commanding the motion again, and before that the collision guard runs
again: the line from where the arm stopped to the target is not the line that
was first checked (skills/motion.py).

There is no emergency stop here and there never will be. The emergency stop is
in hardware and independent of software (PROJECT.md §5, §13; `stop()` in
driver/base.py). Stopping here does not replace it, it stands beside it.
"""

from __future__ import annotations

import logging
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from enum import Enum
from typing import Callable, Optional, Protocol, runtime_checkable

from common import log

_logger = logging.getLogger(__name__)


class Decision(Enum):
    """The answer a waiting loop gets from the operator."""

    CONTINUE = "resume"
    PAUSE = "pause_request"
    STOP = "stop"


# Options offered to the operator for an error that needs intervention
# (PROJECT.md §4: "needs intervention → ask the operator"). Constants rather
# than text: the same value goes to the screen, the log and the settings.
ANSWER_RETRY = "retry"
ANSWER_SKIP = "skip"
ANSWER_END_ROUND = "end_round"
ANSWER_STOP = "stop"

ANSWERS = (ANSWER_RETRY, ANSWER_SKIP, ANSWER_END_ROUND, ANSWER_STOP)


@dataclass(frozen=True)
class Question:
    """What the operator is asked: what happened, where, and which answers are valid.

    No question text is produced here. `reason` is one of the REASON_* constants in
    skills/results.py and goes to the screen as it is; turning it into a sentence
    is the job of the presentation layer.
    """

    reason: str
    model_name: str = ""
    options: tuple[str, ...] = field(default_factory=lambda: ANSWERS)


@dataclass(frozen=True)
class Answer:
    choice: str


class OperatorGate(ABC):
    """The gate between the skill layer and the operator.

    Three methods with three different blocking contracts; mixing them up means
    either the arm cannot be stopped or the cycle freezes:

      poll()           never blocks. Called many times a second during motion.
      wait_to_resume() blocks. Called only after the arm has been stopped.
      ask()            blocks. Called only while the arm is standing still.
    """

    @abstractmethod
    def poll(self) -> Decision:
        """Has the operator pressed something. Does not block.

        It is called from inside the waiting loop, so its cost goes straight into cycle
        time; if throttling is needed, that is the implementation's job, not the skill
        layer's.
        """

    @abstractmethod
    def wait_to_resume(self) -> Decision:
        """Waits for the operator's decision with the arm stopped.

        CONTINUE commands the motion again; STOP counts the motion as failed and the
        arm retracts to the safe height.
        """

    @abstractmethod
    def ask(self, question: Question) -> Answer:
        """Asks the operator about an error that needs intervention (PROJECT.md §4)."""


class AutoGate(OperatorGate):
    """A run without an operator: never blocks, never stops.

    This is the default, and it has to be. `app/scenario.py` runs measurements, CI
    runs headless and tests open no window; none of the three can wait for a key
    press. In a cell with no gate the skills behave exactly as before, which is why
    the measurement numbers of §3 do not move.

    `default_answer` says what to do on an intervention class error and comes from
    the settings file (scenario.auto_answer). There is no counterpart in code:
    silently assuming "skip" would hide an error the recipe says to ask about.
    """

    def __init__(self, default_answer: str = ANSWER_SKIP) -> None:
        if default_answer not in ANSWERS:
            raise ValueError(f"unknown automatic answer: {default_answer!r}")
        self._default_answer = default_answer

    def poll(self) -> Decision:
        return Decision.CONTINUE

    def wait_to_resume(self) -> Decision:
        # Should never be reached: poll() returns nothing but CONTINUE, so there is
        # no pause either. If it is reached, let the motion go on; waiting in a run
        # without an operator would freeze the cycle forever.
        return Decision.CONTINUE

    def ask(self, question: Question) -> Answer:
        return Answer(self._default_answer)


def from_settings(scenario_cfg: Optional[dict]) -> AutoGate:
    """Builds the automatic gate from the recipe. A fixed default without one.

    If `scenario.auto_answer` is not found, `skip` is used: that is today's
    behaviour, and adding a gate must not change it silently.
    """
    from common import settings

    if not scenario_cfg:
        return AutoGate()
    return AutoGate(str(settings.if_present(scenario_cfg, "scenario.auto_answer", ANSWER_SKIP)))


class FlagGate(OperatorGate):
    """A gate that looks at a single boolean: stopping that crosses a process boundary.

    Written for the teaching measurement (phase 18, PR 5). Teaching runs in a
    separate process (ui/measurement_process.py) with no window to read keys from;
    the operator's "Stop" sets an event in the main process and the child sees it
    through this gate. The code that stops the arm is not rewritten:
    skills/waiting.py already calls `poll()` inside every motion polling loop.

    It takes a callable, not a `multiprocessing.Event`. The rule of this file is
    that only the contract lives here (module description); importing
    `multiprocessing` would bring a transport technology into the skill layer. With
    a callable the same gate works with `threading.Event().is_set`,
    `multiprocessing.Event().is_set`, a network poll, or `lambda: True` in a test.

    Cost: `poll()` is called many times a second in the motion loop (OperatorGate
    contract). `Event.is_set` reads a flag; no throttling is needed.
    """

    def __init__(self, is_stopped: Callable[[], bool]) -> None:
        self._is_stopped = is_stopped

    def poll(self) -> Decision:
        return Decision.STOP if self._is_stopped() else Decision.CONTINUE

    def wait_to_resume(self) -> Decision:
        """Returns STOP: this gate has no pause.

        `poll()` never produces `PAUSE`, so this is normally not reached
        (skills/motion.py short-circuits). If it is, stop: returning CONTINUE would
        command the arm again after it was stopped, so the button the operator pressed
        would restart it. Waiting is not an option either: the child process has no
        channel to receive an answer, and blocking would freeze the measurement
        forever.
        """
        return Decision.STOP

    def ask(self, question: Question) -> Answer:
        """Stops on an error that needs intervention too.

        The teaching measurement does not take this path (the skill that asks is
        skills/tour.py). Still, the right answer is `stop`: saying "retry" on a channel
        without an operator builds a loop nobody is watching.

        `ChannelGate` below removes this limit. `FlagGate` is one way (it only reads);
        a gate with a two way channel can really ask the operator.
        """
        return Answer(ANSWER_STOP)


@runtime_checkable
class OperatorChannel(Protocol):
    """How the gate crosses a process boundary; the transport is not known.

    Same rule `FlagGate` follows for its stop check (see the note there): this file
    does not import `multiprocessing`, since that would bring a transport technology
    into the skill layer. The channel is duck typed; the `multiprocessing.Queue`
    wrapper lives in the application layer and tests substitute a plain list.
    """

    def send_waiting(self, token: int, options: tuple[str, ...]) -> None:
        """Tells the operator "the arm has stopped, I am waiting for a decision"."""

    def send_question(
        self, token: int, reason: str, model_name: str, options: tuple[str, ...]
    ) -> None:
        """Passes the intervention question to the operator."""

    def receive_answer(self, timeout_s: float) -> Optional[tuple[int, str]]:
        """`(token, choice)`, or None if time ran out. Blocks, but briefly."""

    def waiting_done(self, token: int, decision: str) -> None:
        """Reports that the wait is over, whether by an answer or by stopping.

        When the operator stops by closing the window, no answer ever comes; without
        this call an answered question would stay hanging on the screen.
        """


class ChannelGate(OperatorGate):
    """A gate that crosses the process boundary both ways and can really ask.

    `FlagGate` is one way, and its docstring names the limit: the child process has
    no channel to receive an answer. This class builds that channel, so pausing and
    the intervention question work even when the cycle runs in a separate process.

    Running the cycle in a separate process is not a preference but a necessity:
    PyBullet's software renderer does not release the GIL while rendering, and with
    a `QThread` the interface was blocked for 6.56 of 7.2 seconds (measured,
    phase 17).

    Four decisions:

    1. `poll()` does not touch the queue. It is called many times a second from
       inside the motion loop (about 1370 times per round, measured). Two flag
       reads, and no throttling, which is not needed: `CvGate` throttles because
       `cv2.waitKey` takes about 1 ms and only works with a live window; here the
       window is in another process and its event loop is already alive.

    2. The interruption is a flag, not a queue. If the window closes while waiting,
       no answer ever comes. A bare blocking read would hang forever there; the
       loop reads with a short timeout and polls the stop flag every time.

    3. There is deliberately no overall deadline for waiting. `wait_to_resume()` is
       only called while the arm is stopped (contract above). A deadline would mean
       "decide in N seconds, or the arm carries on by itself / the job is
       cancelled"; both directions are unsafe, and that N would be a number nobody
       measured. Time spent by an operator looking at the arm is not a fault.

    4. The token is required. Without it, an answer clicked for question 1 that
       arrives late would be taken by question 2. A mismatched answer is dropped
       and logged, so the race is visible and not swallowed silently.
    """

    def __init__(
        self,
        channel: OperatorChannel,
        is_stopped: Callable[[], bool],
        poll_interval_s: float,
        is_paused: Optional[Callable[[], bool]] = None,
    ) -> None:
        """`poll_interval_s` is required: a default would be a constant in code.

        The setting comes from `operator.poll_interval_s` and its meaning is written
        there.
        """
        self._channel = channel
        self._is_stopped = is_stopped
        self._is_paused = is_paused
        self._poll_interval_s = poll_interval_s
        self._last_token = 0

    def _new_token(self) -> int:
        self._last_token += 1
        return self._last_token

    def poll(self) -> Decision:
        if self._is_stopped():
            return Decision.STOP
        if self._is_paused is not None and self._is_paused():
            return Decision.PAUSE
        return Decision.CONTINUE

    def wait_to_resume(self) -> Decision:
        options = (Decision.CONTINUE.value, Decision.STOP.value)
        choice = self._wait_for_answer(
            lambda token: self._channel.send_waiting(token, options), options
        )
        return Decision(choice)

    def ask(self, question: Question) -> Answer:
        options = tuple(question.options)
        choice = self._wait_for_answer(
            lambda token: self._channel.send_question(
                token, question.reason, question.model_name, options
            ),
            options,
            stop_answer=ANSWER_STOP,
        )
        return Answer(choice)

    def _wait_for_answer(
        self,
        send: Callable[[int], None],
        options: tuple[str, ...],
        stop_answer: str = Decision.STOP.value,
    ) -> str:
        """Waits for the operator's answer; the stop flag can cut it at any moment.

        If stopped before even asking, nothing is asked: the operator has already
        decided, and a question flashing on screen would confuse.
        """
        if self._is_stopped():
            return stop_answer

        token = self._new_token()
        send(token)
        while True:
            if self._is_stopped():
                self._channel.waiting_done(token, stop_answer)
                return stop_answer

            answer = self._channel.receive_answer(self._poll_interval_s)
            if answer is None:
                continue  # a timeout here is not a failure, it is the heartbeat

            incoming_token, choice = answer
            if incoming_token != token:
                # Stale answer: it belonged to an earlier question and arrived late.
                log.warning(
                    _logger,
                    "stale_operator_answer",
                    expected_token=token,
                    incoming_token=incoming_token,
                    choice=choice,
                )
                continue
            if choice not in options:
                # No guessing. `CvGate.ask` also waits for a valid key; saying "they
                # probably meant stop" here would attribute to the operator a decision
                # they did not make.
                log.warning(
                    _logger,
                    "invalid_operator_answer",
                    choice=choice,
                    options=",".join(options),
                )
                continue

            self._channel.waiting_done(token, choice)
            return choice
