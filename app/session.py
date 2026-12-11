"""Session state machine: the six states of PROJECT.md §4.

Why it is here and not in the driver. §4 describes a state machine, and
`StateCode` in `driver/base.py` was long taken to be it. Counting in phase 11
showed that two of the six states are not assigned anywhere in the code:
`CALIBRATION` and `EMERGENCY_STOP`. The driver actually runs a four state machine
(OFF, READY, RUNNING, ERROR), and rightly so: calibration is not a driver state but
a session state; the driver does not know it has been calibrated and need not.

The two were separated:

    driver machine    below the hardware independence boundary, four states. This
                      is the contract the MCU firmware will implement in phase 14,
                      and no new state is imposed on it.
    session machine   this file. What the operator sees and changes.

The panel shows both on separate lines (app/panel.py).

EMERGENCY_STOP is defined here but is never assigned by software. The emergency
stop is hardware and independent of software (§5 electronics specification, §13
safety). The description of `stop()` in `driver/base.py` says the same: it is not
an emergency stop. The operator's stop key leads to STOPPED, not to
EMERGENCY_STOP. The state stays in the definition because in a real cell the
emergency stop chain will have a feedback line (phase 13); on that day it will
arrive here from outside.
"""

from __future__ import annotations

import logging
from enum import Enum
from typing import Optional

from common import log

_logger = logging.getLogger("app.session")


class SessionState(Enum):
    OFF = "off"
    CALIBRATION = "calibration"
    READY = "ready"
    RUNNING = "running"
    STOPPED = "stopped"
    ERROR = "error"
    EMERGENCY_STOP = "emergency_stop"


# Transition table: which states can be reached from which.
#
# The only way out of ERROR is to OFF: §4 says "stop and lock" for a fatal error.
# If one key could take ERROR back to READY, the promise of locking would not be
# kept; the operator removes the cause and restarts the session.
#
# EMERGENCY_STOP is not the target of any transition (file header). Being a source
# is necessary: in a real cell this is where one leaves from when the chain is
# released.
_TRANSITIONS: dict[SessionState, frozenset] = {
    SessionState.OFF: frozenset({SessionState.CALIBRATION}),
    SessionState.CALIBRATION: frozenset({SessionState.READY, SessionState.ERROR, SessionState.OFF}),
    # READY -> ERROR was added on 2026-09-21. Its absence masked the original error:
    # when `app/panel.py` caught a `DriverError` and tried to go to ERROR while the
    # session was READY, `transition()` raised `InvalidTransition` and the operator saw
    # a state machine error instead of the real cause. A concrete path: when the round
    # ends the session goes to READY, then `_present_screen` -> `_save` fails with
    # "could not write the screen".
    #
    # The promise to lock is kept by restricting the way out of ERROR (only OFF
    # below), not the way in: a fatal error can happen in any working state.
    SessionState.READY: frozenset(
        {SessionState.RUNNING, SessionState.CALIBRATION, SessionState.ERROR, SessionState.OFF}
    ),
    SessionState.RUNNING: frozenset(
        {SessionState.STOPPED, SessionState.READY, SessionState.ERROR, SessionState.OFF}
    ),
    SessionState.STOPPED: frozenset(
        {SessionState.RUNNING, SessionState.READY, SessionState.ERROR, SessionState.OFF}
    ),
    SessionState.ERROR: frozenset({SessionState.OFF}),
    SessionState.EMERGENCY_STOP: frozenset({SessionState.OFF}),
}


class InvalidTransition(Exception):
    """A transition the state machine does not allow was attempted."""


class Session:
    """State of one operator session. Every transition is logged (PROJECT.md §4).

    Carrying the reason is mandatory: "went to ERROR" alone tells the operator
    nothing. The reason is shown on screen next to the state.
    """

    def __init__(self) -> None:
        self._state = SessionState.OFF
        self._reason = ""

    @property
    def state(self) -> SessionState:
        return self._state

    @property
    def reason(self) -> str:
        return self._reason

    def transition(self, target: SessionState, reason: str = "") -> None:
        """Moves to the state. Raises InvalidTransition if it is not allowed.

        The exception is not swallowed: a forbidden transition is a programming error,
        not a runtime event. If it were silently ignored, the panel would show a state
        that does not exist and what the operator sees would diverge from what the arm
        does, which defeats the purpose of this screen.
        """
        if target is self._state:
            self._reason = reason or self._reason
            return
        if target not in _TRANSITIONS[self._state]:
            raise InvalidTransition(f"no transition {self._state.value} -> {target.value}")

        previous = self._state
        self._state, self._reason = target, reason
        log.event(
            _logger, "session_transition",
            previous=previous.value, new=target.value, reason=reason or "-",
        )

    def can_transition(self, target: SessionState) -> bool:
        return target is self._state or target in _TRANSITIONS[self._state]

    def can_run(self) -> bool:
        """Whether the arm can be commanded."""
        return self._state in (SessionState.READY, SessionState.RUNNING)

    def row(self) -> str:
        """One line form shown in the panel."""
        return self._state.value if not self._reason else f"{self._state.value} ({self._reason})"


def driver_line(driver_state: Optional[object]) -> str:
    """The driver's own state, shown beside the session's, not instead of it.

    The two must be separate lines: with the session STOPPED the driver is READY
    (the arm accepts commands but the operator does not want it to), and this
    distinction is the answer to "why is the arm not moving".
    """
    return getattr(driver_state, "value", "-") if driver_state is not None else "-"
