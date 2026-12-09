"""The one place that waits for a motion to finish.

This module is the first step of phase 11, and its only job is a separation: the
same two waiting patterns had been copied in four places:

    skills/motion.py  the polling loop inside go()
    skills/motion.py  _wait (contact wait)
    skills/scan.py    the polling loop inside return_to_start()
    skills/scan.py    _wait (settling wait after a pose)

All four were of the form `while not arm.is_done(): pass`. For the operator's
stop key to work, polling has to go inside these loops (PROJECT.md §10, phase 11);
had it gone into four copies, forgetting one would leave the arm unstoppable in
the middle of that motion, and no test would catch it.

The gate (skills/gate.py) is attached here at a single point. In a cell without
a gate `AutoGate` always returns CONTINUE, and on that path the behaviour is
exactly what it was before the gate was added.

Why the wait uses the driver's time base: the simulation can run unpaced, and
`time.sleep()` there would mean waiting either for hours or not at all.
"""

from __future__ import annotations

from skills.cell import Cell
from skills.gate import Decision


def wait_for_motion(cell: Cell) -> Decision:
    """Polls until the last motion command is finished.

    The return value says how the motion ended:

        CONTINUE  the motion ended by itself (arrived, timeout or error)
        PAUSE     the operator paused: the arm has been stopped, the motion is partway
        STOP      the operator stopped: the arm has been stopped, the motion is partway

    `is_done()` does not say "the target was reached", it says "the motion is over";
    the caller tells whether it arrived with `get_state()` (driver/base.py). This
    function does not make that distinction, it only waits.

    The arm is stopped here, not in the caller: no delay may come between the
    operator's key and the arm stopping while the caller decides. What happens to
    the remaining path (command again, or count as an error) is the caller's job.

    DriverError is not swallowed: all three callers handle it separately and do
    different things (one returns a reason, one logs a warning and returns False).
    Catching it here would erase that difference.
    """
    while not cell.arm.is_done():
        decision = cell.gate.poll()
        if decision is not Decision.CONTINUE:
            cell.arm.stop()
            return decision
    return Decision.CONTINUE


def wait_duration(cell: Cell, duration_s: float) -> Decision:
    """Waits the given time on the driver's own time base.

    The return value means the same as in `wait_for_motion`. The wait has to be
    interruptible: during the contact wait the tip is inside the plate, and making
    the operator wait it out would be the one moment the stop key lost its meaning.

    The `is_done()` call in this loop is not a poll but what advances the
    simulation: without it sim time never flows and the loop spins forever. With a
    real driver it is harmless (returns True at once if there is no motion).
    """
    start_s = cell.arm.get_state().timestamp_s
    while cell.arm.get_state().timestamp_s - start_s < duration_s:
        cell.arm.is_done()
        decision = cell.gate.poll()
        if decision is not Decision.CONTINUE:
            cell.arm.stop()
            return decision
    return Decision.CONTINUE
