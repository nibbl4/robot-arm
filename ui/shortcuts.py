"""Shortcuts of the Qt panel: keys in settings → Qt sequences, without Qt.

The twin of the `_SPECIAL_KEYS` table of app/panel.py. There key names are turned
into OpenCV codes, here into sequences Qt understands. One setting
(`operator.keys`), two presentations: the same key does the same job in both
interfaces and the operator's habit is not broken.

It gains three things, all missing in the cv2 panel:

1. A key reference visible on screen (`action_table`). The cv2 panel shows nowhere
   which key does what; the operator's only way to know is to read
   config/cell.yaml, the exact opposite of the §2 item 8 requirement of an operator
   who does not program.

2. Rejection of conflicts (`conflicts`). When one key is bound to two actions the
   behaviour depends on the order of the checks, and someone looking at the
   settings cannot see that. `test_operator_keys_do_not_conflict` in
   tests/test_panel.py already locks this for the cv2 side; here is the same rule
   on the Qt side, with the same single legitimate pair: ("pause", "resume").

3. Resolving the space bar by state (`space_action`). The settings put space in
   both the `pause` and `resume` lists, a toggle intent whose reason is written in
   config/cell.yaml. On the cv2 side the distinction is made by the `arm_stopped`
   parameter of `_key_to_decision` (app/panel.py): space is "pause" while the arm
   moves and "resume" when stopped. The same distinction is made here, now based on
   observable panel state.

In Qt the distinction is expressed visually too: a single large primary target
whose label changes with context ("PAUSE"/"RESUME") and an always separate STOP of
another colour. config/cell.yaml argues at length why pause and stop must not be
one key (a choice between "let me look" and "cancel this job"); the same reason
forbids a single button.
"""

from __future__ import annotations

from typing import Any, Mapping

from common import settings

# Key name in settings -> `QKeySequence` text of Qt. The counterpart of the OpenCV
# table in app/panel.py. Single letter names are not translated: Qt understands them
# as they are ("s", "d", "q"), and listing them would be a second source of truth.
QT_NAMES = {
    "space": "Space",
    "esc": "Esc",
}

# Action name -> label shown on screen. The text lives in the presentation layer,
# not in settings: settings say which key, the interface says what it does.
LABELS = {
    "start": "Start",
    "pause": "Pause",
    "stop": "Stop",
    "resume": "Resume",
    "quit": "Quit",
    "teach": "Teach a new part",
}

# The one pair that may legitimately share a key. It mirrors the `expected_overlap`
# allow list of tests/test_panel.py, which has one entry there too.
ALLOWED_OVERLAPS = frozenset({frozenset({"pause", "resume"})})

ACTION_PAUSE = "pause"
ACTION_RESUME = "resume"


def qt_sequence(key_name: str) -> str:
    """Turns a key name in settings into a Qt sequence."""
    return QT_NAMES.get(key_name, key_name)


def shortcuts(keys_cfg: Mapping[str, Any]) -> dict[str, tuple[str, ...]]:
    """Action name -> Qt key sequences bound to it.

    The order in settings is kept: the first key is the one the interface shows in the
    label (`action_table`). With a set the order would be lost and the key shown could
    change from run to run.
    """
    table: dict[str, tuple[str, ...]] = {}
    for name in LABELS:
        table[name] = tuple(qt_sequence(str(button)) for button in settings.get(keys_cfg, name))
    return table


def conflicts(keys_cfg: Mapping[str, Any]) -> list[tuple[str, str, str]]:
    """Keys bound to more than one action, as `(action, action, key)` triples.

    The legitimate pair is left out, not ignored: the returned list is the list of
    accidental conflicts and has to be empty. The caller checks it (when building the
    window and in the test), because raising here would turn a pure translation
    function into a settings validator.
    """
    table = shortcuts(keys_cfg)
    found: list[tuple[str, str, str]] = []
    names = sorted(table)
    for order, name in enumerate(names):
        for other in names[order + 1 :]:
            if frozenset({name, other}) in ALLOWED_OVERLAPS:
                continue
            for button in sorted(set(table[name]) & set(table[other])):
                found.append((name, other, button))
    return found


def action_table(keys_cfg: Mapping[str, Any]) -> list[tuple[str, str]]:
    """Key reference to show on screen: `(label, keys)` rows.

    The same row form as app/screen.py (`list[tuple[str, str]]`), because it goes to
    the same place: the panel the operator reads. With several keys all are shown;
    while settings also bind space to `resume`, showing only "c" would hide a working
    key.
    """
    table = shortcuts(keys_cfg)
    return [
        (LABELS[name], " / ".join(table[name]))
        for name in LABELS
        if table[name]
    ]


def space_action(keys_cfg: Mapping[str, Any], arm_stopped: bool) -> str:
    """The meaning of the shared key in this state: pause or resume.

    The same `arm_stopped` distinction as in app/panel.py and for the same reason:
    without context the order of checks would always swallow one of them, and it did:
    the space in the `resume` list was never seen (measured and fixed in phase 18).

    In Qt this function has a second job: it also chooses the label of the primary
    button, so the operator can read what the key will do right now. The cv2 panel
    never showed this.
    """
    return ACTION_RESUME if arm_stopped else ACTION_PAUSE


def primary_label(keys_cfg: Mapping[str, Any], arm_stopped: bool) -> str:
    """Current label of the primary button: upper case, single target.

    STOP does not go here: it is always a separate target of another colour. Reducing
    to one button would break the reason in config/cell.yaml that keeps "let me look"
    apart from "cancel this job".
    """
    return LABELS[space_action(keys_cfg, arm_stopped)].upper()
