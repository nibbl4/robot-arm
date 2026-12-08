"""Tests of the Qt shortcuts (phase 19 Q3); they run without PySide6 installed.

What is tested is not pressing the key but the translation and the decision: is the
name in settings translated into a Qt sequence correctly, is the same key bound to
two actions, which action does the shared space show in that state.

The counterpart on the cv2 side is `tests/test_panel.py`, and the two files share a
white list: the only legitimate clash is `("pause", "resume")`. Since it is written
in two places separately it can drift, so the source files are compared below.
"""

from __future__ import annotations

import copy

import pytest

from common import settings
from ui import shortcuts


@pytest.fixture(scope="module")
def keys_cfg() -> dict:
    return settings.get(settings.load("cell.yaml"), "operator.keys")


# --- translation ----------------------------------------------------------


def test_special_names_converted_to_qt_sequence() -> None:
    """Twin of `app/panel.py:_SPECIAL_KEYS`: there an OpenCV code, here Qt text. One
    setting, two presentations, so the operator's memory is not broken.
    """
    assert shortcuts.qt_sequence("space") == "Space"
    assert shortcuts.qt_sequence("esc") == "Esc"


def test_single_letter_names_pass_through() -> None:
    """Qt already understands them; putting them in the table would be a second truth."""
    assert shortcuts.qt_sequence("s") == "s"
    assert shortcuts.qt_sequence("q") == "q"


def test_all_configured_actions_converted(keys_cfg) -> None:
    table = shortcuts.shortcuts(keys_cfg)
    assert set(table) == set(shortcuts.LABELS)
    assert all(table[name] for name in table), f"action without a key: {table}"


def test_configured_order_preserved(keys_cfg) -> None:
    """The first key is the one the interface shows on its label. With a set, the key
    shown on screen could change from run to run.
    """
    cfg = copy.deepcopy(dict(keys_cfg))
    cfg["resume"] = ["c", "space"]
    assert shortcuts.shortcuts(cfg)["resume"] == ("c", "Space")

    cfg["resume"] = ["space", "c"]
    assert shortcuts.shortcuts(cfg)["resume"] == ("Space", "c")


# --- rejecting clashes ----------------------------------------------------


def test_repo_config_has_no_accidental_conflict(keys_cfg) -> None:
    """With a clash, behaviour would depend on the order of checks, and someone looking at
    the settings could not see it (the same reason as in `tests/test_panel.py`).
    """
    assert shortcuts.conflicts(keys_cfg) == []


def test_allowed_pair_not_counted_as_conflict(keys_cfg) -> None:
    """Space is in both the pause and the resume list, and this is deliberate: a toggle
    intent, with the reason written in config/cell.yaml.
    """
    table = shortcuts.shortcuts(keys_cfg)
    assert set(table["pause"]) & set(table["resume"]), (
        "the settings no longer share the space key; the basis of this test has changed"
    )
    assert shortcuts.conflicts(keys_cfg) == []


def test_new_conflict_caught(keys_cfg) -> None:
    cfg = copy.deepcopy(dict(keys_cfg))
    cfg["teach"] = ["d"]  # the same key as 'stop'
    found = shortcuts.conflicts(cfg)
    assert ("stop", "teach", "d") in found


def test_quit_and_stop_conflict_caught(keys_cfg) -> None:
    """The two lead to the same decision (STOP) on the cv2 side but are not the same: quit
    closes the session, stop stops the arm. Sharing keys would mean the operator closes
    the program while wanting to say "stop".
    """
    cfg = copy.deepcopy(dict(keys_cfg))
    cfg["quit"] = ["d", "esc"]
    assert ("quit", "stop", "d") in shortcuts.conflicts(cfg)


def test_allowed_overlap_list_matches_cv2_side() -> None:
    """The two white lists are written in separate files; if they drift, a key is
    legitimate in one interface and a clash in the other.

    Looked at in the source text, not by import: the list of `tests/test_panel.py`
    sits in the body of a test and cannot be read from outside.
    """
    import pathlib

    source = (
        pathlib.Path(__file__).resolve().parent / "test_panel.py"
    ).read_text(encoding="utf-8")

    assert 'expected_overlap = {frozenset({"resume", "pause"})}' in source, (
        "the cv2-side allow list changed; the two sides diverged"
    )
    assert shortcuts.ALLOWED_OVERLAPS == frozenset(
        {frozenset({"pause", "resume"})}
    )


# --- space: not a guess but the state -------------------------------------


def test_space_pauses_while_arm_moves(keys_cfg) -> None:
    assert (
        shortcuts.space_action(keys_cfg, arm_stopped=False)
        == shortcuts.ACTION_PAUSE
    )


def test_space_resumes_while_arm_stopped(keys_cfg) -> None:
    """The same distinction as in `app/panel.py`. Without the context, the order of checks
    would always swallow one of them, and it did: the space in the `resume` list was
    never seen (measured and fixed in phase 18).
    """
    assert (
        shortcuts.space_action(keys_cfg, arm_stopped=True)
        == shortcuts.ACTION_RESUME
    )


def test_primary_label_follows_state(keys_cfg) -> None:
    """The operator can read what the key will do right now; on the cv2 panel this
    information never showed.
    """
    while_moving = shortcuts.primary_label(keys_cfg, arm_stopped=False)
    while_stopped = shortcuts.primary_label(keys_cfg, arm_stopped=True)

    assert while_moving == "PAUSE"
    assert while_stopped == "RESUME"
    assert while_moving != while_stopped


def test_primary_label_never_says_stop(keys_cfg) -> None:
    """STOP is always a separate target of a different colour. Folding it into one button
    would trample the reason config/cell.yaml gives for separating "let me look for a
    moment" from "cancel this job".
    """
    for arm_stopped in (True, False):
        assert "STOP" not in shortcuts.primary_label(keys_cfg, arm_stopped)


# --- the key chart shown on screen ----------------------------------------


def test_action_table_shows_all_actions(keys_cfg) -> None:
    """The cv2 panel showed nowhere which key did what; the operator's only way to know
    was to read YAML.
    """
    lines = shortcuts.action_table(keys_cfg)
    labels = [label for label, _ in lines]

    assert len(lines) == len(shortcuts.LABELS)
    assert "Stop" in labels
    assert "Teach a new part" in labels


def test_action_table_uses_panel_row_format(keys_cfg) -> None:
    """Same line format as `app/screen.py`: it goes to the same place, the panel the
    operator reads.
    """
    for row in shortcuts.action_table(keys_cfg):
        assert isinstance(row, tuple) and len(row) == 2
        assert all(isinstance(part, str) for part in row)


def test_multiple_keys_all_shown(keys_cfg) -> None:
    """With space also bound to `resume`, showing only "c" would hide a working key."""
    lines = dict(shortcuts.action_table(keys_cfg))
    assert lines["Resume"] == "c / Space"


# --- layer boundary --------------------------------------------------------


def test_pure_modules_do_not_import_qt() -> None:
    """Both must be importable without PySide6 loaded, otherwise their tests drop out of
    the fast set and the rule of `ui/__init__.py` is lost.
    """
    import pathlib
    import sys

    sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
    from test_architecture import imported_names

    root = pathlib.Path(__file__).resolve().parent.parent / "ui"
    for file in ("formatting.py", "shortcuts.py"):
        roots = {name.split(".")[0] for name in imported_names(root / file)}
        assert "PySide6" not in roots, f"ui/{file} imports Qt"
        assert "cv2" not in roots, f"ui/{file} imports cv2"
