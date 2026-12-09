"""Tests of the layer boundaries: a rule written in a docstring, kept by a test.

PROJECT.md §4 sets three boundaries, and until now all three stood only in
docstrings:

    cv2 belongs to the presentation layer     app/panel.py
    Qt is only under ui/                      ui/__init__.py
    the skill layer knows no transport        skills/gate.py

The source text is examined, not the imported module. The reason is written in
`tests/test_screen.py` and holds here too: a leaked dependency raises no error at
run time. cv2 is installed, Qt is installed, the test stays green; the price is
paid in the real cell or in a needless 318 MB load.

The `from X import Y` hole. The reason this file was written is a measurement: the
old rule in `tests/test_teaching_ui.py` looked for indirect cv2 under the name
`vision.drawing`, but `ui/measurement_process.py` writes
`from vision import drawing`, and in the AST the module name is `'vision'`, which
never matched the forbidden list. Measured: after
`import ui.measurement_process`, `'cv2' in sys.modules` was True. So the rule was
passing by accident. `imported_names()` reduces both forms to the same name.
"""

from __future__ import annotations

import ast
import pathlib

_REPO_ROOT = pathlib.Path(__file__).resolve().parent.parent

# Production packages. `tests/` is left out on purpose: tests import cv2 and Qt
# freely, what is examined is the dependencies of the production code.
_PRODUCTION_PACKAGES = ("app", "ui", "skills", "vision", "sim", "driver", "common")

# Files that open a cv2 window. The allow list was built by measuring
# (2026-10-20): only these call
# `imshow`/`waitKey`/`namedWindow`/`destroyAllWindows`.
#
# app/panel.py says "cv2 is only here", which read literally is wrong: eight
# production files import cv2 (three of them under vision/, where processing images
# is the actual job of cv2). What is worth protecting is not the import but the
# window: in how many files the cv2 surface facing the operator lives.
_CV2_WINDOW_FILES = {
    "app/panel.py",  # operator panel (phase 11)
    "app/demo.py",   # demonstration of the simulation skeleton (§8 step 1)
    "app/phone_preview.py",  # tripod alignment preview (phase 21)
}

_WINDOW_CALLS = frozenset(
    {"imshow", "waitKey", "namedWindow", "destroyAllWindows", "destroyWindow"}
)

# Child process bodies: no Qt, cv2 allowed. Both are deliberate and run in opposite
# directions.
#
# cv2 is allowed because drawing happens here (ui/measurement_process.py): a drawn
# frame goes through the queue, not a raw one, and the measured label overlap logic
# of `vision/drawing.py` is not written a second time in QPainter. This is not an
# exception to the Qt side rule above but its mirror image: the window does not see
# cv2, the child does not see Qt.
#
# Qt is forbidden because "spawn" re imports the module of the target function
# (tests/test_teaching_ui.py).
_CHILD_PROCESSES = (
    "ui/measurement_process.py",   # teaching measurement (phase 18 PR 4)
    "ui/cell_process.py",   # cycle (phase 19 Q1a)
    "ui/inspection_process.py",  # quality inspection (phase 20)
)

_CV2_IMPORTING_VISION = frozenset(
    {"vision.drawing", "vision.projection", "vision.plate_detector"}
)


# --- helpers -------------------------------------------------------------


def imported_names(path: pathlib.Path) -> set[str]:
    """Names of the modules the file imports: both import forms reduce to one name.

    `import vision.drawing` and `from vision import drawing` load the same module
    but look different in the AST; in the second `ImportFrom.module` is just
    `'vision'`. For the second form this function produces both `'vision'` and
    `'vision.drawing'`, otherwise the forbidden list misses every line written as
    `from X import Y` (the measurement in the module docstring).

    The repository has no relative imports (measured 2026-10-20), so `level > 0` is
    not resolved; since one appearing is a surprise that should be caught, it is
    deliberately not skipped in silence and its name is kept.
    """
    names: set[str] = set()
    for node in ast.walk(ast.parse(path.read_text(encoding="utf-8"))):
        if isinstance(node, ast.Import):
            names.update(name.name for name in node.names)
        elif isinstance(node, ast.ImportFrom) and node.module:
            names.add(node.module)
            names.update(f"{node.module}.{name.name}" for name in node.names)
    return names


def _production_files() -> list[pathlib.Path]:
    files: list[pathlib.Path] = []
    for packet in _PRODUCTION_PACKAGES:
        files.extend(sorted((_REPO_ROOT / packet).rglob("*.py")))
    return files


def _relative(path: pathlib.Path) -> str:
    return path.relative_to(_REPO_ROOT).as_posix()


def _qt_side() -> list[pathlib.Path]:
    """Files under `ui/` that build the window: the whole package minus the children.

    Derived, not counted by hand. A hand written list would silently leave a newly
    added Qt file out of scope, and the whole value of this test is its scope. The
    exception stays small and named: `_CHILD_PROCESSES`.
    """
    children = {_REPO_ROOT / relative for relative in _CHILD_PROCESSES}
    return [
        path
        for path in sorted((_REPO_ROOT / "ui").rglob("*.py"))
        if path not in children
    ]


def _cv2_importing_app() -> frozenset[str]:
    """`app.*` modules that load cv2: derived, not counted by hand.

    This set became necessary in phase 19 Q1a: `ui/cell_process.py` (child) imports
    `app/screen.py`, because the pure code that draws the frame and produces the
    panel lines lives there and should not have a second copy. cv2 is allowed in the
    child, but if the Qt side made the same import, cv2 would enter the window
    process next to PySide6 (318 MB).

    A forbidden list of only `vision.*` would miss this hole: the names look like
    `app`/`app.screen` and are not in `_CV2_IMPORTING_VISION`, so the test would stay
    green while cv2 actually loaded. The same class of error had been measured once
    before (the `from X import Y` hole in the module docstring), which is why the
    rule was made to look one hop further.

    Measurement (2026-10-22): six files: demo, screen, calibrate_hand_eye,
    calibrate_intrinsics, calibration_check, panel. Since the list is derived, a new
    one is covered by itself.
    """
    importers: set[str] = set()
    for path in sorted((_REPO_ROOT / "app").rglob("*.py")):
        names = imported_names(path)
        if "cv2" in {name.split(".")[0] for name in names} or (names & _CV2_IMPORTING_VISION):
            importers.add(f"app.{path.stem}")
    return frozenset(importers)


def _window_calls(path: pathlib.Path) -> set[str]:
    """`cv2.<window method>(...)` calls in the file.

    Through the AST, not by text search: the docstrings of `app/panel.py` talk about
    `cv2.waitKey` in many places and grep counts them as calls.
    """
    found: set[str] = set()
    for node in ast.walk(ast.parse(path.read_text(encoding="utf-8"))):
        if not isinstance(node, ast.Call):
            continue
        function = node.func
        if (
            isinstance(function, ast.Attribute)
            and isinstance(function.value, ast.Name)
            and function.value.id == "cv2"
            and function.attr in _WINDOW_CALLS
        ):
            found.add(function.attr)
    return found


# --- cv2 boundary --------------------------------------------------------


def test_cv2_window_only_in_allow_list() -> None:
    """The set of files opening a cv2 window must be identical to the allow list.

    Equality, not inclusion: one on the list silently disappearing should be as
    deliberate a decision as a `cv2.imshow` appearing somewhere new (at the end of
    phase 19 `app/panel.py` will go headless and that day this list will be revised;
    the test turning red is the evidence of that decision).
    """
    found_items = {
        _relative(path) for path in _production_files() if _window_calls(path)
    }
    assert found_items == _CV2_WINDOW_FILES, (
        f"list of cv2 windows changed: extra={sorted(found_items - _CV2_WINDOW_FILES)} "
        f"missing={sorted(_CV2_WINDOW_FILES - found_items)}"
    )


def test_skill_layer_does_not_know_cv2() -> None:
    """`skills/` must see cv2 neither directly nor indirectly (PROJECT.md §4).

    The skill layer knows no presentation; the gate contract is abstract in
    `skills/gate.py`. A cv2 leaking in here makes a skill depend on a window, and
    with a real driver (phase 15) there is no window.
    """
    for path in sorted((_REPO_ROOT / "skills").rglob("*.py")):
        names = imported_names(path)
        assert "cv2" not in {name.split(".")[0] for name in names}, (
            f"{_relative(path)} imports cv2"
        )
        leaks = names & _CV2_IMPORTING_VISION
        assert not leaks, f"{_relative(path)} pulls in cv2 indirectly: {sorted(leaks)}"


def test_qt_side_does_not_know_cv2() -> None:
    """The modules building the window must see cv2 neither directly nor indirectly.

    The old form in `tests/test_teaching_ui.py` scanned all of `ui/` and, because of
    `from vision import drawing`, missed the cv2 of the child process (the
    measurement in the module docstring). The rule moved here with the hole closed
    and the exception named: the window does not see cv2, the child does not see Qt.
    """
    paths = _qt_side()
    assert paths, "no Qt-side file found under ui/; the test is running empty"
    cv2_importing_app = _cv2_importing_app()
    assert cv2_importing_app, "no file on the app/ side pulls in cv2; the derivation is broken"
    for path in paths:
        names = imported_names(path)
        assert "cv2" not in {name.split(".")[0] for name in names}, (
            f"{_relative(path)} imports cv2 directly"
        )
        leaks = names & (_CV2_IMPORTING_VISION | cv2_importing_app)
        assert not leaks, f"{_relative(path)} pulls in cv2 indirectly: {sorted(leaks)}"


# --- Qt boundary ---------------------------------------------------------


def test_child_processes_do_not_know_qt() -> None:
    """There must be no PySide6 in the child process bodies.

    `multiprocessing` "spawn" re imports the module of the target function; if Qt
    leaked in here, the 318 MB PySide6 would load on every measurement in a process
    that never opens a window.

    The list grows as new child processes are added; the rule is tied to the role,
    not to the file name.
    """
    for relative_path in _CHILD_PROCESSES:
        path = _REPO_ROOT / relative_path
        assert path.exists(), f"file not in the allow list: {relative_path}"
        roots = {name.split(".")[0] for name in imported_names(path)}
        assert "PySide6" not in roots, f"{relative_path} imports Qt"


def test_qt_only_under_ui() -> None:
    """PySide6 only in the `ui/` package and in the entry points that open it.

    The rule of `ui/__init__.py`. On the `app/` side the only legitimate places are
    `app/teach_ui.py` and `app/operator_ui.py` (phase 20); `app/panel.py` imports Qt
    lazily (the 318 MB reason is written there), and through `ui.`, not PySide6
    directly.
    """
    allowed = {"app/teach_ui.py", "app/operator_ui.py"}
    leaks = {
        _relative(path)
        for path in _production_files()
        if "PySide6" in {name.split(".")[0] for name in imported_names(path)}
        and not _relative(path).startswith("ui/")
    }
    assert leaks <= allowed, f"Qt imported outside ui/: {sorted(leaks - allowed)}"


# --- transport technology boundary ---------------------------------------


def test_gate_contract_knows_no_transport() -> None:
    """`skills/gate.py` must not import `multiprocessing`.

    The file itself sets the rule: `FlagGate` takes a callable and not a
    `multiprocessing.Event`, so the same gate works with
    `threading.Event().is_set`, a network poll or `lambda: True` in a test.

    The rule holds today (measured 2026-10-20: the module name appears only in a
    docstring, there is no import). This test locks it: slipping a
    `multiprocessing` import in here while writing the gate that crosses the process
    boundary (`ChannelGate`) is the easiest wrong step.
    """
    roots = {name.split(".")[0] for name in imported_names(_REPO_ROOT / "skills" / "gate.py")}
    assert "multiprocessing" not in roots, (
        "skills/gate.py imports a transport technology"
    )


def test_import_scan_resolves_from_form() -> None:
    """The helper's own test: whether the hole is closed.

    Without this test `imported_names()` could silently go back to the old behaviour
    and all the rules it protects would start passing by accident again.
    """
    names = imported_names(_REPO_ROOT / "ui" / "measurement_process.py")
    assert "vision.drawing" in names, "from X import Y is not resolved; the hole is back"
    assert "vision" in names
