"""Setup shared by all tests.

Until phase 18 PR 6g the repository had no conftest, and it showed: the block that
makes the cell settings windowless and not real time had been copied eleven times
across nine test files.
"""

from __future__ import annotations

import copy

import pytest

from common import log, settings


@pytest.fixture(scope="module")
def robot_cfg() -> dict:
    return settings.load("robot.yaml")


@pytest.fixture(scope="module")
def cell_setting():
    """Factory producing a fresh cell setting on every call.

    Files that want a variant (`test_detector.py` with the camera on the arm,
    `test_projection.py` with a fixed camera) call this and change their own copy;
    they do not overwrite the instance of the shared fixture.

    Is `deepcopy` needed? Today `settings.load` re reads the file on every call, so
    technically not. It stays all the same: `test_collision.py` and `test_guard.py`
    modified without copying, and if a cache were added to `load` one day, those two
    files would silently pollute the settings of the other tests.
    """

    def generate() -> dict:
        cfg = copy.deepcopy(settings.load("cell.yaml"))
        # No window is opened and real time is not waited for: waiting out a hundred
        # rounds on the wall clock has no meaning in a test.
        cfg["simulation"]["gui"] = False
        cfg["simulation"]["real_time"] = False
        return cfg

    return generate


@pytest.fixture(scope="module")
def cell_cfg(cell_setting) -> dict:
    """Windowless, not real time cell setting: the common form of nine files."""
    return cell_setting()


@pytest.fixture(scope="session", autouse=True)
def log_isolation(tmp_path_factory):
    """A test run writes no log into the repository.

    `common/log.setup` now writes to a file too (phase 18 PR 6f), and three tests
    call the real entry points (`tests/test_measurement.py`, `test_screen.py`,
    `test_scenario.py` -> `main()`). Without this fixture every test run would
    produce `logs/` in the repository root.

    Session scope is required: module scoped fixtures are set up before function
    scoped ones, so a function scoped patch can be too late. Session scope is in
    place before everything.
    """
    old_root = log.LOG_ROOT
    log.LOG_ROOT = tmp_path_factory.mktemp("log")
    yield
    log.LOG_ROOT = old_root
