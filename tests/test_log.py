"""Tests of common/log.py.

This module had not been tested at all until phase 18 PR 6f: as long as `setup()`
only wrote to stderr there was no lasting result to test. The moment it started
writing to a file, "is last night's record still there" became a measurable claim.
"""

from __future__ import annotations

import logging
import os
import time
from pathlib import Path

import pytest

from common import log


def _log_cfg(directory: Path, enabled: bool = True, retention_days: int = 30) -> dict:
    return {
        "level": "INFO",
        "format": "%(asctime)s %(levelname)s pid=%(process)d %(name)s %(message)s",
        "time_format": "%Y-%m-%d %H:%M:%S",
        "file": {
            "enabled": enabled,
            "directory": str(directory),
            "name_format": "%Y-%m-%d",
            "retention_days": retention_days,
        },
    }


@pytest.fixture(autouse=True)
def _restore_log_state():
    """Every test leaves the root logger as it found it.

    `setup()` overwrites the root logger with `force=True`; without cleanup the file
    handler opened by this file would also collect the logs of later tests (and the
    file descriptor would stay open).
    """
    root = logging.getLogger()
    old_handlers, old_level = root.handlers[:], root.level
    yield
    for handler in root.handlers[:]:
        handler.close()
    root.handlers[:] = old_handlers
    root.level = old_level


def test_daily_file_opened_and_line_written(tmp_path):
    log.setup(_log_cfg(tmp_path))
    log.event(logging.getLogger("test.source"), "hole_filtering", contour=37)

    files = sorted(tmp_path.glob("*.log"))
    assert len(files) == 1, "expected a single daily file"
    assert files[0].name == time.strftime("%Y-%m-%d") + ".log"
    assert "hole_filtering contour=37" in files[0].read_text(encoding="utf-8")


def test_line_carries_pid(tmp_path):
    """Two processes write to the same file; only the pid says whose line is which."""
    log.setup(_log_cfg(tmp_path))
    log.event(logging.getLogger("test.source"), "event")

    content = next(iter(tmp_path.glob("*.log"))).read_text(encoding="utf-8")
    assert f"pid={os.getpid()}" in content


def test_directory_resolved_from_repo_root(tmp_path, monkeypatch):
    """A relative `directory` is created under LOG_ROOT, not relative to the working directory."""
    monkeypatch.setattr(log, "LOG_ROOT", tmp_path)
    log.setup(_log_cfg(Path("records")))

    assert (tmp_path / "records").is_dir()
    assert list((tmp_path / "records").glob("*.log"))


def test_disabled_writes_no_file(tmp_path):
    """`enabled: false` is the switch of measurement runs: file logging is off."""
    log.setup(_log_cfg(tmp_path, enabled=False))
    log.event(logging.getLogger("test.source"), "event")

    assert list(tmp_path.glob("*.log")) == []


def test_expired_file_deleted(tmp_path):
    old = tmp_path / "2020-01-01.log"
    old.write_text("old record\n", encoding="utf-8")
    os.utime(old, (time.time() - 31 * 86400, time.time() - 31 * 86400))
    fresh = tmp_path / "2020-01-02.log"
    fresh.write_text("fresh record\n", encoding="utf-8")

    log.setup(_log_cfg(tmp_path, retention_days=30))

    assert not old.exists()
    assert fresh.exists(), "a file within the retention period must stay"


def test_retention_touches_only_log_files(tmp_path):
    """If the directory is mistakenly pointed at a full folder, cleanup must not take it away."""
    foreign = tmp_path / "recipe.yaml"
    foreign.write_text("body: {}\n", encoding="utf-8")
    os.utime(foreign, (time.time() - 400 * 86400, time.time() - 400 * 86400))

    log.setup(_log_cfg(tmp_path, retention_days=1))

    assert foreign.exists()


def test_zero_retention_deletes_nothing(tmp_path):
    """0 means "keep without limit"; it must not try to delete today's file."""
    old = tmp_path / "2020-01-01.log"
    old.write_text("old record\n", encoding="utf-8")
    os.utime(old, (time.time() - 999 * 86400, time.time() - 999 * 86400))

    log.setup(_log_cfg(tmp_path, retention_days=0))

    assert old.exists()


def test_undeletable_file_does_not_break_setup(tmp_path, monkeypatch, capsys):
    """The log infrastructure must not be what stops the work.

    In a field cell the price of a full disk or a permission problem is not that the
    measurement does not run, but a warning line.

    `capsys` is used, not `caplog`, and the reason belongs here: `setup()` calls
    `basicConfig(force=True)`, which removes all handlers of the root logger,
    including pytest's caplog handler. So no line written during `setup()` reaches
    caplog; it reaches stderr.
    """
    old = tmp_path / "2020-01-01.log"
    old.write_text("old record\n", encoding="utf-8")
    os.utime(old, (time.time() - 99 * 86400, time.time() - 99 * 86400))

    def _failing_unlink(self, *args, **kwargs):
        raise OSError("permission denied")

    monkeypatch.setattr(Path, "unlink", _failing_unlink)

    log.setup(_log_cfg(tmp_path, retention_days=30))

    assert "log_file_delete_failed" in capsys.readouterr().err
    assert old.exists()


def test_second_setup_keeps_appending_to_same_file(tmp_path):
    """Two processes open the same file: the second open must not overwrite the first."""
    logger = logging.getLogger("test.source")
    log.setup(_log_cfg(tmp_path))
    log.event(logger, "first_process")
    log.setup(_log_cfg(tmp_path))
    log.event(logger, "second_process")

    content = next(iter(tmp_path.glob("*.log"))).read_text(encoding="utf-8")
    assert "first_process" in content and "second_process" in content


def test_measurement_process_sets_up_own_log(tmp_path):
    """The child process sets up logging: the real finding of 6f.

    `ui/measurement_process.run` runs in a separate process born with `spawn`, and
    that process does not inherit the logging state of the main process. If the setup
    line is deleted, this test says we are back to the days when all INFO telemetry of
    a measurement run from the teaching window silently dropped.

    The connection deliberately cannot be made (empty `robot_cfg`): `run` puts the
    exception on the queue and exits, but logging is set up before that.
    """
    from ui import measurement_process

    class _Queue:
        def __init__(self) -> None:
            self.messages = []

        def put(self, message) -> None:
            self.messages.append(message)

    class _Signal:
        def is_set(self) -> bool:
            return False

    answer = _Queue()
    cell_cfg = {"log": _log_cfg(tmp_path)}
    measurement_process.run(_Queue(), answer, _Signal(), {}, cell_cfg, {})

    assert list(tmp_path.glob("*.log")), "the child process opened no log file"
    assert answer.messages and answer.messages[0][0] == measurement_process.MESSAGE_ERROR
