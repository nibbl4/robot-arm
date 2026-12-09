"""Structured logging. print is not used (PROJECT.md §12).

Each line holds a timestamp, level, process id, source, event type and
key=value fields. The format can be parsed by a machine later: data such as
the cycle number or a measured error is written as a field, not buried in a
sentence.

Lines also go to a file (phase 18, PR 6f), so closing the terminal does not
lose the answer to "which hole was skipped last night, and why". An industrial
cell needs a permanent audit trail.

The layout is one file per day, `logs/2026-09-25.log`. The reason is the
number of processes: the teaching window runs the measurement in a separate
process (ui/measurement_process.py) and two processes write logs at once.

  - The file name comes from the date, not from rotation. With a rotating file
    (`RotatingFileHandler`) two processes try to rotate at the same time and
    lines are lost; with a date based name there is nothing to rotate.
  - Both processes open the same file with `O_APPEND`. On POSIX, appends below
    PIPE_BUF (4096 bytes) are atomic and log lines are far below that, so
    lines do not interleave.
  - Each line carries `pid=`, which tells which process wrote it.

Two alternatives were rejected:

  One file per process: ownership is clear, but looking into one incident
  means merging two files by timestamp. The first move in a field
  investigation is "look at last night", so a single file was chosen.
  A single writer behind a queue: the child sends its logs to the parent over
  the reply queue. It gives the cleanest file but adds a message type,
  dispatch in the pump, and the condition "if the pump dies the child goes
  silent". That is far more than is needed today.
"""

from __future__ import annotations

import logging
import time
from pathlib import Path
from typing import Any

from common import settings

# Root against which the log directory is resolved. Same pattern as
# `settings.CONFIG_ROOT`, and a module constant for the same reason: tests
# point it at a temporary directory with `monkeypatch.setattr`
# (tests/conftest.py), so a test run writes no logs into the repository.
LOG_ROOT = settings.REPO_ROOT

# Extension of the log files. Retention cleanup touches only this extension.
_EXTENSION = ".log"

_logger = logging.getLogger("common.log")


def setup(log_cfg: dict[str, Any]) -> None:
    """Sets up the root logger with the level, format and file layout from settings.

    The signature did not change in phase 18, PR 6: fourteen entry points call
    `log.setup(settings.get(cell_cfg, "log"))`, and since the file layout comes
    from the settings none of them had to be touched.

    A child process calls it too. A process started with `spawn` does not inherit
    the parent's logging state; without setup the root logger has no handler and
    Python's `lastResort` takes over (level WARNING, no format). Measured on a
    fresh interpreter (2026-09-25):

        root handlers= []  root level= 30 (WARNING)
        INFO passes= False | DEBUG= False | WARNING= True

    So in a child without setup all INFO telemetry is silently dropped.
    """
    handlers: list[logging.Handler] = [logging.StreamHandler()]
    file_cfg = settings.get(log_cfg, "file")
    directory = None
    if bool(settings.get(file_cfg, "enabled")):
        directory = _directory(file_cfg)
        handlers.append(
            logging.FileHandler(_daily_file(directory, file_cfg), encoding="utf-8")
        )

    logging.basicConfig(
        level=getattr(logging, str(settings.get(log_cfg, "level")).upper()),
        format=settings.get(log_cfg, "format"),
        datefmt=settings.get(log_cfg, "time_format"),
        handlers=handlers,
        force=True,
    )

    # Retention cleanup runs after setup, so that anything that goes wrong
    # while deleting can itself be logged.
    if directory is not None:
        _delete_old(directory, int(settings.get(file_cfg, "retention_days")))


def event(logger: logging.Logger, event_kind: str, /, **data: Any) -> None:
    """Writes an event at INFO level as field=value pairs.

    Sample output::

        2026-08-07 15:12:03 INFO pid=31245 app.demo pose_started name=above_table
    """
    _write(logger, logging.INFO, event_kind, data)


def warning(logger: logging.Logger, event_kind: str, /, **data: Any) -> None:
    """Same format as event(), at WARNING level."""
    _write(logger, logging.WARNING, event_kind, data)


def error(logger: logging.Logger, event_kind: str, /, **data: Any) -> None:
    """Same format as event(), at ERROR level."""
    _write(logger, logging.ERROR, event_kind, data)


def _write(logger: logging.Logger, level: int, event_kind: str, data: dict[str, Any]) -> None:
    fields = " ".join(f"{name}={_format_fields(value)}" for name, value in data.items())
    logger.log(level, "%s %s", event_kind, fields)


def _format_fields(value: Any) -> str:
    """Writes numbers readably and sequences as one piece (keeps the field separator intact)."""
    if isinstance(value, float):
        return f"{value:.6g}"
    if isinstance(value, (list, tuple)):
        return "[" + ",".join(_format_fields(item) for item in value) + "]"
    text = str(value)
    return text.replace(" ", "_") if " " in text else text


# --- file -----------------------------------------------------------------


def _directory(file_cfg: dict[str, Any]) -> Path:
    directory = Path(str(settings.get(file_cfg, "directory")))
    if not directory.is_absolute():
        directory = LOG_ROOT / directory
    directory.mkdir(parents=True, exist_ok=True)
    return directory


def _daily_file(directory: Path, file_cfg: dict[str, Any]) -> Path:
    """Today's file. The name comes from the format in settings, no constant in code."""
    name = time.strftime(str(settings.get(file_cfg, "name_format")))
    return directory / f"{name}{_EXTENSION}"


def _delete_old(directory: Path, retention_days: int) -> None:
    """Deletes log files older than the retention period.

    Age is read from `mtime`, not from the file name: the name format comes from
    settings, and if it changes one day the old names can no longer be parsed and
    those files would pile up forever. The last write time does not depend on the
    name format.

    Only `*.log` is deleted: if `directory` is pointed at a full folder by
    mistake, cleanup must not take unrelated files with it.

    An error here does not bring down the application. Logging must not be what
    stops the work: on a cell in the field, a full disk or a permission problem
    should cost a warning line, not the measurement.
    """
    if retention_days <= 0:
        return
    limit_s = time.time() - retention_days * 86400.0
    try:
        old_files = [
            file
            for file in directory.glob(f"*{_EXTENSION}")
            if file.is_file() and file.stat().st_mtime < limit_s
        ]
    except OSError as reason:
        warning(_logger, "log_cleanup_failed", directory=str(directory), reason=str(reason))
        return

    for file in old_files:
        try:
            file.unlink()
        except OSError as reason:
            warning(_logger, "log_file_delete_failed", file=str(file), reason=str(reason))
            continue
        event(_logger, "old_log_deleted", file=file.name, retention_days=retention_days)

