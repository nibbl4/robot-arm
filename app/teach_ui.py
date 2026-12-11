"""Entry point of the teaching interface: the only command the operator runs.

    .venv/bin/python app/teach_ui.py

This closes the open half of PROJECT.md §2 item 8: until now introducing a new part
required writing a command line with 12 flags (§10). This script takes no flags and
should not: with flags it would recreate the problem it is meant to close.

The window itself is in `ui/teaching_window.py`; here only the settings are read
and the QApplication built. The pattern of `app/panel.py`: the application script
is thin, the logic is below.
"""

from __future__ import annotations

import logging
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from common import (
    log,  # noqa: E402
    settings,  # noqa: E402
)

_logger = logging.getLogger("app.teach_ui")


def main(argv: list[str] | None = None) -> int:
    robot_cfg = settings.load("robot.yaml")
    cell_cfg = settings.load("cell.yaml")
    vision_cfg = settings.load("vision.yaml")
    log.setup(settings.get(cell_cfg, "log"))

    # No PyBullet window is opened: the measurement runs in the background, and on
    # macOS two window systems (Qt + PyBullet GUI) in the same process compete for the
    # event loop. The only window the operator sees is the Qt one.
    cell_cfg["simulation"]["gui"] = False
    cell_cfg["simulation"]["real_time"] = False

    from PySide6.QtWidgets import QApplication

    from ui.teaching_window import TeachingWindow

    application = QApplication(list(argv) if argv is not None else sys.argv)
    window_obj = TeachingWindow(robot_cfg, cell_cfg, vision_cfg)
    window_obj.show()
    log.event(_logger, "teaching_ui_opened")
    return int(application.exec())


if __name__ == "__main__":
    sys.exit(main())
