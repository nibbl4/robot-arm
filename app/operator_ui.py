"""Entry point of the operator screen: the only command the operator runs.

    .venv/bin/python app/operator_ui.py

One window with tabs in the bottom bar: inspection (look at a part and show the
verdict), teaching (measure and save a new plate type) and events. Only one tab
holds the arm and camera at a time. It takes no flags (the rule of
app/teach_ui.py). In the inspection tab the arm does not move; in teaching it does
during measurement. The window itself is in `ui/inspection_window.py`.

`app/teach_ui.py` stays as the plain teaching window for the engineer.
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

_logger = logging.getLogger("app.operator_ui")


def main(argv: list[str] | None = None) -> int:
    robot_cfg = settings.load("robot.yaml")
    cell_cfg = settings.load("cell.yaml")
    vision_cfg = settings.load("vision.yaml")
    log.setup(settings.get(cell_cfg, "log"))

    # No PyBullet window is opened (reason in app/teach_ui.py).
    cell_cfg["simulation"]["gui"] = False
    cell_cfg["simulation"]["real_time"] = False

    from PySide6.QtWidgets import QApplication

    from ui.inspection_window import InspectionWindow

    application = QApplication(list(argv) if argv is not None else sys.argv)
    window_obj = InspectionWindow(robot_cfg, cell_cfg, vision_cfg)
    window_obj.show()
    log.event(_logger, "operator_ui_opened")
    return int(application.exec())


if __name__ == "__main__":
    sys.exit(main())
