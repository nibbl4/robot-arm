"""Operatör ekranının giriş noktası — operatörün çalıştırdığı tek komut.

    .venv/bin/python app/operator_ui.py

Tek pencere, alt çubukta sekmeler: Denetim (parçaya bak, hüküm göster),
Parça tanıt (yeni plaka tipini ölç ve kaydet), Olaylar. Kol ve kamerayı aynı
anda tek sekme tutar. Hiçbir bayrak almaz (app/teach_ui.py'nin kuralı).
Denetim sekmesinde kol hareket etmez; Parça tanıt'ta ölçüm sırasında eder.
Pencerenin kendisi `ui/inspection_window.py`'de.

`app/teach_ui.py` mühendis için yalın öğretme penceresi olarak kalır.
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

    # PyBullet penceresi AÇILMAZ (app/teach_ui.py'deki gerekçe).
    cell_cfg["simulasyon"]["gui"] = False
    cell_cfg["simulasyon"]["gercek_zamanli"] = False

    from PySide6.QtWidgets import QApplication

    from ui.inspection_window import InspectionWindow

    application = QApplication(list(argv) if argv is not None else sys.argv)
    window_obj = InspectionWindow(robot_cfg, cell_cfg, vision_cfg)
    window_obj.show()
    log.event(_logger, "operator_arayuzu_acildi")
    return int(application.exec())


if __name__ == "__main__":
    sys.exit(main())
