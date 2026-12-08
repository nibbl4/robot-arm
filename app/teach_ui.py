"""Öğretme arayüzünün giriş noktası — operatörün çalıştırdığı tek komut.

    .venv/bin/python app/teach_ui.py

PROJE.md §2 madde 8'in kapatılmamış yarısı buradan kapanıyor: bugüne kadar
yeni parça tanıtmak 12 bayraklı bir komut satırı yazmayı gerektiriyordu
(§10). Bu betik hiçbir bayrak almaz ve almamalı — bayrak alsaydı kapatmaya
çalıştığı sorunu yeniden üretirdi.

Pencerenin kendisi `ui/teaching_window.py`'de; burada yalnız ayarlar
okunur ve QApplication kurulur. `app/panel.py`'nin kalıbı: uygulama betiği
ince, mantık aşağıda.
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

    # PyBullet penceresi AÇILMAZ: ölçüm arka planda koşuyor ve macOS'ta iki
    # ayrı pencere sistemi (Qt + PyBullet GUI) aynı süreçte olay döngüsü için
    # yarışır. Operatörün göreceği tek pencere Qt'nin penceresidir.
    cell_cfg["simulasyon"]["gui"] = False
    cell_cfg["simulasyon"]["gercek_zamanli"] = False

    from PySide6.QtWidgets import QApplication

    from ui.teaching_window import TeachingWindow

    application = QApplication(list(argv) if argv is not None else sys.argv)
    window_obj = TeachingWindow(robot_cfg, cell_cfg, vision_cfg)
    window_obj.show()
    log.event(_logger, "ogretme_arayuzu_acildi")
    return int(application.exec())


if __name__ == "__main__":
    sys.exit(main())
