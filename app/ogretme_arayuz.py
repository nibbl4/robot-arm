"""Öğretme arayüzünün giriş noktası — operatörün çalıştırdığı tek komut.

    .venv/bin/python app/ogretme_arayuz.py

PROJE.md §2 madde 8'in kapatılmamış yarısı buradan kapanıyor: bugüne kadar
yeni parça tanıtmak 12 bayraklı bir komut satırı yazmayı gerektiriyordu
(§10). Bu betik hiçbir bayrak almaz ve almamalı — bayrak alsaydı kapatmaya
çalıştığı sorunu yeniden üretirdi.

Pencerenin kendisi `arayuz/ogretme_penceresi.py`'de; burada yalnız ayarlar
okunur ve QApplication kurulur. `app/panel.py`'nin kalıbı: uygulama betiği
ince, mantık aşağıda.
"""

from __future__ import annotations

import logging
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from common import ayarlar  # noqa: E402
from common import log as loglama  # noqa: E402

_kayitci = logging.getLogger("app.ogretme_arayuz")


def main(argv: list[str] | None = None) -> int:
    robot_cfg = ayarlar.yukle("robot.yaml")
    hucre_cfg = ayarlar.yukle("cell.yaml")
    vision_cfg = ayarlar.yukle("vision.yaml")
    loglama.kur(ayarlar.al(hucre_cfg, "log"))

    # PyBullet penceresi AÇILMAZ: ölçüm arka planda koşuyor ve macOS'ta iki
    # ayrı pencere sistemi (Qt + PyBullet GUI) aynı süreçte olay döngüsü için
    # yarışır. Operatörün göreceği tek pencere Qt'nin penceresidir.
    hucre_cfg["simulasyon"]["gui"] = False
    hucre_cfg["simulasyon"]["gercek_zamanli"] = False

    from PySide6.QtWidgets import QApplication

    from arayuz.ogretme_penceresi import OgretmePenceresi

    uygulama = QApplication(list(argv) if argv is not None else sys.argv)
    pencere = OgretmePenceresi(robot_cfg, hucre_cfg, vision_cfg)
    pencere.show()
    loglama.olay(_kayitci, "ogretme_arayuzu_acildi")
    return int(uygulama.exec())


if __name__ == "__main__":
    sys.exit(main())
