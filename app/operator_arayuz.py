"""Operatör ekranının giriş noktası — operatörün çalıştırdığı tek komut.

    .venv/bin/python app/operator_arayuz.py

Tek pencere, alt çubukta sekmeler: Denetim (parçaya bak, hüküm göster),
Parça tanıt (yeni plaka tipini ölç ve kaydet), Olaylar. Kol ve kamerayı aynı
anda tek sekme tutar. Hiçbir bayrak almaz (app/ogretme_arayuz.py'nin kuralı).
Denetim sekmesinde kol hareket etmez; Parça tanıt'ta ölçüm sırasında eder.
Pencerenin kendisi `arayuz/denetim_penceresi.py`'de.

`app/ogretme_arayuz.py` mühendis için yalın öğretme penceresi olarak kalır.
"""

from __future__ import annotations

import logging
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from common import ayarlar  # noqa: E402
from common import log as loglama  # noqa: E402

_kayitci = logging.getLogger("app.operator_arayuz")


def main(argv: list[str] | None = None) -> int:
    robot_cfg = ayarlar.yukle("robot.yaml")
    hucre_cfg = ayarlar.yukle("cell.yaml")
    vision_cfg = ayarlar.yukle("vision.yaml")
    loglama.kur(ayarlar.al(hucre_cfg, "log"))

    # PyBullet penceresi AÇILMAZ (app/ogretme_arayuz.py'deki gerekçe).
    hucre_cfg["simulasyon"]["gui"] = False
    hucre_cfg["simulasyon"]["gercek_zamanli"] = False

    from PySide6.QtWidgets import QApplication

    from arayuz.denetim_penceresi import DenetimPenceresi

    uygulama = QApplication(list(argv) if argv is not None else sys.argv)
    pencere = DenetimPenceresi(robot_cfg, hucre_cfg, vision_cfg)
    pencere.show()
    loglama.olay(_kayitci, "operator_arayuzu_acildi")
    return int(uygulama.exec())


if __name__ == "__main__":
    sys.exit(main())
