"""Simülasyonda kusurlu parça senaryoları — kalite denetimini sınamak için.

Bu tablo SİMÜLASYONA aittir: gerçek hücrede kusuru parça getirir, biz
çizmeyiz. İki tüketicisi var: `app/measure_quality.py` (ölçüm) ve ekran süreci
(operatörün simülasyonda "kusurlu parça getir" demesi).

Delik adresleri `plaka_kucuk` tarifine göredir: (0,0) pim deliği, (1,1) bir
vida deliği. Başka bir parça için tablo o parçanın adreslerine göre yazılır.

`beklenen` alanı kalite hükmünün koyması gereken bulgu adıdır
(`skills/quality.py: BULGU_*`); sim katmanı yetenek katmanını import etmez,
bu yüzden düz metin. `tests/test_quality.py` ikisinin aynı kaldığını sınar.
"""

from __future__ import annotations

from typing import Optional

PIN = [0, 0]
SCREW = [1, 1]

# (ad, dolu_olanlar, kusurlar, beklenen bulgu | None = sağlam)
SCENARIOS: list[tuple[str, list, list, Optional[str]]] = [
    ("intact", [PIN], [], None),
    ("screw_not_drilled", [PIN], [{"row_col": SCREW, "type": "not_drilled"}], "not_drilled"),
    ("shift_0.5mm", [PIN], [{"row_col": SCREW, "type": "shifted", "value": 0.0005}], "shifted"),
    ("shift_1mm", [PIN], [{"row_col": SCREW, "type": "shifted", "value": 0.001}], "shifted"),
    ("shift_2mm", [PIN], [{"row_col": SCREW, "type": "shifted", "value": 0.002}], "shifted"),
    ("shift_4mm", [PIN], [{"row_col": SCREW, "type": "shifted", "value": 0.004}], "shifted"),
    (
        "diameter_x1.10",
        [PIN],
        [{"row_col": SCREW, "type": "oversized", "value": 1.10}],
        "wrong_diameter",
    ),
    (
        "diameter_x1.25",
        [PIN],
        [{"row_col": SCREW, "type": "oversized", "value": 1.25}],
        "wrong_diameter",
    ),
    (
        "diameter_x1.50",
        [PIN],
        [{"row_col": SCREW, "type": "oversized", "value": 1.50}],
        "wrong_diameter",
    ),
    ("pin_missing", [], [], "wrong_content"),
    ("screw_filled", [PIN, SCREW], [], "wrong_content"),
]


def find(name: str) -> tuple[str, list, list, Optional[str]]:
    for scenario in SCENARIOS:
        if scenario[0] == name:
            return scenario
    raise KeyError(f"bilinmeyen kusur senaryosu: {name}")
