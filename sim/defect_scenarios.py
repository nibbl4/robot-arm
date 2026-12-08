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
    ("saglam", [PIN], [], None),
    ("acilmamis_vida", [PIN], [{"satir_sutun": SCREW, "tur": "acilmamis"}], "acilmamis"),
    ("kayma_0.5mm", [PIN], [{"satir_sutun": SCREW, "tur": "kaymis", "deger": 0.0005}], "kaymis"),
    ("kayma_1mm", [PIN], [{"satir_sutun": SCREW, "tur": "kaymis", "deger": 0.001}], "kaymis"),
    ("kayma_2mm", [PIN], [{"satir_sutun": SCREW, "tur": "kaymis", "deger": 0.002}], "kaymis"),
    ("kayma_4mm", [PIN], [{"satir_sutun": SCREW, "tur": "kaymis", "deger": 0.004}], "kaymis"),
    ("cap_x1.10", [PIN], [{"satir_sutun": SCREW, "tur": "buyuk", "deger": 1.10}], "cap_hatali"),
    ("cap_x1.25", [PIN], [{"satir_sutun": SCREW, "tur": "buyuk", "deger": 1.25}], "cap_hatali"),
    ("cap_x1.50", [PIN], [{"satir_sutun": SCREW, "tur": "buyuk", "deger": 1.50}], "cap_hatali"),
    ("pim_eksik", [], [], "ici_yanlis"),
    ("vida_dolu", [PIN, SCREW], [], "ici_yanlis"),
]


def find(name: str) -> tuple[str, list, list, Optional[str]]:
    for scenario in SCENARIOS:
        if scenario[0] == name:
            return scenario
    raise KeyError(f"bilinmeyen kusur senaryosu: {name}")
