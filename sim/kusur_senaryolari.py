"""Simülasyonda kusurlu parça senaryoları — kalite denetimini sınamak için.

Bu tablo SİMÜLASYONA aittir: gerçek hücrede kusuru parça getirir, biz
çizmeyiz. İki tüketicisi var: `app/kalite_olcum.py` (ölçüm) ve ekran süreci
(operatörün simülasyonda "kusurlu parça getir" demesi).

Delik adresleri `plaka_kucuk` tarifine göredir: (0,0) pim deliği, (1,1) bir
vida deliği. Başka bir parça için tablo o parçanın adreslerine göre yazılır.

`beklenen` alanı kalite hükmünün koyması gereken bulgu adıdır
(`yetenek/kalite.py: BULGU_*`); sim katmanı yetenek katmanını import etmez,
bu yüzden düz metin. `tests/test_kalite.py` ikisinin aynı kaldığını sınar.
"""

from __future__ import annotations

from typing import Optional

PIM = [0, 0]
VIDA = [1, 1]

# (ad, dolu_olanlar, kusurlar, beklenen bulgu | None = sağlam)
SENARYOLAR: list[tuple[str, list, list, Optional[str]]] = [
    ("saglam", [PIM], [], None),
    ("acilmamis_vida", [PIM], [{"satir_sutun": VIDA, "tur": "acilmamis"}], "acilmamis"),
    ("kayma_0.5mm", [PIM], [{"satir_sutun": VIDA, "tur": "kaymis", "deger": 0.0005}], "kaymis"),
    ("kayma_1mm", [PIM], [{"satir_sutun": VIDA, "tur": "kaymis", "deger": 0.001}], "kaymis"),
    ("kayma_2mm", [PIM], [{"satir_sutun": VIDA, "tur": "kaymis", "deger": 0.002}], "kaymis"),
    ("kayma_4mm", [PIM], [{"satir_sutun": VIDA, "tur": "kaymis", "deger": 0.004}], "kaymis"),
    ("cap_x1.10", [PIM], [{"satir_sutun": VIDA, "tur": "buyuk", "deger": 1.10}], "cap_hatali"),
    ("cap_x1.25", [PIM], [{"satir_sutun": VIDA, "tur": "buyuk", "deger": 1.25}], "cap_hatali"),
    ("cap_x1.50", [PIM], [{"satir_sutun": VIDA, "tur": "buyuk", "deger": 1.50}], "cap_hatali"),
    ("pim_eksik", [], [], "ici_yanlis"),
    ("vida_dolu", [PIM, VIDA], [], "ici_yanlis"),
]


def bul(ad: str) -> tuple[str, list, list, Optional[str]]:
    for senaryo in SENARYOLAR:
        if senaryo[0] == ad:
            return senaryo
    raise KeyError(f"bilinmeyen kusur senaryosu: {ad}")
