"""Olaylar sayfası: oturumdaki her hüküm, hata ve bağlantı bilgisi, yeniden eskiye.

Veri zaten ekranda üretiliyordu ama bir yerde tutulmuyordu: operatör bir
KALDI'yı gözden kaçırırsa geri dönüp bakamazdı. Bu sayfa onu tutar. Bellekte
kalır (dosyaya yazmaz); kapanınca gider, çünkü kalıcı kayıt ayrı bir iş.

Satırların METNİ `ui/inspection_view.py`'de üretilir; burada yalnız
gösterilir.
"""

from __future__ import annotations

import time
from typing import Any, Mapping, Optional

from PySide6.QtCore import Qt
from PySide6.QtGui import QBrush, QColor
from PySide6.QtWidgets import (
    QAbstractItemView,
    QHeaderView,
    QLabel,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
)

from ui import fonts
from ui import inspection_view as view
from ui.hmi_shell import Page, panel_yap

_COLUMNS = ("Saat", "Tür", "Olay")


class EventPage(Page):
    def __init__(
        self,
        hmi_cfg: Mapping[str, Any],
        palet: Mapping[str, str],
        max_quantity: int,
        parent=None,
    ) -> None:
        super().__init__("olaylar", "Olaylar", "olaylar", (), parent)
        self._r = palet
        self._hmi_cfg = hmi_cfg
        self._max_rows = max_quantity
        self._rows: list[view.EventRow] = []

        panel, vertical, self._meta = panel_yap(hmi_cfg, "Olay kaydı")
        self._empty_label = QLabel(
            "Henüz olay yok.\nBağlantı ve her denetim burada, yeniden eskiye listelenir."
        )
        self._empty_label.setObjectName("aciklama")
        self._empty_label.setAlignment(Qt.AlignCenter)

        t = QTableWidget(0, len(_COLUMNS))
        t.setObjectName("olayTablosu")
        t.setAccessibleName("Olay kaydı")
        t.setHorizontalHeaderLabels(list(_COLUMNS))
        t.verticalHeader().setVisible(False)
        t.verticalHeader().setDefaultSectionSize(36)
        t.setShowGrid(False)
        t.setEditTriggers(QAbstractItemView.NoEditTriggers)
        t.setSelectionMode(QAbstractItemView.NoSelection)
        t.setFocusPolicy(Qt.NoFocus)
        t.setWordWrap(False)
        t.setTextElideMode(Qt.ElideRight)
        title_text = t.horizontalHeader()
        title_text.setHighlightSections(False)
        title_text.setDefaultAlignment(Qt.AlignLeft | Qt.AlignVCenter)
        title_text.setSectionsClickable(False)
        title_text.setSectionResizeMode(QHeaderView.Fixed)
        t.setColumnWidth(0, 110)
        t.setColumnWidth(1, 90)
        title_text.setSectionResizeMode(2, QHeaderView.Stretch)
        self._table = t
        t.hide()

        vertical.addWidget(self._empty_label, 1)
        vertical.addWidget(t, 1)
        layout_math = QVBoxLayout(self)
        layout_math.setContentsMargins(6, 6, 6, 6)
        layout_math.addWidget(panel, 1)
        self._meta.setText("0 kayıt")

    def add(self, row: view.EventRow) -> None:
        self._rows.append(row)
        if len(self._rows) > self._max_rows:
            del self._rows[0]
            self._table.removeRow(self._table.rowCount() - 1)
        self._table.insertRow(0)
        color = {
            "kotu": self._r["kotu_metin"],
            "dikkat": self._r["dikkat_metin"],
            "iyi": self._r["iyi_metin"],
        }.get(row.tone, self._r["yazi_ikincil"])
        values = (time.strftime("%H:%M:%S"), row.round_no, row.text)
        for j, text in enumerate(values):
            item = QTableWidgetItem(text)
            item.setTextAlignment(Qt.AlignLeft | Qt.AlignVCenter)
            if j == 0:
                item.setFont(fonts.font(self._hmi_cfg, "teknik", "baslik", 400))
            item.setForeground(
                QBrush(
                    QColor(
                        self._r["yazi_ikincil"]
                        if j == 0
                        else (color if j == 1 else self._r["yazi"])
                    )
                )
            )
            if j == 2:
                item.setToolTip(text)
            self._table.setItem(0, j, item)
        self._empty_label.hide()
        self._table.show()
        self._meta.setText(f"{len(self._rows)} kayıt")

    def lines(self) -> list[view.EventRow]:
        return list(self._rows)

    def numbers(self) -> tuple[int, int, int]:
        return view.event_counts(self._rows)
