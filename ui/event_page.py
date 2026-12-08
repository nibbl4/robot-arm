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
from ui.hmi_shell import Page, make_panel

_COLUMNS = ("Time", "Type", "Event")


class EventPage(Page):
    def __init__(
        self,
        hmi_cfg: Mapping[str, Any],
        palette: Mapping[str, str],
        max_quantity: int,
        parent=None,
    ) -> None:
        super().__init__("events", "Events", "events", (), parent)
        self._r = palette
        self._hmi_cfg = hmi_cfg
        self._max_rows = max_quantity
        self._rows: list[view.EventRow] = []

        panel, vertical, self._meta = make_panel(hmi_cfg, "Event log")
        self._empty_label = QLabel(
            "No events yet.\nThe connection and every inspection are listed here, newest first."
        )
        self._empty_label.setObjectName("description")
        self._empty_label.setAlignment(Qt.AlignCenter)

        t = QTableWidget(0, len(_COLUMNS))
        t.setObjectName("eventTable")
        t.setAccessibleName("Event log")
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
        self._meta.setText("0 records")

    def add(self, row: view.EventRow) -> None:
        self._rows.append(row)
        if len(self._rows) > self._max_rows:
            del self._rows[0]
            self._table.removeRow(self._table.rowCount() - 1)
        self._table.insertRow(0)
        color = {
            "bad": self._r["bad_text"],
            "caution": self._r["caution_text"],
            "good": self._r["good_text"],
        }.get(row.tone, self._r["text_secondary"])
        values = (time.strftime("%H:%M:%S"), row.round_no, row.text)
        for j, text in enumerate(values):
            item = QTableWidgetItem(text)
            item.setTextAlignment(Qt.AlignLeft | Qt.AlignVCenter)
            if j == 0:
                item.setFont(fonts.font(self._hmi_cfg, "mono", "title", 400))
            item.setForeground(
                QBrush(
                    QColor(
                        self._r["text_secondary"]
                        if j == 0
                        else (color if j == 1 else self._r["text"])
                    )
                )
            )
            if j == 2:
                item.setToolTip(text)
            self._table.setItem(0, j, item)
        self._empty_label.hide()
        self._table.show()
        self._meta.setText(f"{len(self._rows)} records")

    def lines(self) -> list[view.EventRow]:
        return list(self._rows)

    def numbers(self) -> tuple[int, int, int]:
        return view.event_counts(self._rows)
