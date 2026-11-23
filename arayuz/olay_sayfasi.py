"""Olaylar sayfası: oturumdaki her hüküm, hata ve bağlantı bilgisi, yeniden eskiye.

Veri zaten ekranda üretiliyordu ama bir yerde tutulmuyordu: operatör bir
KALDI'yı gözden kaçırırsa geri dönüp bakamazdı. Bu sayfa onu tutar. Bellekte
kalır (dosyaya yazmaz); kapanınca gider, çünkü kalıcı kayıt ayrı bir iş.

Satırların METNİ `arayuz/denetim_gorunumu.py`'de üretilir; burada yalnız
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

from arayuz import denetim_gorunumu as gorunum
from arayuz import yazi
from arayuz.hmi_kabuk import Sayfa, panel_yap

_SUTUNLAR = ("Saat", "Tür", "Olay")


class OlaySayfasi(Sayfa):
    def __init__(
        self,
        hmi_cfg: Mapping[str, Any],
        palet: Mapping[str, str],
        azami_adet: int,
        parent=None,
    ) -> None:
        super().__init__("olaylar", "Olaylar", "olaylar", (), parent)
        self._r = palet
        self._hmi_cfg = hmi_cfg
        self._azami = azami_adet
        self._satirlar: list[gorunum.OlaySatiri] = []

        panel, dikey, self._meta = panel_yap(hmi_cfg, "Olay kaydı")
        self._bos = QLabel("Henüz olay yok.\nBağlantı ve her denetim burada, yeniden eskiye listelenir.")
        self._bos.setObjectName("aciklama")
        self._bos.setAlignment(Qt.AlignCenter)

        t = QTableWidget(0, len(_SUTUNLAR))
        t.setObjectName("olayTablosu")
        t.setAccessibleName("Olay kaydı")
        t.setHorizontalHeaderLabels(list(_SUTUNLAR))
        t.verticalHeader().setVisible(False)
        t.verticalHeader().setDefaultSectionSize(36)
        t.setShowGrid(False)
        t.setEditTriggers(QAbstractItemView.NoEditTriggers)
        t.setSelectionMode(QAbstractItemView.NoSelection)
        t.setFocusPolicy(Qt.NoFocus)
        t.setWordWrap(False)
        t.setTextElideMode(Qt.ElideRight)
        baslik = t.horizontalHeader()
        baslik.setHighlightSections(False)
        baslik.setDefaultAlignment(Qt.AlignLeft | Qt.AlignVCenter)
        baslik.setSectionsClickable(False)
        baslik.setSectionResizeMode(QHeaderView.Fixed)
        t.setColumnWidth(0, 110)
        t.setColumnWidth(1, 90)
        baslik.setSectionResizeMode(2, QHeaderView.Stretch)
        self._tablo = t
        t.hide()

        dikey.addWidget(self._bos, 1)
        dikey.addWidget(t, 1)
        yerlesim = QVBoxLayout(self)
        yerlesim.setContentsMargins(6, 6, 6, 6)
        yerlesim.addWidget(panel, 1)
        self._meta.setText("0 kayıt")

    def ekle(self, satir: gorunum.OlaySatiri) -> None:
        self._satirlar.append(satir)
        if len(self._satirlar) > self._azami:
            del self._satirlar[0]
            self._tablo.removeRow(self._tablo.rowCount() - 1)
        self._tablo.insertRow(0)
        renk = {
            "kotu": self._r["kotu_metin"],
            "dikkat": self._r["dikkat_metin"],
            "iyi": self._r["iyi_metin"],
        }.get(satir.ton, self._r["yazi_ikincil"])
        degerler = (time.strftime("%H:%M:%S"), satir.tur, satir.metin)
        for j, metin in enumerate(degerler):
            oge = QTableWidgetItem(metin)
            oge.setTextAlignment(Qt.AlignLeft | Qt.AlignVCenter)
            if j == 0:
                oge.setFont(yazi.font(self._hmi_cfg, "teknik", "baslik", 400))
            oge.setForeground(QBrush(QColor(self._r["yazi_ikincil"] if j == 0 else (renk if j == 1 else self._r["yazi"]))))
            if j == 2:
                oge.setToolTip(metin)
            self._tablo.setItem(0, j, oge)
        self._bos.hide()
        self._tablo.show()
        self._meta.setText(f"{len(self._satirlar)} kayıt")

    def satirlar(self) -> list[gorunum.OlaySatiri]:
        return list(self._satirlar)

    def sayilar(self) -> tuple[int, int, int]:
        return gorunum.olay_sayilari(self._satirlar)
