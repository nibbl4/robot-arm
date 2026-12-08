"""Parça tanıt sayfası: öğretme penceresini operatör ekranına sekme olarak takar.

GEÇİCİ TASARIM: içerideki `OgretmePenceresi` kendi (eski) görünümüyle olduğu
gibi durur; yalnız sarmalanır. Görünümü yeniden tasarlanırken bu dosya değil
`ui/teaching_window.py` değişir.

İç pencere ilk açılışta kurulur (`ac`), pencere açılırken değil: kurulumu
`delik_tipleri(vision_cfg)` okur ve operatör çoğu vardiyada bu sekmeye hiç
girmeyebilir.

Kol ve kamera bağlantısının kime ait olduğuna KABUK karar verir
(`ui/inspection_window.py`): bu sayfa yalnız "meşgulüm" ve "tarif
yazdım" der ve istenince `kapat()` ile kendi bağlantısını bırakır.
"""

from __future__ import annotations

from typing import Any, Callable, Mapping, Optional

from PySide6.QtCore import Qt, Signal
from PySide6.QtWidgets import QFrame, QScrollArea, QVBoxLayout

from ui.hmi_shell import Page
from ui.teaching_window import TeachingWindow


class TeachingPage(Page):
    busy_changed = Signal(bool)
    recipe_saved = Signal(object)  # yazılan tarifin yolu (Path)

    def __init__(
        self,
        robot_cfg: Mapping[str, Any],
        cell_cfg: Mapping[str, Any],
        vision_cfg: Mapping[str, Any],
        window_factory: Optional[Callable[[], Any]] = None,
        parent=None,
    ) -> None:
        super().__init__("ogretme", "Parça tanıt", "ogretme", (), parent)
        self._factory = window_factory or (
            lambda: TeachingWindow(robot_cfg, cell_cfg, vision_cfg)
        )
        self._inner: Optional[Any] = None
        self._vertical = QVBoxLayout(self)
        self._vertical.setContentsMargins(0, 0, 0, 0)

    def open_page(self) -> None:
        """İç pencereyi ilk kez kurar; sonraki çağrılarda bir şey yapmaz."""
        if self._inner is not None:
            return
        self._inner = self._factory()
        self._inner.busy_changed.connect(self.busy_changed)
        self._inner.recipe_saved.connect(self.recipe_saved)
        # Bağımsız pencere kendi asgari boyutunu (880x620) açıkça koyuyor ve
        # bu, yerleşimin gerçek asgarisini ezip satırları eziyordu (ölçüldü:
        # sayfa alanı 1280x800 pencerede 672 px, form daha yüksek). Asgariyi
        # sıfırlayıp sayfayı kaydırılabilir alana alıyoruz: sığmazsa kayar,
        # ezilmez.
        self._inner.setMinimumSize(0, 0)
        scroll_area = QScrollArea()
        scroll_area.setWidgetResizable(True)
        scroll_area.setFrameShape(QFrame.NoFrame)
        scroll_area.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        scroll_area.setWidget(self._inner)
        self._vertical.addWidget(scroll_area)

    def is_busy(self) -> bool:
        return self._inner is not None and self._inner.is_busy()

    def shut_down(self) -> None:
        """Ölçüm sürecini kapatır (varsa). Form olduğu gibi kalır."""
        if self._inner is not None:
            self._inner.shut_down()
