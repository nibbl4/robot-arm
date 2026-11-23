"""Parça tanıt sayfası: öğretme penceresini operatör ekranına sekme olarak takar.

GEÇİCİ TASARIM: içerideki `OgretmePenceresi` kendi (eski) görünümüyle olduğu
gibi durur; yalnız sarmalanır. Görünümü yeniden tasarlanırken bu dosya değil
`arayuz/ogretme_penceresi.py` değişir.

İç pencere ilk açılışta kurulur (`ac`), pencere açılırken değil: kurulumu
`delik_tipleri(vision_cfg)` okur ve operatör çoğu vardiyada bu sekmeye hiç
girmeyebilir.

Kol ve kamera bağlantısının kime ait olduğuna KABUK karar verir
(`arayuz/denetim_penceresi.py`): bu sayfa yalnız "meşgulüm" ve "tarif
yazdım" der ve istenince `kapat()` ile kendi bağlantısını bırakır.
"""

from __future__ import annotations

from typing import Any, Callable, Mapping, Optional

from PySide6.QtCore import Signal
from PySide6.QtWidgets import QVBoxLayout

from arayuz.hmi_kabuk import Sayfa
from arayuz.ogretme_penceresi import OgretmePenceresi


class OgretmeSayfasi(Sayfa):
    mesgul_degisti = Signal(bool)
    kaydedildi = Signal(object)  # yazılan tarifin yolu (Path)

    def __init__(
        self,
        robot_cfg: Mapping[str, Any],
        hucre_cfg: Mapping[str, Any],
        vision_cfg: Mapping[str, Any],
        pencere_yapici: Optional[Callable[[], Any]] = None,
        parent=None,
    ) -> None:
        super().__init__("ogretme", "Parça tanıt", "ogretme", (), parent)
        self._yapici = pencere_yapici or (
            lambda: OgretmePenceresi(robot_cfg, hucre_cfg, vision_cfg)
        )
        self._ic: Optional[Any] = None
        self._dikey = QVBoxLayout(self)
        self._dikey.setContentsMargins(0, 0, 0, 0)

    def ac(self) -> None:
        """İç pencereyi ilk kez kurar; sonraki çağrılarda bir şey yapmaz."""
        if self._ic is not None:
            return
        self._ic = self._yapici()
        self._ic.mesgul_degisti.connect(self.mesgul_degisti)
        self._ic.kaydedildi.connect(self.kaydedildi)
        self._dikey.addWidget(self._ic)

    def mesgul_mu(self) -> bool:
        return self._ic is not None and self._ic.mesgul_mu()

    def kapat(self) -> None:
        """Ölçüm sürecini kapatır (varsa). Form olduğu gibi kalır."""
        if self._ic is not None:
            self._ic.kapat()
