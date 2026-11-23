"""Denetim sürecini süren ve cevaplarını Qt sinyaline çeviren köprü.

`arayuz/hucre_iscisi.py`'nin SADE kardeşi: denetimde durdurma, duraklatma ve
operatöre soru yok; tek bir istek (denetle) ve tek bir cevap var. İş ayrı
süreçte koşar; buradaki `QThread` yalnız cevap kuyruğunu boşaltır.

SÜREÇ `run()` İÇİNDE DOĞAR, kurucuda değil (hucre_iscisi.py'deki gerekçe):
işçiyi kuran her Qt testi bir PyBullet süreci açmasın.

Çocuk sessizce ölürse (`is_alive`) pencere "denetleniyor"da kalmaz; hata
sinyali gider.
"""

from __future__ import annotations

import logging
import multiprocessing
import queue
from typing import Any, Mapping, Optional

from PySide6.QtCore import QThread, Signal

from arayuz import denetim_sureci
from common import log as loglama

_kayitci = logging.getLogger("arayuz.denetim_iscisi")

_YOKLAMA_S = 0.1


class DenetimIscisi(QThread):
    hazir = Signal(float, object)  # kurulus_s, senaryo adları (liste)
    sonuc = Signal(object)  # DenetimPaketi
    basarisiz = Signal(str)
    tarif_degisti = Signal(str, int)  # tarif adı, delik adedi

    def __init__(
        self,
        robot_cfg: Mapping[str, Any],
        hucre_cfg: Mapping[str, Any],
        vision_cfg: Mapping[str, Any],
        parent: Optional[Any] = None,
        tarif_yolu: Optional[str] = None,
    ) -> None:
        super().__init__(parent)
        self._cfgler = (robot_cfg, hucre_cfg, vision_cfg)
        self._tarif_yolu = tarif_yolu
        baglam = multiprocessing.get_context("spawn")
        self._baglam = baglam
        self._istek_kuyrugu = baglam.Queue()
        self._cevap_kuyrugu = baglam.Queue()
        self._dur_olayi = baglam.Event()
        self._surec: Optional[Any] = None
        self._kapanis_istendi = False

    def denetle(self, senaryo: Optional[str] = None) -> None:
        self._istek_kuyrugu.put((denetim_sureci.ISTEK_DENETLE, senaryo))

    def tarif_degistir(self, tarif_yolu: str) -> None:
        """Bağlantıyı koparmadan denetlenecek tarifi değiştirir."""
        self._istek_kuyrugu.put((denetim_sureci.ISTEK_TARIF, tarif_yolu))

    def kapat(self) -> None:
        """Düzgün kapanış: çocuğa kapan der, bitmesini bekler."""
        self._kapanis_istendi = True
        self._istek_kuyrugu.put((denetim_sureci.ISTEK_KAPAN,))
        if self.isRunning():
            self.wait(10_000)

    def run(self) -> None:  # noqa: D102 — QThread giriş noktası
        robot_cfg, hucre_cfg, vision_cfg = self._cfgler
        self._surec = self._baglam.Process(
            target=denetim_sureci.kos,
            args=(
                self._istek_kuyrugu, self._cevap_kuyrugu, self._dur_olayi,
                dict(robot_cfg), dict(hucre_cfg), dict(vision_cfg), self._tarif_yolu,
            ),
            daemon=True,
        )
        self._surec.start()
        try:
            while True:
                try:
                    mesaj = self._cevap_kuyrugu.get(timeout=_YOKLAMA_S)
                except queue.Empty:
                    if not self._surec.is_alive():
                        if not self._kapanis_istendi:
                            self.basarisiz.emit("denetim sureci beklenmedik sekilde sonlandi")
                        return
                    continue
                if mesaj[0] == denetim_sureci.MESAJ_HAZIR:
                    self.hazir.emit(float(mesaj[1]), list(mesaj[2]))
                elif mesaj[0] == denetim_sureci.MESAJ_SONUC:
                    self.sonuc.emit(mesaj[1])
                elif mesaj[0] == denetim_sureci.MESAJ_TARIF:
                    self.tarif_degisti.emit(str(mesaj[1]), int(mesaj[2]))
                elif mesaj[0] == denetim_sureci.MESAJ_HATA:
                    self.basarisiz.emit(str(mesaj[1]))
                    if not self._surec.is_alive():
                        return
        finally:
            if self._surec is not None and self._surec.is_alive():
                self._surec.join(timeout=2.0)
                if self._surec.is_alive():
                    self._surec.terminate()
            loglama.olay(_kayitci, "denetim_iscisi_bitti")
