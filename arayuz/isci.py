"""Ölçümü ayrı süreçte koşturup ilerlemesini sinyale çeviren köprü.

Ölçüm kolu üç tarama pozuna götürüp 12 kare alıyor ve **7.2 saniye** sürüyor
(ölçüldü). O süre boyunca pencerenin yanıt vermesi gerekir; yoksa macOS
uygulamayı "yanıt vermiyor" sayar ve operatör programın çöktüğünü sanıp
kapatır.

İşi yapan ayrı bir SÜREÇTİR, iş parçacığı değil — gerekçesi ve ölçümü
`arayuz/olcum_sureci.py`'de. Buradaki `QThread` yalnızca çocuk sürecin
kuyruğunu boşaltır: kendisi hiç iş yapmadığı için GIL'i tutmaz ve arayüz
akıcı kalır.
"""

from __future__ import annotations

import logging
import multiprocessing
import queue
from typing import Any, Mapping, Optional

from PySide6.QtCore import QThread, Signal

from common import ayarlar
from common import log as loglama
from yetenek import ogretme as cekirdek

from arayuz import olcum_sureci

_kayitci = logging.getLogger("arayuz.isci")

# Kuyruğu bu aralıkla yoklarız. Sayı bir eşik değil, yalnız çocuk sürecin
# ölüp ölmediğine ne sıklıkla bakılacağıdır; ilerleme mesajları beklemeden
# gelir.
_YOKLAMA_S = 0.1

IPTAL_MESAJI = "olcum iptal edildi"


class OlcumIscisi(QThread):
    """Ölçümü ayrı süreçte koşturur, ilerlemeyi Qt sinyaline çevirir.

    Çekirdek Qt tanımaz: ona `Ilerleme` diye sade bir geri çağrı verilir
    (`Callable[[str, int, int], None]`). Sınır burasıdır — çekirdeğe Qt
    sızsaydı aynı ölçüm komut satırından koşamaz hâle gelirdi.
    """

    ilerledi = Signal(str, int, int)
    tamamlandi = Signal(object)
    basarisiz = Signal(str)

    def __init__(
        self,
        beyan: cekirdek.Beyan,
        robot_cfg: Mapping[str, Any],
        hucre_cfg: Mapping[str, Any],
        vision_cfg: Mapping[str, Any],
        parent: Optional[Any] = None,
    ) -> None:
        super().__init__(parent)
        self._beyan = beyan
        self._robot_cfg = robot_cfg
        self._hucre_cfg = hucre_cfg
        self._vision_cfg = vision_cfg
        self._azami_s = float(
            ayarlar.al(vision_cfg, "ogretme.azami_olcum_suresi_s")
        )
        self._surec: Optional[Any] = None
        self._iptal = False

    def iptal_et(self) -> None:
        """Ölçümü durdurur. Süreç olduğu için bu GERÇEKTEN mümkün.

        Koşan bir iş parçacığını güvenle öldürmenin yolu yoktur; PyBullet
        çağrısının ortasında kesilmiş bir iş parçacığı süreci bozar. Ayrı
        süreç sonlandırılabilir ve kolun bağlantısı onunla birlikte kapanır.
        """
        self._iptal = True
        surec = self._surec
        if surec is not None and surec.is_alive():
            surec.terminate()

    def run(self) -> None:
        baglam = multiprocessing.get_context("spawn")
        kuyruk = baglam.Queue()
        # daemon: pencere kapatılırsa ölçüm süreci arkada kalmaz.
        self._surec = baglam.Process(
            target=olcum_sureci.olc,
            args=(
                kuyruk,
                self._beyan,
                dict(self._robot_cfg),
                dict(self._hucre_cfg),
                dict(self._vision_cfg),
            ),
            daemon=True,
        )
        self._surec.start()
        try:
            self._kuyrugu_bosalt(kuyruk)
        finally:
            self._surec.join(timeout=_YOKLAMA_S * 10)
            if self._surec.is_alive():
                self._surec.kill()
            # Kuyruk kapatılmazsa işletim sistemi semaforları sızar ve
            # Python kapanışta uyarı basar; her ölçümde bir tane birikirdi.
            kuyruk.close()
            kuyruk.join_thread()

    def _kuyrugu_bosalt(self, kuyruk) -> None:
        gecen_s = 0.0
        while True:
            try:
                mesaj = kuyruk.get(timeout=_YOKLAMA_S)
            except queue.Empty:
                gecen_s += _YOKLAMA_S
                if self._iptal:
                    self.basarisiz.emit(IPTAL_MESAJI)
                    return
                if not self._surec.is_alive():
                    # Süreç mesaj bırakmadan öldü: bellek, sinyal ya da
                    # çökme. Sessiz kalınsaydı pencere sonsuza kadar
                    # "ölçülüyor" derdi.
                    self.basarisiz.emit(
                        f"olcum sureci beklenmedik sekilde sonlandi "
                        f"(cikis {self._surec.exitcode})"
                    )
                    return
                if gecen_s > self._azami_s:
                    self.iptal_et()
                    self.basarisiz.emit(
                        f"olcum {self._azami_s:.0f} saniyede bitmedi"
                    )
                    return
                continue

            gecen_s = 0.0
            tur = mesaj[0]
            if tur == olcum_sureci.MESAJ_ILERLEME:
                self.ilerledi.emit(mesaj[1], mesaj[2], mesaj[3])
            elif tur == olcum_sureci.MESAJ_SONUC:
                self.tamamlandi.emit(mesaj[1])
                return
            else:
                loglama.hata(
                    _kayitci,
                    "ogretme_arayuz_olcum_kesildi",
                    sebep="olcum_sureci",
                    mesaj=str(mesaj[1]),
                )
                self.basarisiz.emit(str(mesaj[1]))
                return
