"""Uzun ömürlü ölçüm sürecini sürüp cevaplarını Qt sinyaline çeviren köprü.

Ölçüm kolu üç tarama pozuna götürüp 12 kare alıyor ve **7.2 saniye** sürüyor
(ölçüldü). O süre boyunca pencerenin yanıt vermesi gerekir; yoksa macOS
uygulamayı "yanıt vermiyor" sayar ve operatör programın çöktüğünü sanıp
kapatır.

İşi yapan ayrı bir SÜREÇTİR, iş parçacığı değil — gerekçesi ve ölçümü
`arayuz/olcum_sureci.py`'de. Buradaki `QThread` yalnızca çocuk sürecin
kuyruğunu boşaltır: kendisi hiç iş yapmadığı için GIL'i tutmaz ve arayüz
akıcı kalır.

SÜREÇ ARTIK TEK ATIMLIK DEĞİL (Faz 18 PR 4). Eskiden `run()` bir ölçüm
koşturup süreci öldürüyordu. Önizleme eklenince bu pahalıya geldi:
operatör beyanı düzeltip tekrar tekrar önizliyor ve her önizleme kurulum
bedelini (kol bağlanması + URDF + kamera + sahne) yeniden öderdi. Şimdi
`run()` bir POMPADIR: süreç bir kez doğar, istek kuyruğundan beslenir.

İSTEKLER QT ANA İŞ PARÇACIĞINDAN GÖNDERİLİR ve bu güvenlidir:
`multiprocessing.Queue.put` bloke etmez (kuyruğun kendi besleyici iş
parçacığı vardır), yani olay döngüsü donmaz. Plan buna bel bağlıyor ve
`tests/test_ogretme_arayuz.py` bunu sabitliyor.
"""

from __future__ import annotations

import logging
import multiprocessing
import queue
import threading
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

# Hangi isteğin cevabı bekleniyor. Zaman aşımı bütçesi buna göre seçilir:
# ölçüm üç poz gezip 12 kare alıyor, önizleme tek poz tek kare. 60 saniyelik
# bir önizleme beklemek takılmayı görünmez kılardı.
BEKLEYEN_YOK = None
BEKLEYEN_ONIZLEME = "onizleme"
BEKLEYEN_OLCUM = "olcum"


class OlcumIscisi(QThread):
    """Ölçüm sürecini sürer, cevaplarını Qt sinyaline çevirir.

    Çekirdek Qt tanımaz: ona `Ilerleme` ve `Gozlemci` diye sade geri
    çağrılar verilir. Sınır burasıdır — çekirdeğe Qt sızsaydı aynı ölçüm
    komut satırından koşamaz hâle gelirdi.

    BİR İŞÇİ = BİR SÜREÇ ÖMRÜ. İptal süreci öldürür ve işçi biter; pencere
    bir sonraki istek için YENİ bir işçi kurar. İptalin bağlantıyı da
    öldürmesi bilinçli: çocuk 565 ms'lik `getCameraImage` ya da saniyelerce
    süren `git()` içindeyken hiçbir bayrağı yoklayamaz, işbirlikçi iptal
    ancak poz sınırlarında (~2.5 s gecikmeyle) tutardı ve `yetenek/`
    katmanına iptal kontrolleri serpiştirmeyi gerektirirdi.
    """

    hazir = Signal(float)
    ilerledi = Signal(str, int, int)
    onizleme_hazir = Signal(object)
    tamamlandi = Signal(object, object)
    basarisiz = Signal(str, object)

    def __init__(
        self,
        robot_cfg: Mapping[str, Any],
        hucre_cfg: Mapping[str, Any],
        vision_cfg: Mapping[str, Any],
        parent: Optional[Any] = None,
    ) -> None:
        super().__init__(parent)
        self._robot_cfg = robot_cfg
        self._hucre_cfg = hucre_cfg
        self._vision_cfg = vision_cfg
        self._azami_olcum_s = float(
            ayarlar.al(vision_cfg, "ogretme.azami_olcum_suresi_s")
        )
        self._azami_onizleme_s = float(
            ayarlar.al(vision_cfg, "ogretme.azami_onizleme_suresi_s")
        )
        self._surec: Optional[Any] = None
        self._iptal = False
        # `_bekleyen` iki iş parçacığından görülüyor: istek Qt ana iş
        # parçacığından yazılır, cevap pompadan silinir. Kilit olmadan
        # zaman aşımı sayacı yanlış anda işleyebilirdi.
        self._kilit = threading.Lock()
        self._bekleyen: Optional[str] = BEKLEYEN_YOK
        baglam = multiprocessing.get_context("spawn")
        self._istek_kuyrugu = baglam.Queue()
        self._baglam = baglam

    # --- istekler ---------------------------------------------------------

    def onizle(self, beyan: "cekirdek.Beyan") -> None:
        self._istek_gonder(olcum_sureci.ISTEK_ONIZLE, beyan, BEKLEYEN_ONIZLEME)

    def olc(self, beyan: "cekirdek.Beyan") -> None:
        self._istek_gonder(olcum_sureci.ISTEK_OLC, beyan, BEKLEYEN_OLCUM)

    def _istek_gonder(self, tur: str, beyan: "cekirdek.Beyan", bekleyen: str) -> None:
        with self._kilit:
            self._bekleyen = bekleyen
        self._istek_kuyrugu.put((tur, beyan))

    def kapat(self) -> None:
        """Süreci düzgünce kapatır — iptal DEĞİL.

        Pencere kapanırken çağrılır. İstek kuyruğuna KAPAN konur, çocuk
        bağlam yöneticisinden çıkar ve kol/kamera bağlantısını kendi
        kapatır. `terminate()` bunu yapmaz.
        """
        try:
            self._istek_kuyrugu.put((olcum_sureci.ISTEK_KAPAN,))
        except (ValueError, OSError):
            # Kuyruk zaten kapanmış; kapatılacak bir şey de kalmamış.
            pass

    def iptal_et(self) -> None:
        """Ölçümü durdurur. Süreç olduğu için bu GERÇEKTEN mümkün.

        Koşan bir iş parçacığını güvenle öldürmenin yolu yoktur; PyBullet
        çağrısının ortasında kesilmiş bir iş parçacığı süreci bozar. Ayrı
        süreç sonlandırılabilir ve kolun bağlantısı onunla birlikte kapanır.

        BEDELİ AÇIK: bağlantı da ölür, yani bir sonraki istek kurulum
        bedelini yeniden öder. Pencere yeni bir işçi kurar.
        """
        self._iptal = True
        surec = self._surec
        if surec is not None and surec.is_alive():
            surec.terminate()

    # --- pompa ------------------------------------------------------------

    def run(self) -> None:
        kuyruk = self._baglam.Queue()
        # daemon: pencere kapatılırsa ölçüm süreci arkada kalmaz.
        self._surec = self._baglam.Process(
            target=olcum_sureci.kos,
            args=(
                self._istek_kuyrugu,
                kuyruk,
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
            self._istek_kuyrugu.close()
            self._istek_kuyrugu.join_thread()

    def _azami_s(self) -> Optional[float]:
        if self._bekleyen == BEKLEYEN_ONIZLEME:
            return self._azami_onizleme_s
        if self._bekleyen == BEKLEYEN_OLCUM:
            return self._azami_olcum_s
        return None

    def _kuyrugu_bosalt(self, kuyruk) -> None:
        gecen_s = 0.0
        while True:
            try:
                mesaj = kuyruk.get(timeout=_YOKLAMA_S)
            except queue.Empty:
                if self._iptal:
                    self.basarisiz.emit(IPTAL_MESAJI, None)
                    return
                if not self._surec.is_alive():
                    # Süreç mesaj bırakmadan öldü: bellek, sinyal ya da
                    # çökme. Sessiz kalınsaydı pencere sonsuza kadar
                    # "ölçülüyor" derdi.
                    self.basarisiz.emit(
                        f"olcum sureci beklenmedik sekilde sonlandi "
                        f"(cikis {self._surec.exitcode})",
                        None,
                    )
                    return

                # SAYAÇ YALNIZ BEKLEYEN VARKEN İŞLER. Süreç boşta
                # beklerken saymak, hiç istek gelmeyen bir pencereyi
                # 60 saniye sonra "ölçüm bitmedi" diye hata verdirirdi.
                azami_s = self._azami_s()
                if azami_s is None:
                    continue
                gecen_s += _YOKLAMA_S
                if gecen_s > azami_s:
                    self.iptal_et()
                    self.basarisiz.emit(
                        f"{self._bekleyen} {azami_s:.0f} saniyede bitmedi", None
                    )
                    return
                continue

            # NOT (PR 6b): sayaç mesaj başına sıfırlanıyor, yani sınır
            # TOPLAM süre değil MESAJLAR ARASI boşluk. Semantik eskisiyle
            # birebir aynı bırakıldı; düzeltmesi ayrı bir işin konusu ve
            # bir arayüz PR'ına karıştırmak "rakamlar kıpırdamadı"
            # savunmasını bulanıklaştırırdı.
            gecen_s = 0.0
            if self._dagit(mesaj):
                return

    def _dagit(self, mesaj) -> bool:
        """Mesajı doğru sinyale yollar. True dönerse pompa biter."""
        tur = mesaj[0]

        if tur == olcum_sureci.MESAJ_ILERLEME:
            self.ilerledi.emit(mesaj[1], mesaj[2], mesaj[3])
            return False

        if tur == olcum_sureci.MESAJ_HAZIR:
            loglama.olay(_kayitci, "olcum_sureci_hazir", kurulus_s=mesaj[1])
            self.hazir.emit(float(mesaj[1]))
            return False

        if tur == olcum_sureci.MESAJ_ONIZLEME:
            self._bekleyeni_temizle()
            onizleme = mesaj[1]
            loglama.olay(
                _kayitci, "onizleme_hazir",
                poz=onizleme.poz_adi,
                plaka=onizleme.plaka_bulundu,
                delik_adayi=onizleme.delik_adayi,
                kurulus_s=onizleme.kurulus_s,
                hareket_s=onizleme.hareket_s,
            )
            self.onizleme_hazir.emit(onizleme)
            return False

        if tur == olcum_sureci.MESAJ_SONUC:
            self._bekleyeni_temizle()
            self.tamamlandi.emit(mesaj[1], mesaj[2])
            return False

        if tur == olcum_sureci.MESAJ_HATA:
            self._bekleyeni_temizle()
            loglama.hata(
                _kayitci,
                "ogretme_arayuz_olcum_kesildi",
                sebep="olcum_sureci",
                mesaj=str(mesaj[1]),
            )
            self.basarisiz.emit(str(mesaj[1]), mesaj[2])
            return False

        # Bilinmeyen mesaj tipi. Eskiden burası "ne gelirse hata" diyen bir
        # `else` dalıydı ve yeni bir mesaj tipi eklenip dağıtımı unutulursa
        # ölçümü SESSİZCE hata sayıp sonlandırırdı. Artık pompa ayakta
        # kalıyor ve sorun kendi adıyla loglanıyor.
        loglama.uyari(_kayitci, "bilinmeyen_olcum_mesaji", tur=str(tur))
        return False

    def _bekleyeni_temizle(self) -> None:
        with self._kilit:
            self._bekleyen = BEKLEYEN_YOK
