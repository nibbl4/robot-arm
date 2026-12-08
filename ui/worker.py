"""Uzun ömürlü ölçüm sürecini sürüp cevaplarını Qt sinyaline çeviren köprü.

Ölçüm kolu üç tarama pozuna götürüp 12 kare alıyor ve **7.2 saniye** sürüyor
(ölçüldü). O süre boyunca pencerenin yanıt vermesi gerekir; yoksa macOS
uygulamayı "yanıt vermiyor" sayar ve operatör programın çöktüğünü sanıp
kapatır.

İşi yapan ayrı bir SÜREÇTİR, iş parçacığı değil — gerekçesi ve ölçümü
`ui/measurement_process.py`'de. Buradaki `QThread` yalnızca çocuk sürecin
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
`tests/test_teaching_ui.py` bunu sabitliyor.
"""

from __future__ import annotations

import logging
import multiprocessing
import queue
import threading
import time
from typing import Any, Mapping, Optional

from PySide6.QtCore import QThread, Signal

from common import log, settings
from skills import teaching as core
from ui import measurement_process

_logger = logging.getLogger("ui.worker")

# Kuyruğu bu aralıkla yoklarız. Sayı bir eşik değil, yalnız çocuk sürecin
# ölüp ölmediğine ne sıklıkla bakılacağıdır; ilerleme mesajları beklemeden
# gelir.
_POLL_S = 0.1

CANCEL_MESSAGE = "measurement cancelled"
# Yumuşak durdurma cevapsız kaldı ve süreç zorla sonlandırıldı. İPTALDEN AYRI
# bir metin: operatör "Durdur"a bastı ve kol durdu sanıyor olabilir — zorlama
# bağlantıyı da öldürdüğü için bir sonraki istek kurulumu yeniden öder ve
# bunun ekranda görünmesi gerekir.
FORCE_STOPPED_MESSAGE = "measurement terminated (stop request got no reply)"

# Hangi isteğin cevabı bekleniyor. Zaman aşımı bütçesi buna göre seçilir:
# ölçüm üç poz gezip 12 kare alıyor, önizleme tek poz tek kare. 60 saniyelik
# bir önizleme beklemek takılmayı görünmez kılardı.
PENDING_NONE = None
PENDING_PREVIEW = "preview"
PENDING_MEASUREMENT = "measurement"


class MeasurementWorker(QThread):
    """Ölçüm sürecini sürer, cevaplarını Qt sinyaline çevirir.

    Çekirdek Qt tanımaz: ona `Ilerleme` ve `Gozlemci` diye sade geri
    çağrılar verilir. Sınır burasıdır — çekirdeğe Qt sızsaydı aynı ölçüm
    komut satırından koşamaz hâle gelirdi.

    DURDURMA İKİ KADEMELİ (Faz 18 PR 5):

      `durdur()`   YUMUŞAK. Bir olay kurulur, çocuk onu `BayrakKapisi` ile
                   hareket döngüsünün içinden görür ve kolu orada durdurur
                   (skills/waiting.py). **Bağlantı yaşar**, süreç yaşar,
                   ölçüm `stopped_by_operator` sonucuyla döner ve bir sonraki
                   istek kurulum bedelini YENİDEN ÖDEMEZ.
      `iptal_et()` ZORLAMA. Süreci `terminate()` eder; bağlantı da ölür ve
                   pencere bir sonraki istekte yeni bir işçi kurar. Yalnız
                   yumuşak durdurma cevap vermezse devreye girer — kamera
                   render'ının (565 ms) ortası ya da takılmış bir sürücü.

    OPERATÖRÜN GÖRDÜĞÜ DÜĞME BİRDİR. Kademeyi sistem seçer; iki düğme,
    operatöre kendi bilemeyeceği bir soruyu sormak olurdu.

    BU, PR 4'TE BURADA YAZILAN BİR GEREKÇEYİ DÜZELTİYOR. Orada *"işbirlikçi
    iptal ancak poz sınırlarında (~2.5 s gecikmeyle) tutardı ve `skills/`
    katmanına iptal kontrolleri serpiştirmeyi gerektirirdi"* yazıyordu.
    İkisi de gerçek değildi: `skills/waiting.py` Faz 11'de tam bunun için
    yazılmış ve `yokla()` her yoklama döngüsünün İÇİNDE çağrılıyor.
    """

    ready = Signal(float)
    progressed = Signal(str, int, int)
    preview_ready = Signal(object)
    completed = Signal(object, object)
    failed = Signal(str, object)

    def __init__(
        self,
        robot_cfg: Mapping[str, Any],
        cell_cfg: Mapping[str, Any],
        vision_cfg: Mapping[str, Any],
        parent: Optional[Any] = None,
    ) -> None:
        super().__init__(parent)
        self._robot_cfg = robot_cfg
        self._cell_cfg = cell_cfg
        self._vision_cfg = vision_cfg
        self._max_measurement_s = float(
            settings.get(vision_cfg, "teaching.max_measurement_time_s")
        )
        self._max_preview_s = float(
            settings.get(vision_cfg, "teaching.max_preview_time_s")
        )
        self._max_stop_s = float(
            settings.get(vision_cfg, "teaching.max_stop_duration_s")
        )
        self._process: Optional[Any] = None
        self._cancel = False
        # `_bekleyen` iki iş parçacığından görülüyor: istek Qt ana iş
        # parçacığından yazılır, cevap pompadan silinir. Kilit olmadan
        # zaman aşımı sayacı yanlış anda işleyebilirdi.
        self._lock = threading.Lock()
        self._pending: Optional[str] = PENDING_NONE
        # İsteğin TOPLAM son tarihi, monotonik saatten (Faz 18 PR 6b).
        # `_bekleyen` ile aynı kilit altında tutuluyor: ikisi birlikte
        # yazılıyor ve birlikte siliniyor.
        self._deadline_s: Optional[float] = None
        context = multiprocessing.get_context("spawn")
        self._request_queue = context.Queue()
        # Durdurma KUYRUKTAN GEÇMEZ: çocuk bir isteği işlerken kuyruğu
        # okuyamaz. Olay, hareket döngüsünün içinden yoklanabilen tek kanal.
        self._stop_signal = context.Event()
        self._stop_started_s: Optional[float] = None
        self._context = context

    # --- istekler ---------------------------------------------------------

    def preview_request(self, declaration: "core.Declaration") -> None:
        self._send_request(measurement_process.REQUEST_PREVIEW, declaration, PENDING_PREVIEW)

    def measure(self, declaration: "core.Declaration") -> None:
        self._send_request(measurement_process.REQUEST_MEASURE, declaration, PENDING_MEASUREMENT)

    def _send_request(self, round_no: str, declaration: "core.Declaration", pending: str) -> None:
        # BAYAT DURDURMA SONRAKİ İSTEĞİ ZEHİRLEMEZ. Olay kurulu kalsaydı yeni
        # ölçüm ilk hareket yoklamasında anında durur ve operatör "Ölç"e
        # basmasına rağmen hiçbir şey olmadığını görürdü.
        self._stop_signal.clear()
        self._stop_started_s = None
        with self._lock:
            self._pending = pending
            # SON TARİH BURADA BAŞLAR, ilk cevapta değil: ayar "ölçüm bu
            # sürede bitmezse" diyor ve ölçüm operatör düğmeye bastığında
            # başlıyor. Kurulum bedeli de bu bütçenin içindedir.
            self._deadline_s = time.monotonic() + self._max_s(pending)
        self._request_queue.put((round_no, declaration))

    def shut_down(self) -> None:
        """Süreci düzgünce kapatır — iptal DEĞİL.

        Pencere kapanırken çağrılır. İstek kuyruğuna KAPAN konur, çocuk
        bağlam yöneticisinden çıkar ve kol/kamera bağlantısını kendi
        kapatır. `terminate()` bunu yapmaz.
        """
        try:
            self._request_queue.put((measurement_process.REQUEST_SHUTDOWN,))
        except (ValueError, OSError):
            # Kuyruk zaten kapanmış; kapatılacak bir şey de kalmamış.
            pass

    def halt(self) -> None:
        """Operatörün "Durdur"u — KADEMENİN BİRİNCİ BASAMAĞI.

        Olayı kurar ve döner; bloklamaz. Çocuk onu hareket yoklama
        döngüsünün içinde görür, kolu orada durdurur ve ölçümü
        `stopped_by_operator` sonucuyla bitirir — **bağlantı yaşar**.

        Cevap `max_stop_duration_s` içinde gelmezse pompa `iptal_et()`'e
        yükselir. Yükselme sistemin işidir, operatörün değil.
        """
        log.event(_logger, "measurement_stopping", pending=str(self._pending))
        # SON TARİH MONOTONİK SAATTEN. Durdurma bütçesi düğmeye basıldığı
        # andan itibaren GERÇEK süredir ve ilerleme mesajları onu uzatamaz
        # — uzatsaydı ilerleme üreten takılmış bir ölçüm zorlamaya hiç
        # yükselmezdi.
        #
        # PR 6b'YE KADAR BU DOSYADA İKİ AYRI ZAMAN SEMANTİĞİ VARDI: burada
        # gerçek süre, ölçüm zaman aşımında ise mesaj başına sıfırlanan bir
        # tik sayacı. İkincisi düzeltildi (`_suresi_doldu`), artık ikisi de
        # aynı şeyi ölçüyor.
        self._stop_started_s = time.monotonic()
        self._stop_signal.set()

    def abort(self) -> None:
        """Süreci ZORLA sonlandırır — kademenin ikinci basamağı.

        Koşan bir iş parçacığını güvenle öldürmenin yolu yoktur; PyBullet
        çağrısının ortasında kesilmiş bir iş parçacığı süreci bozar. Ayrı
        süreç sonlandırılabilir ve kolun bağlantısı onunla birlikte kapanır.

        BEDELİ AÇIK: bağlantı da ölür, yani bir sonraki istek kurulum
        bedelini yeniden öder. Pencere yeni bir işçi kurar. Bu yüzden ÖNCE
        `durdur()` denenir; burası yalnız o cevapsız kalırsa çağrılır
        (ve pencere kapanırken, `kapat()` zamanında çıkmazsa).
        """
        self._cancel = True
        process = self._process
        if process is not None and process.is_alive():
            process.terminate()

    # --- pompa ------------------------------------------------------------

    def run(self) -> None:
        queue_obj = self._context.Queue()
        # daemon: pencere kapatılırsa ölçüm süreci arkada kalmaz.
        self._process = self._context.Process(
            target=measurement_process.run,
            args=(
                self._request_queue,
                queue_obj,
                self._stop_signal,
                dict(self._robot_cfg),
                dict(self._cell_cfg),
                dict(self._vision_cfg),
            ),
            daemon=True,
        )
        self._process.start()
        try:
            self._drain_queue(queue_obj)
        finally:
            self._process.join(timeout=_POLL_S * 10)
            if self._process.is_alive():
                self._process.kill()
            # Kuyruk kapatılmazsa işletim sistemi semaforları sızar ve
            # Python kapanışta uyarı basar; her ölçümde bir tane birikirdi.
            queue_obj.close()
            queue_obj.join_thread()
            self._request_queue.close()
            self._request_queue.join_thread()

    def _max_s(self, pending: Optional[str]) -> float:
        """Bu istek türünün zaman bütçesi."""
        if pending == PENDING_PREVIEW:
            return self._max_preview_s
        return self._max_measurement_s

    def _drain_queue(self, queue_obj) -> None:
        while True:
            try:
                message = queue_obj.get(timeout=_POLL_S)
            except queue.Empty:
                if self._cancel:
                    self.failed.emit(CANCEL_MESSAGE, None)
                    return
                if not self._process.is_alive():
                    # Süreç mesaj bırakmadan öldü: bellek, sinyal ya da
                    # çökme. Sessiz kalınsaydı pencere sonsuza kadar
                    # "ölçülüyor" derdi.
                    self.failed.emit(
                        f"measurement process ended unexpectedly (exit {self._process.exitcode})",
                        None,
                    )
                    return

                if self._should_force_stop():
                    log.warning(
                        _logger,
                        "teaching_stop_forced",
                        pending=str(self._pending),
                        max_stop_s=self._max_stop_s,
                    )
                    self.abort()
                    self.failed.emit(FORCE_STOPPED_MESSAGE, None)
                    return

                if self._expired():
                    return
                continue

            if self._dispatch(message):
                return

            # SON TARİH MESAJ GELDİĞİNDE DE YOKLANIR. Yalnız boş kuyruk
            # dalında bakılsaydı, ilerleme mesajı üreten ama bitmeyen bir
            # ölçüm sınıra HİÇ ÇARPMAZDI: mesajlar `_YOKLAMA_S`'ten sık
            # gelirse o dala girilmez. 6b'nin asıl kapanışı budur.
            if self._expired():
                return

    def _dispatch(self, message) -> bool:
        """Mesajı doğru sinyale yollar. True dönerse pompa biter."""
        round_no = message[0]

        if round_no == measurement_process.MESSAGE_PROGRESS:
            self.progressed.emit(message[1], message[2], message[3])
            return False

        if round_no == measurement_process.MESSAGE_READY:
            log.event(_logger, "measurement_process_ready", setup_s=message[1])
            self.ready.emit(float(message[1]))
            return False

        if round_no == measurement_process.MESSAGE_PREVIEW:
            self._clear_pending()
            preview = message[1]
            log.event(
                _logger, "preview_ready",
                pose=preview.pose_name,
                plate=preview.plate_found,
                hole_candidates=preview.hole_candidates,
                setup_s=preview.setup_s,
                motion_s=preview.motion_s,
            )
            self.preview_ready.emit(preview)
            return False

        if round_no == measurement_process.MESSAGE_RESULT:
            self._clear_pending()
            self.completed.emit(message[1], message[2])
            return False

        if round_no == measurement_process.MESSAGE_ERROR:
            self._clear_pending()
            log.error(
                _logger,
                "teaching_ui_measurement_interrupted",
                reason="measurement_process",
                message=str(message[1]),
            )
            self.failed.emit(str(message[1]), message[2])
            return False

        # Bilinmeyen mesaj tipi. Eskiden burası "ne gelirse hata" diyen bir
        # `else` dalıydı ve yeni bir mesaj tipi eklenip dağıtımı unutulursa
        # ölçümü SESSİZCE hata sayıp sonlandırırdı. Artık pompa ayakta
        # kalıyor ve sorun kendi adıyla loglanıyor.
        log.warning(_logger, "unknown_measurement_message", round_no=str(round_no))
        return False

    def _expired(self) -> bool:
        """Bekleyen isteğin TOPLAM süresi doldu mu — dolduysa vazgeç.

        SINIR TOPLAM SÜREDİR, mesajlar arası boşluk DEĞİL (Faz 18 PR 6b).
        2026-09-25'e kadar sayaç her mesajda sıfırlanıyordu; ayar dosyası
        "ölçüm bu sürede bitmezse" diyordu ama kod "iki mesaj arasında bu
        kadar sessizlik olursa" yapıyordu. 12 ilerleme mesajıyla gerçek
        tavan ~720 saniyeydi. Belgelenen sözleşme ile davranış ayrıştığında
        güvenilen şey belgedir; düzeltilen taraf kod oldu.

        Kalıp yeni değil: durdurma bütçesi (`_durdurmayi_zorlamali`) PR
        5'ten beri aynı şekilde monotonik saatten ölçülüyor.
        """
        with self._lock:
            deadline_s = self._deadline_s
            pending = self._pending
        # Bekleyen yokken saymak, hiç istek gelmeyen bir pencereyi 60
        # saniye sonra "ölçüm bitmedi" diye hata verdirirdi.
        if deadline_s is None or time.monotonic() <= deadline_s:
            return False

        max_s = self._max_s(pending)
        log.warning(
            _logger, "measurement_time_expired", pending=str(pending), max_s=max_s
        )
        self.abort()
        self.failed.emit(
            f"{pending} did not finish within {max_s:.0f} seconds in total", None
        )
        return True

    def _should_force_stop(self) -> bool:
        """Yumuşak durdurma bütçesini aştı mı."""
        start_s = self._stop_started_s
        if start_s is None:
            return False
        return time.monotonic() - start_s > self._max_stop_s

    def _clear_pending(self) -> None:
        # Durdurma son tarihi de burada kalkar: çocuktan NİHAİ bir cevap
        # geldi (sonuç, önizleme ya da hata) demek, durdurmanın yerine
        # oturduğu ya da işin zaten bittiği demektir.
        self._stop_started_s = None
        with self._lock:
            self._pending = PENDING_NONE
            self._deadline_s = None
