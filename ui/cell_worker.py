"""Çevrim sürecini süren ve cevaplarını Qt sinyaline çeviren köprü.

`ui/worker.py`'nin KARDEŞİ: o öğretme ölçümünü sürer, bu çevrimi. İşi yapan
ayrı bir SÜREÇTİR ve gerekçesi ölçümüyle `ui/cell_process.py`'de duruyor.
Buradaki `QThread` yalnızca çocuğun cevap kuyruğunu boşaltır: kendisi hiç iş
yapmadığı için GIL'i tutmaz ve arayüz akıcı kalır.

ÜÇ YERDE `isci.py`'DEN BİLİNÇLİ AYRILIR:

1. **İSTEK BAŞINA TOPLAM SON TARİH YOK.** `ui/worker.py:343-372` her isteğe
   toplam son tarih koyuyor ve bu öğretme ölçümü için doğru: operatör düğmeye
   basıyor, ölçüm 7.2 saniye sürüyor, 60 saniyede bitmezse takılmıştır.
   Çevrimde böyle bir sayı YOKTUR ve uydurulmayacak:

   - `ISTEK_TURLAR(n)` meşru biçimde dakikalar sürer; n'yi operatör seçiyor.
   - `devam_bekle()` yalnız kol DURMUŞKEN çağrılıyor (`skills/gate.py:72-78`)
     ve operatör kola bakarken geçen süre bir arıza değil. Son tarih koymak
     "N saniyede karar ver, yoksa kol kendiliğinden devam etsin / iş iptal
     olsun" demek olurdu; iki yön de güvensiz ve o N kimsenin ölçmediği bir
     sayı olurdu.

   Boşluğu dolduran şey TAHMİN değil, iki GERÇEK sinyal: çocuk sürecin ölüp
   ölmediği (`is_alive`) ve yumuşak durdurmanın cevaplanıp cevaplanmadığı
   (ölçülmüş bütçe, `operator.azami_durdurma_suresi_s`). İkisi de
   gözlenebilir; "ne kadar sürmeliydi" sorusuna cevap vermeye çalışmıyorlar.

   HAREKETSİZLİK BEKÇİSİ DE YOK ve sebebi aynı: bütçesi bir turun meşru en
   uzun süresinden büyük olmak zorunda, o süre gerçek hücrede ölçülmedi, ve
   simülasyondaki 1.67 saniyeden türetilen bir sayı gerçek kolda yanlış
   olurdu. Operatörün elinde her an "Durdur" var; cevapsız kalırsa zorlamaya
   yükseliyor. Sessiz ölüm ise `is_alive` ile yakalanıyor — pencerenin
   sonsuza kadar "koşuyor" demesi bu ikisiyle kapanıyor.

2. **AYRI MODÜL.** `isci.py` 388 satır ve 75 Qt testinin altında geçiyor;
   öğretme yolu çalışıyor ve bu taşıma onu kırmamalı. Zaman semantiği de
   zaten ayrışıyor (yukarıdaki madde): üçüncü bir semantiği aynı pompaya
   sokmak, Faz 18 PR 6b'nin kapattığı hata sınıfını geri getirirdi.

3. **PAYLAŞILAN POMPA SOYUTLAMASI ÇIKARILMIYOR.** `olcum_sureci.py:60-65`'in
   ev kuralı: bugün ikinci tüketicisi olmayan soyutlama üretilmez. İki pompa
   var olup tekrarı GÖRÜNÜR olunca, kabul ölçütü "sayılar birebir aynı" olan
   ayrı bir turda çıkarılır.

İSTEKLER QT ANA İŞ PARÇACIĞINDAN GÖNDERİLİR ve bu güvenlidir:
`multiprocessing.Queue.put` bloke etmez (kuyruğun kendi besleyici iş
parçacığı vardır), yani olay döngüsü donmaz.
"""

from __future__ import annotations

import logging
import multiprocessing
import queue
import time
from typing import Any, Mapping, Optional

from PySide6.QtCore import QThread, Signal

from common import log, settings
from ui import cell_process

_logger = logging.getLogger("ui.cell_worker")

# Kuyruğu bu aralıkla yoklarız. Bir eşik DEĞİL, yalnız çocuğun ölüp ölmediğine
# ne sıklıkla bakılacağı; mesajlar beklemeden gelir (`isci.py:43-46` ile aynı
# gerekçe ve aynı sayı).
_POLL_S = 0.1

CANCEL_MESSAGE = "cevrim iptal edildi"
# Yumuşak durdurma cevapsız kaldı ve süreç zorla sonlandırıldı. İPTALDEN AYRI
# bir metin: operatör "Durdur"a bastı ve kol durdu sanıyor olabilir — zorlama
# bağlantıyı da öldürdüğü için bir sonraki istek kurulumu yeniden öder ve
# bunun ekranda görünmesi gerekir.
FORCE_STOPPED_MESSAGE = "cevrim zorla sonlandirildi (durdurma cevapsiz kaldi)"


class CellWorker(QThread):
    """Çevrim sürecini sürer, cevaplarını Qt sinyaline çevirir.

    Çekirdek Qt tanımaz: çocuğa yalnız turşulanabilir veri gider, geri
    yalnız turşulanabilir veri gelir. Sınır burasıdır — çekirdeğe Qt
    sızsaydı aynı çevrim komut satırından koşamaz hâle gelirdi.

    DURDURMA İKİ KADEMELİ (`isci.py:70-83`'ün kalıbı):

      `durdur()`   YUMUŞAK. Bir olay kurulur, çocuk onu `KanalKapisi` ile
                   hareket döngüsünün içinden görür ve kolu orada durdurur
                   (`skills/waiting.py`). **Bağlantı yaşar**, süreç yaşar,
                   tur `operator_durdurdu` sebebiyle kapanır ve bir sonraki
                   istek kurulum bedelini YENİDEN ÖDEMEZ.
      `iptal_et()` ZORLAMA. Süreci `terminate()` eder; bağlantı da ölür.
                   Yalnız yumuşak durdurma `operator.azami_durdurma_suresi_s`
                   içinde cevap vermezse devreye girer.

    OPERATÖRÜN GÖRDÜĞÜ DÜĞME BİRDİR. Kademeyi sistem seçer; iki düğme,
    operatöre kendi bilemeyeceği bir soruyu sormak olurdu.
    """

    ready = Signal(float)
    calibration = Signal(bool, str, object)
    round_finished = Signal(object)
    # `tuple` Qt sinyalinde tip olarak geçmiyor; seçenekler `object` taşınır.
    waiting_state = Signal(int, object)
    asked = Signal(int, str, str, object)
    answered = Signal(int, str)
    rounds_done = Signal()
    failed = Signal(str)

    def __init__(
        self,
        robot_cfg: Mapping[str, Any],
        cell_cfg: Mapping[str, Any],
        vision_cfg: Mapping[str, Any],
        scenario_cfg: Mapping[str, Any],
        part_cfg: Mapping[str, Any],
        parent: Optional[Any] = None,
    ) -> None:
        super().__init__(parent)
        self._robot_cfg = robot_cfg
        self._cell_cfg = cell_cfg
        self._vision_cfg = vision_cfg
        self._scenario_cfg = scenario_cfg
        self._part_cfg = part_cfg
        self._max_stop_s = float(
            settings.get(cell_cfg, "operator.azami_durdurma_suresi_s")
        )

        self._process: Optional[Any] = None
        self._cancel = False
        self._stop_started_s: Optional[float] = None
        # DÜZGÜN KAPANIŞ İLE SESSİZ ÖLÜM AYRI ŞEYLER ve pompa ikisini
        # karıştırmamalı. Bu bayrak olmadan `kapat()`tan sonra çıkan çocuk,
        # ekrana "beklenmedik sekilde sonlandi" diye düşerdi — `isci.py`'de
        # bugün aynı yapı var (`:257-266`) ve orada görünmüyor çünkü pencere
        # o anda kapanıyor, yani hatayı kimse okumuyor. Kopyalanmadı.
        self._close_requested = False

        context = multiprocessing.get_context("spawn")
        self._context = context
        self._request_queue = context.Queue()
        # CEVAPLAR AYRI KUYRUKTA. Gerekçe `hucre_sureci.py`'nin modül
        # açıklamasında: `ISTEK_TURLAR` sırasında çocuk dakikalarca
        # `bir_tur_kos` içinde ve `istek_kuyrugu.get()`'e hiç varmıyor.
        self._gate_queue = context.Queue()
        # Durdurma ve duraklatma KUYRUKTAN GEÇMEZ: `yokla()` tur başına ~1370
        # kez çağrılıyor ve kuyruğa dokunmamalı (`skills/gate.py:233`).
        self._stop_signal = context.Event()
        self._pause_signal = context.Event()

        # SÜREÇ BURADA DOĞMAZ, `run()` içinde doğar (`isci.py:129-135`
        # kalıbı, ölçülerek doğrulandı). Doğsaydı işçiyi kuran her Qt testi
        # bir PyBullet süreci açar ve bütün panel takımı 13 saniyelik hızlı
        # kümeden düşerdi.

    # --- istekler ---------------------------------------------------------

    def check_calibration(self) -> None:
        """§9'un seans başı rutinini çocuğa ısmarlar."""
        self._send_request((cell_process.REQUEST_CALIBRATION,))

    def run_rounds(self, round_count: int) -> None:
        self._send_request((cell_process.REQUEST_ROUNDS, int(round_count)))

    def _send_request(self, request: tuple) -> None:
        # BAYAT DURDURMA SONRAKİ İSTEĞİ ZEHİRLEMEZ. Olay kurulu kalsaydı yeni
        # çevrim ilk hareket yoklamasında anında durur ve operatör "Başlat"a
        # bastığı hâlde hiçbir şey olmadığını görürdü (`isci.py:146-148`).
        self._stop_signal.clear()
        self._stop_started_s = None
        self._request_queue.put(request)

    def reply(self, token: int, choice: str) -> None:
        """Operatörün kararını çocuğa iletir — KAPI KUYRUĞUNA.

        İstek kuyruğuna yazılsaydı cevap, turun bitmesini beklerdi: çocuk
        `devam_bekle()` içinde ve istek kuyruğunu okumuyor. Oysa turu
        sürdüren şey tam olarak bu cevap.
        """
        self._gate_queue.put((cell_process.REQUEST_ANSWER, int(token), str(choice)))

    def pause(self) -> None:
        self._pause_signal.set()

    def resume(self) -> None:
        self._pause_signal.clear()

    def halt(self) -> None:
        """Operatörün "Durdur"u — KADEMENİN BİRİNCİ BASAMAĞI.

        Olayı kurar ve döner; bloklamaz. Çocuk onu hareket yoklama
        döngüsünün içinde görür, kolu orada durdurur ve turu
        `operator_durdurdu` sebebiyle bitirir — **bağlantı yaşar**.
        """
        log.event(_logger, "cevrim_durduruluyor")
        # SON TARİH MONOTONİK SAATTEN. Durdurma bütçesi düğmeye basıldığı
        # andan itibaren GERÇEK süredir ve gelen mesajlar onu uzatamaz —
        # uzatsaydı mesaj üreten takılmış bir çevrim zorlamaya hiç
        # yükselmezdi (Faz 18 PR 6b'nin dersi).
        self._stop_started_s = time.monotonic()
        self._stop_signal.set()

    def shut_down(self) -> None:
        """Süreci düzgünce kapatır — iptal DEĞİL.

        SIRA ÖNEMLİ VE TERSİ KİLİTLENİR: önce durdurma olayı kurulur, sonra
        KAPAN konur. Çocuk bir tur koşuyorsa ya da `devam_bekle()` içinde
        operatörün cevabını bekliyorsa `istek_kuyrugu`'nu OKUMUYOR; tek
        başına KAPAN koymak, pencere kapanırken hiç okunmayacak bir mesaj
        bırakmak olurdu. Durdurma olayı kapıyı ve hareket döngüsünü çözer,
        tur kapanır, çocuk istek kuyruğuna döner ve KAPAN'ı orada görür:
        bağlam yöneticisinden çıkıp kol ile kamerayı KENDİ kapatır.
        `terminate()` bunu yapmaz — gerçek hücrede kolun enerjili
        bırakılmaması demek budur.
        """
        self._close_requested = True
        self._stop_signal.set()
        try:
            self._request_queue.put((cell_process.REQUEST_SHUTDOWN,))
        except (ValueError, OSError):
            # Kuyruk zaten kapanmış; kapatılacak bir şey de kalmamış.
            pass

    def abort(self) -> None:
        """Süreci ZORLA sonlandırır — kademenin ikinci basamağı.

        Koşan bir iş parçacığını güvenle öldürmenin yolu yoktur; PyBullet
        çağrısının ortasında kesilmiş bir iş parçacığı süreci bozar. Ayrı
        süreç sonlandırılabilir ve kolun bağlantısı onunla birlikte kapanır.

        BEDELİ AÇIK: bağlantı da ölür, yani bir sonraki istek kurulum
        bedelini yeniden öder. Bu yüzden ÖNCE `durdur()` denenir.
        """
        self._cancel = True
        process = self._process
        if process is not None and process.is_alive():
            process.terminate()

    # --- pompa ------------------------------------------------------------

    def run(self) -> None:
        reply_queue = self._context.Queue()
        # daemon: pencere kapatılırsa çevrim süreci arkada kalmaz.
        self._process = self._context.Process(
            target=cell_process.run,
            args=(
                self._request_queue,
                self._gate_queue,
                reply_queue,
                self._stop_signal,
                self._pause_signal,
                dict(self._robot_cfg),
                dict(self._cell_cfg),
                dict(self._vision_cfg),
                dict(self._scenario_cfg),
                dict(self._part_cfg),
            ),
            daemon=True,
        )
        self._process.start()
        try:
            self._drain_queue(reply_queue)
        finally:
            self._process.join(timeout=_POLL_S * 10)
            if self._process.is_alive():
                self._process.kill()
            # Kuyruklar kapatılmazsa işletim sistemi semaforları sızar ve
            # besleyici iş parçacıkları kapanmış borulara yazıp sahipsiz
            # `BrokenPipeError` izleri basar (ölçüldü, Faz 19 Q1a).
            for queue_obj in (reply_queue, self._request_queue, self._gate_queue):
                queue_obj.cancel_join_thread()
                queue_obj.close()
                queue_obj.join_thread()

    def _drain_queue(self, queue_obj) -> None:
        while True:
            try:
                message = queue_obj.get(timeout=_POLL_S)
            except queue.Empty:
                if self._cancel:
                    self.failed.emit(CANCEL_MESSAGE)
                    return
                if not self._process.is_alive():
                    if self._close_requested:
                        # İSTENEN kapanış: çocuk KAPAN'ı gördü, bağlam
                        # yöneticisinden çıktı ve kol ile kamerayı kendi
                        # kapattı. Bu bir hata değil, planlanan son.
                        log.event(_logger, "cevrim_sureci_kapandi")
                        return
                    # Süreç mesaj bırakmadan öldü: bellek, sinyal ya da
                    # çökme. Sessiz kalınsaydı pencere sonsuza kadar
                    # "koşuyor" derdi.
                    self.failed.emit(
                        f"cevrim sureci beklenmedik sekilde sonlandi "
                        f"(cikis {self._process.exitcode})"
                    )
                    return
                if self._should_force_stop():
                    log.warning(
                        _logger,
                        "cevrim_durdurma_zorlandi",
                        max_stop_s=self._max_stop_s,
                    )
                    self.abort()
                    self.failed.emit(FORCE_STOPPED_MESSAGE)
                    return
                continue

            if self._dispatch(message):
                return

    def _dispatch(self, message) -> bool:
        """Mesajı doğru sinyale yollar. True dönerse pompa biter."""
        round_no = message[0]

        if round_no == cell_process.MESSAGE_ROUND:
            self._clear_stop()
            self.round_finished.emit(message[1])
            return False

        if round_no == cell_process.MESSAGE_READY:
            log.event(_logger, "cevrim_sureci_hazir", setup_s=message[1])
            self.ready.emit(float(message[1]))
            return False

        if round_no == cell_process.MESSAGE_CALIBRATION:
            self._clear_stop()
            log.event(
                _logger, "kalibrasyon_kontrolu", passed=message[1], state=message[2]
            )
            self.calibration.emit(bool(message[1]), str(message[2]), message[3])
            return False

        if round_no == cell_process.MESSAGE_WAITING:
            self.waiting_state.emit(int(message[1]), message[2])
            return False

        if round_no == cell_process.MESSAGE_QUESTION:
            log.event(
                _logger, "operatore_soruldu", reason=str(message[2]), hole=str(message[3])
            )
            self.asked.emit(int(message[1]), str(message[2]), str(message[3]), message[4])
            return False

        if round_no == cell_process.MESSAGE_ANSWERED:
            self.answered.emit(int(message[1]), str(message[2]))
            return False

        if round_no == cell_process.MESSAGE_FINISHED:
            self._clear_stop()
            self.rounds_done.emit()
            return False

        if round_no == cell_process.MESSAGE_ERROR:
            self._clear_stop()
            log.error(
                _logger, "cevrim_kesildi", reason="hucre_sureci", message=str(message[1])
            )
            self.failed.emit(str(message[1]))
            return False

        # Bilinmeyen mesaj tipi POMPAYI DÜŞÜRMEZ. Eskiden `isci.py`'de burası
        # "ne gelirse hata" diyen bir `else` dalıydı ve yeni bir mesaj tipi
        # eklenip dağıtımı unutulursa çevrimi SESSİZCE hata sayıp
        # sonlandırırdı. Sorun kendi adıyla loglanıyor, pompa ayakta kalıyor.
        log.warning(_logger, "bilinmeyen_cevrim_mesaji", round_no=str(round_no))
        return False

    def _should_force_stop(self) -> bool:
        """Yumuşak durdurma bütçesini aştı mı."""
        start_s = self._stop_started_s
        if start_s is None:
            return False
        return time.monotonic() - start_s > self._max_stop_s

    def _clear_stop(self) -> None:
        """Çocuktan nihai bir cevap geldi: durdurma bütçesi kalkar.

        Tur paketi, kalibrasyon sonucu, bitti ya da hata — hepsi "durdurma
        yerine oturdu ya da iş zaten bitti" demektir. `MESAJ_BEKLIYOR` ve
        `MESAJ_SORU` BU LİSTEDE YOK ve bu bilinçli: onlar çocuğun operatörü
        beklediğini söyler, durdurmanın tuttuğunu söylemez. Durdurulmuş bir
        kol için kapı zaten bir sonraki yoklamada DURDUR dönecek.
        """
        self._stop_started_s = None
