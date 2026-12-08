"""Çevrimin AYRI SÜREÇTE koşan yarısı — bu dosyada Qt YOKTUR ve olmamalı.

`ui/measurement_process.py`'nin KARDEŞİ: o öğretme ölçümünü taşır, bu çevrimi.
Oradaki bütün gerekçeler burada da geçerli ve tekrarlanmıyor; burada yalnız
bu dosyaya ÖZEL olanlar yazılı.

NEDEN AYRI SÜREÇ — ölçüldü (PROJE.md §8, Faz 17):

PyBullet'ın yazılım oluşturucusu `getCameraImage` boyunca GIL'i BIRAKMIYOR.
Çevrim Qt penceresiyle aynı programda koşarsa pencere donar: `QThread` ile
yapılan denemede 7.2 saniyelik ölçümün **6.56 saniyesi** bloklu geçti, en
uzun bloklar 567 · 565 · 550 ms. İkinci kazanç, en az birincisi kadar
önemli: koşan bir iş parçacığı güvenle öldürülemez, süreç öldürülebilir.

NEDEN `measurement_process.py` GENİŞLETİLMEDİ — üç gerekçe, üçü de ölçülü:

  1. KURULUM FARKLI. `measurement_process` `skills/teaching.baglanti_kur`'u
     kullanıyor ve o bilerek `dedektor=None, model=None` ile `Hucre` kuruyor
     (dedektör operatörün beyanından doğar, beyan açılışta bilinmez).
     Çevrim ise `part_cfg`'den dedektör + `parca_modeli.yukle` +
     `parca_sahnesi` + `Koruma` istiyor. Birleştirmek, bir kipte YARI KURULU
     bir `Hucre` demek olurdu.
  2. ZAMAN SEMANTİĞİ FARKLI — belirleyici olan bu. `ui/worker.py:343-372`
     her isteğe TOPLAM son tarih koyuyor. Operatör kola bakarken dakikalarca
     meşru biçimde bloklayan `devam_bekle()` o pompayla BAĞDAŞMAZ. Faz 18
     PR 6b tam olarak iki zaman semantiğinin ayrışmasıydı; üçüncüsünü aynı
     pompaya sokmak o hata sınıfını geri getirirdi.
  3. PATLAMA ALANI. `isci.py` 388 satır ve 75 Qt testinin altında geçiyor;
     öğretme yolu çalışıyor ve bu taşıma onu kırmamalı.

PAYLAŞILAN POMPA SOYUTLAMASI ŞİMDİ ÇIKARILMIYOR: `measurement_process.py:60-65`'in
ev kuralı, bugün ikinci tüketicisi olmayan soyutlama üretilmemesi. İki pompa
var olup tekrarı GÖRÜNÜR olunca, kabul ölçütü "sayılar birebir aynı" olan
ayrı bir turda çıkarılır.

İKİ KUYRUK YÜK TAŞIR, BİR DEĞİL. `istek_kuyrugu` istekleri, `kapi_kuyrugu`
operatörün CEVAPLARINI getirir. Gerekçe `measurement_process.py:231-233`'ün
`dur_olayi` için verdiğiyle aynı: `ISTEK_TURLAR` sırasında çocuk dakikalarca
`bir_tur_kos` içindedir ve `istek_kuyrugu.get()`'e HİÇ varmaz. Cevaplar o
kuyruğa konsaydı operatörün verdiği karar turun bitmesini beklerdi — oysa
turu sürdüren şey tam olarak o karardır.

DURDURMA VE DURAKLATMA KUYRUKTAN GEÇMEZ, `Event` kalır. `yokla()` tur başına
~1370 kez çağrılıyor (ölçüldü) ve kuyruğa dokunmamalı; gerekçe
`skills/gate.py:233`'ün birinci kararında yazılı.

KURULUM ŞU AN `app/panel.py:269 _bagla` İLE İKİ KOPYA ve bu adı konmuş bir
borçtur, gizlenmiyor. Kopyayı Faz 19 Q7 kapatacak (`app/panel.py` başsıza
inerken). O güne kadar bekçi bir ÖLÇÜM: `tests/test_cell_process.py`'nin
karşılaştırmalı testi, çocukta koşan turun sayılarının süreç içi
`bir_tur_kos` ile birebir aynı olmasını şart koşuyor. İki kurulum ayrışırsa
sayılar ayrışır ve test kırmızı yanar.

SATIRLARI ÇOCUK ÜRETİR ve bu yüzden bu dosya `app/`'tan içe aktarım yapar.
Yön aşağıdır ve meşrudur: PROJE.md §4'ün katman şemasında operatör arayüzü
uygulama mantığının ÜSTÜNDEDİR. `app/screen.py` saf modüldür — pencere açmaz,
kola komut vermez (kendi docstring'i, Faz 11). Alternatifi Qt tarafının
`app/screen.py`'yi import etmesiydi ve o YANLIŞ olurdu: `app/screen.py`
`vision/drawing.py` üzerinden cv2 yükler, yani pencere sürecine 318 MB'lık
PySide6'nın yanına bir de cv2 girerdi. Burada cv2 ZATEN var ve olmalı.
"""

from __future__ import annotations

import contextlib
import logging
import queue
import time
from typing import Any, Mapping, Optional

from app import calibration_check, screen
from app.session import driver_line
from common import factory, log, part_model, settings
from skills import cycle
from skills import guard as guard_module
from skills import summary as summary_module
from skills.cell import Cell
from skills.gate import ChannelGate

_logger = logging.getLogger("ui.cell_process")

# --- istekler: ebeveyn -> çocuk (istek_kuyrugu) --------------------------
REQUEST_CALIBRATION = "check_calibration"
REQUEST_ROUNDS = "run_rounds"
REQUEST_SHUTDOWN = "shutdown"

# --- cevaplar: ebeveyn -> çocuk (kapi_kuyrugu, AYRI kuyruk) --------------
REQUEST_ANSWER = "operator_answer"

# --- yanıtlar: çocuk -> ebeveyn (cevap_kuyrugu) --------------------------
MESSAGE_READY = "ready"
MESSAGE_CALIBRATION = "calibration_result"
MESSAGE_ROUND = "round"
MESSAGE_WAITING = "waiting"
MESSAGE_QUESTION = "question"
MESSAGE_ANSWERED = "answered"
MESSAGE_FINISHED = "done"
MESSAGE_ERROR = "error"


class RoundPacket:
    """Bir turun arayüze giden hâli — TURŞULANABİLİR olmak zorunda.

    `dataclass` değil sade sınıf ve alanlar yalnız `ndarray`, `str`, `float`,
    `bool`, `tuple`, `list` ve `None`: gerekçe `measurement_process.Onizleme`'de
    ölçülmüş olarak duruyor — içine cv2 nesnesi, lambda ya da açık dosya
    sızarsa çocuk süreç SESSİZCE ölür, ebeveyn kuyruktan hiçbir şey alamaz ve
    pencere "koşuyor" ekranında kalır.

    `TurSonucu` OLDUĞU GİBİ GEÇMEZ ve bu bilinçli: içinde tespitler,
    kareler ve poz nesneleri var; turşulanabilir olsa bile arayüze yetenek
    katmanının kelime dağarcığını sızdırırdı (§4: "arayüz, altındakinin
    kelime dağarcığını yukarı sızdırmaz").

    kare_cizilmis_bgr: üzerine tespitler ÇİZİLMİŞ kare, (H,W,3) uint8, BGR.
        Kol tarama pozuna hiç gidemediyse None — olağan bir durum
        (`app/screen.py:kareyi_ciz`), arayüz o zaman yalnız satırları gösterir.

        KARE PİKSEL OLARAK GEÇER, çizimi burada yapılır. Bedeli ölçülmüş ve
        küçültmeye değmiyor: 640x480x3 = 921 600 bayt, turşulama + çözme
        0.05 ms, aynı karenin RENDER edilmesi 565 ms — taşıma üretimin
        %0.01'i (`measurement_process.py:52-58`). Kazancı ise büyük:
        `vision/drawing.py`'nin ÖLÇÜLMÜŞ etiket çakışma çözümü, kontrast
        şeridi ve kadraj dışı bastırması QPainter'da ikinci kez yazılmaz.

    panel_satirlari / durum_satirlari: METİN PİKSEL OLARAK GEÇMEZ — birkaç
        yüz baytlık `list[tuple[str, str]]`. Taşımanın kendini ödediği yer
        burası: Qt bunları gerçek yazı tipiyle boyayacak ve cv2 panelindeki
        `"+N satir gizlendi"` taşması ortadan kalkacak.

        `durum_satirlari` YALNIZ ÇOCUĞUN BİLEBİLECEĞİ satırları taşır:
        sürücü durumu ve varsa kalibrasyon kontrolü. Kol bağlantısının
        sahibi bu süreçtir (Faz 19 PR 6c-1), yani ebeveyn `durum_al()`
        çağıramaz. Seans durumu satırı ebeveynin işidir ve burada YOK.
    """

    def __init__(
        self,
        round_number: int,
        round_count: int,
        annotated_frame_bgr,
        panel_lines: list[tuple[str, str]],
        status_lines: list[tuple[str, str]],
        fatal: bool,
        completed: bool,
        reason: str,
    ) -> None:
        self.round_number = round_number
        self.round_count = round_count
        self.annotated_frame_bgr = annotated_frame_bgr
        self.panel_lines = panel_lines
        self.status_lines = status_lines
        self.fatal = fatal
        self.completed = completed
        self.reason = reason


class _QueueChannel:
    """`OperatorKanali` sözleşmesinin `multiprocessing.Queue` karşılığı.

    BU SINIF BURADA DURUR, `skills/gate.py`'DE DEĞİL. Kuralı o dosyanın
    kendisi koyuyor (`:204-212`): yetenek katmanı taşıma teknolojisi
    bilmez, kanal ÖRDEK TİPLİdir. `tests/test_architecture.py`'nin
    `test_kapi_sozlesmesi_tasima_bilmez`'i bunu kilitliyor ve kilit tam da
    bu dosya yazılırken işe yarıyor: süreç sınırını geçen kapıyı yazarken
    `skills/gate.py`'ye bir `multiprocessing` import'u sokmak en kolay
    yanlış adım.

    İki kuyruk kullanır ve YÖNLERİ AYRIDIR: sorular `cevap_kuyrugu`'na
    (çocuk -> ebeveyn) yazılır, cevaplar `kapi_kuyrugu`'ndan (ebeveyn ->
    çocuk) okunur.
    """

    def __init__(self, reply_queue, gate_queue) -> None:
        self._reply_queue = reply_queue
        self._gate_queue = gate_queue

    def send_waiting(self, token: int, options: tuple[str, ...]) -> None:
        self._reply_queue.put((MESSAGE_WAITING, token, tuple(options)))

    def send_question(
        self, token: int, reason: str, model_name: str, options: tuple[str, ...]
    ) -> None:
        self._reply_queue.put(
            (MESSAGE_QUESTION, token, reason, model_name, tuple(options))
        )

    def receive_answer(self, timeout_s: float) -> Optional[tuple[int, str]]:
        """`(jeton, secim)` ya da süre dolduysa None.

        SÜRE DOLMASI BURADA BAŞARISIZLIK DEĞİL, NABIZ. Kapı bu çağrıyı kısa
        zaman aşımıyla döngüde yapıyor ve her turda durdurma bayrağını
        yokluyor (`skills/gate.py:233`'ün ikinci kararı): çıplak bloklayan
        bir okuma, pencere kapanınca sonsuza kadar asılırdı.
        """
        try:
            message = self._gate_queue.get(timeout=timeout_s)
        except queue.Empty:
            return None

        if not message or message[0] != REQUEST_ANSWER:
            # Beklenmeyen mesaj SESSİZCE YUTULMAZ. Burayı `pass` ile geçmek,
            # ebeveyndeki bir hatayı "operatör cevap vermiyor" gibi
            # gösterirdi ve kapı sonsuza kadar beklerdi.
            log.warning(
                _logger, "beklenmeyen_kapi_mesaji", round_no=str(message[0] if message else None)
            )
            return None
        return (int(message[1]), str(message[2]))

    def waiting_done(self, token: int, decision: str) -> None:
        self._reply_queue.put((MESSAGE_ANSWERED, token, decision))


@contextlib.contextmanager
def cycle_connection(
    robot_cfg: Mapping[str, Any],
    cell_cfg: Mapping[str, Any],
    vision_cfg: Mapping[str, Any],
    part_cfg: Mapping[str, Any],
    gate,
):
    """Kol, kamera, dedektör, model, hücre ve sahneyi kurar; çıkışta kapatır.

    BAĞLANTI DA `try/finally` İÇİNDE ve bu `app/panel.py:235`'in ölçülmüş
    dersi: kurulum kolu bağladıktan SONRA kamera, dedektör, model ve sahneyi
    kuruyor. O dördünden biri düşerse (ayar eksik, tarif bozuk, dosya yok)
    kapatma hiç koşmazsa simülasyonda bedel sızan bir PyBullet istemcisi,
    gerçek hücrede BAĞLI VE ENERJİLİ BIRAKILMIŞ BİR KOLDUR.

    `kapi` ZORUNLU, `Hucre`'nin varsayılanına bırakılmıyor: varsayılan
    `OtomatikKapi` hiç bloklamaz ve hiç durdurmaz (`skills/cell.py:46-50`).
    Operatör penceresinin sürdüğü bir çevrimde durdurulamayan bir kol,
    Faz 11'in güvenlik şartının sessizce kaybolması olurdu.
    """
    arm = factory.make_robot_driver(robot_cfg, cell_cfg)
    arm.connect()
    try:
        camera = factory.make_camera(cell_cfg, arm)
        camera.connect()
        try:
            cell = Cell(
                arm=arm,
                camera=camera,
                detector=factory.make_detector(vision_cfg, part_cfg, cell_cfg),
                model=part_model.load(part_cfg),
                robot_cfg=dict(robot_cfg),
                cell_cfg=dict(cell_cfg),
                vision_cfg=dict(vision_cfg),
                gate=gate,
            )
            # Simülasyonda parçayı sahne koyar; gerçek hücrede operatör
            # koymuştur ve bu None döner (common/factory.py). Aynı kod iki
            # ortamda da koşar.
            yield cell, factory.make_part_scene(cell_cfg, arm)
        finally:
            camera.disconnect()
    finally:
        arm.disconnect()


def run(
    request_queue,
    gate_queue,
    reply_queue,
    stop_signal,
    pause_signal,
    robot_cfg: Mapping[str, Any],
    cell_cfg: Mapping[str, Any],
    vision_cfg: Mapping[str, Any],
    scenario_cfg: Mapping[str, Any],
    part_cfg: Mapping[str, Any],
) -> None:
    """Çocuk süreç: bir kez bağlanır, istekleri sırayla karşılar.

    İSTİSNA DIŞARI SIZMAZ: sızsaydı çocuk süreç sessizce ölür, ebeveyn
    kuyruktan hiçbir şey alamaz ve pencere "koşuyor" ekranında kalırdı. Hata
    da bir sonuçtur ve kuyruktan geçer.

    İSTEK BAŞINA YAKALANIR, SÜREÇ BAŞINA DEĞİL: bir turun patlaması süreci
    öldürmemeli — operatör sebebi görüp yeniden deneyebilmeli. Yalnız
    KURULUM istisnası ölümcüldür; bağlantı yoksa yapılacak iş de yoktur.
    """
    # PENCERE AÇILMAZ ve bu çocuğun KENDİ sınırında zorlanıyor. Ölçülmüş
    # sızıntı (2026-10-22, `olcum_sureci.py:248-268`): `app/panel.py` `--gui`yi
    # `hucre_cfg["simulasyon"]`e YAZIYOR ve aynı sözlüğü alt katmanlara
    # geçiriyor; zincirin hiçbir halkası onu geri çevirmiyordu. Operatörün
    # baktığı yüzey Qt penceresidir, görüntü oradan geçer.
    #
    # LOG KURULUMUNDAN ÖNCE: pencere açmamak bir GÜVENLİK kararıdır ve bozuk
    # bir `log:` bölümü yüzünden atlanabilir olmamalı. `setdefault`: bölüm
    # yoksa da kapatılmış sayılsın — `ayarlar.al` ile okuyup yazmak, eksik bir
    # `simulasyon:` bölümünde çocuğu ÖLDÜRÜRDÜ, yani pencereyi kapatmak için
    # eklenen satır sürecin düşme sebebi olurdu.
    # `dict()` SIĞ kopyalar ve iç içe `simulasyon` sözlüğü çağıranla
    # PAYLAŞILIR; aşağıdaki iki yazma onun ayarını da değiştirirdi (ölçüldü,
    # `test_cocuk_pencere_ayarini_KENDI_sinirinda_kapatiyor`). Gerçek çocuk
    # süreçte ayar turşulanmış bir kopya olarak geldiği için fark görünmez —
    # süreç İÇİNDE çağrıldığında (testler, ve Q7'de panelin kendisi) görünür.
    # Çocuğun ebeveynin durumuna uzanmaması bu dosyanın temel kuralı.
    #
    # `.get(...) or {}`, `setdefault`tan farklı olarak YAML'ın boş bölümünü de
    # karşılıyor: `simulasyon:` yazıp altını boş bırakmak değeri None yapar ve
    # `setdefault` o None'ı geri verip `None["gui"]` ile çocuğu öldürürdü.
    cell_cfg = dict(cell_cfg)
    cell_cfg["simulation"] = dict(cell_cfg.get("simulation") or {})
    cell_cfg["simulation"]["gui"] = False
    cell_cfg["simulation"]["real_time"] = False

    start_s = time.monotonic()
    try:
        # LOG BU SÜREÇTE YENİDEN KURULUR. `spawn` ile doğan çocuk ana sürecin
        # logging durumunu MİRAS ALMAZ: kök logger'da handler olmaz ve
        # Python'un `lastResort`'u devreye girer (seviye WARNING, biçimsiz,
        # kaynak adsız). Bu satır yazılana kadar çevrimin BÜTÜN INFO
        # telemetrisi sessizce düşerdi — üstelik operatörün fiilen kullandığı
        # yol burası.
        #
        # `try` İÇİNDE, ve bu `olcum_sureci.py:279`'dan BİLİNÇLİ bir ayrılış:
        # orada log kurulumu try'ın dışında duruyor, yani `log:` bölümü eksik
        # ya da bozuk bir ayarda `ayarlar.al` fırlıyor, istisna `kos`tan
        # DIŞARI sızıyor ve çocuk süreç sessizce ölüyor — ebeveyn kuyruktan
        # hiçbir şey alamaz, pencere "koşuyor" ekranında kalır. Bu dosyanın
        # docstring'i tam olarak bunun olmamasını söylüyor, o yüzden log
        # kurulumu da raporlanabilir bir hata. Pencere kapatma yukarıda ve
        # log'dan ÖNCE kalıyor: o bir güvenlik kararı ve `setdefault` ile
        # yazıldığı için fırlayamaz.
        log.setup(settings.get(cell_cfg, "log"))

        operator_cfg = settings.get(cell_cfg, "operator")
        gate = ChannelGate(
            _QueueChannel(reply_queue, gate_queue),
            is_stopped=stop_signal.is_set,
            # Sabit sayı yok: aralık `operator.yoklama_araligi_s`'den geliyor
            # ve anlamı (tuşa basma ile kolun durması arasındaki azami süre)
            # config/cell.yaml'da yazılı.
            poll_interval_s=float(settings.get(operator_cfg, "poll_interval_s")),
            is_paused=pause_signal.is_set,
        )
        with cycle_connection(
            robot_cfg, cell_cfg, vision_cfg, part_cfg, gate
        ) as (cell, part_scene):
            setup_s = time.monotonic() - start_s
            # HAZIR SİNYALİ GÖNDERİLİR ve Q1b onu BAĞLAR. `ui/worker.py:92`
            # aynı sinyali tanımlıyor ama pencere onu hiç bağlamıyor, yani
            # operatör kurulumun saniyeler sürdüğünü hiç öğrenmiyor.
            # Tekrarlanmıyor.
            reply_queue.put((MESSAGE_READY, round(setup_s, 3)))
            _serve_requests(
                request_queue,
                reply_queue,
                cell,
                part_scene,
                cell_cfg,
                scenario_cfg,
            )
    except BaseException as error:  # noqa: BLE001 — gerekçe docstring'de
        reply_queue.put((MESSAGE_ERROR, f"{type(error).__name__}: {error}"))


def _serve_requests(
    request_queue,
    reply_queue,
    cell,
    part_scene,
    cell_cfg: Mapping[str, Any],
    scenario_cfg: Mapping[str, Any],
) -> None:
    while True:
        request = request_queue.get()
        round_no = request[0]
        if round_no == REQUEST_SHUTDOWN:
            return

        try:
            if round_no == REQUEST_CALIBRATION:
                _serve_calibration(reply_queue, cell, cell_cfg)
            elif round_no == REQUEST_ROUNDS:
                _serve_rounds(
                    reply_queue,
                    cell,
                    part_scene,
                    cell_cfg,
                    scenario_cfg,
                    int(request[1]),
                )
            else:
                reply_queue.put((MESSAGE_ERROR, f"bilinmeyen istek: {round_no}"))
        except BaseException as error:  # noqa: BLE001 — gerekçe `kos`ta
            reply_queue.put((MESSAGE_ERROR, f"{type(error).__name__}: {error}"))


def _serve_calibration(reply_queue, cell, cell_cfg: Mapping[str, Any]) -> None:
    """§9'un seans başı rutini — KAPI GEÇİLİR.

    Kontrol saniyeler sürüyor ve referans pozlara gidiyor; o sırada da kol
    durdurulabilmeli. Kapısız çağrıldığında davranış değişmez
    (`app/calibration_check.py:109-115`), yani geçirmemek sessiz bir
    güvenlik kaybı olurdu.
    """
    result = calibration_check.check(
        cell.arm, cell.camera, dict(cell_cfg), gate=cell.gate
    )
    # `KontrolSonucu` NESNE OLARAK GEÇMEZ: `satirlar()` çıktısı + iki skaler
    # geçer. Turşulanabilirlik kuralı `TurPaketi`de yazılı ve aynısı burada
    # da geçerli — arayüzün ihtiyacı olan şey zaten bu üçü.
    reply_queue.put(
        (MESSAGE_CALIBRATION, result.passed, result.state, result.lines())
    )


def _serve_rounds(
    reply_queue,
    cell,
    part_scene,
    cell_cfg: Mapping[str, Any],
    scenario_cfg: Mapping[str, Any],
    round_count: int,
) -> None:
    """İstenen sayıda tur koşar; her turun sonunda bir paket gönderir.

    ÖLÜMCÜL HATADA DURUR (§4: "dur ve kilitlen"). Kilidi SEANS tutar ve seans
    ebeveyndedir, yani burada yapılan şey yalnız durmak ve bayrağı paketle
    bildirmek: `olumcul` gelen turdan sonra ebeveyn yeni tur İSTEMEZ.
    Kararın iki yerde türetilmesi (burada bir, ebeveynde bir) ayrışabilecek
    bir kopya olurdu; `TurSonucu.olumcul` bayrağı tam bu yüzden var
    (`skills/cycle.py:80-84`).
    """
    operator_cfg = settings.get(cell_cfg, "operator")

    for round_number in range(1, round_count + 1):
        if part_scene is not None:
            part_scene.place()

        round_no = cycle.run_one_round(cell, dict(scenario_cfg))
        # Koruma durumu HER TUR bildiriliyor: sayaçlar seans boyu birikiyor,
        # yani son turun özeti seansın tamamını anlatır.
        summary = summary_module.summarize(round_no, guard_module.summary(cell.guard))

        log.event(
            _logger,
            "tur_bitti",
            round_no=round_number,
            completed=summary.completed,
            reason=summary.reason,
            found_holes=summary.found_holes,
            processed=summary.processed,
            fatal=round_no.fatal,
        )

        reply_queue.put(
            (
                MESSAGE_ROUND,
                _make_packet(round_no, summary, cell, operator_cfg, round_number, round_count),
            )
        )
        if round_no.fatal:
            return

    reply_queue.put((MESSAGE_FINISHED,))


def _make_packet(
    round_no, summary, cell, operator_cfg: dict, round_number: int, round_count: int
) -> RoundPacket:
    """Turu arayüze geçecek düz veriye çevirir — kare piksel, metin veri."""
    scan = screen.scan_to_show(round_no)
    frame = screen.draw_frame(
        scan, cell.model, cell.camera.intrinsics_of(), operator_cfg
    )
    return RoundPacket(
        round_number=round_number,
        round_count=round_count,
        annotated_frame_bgr=frame,
        panel_lines=screen.panel_lines(summary, scan, round_number, round_count),
        status_lines=_status_lines(cell),
        fatal=bool(round_no.fatal),
        completed=bool(summary.completed),
        reason=str(summary.reason),
    )


def _status_lines(cell) -> list[tuple[str, str]]:
    """Yalnız bu sürecin bilebileceği durum satırları.

    Sürücü durumu buradan geçmek ZORUNDA: kol bağlantısının sahibi bu
    süreçtir (Faz 19 PR 6c-1, `driver/base.py:149`) ve ebeveyn
    `durum_al()` çağırabilseydi tek sahiplik kuralı çiğnenirdi.

    Seans durumu satırı BURADA YOK ve bu bilinçli: seans makinesi operatörün
    eylemlerine tepki veriyor (`app/session.py`) ve pencerenin yanında durması
    gerekir. İkisi panelde ayrı satır olarak birleşir — `app/panel.py:529`
    bunun niçin tek satıra indirilmediğini anlatıyor.
    """
    return [("driver", driver_line(cell.arm.get_state().state))]
