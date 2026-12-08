"""Çevrim işçisinin testleri (Faz 19 Q1b).

İŞÇİ KURULURKEN SÜREÇ DOĞMUYOR (`ui/cell_worker.py`, `isci.py:129-135`
kalıbı) ve bu dosyanın hızlı kalmasının sebebi o: aşağıdaki testler pencere
de açmıyor, PyBullet de açmıyor. Pompa sahte kuyruklarla besleniyor
(`tests/test_teaching_ui.py:703-760` kalıbı).

Sonda BİR ağır test var ve portun ikinci ölçümünü o yapıyor: operatör
"Durdur"a bastığında kol GERÇEKTEN ne kadar sonra duruyor.
"""

from __future__ import annotations

import importlib.util
import queue
import time

import pytest

from common import settings
from skills.results import REASON_OPERATOR_STOPPED
from ui import cell_process

# DİKKAT: modül düzeyinde `importorskip` KULLANILMAZ — dosyanın tamamını
# atlatır. Atlama yalnız Qt isteyen testlere takılır
# (`tests/test_teaching_ui.py:272-276`'nın kuralı).
_HAS_QT = importlib.util.find_spec("PySide6") is not None
requires_qt = pytest.mark.skipif(not _HAS_QT, reason="PySide6 kurulu degil")


@pytest.fixture(scope="module")
def cfgs() -> dict:
    cell_cfg = settings.load("cell.yaml")
    cell_cfg["simulasyon"]["gui"] = False
    return {
        "robot_cfg": {},
        "hucre_cfg": cell_cfg,
        "vision_cfg": {},
        "senaryo_cfg": {},
        "parca_cfg": {},
    }


def _worker(cfgs: dict):
    """Qt'siz kurulabilen işçi — `run()` çağrılmadığı için süreç doğmaz."""
    from ui.cell_worker import CellWorker

    return CellWorker(
        cfgs["robot_cfg"],
        cfgs["hucre_cfg"],
        cfgs["vision_cfg"],
        cfgs["senaryo_cfg"],
        cfgs["parca_cfg"],
    )


def _release_worker(worker) -> None:
    """Kuyrukları bırakır. `cancel_join_thread` şart — gerekçe Faz 19 Q1a'da
    ölçüldü (`tests/test_teaching_ui.py:_isciyi_birak`): yazılıp okunmayan
    bir kuyruk, tek başına `close()` ile kapatılırsa çöp toplanırken sahipsiz
    bir `BrokenPipeError` izi basıyor."""
    for queue_obj in (worker._request_queue, worker._gate_queue):
        queue_obj.cancel_join_thread()
        queue_obj.close()
        # `join_thread()` ŞART: olmadan besleyici iş parçacığı test bittikten
        # SONRA kapanıyor ve izi başka bir testin çıktısına düşüyor (ölçüldü:
        # bu dosya tek başına temiz, ağır testle birlikte bir iz basıyor).
        queue_obj.join_thread()


# --- kurulum: süreç doğmuyor, bütçe ayardan geliyor ----------------------


@requires_qt
def test_constructor_spawns_no_process(cfgs) -> None:
    """Doğursaydı işçiyi kuran her test bir PyBullet süreci açardı ve bütün
    Qt takımı hızlı kümeden düşerdi."""
    worker = _worker(cfgs)
    try:
        assert worker._process is None
        assert not worker.isRunning()
    finally:
        _release_worker(worker)


@requires_qt
def test_stop_budget_read_from_config(cfgs) -> None:
    """Kodda sabit sayı yok: bütçe `operator.azami_durdurma_suresi_s`'den."""
    worker = _worker(cfgs)
    try:
        assert worker._max_stop_s == float(
            settings.get(cfgs["hucre_cfg"], "operator.azami_durdurma_suresi_s")
        )
    finally:
        _release_worker(worker)


# --- istekler ve cevaplar AYRI kuyruklarda -------------------------------


@requires_qt
def test_answer_goes_to_gate_queue_not_request_queue(cfgs) -> None:
    """Cevap istek kuyruğuna yazılsaydı turun bitmesini beklerdi.

    Çocuk `devam_bekle()` içindeyken istek kuyruğunu OKUMUYOR; oysa turu
    sürdüren şey tam olarak bu cevap.
    """
    worker = _worker(cfgs)
    try:
        worker.reply(4, "devam")

        assert worker._gate_queue.get(timeout=2) == (
            cell_process.REQUEST_ANSWER, 4, "devam",
        )
        with pytest.raises(queue.Empty):
            worker._request_queue.get(timeout=0.3)
    finally:
        _release_worker(worker)


@requires_qt
def test_requests_go_to_request_queue(cfgs) -> None:
    worker = _worker(cfgs)
    try:
        worker.check_calibration()
        worker.run_rounds(3)

        assert worker._request_queue.get(timeout=2) == (
            cell_process.REQUEST_CALIBRATION,
        )
        assert worker._request_queue.get(timeout=2) == (
            cell_process.REQUEST_ROUNDS, 3,
        )
    finally:
        _release_worker(worker)


@requires_qt
def test_sending_request_clears_stale_stop(cfgs) -> None:
    """Durdurulan bir çevrimden sonra "Başlat"a basılırsa yeniden koşmalı.

    Olay kurulu kalsaydı yeni çevrim ilk hareket yoklamasında anında durur
    ve operatör düğmeye bastığı hâlde hiçbir şey olmadığını görürdü.
    """
    worker = _worker(cfgs)
    try:
        worker.halt()
        assert worker._stop_signal.is_set()

        worker.run_rounds(1)

        assert not worker._stop_signal.is_set(), "bayat durdurma yeni istege tasindi"
        assert worker._stop_started_s is None
    finally:
        _release_worker(worker)


@requires_qt
def test_pause_and_resume_toggle_signal(cfgs) -> None:
    """Duraklatma da kuyruktan GEÇMEZ: `yokla()` tur başına ~1370 kez
    çağrılıyor ve kuyruğa dokunmamalı."""
    worker = _worker(cfgs)
    try:
        worker.pause()
        assert worker._pause_signal.is_set()
        worker.resume()
        assert not worker._pause_signal.is_set()
        with pytest.raises(queue.Empty):
            worker._request_queue.get(timeout=0.3)
    finally:
        _release_worker(worker)


@requires_qt
def test_close_stops_first_then_queues_shutdown(cfgs) -> None:
    """Sıra ters olsaydı pencere kapanırken KİLİTLENİRDİ.

    Çocuk tur koşuyorsa ya da operatörün cevabını bekliyorsa istek
    kuyruğunu okumuyor; tek başına KAPAN koymak hiç okunmayacak bir mesaj
    bırakmak olurdu. Durdurma olayı kapıyı çözer, tur kapanır, çocuk istek
    kuyruğuna döner ve KAPAN'ı orada görür.
    """
    worker = _worker(cfgs)
    try:
        worker.shut_down()

        assert worker._stop_signal.is_set(), "kapat() durdurma olayini kurmadi"
        assert worker._request_queue.get(timeout=2) == (cell_process.REQUEST_SHUTDOWN,)
    finally:
        _release_worker(worker)


# --- pompa: mesajlar sinyallere ------------------------------------------


class _FakeProcess:
    """`is_alive()` cevabı sabit olan en küçük süreç taklidi."""

    def __init__(self, alive: bool = True) -> None:
        self._alive = alive
        self.exitcode = None if alive else 1
        self.terminate_count = 0

    def is_alive(self) -> bool:
        return self._alive

    def terminate(self) -> None:
        self.terminate_count += 1
        self._alive = False


def _feed_pump(worker, messages, alive: bool = True, shutdown_message: bool = True):
    """Pompaya verilen mesajları yedirir ve yayılan sinyalleri toplar.

    Gerçek süreç yok: `_kuyrugu_bosalt` yalnız bir kuyruk ve `is_alive()`
    istiyor. Pompa kuyruk boşalınca `is_alive()` False görüp çıkar.

    `kapanis` varsayılan olarak True: çıkış İSTENEN bir kapanış sayılır ve
    pompa sessizce döner. False verilirse aynı ölüm SESSİZ ÖLÜM olur ve
    `basarisiz` yayılır — ikisi ayrı şeyler ve ayrı sınanıyor.
    """
    queue_obj: queue.Queue = queue.Queue()
    for message in messages:
        queue_obj.put(message)

    emitted: list[tuple] = []
    worker.ready.connect(lambda s: emitted.append(("hazir", s)))
    worker.calibration.connect(
        lambda g, d, s: emitted.append(("kalibrasyon", g, d, s))
    )
    worker.round_finished.connect(lambda p: emitted.append(("tur_bitti", p)))
    worker.waiting_state.connect(lambda j, s: emitted.append(("bekliyor", j, s)))
    worker.asked.connect(
        lambda j, signal_box, m, s: emitted.append(("soruldu", j, signal_box, m, s))
    )
    worker.answered.connect(lambda j, k: emitted.append(("cevaplandi", j, k)))
    worker.rounds_done.connect(lambda: emitted.append(("bitti",)))
    worker.failed.connect(lambda m: emitted.append(("basarisiz", m)))

    worker._process = _FakeProcess(alive)
    worker._close_requested = shutdown_message
    worker._drain_queue(queue_obj)
    return emitted


@requires_qt
def test_messages_reach_correct_signals(cfgs) -> None:
    worker = _worker(cfgs)
    try:
        emitted = _feed_pump(
            worker,
            [
                (cell_process.MESSAGE_READY, 3.5),
                (cell_process.MESSAGE_CALIBRATION, True, "gecti", [("a", "b")]),
                (cell_process.MESSAGE_WAITING, 1, ("devam", "durdur")),
                (cell_process.MESSAGE_QUESTION, 2, "ulasilamaz", "d3", ("atla",)),
                (cell_process.MESSAGE_ANSWERED, 2, "atla"),
                (cell_process.MESSAGE_ROUND, "paket-yerine-gecen"),
                (cell_process.MESSAGE_FINISHED,),
            ],
            alive=False,
        )

        names = [y[0] for y in emitted]
        assert names == [
            "hazir", "kalibrasyon", "bekliyor", "soruldu", "cevaplandi",
            "tur_bitti", "bitti",
        ]
        assert emitted[0] == ("hazir", 3.5)
        assert emitted[2] == ("bekliyor", 1, ("devam", "durdur"))
        assert emitted[3] == ("soruldu", 2, "ulasilamaz", "d3", ("atla",))
        assert emitted[5] == ("tur_bitti", "paket-yerine-gecen")
    finally:
        _release_worker(worker)


@requires_qt
def test_unknown_message_does_not_kill_pump(cfgs, caplog) -> None:
    """Yeni bir mesaj tipi eklenip dağıtımı unutulursa çevrim SESSİZCE
    hataya düşmemeli; sorun kendi adıyla loglanır."""
    worker = _worker(cfgs)
    try:
        with caplog.at_level("WARNING"):
            emitted = _feed_pump(
                worker,
                [("bambaska", 1), (cell_process.MESSAGE_FINISHED,)],
                alive=False,
            )

        assert "bilinmeyen_cevrim_mesaji" in caplog.text
        assert [y[0] for y in emitted] == ["bitti"]
    finally:
        _release_worker(worker)


@requires_qt
def test_process_dying_without_message_is_not_silent(cfgs) -> None:
    """Sessiz kalınsaydı pencere sonsuza kadar "koşuyor" derdi."""
    worker = _worker(cfgs)
    try:
        emitted = _feed_pump(worker, [], alive=False, shutdown_message=False)

        assert len(emitted) == 1
        assert emitted[0][0] == "basarisiz"
        assert "beklenmedik sekilde sonlandi" in emitted[0][1]
    finally:
        _release_worker(worker)


@requires_qt
def test_requested_shutdown_not_reported_as_error(cfgs, caplog) -> None:
    """`kapat()`tan sonra çıkan çocuk bir arıza DEĞİL, planlanan son.

    Ayrım olmasaydı pencereyi kapatan operatör, kapanış anında ekranda
    "cevrim sureci beklenmedik sekilde sonlandi" görürdü. `ui/worker.py`
    bugün bu ayrımı yapmıyor (`:257-266`) ve orada görünmemesinin tek sebebi
    pencerenin o anda zaten kapanıyor olması.
    """
    worker = _worker(cfgs)
    try:
        worker.shut_down()
        assert worker._close_requested is True

        with caplog.at_level("INFO"):
            emitted = _feed_pump(worker, [], alive=False)

        assert emitted == [], f"istenen kapanis sinyal yaydi: {emitted}"
        assert "cevrim_sureci_kapandi" in caplog.text
    finally:
        _release_worker(worker)


# --- durdurmanın iki kademesi --------------------------------------------


@requires_qt
def test_stop_not_escalated_before_budget(cfgs) -> None:
    """Kol duruyor olabilir; bütçe dolmadan `terminate()` bağlantıyı
    gereksiz yere öldürürdü."""
    worker = _worker(cfgs)
    try:
        worker.halt()
        assert not worker._should_force_stop()
    finally:
        _release_worker(worker)


@requires_qt
def test_unanswered_stop_escalates_to_force(cfgs) -> None:
    """Kamera render'ının ortasında kapı yoklanamıyor; takılan bir sürücüde
    yumuşak durdurma hiç cevap vermeyebilir."""
    worker = _worker(cfgs)
    try:
        worker.halt()
        # Son tarih MONOTONİK saatten okunuyor, mesaj başına sayaçtan değil.
        worker._stop_started_s = time.monotonic() - (
            worker._max_stop_s + 1.0
        )
        assert worker._should_force_stop()

        emitted = _feed_pump(worker, [])
        assert emitted[-1][0] == "basarisiz"
        assert "zorla sonlandirildi" in emitted[-1][1]
        assert worker._process.terminate_count == 1
    finally:
        _release_worker(worker)


@requires_qt
def test_round_arrival_clears_stop_budget(cfgs) -> None:
    """Çocuktan nihai cevap geldi: durdurma yerine oturdu, zorlama gündemden
    kalkar."""
    worker = _worker(cfgs)
    try:
        worker.halt()
        _feed_pump(
            worker, [(cell_process.MESSAGE_ROUND, "paket")], alive=False
        )
        assert worker._stop_started_s is None
        assert not worker._should_force_stop()
    finally:
        _release_worker(worker)


@requires_qt
def test_waiting_message_keeps_stop_budget(cfgs) -> None:
    """`MESAJ_BEKLIYOR` "durdurma tuttu" demez, "operatörü bekliyorum" der.

    Bütçeyi kaldırsaydı, operatöre soru göndermiş ama durdurmaya cevap
    vermeyen takılmış bir çocuk zorlamaya HİÇ yükselmezdi.
    """
    worker = _worker(cfgs)
    try:
        worker.halt()
        start = worker._stop_started_s
        _feed_pump(
            worker,
            [(cell_process.MESSAGE_WAITING, 1, ("devam", "durdur"))],
            alive=False,
        )
        assert worker._stop_started_s == start
    finally:
        _release_worker(worker)


# --- katman sınırı -------------------------------------------------------


def test_worker_does_not_import_cv2() -> None:
    """Pencere tarafı cv2 görmez — kural `tests/test_architecture.py`'de türetilerek
    koşuyor, burada adıyla da duruyor: satırları ÇOCUK üretiyor, bu dosya
    `app/`'a hiç dokunmuyor."""
    import pathlib
    import sys

    sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
    from test_architecture import imported_names

    names = imported_names(
        pathlib.Path(__file__).resolve().parent.parent / "ui" / "cell_worker.py"
    )
    assert "cv2" not in {name.split(".")[0] for name in names}
    assert not [name for name in names if name.startswith("app")], (
        "Qt tarafi app/ import ediyor -- cv2 pencere surecine girer"
    )


# --- ASIL ÖLÇÜM: operatör Durdur'a bastığında kol ne kadar sonra duruyor --


@requires_qt
@pytest.mark.heavy
@pytest.mark.parametrize("wait_s", [0.1, 0.3, 0.5, 0.7])
def test_stop_latency_measured(wait_s: float) -> None:
    """Gerçek çocuk süreçte, tur ORTASINDA durdurma gecikmesi ölçülüyor.

    Öğretme yolunda bu beş kez ölçülmüştü (0.052 · 0.219 · 0.333 · 0.465 ·
    0.498 s) ve üst sınır bir kare render'ının kalanı. Çevrim yolu AYNI
    mekanizmayı kullanıyor ama ayrı bir kapı (`KanalKapisi`) üzerinden ve
    ayrı bir kuyruk düzeniyle; ölçüm tekrarlanmadan "aynıdır" denmez.

    DÖRT AYRI AN ÖLÇÜLÜYOR (`bekleme_s`) ve bu şart: gecikme, durdurmaya
    basıldığı anın kare render'ı içinde nereye denk geldiğine bağlı. Tek
    andan ölçmek, hep aynı yere denk gelen bir ölçümü "üst sınır" sanmak
    olurdu — ilk koşuda beş tekrarın hepsi 0.171-0.182 s çıktı, çünkü hepsi
    aynı anı örnekliyordu.

    ÖLÇÜLEN (2026-10-23, macOS, simülasyon):

        basıldığı an  0.1 s -> gecikme 0.563 s
                      0.3 s ->         0.384 s
                      0.5 s ->         0.182 s
                      0.7 s ->         0.016 s

    BASILMA ANI + GECİKME ≈ SABİT (0.663 · 0.684 · 0.682 · 0.716 s) ve bu
    toplamın sabitliği ölçümün kendisinden daha çok şey söylüyor: gecikme
    "karenin kalanı" değil, BİR SONRAKİ KAPI YOKLAMASINA KALAN SÜRE.
    Yoklanmayan tek aralık `skills/scan.py:107-116`: kare alınması +
    tespit + oturtma. Kapı hareket ve durulum beklemelerinin İÇİNDE her
    turda yoklanıyor (`skills/waiting.py:52,74`), o yüzden geç basıldığında
    gecikme 16 ms'e iniyor.

    ÖĞRETME YOLUNUN KARE DÖNGÜSÜ DÜZELTMESİ BURAYA GEREKMİYOR.
    `skills/teaching.py:585-594` kare döngüsüne bir yoklama ekliyor ve
    gerekçesi orada ölçülü (poz başına DÖRT kare ~2.4 s; yoklama olmadan
    durdurma 1.204 s'de yakalanıyordu). Çevrimin taraması poz başına TEK
    kare alıyor, yani arka arkaya yoklanmayan bir kare dizisi yok —
    eklenecek yoklama render'ın ortasına giremez ve kazanç yalnız tespit +
    oturtma kadar olurdu. Ölçüm yapılmadan "aynı hata burada da var"
    denmedi; ölçüldü ve yoktu.

    0.563 s, öğretme yolunda ölçülen üst sınırın (0.498 s) bir miktar
    ÜSTÜNDE ve sebebi bu: oradaki kesilemez birim bir render, buradaki
    render + görüntü işleme hattı. İkisi aynı iş değil.

    KABUL ÖLÇÜTÜ: gecikme ayardaki zorlama
    bütçesinin (`operator.azami_durdurma_suresi_s`) altında kalmalı, yoksa
    yumuşak durdurma pratikte hiç tutmuyor ve her durdurma `terminate()`'e
    yükseliyor demektir — bağlantı her seferinde ölür.

    Ölçülen şey SÜREÇLER ARASI gecikme: olay kurulduğu an ile çocuğun
    `operator_durdurdu` sebebiyle kapanan turu bildirdiği an arası.
    """
    import multiprocessing

    scenario_cfg = settings.load("senaryo/delik_dolasma.yaml")
    cell_cfg = settings.load("cell.yaml")
    cell_cfg["simulasyon"]["gui"] = False
    cell_cfg["simulasyon"]["gercek_zamanli"] = False
    robot_cfg = settings.load("robot.yaml")
    vision_cfg = settings.load("vision.yaml")
    part_cfg = settings.load(settings.get(scenario_cfg, "senaryo.parca"))

    context = multiprocessing.get_context("spawn")
    request_queue = context.Queue()
    gate_queue = context.Queue()
    reply_queue = context.Queue()
    stop_signal = context.Event()
    pause_signal = context.Event()

    process = context.Process(
        target=cell_process.run,
        args=(
            request_queue, gate_queue, reply_queue, stop_signal, pause_signal,
            robot_cfg, cell_cfg, vision_cfg, scenario_cfg, part_cfg,
        ),
        daemon=True,
    )
    process.start()
    try:
        ready = reply_queue.get(timeout=300)
        assert ready[0] == cell_process.MESSAGE_READY, f"kurulum dustu: {ready}"

        request_queue.put((cell_process.REQUEST_ROUNDS, 1))
        # Tur BAŞLADIKTAN sonra durduruluyor: hemen durdurmak, kapının ilk
        # yoklamasını ölçmek olurdu ve ölçülmek istenen şey hareketin
        # ORTASINDAN dönüş.
        time.sleep(wait_s)

        pressed_s = time.monotonic()
        stop_signal.set()

        while True:
            message = reply_queue.get(timeout=300)
            if message[0] == cell_process.MESSAGE_ROUND:
                delay_s = time.monotonic() - pressed_s
                packet = message[1]
                break
            if message[0] == cell_process.MESSAGE_ERROR:
                raise AssertionError(f"cocuk hata verdi: {message[1]}")

        print(f"\nOLCULEN durdurma gecikmesi ({wait_s} s sonra): {delay_s:.3f} s")
        max_s = float(settings.get(cell_cfg, "operator.azami_durdurma_suresi_s"))
        assert delay_s < max_s, (
            f"durdurma gecikmesi {delay_s:.3f} s, zorlama butcesi {max_s} s -- "
            "yumusak durdurma pratikte tutmuyor"
        )
        assert not packet.completed, "durdurulan tur tamamlandi dondu"
        assert packet.reason == REASON_OPERATOR_STOPPED, (
            f"tur '{packet.reason}' sebebiyle kapandi, durdurma gorulmemis"
        )

        request_queue.put((cell_process.REQUEST_SHUTDOWN,))
    finally:
        process.join(timeout=30)
        if process.is_alive():
            process.terminate()
        for queue_obj in (request_queue, gate_queue, reply_queue):
            queue_obj.cancel_join_thread()
            queue_obj.close()
            queue_obj.join_thread()
