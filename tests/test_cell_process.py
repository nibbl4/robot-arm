"""Çevrimi ayrı sürece taşıyan katmanın testleri (Faz 19 Q1a).

İKİ KÜME, İKİ FARKLI SORU:

  HIZLI testler süreç AÇMAZ. Kuyruk ördek tipli olduğu için yerine düz
  `queue.Queue` geçiyor ve sınanan şey SÖZLEŞME: hangi yük hangi kuyruğa
  yazılıyor, süre dolunca ne dönüyor, beklenmeyen mesaj ne oluyor.

  AĞIR test (`@pytest.mark.agir`) portun asıl iddiasını ölçüyor: çocuk
  süreçte koşan bir turun sayıları, süreç içi `bir_tur_kos` ile BİREBİR aynı
  olmalı. Taşıma bir düzeltme değil YER DEĞİŞTİRMEDİR; sayı oynarsa taşıma
  yanlıştır.
"""

from __future__ import annotations

import multiprocessing
import pickle
import queue

import numpy as np
import pytest

from app import screen
from common import factory, part_model, settings
from skills import cycle
from skills import guard as guard_module
from skills import summary as summary_module
from skills.cell import Cell
from skills.gate import ANSWER_STOP, ChannelGate, OperatorChannel, Question
from ui import cell_process

# --- kanal sözleşmesi ----------------------------------------------------


def _channel():
    """Kanal + iki kuyruk. `multiprocessing.Queue` yerine düz kuyruk.

    Kanalın ördek tipli olması `skills/gate.py:204-212`'nin kuralı ve bu
    test onun karşılığı: taşıma teknolojisi sınanmıyor, SÖZLEŞME sınanıyor.
    """
    reply_queue: queue.Queue = queue.Queue()
    gate_queue: queue.Queue = queue.Queue()
    return (
        cell_process._QueueChannel(reply_queue, gate_queue),
        reply_queue,
        gate_queue,
    )


def test_channel_implements_operator_channel_contract() -> None:
    channel, _, _ = _channel()
    assert isinstance(channel, OperatorChannel)


def test_waiting_and_question_written_to_reply_queue() -> None:
    channel, reply_queue, gate_queue = _channel()

    channel.send_waiting(7, ("resume", "stop"))
    channel.send_question(8, "unreachable", "d3", ("skip", "stop"))
    channel.waiting_done(8, "skip")

    assert reply_queue.get_nowait() == (
        cell_process.MESSAGE_WAITING, 7, ("resume", "stop"),
    )
    assert reply_queue.get_nowait() == (
        cell_process.MESSAGE_QUESTION, 8, "unreachable", "d3", ("skip", "stop"),
    )
    assert reply_queue.get_nowait() == (cell_process.MESSAGE_ANSWERED, 8, "skip")
    # Sorular EBEVEYNE gider; cevap kuyruğu ters yöndedir ve kirlenmemeli.
    assert gate_queue.empty()


def test_receive_answer_returns_none_on_timeout() -> None:
    """Süre dolması BAŞARISIZLIK DEĞİL, NABIZ.

    Kapı bu çağrıyı döngüde yapıp her turda durdurma bayrağını yokluyor
    (`skills/gate.py:233`'ün ikinci kararı). None dönmek yerine fırlasaydı
    operatör düşünürken kapı çökerdi.
    """
    channel, _, _ = _channel()
    assert channel.receive_answer(0.001) is None


def test_receive_answer_decodes_token_and_choice() -> None:
    channel, _, gate_queue = _channel()
    gate_queue.put((cell_process.REQUEST_ANSWER, 3, "resume"))
    assert channel.receive_answer(0.1) == (3, "resume")


def test_unexpected_gate_message_not_swallowed(caplog) -> None:
    """Yanlış mesaj düşürülür ama loglanır.

    Sessizce geçilseydi ebeveyndeki bir hata "operatör cevap vermiyor" gibi
    görünür ve kapı sonsuza kadar beklerdi — teşhis edilemez bir donma.
    """
    channel, _, gate_queue = _channel()
    gate_queue.put(("a_completely_different_message", 1, "resume"))

    with caplog.at_level("WARNING"):
        assert channel.receive_answer(0.1) is None

    assert "unexpected_gate_message" in caplog.text


def test_gate_receives_answer_over_two_queues() -> None:
    """`KanalKapisi` + `_KuyrukKanali` birlikte: soru gidiyor, cevap dönüyor.

    Q2'de kapı yazıldı ve testlendi ama hiçbir taşımaya bağlı DEĞİLDİ. Bu
    test o boşluğu kapatıyor: kapı artık gerçek bir kuyruk çiftinin üstünde
    koşuyor.
    """
    channel, reply_queue, gate_queue = _channel()
    gate = ChannelGate(
        channel, is_stopped=lambda: False, poll_interval_s=0.001
    )

    # Cevap ÖNCE konuyor: kapı `sor()` içinde bloklar ve testte ikinci bir iş
    # parçacığı açmak, sınanan şeyi (jeton eşleşmesi) gürültüye boğardı.
    gate_queue.put((cell_process.REQUEST_ANSWER, 1, "skip"))
    answer = gate.ask(Question(reason="unreachable", model_name="d3", options=("skip",)))

    assert answer.choice == "skip"
    assert reply_queue.get_nowait()[0] == cell_process.MESSAGE_QUESTION
    assert reply_queue.get_nowait() == (cell_process.MESSAGE_ANSWERED, 1, "skip")


def test_stale_answer_rejected_by_token() -> None:
    """Jetonu eşleşmeyen cevap SORUYU YEMİYOR.

    `skills/gate.py:233`'ün dördüncü kararı: jetonsuz, 1. soru için
    tıklanan ama geç ulaşan bir cevabı 2. soru yerdi. Burada bayat cevap
    kuyrukta hazır duruyor; kapı onu düşürüp döngüde kalmalı ve ancak
    durdurma bayrağıyla çıkmalı.
    """
    channel, _, gate_queue = _channel()
    gate_queue.put((cell_process.REQUEST_ANSWER, 99, "skip"))

    class _StopsAtOnce:
        """İlk yoklamada geçirir (soru gönderilsin), sonrakinde durdurur."""

        def __init__(self) -> None:
            self.count = 0

        def __call__(self) -> bool:
            self.count += 1
            return self.count > 2

    gate = ChannelGate(channel, is_stopped=_StopsAtOnce(), poll_interval_s=0.001)
    answer = gate.ask(Question(reason="unreachable", model_name="d3", options=("skip",)))

    assert answer.choice == ANSWER_STOP, "a stale answer consumed the question"


# --- paketin turşulanabilirliği ------------------------------------------


def test_round_packet_is_picklable() -> None:
    """Paket süreç sınırını geçecek; içine turşulanamaz bir şey sızarsa
    çocuk SESSİZCE ölür ve pencere "koşuyor" ekranında kalır."""
    packet = cell_process.RoundPacket(
        round_number=1,
        round_count=3,
        annotated_frame_bgr=np.zeros((4, 4, 3), dtype=np.uint8),
        panel_lines=[("round", "1 / 3")],
        status_lines=[("driver", "ready")],
        fatal=False,
        completed=True,
        reason="ok",
    )

    resolved = pickle.loads(pickle.dumps(packet))

    assert resolved.round_number == 1
    assert resolved.panel_lines == [("round", "1 / 3")]
    assert resolved.status_lines == [("driver", "ready")]
    assert resolved.annotated_frame_bgr.shape == (4, 4, 3)
    assert resolved.reason == "ok"


def test_packet_without_frame_is_picklable() -> None:
    """Kol tarama pozuna hiç gidemediğinde kare None olur — olağan durum."""
    packet = cell_process.RoundPacket(
        round_number=1, round_count=1, annotated_frame_bgr=None,
        panel_lines=[], status_lines=[], fatal=True,
        completed=False, reason="driver_error",
    )
    assert pickle.loads(pickle.dumps(packet)).annotated_frame_bgr is None


# --- hata yolu: istisna kuyruktan geçer, dışarı sızmaz -------------------


def test_broken_config_error_travels_through_queue() -> None:
    """`log:` bölümü olmayan ayarda bile `kos()` fırlamıyor, HATA koyuyor.

    Fırlasaydı çocuk süreç sessizce ölürdü: ebeveyn kuyruktan hiçbir şey
    alamaz ve pencere sonsuza kadar "koşuyor" der. Hata da bir sonuçtur ve
    kuyruktan geçer.
    """
    reply_queue: queue.Queue = queue.Queue()

    cell_process.run(
        request_queue=queue.Queue(),
        gate_queue=queue.Queue(),
        reply_queue=reply_queue,
        stop_signal=multiprocessing.Event(),
        pause_signal=multiprocessing.Event(),
        robot_cfg={},
        cell_cfg={},          # `log:` ve `operator:` bölümleri YOK
        vision_cfg={},
        scenario_cfg={},
        part_cfg={},
    )

    message = reply_queue.get_nowait()
    assert message[0] == cell_process.MESSAGE_ERROR
    assert reply_queue.empty(), "no other message should be queued after an error"


def test_child_overrides_window_setting_at_its_boundary() -> None:
    """`--gui` sızıntısı burada da kapalı — ölçülmüş bir hatanın tekrarı değil.

    `kos()` kendisine verilen ayarı KOPYALAYIP pencereyi kapatıyor; çağıranın
    sözlüğü de kirlenmemeli, yoksa ebeveynin kendi ayarı sessizce değişirdi.
    """
    cell_cfg = {"simulation": {"gui": True, "real_time": True}}

    cell_process.run(
        request_queue=queue.Queue(),
        gate_queue=queue.Queue(),
        reply_queue=queue.Queue(),
        stop_signal=multiprocessing.Event(),
        pause_signal=multiprocessing.Event(),
        robot_cfg={},
        cell_cfg=cell_cfg,
        vision_cfg={},
        scenario_cfg={},
        part_cfg={},
    )

    assert cell_cfg["simulation"]["gui"] is True, "the caller's settings were modified"


# --- ASIL KABUL ÖLÇÜTÜ: sayılar yer değiştirmeyle oynamaz ----------------


_ROUND_COUNT = 1


def _settings():
    scenario_cfg = settings.load("scenarios/hole_tour.yaml")
    cell_cfg = settings.load("cell.yaml")
    cell_cfg["simulation"]["gui"] = False
    cell_cfg["simulation"]["real_time"] = False
    return {
        "robot_cfg": settings.load("robot.yaml"),
        "cell_cfg": cell_cfg,
        "vision_cfg": settings.load("vision.yaml"),
        "scenario_cfg": scenario_cfg,
        "part_cfg": settings.load(settings.get(scenario_cfg, "scenario.part")),
    }


def _in_process_round(cfgs):
    """Referans koşu: tur SÜREÇ İÇİNDE koşuyor (`tests/test_scenario.py` kalıbı).

    `(ozet, tarama, model, ic_parametreler)` döner — çocuğun ürettiği
    satırların referansı bunlardan kuruluyor.
    """
    arm = factory.make_robot_driver(cfgs["robot_cfg"], cfgs["cell_cfg"])
    arm.connect()
    try:
        camera = factory.make_camera(cfgs["cell_cfg"], arm)
        camera.connect()
        try:
            cell = Cell(
                arm=arm,
                camera=camera,
                detector=factory.make_detector(
                    cfgs["vision_cfg"], cfgs["part_cfg"], cfgs["cell_cfg"]
                ),
                model=part_model.load(cfgs["part_cfg"]),
                robot_cfg=cfgs["robot_cfg"],
                cell_cfg=cfgs["cell_cfg"],
                vision_cfg=cfgs["vision_cfg"],
            )
            part_scene = factory.make_part_scene(cfgs["cell_cfg"], arm)
            # TEK yerleştirme, TAZE sahne: `sim/scene.py:96-101` üreteci sahne
            # başına bir kez kuruyor ve tohum `config/parts/plate_small.yaml`'da
            # sabit (20260817), yani iki koşu AYNI yerleşime bakıyor.
            # Tekrarlanabilirlik buna dayanıyor, varsayıma değil.
            if part_scene is not None:
                part_scene.place()
            round_no = cycle.run_one_round(cell, cfgs["scenario_cfg"])
            return (
                summary_module.summarize(round_no, guard_module.summary(cell.guard)),
                screen.scan_to_show(round_no),
            )
        finally:
            camera.disconnect()
    finally:
        arm.disconnect()


def _packet_from_child(cfgs) -> cell_process.RoundPacket:
    """Aynı turu GERÇEK bir çocuk süreçte koşturur ve paketi getirir.

    `spawn` bilerek: `multiprocessing.get_context("spawn")` üretimde
    kullanılan bağlam (`ui/worker.py:129`) ve hedef modülü yeniden import
    eder — Qt sızıntısı gibi hatalar ancak bu yolda görünür.
    """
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
            dict(cfgs["robot_cfg"]), dict(cfgs["cell_cfg"]),
            dict(cfgs["vision_cfg"]), dict(cfgs["scenario_cfg"]),
            dict(cfgs["part_cfg"]),
        ),
        daemon=True,
    )
    process.start()
    try:
        request_queue.put((cell_process.REQUEST_ROUNDS, _ROUND_COUNT))
        packet = None
        while True:
            message = reply_queue.get(timeout=300)
            if message[0] == cell_process.MESSAGE_ERROR:
                raise AssertionError(f"the child process failed: {message[1]}")
            if message[0] == cell_process.MESSAGE_ROUND:
                packet = message[1]
            if message[0] == cell_process.MESSAGE_FINISHED:
                break
        assert packet is not None, "the round packet never arrived"
        request_queue.put((cell_process.REQUEST_SHUTDOWN,))
        return packet
    finally:
        process.join(timeout=30)
        if process.is_alive():
            process.terminate()
        # KUYRUKLAR KAPATILIR ve bu ölçülmüş bir gürültünün düzeltmesi:
        # kapatılmadığında besleyici iş parçacıkları çocuk öldükten SONRA
        # boşalmaya çalışıyor ve takımın ilerleyen bir yerinde (ölçüldü:
        # `test_ogretme_arayuz.py`'nin ortasında) `BrokenPipeError` izi
        # basılıyordu — başka bir testin çıktısına yazılan, sahibi
        # belirsiz bir hata. Kural zaten yazılı: `ui/worker.py:236-241`.
        #
        # `cancel_join_thread` ÖNCE: tur bitti ve çocuk kapandı, yani
        # boşalmamış veri kaldıysa gidecek yeri yok. Atılması bilinçli;
        # `join_thread` onsuz çağrılırsa okuyucusu olmayan bir boruyu
        # beklerken ASILIR.
        for queue_obj in (request_queue, gate_queue, reply_queue):
            queue_obj.cancel_join_thread()
            queue_obj.close()
            queue_obj.join_thread()


@pytest.mark.heavy
def test_child_round_matches_in_process_round() -> None:
    """PORTUN ASIL İDDİASI: taşıma sayıları kıpırdatmıyor.

    Aynı tur iki kez koşuyor — bir kez süreç İÇİNDE (referans), bir kez
    GERÇEK bir çocuk süreçte — ve operatöre giden satırların TAMAMI birebir
    eşit olmalı. Liste eşitliği, elle seçilmiş alan eşitliği DEĞİL: altküme
    seçmek, oynayan alanın gözden kaçması demek olurdu. Liste bu parçada
    otuzdan fazla satır taşıyor (sayılar, atlananlar, sebep histogramı, tanı
    satırları, eleme hunisi).

    TEKRARLANABİLİRLİĞİN DAYANAĞI ÖLÇÜLÜ, varsayım değil: yerleşim üreteci
    sahne başına bir kez kuruluyor (`sim/scene.py:96-101`) ve tohum
    `config/parts/plate_small.yaml:81`'de sabit (20260817), yani taze sahnede
    tek `yerlestir()` iki koşuda da aynı yerleşimi verir. Simülasyonun süreç
    sınırı boyunca determinist olduğu ayrıca ölçülmüş: §3 dökümünün 243 ham
    satırı iki ayrı süreçte birebir aynı çıkıyor.

    BU KARŞILAŞTIRMANIN SINIRI ADI KONUYOR: satırlar biçimlenmiş metin ve
    biçimleme yuvarlıyor (`app/screen.py:_mm` 3 basamak, süreler 2). Bu
    basamakların ALTINDA doğan bir kayma burada görünmez. Ham hassasiyetin
    bekçisi ayrı ve bu PR'da da koşuldu: `app/measure_detection.py`'nin 17 basamaklı
    dökümü (243 satır), PR öncesi/sonrası `diff` boş.
    """
    cfgs = _settings()

    expected_summary, expected_scan = _in_process_round(cfgs)
    expected_lines = screen.panel_lines(
        expected_summary, expected_scan, 1, _ROUND_COUNT
    )

    packet = _packet_from_child(cfgs)

    assert packet.panel_lines == expected_lines, (
        "the lines of a round run in the child differ from those run in process; moving it is a "
        "relocation, not a fix, so a changed number means the move is wrong"
    )
    assert packet.completed == expected_summary.completed
    assert packet.reason == expected_summary.reason
    assert packet.fatal is False
    assert packet.round_number == 1
    assert packet.round_count == _ROUND_COUNT
    assert packet.annotated_frame_bgr is not None, "the child did not draw the frame"
    assert packet.annotated_frame_bgr.shape == expected_scan.frame.color.shape
    # Sürücü durumu YALNIZ çocuğun bilebileceği satır: kol bağlantısının
    # sahibi o süreç (Faz 19 PR 6c-1).
    assert dict(packet.status_lines)["driver"], "driver status line is empty"
