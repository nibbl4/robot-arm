"""Operatör panelinin testleri — Faz 11.

Buradaki testler PENCERE AÇMAZ ve SİMÜLATÖR KURMAZ: sınanan şey çizim değil,
KARAR yollarıdır. Kapı (skills/gate.py) soyut bir sözleşme olduğu için sahte
bir uygulama yazmak kolaydır ve bu, sözleşmenin gerçekten sunumdan bağımsız
olduğunun kanıtıdır.

Korunan şey bir sayı değil bir DAVRANIŞ: kol hareket ederken durdurulabilmeli
ve durduktan sonra kendiliğinden bir sonraki işe geçmemeli. §13 bunu bir
güvenlik şartı olarak yazıyor ve Faz 15'ten (gerçek sürücü) önce bitmesini
istiyor.
"""

from __future__ import annotations

import math
import pathlib

import pytest

from app import calibrate_intrinsics, calibration_check
from app.session import InvalidTransition, Session, SessionState
from common import calibration, settings
from driver.base import IKUnsolvable, Pose, RobotState, StatusCode
from skills import results
from skills import targets as targets_module
from skills.cell import Cell
from skills.errors import CLASS_RECOVERABLE, ErrorClasses
from skills.gate import (
    ANSWER_END_ROUND,
    ANSWER_RETRY,
    ANSWER_SKIP,
    ANSWER_STOP,
    AutoGate,
    ChannelGate,
    Decision,
    FlagGate,
    OperatorChannel,
    OperatorGate,
    Question,
)
from skills.motion import git, touch
from skills.tour import ON_ERROR_SKIP, tour_targets

_REPO_ROOT = pathlib.Path(__file__).resolve().parent.parent

TOP_SURFACE_Z_M = 0.306

TOUCH_CFG = {
    "approach_height_m": 0.06,
    "descent_depth_m": 0.0,
    "contact_dwell_s": 0.0,
    "tip_roll_pitch_rad": [math.pi, 0.0],
    "auto_yaw": True,
}


# --- sahteler ------------------------------------------------------------


class SlowArm:
    """Hareketi ANINDA bitmeyen sahte sürücü.

    tests/test_skills.py'deki SahteKol'dan tek farkı bu ve fark bu dosyanın
    var oluş sebebi: `bitti_mi()` derhâl True dönerse bekleme döngüsü hiç
    dönmez, kapı hiç yoklanmaz ve "hareketin ORTASINDA durdur" sınanamaz.
    """

    def __init__(self, step_count: int = 5) -> None:
        self.commands: list[tuple[str, Pose | None]] = []
        self.stop_count = 0
        self.pose = Pose(position_m=(0.5, 0.0, 0.5), orientation_quat=(0.0, 0.0, 0.0, 1.0))
        self.time_s = 0.0
        self._step_count = step_count
        self._remaining = 0
        self._target: Pose | None = None
        self._state = StatusCode.READY
        self._configuration = tuple(
            settings.get(settings.load("robot.yaml"), "robot.start_joint_angles_rad")
        )

    def _command(self, name: str, target: Pose | None) -> None:
        self.commands.append((name, target))
        self.time_s += 1.0
        self._remaining = self._step_count
        self._target = target
        self._state = StatusCode.RUNNING

    def move_to_pose(self, target: Pose, speed_scale=None) -> None:
        self._command("move_pose", target)

    def move_linear(self, target: Pose, speed_scale=None) -> None:
        self._command("move_linear", target)

    def move_joints(self, angles, speed_scale=None) -> None:
        self._command("move_joints", None)

    def stop(self) -> None:
        """Gerçek sürücünün sözleşmesi: komutu İPTAL eder, HAZIR'a döner."""
        self.stop_count += 1
        self._remaining = 0
        self._target = None
        self._state = StatusCode.READY

    def is_done(self) -> bool:
        self.time_s += 0.1
        if self._remaining <= 0:
            return True
        self._remaining -= 1
        if self._remaining == 0:
            # Hareket kendiliğinden bitti: hedefe varıldı.
            if self._target is not None:
                self.pose = self._target
            self._state = StatusCode.READY
            return True
        return False

    def inverse_kinematics(self, target: Pose, seed=None):
        return self._configuration

    def joint_limits_rad(self):
        return tuple((-3.0, 3.0) for _ in self._configuration)

    def get_state(self) -> RobotState:
        return RobotState(
            joint_angles_rad=self._configuration,
            joint_velocities_rad_s=tuple(0.0 for _ in self._configuration),
            tip_pose_in_robot_base=self.pose,
            flange_pose_in_robot_base=self.pose,
            state=self._state,
            timestamp_s=self.time_s,
        )


class ScriptedGate(OperatorGate):
    """Kararları önceden yazılmış kapı. Tükendiğinde DEVAM der."""

    def __init__(self, decisions=(), resume_decisions=(), answers=()) -> None:
        self._decisions = list(decisions)
        self._resume_decisions = list(resume_decisions)
        self._answers = list(answers)
        self.asked_items: list[Question] = []
        self.resume_wait_count = 0

    def poll(self) -> Decision:
        return self._decisions.pop(0) if self._decisions else Decision.CONTINUE

    def wait_to_resume(self) -> Decision:
        self.resume_wait_count += 1
        return self._resume_decisions.pop(0) if self._resume_decisions else Decision.CONTINUE

    def ask(self, question: Question):
        self.asked_items.append(question)
        from skills.gate import Answer

        return Answer(self._answers.pop(0) if self._answers else ANSWER_SKIP)


@pytest.fixture(scope="module")
def cfgs() -> tuple[dict, dict, dict]:
    return (
        settings.load("robot.yaml"),
        settings.load("cell.yaml"),
        settings.load("vision.yaml"),
    )


def _cell(arm, cfgs, gate=None) -> Cell:
    robot_cfg, cell_cfg, vision_cfg = cfgs
    return Cell(
        arm=arm, camera=None, detector=None, model=None,
        robot_cfg=robot_cfg, cell_cfg=cell_cfg, vision_cfg=vision_cfg,
        gate=gate,
    )


def _target_pose(x: float = 0.55) -> Pose:
    return Pose(position_m=(x, 0.02, TOP_SURFACE_Z_M), orientation_quat=(0.0, 0.0, 0.0, 1.0))


class FakeTarget:
    def __init__(self, model_name: str, pose: Pose) -> None:
        self.model_name = model_name
        self.pose_in_world = pose


# --- kapısız davranış korunuyor mu --------------------------------------


def test_cell_without_gate_gets_auto_gate(cfgs) -> None:
    """Kapı verilmezse davranış eskisiyle aynı olmalı — §3'ün ölçümleri buna bağlı."""
    cell = _cell(SlowArm(), cfgs)
    assert isinstance(cell.gate, AutoGate)
    assert cell.gate.poll() is Decision.CONTINUE


def test_auto_gate_never_blocks(cfgs) -> None:
    arm = SlowArm()
    result = git(_cell(arm, cfgs), _target_pose())
    assert result.success
    assert arm.stop_count == 0


# --- durdur --------------------------------------------------------------


def test_stop_halts_arm_mid_motion(cfgs) -> None:
    """Güvenlik şartının kendisi: tuş, hareket BİTMEDEN etki etmeli."""
    arm = SlowArm(step_count=5)
    # İlk iki yoklama DEVAM, üçüncüsü DURDUR: hareket henüz sürüyor.
    gate = ScriptedGate(decisions=[Decision.CONTINUE, Decision.CONTINUE, Decision.STOP])
    result = git(_cell(arm, cfgs, gate), _target_pose())

    assert not result.success
    assert result.reason == results.REASON_OPERATOR_STOPPED
    assert arm.stop_count == 1
    # Hedefe VARILMADI: kol yolda durduruldu.
    assert arm.pose.position_m[0] != pytest.approx(_target_pose().position_m[0])


def test_pause_resume_recommands_motion(cfgs) -> None:
    """`dur()` komutu iptal eder; devam etmek yeniden komutlamaktır."""
    arm = SlowArm(step_count=5)
    gate = ScriptedGate(
        decisions=[Decision.CONTINUE, Decision.PAUSE],
        resume_decisions=[Decision.CONTINUE],
    )
    result = git(_cell(arm, cfgs, gate), _target_pose())

    assert result.success
    assert arm.stop_count == 1
    assert gate.resume_wait_count == 1
    # AYNI hedef İKİ kez komutlandı: bir kez baştan, bir kez duraklamadan sonra.
    move_to_pose_commands = [name for name, _ in arm.commands if name == "move_pose"]
    assert len(move_to_pose_commands) == 2


def test_can_stop_while_paused(cfgs) -> None:
    arm = SlowArm(step_count=5)
    gate = ScriptedGate(
        decisions=[Decision.PAUSE],
        resume_decisions=[Decision.STOP],
    )
    result = git(_cell(arm, cfgs, gate), _target_pose())

    assert not result.success
    assert result.reason == results.REASON_OPERATOR_STOPPED
    assert len([name for name, _ in arm.commands if name == "move_pose"]) == 1


def test_stop_ignores_skip_and_continue(cfgs) -> None:
    """Operatör durdurduysa sıradaki deliğe GİDİLMEZ.

    `skip_and_continue` sanayide doğru varsayılandır (bir deliğin tutmaması
    olağandır), ama operatör durdurması bir arıza değil bir KARARDIR ve
    ona uygulanırsa tuşun anlamı kalmaz.
    """
    arm = SlowArm(step_count=3)
    gate = ScriptedGate(decisions=[Decision.STOP])
    targets = [FakeTarget("d1", _target_pose(0.55)), FakeTarget("d2", _target_pose(0.56))]

    result = tour_targets(
        _cell(arm, cfgs, gate), targets, TOUCH_CFG, ON_ERROR_SKIP
    )

    assert not result.success
    assert result.reason == results.REASON_OPERATOR_STOPPED
    # İKİNCİ deliğe hiç girişilmedi.
    assert len(result.touches) == 1


def test_stopped_touch_retracts_to_safe_height(cfgs) -> None:
    """Uç deliğin içinde bırakılmaz — mevcut hata yolu bunu zaten yapıyor."""
    arm = SlowArm(step_count=4)
    # Yaklaşma tamam, iniş sırasında durdur.
    gate = ScriptedGate(
        decisions=[Decision.CONTINUE, Decision.CONTINUE, Decision.CONTINUE, Decision.STOP]
    )
    cell = _cell(arm, cfgs, gate)
    result = touch(cell, "d1", _target_pose(), TOUCH_CFG)

    assert not result.success
    assert result.reason == results.REASON_OPERATOR_STOPPED

    # Son komut kolu YUKARI çeken bir harekettir. Karşılaştırma TABAN
    # çerçevesinde yapılır: kola giden pozların çerçevesi odur (skills/cell.py)
    # ve taban çalışma yüzeyine monte olduğu için dünya sayısıyla karşılaştırmak
    # 0.30 m'lik sessiz bir kayma üretirdi.
    hole_mouth_in_base_z = cell.world_to_base(_target_pose()).position_m[2]
    last_targets = [target for _, target in arm.commands if target is not None]
    assert last_targets[-1].position_m[2] > hole_mouth_in_base_z
    assert last_targets[-1].position_m[2] == pytest.approx(
        hole_mouth_in_base_z + TOUCH_CFG["approach_height_m"]
    )


def test_stop_during_dwell_leaves_no_tool_in_hole(cfgs) -> None:
    """Uç plakanın İÇİNDEYKEN durdurulursa kol yine de çekilir.

    Bu yol 2026-09-06'da gerçek sürücüyle denenirken bulundu: kod yoruma
    göre kolu güvenli yüksekliğe çekiyor olmalıydı ama ÇEKMİYORDU — alet
    delikte kalıyordu. Bırakılsaydı sonraki tur oradan başlar ve tek bir
    durdurma bütün çevrimi götürürdü (`dokun` docstring'indeki gerekçe).

    Diğer durdurma testleri bu yolu göremezdi: `contact_dwell_s` orada
    sıfır ve bekleme döngüsüne hiç girilmiyor.
    """
    arm = SlowArm(step_count=3)
    touch_cfg = dict(TOUCH_CFG, contact_dwell_s=0.5, descent_depth_m=0.004)
    # Yaklaşma 2, iniş 2 yoklama tüketir; beşincisi temas beklemesindedir.
    gate = ScriptedGate(decisions=[Decision.CONTINUE] * 4 + [Decision.STOP])
    cell = _cell(arm, cfgs, gate)

    result = touch(cell, "d1", _target_pose(), touch_cfg)

    assert not result.success
    assert result.reason == results.REASON_OPERATOR_STOPPED

    hole_mouth_in_base_z = cell.world_to_base(_target_pose()).position_m[2]
    descent_z = hole_mouth_in_base_z - touch_cfg["descent_depth_m"]
    last_targets = [target for _, target in arm.commands if target is not None]
    assert last_targets[-1].position_m[2] > descent_z, "the tool was left in the hole"
    assert last_targets[-1].position_m[2] == pytest.approx(
        hole_mouth_in_base_z + touch_cfg["approach_height_m"]
    )


# --- otomatik kapının cevabı --------------------------------------------


def test_auto_gate_gives_configured_answer() -> None:
    from skills import gate as gate_module

    automatic = gate_module.from_settings({"scenario": {"auto_answer": ANSWER_STOP}})
    assert automatic.ask(Question(reason="ik_unsolvable")).choice == ANSWER_STOP


def test_auto_gate_default_is_current_behaviour() -> None:
    """Tarifte yazmıyorsa `atla` — kapı eklenirken davranış sessizce değişmemeli."""
    from skills import gate as gate_module

    assert (
        gate_module.from_settings(None).ask(Question(reason="ik_unsolvable")).choice == ANSWER_SKIP
    )
    assert gate_module.from_settings({}).ask(Question(reason="ik_unsolvable")).choice == ANSWER_SKIP


def test_unknown_auto_answer_rejected() -> None:
    with pytest.raises(ValueError):
        AutoGate("unknown_answer")


# --- hata sınıfları (PROJE.md §4) ---------------------------------------


class DroppingArm(SlowArm):
    """Her dokunuşta düşen kol — sınıflandırma yollarını sınamak için.

    IK çözümsüzlüğü sürücünün ATTIĞI bir istisnadır; burada durumu HATA'ya
    çekmek yerine gerçek yolu taklit ediyoruz ki `git()` sebebi kendi
    çevirsin.
    """

    def __init__(self, drop_total: int = 999) -> None:
        super().__init__(step_count=1)
        self._drop_total = drop_total
        self.fall = 0

    def move_to_pose(self, target, speed_scale=None) -> None:
        if self.fall < self._drop_total:
            self.fall += 1
            self.commands.append(("move_pose", target))
            raise IKUnsolvable("test")
        super().move_to_pose(target, speed_scale)


def _classes(**record) -> ErrorClasses:
    return ErrorClasses.from_settings({"scenario": record})


def test_intervention_class_asks_operator(cfgs) -> None:
    gate = ScriptedGate(answers=[ANSWER_SKIP])
    cell = _cell(DroppingArm(), cfgs, gate)
    targets = [FakeTarget("d1", _target_pose())]

    tour_targets(
        cell, targets, TOUCH_CFG, ON_ERROR_SKIP,
        _classes(error_classes={"intervention": ["ik_unsolvable"]}),
    )

    assert len(gate.asked_items) == 1
    assert gate.asked_items[0].reason == results.REASON_IK_UNSOLVABLE
    assert gate.asked_items[0].model_name == "d1"


def test_recoverable_class_does_not_ask(cfgs) -> None:
    """Bugünkü davranış: atla, say, devam et — soru yok."""
    gate = ScriptedGate()
    targets = [FakeTarget("d1", _target_pose()), FakeTarget("d2", _target_pose(0.56))]

    result = tour_targets(
        _cell(DroppingArm(), cfgs, gate), targets, TOUCH_CFG, ON_ERROR_SKIP,
        _classes(error_classes={"recoverable": ["ik_unsolvable"]}),
    )

    assert gate.asked_items == []
    # İkisine de girişildi: atlandı ve devam edildi.
    assert len(result.touches) == 2


def test_fatal_class_stops_tour(cfgs) -> None:
    gate = ScriptedGate()
    targets = [FakeTarget("d1", _target_pose()), FakeTarget("d2", _target_pose(0.56))]

    result = tour_targets(
        _cell(DroppingArm(), cfgs, gate), targets, TOUCH_CFG, ON_ERROR_SKIP,
        _classes(error_classes={"fatal": ["ik_unsolvable"]}),
    )

    assert gate.asked_items == []
    assert len(result.touches) == 1


# --- ölümcül hata GERÇEKTEN kilitliyor mu (2026-09-21) -------------------
#
# `test_olumcul_sinif_dolasmayi_durdurur` (yukarıda) yalnız HEDEF döngüsünün
# kırıldığını sınıyordu ve bu, §4'ün "dur ve kilitlen"inin YARISIYDI. Kalan
# yarı kopuktu: tur `tur_sonunda_baslangica_don` ile KOLU HAREKET ETTİRİP
# `tamamlandi=True` dönüyor, panel de bir sonraki tura giriyordu.


def _fatal_round(monkeypatch, cfgs, reason=results.REASON_DRIVER_ERROR):
    """`bir_tur_kos`u ölümcül biten bir dolaşmayla koşturur.

    Tarama ve dolaşma sahtelenir: sınanan şey görüntü değil ÇEVRİMİN KARARI.
    Başlangıca dönüş de sahtelenir ki "hareket etti mi" sorulabilsin —
    ölümcül hatadan sonra kola komut gitmemesi asıl güvenlik şartıdır.
    """
    from skills import cycle as cycle_module

    returned = {"call": 0}

    def fake_scan(cell, step):
        return results.ScanResult(
            success=True, reason=results.REASON_OK,
            targets=(FakeTarget("d1", _target_pose()),),
        )

    def fake_tour(*args, **kwargs):
        return results.TourResult(
            success=False, reason=reason, touches=(), failed_count=1
        )

    def fake_return(cell):
        returned["call"] += 1
        return results.REASON_OK

    monkeypatch.setattr(cycle_module.scan_skill, "scan_part", fake_scan)
    monkeypatch.setattr(cycle_module, "tour_targets", fake_tour)
    monkeypatch.setattr(
        cycle_module.scan_skill, "return_to_start", fake_return
    )

    scenario_cfg = settings.load("scenarios/hole_tour.yaml")
    scenario_cfg["scenario"]["error_classes"] = {"fatal": [reason]}

    round_no = cycle_module.run_one_round(_cell(SlowArm(), cfgs), scenario_cfg)
    return round_no, returned


def test_fatal_error_cuts_round_and_marks_it(monkeypatch, cfgs) -> None:
    """Tur ölümcül bitmeli: tamamlandi=False ve olumcul=True."""
    round_no, _ = _fatal_round(monkeypatch, cfgs)

    assert round_no.fatal is True, "the fatal flag was not set"
    assert round_no.completed is False, "a round that ended fatally counted as completed"
    assert round_no.reason == results.REASON_DRIVER_ERROR


def test_no_command_to_arm_after_fatal_error(monkeypatch, cfgs) -> None:
    """ASIL GÜVENLİK ŞARTI: ölümcül hatadan sonra başlangıca DÖNÜLMEZ.

    Dönüş bir harekettir ve "haberleşme koptu" tam olarak "artık bu kola
    komut verme" demektir. Eski kodda bu dönüş koşuluyordu.
    """
    _, returned = _fatal_round(monkeypatch, cfgs)

    assert returned["call"] == 0, (
        f"returned to start after a fatal error ({returned['call']} times)"
    )


def test_non_fatal_error_round_finishes_normally(monkeypatch, cfgs) -> None:
    """Kilitlenme YALNIZ ölümcül sınıfa özel — kurtarılabilir hata turu kesmez.

    Bu test olmasaydı "her hatada kilitlen" de aynı sonucu verirdi ve çevrim
    ilk atlanan delikte duruverirdi.
    """
    from skills import cycle as cycle_module

    round_no, returned = _fatal_round(
        monkeypatch, cfgs, reason=results.REASON_IK_UNSOLVABLE
    )
    # Sebep 'olumcul' listesine kondu; onu kurtarılabilir yapmak için
    # sınıflandırmayı boşaltıp yeniden koşuyoruz.
    scenario_cfg = settings.load("scenarios/hole_tour.yaml")
    scenario_cfg["scenario"]["error_classes"] = {"recoverable": ["ik_unsolvable"]}
    round_no = cycle_module.run_one_round(_cell(SlowArm(), cfgs), scenario_cfg)

    assert round_no.fatal is False
    assert round_no.completed is True, "a recoverable error must not cut the round"


def test_session_can_go_from_ready_to_error() -> None:
    """HAZIR -> HATA yokluğu ÖZGÜN HATAYI MASKELİYORDU.

    Tur bittiğinde seans HAZIR'a geçiyor; sonrasında bir `SurucuHatasi`
    düşerse `app/panel.py` HATA'ya geçmek ister ve eski tabloda bu geçiş
    yoktu — operatör gerçek sebep yerine `GecersizGecis` görürdü.

    "Kilitlen" sözü HATA'dan ÇIKIŞIN kısıtlı olmasıyla tutulur, girişin
    kısıtlanmasıyla değil; bu yüzden çıkışı da burada sınıyoruz.
    """
    from app.session import InvalidTransition, Session, SessionState

    session = Session()
    session.transition(SessionState.CALIBRATION)
    session.transition(SessionState.READY)
    session.transition(SessionState.ERROR, "could not write the screen")
    assert session.state is SessionState.ERROR
    assert session.reason == "could not write the screen"

    with pytest.raises(InvalidTransition):
        session.transition(SessionState.READY)


def test_retry_answer_retries_with_a_limit(cfgs) -> None:
    """Sınırsız deneme, tek deliğin bütün çevrimi tutması demek olurdu."""
    arm = DroppingArm()
    gate = ScriptedGate(answers=[ANSWER_RETRY] * 10)

    tour_targets(
        _cell(arm, cfgs, gate), [FakeTarget("d1", _target_pose())],
        TOUCH_CFG, ON_ERROR_SKIP,
        _classes(error_classes={"intervention": ["ik_unsolvable"]}, max_retries=2),
    )

    # İlk deneme + iki yeniden deneme = üç dokunuş girişimi.
    assert len(gate.asked_items) == 3


def test_end_round_answer_skips_next_hole(cfgs) -> None:
    gate = ScriptedGate(answers=[ANSWER_END_ROUND])
    targets = [FakeTarget("d1", _target_pose()), FakeTarget("d2", _target_pose(0.56))]

    result = tour_targets(
        _cell(DroppingArm(), cfgs, gate), targets, TOUCH_CFG, ON_ERROR_SKIP,
        _classes(error_classes={"intervention": ["ik_unsolvable"]}),
    )

    assert len(result.touches) == 1


def test_without_classification_current_behaviour(cfgs) -> None:
    """`siniflar` yoksa her sebep kurtarılabilir — Faz 11 öncesiyle birebir."""
    gate = ScriptedGate()
    targets = [FakeTarget("d1", _target_pose()), FakeTarget("d2", _target_pose(0.56))]

    result = tour_targets(
        _cell(DroppingArm(), cfgs, gate), targets, TOUCH_CFG, ON_ERROR_SKIP
    )

    assert gate.asked_items == []
    assert len(result.touches) == 2


def test_undefined_reason_counts_as_recoverable() -> None:
    classes = _classes(error_classes={"intervention": ["ik_unsolvable"]})
    assert classes.category("a_reason_added_today") == CLASS_RECOVERABLE


def test_recipe_classification_matches_real_reasons() -> None:
    """Tarifte yazan her sebep kodda GERÇEKTEN var mı.

    Yazım hatası sessizce kurtarılabilir sınıfına düşerdi: `ik_cozumsuzz`
    yazan bir tarif, operatöre hiç sorulmayan bir hücre üretir ve bunu
    hiçbir şey bildirmez.
    """
    scenario_cfg = settings.load("scenarios/hole_tour.yaml")
    classes = ErrorClasses.from_settings(scenario_cfg)
    known = {
        value for name, value in vars(results).items()
        if name.startswith("REASON_") and isinstance(value, str)
    }
    known |= {
        value for name, value in vars(targets_module).items()
        if name.startswith("REASON_") and isinstance(value, str)
    }
    undefined = sorted(set(classes.match) - known)
    assert undefined == [], f"the recipe has reason(s) not in the code: {undefined}"


# --- seans durum makinesi (PROJE.md §4) ---------------------------------


def test_session_starts_closed() -> None:
    assert Session().state is SessionState.OFF


def test_session_normal_flow() -> None:
    session = Session()
    for target in (
        SessionState.CALIBRATION, SessionState.READY, SessionState.RUNNING,
        SessionState.STOPPED, SessionState.RUNNING, SessionState.READY,
    ):
        session.transition(target)
    assert session.state is SessionState.READY


def test_forbidden_transition_rejected() -> None:
    """Sessizce yok sayılsaydı panel gerçekte olmayan bir durumu gösterirdi."""
    session = Session()
    with pytest.raises(InvalidTransition):
        session.transition(SessionState.RUNNING)
    assert session.state is SessionState.OFF


def test_error_exits_only_to_closed() -> None:
    """§4 ölümcül hata için 'dur ve kilitlen' diyor."""
    session = Session()
    session.transition(SessionState.CALIBRATION)
    session.transition(SessionState.ERROR, "driver_error")
    assert not session.can_transition(SessionState.READY)
    assert not session.can_transition(SessionState.RUNNING)
    assert session.can_transition(SessionState.OFF)


def test_emergency_stop_is_no_transition_target() -> None:
    """Acil stop DONANIMSALDIR (§5, §13); yazılım oraya geçiremez.

    Operatörün durdurma tuşu DURDURULDU'ya götürür. Bu ayrım kaybolursa
    panel, olmayan bir donanım korumasını varmış gibi gösterir.
    """
    session = Session()
    for state in SessionState:
        if state is SessionState.EMERGENCY_STOP:
            continue
        new = Session()
        new._state = state  # noqa: SLF001 — geçiş tablosunun kendisi sınanıyor
        assert not new.can_transition(SessionState.EMERGENCY_STOP), state
    assert session.state is SessionState.OFF


def test_session_line_carries_reason() -> None:
    session = Session()
    session.transition(SessionState.CALIBRATION)
    session.transition(SessionState.ERROR, "no_reference")
    assert "no_reference" in session.row()


# --- kalibrasyon kontrolü (PROJE.md §9) ---------------------------------


def test_no_reference_never_says_passed(monkeypatch) -> None:
    """Kalibre edilmemiş bir hücreyi kalibre saymak, hiç ölçmemekten kötüdür."""
    monkeypatch.setattr(calibration, "read_check_reference", lambda: None)
    cell_cfg = settings.load("cell.yaml")

    result = calibration_check.check(None, None, cell_cfg)

    assert result.state == calibration_check.STATUS_NO_REFERENCE
    assert not result.passed


def test_no_hand_eye_file_never_says_passed(monkeypatch) -> None:
    """Zincirin ortası eksikken tasarım değerine düşülmez."""
    monkeypatch.setattr(calibration, "read_hand_eye", lambda: None)
    cell_cfg = settings.load("cell.yaml")
    reference = {"hand_eye_residual_m": 0.001, "poses": []}

    result = calibration_check.check(None, None, cell_cfg, reference)

    assert not result.passed


def _run_check(monkeypatch, errors_m, threshold_factor=3.0, residual_m=0.001):
    """Ölçüm zincirini sahteleyip kontrolü koşar — simülatör açılmadan.

    Sahtelenen tek şey `_Baglam.olc`: kola gitme, kamera ve solvePnP. Geri
    kalan (eşik hesabı, asgari poz, bütçe) gerçek koddur.
    """
    cell_cfg = settings.load("cell.yaml")
    cell_cfg["calibration"]["check"]["threshold_factor"] = threshold_factor

    reference_pose = Pose(position_m=(0.2, 0.0, 0.3), orientation_quat=(0.0, 0.0, 0.0, 1.0))
    reference = {
        "hand_eye_residual_m": residual_m,
        "poses": [
            {"camera_pose_in_world": reference_pose, "marker_pose_in_world": reference_pose}
            for _ in errors_m
        ],
    }

    ordered = iter(errors_m)
    monkeypatch.setattr(calibration, "read_hand_eye", lambda: reference_pose)
    def _fake_build(cls, *a, **k):
        context = cls.__new__(cls)
        # Gerçek `kur` bunu kalibrasyon hedefiyle doldurur; testte sahne yok.
        # getattr ile yumuşatılmadı: alan eksikse AttributeError gelmeli,
        # yoksa gerçek bir kurulum hatası sessizce geçerdi.
        context._target = None
        return context

    monkeypatch.setattr(
        calibration_check._CheckContext, "setup", classmethod(_fake_build)
    )
    monkeypatch.setattr(
        calibration_check._CheckContext, "measure",
        lambda self, pose: (
            None if (deviation := next(ordered)) is None
            else Pose(
                position_m=(reference_pose.position_m[0] + deviation, 0.0, 0.3),
                orientation_quat=(0.0, 0.0, 0.0, 1.0),
            )
        ),
    )

    class FixedArm:
        def get_state(self):
            from driver.base import RobotState

            return RobotState((), (), reference_pose, reference_pose, StatusCode.READY, 0.0)

    return calibration_check.check(FixedArm(), None, cell_cfg, reference)


def test_shift_below_threshold_passes(monkeypatch) -> None:
    # Eşik = 1000 * 0.001 * 3.0 = 3.0 mm
    result = _run_check(monkeypatch, [0.001, 0.0012, 0.0009, 0.001])
    assert result.passed
    assert result.worst_mm == pytest.approx(1.2, abs=1e-3)
    assert result.threshold_mm == pytest.approx(3.0)


def test_shift_above_threshold_fails_check(monkeypatch) -> None:
    result = _run_check(monkeypatch, [0.001, 0.005, 0.001, 0.001])
    assert result.state == calibration_check.STATUS_ERROR_GREW
    assert not result.passed


def test_threshold_derived_from_reference_residual(monkeypatch) -> None:
    """Eşik uydurulmuş bir sayı değil, kalibrasyonun kendi gürültüsünün katı."""
    result = _run_check(monkeypatch, [0.001] * 4, threshold_factor=2.0, residual_m=0.0007)
    assert result.threshold_mm == pytest.approx(1.4, abs=1e-3)


def test_marker_not_seen_enough_says_could_not_measure(monkeypatch) -> None:
    """Hepsinin görülememesi 'sapma yok' değil 'ölçüm yok' demektir."""
    result = _run_check(monkeypatch, [None, None, None, 0.001])
    assert result.state == calibration_check.STATUS_MARKER_NOT_SEEN
    assert not result.passed
    assert result.measured_pose == 1


def test_check_poses_chosen_evenly() -> None:
    """Baştan N tane alınsaydı hepsi aynı azimut bölgesinden gelirdi."""
    cell_cfg = settings.load("cell.yaml")
    poses = calibration_check.check_poses(cell_cfg)
    requested = int(settings.get(cell_cfg, "calibration.check.pose_count"))
    assert len(poses) == requested

    calib_cfg = settings.get(cell_cfg, "calibration.intrinsics")
    board = Pose.from_rpy(
        settings.get(calib_cfg, "pose_in_world.position_m"),
        settings.get(calib_cfg, "pose_in_world.rpy_rad"),
    )
    all_items = calibrate_intrinsics.camera_poses(calib_cfg, board, cell_cfg)
    # Seçilenler listenin BAŞINA yığılmamış olmalı.
    assert poses[-1] in all_items[len(all_items) // 2:]


# --- cv2 kapısının tuş çevirisi ve kısması ------------------------------


def _cv_gate(monkeypatch, keys_map, interval_s=0.0):
    """Pencere açmadan CviKapisi kurar; cv2.waitKey sahtelenir."""
    from app import panel as panel_module

    return panel_module.CvGate(keys_map, interval_s, lambda *a, **k: None)


def test_keys_read_from_config() -> None:
    """Kodda tuş sabiti olmamalı — tuşlar config/cell.yaml'da."""
    source = (_REPO_ROOT / "app" / "panel.py").read_text(encoding="utf-8")
    cell_cfg = settings.load("cell.yaml")
    record = settings.get(cell_cfg, "operator.keys")

    for name in ("start", "pause", "stop", "resume", "quit"):
        assert name in record, name
    # Tuş harfleri kaynakta geçmemeli.
    for letter in ("ord(\'d\')", "ord(\'c\')", "ord(\'q\')"):
        assert letter not in source, letter


def test_stop_key_gives_stop_decision(monkeypatch) -> None:
    gate = _cv_gate(monkeypatch, {
        "quit": set(), "stop": {ord("d")}, "pause": set(), "resume": set(),
    })
    assert gate._key_to_decision(ord("d"), arm_stopped=False) is Decision.STOP
    assert not gate.exit_requested


def test_pause_key_gives_pause_decision(monkeypatch) -> None:
    gate = _cv_gate(monkeypatch, {
        "quit": set(), "stop": set(), "pause": {32}, "resume": set(),
    })
    assert gate._key_to_decision(32, arm_stopped=False) is Decision.PAUSE


def test_exit_key_stops_and_flags(monkeypatch) -> None:
    """Çıkış, durdurmanın üstüne bir de seansı bitirmeli."""
    gate = _cv_gate(monkeypatch, {
        "quit": {ord("q")}, "stop": set(), "pause": set(), "resume": set(),
    })
    assert gate._key_to_decision(ord("q"), arm_stopped=False) is Decision.STOP
    assert gate.exit_requested


def test_no_key_no_decision(monkeypatch) -> None:
    """Çeviri "karar yok" diyebilmeli — DEVAM değil.

    Bu test 2026-09-21'e kadar `test_bilinmeyen_tus_devam_der` adıyla tam
    TERSİNİ sabitliyordu: "255 DEVAM olmalı". Gerekçesi (`yoksa kol hiç
    yürümez`) kol HAREKET EDERKEN doğruydu; hata, o varsayılanın kol
    DURMUŞKEN de geçerli olmasıydı — duraklatma böyle çalışmaz hâle geldi.
    Sözleşme artık doğru katmanda: çeviri `None` der, bağlam karar verir.
    """
    gate = _cv_gate(monkeypatch, {
        "quit": {ord("q")}, "stop": {ord("d")}, "pause": {32}, "resume": {ord("c")},
    })
    assert gate._key_to_decision(255, arm_stopped=False) is None
    assert gate._key_to_decision(255, arm_stopped=True) is None


# --- devam_bekle GERÇEKTEN blokluyor mu (2026-09-21) ---------------------
#
# Bu testler `cv2.waitKey`in GERÇEK davranışını taklit eder: tuş basılmamışsa
# **-1** döner. Kod onu `& 0xFF` ile 255 yapar. Bugüne kadar bu açık gizli
# kalmıştı çünkü panel testleri hep `ScriptliKapi` (sahte kapı) kullanıyordu
# ve gerçek `CviKapisi.devam_bekle` hiç koşturulmamıştı — sahte kapı da
# "tuşa basılmadı" durumunu hiç üretmiyordu.


def _waitkey_sequence(monkeypatch, return_values):
    """cv2.waitKey'i verilen diziyi döndürecek şekilde sahteler.

    Dizi bittiğinde -1 dönmeye devam eder (gerçek cv2: tuş yok). Çağrı
    sayısı da tutulur; "blokladı mı" sorusu ancak onunla cevaplanır.
    """
    from app import panel as panel_module

    state = {"order": 0, "call": 0}

    def fake_waitkey(delay_ms):
        state["call"] += 1
        i = state["order"]
        state["order"] += 1
        return return_values[i] if i < len(return_values) else -1

    monkeypatch.setattr(panel_module.cv2, "waitKey", fake_waitkey)
    return state


def test_wait_to_resume_blocks_until_key(monkeypatch) -> None:
    """ASIL REGRESYON TESTİ: tuş yokken çıkmamalı.

    2026-09-21 öncesi bu döngü İLK turda çıkıyordu (255 -> DEVAM) ve
    operatörün duraklatması ~30 ms sonra kendiliğinden devama dönüyordu.
    Burada waitKey önce beş kez -1 (tuş yok) döner; fonksiyon o beşinde de
    beklemeli ve ancak devam tuşu gelince DEVAM demelidir.
    """
    keys_map = {
        "quit": {ord("q")}, "stop": {ord("d")},
        "pause": {32}, "resume": {ord("c")},
    }
    gate = _cv_gate(monkeypatch, keys_map)
    state = _waitkey_sequence(monkeypatch, [-1, -1, -1, -1, -1, ord("c")])

    assert gate.wait_to_resume() is Decision.CONTINUE
    assert state["call"] == 6, (
        f"did not wait with no key: waitKey called {state['call']} times"
    )


def test_wait_to_resume_ignores_undefined_key(monkeypatch) -> None:
    """Panik anında rastgele bir tuşa basmak "devam" DEMEK DEĞİLDİR.

    Eski çeviri tanımadığı her tuş için DEVAM diyordu; operatör kola bakarken
    klavyeye çarpsa kol yürürdü. Burada üç tanımsız tuştan sonra DURDUR gelir.
    """
    keys_map = {
        "quit": {ord("q")}, "stop": {ord("d")},
        "pause": {32}, "resume": {ord("c")},
    }
    gate = _cv_gate(monkeypatch, keys_map)
    state = _waitkey_sequence(
        monkeypatch, [ord("x"), ord("z"), ord("1"), ord("d")]
    )

    assert gate.wait_to_resume() is Decision.STOP
    assert state["call"] == 4


def test_wait_to_resume_does_not_treat_pause_as_resume(monkeypatch) -> None:
    """Zaten duraklamış kolu yeniden duraklatmak beklemeye devam etmektir.

    Duraklat ile devam AYRI tuşlara bağlıysa (boşluk aç/kapa değilse)
    duraklat tuşuna basmak çıkış sebebi olamaz.
    """
    keys_map = {
        "quit": {ord("q")}, "stop": {ord("d")},
        "pause": {ord("p")}, "resume": {ord("c")},
    }
    gate = _cv_gate(monkeypatch, keys_map)
    state = _waitkey_sequence(monkeypatch, [ord("p"), ord("p"), ord("c")])

    assert gate.wait_to_resume() is Decision.CONTINUE
    assert state["call"] == 3


def test_space_pauses_when_moving_resumes_when_stopped(monkeypatch) -> None:
    """Aç/kapa niyeti GERÇEK ayarla sınanır.

    config/cell.yaml boşluğu hem `duraklat` hem `devam` listesine koyuyor.
    Eski kodda sıra yüzünden boşluk DAİMA duraklattı; `devam` listesindeki
    boşluk hiç görülmedi ve operatör duraklattığı kolu boşlukla devam
    ettiremezdi. Tuşlar burada elle yazılmaz, ayardan okunur.
    """
    from app import panel as panel_module

    record = settings.get(settings.load("cell.yaml"), "operator.keys")
    keys_map = {
        name: panel_module._key_codes(record[name])
        for name in ("start", "pause", "stop", "resume", "quit")
    }
    clearance = panel_module._SPECIAL_KEYS["space"]
    assert clearance in keys_map["pause"] and clearance in keys_map["resume"], (
        "the settings do not describe the key as an on/off toggle; this test checks that intent"
    )

    gate = _cv_gate(monkeypatch, keys_map)
    assert gate._key_to_decision(clearance, arm_stopped=False) is Decision.PAUSE
    assert gate._key_to_decision(clearance, arm_stopped=True) is Decision.CONTINUE


def test_stop_and_exit_valid_in_both_contexts(monkeypatch) -> None:
    """Operatör "dur" dediğinde hiçbir eşleşme onu geçersiz kılmamalı."""
    keys_map = {
        "quit": {ord("q")}, "stop": {ord("d")},
        "pause": {32}, "resume": {ord("c")},
    }
    for halted in (False, True):
        gate = _cv_gate(monkeypatch, keys_map)
        assert gate._key_to_decision(ord("d"), arm_stopped=halted) is Decision.STOP
        assert gate._key_to_decision(ord("q"), arm_stopped=halted) is Decision.STOP
        assert gate.exit_requested


def test_poll_without_key_says_continue(monkeypatch) -> None:
    """yokla()'nın sözleşmesi DEĞİŞMEDİ: kol yürürken sessizlik devamdır.

    Düzeltmenin bu tarafı bozmaması şart — bozulsaydı kol hiç yürümezdi.
    waitKey burada gerçek cv2 gibi -1 döner.
    """
    keys_map = {
        "quit": {ord("q")}, "stop": {ord("d")},
        "pause": {32}, "resume": {ord("c")},
    }
    gate = _cv_gate(monkeypatch, keys_map)
    _waitkey_sequence(monkeypatch, [-1])

    assert gate.poll() is Decision.CONTINUE


def test_polling_is_throttled(monkeypatch) -> None:
    """Aralık dolmadan cv2.waitKey ÇAĞRILMAMALI.

    Kısılmasaydı çevrim süresini domine ederdi: waitKey(1) çağrı başına
    ~1 ms ve kapı tur başına 1370 kez yoklanıyor (ölçüldü).
    """
    from app import panel as panel_module

    counter = {"n": 0}

    def _fake_waitkey(_):
        counter["n"] += 1
        return 255

    # Saat de sahtelenir: gerçek monotonic()'e bağlı bir test, makinenin
    # ne zamandır açık olduğuna bağlı olurdu (ilk yoklamada
    # `simdi - 0.0 < aralik` çıkabilir) ve bazen geçip bazen düşerdi.
    clock = {"t": 1000.0}
    monkeypatch.setattr(panel_module.cv2, "waitKey", _fake_waitkey)
    monkeypatch.setattr(panel_module.time, "monotonic", lambda: clock["t"])
    gate = _cv_gate(monkeypatch, {
        "quit": set(), "stop": set(), "pause": set(), "resume": set(),
    }, interval_s=0.05)

    for _ in range(50):
        assert gate.poll() is Decision.CONTINUE
    assert counter["n"] == 1, "waitKey was called before the interval elapsed"

    clock["t"] += 0.06
    gate.poll()
    assert counter["n"] == 2, "not polled after the interval elapsed"


def test_polling_also_refreshes_screen(monkeypatch) -> None:
    """`yokla()` waitKey'den ÖNCE ekranı tazelemeli.

    Süs değil şart: `cv2.waitKey` ancak açık bir pencere varken tuş yakalar.
    Tazeleme olmasaydı pencere ilk tur bitene kadar hiç açılmaz ve o tur
    boyunca kol durdurulamazdı — Faz 11'in güvenlik şartının tam tersi.

    Tazelenen şey yalnız durum panelidir: panel çizimi 0.66 ms, kamera
    karesi almak 565 ms (ölçüldü).
    """
    from app import panel as panel_module

    calls = []
    clock = {"t": 1000.0}
    monkeypatch.setattr(panel_module.cv2, "waitKey", lambda _: calls.append("waitKey") or 255)
    monkeypatch.setattr(panel_module.time, "monotonic", lambda: clock["t"])

    gate = panel_module.CvGate(
        {"quit": set(), "stop": set(), "pause": set(), "resume": set()},
        0.05,
        lambda *a, **k: calls.append("draw"),
    )

    gate.poll()
    assert calls == ["draw", "waitKey"], calls

    # Kısma dolmadan ne çizim ne waitKey.
    gate.poll()
    assert calls == ["draw", "waitKey"], calls


def test_panel_opens_window_before_cycle() -> None:
    """Pencere açma çağrısı `kos()` içinde, tur döngüsünden ÖNCE olmalı."""
    source = (_REPO_ROOT / "app" / "panel.py").read_text(encoding="utf-8")
    open_page = source.index("self._open_window()")
    rounds = source.index("self._run_rounds()")
    assert open_page < rounds, "the window opens after the first round"


# --- öğretme tuşu (Faz 17 adım 4) ----------------------------------------
#
# Pencere yine açılmıyor: `cv2.waitKey` senaryolanıyor ve sınanan şey
# tuşun HANGİ DURUMDA ne yaptığı.


def _key_table() -> dict:
    record = settings.get(settings.load("cell.yaml"), "operator.keys")
    from app.panel import _key_codes

    return {name: _key_codes(record[name]) for name in record}


def _build_gate(monkeypatch, key_sequence, teach_part):
    from app import panel as panel_module

    order = iter(key_sequence)
    monkeypatch.setattr(panel_module.cv2, "waitKey", lambda _duration: next(order))
    monkeypatch.setattr(panel_module.cv2, "destroyAllWindows", lambda: None)
    return panel_module.CvGate(
        _key_table(), 0.0, lambda *args, **kwargs: None, teach_part=teach_part
    )


def test_teach_key_opens_window_when_stopped(monkeypatch) -> None:
    """DURDURULDU'da 't' öğretmeyi açar, sonra bekleme devam eder.

    Tuşun devam ya da durdur sayılmaması kritik: sayılsaydı operatör
    pencereyi kapattığında kol kendiliğinden harekete geçerdi.
    """
    opened = []
    # Dizideki -1: pencere kapatıldıktan sonraki `cv2.waitKey(1)` tazelemesi.
    # Gerçekte tuş dönmez; burada da tüketilmesi gerekiyor ki sayım kaymasın.
    gate = _build_gate(
        monkeypatch, [ord("t"), -1, ord("c")], lambda: opened.append(True)
    )
    assert gate.wait_to_resume() is Decision.CONTINUE
    assert opened == [True], "the teaching window did not open"


def test_teach_key_ignored_mid_cycle(monkeypatch) -> None:
    """Yoklama yolunda 't' HİÇBİR ŞEY yapmaz.

    `yokla()` kol HAREKET EDERKEN çağrılıyor. Orada pencere açılsaydı
    operatör kolu göremeden ekrana bakar, kol da kendi başına hareketine
    devam ederdi — Faz 11'in güvenlik şartının tam tersi.
    """
    opened = []
    gate = _build_gate(monkeypatch, [ord("t")], lambda: opened.append(True))
    assert gate.poll() is Decision.CONTINUE
    assert opened == [], "the teaching window opened in the middle of a cycle"


def test_teach_key_dead_without_gate(monkeypatch) -> None:
    """Geri çağrı verilmezse (başsız koşu) 't' sıradan bir tuştur."""
    gate = _build_gate(monkeypatch, [ord("t"), ord("c")], None)
    assert gate.wait_to_resume() is Decision.CONTINUE


def test_operator_keys_do_not_conflict() -> None:
    """Aynı tuş kodu iki eyleme atanmamalı.

    Çakışsaydı davranış `_tusu_karara_cevir`'deki kontrol SIRASINA bağlı
    olurdu — ayar dosyasına bakan biri bunu göremez. 'devam' ile 'duraklat'
    boşluğu paylaşıyor ve bu KASITLI (boşluk bir aç/kapa), o yüzden çift
    olarak bakılıyor.
    """
    table = _key_table()
    expected_overlap = {frozenset({"resume", "pause"})}
    names = sorted(table)
    for order, name in enumerate(names):
        for other in names[order + 1 :]:
            shared = table[name] & table[other]
            if shared and frozenset({name, other}) not in expected_overlap:
                raise AssertionError(
                    f"{name} and {other} share a key code: {shared}"
                )


# --- kurtarılabilir sınıfın "tekrar dene"si (§4, 2026-09-09) -------------
#
# Belge 2026-08-17'den beri "tekrar dene, atla" diyordu; kodda yalnız "atla"
# vardı. Fark SİMÜLASYONDA GÖRÜNMEZ — sim belirlenimcidir, ikinci deneme
# birincisinin kopyasıdır ve hiçbir zaman kurtarmaz. Doğruluğu bu yüzden
# ölçümle değil testle sabitlenir: kol ilk inişte düşer, ikincisinde tutar.


def test_recoverable_class_retries_and_succeeds(cfgs) -> None:
    """Geçici hata ikinci denemede tutuyor — özelliğin varlık sebebi.

    Gerçek kolda kurtarılabilir hataların çoğu geçicidir: duruş salınımı,
    sönmemiş titreşim, biraz kaymış parça. Tekrar denemeden atlamak, o
    deliği boşuna kaybetmektir.
    """
    gate = ScriptedGate()
    arm = DroppingArm(drop_total=1)
    result = tour_targets(
        _cell(arm, cfgs, gate), [FakeTarget("d1", _target_pose())],
        TOUCH_CFG, ON_ERROR_SKIP,
        _classes(
            error_classes={"recoverable": ["ik_unsolvable"]},
            max_auto_attempts=1,
        ),
    )

    assert arm.fall == 1, "should have failed once"
    assert result.touches[-1].success, "the second attempt should have succeeded"
    assert result.failed_count == 0
    assert gate.asked_items == [], "the operator is not asked for the recoverable class"


def test_auto_retry_count_limited_by_recipe(cfgs) -> None:
    """Hak bitince atlanır. Sınırsız olsaydı bir delik bütün çevrimi tutardı."""
    arm = DroppingArm()  # her zaman düşer
    result = tour_targets(
        _cell(arm, cfgs, ScriptedGate()), [FakeTarget("d1", _target_pose())],
        TOUCH_CFG, ON_ERROR_SKIP,
        _classes(
            error_classes={"recoverable": ["ik_unsolvable"]},
            max_auto_attempts=1,
        ),
    )

    assert arm.fall == 2, f"expected 1 attempt + 1 retry, got {arm.fall}"
    assert result.failed_count == 1


def test_zero_auto_retry_is_current_behaviour(cfgs) -> None:
    """Sayı 0 iken davranış 2026-09-09 öncesiyle BİREBİR aynı: tek deneme.

    §3'ün eski ölçümleriyle karşılaştırılabilir kalmak buna bağlı; tarifsiz
    çağrılar (testler, doğrudan yetenek kullanımı) bu yoldan gider.
    """
    arm = DroppingArm()
    tour_targets(
        _cell(arm, cfgs, ScriptedGate()), [FakeTarget("d1", _target_pose())],
        TOUCH_CFG, ON_ERROR_SKIP,
        _classes(error_classes={"recoverable": ["ik_unsolvable"]}),
    )
    assert arm.fall == 1
    assert ErrorClasses({}).max_auto_attempts == 0


def test_two_retry_counters_use_separate_budgets(cfgs) -> None:
    """Otomatik deneme, operatörün "yeniden dene" hakkını HARCAMAZ.

    Paylaşsalardı makine, hücreye bakıp karar veren insanın hakkını
    tüketmiş olurdu. Müdahale sınıfında otomatik deneme hiç devreye girmez.
    """
    gate = ScriptedGate(answers=[ANSWER_RETRY, ANSWER_SKIP])
    arm = DroppingArm()
    tour_targets(
        _cell(arm, cfgs, gate), [FakeTarget("d1", _target_pose())],
        TOUCH_CFG, ON_ERROR_SKIP,
        _classes(
            error_classes={"intervention": ["ik_unsolvable"]},
            max_retries=2,
            max_auto_attempts=1,
        ),
    )
    # Operatör bir kez "yeniden dene" dedi: 2 deneme. Otomatik deneme
    # müdahale sınıfında hiç kullanılmadı, yoksa 3 olurdu.
    assert arm.fall == 2
    assert len(gate.asked_items) == 2


def test_recipe_asks_for_retry_on_recoverable_class() -> None:
    """Gönderilen senaryo §4'ün "tekrar dene"sini fiilen açmış olmalı.

    Ayarda 0 kalsaydı kod yazılmış ama davranış eski hâlinde kalmış olurdu.
    """
    recipe = settings.load("scenarios/hole_tour.yaml")
    classes = ErrorClasses.from_settings(recipe)
    assert classes.max_auto_attempts >= 1
    assert classes.max_auto_attempts == int(
        settings.get(recipe, "scenario.max_auto_attempts")
    )


# --- BayrakKapisi (Faz 18 PR 5) ------------------------------------------
#
# Öğretme ölçümü ayrı süreçte koşuyor ve orada tuş okuyacak pencere yok.
# Bu kapı ana süreçteki bir olayı yetenek katmanının sözleşmesine çeviriyor.


def test_flag_gate_without_flag_says_continue() -> None:
    assert FlagGate(lambda: False).poll() is Decision.CONTINUE


def test_flag_gate_says_stop_when_flag_set() -> None:
    assert FlagGate(lambda: True).poll() is Decision.STOP


def test_flag_gate_reads_flag_on_every_poll() -> None:
    """Durum kopyalanmıyor: bayrak ölçümün ortasında kalkabilmeli.

    Kapı `__init__`'te bir kez okusaydı operatörün düğmesi hiç işlemezdi —
    kapı ölçüm başlarken kuruluyor ve bayrak sonradan kalkıyor.
    """
    stopped = {"yes": False}
    gate = FlagGate(lambda: stopped["yes"])

    assert gate.poll() is Decision.CONTINUE
    stopped["yes"] = True
    assert gate.poll() is Decision.STOP


def test_flag_gate_wait_says_stop_without_blocking() -> None:
    """Çocuk süreçte operatörden cevap alacak kanal yok; beklemek donmaktır.

    DEVAM dönseydi daha kötüsü olurdu: kol durdurulduktan sonra hareket
    YENİDEN komutlanır, yani operatörün bastığı düğme kolu yeniden
    başlatırdı (skills/motion.py).
    """
    assert FlagGate(lambda: True).wait_to_resume() is Decision.STOP
    assert FlagGate(lambda: False).wait_to_resume() is Decision.STOP


def test_flag_gate_stops_on_intervention_question() -> None:
    """Operatörsüz bir kanalda "yeniden dene" demek, kimsenin bakmadığı
    bir döngü kurmaktır."""
    assert FlagGate(lambda: True).ask(Question(reason="ik_unsolvable")).choice == ANSWER_STOP


def test_flag_gate_implements_operator_gate_contract() -> None:
    assert isinstance(FlagGate(lambda: False), OperatorGate)


# --- KanalKapisi: süreç sınırını İKİ YÖNLÜ geçen kapı (Faz 19) -----------
#
# `BayrakKapisi` tek yönlü ve docstring'i sınırı adıyla söylüyor: "çocuk
# süreçte operatörden cevap alacak kanal yok", bu yüzden `devam_bekle()` ve
# `sor()` koşulsuz DURDUR dönüyor. Qt paneli çevrimi ayrı sürece taşıyor
# (PyBullet GIL'i bırakmıyor) ve o kanalı kurmak portun kalbi.
#
# BU TESTLER SÜREÇ AÇMAZ: kanal ördek tipli, yerine düz bir sahte geçiyor.


class _FakeChannel:
    """`OperatorKanali` yerine geçen en küçük nesne — kuyruk yok, liste var."""

    def __init__(self, answers=()) -> None:
        self.sent_items: list[tuple] = []
        self.finished_items: list[tuple[int, str]] = []
        self._answers = list(answers)
        self.poll_count = 0

    def send_waiting(self, token, options) -> None:
        self.sent_items.append(("waiting", token, options))

    def send_question(self, token, reason, model_name, options) -> None:
        self.sent_items.append(("question", token, reason, model_name, options))

    def receive_answer(self, timeout_s):
        self.poll_count += 1
        return self._answers.pop(0) if self._answers else None

    def waiting_done(self, token, decision) -> None:
        self.finished_items.append((token, decision))


def _channel_gate(channel, stopped=False, paused=None):
    return ChannelGate(
        channel,
        is_stopped=lambda: stopped() if callable(stopped) else stopped,
        poll_interval_s=0.001,
        is_paused=paused,
    )


def test_channel_gate_poll_does_not_touch_queue() -> None:
    """`yokla()` tur başına ~1370 kez çağrılıyor; kanalı hiç yoklamamalı."""
    channel = _FakeChannel()
    gate = _channel_gate(channel)
    for _ in range(100):
        assert gate.poll() is Decision.CONTINUE
    assert channel.poll_count == 0
    assert channel.sent_items == []


def test_channel_gate_pause_flag() -> None:
    """Duraklatma ayrı bayrak: DURDUR değil DURAKLA üretir."""
    channel = _FakeChannel()
    assert _channel_gate(channel, paused=lambda: True).poll() is Decision.PAUSE
    assert _channel_gate(channel, paused=lambda: False).poll() is Decision.CONTINUE


def test_channel_gate_receives_resume_answer() -> None:
    """`BayrakKapisi`nin yapamadığı şey: operatör gerçekten "devam" diyebiliyor."""
    channel = _FakeChannel(answers=[(1, "resume")])
    assert _channel_gate(channel).wait_to_resume() is Decision.CONTINUE
    assert channel.sent_items[0][0] == "waiting"
    assert channel.finished_items == [(1, "resume")]


def test_channel_gate_receives_stop_answer() -> None:
    channel = _FakeChannel(answers=[(1, "stop")])
    assert _channel_gate(channel).wait_to_resume() is Decision.STOP


def test_timeout_is_a_heartbeat_not_a_failure() -> None:
    """Cevapsız turlar beklemeyi bitirmez — operatör kola bakıyor olabilir.

    Toplam son tarih YOK: "N saniyede karar ver yoksa kol devam etsin"
    demek, kimsenin ölçmediği bir sayıyla iki yönde de güvensiz bir karar
    vermek olurdu.
    """
    channel = _FakeChannel(answers=[None, None, None, (1, "resume")])
    assert _channel_gate(channel).wait_to_resume() is Decision.CONTINUE
    assert channel.poll_count == 4


def test_stop_flag_interrupts_wait() -> None:
    """Pencere kapanırsa cevap hiç gelmez; bayrak beklemeyi kesmeli.

    Çıplak bloklayan bir okuma burada sonsuza kadar asılırdı.
    """
    channel = _FakeChannel()  # hiç cevap yok
    state = {"stopped": False}

    def _stopped():
        # İlk yoklamadan sonra pencere kapanıyor.
        if channel.poll_count >= 2:
            state["stopped"] = True
        return state["stopped"]

    gate = ChannelGate(
        channel, is_stopped=_stopped, poll_interval_s=0.001
    )
    assert gate.wait_to_resume() is Decision.STOP
    assert channel.finished_items == [(1, "stop")], "the wait would stay on screen"


def test_already_stopped_never_asks() -> None:
    """Kararını vermiş operatöre bir an için soru göstermek kafa karıştırır."""
    channel = _FakeChannel()
    assert _channel_gate(channel, stopped=True).wait_to_resume() is Decision.STOP
    assert channel.sent_items == []


def test_stale_answer_dropped_and_logged(caplog) -> None:
    """Jeton eşleşmezse cevap yenmez.

    Jetonsuz, 1. soru için tıklanan ama geç ulaşan bir cevabı 2. soru
    yerdi. Yarış SESSİZCE yutulmuyor, loglanıyor.
    """
    channel = _FakeChannel(answers=[(99, "resume"), (1, "stop")])
    with caplog.at_level("WARNING"):
        decision = _channel_gate(channel).wait_to_resume()
    assert decision is Decision.STOP
    assert "stale_operator_answer" in caplog.text


def test_invalid_choice_not_guessed(caplog) -> None:
    """Seçeneklerde olmayan cevap atılır; döngü doğru cevabı bekler.

    "Herhâlde durdur demek istedi" demek, operatörün vermediği bir kararı
    ona atfetmek olurdu.
    """
    channel = _FakeChannel(answers=[(1, "blue"), (1, "resume")])
    with caplog.at_level("WARNING"):
        decision = _channel_gate(channel).wait_to_resume()
    assert decision is Decision.CONTINUE
    assert "invalid_operator_answer" in caplog.text


def test_ask_offers_intervention_options() -> None:
    """`sor()` artık gerçekten soruyor — `BayrakKapisi` koşulsuz durduruyordu."""
    channel = _FakeChannel(answers=[(1, ANSWER_RETRY)])
    answer = _channel_gate(channel).ask(Question(reason="ik_unsolvable", model_name="screw_3"))
    assert answer.choice == ANSWER_RETRY
    kind, _, reason, model, options = channel.sent_items[0]
    assert (kind, reason, model) == ("question", "ik_unsolvable", "screw_3")
    assert ANSWER_SKIP in options


def test_ask_returns_stop_when_stopped() -> None:
    """Soru sırasında pencere kapanırsa cevap `durdur` olmalı."""
    channel = _FakeChannel()
    answer = _channel_gate(channel, stopped=True).ask(Question(reason="ik_unsolvable"))
    assert answer.choice == ANSWER_STOP


def test_token_increases_on_every_wait() -> None:
    """Ardışık beklemeler ayırt edilebilir olmalı; jeton bunun taşıyıcısı."""
    channel = _FakeChannel(answers=[(1, "resume"), (2, "resume")])
    gate = _channel_gate(channel)
    gate.wait_to_resume()
    gate.wait_to_resume()
    assert [g[1] for g in channel.sent_items] == [1, 2]


def test_channel_gate_implements_contract() -> None:
    """Üç metodun üçü de var — `OperatorKapisi` soyut sınıfı zorluyor."""
    assert isinstance(_channel_gate(_FakeChannel()), OperatorGate)


def test_fake_channel_follows_protocol() -> None:
    """Testin sahtesi gerçek protokolü karşılamalı, yoksa test yalan söyler."""
    assert isinstance(_FakeChannel(), OperatorChannel)
