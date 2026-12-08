"""Yetenek katmanı testleri — sahte sürücüyle, simülatör açılmadan.

`RobotDriver` soyut bir arayüz olduğu için sahte uygulama yazmak kolaydır ve
bu, arayüzün gerçekten donanımdan bağımsız olduğunun kanıtıdır: yetenekler
PyBullet'i değil arayüzü tanıyor.

Buradaki testler yeteneklerin KARAR mantığını sınar — hata durumunda ne
yapıldığını. Gerçek hareket testleri pahalıdır (tests/test_scenario.py) ve
az sayıda tutulur; hata yollarını orada üretmek zordur, burada kolaydır.
"""

from __future__ import annotations

import math

import pytest

from common import settings
from driver.base import IKUnsolvable, LimitViolation, Pose, RobotState, StatusCode
from skills import results
from skills.cell import Cell
from skills.motion import git, touch
from skills.tour import ON_ERROR_SKIP, ON_ERROR_STOP, tour_targets

# Delik ağzının DÜNYA çerçevesindeki yüksekliği: çalışma yüzeyi + plaka
# kalınlığı. Yetenek katmanı hedefleri dünya çerçevesinde alır.
TOP_SURFACE_Z_M = 0.306


def _base_z_m(cell_cfg: dict) -> float:
    """Robot tabanının dünyadaki yüksekliği.

    Kolun komutları TABAN çerçevesindedir; yetenekler dünyadan tabana
    çeviriyor (skills/cell.py). Taban 2026-09-05'te çalışma yüzeyine
    monte edildi (z = 0.30) ve iki çerçeve artık çakışmıyor — bu testlerin
    beklentileri o güne kadar farkı görmediği için dünya sayısıyla yazılıydı.
    """
    return float(settings.get(cell_cfg, "cell.robot_base_in_world.position_m")[2])


class FakeArm:
    """Komutları kaydeden, sonucu testin belirlediği sahte sürücü.

    Gerçek sürücünün üç davranışını taklit eder: hareket komutları bloklamaz,
    bitti_mi() yoklanır, başarı durum_al() ile anlaşılır.
    """

    def __init__(
        self,
        command_to_fail: int | None = None,
        failure_kind: str = "status",
        arrival_shift_m: tuple[float, float, float] = (0.0, 0.0, 0.0),
    ) -> None:
        self.commands: list[tuple[str, Pose | None]] = []
        self.pose = Pose(position_m=(0.5, 0.0, 0.5), orientation_quat=(0.0, 0.0, 0.0, 1.0))
        self.time_s = 0.0
        self._command_to_fail = command_to_fail
        self._failure_kind = failure_kind
        # Kol hedefe TAM oturmaz; varış kayması gerçek kolun sapmasını taklit
        # eder. Sıfır kayma "sapma yok" demektir ve sapmanın işaretini sınayan
        # testler bunu ayırt edemezdi.
        self._arrival_shift_m = arrival_shift_m
        self._state = StatusCode.READY
        # Kolun bilinen başlangıç duruşu — ters_kinematik açıklamasına bakınız.
        self._configuration = tuple(
            settings.get(settings.load("robot.yaml"), "robot.start_joint_angles_rad")
        )

    def _command(self, name: str, target: Pose) -> None:
        self.commands.append((name, target))
        self.time_s += 1.0
        if self._command_to_fail is not None and len(self.commands) == self._command_to_fail:
            if self._failure_kind == "ik":
                raise IKUnsolvable("test")
            if self._failure_kind == "limit":
                raise LimitViolation("test")
            self._state = StatusCode.ERROR
            return
        self._state = StatusCode.READY
        self.pose = Pose(
            position_m=tuple(
                value + shift
                for value, shift in zip(target.position_m, self._arrival_shift_m)
            ),
            orientation_quat=target.orientation_quat,
        )

    def move_to_pose(self, target: Pose, speed_scale=None) -> None:
        self._command("move_pose", target)

    def move_linear(self, target: Pose, speed_scale=None) -> None:
        self._command("move_linear", target)

    def move_joints(self, angles, speed_scale=None) -> None:
        self.commands.append(("move_joints", None))
        self._state = StatusCode.READY

    def is_done(self) -> bool:
        return True

    def inverse_kinematics(self, target: Pose, seed=None):
        """Sürücü arayüzünün parçası (driver/base.py) — sahte de uygulamalı.

        2026-09-06'da eklendi: çarpışma koruması (skills/guard.py) yolu
        taramak için sürücünün kendi çözücüsünü kullanıyor ve sahte kol onu
        uygulamadığı için on test birden düştü. Sahtenin eksikliği, korumanın
        hatası değildi — arayüzün bir metodu taklit edilmemişti.

        Sabit duruş döner: bu testler HAREKET MANTIĞINI sınıyor (komut
        sırası, hata yolları), kinematiği değil. Korumanın kendi testleri
        gerçek sürücüyle koşuyor (tests/test_guard.py).
        """
        return self._configuration

    def joint_limits_rad(self):
        return tuple((-3.0, 3.0) for _ in self._configuration)

    def get_state(self) -> RobotState:
        return RobotState(
            joint_angles_rad=self._configuration,
            joint_velocities_rad_s=tuple(0.0 for _ in self._configuration),
            tip_pose_in_robot_base=self.pose,
            # Sahte sürücüde alet ofseti yok: TCP ile flanş çakışık.
            flange_pose_in_robot_base=self.pose,
            state=self._state,
            timestamp_s=self.time_s,
        )


@pytest.fixture(scope="module")
def cfgs() -> tuple[dict, dict, dict]:
    return settings.load("robot.yaml"), settings.load("cell.yaml"), settings.load("vision.yaml")


def _cell(arm: FakeArm, cfgs) -> Cell:
    robot_cfg, cell_cfg, vision_cfg = cfgs
    return Cell(
        arm=arm, camera=None, detector=None, model=None,
        robot_cfg=robot_cfg, cell_cfg=cell_cfg, vision_cfg=vision_cfg,
    )


TOUCH_CFG = {
    "approach_height_m": 0.06,
    "descent_depth_m": 0.0,
    "contact_dwell_s": 0.0,
    "tip_roll_pitch_rad": [math.pi, 0.0],
    "auto_yaw": True,
}


def _target_pose() -> Pose:
    return Pose(position_m=(0.55, 0.02, TOP_SURFACE_Z_M), orientation_quat=(0.0, 0.0, 0.0, 1.0))


# --- git -----------------------------------------------------------------


def test_move_ik_unsolvable_raises_no_exception(cfgs) -> None:
    """Yetenekler istisna fırlatmaz; sebep döner. Tek delik bütün çevrimi düşürmemeli."""
    arm = FakeArm(command_to_fail=1, failure_kind="ik")
    result = git(_cell(arm, cfgs), _target_pose())

    assert not result.success
    assert result.reason == results.REASON_IK_UNSOLVABLE


def test_move_limit_violation_returns_reason(cfgs) -> None:
    arm = FakeArm(command_to_fail=1, failure_kind="limit")
    result = git(_cell(arm, cfgs), _target_pose())

    assert not result.success
    assert result.reason == results.REASON_LIMIT_VIOLATION


def test_move_error_state_reports_timeout(cfgs) -> None:
    """bitti_mi() "vardım" demez, "hareket bitti" der; ayrımı durum yapar."""
    arm = FakeArm(command_to_fail=1, failure_kind="status")
    result = git(_cell(arm, cfgs), _target_pose())

    assert not result.success
    assert result.reason == results.REASON_TIMEOUT


def test_successful_move_returns_actual_pose(cfgs) -> None:
    arm = FakeArm()
    result = git(_cell(arm, cfgs), _target_pose())

    assert result.success
    assert result.reached_pose_in_world is not None
    assert result.duration_s > 0.0


# --- dokun ---------------------------------------------------------------


def test_touch_follows_approach_descend_retract(cfgs) -> None:
    """İniş ve kalkış DÜZ ÇİZGİ olmalı: serbest yolda uç plakadan geçebilir."""
    arm = FakeArm()
    result = touch(_cell(arm, cfgs), "screw_1_1", _target_pose(), TOUCH_CFG)

    assert result.success
    assert [name for name, _ in arm.commands] == ["move_pose", "move_linear", "move_linear"]

    # Komutlar TABAN çerçevesindedir; beklenen değer de oraya indirilir.
    mouth_z = TOP_SURFACE_Z_M - _base_z_m(cfgs[1])
    approach_z = arm.commands[0][1].position_m[2]
    descent_z = arm.commands[1][1].position_m[2]
    retract_z = arm.commands[2][1].position_m[2]
    assert approach_z == pytest.approx(mouth_z + 0.06)
    assert descent_z == pytest.approx(mouth_z)
    assert retract_z == pytest.approx(approach_z)


def test_touch_yaw_aligned_with_reach_direction(cfgs) -> None:
    """Yaw keyfi değil: hizalanmazsa bilek limite dayanır ve IK çözülemez."""
    arm = FakeArm()
    target = Pose(position_m=(0.55, 0.16, TOP_SURFACE_Z_M), orientation_quat=(0.0, 0.0, 0.0, 1.0))

    touch(_cell(arm, cfgs), "screw_1_2", target, TOUCH_CFG)

    commanded = arm.commands[0][1]
    x, y, z, w = commanded.orientation_quat
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    assert yaw == pytest.approx(math.atan2(0.16, 0.55), abs=1e-6)


def test_failed_descent_retracts_arm(cfgs) -> None:
    """Kol deliğin içinde takılı kalırsa sonraki hedef de düşer — kurtarma şart."""
    arm = FakeArm(command_to_fail=2, failure_kind="ik")
    result = touch(_cell(arm, cfgs), "screw_1_1", _target_pose(), TOUCH_CFG)

    assert not result.success
    assert result.reason == results.REASON_IK_UNSOLVABLE
    # 3. komut kurtarma: yaklaşma yüksekliğine geri çekilme.
    assert len(arm.commands) == 3
    assert arm.commands[2][0] == "move_pose"
    assert arm.commands[2][1].position_m[2] == pytest.approx(
        TOP_SURFACE_Z_M - _base_z_m(cfgs[1]) + 0.06
    )


def test_failed_approach_skips_descent(cfgs) -> None:
    """Yaklaşamadıysak inmeye kalkmak kolu bilinmeyen bir yerden indirmektir."""
    arm = FakeArm(command_to_fail=1, failure_kind="ik")
    result = touch(_cell(arm, cfgs), "screw_1_1", _target_pose(), TOUCH_CFG)

    assert not result.success
    assert [name for name, _ in arm.commands] == ["move_pose"]


def test_failed_retract_still_reports_error(cfgs) -> None:
    """İniş ölçümü kalkıştan önce alınır; kalkış düşse de sayı kaybolmaz."""
    arm = FakeArm(command_to_fail=3, failure_kind="status")
    result = touch(_cell(arm, cfgs), "screw_1_1", _target_pose(), TOUCH_CFG)

    assert not result.success
    assert result.reason == results.REASON_COULD_NOT_RETRACT
    assert result.tip_pose_in_world is not None


# --- hedefleri_dolas -----------------------------------------------------


class FakeTarget:
    def __init__(self, name: str, x: float) -> None:
        self.model_name = name
        self.pose_in_world = Pose(
            position_m=(x, 0.0, TOP_SURFACE_Z_M), orientation_quat=(0.0, 0.0, 0.0, 1.0)
        )
        self.confidence = 0.9


def test_tour_continues_after_failed_hole(cfgs) -> None:
    """Sanayide olağan olan: deliği atla, say, devam et."""
    arm = FakeArm(command_to_fail=2, failure_kind="ik")
    targets = [FakeTarget("a", 0.52), FakeTarget("b", 0.55), FakeTarget("c", 0.58)]

    result = tour_targets(_cell(arm, cfgs), targets, TOUCH_CFG, ON_ERROR_SKIP)

    assert not result.success
    assert result.failed_count == 1
    assert len(result.touches) == 3, "the other targets should still be tried"
    assert result.touches[1].success and result.touches[2].success


def test_tour_stop_option_halts_on_first_error(cfgs) -> None:
    arm = FakeArm(command_to_fail=2, failure_kind="ik")
    targets = [FakeTarget("a", 0.52), FakeTarget("b", 0.55), FakeTarget("c", 0.58)]

    result = tour_targets(_cell(arm, cfgs), targets, TOUCH_CFG, ON_ERROR_STOP)

    assert len(result.touches) == 1
    assert result.failed_count == 1


def test_tour_empty_target_list_does_not_crash(cfgs) -> None:
    result = tour_targets(_cell(FakeArm(), cfgs), [], TOUCH_CFG)

    assert not result.success
    assert result.reason == results.REASON_NO_TARGET


def test_tour_succeeds_when_all_succeed(cfgs) -> None:
    arm = FakeArm()
    targets = [FakeTarget("a", 0.52), FakeTarget("b", 0.55)]

    result = tour_targets(_cell(arm, cfgs), targets, TOUCH_CFG)

    assert result.success
    assert result.failed_count == 0
    assert len(result.touches) == 2


# --- dikey sapma (2026-09-06) --------------------------------------------
#
# NEDEN BU TESTLER VAR: dikey bileşen 2026-09-06'ya kadar HİÇ ölçülmüyordu.
# §3'ün birincil ölçütü yalnız yataydı (_yatay_uzaklik_m) ve ölçülünce en
# derin bastırma 3.124 mm çıktı — en kötü yatay kol bileşeninin altı katı.
# İki şey birden korunuyor: bileşenin var olması ve İŞARETİNİN korunması.


def test_vertical_error_negative_when_pressing(cfgs) -> None:
    """Uç komutlanan düzlemin ALTINA inerse dikey sapma negatif olmalı.

    Gerçek hücrede bunun karşılığı plakaya bastırmaktır: basılmış kol eğilir,
    plaka kayar ya da motor kilitlenir. İşaret kaybolursa bu, hedefe hiç
    değmemekle aynı sayıya düşer.
    """
    arm = FakeArm(arrival_shift_m=(0.0, 0.0, -0.003))
    result = touch(_cell(arm, cfgs), "hole", _target_pose(), TOUCH_CFG)

    assert result.vertical_error_m == pytest.approx(-0.003, abs=1e-9)

    # 3 mm'lik bastırma, ayardaki bütçeyi (2 mm) AŞIYOR ve dokunuş bu yüzden
    # başarısız sayılıyor — 2026-09-06'da eklenen bastırma bütçesi
    # (config/robot.yaml, carpisma.bastirma_butcesi_m). Test o davranışı
    # birlikte sınıyor: işaret korunmalı VE bütçe aşımı görünmeli. İkisi ayrı
    # şeydir; sapma raporlanmadan reddedilseydi, ne kadar bastırdığı
    # kaybolurdu ve bir sonraki ölçüm dayanaksız kalırdı.
    assert not result.success
    assert result.reason == results.REASON_PRESS_BUDGET


def test_vertical_error_positive_when_not_touching(cfgs) -> None:
    """Uç düzlemin ÜSTÜNDE kalırsa dikey sapma pozitif olmalı.

    Bastırmanın tersi bir arızadır: iş yapılmamıştır. İkisi aynı işaretle
    raporlanırsa ortalamada birbirini götürür ve ikisi de görünmez olur.
    """
    arm = FakeArm(arrival_shift_m=(0.0, 0.0, 0.002))
    result = touch(_cell(arm, cfgs), "hole", _target_pose(), TOUCH_CFG)

    assert result.success
    assert result.vertical_error_m == pytest.approx(0.002, abs=1e-9)


def test_horizontal_error_unaffected_by_vertical(cfgs) -> None:
    """İki bileşen AYRI kalmalı: saf dikey hata yatay sapmayı kıpırdatmamalı.

    §3'teki bütün geçmiş sayılar yataydır. Dikey bileşen yataya sızarsa o
    tablo sessizce anlamını değiştirir ve hiçbir satırı eskisiyle
    karşılaştırılamaz — bu yüzden dikey bileşen yerine değil YANINA kondu.
    """
    arm = FakeArm(arrival_shift_m=(0.0, 0.0, -0.005))
    result = touch(_cell(arm, cfgs), "hole", _target_pose(), TOUCH_CFG)

    assert result.error_m == pytest.approx(0.0, abs=1e-12)
    assert result.vertical_error_m == pytest.approx(-0.005, abs=1e-9)


def test_horizontal_error_measures_horizontal(cfgs) -> None:
    """Karşı sınav: yatay kayma varken yatay sapma onu göstermeli."""
    arm = FakeArm(arrival_shift_m=(0.003, 0.004, 0.0))
    result = touch(_cell(arm, cfgs), "hole", _target_pose(), TOUCH_CFG)

    assert result.error_m == pytest.approx(0.005, abs=1e-9)
    assert result.vertical_error_m == pytest.approx(0.0, abs=1e-12)
