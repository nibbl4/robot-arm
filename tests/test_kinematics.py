"""FK/IK doğrulaması — PROJE.md §8 adım 2'nin regresyon testi.

Araç (app/measure_kinematics.py) tam taramayı 1000 turda koşar; bu dosya aynı
ölçümü küçük ve sabit tohumlu bir örnekle tekrarlar. İki ayrı uygulama yok:
test aracın kendi fonksiyonunu çağırır, yoksa ikisi zamanla ayrışır.

Testin işi "çözücü iyi mi" demek değil, BOZULMAYI yakalamaktır. Eşikler
config/robot.yaml içindeki ik.verification.thresholds altındadır ve ölçüldükten
sonra yazılmıştır.

Ayrıca kinematik metotların sözleşmesi sınanır: bunlar saf hesaptır — kolu
hareket ettirmez, sürücü durumunu bozmaz.
"""

from __future__ import annotations

import contextlib

import pytest

from app.measure_kinematics import (
    FAR_SEED,
    NEAR_SEED,
    evaluate_thresholds,
    perform_scan,
)
from common import factory, settings
from driver.base import IKUnsolvable, Pose, RobotDriver, StatusCode

# BU DOSYA AĞIR: PyBullet bağlantısı kuruyor ve/veya kare render ediyor
# (Faz 18 PR 6g). `pytest -m "not agir"` ile dışarıda bırakılabilir.
pytestmark = pytest.mark.heavy




@pytest.fixture(scope="module")
def robot_cfg() -> dict:
    return settings.load("robot.yaml")


@pytest.fixture(scope="module")
def arm(robot_cfg: dict, cell_cfg: dict) -> RobotDriver:
    """Modül boyunca tek sürücü: tarama kolu hiç hareket ettirmiyor."""
    driver = factory.make_robot_driver(robot_cfg, cell_cfg)
    driver.connect()
    yield driver
    driver.disconnect()


@pytest.fixture(scope="module")
def scan(arm: RobotDriver, robot_cfg: dict) -> dict:
    """Taramayı bir kez koşar; eşik testleri aynı sonucu paylaşır."""
    return perform_scan(
        arm,
        robot_cfg,
        round_count=int(settings.get(robot_cfg, "ik.verification.test_round_count")),
        random_seed=int(settings.get(robot_cfg, "ik.verification.random_seed")),
    )


# --- kinematik metotların sözleşmesi -------------------------------------


def test_forward_kinematics_matches_live_pose(arm: RobotDriver, robot_cfg: dict) -> None:
    """FK ile bildirilen poz, aynı duruşta durum_al()'ın söylediğidir.

    Bu test iki büyüklüğün aynı çerçevede ve aynı uç ofsetiyle hesaplandığını
    doğrular. Ayrışsalardı bütün ölçüm sessizce yanlış olurdu.
    """
    configuration = list(settings.get(robot_cfg, "robot.start_joint_angles_rad"))
    computed = arm.forward_kinematics(configuration)
    live = arm.get_state().tip_pose_in_robot_base

    tolerance_m = float(settings.get(robot_cfg, "ik.accept_distance_m"))
    assert computed.position_distance_m(live) < tolerance_m


def test_kinematic_query_does_not_move_arm(arm: RobotDriver, robot_cfg: dict) -> None:
    """Saf hesaptır: eklem açıları ve durum değişmez."""
    before = arm.get_state()

    limits = arm.joint_limits_rad()
    # Limitlerin ortası: erişilebilir bir duruş (pozu ondan üretiyoruz) ama
    # mevcut duruş değil. Çözücü bunu başlangıç duruşundan tohumlandığında
    # ıskalayabilir — ölçümün ana bulgusu tam olarak budur. Testin sınadığı
    # şey çözümün başarısı değil YAN ETKİSİZLİK: iki sonuçta da kol
    # yerinden oynamamalı ve durum bozulmamalıdır.
    other_configuration = [(lower + upper) / 2.0 for lower, upper in limits]
    target = arm.forward_kinematics(other_configuration)
    with contextlib.suppress(IKUnsolvable):
        arm.inverse_kinematics(target)

    after = arm.get_state()
    # Tam eşitlik ARANMAZ: durum_al() simülasyonu bir adım ilerletir, yani
    # iki ölçüm arasında fizik kendiliğinden işler ve eklem açıları sayısal
    # gürültü kadar (~1e-8 rad) oynar. Sorulan soru "kol yerinden oynadı mı",
    # ölçütü de projenin kendi eklem toleransıdır.
    tolerance_rad = float(settings.get(robot_cfg, "motion.joint_tolerance_rad"))
    assert all(
        abs(new - old) < tolerance_rad
        for new, old in zip(after.joint_angles_rad, before.joint_angles_rad)
    )
    assert after.state is before.state


def test_unsolved_query_leaves_driver_intact(arm: RobotDriver) -> None:
    """Erişilemez poz sorgulamak arıza değildir; durum HAZIR kalır.

    Hareket denemesinde durum HATA olur — orası doğrudur. Ama sorguda kol
    yerinden oynamamıştır ve 1000 turluk tarama ilk çözümsüz pozdan sonra
    bozuk bir sürücüyle devam edemez.
    """
    far = Pose.from_rpy([10.0, 10.0, 10.0], [0.0, 0.0, 0.0])
    with pytest.raises(IKUnsolvable):
        arm.inverse_kinematics(far)
    assert arm.get_state().state is StatusCode.READY


def test_joint_limits_consistent_with_urdf(arm: RobotDriver, robot_cfg: dict) -> None:
    """Etkin limitler eklem sayısı kadardır ve alt < ust olur."""
    limits = arm.joint_limits_rad()
    assert len(limits) == len(settings.get(robot_cfg, "robot.start_joint_angles_rad"))
    assert all(lower < upper for lower, upper in limits)


# --- §8 adım 2: geri hesaplama hatası ------------------------------------


def test_sweep_measures_both_strategies(scan: dict, robot_cfg: dict) -> None:
    round_count = int(settings.get(robot_cfg, "ik.verification.test_round_count"))
    assert set(scan) == {FAR_SEED, NEAR_SEED}
    assert all(strategy.round_no == round_count for strategy in scan.values())


def test_thresholds_not_exceeded(scan: dict, robot_cfg: dict) -> None:
    """§8 adım 2'nin kabul testi. Aşılırsa mesaj hangi ölçü olduğunu söyler."""
    exceeding = evaluate_thresholds(scan, robot_cfg)
    assert not exceeding, "acceptance threshold exceeded:" + "; ".join(exceeding)


def test_solvability_independent_of_seed(scan: dict) -> None:
    """Kapalı formda tohum çözümün VARLIĞINI etkilemez — yeni ana bulgu.

    BU TEST 2026-09-05'te (Faz 8) YENİDEN YAZILDI. Eskisi "yakın tohum daha
    az çözümsüz bırakır" diyordu ve sayısal çözücüde doğruydu (KUKA iiwa:
    uzak %47.5, yakın %9.0). Kapalı formda o bulgu ÇÜRÜDÜ: çözücünün pes
    etmesi diye bir hâl yok, ya çözüm vardır ya hedef erişilemezdir.
    Ölçüldü — 4 tohum x 1000 tur x 2 ilke = 8000 hedef, çözümsüz 0.

    Eski testin kendi notu bunu şart koşuyordu: "büyüklük sırası değişirse
    bu bulgu çürümüş demektir ve §3'teki yorum yeniden yazılmalıdır."
    Yeniden yazılan yorum §3'tedir.
    """
    assert scan[FAR_SEED].unsolved_ratio() == 0.0
    assert scan[NEAR_SEED].unsolved_ratio() == 0.0


def test_cold_seed_finds_same_configuration(scan: dict) -> None:
    """Çözüm, hedefi üreten duruşun ta kendisidir — soğuk tohumdan bile.

    Bu bir şans değil, j3 limitinin sonucu: aralığı [0.5516, 2.7887] tamamen
    pozitif olduğu için dirsek aşağı dalı hiçbir zaman limitlerin içine
    düşmüyor ve poz verilince duruş tek türlü kalıyor.

    NEDEN ÖNEMLİ: duruş tek türlü olmazsa kol aynı poza başka bir duruşla
    giderek çevresine çarpabilir; doğrusal yolda ise ara nokta ortasında dal
    değiştirip savrulur. 6. eksen eklendiği ya da j3 limiti negatife
    açıldığı gün bu test DÜŞECEKTİR ve düşmesi doğrudur — o zaman duruş
    seçimi açık bir karar hâline gelmiş demektir.
    """
    for name in (FAR_SEED, NEAR_SEED):
        worst = scan[name].report()["posture_jump_rad_worst"]
        assert worst == 0.0, f"{name}: posture jump {worst} rad"


def test_sweep_same_seed_same_result(
    arm: RobotDriver, robot_cfg: dict, scan: dict
) -> None:
    """Belirlenimcilik: aynı tohum aynı sayıyı üretmezse regresyon ölçülemez."""
    recheck = perform_scan(
        arm,
        robot_cfg,
        round_count=int(settings.get(robot_cfg, "ik.verification.test_round_count")),
        random_seed=int(settings.get(robot_cfg, "ik.verification.random_seed")),
    )
    for name in (FAR_SEED, NEAR_SEED):
        assert recheck[name].report() == scan[name].report()
