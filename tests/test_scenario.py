"""Uçtan uca senaryo testleri — gerçek simülasyonda, kol fiilen hareket eder.

Pahalıdır (render + hareket), bu yüzden az sayıda tur koşar. Asıl ölçüm
app/scenario.py'nin işidir. Buradaki sorular şunlar: kol gerçekten gidiyor mu,
DOĞRU deliklere mi gidiyor, ve bir tur bittiğinde sistem bilinen bir duruma
dönüyor mu.

En kritik test `test_pim_ve_dolu_delige_gidilmiyor`: sapma ölçüsünde ASLA
görünmeyecek bir hatayı yakalar. Kol yanlış deliğe milimetre hassasiyetle
giderse sapma mükemmel çıkar, üretimde parça bozulur.
"""

from __future__ import annotations

import math

import pytest

from common import factory, part_model, settings
from driver.base import StatusCode
from skills import scan as scan_skill
from skills.cell import Cell
from skills.results import REASON_OK
from skills.tour import tour_targets

# BU DOSYA AĞIR: PyBullet bağlantısı kuruyor ve/veya kare render ediyor
# (Faz 18 PR 6g). `pytest -m "not agir"` ile dışarıda bırakılabilir.
pytestmark = pytest.mark.heavy




# §3'ün birincil ölçütünün regresyon sınırı. Sayı değişmedi (1.0 mm), yalnız
# YERİ değişti: kodda sabit durmak yerine config/regression.yaml'dan okunuyor
# (docs/CODING_RULES.md). Ölçüm günlüğü ve neden daraltılmadığı orada.
_TIP_ERROR_THRESHOLD_MM = float(
    settings.get(settings.load("regression.yaml"), "scenario.max_tip_error_mm")
)


@pytest.fixture(scope="module")
def scenario_cfg() -> dict:
    return settings.load("scenarios/hole_tour.yaml")


@pytest.fixture(scope="module")
def cell_and_scene(scenario_cfg: dict, robot_cfg, cell_cfg):
    # Ayarlar tests/conftest.py'den (Faz 18 PR 6g).
    vision_cfg = settings.load("vision.yaml")
    part_cfg = settings.load(settings.get(scenario_cfg, "scenario.part"))

    arm = factory.make_robot_driver(robot_cfg, cell_cfg)
    arm.connect()
    camera = factory.make_camera(cell_cfg, arm)
    camera.connect()
    part_scene = factory.make_part_scene(cell_cfg, arm)

    cell = Cell(
        arm=arm,
        camera=camera,
        detector=factory.make_detector(vision_cfg, part_cfg, cell_cfg),
        model=part_model.load(part_cfg),
        robot_cfg=robot_cfg,
        cell_cfg=cell_cfg,
        vision_cfg=vision_cfg,
    )
    yield cell, part_scene
    camera.disconnect()
    arm.disconnect()


def _step(scenario_cfg: dict, skill_name: str) -> dict:
    for step in settings.get(scenario_cfg, "scenario.steps"):
        if settings.get(step, "skill") == skill_name:
            return step
    raise AssertionError(f"the recipe has no {skill_name} step")


@pytest.fixture(scope="module")
def one_round(cell_and_scene, scenario_cfg: dict):
    """Bir tam tur koşar: parça yerleşir, taranır, hedefler dolaşılır."""
    cell, part_scene = cell_and_scene
    part_scene.place()

    scan_result = scan_skill.scan_part(cell, _step(scenario_cfg, "scan_part"))
    assert scan_result.success, f"scan failed: {scan_result.reason}"

    tour = tour_targets(
        cell,
        scan_result.targets,
        settings.get(_step(scenario_cfg, "tour_targets"), "at_each_target"),
    )
    return cell, part_scene, scan_result, tour


def test_arm_actually_reaches_every_target(one_round) -> None:
    _, _, scan_result, tour = one_round

    assert len(tour.touches) == len(scan_result.targets)
    assert tour.failed_count == 0, f"failed touch: {tour.reason}"
    for touch_record in tour.touches:
        assert touch_record.success
        assert touch_record.tip_pose_in_world is not None


def test_pin_and_filled_holes_not_visited(one_round) -> None:
    """Sapma ölçüsünde görünmeyen hata: doğru yere değil, YANLIŞ deliğe gitmek.

    Uç konumları gerçek delik konumlarıyla karşılaştırılır; kol hangi deliğin
    üstünde durduysa o deliğin hedef olması gerekir.
    """
    _, part_scene, _, tour = one_round
    truths = list(part_scene.holes())
    off_target = [d for d in truths if d.kind != "screw" or d.state != "empty"]
    assert off_target, "the recipe has no non-target hole; the test is meaningless"

    for touch_record in tour.touches:
        tip_xy = touch_record.tip_pose_in_world.position_m[:2]
        nearest = min(
            truths, key=lambda d: math.dist(d.center_pose_in_world.position_m[:2], tip_xy)
        )
        assert nearest.kind == "screw", (
            f"the arm descended into hole {nearest.kind}: {nearest.name}"
        )
        assert nearest.state == "empty", f"the arm descended into a filled hole: {nearest.name}"
        assert nearest.name == touch_record.model_name, "identity and actual position disagree"


def test_tip_stops_over_hole_center(one_round) -> None:
    """§3'ün birincil ölçütü: uç indiğinde delik merkezinden sapma.

    Eşik ölçülerek konuldu. ÖLÇÜM 2026-09-05'te YENİ KOLLA TEKRARLANDI
    (app/scenario.py --rounds 20, 60 dokunuş, hepsi başarılı):

        toplam  ortalama 0.366 mm · medyan 0.356 · en kötü 0.506 · std 0.066
        ├─ hedef bileşeni (görüntü) ortalama 0.020 · en kötü 0.050 mm
        └─ kol bileşeni            ortalama 0.351 · en kötü 0.488 mm

    Eski sayı (0.058 / 0.118 mm) KUKA iiwa'ya ve tam boy plakaya aitti;
    taşınamazdı. Sapmayı artık kol domine ediyor, görüntü değil — küçük kolun
    servo takip hatası büyük kolunkinden büyük. §3'ün 3.0 mm'lik bütçesinde
    hâlâ rahat yer var.

    Sınır ölçülen en kötünün ~2 katıdır; görevi "kol iyi mi" demek değil,
    BOZULMAYI yakalamaktır (ör. yaw hizalaması kaybolursa hedefler hiç
    çözülemez, doğrusal hız eski değerine dönerse iniş yolu 16 mm sapar).
    """
    _, part_scene, _, tour = one_round
    truths = {d.name: d for d in part_scene.holes()}

    for touch_record in tour.touches:
        actual = truths[touch_record.model_name]
        error_mm = (
            math.dist(
                touch_record.tip_pose_in_world.position_m[:2],
                actual.center_pose_in_world.position_m[:2],
            )
            * 1000.0
        )
        assert error_mm < _TIP_ERROR_THRESHOLD_MM, (
            f"{touch_record.model_name}: error {error_mm:.3f} mm, limit {_TIP_ERROR_THRESHOLD_MM} "
            "mm"
        )


def test_tip_stops_at_hole_mouth_without_entering(one_round) -> None:
    """Uç delik ağzında durur (descent_depth_m = 0); plakanın içine girmez."""
    _, part_scene, _, tour = one_round
    top_surface_z = part_scene.top_surface_height_m()

    for touch_record in tour.touches:
        z = touch_record.tip_pose_in_world.position_m[2]
        assert z == pytest.approx(top_surface_z, abs=0.005), f"{touch_record.model_name}: z={z:.5f}"


def test_returns_to_start_after_round(one_round) -> None:
    """Bilinen bir noktadan başlamak ters kinematiği belirlenimci kılar."""
    cell, _, _, _ = one_round

    assert scan_skill.return_to_start(cell) == REASON_OK
    state = cell.arm.get_state()
    assert state.state is StatusCode.READY
    expected = settings.get(cell.robot_cfg, "robot.start_joint_angles_rad")
    tolerance = float(settings.get(cell.robot_cfg, "motion.joint_tolerance_rad"))
    for current, target in zip(state.joint_angles_rad, expected):
        assert abs(current - target) <= tolerance


def test_scan_skips_non_target_holes_with_reason(one_round) -> None:
    _, _, scan_result, _ = one_round
    reasons = {skipped.reason for skipped in scan_result.skipped_items}

    assert scan_result.skipped_items, "no hole was skipped; the test is meaningless"
    assert "kind_not_target" in reasons


# --- çevrim süresi regresyon sınırı (§3, 2026-09-09) ---------------------
#
# §3'ün "çevrim süresi hedefi" alanı BOŞ ve öyle kalıyor: hedefi ilk gerçek
# işin şartnamesi belirleyecek ve öyle bir iş yok. Uydurulmuş bir hedef,
# tutulduğunda da tutulmadığında da hiçbir şey söylemez.
#
# Buradaki sınır başka bir iş yapıyor: BOZULMAYI yakalıyor. Doğrusal hızı
# düşüren ya da yola bir adım ekleyen bir değişiklik çevrimi uzatır ve bu
# bugüne kadar hiçbir yerde görünmüyordu.


def test_cycle_time_limit_configured_and_read() -> None:
    """Sınır tarifte durmalı, kodda değil (docs/CODING_RULES.md)."""
    from app.scenario import cycle_time_exceeded

    recipe = settings.load("scenarios/hole_tour.yaml")
    limit = float(settings.get(recipe, "scenario.max_time_per_hole_s"))
    assert limit > 0

    assert cycle_time_exceeded({"time_per_hole_s": limit - 0.1}, recipe) is None
    assert cycle_time_exceeded({"time_per_hole_s": limit + 0.1}, recipe) == limit


def test_no_limit_recipe_no_check() -> None:
    """Sınır yazılmamış bir tarif eskisi gibi koşar — sessizce kırılmaz."""
    from app.scenario import cycle_time_exceeded

    assert cycle_time_exceeded({"time_per_hole_s": 999.0}, {"scenario": {}}) is None
    assert cycle_time_exceeded({}, settings.load("scenarios/hole_tour.yaml")) is None


def test_real_cycle_time_below_limit() -> None:
    """TEK TUR koşar ve delik başına süreyi sınırla karşılaştırır.

    Bir tur yetiyor çünkü süre BELİRLENİMCİ: sürücünün zaman damgasından
    geliyor (adım sayısı x dt), duvar saatinden değil. İki ayrı koşu birebir
    aynı sayıyı veriyor, dolayısıyla CI yükü sonucu etkilemiyor. Maliyeti
    ~3 s ve karşılığında çevrim süresi KORUNAN bir sayıya dönüşüyor.

    Bu test kırmızıya döndüğünde sorulacak soru "sınırı yükseltelim mi"
    değil: ne yavaşladı ve neden.
    """
    from app import scenario as scenario_tool

    limit = float(
        settings.get(
            settings.load("scenarios/hole_tour.yaml"),
            "scenario.max_time_per_hole_s",
        )
    )

    # main() sıfır dışında bir kod döndürüyorsa ölçütlerden biri tutmadı;
    # hangisinin tutmadığı `hedef_degerlendirmesi` olayında yazılı
    # (cevrim_suresi_siniri_s alanı doluysa süre aşılmış demektir).
    exit_code = scenario_tool.main(["--rounds", "1"])
    assert exit_code == 0, (
        f"the scenario missed one of the criteria in a single round (cycle time limit {limit} "
        "s/hole); the reason is in the target_evaluation event"
    )
