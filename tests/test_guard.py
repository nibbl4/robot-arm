"""Koruma gerçekten koruyor mu — KASTEN BOZULMUŞ iki senaryo (Faz 10, adım 3).

NEDEN BU BİÇİMDE. Geçen bir test, koruduğunu iddia ettiği şeyi koruduğunu
KANITLAMAZ. Adım 1'de aynı ders çıkmıştı: hücre yerleşimi testi yazıldıktan
sonra yedi ayrı mutasyonla sınandı ve yedisi de yakalandı; ancak ondan sonra
"bağlıyor" denebildi.

Burada aynı yöntem korumaya uygulanıyor. İki senaryo bilinçli seçildi, çünkü
ikisi de korumanın VAR OLMA sebebidir:

  1. Hedef, delik örüntüsünün DIŞINA kaydırılır. Alet plakanın dolu yüzeyine
     inecektir — öğretilen poz yanlışsa, hedef listesi kaymışsa ya da oturtma
     başka bir deliğe oturmuşsa gerçek hücrede olan tam budur.
  2. Masaya YAPAY BİR ENGEL konur. Yol taraması onu görmelidir; görmezse
     koruma yalnız kendi bildiği dünyayı korur ve o dünya eksiktir.

Üçüncü bir kontrol de burada: korumanın görev yolunu REDDETMEDİĞİ. Her şeyi
reddeden bir koruma da "güvenlidir" ve işe yaramaz.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from common import factory, part_model, settings
from driver.base import Pose
from kinematics import collision
from skills import guard as guard_module
from skills.cell import Cell
from skills.motion import touch
from skills.results import REASON_COLLISION_RISK

# BU DOSYA AĞIR: PyBullet bağlantısı kuruyor ve/veya kare render ediyor
# (Faz 18 PR 6g). `pytest -m "not agir"` ile dışarıda bırakılabilir.
pytestmark = pytest.mark.heavy




@pytest.fixture(scope="module")
def cell(robot_cfg, cell_cfg):
    # Ayarlar tests/conftest.py'den (Faz 18 PR 6g); burada da kopyalanmadan
    # değiştiriliyordu.
    vision_cfg = settings.load("vision.yaml")
    part_cfg = settings.load(str(settings.get(cell_cfg, "cell.part.definition_file")))

    arm = factory.make_robot_driver(robot_cfg, cell_cfg)
    arm.connect()
    scene = factory.make_part_scene(cell_cfg, arm)
    part_pose = scene.place()

    unit = Cell(
        arm=arm,
        camera=None,
        detector=None,
        model=part_model.load(part_cfg),
        robot_cfg=robot_cfg,
        cell_cfg=cell_cfg,
        vision_cfg=vision_cfg,
    )
    # Gerçek çevrimde bunu tarama yapar (skills/cycle.py); burada parçanın
    # yeri doğrudan bildiriliyor çünkü sınanan şey görüntü değil koruma.
    unit.report_part(part_pose)
    try:
        yield unit
    finally:
        arm.disconnect()


def _touch_setting(cell: Cell) -> dict:
    scenario = settings.load("scenarios/hole_tour.yaml")
    for step in settings.get(scenario, "scenario.steps"):
        at_each_target = settings.if_present(step, "at_each_target")
        if at_each_target is not None and str(settings.get(at_each_target, "skill")) == "touch":
            return at_each_target
    raise AssertionError("the scenario has no touch step")


def _target_hole(cell: Cell):
    """Erişilebilir bir hedef delik ve DÜNYA pozu."""
    part_pose = cell.part_pose_in_world
    assert part_pose is not None
    for hole in cell.model.target_holes():
        x, y = hole.center_xy_in_part_m
        in_world = Pose.from_rpy(
            list(
                np.asarray(
                    __import__("kinematics", fromlist=["frames"]).frames.transform_point(
                        part_pose, (float(x), float(y), 0.0)
                    )
                )
            ),
            [math.pi, 0.0, 0.0],
        )
        surface_z = float(settings.get(cell.cell_cfg, "cell.work_surface_height_m"))
        thickness_px = float(cell.model.body_size_m[2])
        target = Pose(
            position_m=(in_world.position_m[0], in_world.position_m[1], surface_z + thickness_px),
            orientation_quat=in_world.orientation_quat,
        )
        if guard_module.target_configuration(
            cell.arm, cell.world_to_base(target), [0.0, 0.6981, 1.3963, 1.0472, 0.0]
        ):
            return hole, target
    raise AssertionError("no reachable target hole found")


def test_task_target_touch_not_rejected(cell: Cell) -> None:
    """Koruma görev yolunu ENGELLEMEMELİ — her şeyi reddeden koruma işe yaramaz.

    Ölçülen dayanak: 20 turluk koşuda 200 hareketin 0'ı reddedildi ve
    görev yolunda gözlenen en dar boşluk 5.0 mm (alet ↔ masa; plakanın
    kalınlığı eksi örnekleme payı). Pay bunun berisine kondu.
    """
    _, target = _target_hole(cell)
    result = touch(cell, cell.model.target_holes()[0].name, target, _touch_setting(cell))
    assert result.reason != REASON_COLLISION_RISK


def test_descent_onto_filled_surface_rejected(cell: Cell) -> None:
    """Hedef delik örüntüsünün DIŞINA kaydırılırsa koruma durdurmalı.

    Kaydırma, deliklerin arasına denk gelecek kadar (delik aralığı 35-40 mm,
    kaydırma yarısı) ve plakanın üstünde kalacak kadar seçildi: alet dolu
    yüzeye inecek. Muafiyet silindiri OTURTULMUŞ deliğin üstünde durduğu için
    hedefle birlikte kaymaz — kontrolün çalışmasının sebebi budur.
    """
    hole, target = _target_hole(cell)
    offset_value = Pose(
        position_m=(target.position_m[0] + 0.018, target.position_m[1], target.position_m[2]),
        orientation_quat=target.orientation_quat,
    )
    result = touch(cell, hole.name, offset_value, _touch_setting(cell))
    assert result.reason == REASON_COLLISION_RISK, (
        f"descent onto a filled surface was not rejected, reason={result.reason}"
    )


def test_artificial_obstacle_on_table_seen(cell: Cell) -> None:
    """Yol taramasına konan bir engel, hareketi reddettirmeli.

    Engel doğrudan koruma modeline eklenir (sahneye değil): sınanan şey
    fiziğin engeli durdurup durdurmadığı değil, TARAMANIN onu görüp
    görmediğidir. Görmezse koruma yalnız kendi bildiği dünyayı korur.
    """
    hole, target = _target_hole(cell)
    target_in_base = cell.world_to_base(target)
    start = cell.arm.get_state().joint_angles_rad
    target_angles = guard_module.target_configuration(cell.arm, target_in_base, start)
    assert target_angles is not None

    guard = cell.guard
    # Muafiyet `dokun`daki gibi verilir: yol deliğin ağzında bitiyor ve o
    # temas görevin kendisi. Verilmezse yol engelsiz hâlde bile riskli çıkar.
    allowed = guard.allowed_hole(
        hole.name,
        float(settings.if_present(cell.robot_cfg, "collision.fit_margin_m", 0.0)),
    )
    path = guard.joint_path(start, target_angles)
    assert guard.inspect(path, allowed).safe, "the path was already risky with no obstacle"

    # Engeli, yolun ORTASINDAKİ duruşta flanşın bulunduğu yere koy.
    middle = path[len(path) // 2]
    flange = guard._model.bodies(middle)[-1].end_a_m
    obstacle = collision.Box.from_pose(
        "artificial_obstacle",
        Pose.from_rpy([float(flange[0]), float(flange[1]), float(flange[2])], [0.0, 0.0, 0.0]),
        [0.05, 0.05, 0.05],
    )
    guard._furniture.append(obstacle)
    try:
        result = guard.inspect(path, allowed)
        assert not result.safe, "the obstacle on the path was not seen"
        assert "artificial_obstacle" in result.pair
    finally:
        guard._furniture.remove(obstacle)


def test_press_budget_consistent_with_measurement() -> None:
    """Bütçe, komutlanan derinlik + ÖLÇÜLEN aşma toplamını karşılamalı.

    Üç sayı üç ayrı yerde duruyor ve hiçbiri diğerini kontrol etmiyordu:

        config/scenarios/hole_tour.yaml   descent_depth_m
        config/robot.yaml                   measured_deepest_press_m
        config/robot.yaml                   press_budget_m

    Kırılma yolu somut: iniş derinliği negatife çekilir (gerçek tornavida ucu
    takıldığında olacak) ya da bütçe yeniden ölçüm yapılmadan daraltılır; o
    an her iniş bütçeyi aşar ve çevrim baştan sona `press_budget_exceeded`
    verir. Test bunu ayar düzeyinde, koşmadan yakalar.
    """
    robot_cfg = settings.load("robot.yaml")
    scenario_cfg = settings.load("scenarios/hole_tour.yaml")
    touch_cfg = None
    for step in settings.get(scenario_cfg, "scenario.steps"):
        at_each_target = settings.if_present(step, "at_each_target")
        if at_each_target is not None and str(settings.get(at_each_target, "skill")) == "touch":
            touch_cfg = at_each_target
    assert touch_cfg is not None

    descent_m = float(settings.get(touch_cfg, "descent_depth_m"))
    measured_m = float(settings.get(robot_cfg, "collision.measured_deepest_press_m"))
    budget_m = float(settings.get(robot_cfg, "collision.press_budget_m"))

    assert descent_m + measured_m <= budget_m, (
        f"commanded depth {descent_m * 1000:.2f} mm + measured overshoot {measured_m * 1000:.2f} "
        f"mm exceeds the budget {budget_m * 1000:.2f} mm"
    )
    # Bütçe ölçülenin en az iki katı olmalı: bir kat, bugünkü koşunun
    # kendisini onaylamaktır ve hiçbir bozulmaya pay bırakmaz.
    assert budget_m >= 2.0 * (descent_m + measured_m), (
        "the budget is less than twice the measured value; no margin for degradation"
    )


# --- koruma kapandığında SESSİZ kalmamalı (2026-09-21) -------------------
#
# `Koruma.ayardan` `carpisma` bölümünü `ayarlar.varsa` ile okuyor ve bölüm
# yoksa `None` dönüyordu — TEK SATIR LOG BİLE DÜŞMEDEN. Bölümün silinmesi de
# adının YANLIŞ YAZILMASI da aynı sonucu veriyordu: her hareket korumasız
# koşar, hiçbir yerde görünmez. Fonksiyonun kendi docstring'i bunun tersini
# söylüyordu: "korumanın sessizce devre dışı kalması, olmamasından kötüdür".


def test_missing_collision_section_warns_without_guard(caplog) -> None:
    """Bölüm hiç yoksa (ya da adı yanlış yazılmışsa) uyarı düşmeli."""
    cell_cfg = settings.load("cell.yaml")

    with caplog.at_level("WARNING"):
        guard = guard_module.Guard.from_settings({"robot": {}}, cell_cfg)

    assert guard is None
    assert any("guard_setup_failed" in record.message for record in caplog.records), (
        "the guard switched off silently; no log"
    )


def test_disabled_collision_warns_without_guard(caplog) -> None:
    """Bilinçli kapatma da loglanır: hangi ölçümün korumasız alındığı sorulur."""
    robot_cfg = settings.load("robot.yaml")
    cell_cfg = settings.load("cell.yaml")
    robot_cfg["collision"]["enabled"] = False

    with caplog.at_level("WARNING"):
        guard = guard_module.Guard.from_settings(robot_cfg, cell_cfg)

    assert guard is None
    assert any("guard_disabled" in record.message for record in caplog.records)


def test_configured_guard_installed_without_warning(caplog) -> None:
    """Olağan yolda uyarı ÇIKMAMALI — çıksaydı uyarı anlamsızlaşırdı."""
    robot_cfg = settings.load("robot.yaml")
    cell_cfg = settings.load("cell.yaml")

    with caplog.at_level("WARNING"):
        guard = guard_module.Guard.from_settings(robot_cfg, cell_cfg)

    assert guard is not None, "the guard could not be built with the normal settings"
    assert not any(
        "guard_setup_failed" in record.message or "guard_disabled" in record.message
        for record in caplog.records
    )

