"""Plaka dedektörünün testleri.

Testler render ettiği için pahalıdır (tek kare ~0.65 s, yazılım oluşturucu),
bu yüzden az sayıda yerleşimle çalışırlar. Yüz turluk asıl ölçüm
app/measure_detection.py'nin işidir.

Sapma eşikleri tahminle değil ÖLÇÜLEREK konuldu. ÖLÇÜM 2026-09-05'te KÜÇÜK
PLAKA VE YENİ KOLLA TEKRARLANDI (app/measure_detection.py, 100 tur / 600 tespit):

    ham tespit    ortalama 0.047 mm · medyan 0.042 · en kötü 0.210
    oturtulmuş    ortalama 0.020 mm · en kötü 0.054
    kaçırılan 0 · yanlış tespit 0 · yanlış sınıflandırma 0 · kimlik %100

Eski sayı 0.082 / 0.393 mm idi (tam boy plaka, eski kol). Ölçek 0.78'den
0.54 mm/piksele iyileşti (1.4 kat) ve sapma 1.7-1.9 kat düştü — config/cell.yaml
tarama bölümünün "benzer oranda düşmesi BEKLENİR" öngörüsü ÖLÇÜLEREK
doğrulandı, yani değişen tek şey gerçekten ölçekti.

Buradaki eşikler ölçülenin birkaç katı; gerçek bir bozulma (ör. asal nokta
kayması geri gelirse ortalama 0.78 mm'ye çıkıyor) eşiği rahatça aşar.
"""

from __future__ import annotations

import ast
import copy
import math
import pathlib

import numpy as np
import pytest

from common import factory, settings
from driver.base import Pose, RobotDriver, StatusCode
from vision.detector import (
    KIND_HOLE,
    KIND_PART,
    STATE_EMPTY,
    STATE_FILLED,
    Detection,
    Detector,
    DetectorError,
)

# BU DOSYA AĞIR: PyBullet bağlantısı kuruyor ve/veya kare render ediyor
# (Faz 18 PR 6g). `pytest -m "not agir"` ile dışarıda bırakılabilir.
pytestmark = pytest.mark.heavy


# Regresyon sınırları AYARDAN gelir, burada sabit durmaz (docs/CODING_RULES.md "kodda
# sabit sayı olmaz"). Ölçüm günlüğü ve her sınırın payı config/regression.yaml
# içinde; oraya bakılmadan bu sayılar değiştirilmemeli.
#
# 2026-09-21'e kadar bu iki sayı burada 0.30 / 1.00 olarak duruyordu ve
# ölçülenin 5-6 katıydı: dedektörün doğruluğu o kadar bozulabilir, CI yine
# yeşil kalırdı. Daraltmanın ön koşulu belirlenimciliğin ÖLÇÜLMESİYDİ ve
# ölçüldü (aynı yerleşim 5 tekrar: fark 4e-8 mm; ayrı süreç: birebir aynı).
_REGRESSION_CFG = settings.load("regression.yaml")
_MEAN_THRESHOLD_MM = float(
    settings.get(_REGRESSION_CFG, "detector.fixed_placement.max_mean_error_mm")
)
_WORST_THRESHOLD_MM = float(
    settings.get(_REGRESSION_CFG, "detector.fixed_placement.max_worst_error_mm")
)
_RESIDUAL_RMS_THRESHOLD_MM = float(
    settings.get(_REGRESSION_CFG, "detector.fixed_placement.max_residual_rms_mm")
)
# Rastgele yerleşim zarfın her yerini deniyor ve kuyruk oradan geliyor;
# sabit yerleşimden ayrı ve daha gevşek bir sınır bu yüzden.
_RANDOM_WORST_THRESHOLD_MM = float(
    settings.get(_REGRESSION_CFG, "detector.random_placement.max_worst_error_mm")
)


# `robot_cfg` tests/conftest.py'den; `hucre_cfg` burada EZİLİYOR çünkü bu
# dosya uçtaki kamerayı sınıyor (Faz 18 PR 6g).
@pytest.fixture(scope="module")
def cell_cfg(cell_setting) -> dict:
    cfg = cell_setting()
    cfg["camera"]["mode"] = "on_tip"
    return cfg


@pytest.fixture(scope="module")
def part_cfg(cell_cfg: dict) -> dict:
    """Dedektöre HÜCREDEKİ parçanın tarifi verilir, sabit bir dosya adı değil.

    Sahneyi kuran da (sim/scene.py) dedektöre ne aradığını söyleyen de aynı
    dosyayı okumak zorunda. Ayrı yazıldıklarında hiçbir şey patlamaz: dedektör
    yanlış ölçüde bir plaka arar, kontur alan süzgecini geçemez ve bütün
    tespit sessizce boşa düşer. Faz 8'de tam bu oldu — hücre plaka_kucuk'e
    geçti, test dosyası plate.yaml'da kaldı.
    """
    return settings.load(settings.get(cell_cfg, "cell.part.definition_file"))


@pytest.fixture(scope="module")
def vision_cfg() -> dict:
    return settings.load("vision.yaml")


@pytest.fixture(scope="module")
def cell(robot_cfg: dict, cell_cfg: dict, part_cfg: dict, vision_cfg: dict):
    """Tarama pozuna gitmiş kol, kamera, sahne ve dedektör.

    Modül kapsamlı: kolu her test için yeniden hareket ettirmek gereksiz,
    testler yalnız parçayı taşıyor.
    """
    arm: RobotDriver = factory.make_robot_driver(robot_cfg, cell_cfg)
    arm.connect()
    camera = factory.make_camera(cell_cfg, arm)
    camera.connect()
    part_scene = factory.make_part_scene(cell_cfg, arm)
    detector = factory.make_detector(vision_cfg, part_cfg, cell_cfg)

    arm.move_joints(settings.get(robot_cfg, "robot.start_joint_angles_rad"))
    while not arm.is_done():
        pass
    scan = settings.get(cell_cfg, "scan.poses")[0]
    arm.move_to_pose(Pose.from_rpy(settings.get(scan, "position_m"), settings.get(scan, "rpy_rad")))
    while not arm.is_done():
        pass
    assert arm.get_state().state is StatusCode.READY, "could not move to the scan pose"

    yield part_scene, camera, detector

    camera.disconnect()
    arm.disconnect()


def _find(cell, pose_in_world: Pose | None = None):
    """Parçayı yerleştirir, bir kare alır ve tespitleri döndürür."""
    part_scene, camera, detector = cell
    part_scene.place(pose_in_world)
    camera_pose_in_world = camera.get_pose_in_world()
    frame = camera.capture_frame()
    detections = detector.find(frame, camera.intrinsics_of(), camera_pose_in_world)
    return part_scene, detections


def _horizontal_error_mm(detection: Detection, hole) -> float:
    return (
        math.dist(
            detection.pose_in_world.position_m[:2], hole.center_pose_in_world.position_m[:2]
        )
        * 1000.0
    )


def _placement(cell_cfg: dict, part_cfg: dict, corner: str) -> tuple[list[float], float]:
    """Parçanın gezinme zarfından üç belirlenimci yerleşim türetir.

    Zarf parça tarifinde durur (simulation.placement.random); yükseklik
    hücrenin çalışma yüzeyi artı plaka kalınlığının yarısıdır — sim/scene.py
    parçayı tam oraya koyar. Hiçbiri burada elle yazılmaz.
    """
    interval = settings.get(part_cfg, "simulation.placement.random")
    x_low, x_high = (float(value) for value in settings.get(interval, "x_range_m"))
    y_low, y_high = (float(value) for value in settings.get(interval, "y_range_m"))
    yaw_low, yaw_high = (
        float(value) for value in settings.get(part_cfg, "part.orientation_prior.yaw_range_rad")
    )
    z = float(settings.get(cell_cfg, "cell.work_surface_height_m")) + float(
        settings.get(part_cfg, "part.body.size_m")[2]
    ) / 2.0

    placements = {
        "centre": ([(x_low + x_high) / 2.0, (y_low + y_high) / 2.0, z], 0.0),
        "near_corner": ([x_low, y_low, z], yaw_high * 0.8),
        "far_corner": ([x_high, y_high, z], yaw_low * 0.9),
    }
    return placements[corner]


def _match(detections, true_hole_list):
    """Her gerçek deliği en yakın tespitle eşler; (delik, tespit, sapma_mm)."""
    hole_detections = [t for t in detections if t.kind == KIND_HOLE]
    match_list = []
    for hole in true_hole_list:
        if not hole_detections:
            break
        nearest = min(hole_detections, key=lambda t: _horizontal_error_mm(t, hole))
        match_list.append((hole, nearest, _horizontal_error_mm(nearest, hole)))
    return match_list


# --- arayüz uyumu --------------------------------------------------------


def test_detector_implements_abstract_interface(
    vision_cfg: dict, part_cfg: dict, cell_cfg: dict
) -> None:
    """Fabrika soyut tipte nesne verir; üst katman somut sınıfı görmez."""
    detector = factory.make_detector(vision_cfg, part_cfg, cell_cfg)
    assert isinstance(detector, Detector)
    assert callable(detector.find)


def test_detections_carry_no_pixel_data(cell) -> None:
    """Dedektör piksel değil dünya koordinatı döndürür (PROJE.md §4).

    Piksel alanı sızarsa üst katman ona bakmaya başlar ve gerçek kameraya
    geçişte her şey kırılır.
    """
    _, detections = _find(cell)
    assert detections
    for detection in detections:
        fields = set(detection.attributes)
        assert not any("pixel" in name for name in fields), fields
        # Konum metre cinsinden dünya koordinatıdır; piksel olsaydı yüzlerce
        # büyüklüğünde olurdu.
        assert all(abs(component) < 10.0 for component in detection.pose_in_world.position_m)


# --- tespit doğruluğu ----------------------------------------------------


def test_all_holes_found(cell) -> None:
    part_scene, detections = _find(cell)
    hole_detections = [t for t in detections if t.kind == KIND_HOLE]
    assert len(hole_detections) == len(part_scene.holes())


def test_plate_also_found(cell) -> None:
    _, detections = _find(cell)
    assert sum(1 for t in detections if t.kind == KIND_PART) == 1


@pytest.mark.parametrize("corner", ["centre", "near_corner", "far_corner"])
def test_known_layout_error_within_threshold(cell, cell_cfg, part_cfg, corner) -> None:
    """Sapma milimetre olarak ölçülür ve eşikle karşılaştırılır.

    Yerleşimler elle DEĞİL, parça tarifindeki gezinme zarfının köşelerinden
    türetilir; üçü birlikte görüş alanının merkezini ve kenarlarını dener.
    Elle yazılmış dünya koordinatları hücre yerleşimi değiştiğinde (Faz 8'de
    değişti) sessizce zarfın dışına düşüyordu.
    """
    position_m, yaw_rad = _placement(cell_cfg, part_cfg, corner)
    part_scene, detections = _find(cell, Pose.from_rpy(position_m, [0.0, 0.0, yaw_rad]))
    match_list = _match(detections, part_scene.holes())
    assert len(match_list) == len(part_scene.holes())

    errors = [deviation for _, _, deviation in match_list]
    mean_value = sum(errors) / len(errors)
    assert mean_value <= _MEAN_THRESHOLD_MM, f"mean error {mean_value:.3f} mm"
    assert max(errors) <= _WORST_THRESHOLD_MM, f"worst error {max(errors):.3f} mm"


@pytest.mark.parametrize("corner", ["centre", "near_corner", "far_corner"])
def test_fit_residual_within_limit(
    cell, cell_cfg, part_cfg: dict, vision_cfg: dict, corner
) -> None:
    """Oturtma artığının MUTLAK sınırı — göreli testin yakalayamadığı şey.

    `test_oturtulmus_konum_ham_tespitten_iyi` yalnız "oturtulmuş < ham" diyor
    ve bu, KİMLİK KAYBINI görmez: yaw önceli kaldırıldığında ham tespit bit
    düzeyinde aynı kalmıştı, oturtulmuş sapma 0.0196 mm'den 37.58 mm'ye
    çıkmıştı. Ham iyiyken oturtma çökebilir ve göreli karşılaştırma yine
    geçerdi.

    Yerleşim BELİRLENİMCİ olanlardan seçiliyor (rastgele değil): sınırın sıkı
    tutulabilmesi buna bağlı. Ölçülen artık RMS — merkez 0.0330 mm,
    yakın köşe 0.0674 mm, uzak köşe 0.0779 mm.
    """
    from common import part_model
    from vision import matcher

    position_m, yaw_rad = _placement(cell_cfg, part_cfg, corner)
    _, detections = _find(cell, Pose.from_rpy(position_m, [0.0, 0.0, yaw_rad]))

    pose_fit = matcher.fit_pose(detections, part_model.load(part_cfg), vision_cfg)
    assert pose_fit.valid, f"invalid fit: {pose_fit.reason}"
    assert not pose_fit.ambiguous, "ambiguous fit; identity cannot be trusted"

    residual_rms_mm = pose_fit.residual_rms_m * 1000.0
    assert residual_rms_mm <= _RESIDUAL_RMS_THRESHOLD_MM, (
        f"{corner}: fit residual {residual_rms_mm:.4f} mm, limit {_RESIDUAL_RMS_THRESHOLD_MM} mm"
    )


# --- parlaklık gradyanı: SESSİZ kayma (2026-09-22) -----------------------


def _apply_gradient(frame, severity: float):
    """Soldan sağa doğrusal kararma — tek yönlü aydınlatmanın karşılığı.

    `vision/degradation.py` burada import EDİLEMEZ: bir AST testi onu yalnız
    `app/measure_robustness.py` ve kendi testine açık tutuyor, çünkü modül
    üretim yolunda koşmamalı. Biçim aynı, dört satır.
    """
    from driver.camera import Frame

    image = frame.color.astype(np.float32)
    factor = np.linspace(1.0, 1.0 - severity, image.shape[1], dtype=np.float32)
    return Frame(
        color=np.clip(image * factor[None, :, None], 0, 255).astype(np.uint8),
        depth_m=frame.depth_m,
        timestamp_s=frame.timestamp_s,
    )


@pytest.mark.parametrize("corner", ["centre", "far_corner"])
def test_positions_stable_under_gradient(
    cell, cell_cfg, part_cfg: dict, corner
) -> None:
    """ASIL REGRESYON TESTİ — §3'ün dayanıklılık tablosundaki SESSİZ satır.

    Gradyan 0.4'te (plakanın bir kenarı %40 karanlık) delik SAYISI doğru
    kalıyordu; kayan şey KONUMDU: 2.48 mm, hata bütçesinin %83'ü. Sayıya
    bakan operatör hiçbir şeyin bozulmadığını sanardı — tablodaki "sinsi"
    kelimesi bunu anlatıyor.

    Sebep dedektörde tek satırdı: yüzey parlaklığı maskenin TAMAMINDAN tek
    bir 75. persentil olarak alınıyordu. Karanlık uçta eşik fazla yüksek
    kalıp leke şişer, aydınlık uçta fazla düşük kalıp incelir; ağırlık
    merkezi iki uçta iki yöne kayar.

    Bu test sentetik karede YAZILAMADI (gerekçesi
    tests/test_detector_synthetic.py sonunda): elle çizilen plakada geçiş tek
    piksellik olduğu için eski kod da aynı sapmayı veriyor.
    """
    gradient_cfg = settings.get(_REGRESSION_CFG, "detector.gradient")
    severity = float(settings.get(gradient_cfg, "severity"))
    limit_mm = float(settings.get(gradient_cfg, "max_worst_error_mm"))

    part_scene, camera, detector = cell
    position_m, yaw_rad = _placement(cell_cfg, part_cfg, corner)
    part_scene.place(Pose.from_rpy(position_m, [0.0, 0.0, yaw_rad]))

    camera_pose_in_world = camera.get_pose_in_world()
    distorted = _apply_gradient(camera.capture_frame(), severity)
    detections = detector.find(distorted, camera.intrinsics_of(), camera_pose_in_world)

    match_list = _match(detections, part_scene.holes())
    assert len(match_list) == len(part_scene.holes()), (
        "hole count changed under the gradient"
    )

    worst = max(deviation for _, _, deviation in match_list)
    assert worst <= limit_mm, (
        f"{corner}: worst error {worst:.3f} mm under gradient {severity}, limit {limit_mm} mm"
    )


def test_filled_holes_not_taken_for_empty(cell) -> None:
    """Dolu deliği boş sanmak kolu vidanın üstüne gönderir; en pahalı hata."""
    part_scene, detections = _find(cell)
    for hole, detection, _ in _match(detections, part_scene.holes()):
        assert detection.state() == hole.state, f"{hole.name}: {detection.state()} != {hole.state}"
    assert any(d.state == STATE_FILLED for d in part_scene.holes())
    assert any(d.state == STATE_EMPTY for d in part_scene.holes())


def test_plate_angle_matches_truth(cell, cell_cfg, part_cfg) -> None:
    position_m, _ = _placement(cell_cfg, part_cfg, "centre")
    part_scene, detections = _find(cell, Pose.from_rpy(position_m, [0.0, 0.0, 0.3]))
    plate = next(t for t in detections if t.kind == KIND_PART)
    difference_deg = math.degrees(
        plate.pose_in_world.angle_distance_rad(part_scene.part_pose_in_world())
    )
    assert difference_deg < 2.0, f"plate angle error {difference_deg:.2f} deg"


def test_stable_across_layouts(cell) -> None:
    """Ardışık rastgele yerleşimlerde tespit sayısı ve sapma bozulmuyor."""
    for _ in range(4):
        part_scene, detections = _find(cell)
        match_list = _match(detections, part_scene.holes())
        assert len(match_list) == len(part_scene.holes())
        assert (
            max(deviation for _, _, deviation in match_list) <= _RANDOM_WORST_THRESHOLD_MM
        )


def test_empty_table_reports_no_holes(cell) -> None:
    """Parça yoksa boş liste döner — bu hata değil, olağan bir sonuçtur."""
    part_scene, camera, detector = cell
    part_scene.place()
    part_scene.remove_part()

    camera_pose_in_world = camera.get_pose_in_world()
    detections = detector.find(
        camera.capture_frame(), camera.intrinsics_of(), camera_pose_in_world
    )
    assert not [t for t in detections if t.kind == KIND_HOLE]


# --- eşleştirme entegrasyonu ---------------------------------------------
#
# Buradaki testler hattın tamamını koşar: render -> dedektör -> eşleştirici
# -> hedef listesi. Birim testleri (test_eslestirici.py) sentetik veriyle
# matematiği sınar; bunlar gerçek görüntüde kimliğin tutup tutmadığını sınar.


def test_identities_correct_on_real_image(cell, part_cfg: dict, vision_cfg: dict) -> None:
    """Her tespit DOĞRU deliğe bağlanıyor mu — bu adımın asıl kazancı."""
    from common import part_model
    from vision import matcher

    model = part_model.load(part_cfg)
    part_scene, detections = _find(cell)
    pose_fit = matcher.fit_pose(detections, model, vision_cfg)

    assert pose_fit.valid, f"fit failed: {pose_fit.reason}"
    assert not pose_fit.ambiguous
    assert len(pose_fit.matches) == len(part_scene.holes())

    truths = {hole.name: hole for hole in part_scene.holes()}
    for matched in pose_fit.matches:
        actual = truths[matched.model.name]
        error_m = math.dist(
            actual.center_pose_in_world.position_m[:2],
            matched.detection.pose_in_world.position_m[:2],
        )
        # Doğru deliğe bağlandıysa sapma delik yarıçapından çok küçük olmalı;
        # komşuya bağlanmış olsaydı en az bir delik aralığı (70 mm) çıkardı.
        assert error_m < actual.diameter_m / 2.0, (
            f"{matched.model.name} was bound to the wrong blob: {error_m * 1000:.2f} mm"
        )


def test_fitted_position_better_than_raw_detection(cell, part_cfg: dict, vision_cfg: dict) -> None:
    """sqrt(n) kazancı gerçek görüntüde de görünüyor mu.

    Ölçülen: ham 0.078 mm ort / 0.297 mm en kötü, oturtulmuş 0.033 / 0.101 mm.
    Tek bir deliğin gürültüsü yerine bütün deliklerin ortalaması kullanılıyor.
    """
    from common import part_model
    from kinematics import frames
    from vision import matcher

    model = part_model.load(part_cfg)
    top_surface_z_in_part = model.body_size_m[2] / 2.0

    raw_total = fitted_total = 0.0
    counter = 0
    for _ in range(3):
        part_scene, detections = _find(cell)
        pose_fit = matcher.fit_pose(detections, model, vision_cfg)
        assert pose_fit.valid

        truths = {hole.name: hole for hole in part_scene.holes()}
        for matched in pose_fit.matches:
            true_xy = truths[matched.model.name].center_pose_in_world.position_m[:2]
            wrapped = frames.compose(
                pose_fit.part_pose_in_world,
                Pose(
                    position_m=(*matched.model.center_xy_in_part_m, top_surface_z_in_part),
                    orientation_quat=(0.0, 0.0, 0.0, 1.0),
                ),
            )
            raw_total += math.dist(true_xy, matched.detection.pose_in_world.position_m[:2])
            fitted_total += math.dist(true_xy, wrapped.position_m[:2])
            counter += 1

    assert fitted_total < raw_total, (
        f"the fit did not improve: raw {raw_total / counter * 1000:.4f} mm, fitted "
        f"{fitted_total / counter * 1000:.4f} mm"
    )


def test_pin_hole_not_in_target_list(cell, part_cfg: dict, vision_cfg: dict) -> None:
    """Uçtan uca: gerçek görüntüde pim deliği boş bulunuyor ama hedef olmuyor."""
    from common import part_model
    from skills import targets
    from vision import matcher

    model = part_model.load(part_cfg)
    part_scene, detections = _find(cell)
    pose_fit = matcher.fit_pose(detections, model, vision_cfg)
    items_list = targets.select(pose_fit, model, vision_cfg)

    assert items_list.valid
    pin_names = {hole.name for hole in model.holes if not hole.target}
    assert pin_names, "the recipe has no non-target hole; the test is meaningless"
    assert not (pin_names & {target.model_name for target in items_list.targets})

    # Pim deliği görüntüde BULUNMUŞ olmalı — atlanmasının sebebi tipi, kaçırılmış
    # olması değil. İkisi karışırsa dedektör bozulduğunda test yine yeşil kalır.
    skipped_items = {skipped.model_name: skipped.reason for skipped in items_list.skipped_items}
    for name in pin_names:
        assert skipped_items.get(name) == targets.REASON_KIND_NOT_TARGET

    # Dolu delikler de hedef değildir.
    filled_names = {
        hole.name for hole in part_scene.holes() if hole.state == STATE_FILLED
    }
    assert not (filled_names & {target.model_name for target in items_list.targets})
    assert items_list.targets, "no target left; the test is meaningless"


# --- ayar şeması: parca.* / simulasyon.* ayrımı (Faz B, B0) ---------------
#
# Bu testler render etmez, saniyenin altında koşarlar. Koruduğu şey bir sayı
# değil bir SINIR: parça tarifi ikiye ayrıldı ve ayrımın kod tarafında da
# tutulması gerekiyor.


def test_work_surface_matches_table_top(cell_cfg: dict) -> None:
    """Çalışma yüzeyi yüksekliği masa kutusunun üst yüzeyiyle aynı olmalı.

    Bu sayı iki yerde duruyor: bir kez açık değer olarak, bir kez de masa
    kutusunun geometrisinden türeyerek. Kaçınılmaz, çünkü masa sahnenin
    mobilyası, yüzey yüksekliği ise dedektörün ışını kestiği düzlem.

    Ayrışırlarsa hiçbir şey PATLAMAZ: dedektör yanlış düzlemle keser ve bütün
    delik konumları sessizce kayar. Eğik bakışta kayma yüzey hatasıyla doğru
    orantılıdır — 1 cm'lik masa yüksekliği hatası, 40 derece geliş açısında
    ~8 mm konum hatası demektir, yani 3.0 mm'lik bütçenin iki katı.
    """
    tables = [
        box
        for box in settings.get(cell_cfg, "cell.boxes")
        if settings.get(box, "name") == "table"
    ]
    assert len(tables) == 1, "the cell is expected to have exactly one 'table' box"

    table_surface = tables[0]
    table_top_surface = (
        float(settings.get(table_surface, "pose_in_world.position_m")[2])
        + float(settings.get(table_surface, "size_m")[2]) / 2.0
    )
    declared = float(settings.get(cell_cfg, "cell.work_surface_height_m"))

    assert table_top_surface == pytest.approx(declared, abs=1e-9), (
        f"table top is at {table_top_surface} m but cell.work_surface_height_m is {declared} m"
    )


def _read_setting_keys(file_path: pathlib.Path) -> set[str]:
    """Bir modülün ayarlar.al / ayarlar.varsa ile okuduğu anahtarları toplar.

    Kaynak metinde düz arama yapmak yetmez: yorumlar ve docstring'ler de
    anahtar adı geçirir. Sözdizimi ağacında yalnız gerçek çağrılara bakılır.
    """
    tree = ast.parse(file_path.read_text(encoding="utf-8"))
    keys_list: set[str] = set()
    for node in ast.walk(tree):
        if not isinstance(node, ast.Call):
            continue
        function = node.func
        if not isinstance(function, ast.Attribute) or function.attr not in ("get", "if_present"):
            continue
        if len(node.args) < 2:
            continue
        path_node = node.args[1]
        if isinstance(path_node, ast.Constant) and isinstance(path_node.value, str):
            keys_list.add(path_node.value)
    return keys_list


def test_vision_layer_ignores_simulation_settings(part_cfg: dict) -> None:
    """Dedektör parça tarifinin simulasyon.* bölümünü OKUMAMALI.

    PROJE.md §3'ün mimari ölçütü: aynı uygulama kodu simülasyonda ve gerçek
    kolda çalışır. Görüntü katmanı renk, kütle, yerleşim tohumu ya da hangi
    deliğin dolu olduğu gibi bir sim verisine dayanırsa o ölçüt çöker —
    gerçek hücrede o anahtarların karşılığı YOKTUR.

    Kaçak bir okuma çalışma anında hata VERMEZ: simülasyonda anahtar
    mevcuttur, test yeşil kalır, gerçek hücrede ilk koşuda AyarHatasi ile
    düşer. O yüzden kontrol koşuya değil kaynağa bakar.
    """
    vision_root = pathlib.Path(__file__).resolve().parent.parent / "vision"
    for source in sorted(vision_root.glob("*.py")):
        leaks = {
            key
            for key in _read_setting_keys(source)
            if key.startswith("simulation.")
        }
        assert not leaks, (
            f"{source.name} reads the simulation.* section of the part recipe ({sorted(leaks)}); "
            "that section has no "
            "counterpart on a real cell"
        )


def test_sim_fields_split_from_physical_section(part_cfg: dict) -> None:
    """Sim'e ait anahtarlar simulasyon.* altında, parca.* altında değil.

    Ayrımın diğer yarısı. Biri parca.* altına geri sızarsa öğretme modu
    (app/teach.py) onu dolduramaz: operatör kumpasla renk ölçemez, hangi
    deliğin dolu olduğunu da önceden bilemez — o bilgi görüntüden gelir.
    """
    for key in (
        "body.color_rgba",
        "body.mass_kg",
        "holes.color_rgba",
        "holes.filled_color_rgba",
        "holes.filled_ones",
        "placement.seed",
    ):
        assert settings.if_present(part_cfg, f"simulation.{key}") is not None, (
            f"simulation.{key} is not in the recipe file"
        )
        assert settings.if_present(part_cfg, f"part.{key}") is None, (
            f"part.{key} is still in the physical section; it must move under simulation.*"
        )

    # Ters yön: fiziksel ölçüler parca.* altında KALMALI. Dedektör bunları
    # okuyor (delik capi, derinligi, vida basi cikintisi) ve gerçek hücrede
    # hepsinin kumpasla ölçülen bir karşılığı var.
    for key in (
        "body.size_m",
        "holes.diameter_m",
        "holes.depth_m",
        "holes.filled_protrusion_m",
    ):
        assert settings.if_present(part_cfg, f"part.{key}") is not None, (
            f"part.{key} is gone; the physical dimension must stay in the recipe"
        )

    # Çalışma yüzeyi parçanın değil hücrenin bilgisidir; tarifte durmamalı.
    assert settings.if_present(part_cfg, "part.placement.surface_height_m") is None, (
        "surface height is in the part recipe; it belongs in the cell settings"
    )


def _code_directories() -> list[pathlib.Path]:
    """Ayar okuyan bütün üretim paketleri. tests/ ve .venv hariç."""
    root = pathlib.Path(__file__).resolve().parent.parent
    return [
        root / name
        for name in (
            "app",
            "ui",
            "common",
            "driver",
            "kinematics",
            "sim",
            "vision",
            "skills",
        )
    ]


def _leaf_keys(node, prefix: str = ""):
    """Bir ayar sözlüğündeki bütün yaprakları noktalı yol olarak verir."""
    if isinstance(node, dict) and node:
        for name, lower in node.items():
            yield from _leaf_keys(lower, f"{prefix}.{name}" if prefix else str(name))
    else:
        yield prefix


def _is_path_segment(read_values: tuple[str, ...], key: tuple[str, ...]) -> bool:
    """Okunan yol, anahtar yolunun kesintisiz bir dilimi mi."""
    if not read_values or len(read_values) > len(key):
        return False
    return any(
        key[start_index : start_index + len(read_values)] == read_values
        for start_index in range(len(key) - len(read_values) + 1)
    )


def test_every_vision_setting_is_read_by_code() -> None:
    """config/vision.yaml'daki HER anahtarın kodda bir okuyucusu olmalı.

    Şema denetiminin ters yönü. Diğer testler "kod olmayan ayarı okumasın"
    diyor; bu "ayar okunmayan davranışı ANLATMASIN" diyor.

    İhlal sessizdir ve yalan söyler: 2026-09-08'e kadar iki ölü ayar vardı —
    `detector.plate.thresholding` ve `dedektor.delik.dairesellik_bildir`. İkisi de
    gerekçeli yorumlarıyla dosyada duruyordu, ikisini de kod hiç okumuyordu.
    Değerini değiştiren biri davranışın değişmesini bekler, hiçbir şey olmaz.
    docs/CODING_RULES.md'nin "kodda sabit sayı olmaz" kuralının tersten ihlalidir:
    sayı ayarda, davranış kodda sabit.

    EŞLEŞME PARÇA YOLA BAKAR, tam yola değil: okunan yol, anahtarın
    parçalarının kesintisiz bir dilimiyse anahtar okunmuş sayılır. İki meşru
    kalıp bunu gerektiriyor ve ikisi de gerçekten var:

      - alt sözlük okuma: eşleştirici kendi bölümünü alıp içinden
        "max_residual_m" diyor — okunan yol anahtarın SONU.
      - alt ağaç okuma: `teaching.hole_kinds` bütün katalog olarak tek
        seferde okunuyor, altındaki her tip ve alanı onunla birlikte
        tüketiliyor — okunan yol anahtarın BAŞI.

    Tam yol aransaydı ikisi de yanlış alarm üretirdi.
    """
    vision_path = (
        pathlib.Path(__file__).resolve().parent.parent / "config" / "vision.yaml"
    )
    keys_list = sorted(_leaf_keys(settings.load("vision.yaml")))
    assert keys_list, "vision.yaml read as empty; the test is meaningless"

    read_values: set[str] = set()
    for folder in _code_directories():
        for source in sorted(folder.rglob("*.py")):
            read_values |= _read_setting_keys(source)

    read_parts = [tuple(reading.split(".")) for reading in read_values]
    dead_keys = [
        key
        for key in keys_list
        if not any(
            _is_path_segment(pieces, tuple(key.split(".")))
            for pieces in read_parts
        )
    ]
    assert not dead_keys, (
        f"the code never reads these keys in {vision_path.name}: {dead_keys}. Read them or delete "
        "them; a setting with "
        "no effect is misleading."
    )


def test_unknown_thresholding_method_rejected(
    vision_cfg: dict, part_cfg: dict, cell_cfg: dict
) -> None:
    """esikleme ayarı gerçekten okunuyor: bilinmeyen değer hata verir.

    Ayarın ölü olmadığının kanıtı budur. Sessizce Otsu'ya düşseydi ayar
    yeniden yalan söylemeye başlardı ve yukarıdaki şema testi bunu
    yakalayamazdı — orada 'okunuyor mu' sorulur, 'sonucu var mı' değil.
    """
    distorted = copy.deepcopy(vision_cfg)
    distorted["detector"]["plate"]["thresholding"] = "adaptive"
    with pytest.raises(DetectorError):
        factory.make_detector(distorted, part_cfg, cell_cfg)
