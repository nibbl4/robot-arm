"""Öğretme modunun testleri (PROJE.md §2 madde 8, Faz B).

Testler RENDER ETMEZ: vision/teaching.py saf bir modüldür, tespit listesi
tüketir ve tarif üretir. Simülatör açılmadığı için takım saniyenin altında
koşar. Uçtan uca doğrulama app/teach.py --measure'nin işidir.

Korunan şey bir sayı değil bir AYRIM: sistem konumları ölçer, operatör
plaka ölçüsünü, delik çapını ve delik tipini beyan eder. Ayrım karışırsa
sistem ölçemediği bir şeye sayı vermeye başlar.
"""

from __future__ import annotations

import math

import pytest
import yaml

from common import part_model
from driver.base import Pose
from vision import teaching
from vision.detector import KIND_HOLE, KIND_PART, Detection

# BU DOSYA AĞIR: PyBullet bağlantısı kuruyor ve/veya kare render ediyor
# (Faz 18 PR 6g). `pytest -m "not agir"` ile dışarıda bırakılabilir.
pytestmark = pytest.mark.heavy



# Eşleştiricinin kullandığı sayının aynısı (config/vision.yaml).
_MAX_RESIDUAL_M = 0.003


def _hole_detection(x: float, y: float, diameter_m: float = 0.012) -> Detection:
    return Detection(
        kind=KIND_HOLE,
        pose_in_world=Pose(position_m=(x, y, 0.306), orientation_quat=(0.0, 0.0, 0.0, 1.0)),
        confidence=0.9,
        attributes={"status": "empty", "diameter_m": diameter_m},
    )


def _plate_detection(x: float = 0.0, y: float = 0.0, yaw: float = 0.0) -> Detection:
    return Detection(
        kind=KIND_PART,
        pose_in_world=Pose.from_rpy([x, y, 0.306], [0.0, 0.0, yaw]),
        confidence=1.0,
        attributes={"long_edge_m": 0.24},
    )


def _declaration(kind_assignments: dict | None = None) -> dict:
    return {
        "size_m": [0.24, 0.16, 0.006],
        "diameter_m": 0.012,
        "depth_m": 0.004,
        "filled_protrusion_m": 0.002,
        "default_kind": "screw",
        "yaw_range_rad": [-0.5, 0.5],
        "kind_assignments": kind_assignments or {},
        "kinds": {
            "screw": {"target": True},
            "pin": {"target": False},
            "through": {"target": False},
        },
    }


# --- plaka çerçevesine indirme -------------------------------------------


def test_holes_reduced_to_plate_frame() -> None:
    """Dünya koordinatı parçaya sabit koordinata çevrilir.

    Tarife girecek olan, parça masada nerede durursa dursun aynı kalan
    sayıdır. Plaka 0.5 m öteye kaydırılınca delik konumları DEĞİŞMEMELİ.
    """
    hole_in_world = (0.55, 0.02)
    reduced = teaching.to_plate_frame(
        [_plate_detection(x=0.50, y=0.0), _hole_detection(*hole_in_world)]
    )
    assert reduced is not None
    _, points = reduced

    assert len(points) == 1
    assert points[0][0] == pytest.approx(0.05, abs=1e-9)
    assert points[0][1] == pytest.approx(0.02, abs=1e-9)


def test_rotated_plate_same_local_position() -> None:
    """Plaka döndüğünde de aynı delik aynı yerel koordinatı vermeli."""
    yaw = 0.4
    local_x, local_y = 0.07, -0.04
    world_x = 0.50 + local_x * math.cos(yaw) - local_y * math.sin(yaw)
    world_y = 0.00 + local_x * math.sin(yaw) + local_y * math.cos(yaw)

    reduced = teaching.to_plate_frame(
        [_plate_detection(x=0.50, y=0.0, yaw=yaw), _hole_detection(world_x, world_y)]
    )
    assert reduced is not None
    _, points = reduced
    assert points[0][0] == pytest.approx(local_x, abs=1e-6)
    assert points[0][1] == pytest.approx(local_y, abs=1e-6)


def test_without_plate_hole_position_meaningless() -> None:
    """Çapa noktası olmadan delik konumları hiçbir şey ifade etmez."""
    assert teaching.to_plate_frame([_hole_detection(0.55, 0.02)]) is None


# --- turların birleştirilmesi --------------------------------------------


def test_rounds_averaged_and_spread_reported() -> None:
    """Konum turların ortalamasıdır; saçılma ayrıca raporlanır.

    Saçılmanın bildirilmesi şart: ortalama almak gürültüyü GİZLER. Titreşim
    ya da kayan parça yalnız saçılmada görünür.
    """
    rounds = [
        [(0.070, -0.040, 0.012)],
        [(0.072, -0.040, 0.012)],
        [(0.068, -0.040, 0.012)],
    ]
    result = teaching.merge(rounds, _MAX_RESIDUAL_M, 0.8)

    assert result.valid
    assert len(result.holes) == 1
    hole = result.holes[0]
    assert hole.center_xy_in_part_m[0] == pytest.approx(0.070, abs=1e-9)
    assert hole.sightings == 3
    # İki tur ±2 mm sapmış, biri tam ortada: RMS = sqrt(2/3)*2 mm
    assert hole.spread_m == pytest.approx(0.002 * math.sqrt(2.0 / 3.0), abs=1e-9)
    assert hole.worst_error_m == pytest.approx(0.002, abs=1e-9)


def test_ghost_blob_rejected() -> None:
    """Turların çoğunda görülmeyen küme tarife GİRMEZ.

    Tek karede beliren bir yansıma ya da gölge de küme kurar. Bu eleme
    olmadan öğretilen tarife hayalet delik girer ve kol boşluğa iner —
    üretimde parçayı bozan, sapma ölçüsünde ise HİÇ görünmeyen bir hata.
    """
    actual = (0.070, -0.040, 0.012)
    rounds = [[actual] for _ in range(10)]
    rounds[0].append((0.0, 0.0, 0.012))  # yalnız bir turda görülen leke

    result = teaching.merge(rounds, _MAX_RESIDUAL_M, 0.8)

    assert result.valid
    assert [hole.center_xy_in_part_m[0] for hole in result.holes] == [
        pytest.approx(0.070, abs=1e-9)
    ]
    assert result.rejected_clusters == 1


def test_neighbour_hole_not_merged_into_cluster() -> None:
    """Eşleme eşiği delik yarıçapından küçük: komşuya kaymaz."""
    rounds = [[(0.0, 0.0, 0.012), (0.070, 0.0, 0.012)] for _ in range(4)]
    result = teaching.merge(rounds, _MAX_RESIDUAL_M, 0.8)
    assert len(result.holes) == 2


def test_ordering_deterministic_despite_noise() -> None:
    """Adlar deliklerin gerçek dizilişini yansıtmalı, gürültünün sırasını değil.

    REGRESYON: ham (y, x) sıralaması bunu sağlamıyordu. Aynı satırdaki
    deliklerin y'leri ölçüm gürültüsü yüzünden birbirine eşit çıkmıyor
    (-0.040024 / -0.039998 / -0.039968 m — gerçek koşudan alınmış değerler),
    dolayısıyla karşılaştırma ilk alanda bitiyor ve x hiç devreye girmiyordu.
    Sonuç: aynı plaka iki kez öğretildiğinde farklı adlar çıkabiliyordu ve ad
    eşleştirme kimliğidir.
    """
    rounds = [
        [
            (0.070047, -0.039998, 0.012),
            (-0.069983, -0.040024, 0.012),
            (-0.000037, -0.039968, 0.012),
            (0.069832, 0.039924, 0.012),
            (-0.069975, 0.040020, 0.012),
            (0.000050, 0.040057, 0.012),
        ]
        for _ in range(4)
    ]
    result = teaching.merge(rounds, _MAX_RESIDUAL_M, 0.8)

    assert result.valid
    x_order = [hole.center_xy_in_part_m[0] for hole in result.holes]
    y_order = [hole.center_xy_in_part_m[1] for hole in result.holes]

    # Önce alt satır (y<0), sonra üst satır; her satırda x artan.
    assert all(y < 0 for y in y_order[:3]) and all(y > 0 for y in y_order[3:])
    assert x_order[:3] == sorted(x_order[:3])
    assert x_order[3:] == sorted(x_order[3:])


def test_teaching_without_rounds_rejected() -> None:
    result = teaching.merge([], _MAX_RESIDUAL_M, 0.8)
    assert not result.valid
    assert result.reason == teaching.REASON_TOO_FEW_ROUNDS


# --- yaw kontrolü ---------------------------------------------------------


def test_plate_outside_yaw_range_rejected() -> None:
    """Plaka beyan edilen besleme yönünde durmuyorsa öğretme reddedilir.

    Ters duran plakadan ölçülen liste kendi içinde TUTARLIDIR ve hiçbir yerde
    hataya yol açmaz — yalnızca parçanın gerçeğine göre 180° dönüktür ve her
    koşuda kimlikler ters atanır. Sessizce yanlış olan bu tür şeyler için
    kontrol öğretme anında yapılmalı.
    """
    assert teaching.yaw_accepted(_plate_detection(yaw=0.2).pose_in_world, [-0.5, 0.5])
    assert not teaching.yaw_accepted(_plate_detection(yaw=1.4).pose_in_world, [-0.5, 0.5])


def test_unknown_feed_direction_skips_yaw_check() -> None:
    """Aralık null ise kontrol yapılmaz; belirsizliği eşleştirici raporlar."""
    assert teaching.yaw_accepted(_plate_detection(yaw=2.5).pose_in_world, None)


# --- tarife çevirme: ölçülen ile beyan edilen ----------------------------


def _sample_result() -> teaching.TeachingResult:
    rounds = [
        [
            (-0.070, -0.040, 0.012),
            (0.000, -0.040, 0.012),
            (0.070, -0.040, 0.012),
            (-0.070, 0.040, 0.012),
            (0.000, 0.040, 0.012),
            (0.070, 0.040, 0.012),
        ]
        for _ in range(4)
    ]
    return teaching.merge(rounds, _MAX_RESIDUAL_M, 0.8)


def test_recipe_has_explicit_list_not_grid() -> None:
    """Konumlar ÖLÇÜLDÜ, ızgaradan türetilmedi — biçim bunu göstermeli."""
    recipe = teaching.to_recipe(
        "plate_v2", _sample_result(), _declaration(), _declaration()["kinds"]
    )
    holes = recipe["part"]["holes"]

    assert holes["grid"] is None
    assert len(holes["extra_holes"]) == 6
    assert holes["special_kinds"] == []


def test_declared_kind_carried_into_recipe() -> None:
    """Tip operatörden gelir; sistem onu ölçemez (pim ile vida optik olarak aynı)."""
    declaration = _declaration({"hole_0": "pin", "hole_4": "through"})
    recipe = teaching.to_recipe("plate_v2", _sample_result(), declaration, declaration["kinds"])

    kinds = {
        hole["name"]: hole["kind"] for hole in recipe["part"]["holes"]["extra_holes"]
    }
    assert kinds["hole_0"] == "pin"
    assert kinds["hole_4"] == "through"
    assert kinds["hole_1"] == "screw", "an unassigned hole should get the default type"


def test_name_unchanged_when_kind_changes() -> None:
    """Ad kimliktir, tipi taşımaz.

    Ad tipi taşısaydı operatör bir deliği pim diye işaretlediğinde adı da
    değişirdi ve kimlik kırılırdı — üstelik tipin beyan edildiği bayrak
    (--kind <ad>=<tip>) o adı kullanıyor.
    """
    result = _sample_result()
    without_kind = teaching.to_recipe("p", result, _declaration(), _declaration()["kinds"])
    declaration = _declaration({"hole_0": "pin"})
    with_kind = teaching.to_recipe("p", result, declaration, declaration["kinds"])

    def names(recipe):
        return [d["name"] for d in recipe["part"]["holes"]["extra_holes"]]
    assert names(without_kind) == names(with_kind)
    assert all(not name.startswith("screw") for name in names(with_kind))


def test_recipe_has_no_simulation_section() -> None:
    """Öğretme gerçek bir parçayı ölçer, sahne süslemesi üretmez.

    Renk, kütle ve hangi deliğin dolu olduğu simülasyona aittir (Faz B, B0)
    ve operatörün kumpasla ölçebileceği şeyler değildir.
    """
    recipe = teaching.to_recipe(
        "plate_v2", _sample_result(), _declaration(), _declaration()["kinds"]
    )
    assert "simulation" not in recipe


def test_recipe_without_sim_section_can_be_scene_part(cell_cfg) -> None:
    """Öğretilen tarif, ELLE DÜZENLENMEDEN sahnenin parçası olabilmeli.

    Yukarıdaki testin diğer yarısı ve Faz 17'nin "panelden tek tuşla aç"
    maddesinin ön koşulu. Bölüm tarifte yok — doğrusu da bu — ama sim/scene.py
    onu 2026-09-08'e kadar ZORUNLU okuyordu: altı alanın (gövde rengi, kütle,
    delik renkleri, gezinme aralıkları) altısı da AyarHatasi veriyordu.
    Operatörün YAML açıp renk yazması gerekiyordu; §2 madde 8'in
    "programcılık bilmeyen operatör" şartıyla çelişen tek somut engel buydu.

    DİKKAT — bu kusur `--part` ile GÖRÜNMEZ: o bayrak yalnız dedektörün
    oturttuğu MODELİ değiştirir, sahnenin parçasını değil. Sahne parçasını
    cell.part.definition_file belirler ve kusur ancak orada ortaya çıkar.
    Test o yüzden sahneyi doğrudan kurar.
    """
    from common import factory, settings
    from sim.scene import PartScene

    recipe = teaching.to_recipe(
        "plate_v2", _sample_result(), _declaration(), _declaration()["kinds"]
    )
    assert "simulation" not in recipe, "precondition: the recipe has no scene decoration"

    arm = factory.make_robot_driver(settings.load("robot.yaml"), cell_cfg)
    arm.connect()
    try:
        scene = PartScene(recipe, cell_cfg, arm.client())
        pose = scene.place()
    finally:
        arm.disconnect()

    # Parça masanın üstünde ve delikleri modelden geldiği gibi duruyor.
    assert pose.position_m[2] == pytest.approx(
        float(settings.get(cell_cfg, "cell.work_surface_height_m"))
        + float(settings.get(recipe, "part.body.size_m")[2]) / 2.0,
        abs=1e-9,
    )
    assert len(scene.holes()) == len(settings.get(recipe, "part.holes.extra_holes"))


def test_recipe_sim_section_beats_cell_default(cell_cfg) -> None:
    """Varsayılanlar yalnız BOŞLUĞU doldurur, mevcut değeri ezmez.

    Ters olsaydı plaka_kucuk gibi kendi renk ve gezinme zarfını ölçmüş
    tarifler sessizce hücrenin varsayılanına düşerdi ve §3'ün bütün ölçümleri
    tek bir noktada yapılmış olurdu — sapma sahte biçimde küçülürdü.
    """
    from common import factory, settings
    from sim.scene import PartScene

    part_cfg = settings.load(settings.get(cell_cfg, "cell.part.definition_file"))

    default_x = settings.get(
        cell_cfg, "cell.part.simulation_defaults.placement.random.x_range_m"
    )
    recipe_x = settings.get(part_cfg, "simulation.placement.random.x_range_m")
    assert list(recipe_x) != list(default_x), "the test is meaningless: the two ranges are equal"

    arm = factory.make_robot_driver(settings.load("robot.yaml"), cell_cfg)
    arm.connect()
    try:
        scene = PartScene(part_cfg, cell_cfg, arm.client())
        poses = [scene.place().position_m[0] for _ in range(5)]
    finally:
        arm.disconnect()

    assert min(poses) >= float(recipe_x[0]) and max(poses) <= float(recipe_x[1])
    assert len(set(poses)) > 1, "the recipe envelope was ignored; the part is at a single point"


def test_written_recipe_can_be_read_back(tmp_path) -> None:
    """GİDİŞ-DÖNÜŞ: üretilen tarif mevcut hattan değişiklik olmadan geçmeli.

    Öğretme modunun bütün değeri buna bağlı. Tarif okunamıyorsa öğretme bir
    dosya üretmiş ama sistem onu kullanamıyor demektir.
    """
    declaration = _declaration({"hole_0": "pin"})
    recipe = teaching.to_recipe("plate_v2", _sample_result(), declaration, declaration["kinds"])

    file = tmp_path / "plate_v2.yaml"
    file.write_text(yaml.safe_dump(recipe, allow_unicode=True), encoding="utf-8")
    back_pose = yaml.safe_load(file.read_text(encoding="utf-8"))

    model = part_model.load(back_pose)

    assert model.name == "plate_v2"
    assert len(model.holes) == 6
    # Izgarasız tarifte satır/sütun yoktur; eşleştirici zaten onlara bakmaz.
    assert all(hole.row is None and hole.col is None for hole in model.holes)
    # Beyan edilen pim hedef değildir; kol oraya gitmez.
    assert model.hole("hole_0").kind == "pin"
    assert not model.hole("hole_0").target
    assert len(model.target_holes()) == 5


def test_clustering_independent_of_measurement_order() -> None:
    """Aynı ölçümler farklı sırayla gelince aynı kümelenmeli.

    REGRESYON: kümeleme eşiği önce kümenin KAYAN ORTALAMASINA göre
    uygulanıyordu, yani kabul yarıçapı üyeler katıldıkça kayıyordu. Tek bir
    delik, ölçümlerin geliş sırasına göre birden çok kümeye bölünebiliyordu —
    tarifte hayalet delik ya da eksik delik demek.

    Ölçümler gerçek çalışma bölgesinden: app/teach.py --measure koşusunda
    saçılma 0.084 mm ölçüldü, eşik ise 3 mm.
    """
    measurements = [
        (0.070000, -0.040000, 0.012),
        (0.070084, -0.039950, 0.012),
        (0.069930, -0.040061, 0.012),
        (0.070045, -0.039972, 0.012),
    ]

    for order in ([0, 1, 2, 3], [3, 1, 0, 2], [2, 3, 1, 0], [1, 0, 3, 2]):
        rounds = [[measurements[idx]] for idx in order]
        result = teaching.merge(rounds, _MAX_RESIDUAL_M, 0.8)

        assert result.valid, f"order {order} broke teaching"
        assert len(result.holes) == 1, (
            f"order {order}: a single hole was split into {len(result.holes)} clusters"
        )
        assert result.holes[0].sightings == 4


def test_clustering_may_split_near_spread_threshold() -> None:
    """Kümelemenin SINIRI: saçılma eşiğin yarısını aşarsa sıra önemli olur.

    Bu bir kusur değil, tek geçişli kümelemenin matematiksel sınırı: iki
    ölçüm birbirinden eşikten uzaksa hiçbir sıralama onları aynı deliğe
    koyamaz. 0.072 ile 0.068 arası 4 mm, eşik 3 mm — çapa hangisi olursa
    olsun diğeri dışarıda kalır.

    Test bunu YAKALAMAK için değil, sınırın nerede olduğunu YAZILI tutmak
    için var: config/vision.yaml'daki max_spread_mm eşiği bu yüzden
    matcher.max_residual_m'nin yarısından küçük tutulmalıdır. Gerçek
    saçılma 0.084 mm ölçüldü, yani bu bölgeye hiç girilmiyor.
    """
    measurements = [(0.072, -0.040, 0.012), (0.070, -0.040, 0.012), (0.068, -0.040, 0.012)]
    cluster_counts = set()

    for order in ([0, 1, 2], [1, 0, 2], [2, 1, 0]):
        result = teaching.merge(
            [[measurements[idx]] for idx in order], _MAX_RESIDUAL_M, 0.0
        )
        cluster_counts.add(len(result.holes))

    assert len(cluster_counts) > 1, (
        "while the spread exceeds the threshold, clustering should depend on order; if it does "
        "not, the limit this test relies on has changed"
    )


# --- araç: uçtan uca öğretme (render eder, bir kez koşar) ----------------
#
# tests/test_calibration.py'nin kalıbı: pahalı koşu module-scope bir
# fixture'da bir kez yapılır, testler sonucu paylaşır. Kare sayısı ayardan
# DÜŞÜRÜLÜR — asıl koşu app/teach.py'nin işi, buradaki amaç aracın
# bozulmadığını görmek.


@pytest.fixture(scope="module")
def teaching_run(robot_cfg, cell_cfg):
    import copy

    from app import teach as teach_tool
    from common import factory, settings

    # robot_cfg/hucre_cfg tests/conftest.py'den (Faz 18 PR 6g).
    vision_cfg = copy.deepcopy(settings.load("vision.yaml"))
    # Testte poz başına 2 kare: 3 tarama pozu × 2 = 6 tur. Render pahalıdır
    # (~0.65 s/kare) ve buradaki soru "araç çalışıyor mu", "ne kadar iyi" değil.
    vision_cfg["teaching"]["frames_per_pose"] = 2

    # Operatörün kumpasla beyan ettiği sayılar. HÜCREDEKİ parçadan okunur,
    # elle yazılmaz: sahneye hangi plaka konduysa operatör onu ölçer. Elle
    # yazıldığında ikisi sessizce ayrışıyordu — Faz 8'de hücre plaka_kucuk'e
    # geçti, buradaki beyan 0.24x0.16'da kaldı ve öğretme plakayı hiç
    # bulamadı ("plaka_bulunamadi", 0 tur).
    part_in_scene = settings.load(settings.get(cell_cfg, "cell.part.definition_file"))
    declaration = {
        "size_m": list(settings.get(part_in_scene, "part.body.size_m")),
        "diameter_m": float(settings.get(part_in_scene, "part.holes.diameter_m")),
        "depth_m": float(settings.get(part_in_scene, "part.holes.depth_m")),
        "filled_protrusion_m": float(
            settings.get(part_in_scene, "part.holes.filled_protrusion_m")
        ),
        "default_kind": "screw",
        "yaw_range_rad": list(
            settings.get(part_in_scene, "part.orientation_prior.yaw_range_rad")
        ),
        "kind_assignments": {"hole_0": "pin"},
        "kinds": {
            "screw": {"target": True},
            "pin": {"target": False},
            "through": {"target": False},
        },
    }

    arm = factory.make_robot_driver(robot_cfg, cell_cfg)
    arm.connect()
    camera = factory.make_camera(cell_cfg, arm)
    camera.connect()
    detector = factory.make_detector(
        vision_cfg, teach_tool._temporary_recipe(declaration), cell_cfg
    )
    part_scene = factory.make_part_scene(cell_cfg, arm)
    part_scene.place()

    try:
        rounds, plate_poses = teach_tool._collect_rounds(
            arm, camera, detector, robot_cfg, cell_cfg, vision_cfg
        )
    finally:
        camera.disconnect()
        arm.disconnect()

    result = teaching.merge(
        rounds,
        max_residual_m=_MAX_RESIDUAL_M,
        min_sighting_ratio=float(vision_cfg["teaching"]["min_sighting_ratio"]),
    )
    yield {
        "result": result,
        "declaration": declaration,
        "plate_poses": plate_poses,
        "true_holes": part_scene.holes(),
    }


def test_tool_finds_all_scene_holes(teaching_run) -> None:
    result = teaching_run["result"]
    assert result.valid, result.reason
    assert len(result.holes) == len(teaching_run["true_holes"])
    assert result.rejected_clusters == 0, "a phantom blob formed a cluster"


def test_taught_positions_close_to_truth(teaching_run) -> None:
    """Öğretmenin DOĞRULUĞU — simülasyonda gerçek biliniyor, ona karşı ölçülür.

    Eşik ölçülenin birkaç katıdır; görevi "öğretme iyi mi" demek değil,
    BOZULMAYI yakalamaktır. Ölçüm günlüğü (12 tur, app/teach.py --measure):
    ortalama 0.070 mm, en kötü 0.185 mm. Bütçe 3.0 mm (PROJE.md §3).
    """
    result = teaching_run["result"]
    truths = [
        hole.center_pose_in_part.position_m[:2]
        for hole in teaching_run["true_holes"]
    ]

    errors_mm = []
    for measured in result.holes:
        nearest = min(
            math.dist(measured.center_xy_in_part_m, actual) for actual in truths
        )
        errors_mm.append(nearest * 1000.0)

    # Sınırlar ayardan; ölçülen 0.070 ort / 0.185 en kötü (config/regression.yaml).
    from common import settings as _settings

    _reg = _settings.load("regression.yaml")
    worst_limit = float(_settings.get(_reg, "teaching.max_worst_error_mm"))
    mean_limit = float(_settings.get(_reg, "teaching.max_mean_error_mm"))

    assert max(errors_mm) < worst_limit, (
        f"worst error {max(errors_mm):.4f} mm, limit {worst_limit} mm"
    )
    assert sum(errors_mm) / len(errors_mm) < mean_limit


def test_tool_keeps_spread_below_threshold(teaching_run) -> None:
    """Ölçülen 0.084 mm; eşik config/vision.yaml'da 0.5 mm."""
    from common import settings

    limit_mm = float(
        settings.get(settings.load("vision.yaml"), "teaching.thresholds.max_spread_mm")
    )
    assert teaching_run["result"].max_spread_m * 1000.0 < limit_mm


def test_tool_output_passes_pipeline(teaching_run, tmp_path) -> None:
    """Öğretilen tarif mevcut hattan değişiklik olmadan geçmeli.

    Öğretme modunun bütün değeri buna bağlı: dosya üretilmiş ama sistem onu
    kullanamıyorsa iş bitmemiştir.
    """
    from app import teach as teach_tool

    declaration = teaching_run["declaration"]
    recipe = teaching.to_recipe(
        "plate_tool", teaching_run["result"], declaration, declaration["kinds"]
    )
    file = tmp_path / "plate_tool.yaml"
    teach_tool._write_recipe(file, recipe, teaching_run["result"], declaration)

    back_pose = yaml.safe_load(file.read_text(encoding="utf-8"))
    model = part_model.load(back_pose)

    assert len(model.holes) == len(teaching_run["result"].holes)
    assert not model.hole("hole_0").target, "a declared pin must not be a target"
    # Başlıkta hangi sayının ölçüldüğü, hangisinin beyan olduğu yazmalı.
    text = file.read_text(encoding="utf-8")
    assert "Measured" in text and "Declared" in text


def test_tool_finds_plate_within_yaw_range(teaching_run) -> None:
    """Sahne parçayı beyan edilen besleme yönünde koyar; öğretme onu görmeli."""
    interval = teaching_run["declaration"]["yaw_range_rad"]
    assert teaching_run["plate_poses"]
    assert all(teaching.yaw_accepted(pose, interval) for pose in teaching_run["plate_poses"])


# --- simetri uyarısı (Faz 17, kimlik/simetri) ----------------------------
#
# Simetrik bir örüntüde görüntüde parçanın hangi ucunun ileri baktığını
# söyleyen HİÇBİR ŞEY yoktur. Eşleştirici bunu uydurmaz, belirsiz diye
# raporlar — ama operatör o raporu ancak kol çalışırken görür. Öğretme
# anında sormak bedavadır; sonradan düzeltmek yeniden öğretmektir.


def _hole(name: str, x: float, y: float) -> teaching.MeasuredHole:
    return teaching.MeasuredHole(
        name=name, center_xy_in_part_m=(x, y), sightings=12,
        spread_m=2e-5, worst_error_m=4e-5, measured_diameter_m=0.0133,
    )


def test_grid_pattern_found_symmetric() -> None:
    """2x3 ızgara 180° dönme altında kendisiyle örtüşür — hücredeki plaka."""
    holes = tuple(
        _hole(f"hole_{order}", x, y)
        for order, (x, y) in enumerate(
            (dx, dy) for dy in (-0.020, 0.020) for dx in (-0.035, 0.0, 0.035)
        )
    )
    assert teaching.is_symmetric(holes, _MAX_RESIDUAL_M)


def test_one_hole_breaking_symmetry_is_enough() -> None:
    """Bir delik kaydırılınca örüntü artık kendisiyle örtüşmez.

    Gerçek parçalarda simetriyi kıran şey genelde budur: tek bir işaret
    deliği. Test onun YETTİĞİNİ sabitliyor — yetmeseydi kırıcı delik
    koymanın anlamı kalmazdı.
    """
    holes = (
        _hole("hole_0", -0.035, -0.020),
        _hole("hole_1", 0.0, -0.020),
        _hole("hole_2", 0.035, -0.020),
        _hole("hole_3", -0.035, 0.020),
        _hole("hole_4", 0.0, 0.020),
        _hole("hole_5", 0.020, 0.020),      # kaydırıldı
    )
    assert not teaching.is_symmetric(holes, _MAX_RESIDUAL_M)


def test_tolerance_same_order_as_matcher() -> None:
    """Eşik `max_residual_m` olmalı: eşleştiricinin 'aynı delik' mesafesi.

    Simetri testi daha SIKI olsaydı, eşleştiricinin belirsiz bulacağı bir
    parçayı biz simetrik saymaz ve uyarı hiç çıkmazdı — yani uyarı, asıl
    tehlikeyi kaçırırdı.
    """
    # ÜÇ delikle sınanır, iki delikle DEĞİL: iki noktalı bir küme kendi
    # ağırlık merkezine göre her zaman simetriktir, orada tolerans hiçbir
    # şeyi ayırt edemez (aşağıdaki teste bakınız).
    def _order(shift_m: float):
        return (
            _hole("hole_0", -0.035, 0.0),
            _hole("hole_1", 0.0, 0.0),
            _hole("hole_2", 0.035 - shift_m, 0.0),
        )

    assert teaching.is_symmetric(_order(_MAX_RESIDUAL_M), _MAX_RESIDUAL_M)
    assert not teaching.is_symmetric(_order(_MAX_RESIDUAL_M * 3.0), _MAX_RESIDUAL_M)


def test_two_holes_always_symmetric() -> None:
    """İki noktalı örüntü kendi merkezine göre HER ZAMAN 180° simetriktir.

    Matematiksel bir gerçek, kusur değil — ve sonucu şu: `min_detections`
    2 olduğu için iki delikli bir parça öncelsiz öğretilirse uyarı DAİMA
    çıkar. Doğrusu da budur; iki delikten yönelim çözülemez.
    """
    for second_x in (0.01, 0.035, 0.2):
        holes = (_hole("hole_0", -0.035, 0.0), _hole("hole_1", second_x, 0.0))
        assert teaching.is_symmetric(holes, _MAX_RESIDUAL_M)


def test_single_hole_not_considered_symmetric() -> None:
    """Tek delikte yönelim zaten çözülemez; öğretme `min_holes`te reddedilir."""
    assert not teaching.is_symmetric((_hole("hole_0", 0.0, 0.0),), _MAX_RESIDUAL_M)
    assert not teaching.is_symmetric((), _MAX_RESIDUAL_M)
