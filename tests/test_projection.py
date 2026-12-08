"""Piksel ile dünya koordinatı arasındaki çevrimin testleri.

Buradaki asıl soru şu: sanal kameranın **ürettiği görüntü** ile bizim
**projeksiyon modelimiz** aynı kamerayı mı anlatıyor? İkisi ayrışırsa dedektör
deliği doğru bulur ama yanlış yere gönderir; hata görüntü kodunda aranır ve
haftalar kaybedilir.

Ölçüt milimetredir: sapmalar sayı olarak üretilir, "tuttu galiba" denmez
(PROJE.md §3).
"""

from __future__ import annotations

import copy
import math

import numpy as np
import pybullet as pb
import pytest

from common import factory, settings
from driver.base import Pose, RobotDriver
from vision import projection
from vision.projection import ProjectionError

# BU DOSYA AĞIR: PyBullet bağlantısı kuruyor ve/veya kare render ediyor
# (Faz 18 PR 6g). `pytest -m "not agir"` ile dışarıda bırakılabilir.
pytestmark = pytest.mark.heavy



# Projeksiyon zincirinin kendi içindeki tutarlılığı için eşik. Gerçek ölçüm
# hedefi (§3) milimetre mertebesinde; buradaki çevrim onun yanında ihmal
# edilebilir kalmalıdır.
_ROUND_TRIP_THRESHOLD_M = 1e-9

# Render ile modelin uyuşma eşiği. Ölçülen: du = 0.00, dv = +0.01 piksel,
# örnek başına dağılım 0.07 piksel (120 örnek, üç tarama pozu). Eşik bunun
# yedi katı; gerçek bir model hatası tek pikselin katları mertebesinde olur.
_RENDER_THRESHOLD_PX = 0.5


@pytest.fixture(scope="module")
def robot_cfg() -> dict:
    return settings.load("robot.yaml")


@pytest.fixture(scope="module")
def cell_cfg(cell_setting) -> dict:
    """Sabit kamera modunda, penceresiz hücre ayarı.

    Sabit kamera seçilir çünkü projeksiyon modelinin doğruluğu kolun nerede
    durduğundan bağımsız olmalıdır; uçtaki kamera aynı matematiği kullanır.
    """
    cfg = cell_setting()
    cfg["kamera"]["mod"] = "sabit"
    return cfg


@pytest.fixture
def scene_and_camera(robot_cfg: dict, cell_cfg: dict):
    """Parçası yerleştirilmiş bir sahne ve ona bakan kamera."""
    arm: RobotDriver = factory.make_robot_driver(robot_cfg, cell_cfg)
    arm.connect()
    part_scene = factory.make_part_scene(cell_cfg, arm)
    part_scene.place()
    camera = factory.make_camera(cell_cfg, arm)
    camera.connect()

    yield part_scene, camera

    camera.disconnect()
    arm.disconnect()


@pytest.fixture
def scan_scene(robot_cfg: dict, cell_cfg: dict):
    """Uçtaki kamera, ayardaki ilk tarama pozunda; parça yerleştirilmiş.

    Dedektörün gerçekten çalıştığı koşul budur: kol tarama pozuna gider,
    kamera oradan bakar. Sabit kamera bu ölçüm için kullanılamıyor çünkü park
    duruşundaki kol onun görüş hattında duruyor ve gölgesi deliklerin üstüne
    düşerek koyu lekeyi büyütüyor.
    """
    cfg = copy.deepcopy(cell_cfg)
    cfg["kamera"]["mod"] = "ucta"

    arm: RobotDriver = factory.make_robot_driver(robot_cfg, cfg)
    arm.connect()
    camera = factory.make_camera(cfg, arm)
    camera.connect()
    part_scene = factory.make_part_scene(cfg, arm)

    # Tarama pozuna başlangıç duruşundan gidilir: ters kinematik yerel bir
    # çözücüdür ve mevcut eklem durumundan tohumlanır (cell.yaml'daki not).
    arm.move_joints(settings.get(robot_cfg, "robot.baslangic_eklem_acilari_rad"))
    while not arm.is_done():
        pass
    scan = settings.get(cfg, "tarama.pozlar")[0]
    arm.move_to_pose(Pose.from_rpy(settings.get(scan, "konum_m"), settings.get(scan, "rpy_rad")))
    while not arm.is_done():
        pass

    part_scene.place()
    yield part_scene, camera

    camera.disconnect()
    arm.disconnect()


# --- modelin kendi tutarlılığı -------------------------------------------


def test_round_trip_gives_same_point(scene_and_camera) -> None:
    """Dünya -> piksel -> dünya çevrimi başladığı noktaya döner.

    Deliklerin gerçek konumları kullanılır; yani test, ölçümde kullanılacak
    noktaların tam olarak o noktalar olduğunu da doğrular.
    """
    part_scene, camera = scene_and_camera
    intrinsics = camera.intrinsics_of()
    camera_pose_in_world = camera.get_pose_in_world()
    plane_z = part_scene.top_surface_height_m()

    for hole in part_scene.holes():
        actual = hole.center_pose_in_world.position_m
        pixel = projection.project_to_pixel(intrinsics, camera_pose_in_world, actual)
        back_pose = projection.project_to_plane(intrinsics, camera_pose_in_world, pixel, plane_z)
        error_m = math.dist(actual, back_pose)
        assert error_m < _ROUND_TRIP_THRESHOLD_M, (
            f"{hole.name}: gidis-donus sapmasi {error_m * 1000:.6f} mm"
        )


def test_center_pixel_on_optical_axis(scene_and_camera) -> None:
    """Görüntü merkezinden çıkan ışın, kameranın bakış ekseniyle aynıdır."""
    _, camera = scene_and_camera
    intrinsics = camera.intrinsics_of()
    direction = projection.pixel_ray(intrinsics, (intrinsics.cx, intrinsics.cy))
    assert np.allclose(direction, [0.0, 0.0, 1.0], atol=1e-12)


def test_down_looking_camera_center_lands_below(scene_and_camera) -> None:
    """Dik bakan kamerada görüntü merkezi, kameranın tam altındaki noktadır."""
    part_scene, camera = scene_and_camera
    intrinsics = camera.intrinsics_of()
    camera_pose_in_world = camera.get_pose_in_world()
    plane_z = part_scene.top_surface_height_m()

    point = projection.project_to_plane(
        intrinsics, camera_pose_in_world, (intrinsics.cx, intrinsics.cy), plane_z
    )
    # Eşik mikron mertebesinde: kameranın rpy=pi yönelimi çift duyarlıkta tam
    # olarak birim kuaterniyona oturmaz, geriye nanometrelik artık kalır.
    assert np.allclose(point[:2], camera_pose_in_world.position_m[:2], atol=1e-6)
    assert math.isclose(point[2], plane_z, abs_tol=1e-12)


def test_plane_behind_camera_raises(scene_and_camera) -> None:
    """Sessizce uçuk bir koordinat dönmez; hata yükseltilir."""
    _, camera = scene_and_camera
    intrinsics = camera.intrinsics_of()
    camera_pose_in_world = camera.get_pose_in_world()
    above_camera_m = camera_pose_in_world.position_m[2] + 1.0

    with pytest.raises(ProjectionError):
        projection.project_to_plane(
            intrinsics, camera_pose_in_world, (intrinsics.cx, intrinsics.cy), above_camera_m
        )


def test_point_behind_camera_cannot_be_projected(scene_and_camera) -> None:
    _, camera = scene_and_camera
    intrinsics = camera.intrinsics_of()
    camera_pose_in_world = camera.get_pose_in_world()
    behind = (
        camera_pose_in_world.position_m[0],
        camera_pose_in_world.position_m[1],
        camera_pose_in_world.position_m[2] + 0.5,
    )

    with pytest.raises(ProjectionError):
        projection.project_to_pixel(intrinsics, camera_pose_in_world, behind)


# --- model ile render'ın uyuşması ----------------------------------------


def test_intrinsics_match_render_matrix(cell_cfg: dict, scene_and_camera) -> None:
    """İç parametrelerimiz, render'ın gerçekten kullandığı izdüşüm matrisini anlatıyor mu?

    Bu, projeksiyon zincirinin en kritik halkasıdır. fx'i görüş açısından biz
    hesaplıyoruz, görüntüyü ise Bullet kendi matrisiyle üretiyor; ikisi
    ayrışırsa dedektör deliği doğru bulur ama yanlış yere gönderir ve hata
    görüntü kodunda aranır.

    Karşılaştırma render'a değil doğrudan matrise bakar: aydınlatma, gölge ve
    delik geometrisi işin içine girmediği için sonuç kesindir.
    OpenGL izdüşüm matrisinde P[0][0] = 2*fx/genislik, P[1][1] = 2*fy/yukseklik.
    """
    _, camera = scene_and_camera
    intrinsics = camera.intrinsics_of()

    matrix = np.array(
        pb.computeProjectionMatrixFOV(
            fov=float(settings.get(cell_cfg, "kamera.gorus_acisi_dikey_derece")),
            aspect=intrinsics.width / intrinsics.height,
            nearVal=float(settings.get(cell_cfg, "kamera.yakin_duzlem_m")),
            farVal=float(settings.get(cell_cfg, "kamera.uzak_duzlem_m")),
        )
    ).reshape(4, 4, order="F")

    assert math.isclose(intrinsics.fx, (intrinsics.width / 2.0) * matrix[0, 0], abs_tol=1e-3)
    assert math.isclose(intrinsics.fy, (intrinsics.height / 2.0) * matrix[1, 1], abs_tol=1e-3)
    # Asal nokta: görüntü merkezi artı ayardaki ölçülmüş kayma. Bullet ideal
    # pinhole üretir (eğrilik yok) ama döndürdüğü görüntünün satır düzeni
    # dikeyde bir piksel kayıktır; kayma cell.yaml'da ölçülmüş olarak durur.
    offset_u, offset_v = settings.get(cell_cfg, "kamera.asal_nokta_kaymasi_piksel")
    assert math.isclose(intrinsics.cx, intrinsics.width / 2.0 + offset_u)
    assert math.isclose(intrinsics.cy, intrinsics.height / 2.0 + offset_v)
    assert not any(intrinsics.distortion)


def test_holes_appear_where_model_says(scan_scene) -> None:
    """Model, deliği görüntüde gerçekten deliğin olduğu yere koyuyor mu?

    Bir öncekinin aksine bu test render'a bakar; zincirin tamamını sınar.
    Bu testin gevşek olmaya hakkı yok: ölçülen uyuşma 0.01 piksel.

    Bu eşik bir kez ihlal edildi ve gerçek bir hata çıktı. Render, modele göre
    dikeyde tam bir piksel kayıktı (du = 0.00, dv = -0.99); sebep OpenGL'in
    alttan-yukarı satır düzenini çevirirken oluşan birden-kaymaydı. Ölçülen
    kayma cell.yaml'a asal nokta düzeltmesi olarak yazıldı. Bu test o
    düzeltmenin bekçisidir: kamera uygulaması ya da oluşturucu değişip kayma
    geri gelirse burada yakalanır.
    """
    part_scene, camera = scan_scene
    intrinsics = camera.intrinsics_of()
    camera_pose_in_world = camera.get_pose_in_world()
    gray = camera.capture_frame().color.mean(axis=2)

    scale_m = projection.metres_per_pixel(
        intrinsics, camera_pose_in_world, part_scene.top_surface_height_m()
    )
    empty_holes = part_scene.empty_holes()
    assert empty_holes, "ayar dosyasinda hic bos delik yok; test anlamsiz"

    for hole in empty_holes:
        expected = projection.project_to_pixel(
            intrinsics, camera_pose_in_world, hole.center_pose_in_world.position_m
        )
        found = _dark_blob_center(gray, expected, (hole.diameter_m / 2.0) / scale_m)
        error_px = math.dist(expected, found)
        assert error_px <= _RENDER_THRESHOLD_PX, (
            f"{hole.name}: model {expected}, goruntu {found}, "
            f"sapma {error_px:.2f} piksel"
        )


def test_hole_diameter_in_image_as_expected(scene_and_camera) -> None:
    """Ölçek doğru mu: 12 mm'lik delik görüntüde kaç piksel?

    Delik ağzının iki kenarı dünya koordinatında piksele düşürülür ve aradaki
    uzaklık, ölçekten beklenen çapla karşılaştırılır. fx ile fy birbirinden
    ayrışsaydı (görüş açısı/en-boy oranı hatası) bu test tutmazdı.
    """
    part_scene, camera = scene_and_camera
    intrinsics = camera.intrinsics_of()
    camera_pose_in_world = camera.get_pose_in_world()
    scale_m = projection.metres_per_pixel(
        intrinsics, camera_pose_in_world, part_scene.top_surface_height_m()
    )

    hole = part_scene.empty_holes()[0]
    center = hole.center_pose_in_world.position_m
    radius = hole.diameter_m / 2.0

    left_side = projection.project_to_pixel(
        intrinsics, camera_pose_in_world, (center[0] - radius, center[1], center[2])
    )
    right_side = projection.project_to_pixel(
        intrinsics, camera_pose_in_world, (center[0] + radius, center[1], center[2])
    )

    measured_px = math.dist(left_side, right_side)
    expected_px = hole.diameter_m / scale_m
    # Delik görüntü merkezinde değil; perspektif yüzünden birkaç yüzde sapma
    # olağandır. Ölçek hatası bunun kat kat üstünde olurdu.
    assert math.isclose(measured_px, expected_px, rel_tol=0.05)


def test_true_part_pose_visible_in_image(scene_and_camera) -> None:
    """Parça kameranın görüş alanında; yoksa dedektör testleri anlamsız olur."""
    part_scene, camera = scene_and_camera
    intrinsics = camera.intrinsics_of()
    camera_pose_in_world = camera.get_pose_in_world()

    for hole in part_scene.holes():
        u, v = projection.project_to_pixel(
            intrinsics, camera_pose_in_world, hole.center_pose_in_world.position_m
        )
        assert 0 <= u < intrinsics.width, f"{hole.name} goruntu disinda (u={u:.1f})"
        assert 0 <= v < intrinsics.height, f"{hole.name} goruntu disinda (v={v:.1f})"


def _dark_blob_center(
    gray: np.ndarray,
    center_pixel: tuple[float, float],
    radius_pixels: float,
) -> tuple[float, float]:
    """Verilen pencerede koyu lekenin ağırlık merkezini bulur.

    Önce eşikleme yapılır, sonra eşiği geçen piksellerin merkezi alınır.
    Doğrudan koyuluk ağırlığı kullanılmaz: plaka yüzeyindeki aydınlatma
    gradyanı ağırlık merkezini karanlık tarafa çeker ve pencere büyüdükçe
    sapma büyür — ölçerek görüldü.

    Pencere delik yarıçapı kadardır; komşu delikler (en yakını 43 piksel öte)
    içeri girmez.
    """
    radius = max(2, int(math.ceil(radius_pixels)))
    u_mid, v_mid = int(round(center_pixel[0])), int(round(center_pixel[1]))
    u_first, u_last = max(0, u_mid - radius), min(gray.shape[1], u_mid + radius + 1)
    v_first, v_last = max(0, v_mid - radius), min(gray.shape[0], v_mid + radius + 1)

    window_obj = gray[v_first:v_last, u_first:u_last]
    threshold_value = (float(window_obj.min()) + float(window_obj.max())) / 2.0
    mask = (window_obj < threshold_value).astype(np.float64)
    if mask.sum() <= 0:
        raise AssertionError("pencerede koyu piksel yok; delik goruntude bulunamadi")

    v_grid, u_grid = np.mgrid[v_first:v_last, u_first:u_last]
    return (
        float((mask * u_grid).sum() / mask.sum()),
        float((mask * v_grid).sum() / mask.sum()),
    )


# --- mercek distorsiyonu -------------------------------------------------
#
# Simülasyonun kamerası ideal, katsayıları sıfır. Gerçek mercekte sıfır
# olmayacak ve düzeltme yapılmazsa hata bütçeyi tek başına yer (PROJE.md §3).
# Buradaki testler modelin gerçek kameraya HAZIR olduğunu sınar; simülasyon
# sayılarının değişmediğini ise sıfır katsayı testi güvenceye alır.

# Sıradan bir USB kameranın mertebesi. Uydurma değil: k1 = -0.10'da kare
# köşesindeki kayma analitik olarak 30.1 piksel çıkıyor, ölçülen 29.8.
_TYPICAL_DISTORTION = (-0.10, 0.02, 0.001, -0.001, 0.0)

# Ölçülen en kötü gidiş-dönüş hatası _TIPIK_DISTORSIYON ile 0.00065 piksel
# (görüntü boyunca 16x12 ızgara). Eşik bunun ~15 katı: ters çevrim
# cv2.undistortPoints ile iteratiftir, kapalı form değildir.
_DISTORTED_ROUND_TRIP_THRESHOLD_PX = 0.01


def _intrinsics(distortion) -> "object":
    """Sahneden bağımsız, elle kurulmuş kamera — katsayı serbestçe değişsin."""
    from driver.camera import Intrinsics

    return Intrinsics(
        fx=461.0, fy=461.0, cx=320.0, cy=240.0,
        width=640, height=480, distortion=distortion,
    )


def test_zero_distortion_is_ideal_pinhole() -> None:
    """Katsayılar sıfırken ışın, ideal pinhole formülünün ta kendisidir.

    Simülasyonun bütün ölçümleri buna dayanıyor: distorsiyon düzeltmesi
    eklendiğinde sim sayıları kaymamalıydı ve kaymadı. Bu test o güvenceyi
    kalıcı kılar.
    """
    intrinsics = _intrinsics((0.0,) * 5)
    for u, v in ((320.0, 240.0), (0.0, 0.0), (639.0, 479.0), (123.4, 456.7)):
        expected = np.array(
            [(u - intrinsics.cx) / intrinsics.fx, (v - intrinsics.cy) / intrinsics.fy, 1.0]
        )
        expected /= np.linalg.norm(expected)
        assert np.allclose(projection.pixel_ray(intrinsics, (u, v)), expected, atol=1e-15)


def test_distortion_really_shifts_ray() -> None:
    """Düzeltme sessizce atlanmıyor — büyüklüğü sabitlenir.

    Bu test gidiş-dönüş testinin kör noktasını kapatır: iki fonksiyon da
    distorsiyonu yok sayarsa gidiş-dönüş yine kusursuz çıkar ve hata
    fark edilmez. Burada ölçülen şey mutlak kaymadır.
    """
    ideal = _intrinsics((0.0,) * 5)
    distorted = _intrinsics((-0.10, 0.0, 0.0, 0.0, 0.0))

    # Optik merkezde radyal distorsiyon tanımı gereği sıfırdır.
    center_difference = projection.angle_distance_rad(
        projection.pixel_ray(ideal, (ideal.cx, ideal.cy)),
        projection.pixel_ray(distorted, (distorted.cx, distorted.cy)),
    )
    assert center_difference < 1e-12

    # Köşede ölçülen: 47.1 mrad. Mertebesi sabitlenir; tam değer cv2'nin
    # ters çevrim toleransına bağlıdır.
    corner_difference = projection.angle_distance_rad(
        projection.pixel_ray(ideal, (639.0, 479.0)),
        projection.pixel_ray(distorted, (639.0, 479.0)),
    )
    assert 0.040 < corner_difference < 0.055, f"kose sapmasi {corner_difference * 1000:.1f} mrad"


def test_distorted_round_trip_gives_same_point() -> None:
    """Sıfır olmayan katsayılarla ileri ve ters model aynı kamerayı anlatıyor.

    Bugüne kadarki gidiş-dönüş testi distorsiyona kördü: katsayı verilse de
    geçmeye devam ederdi, çünkü model onları hiç kullanmıyordu.
    """
    intrinsics = _intrinsics(_TYPICAL_DISTORTION)
    camera_pose_in_world = Pose.from_rpy([0.0, 0.0, 0.40], [math.pi, 0.0, 0.0])
    plane_z = 0.0

    worst = 0.0
    for u in range(0, intrinsics.width, 40):
        for v in range(0, intrinsics.height, 40):
            point = projection.project_to_plane(intrinsics, camera_pose_in_world, (u, v), plane_z)
            back_pose = projection.project_to_pixel(intrinsics, camera_pose_in_world, point)
            worst = max(worst, math.dist((u, v), back_pose))

    assert worst < _DISTORTED_ROUND_TRIP_THRESHOLD_PX, (
        f"en kotu gidis-donus {worst:.5f} piksel"
    )
