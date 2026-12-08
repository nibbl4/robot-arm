"""Kameranın iç parametre kalibrasyonu — PROJE.md §9, kalibrasyonun 3. işi.

Kol, satranç tahtasını birçok poz ve eğimden görür; her karede iç köşeler
bulunur ve cv2.calibrateCamera odak uzaklığını, asal noktayı ve **distorsiyon
katsayılarını** çözer. Çıktı `config/calib/camera_intrinsics.yaml` dosyasıdır.

NEDEN ŞİMDİ, DONANIM YOKKEN: bu aracın doğru olup olmadığı simülasyonda
ispatlanabilir. Sanal kameranın gerçek iç parametreleri ayar dosyasındaki
görüş açısından türetilir ve TAM OLARAK bilinir; kalibrasyonun geri kazandığı
değer onunla karşılaştırılır. Gerçek kamera geldiğinde kodun sınanmış olması,
"kalibrasyon mu yanlış, mercek mi kötü" sorusunu ortadan kaldırır.

Simülasyonda distorsiyon sıfırdır, dolayısıyla geri kazanılan katsayıların da
sıfıra yakın çıkması beklenir. Bu bir zayıflık değil kontroldür: araç, olmayan
bir bozulmayı uydurmamalıdır.

POZ ÇEŞİTLİLİĞİ KRİTİKTİR. Kalibrasyon kötü şartlanmış bir problemdir: bütün
kareler aynı mesafeden ve dik alınırsa odak uzaklığı ile mesafe birbirine
karışır ve çözüm ayrışmaz. Bu yüzden hem yükseklik hem eğim değiştirilir.
"""

from __future__ import annotations

import argparse
import logging
import math
import sys
from pathlib import Path
from typing import Any, Optional

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from common import (  # noqa: E402
    calibration,
    factory,
    log,  # noqa: E402
    settings,
)
from driver.base import DriverError, Pose, RobotDriver  # noqa: E402
from driver.camera import Camera, Intrinsics  # noqa: E402
from kinematics import frames  # noqa: E402

_logger = logging.getLogger("app.calibrate_intrinsics")

# Alt piksel iyileştirmesinin arama penceresi ve durma ölçütü. Köşe konumu
# kalibrasyonun ham verisidir; tam sayı piksele yuvarlanmış köşelerle
# yapılan kalibrasyon sistematik olarak yanlıştır.
_SUBPIXEL_WINDOW = (5, 5)
_SUBPIXEL_CRITERIA = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)


def _rz(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _ry(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


# Flanştaki sabit Rz(pi). kinematics/analytic.py'deki _FLANS_DONMESI ile AYNI
# olmak zorundadır: buradaki poz üretimi kolun kinematiğini taklit ediyor.
_FLANGE_ROTATION = _rz(math.pi)


def wrist_turn_rad(
    board_center_in_base: np.ndarray, camera_offset_m: np.ndarray, q1_rad: float
) -> Optional[float]:
    """5 eksenin kısıtını sağlayan bilek dönüşü (q5); yoksa None.

    KISITIN KENDİSİ. Alet ekseni daima kol düzleminin içindedir (J1'in
    belirlediği düşey düzlem) ve FLANŞ da o düzlemde durmak zorundadır
    (kinematics/analytic.py, "5 EKSENİN YAPISAL SINIRI"). Kamera flanşın
    YANINA monte olduğu için — ofset [0.07, 0, 0] — kameranın tahtaya
    bakması ile flanşın düzlemde kalması BİRBİRİNE BAĞLI iki şart değil,
    tek bir denklemdir:

        -Cx*sin(q1) + Cy*cos(q1) = -ox*sin(q5) - oy*cos(q5)

    Sol taraf tahta merkezinin kol düzlemine olan dik uzaklığı, sağ taraf
    kamera braketinin aynı yöndeki bileşeni. Bilek dönüşü braketi düzleme
    geri getirir; getiremiyorsa (|sol| > braket yarıçapı) O AZİMUTTA ÇÖZÜM
    YOKTUR ve bu bir arıza değil, kolun tanımıdır.

    Bu geometri ile q1 ancak +-22.6 derece arasında çözülebiliyor
    (ölçüldü: 0.182 m tahta uzaklığı, 0.07 m braket yarıçapı,
    asin(0.07/0.182) = 22.6 derece). Eski araç bu kısıtı hiç bilmiyordu:
    kamerayı tahtaya bakan rastgele bir küre parçası üzerine koyuyor ve
    rolü keyfi bırakıyordu. 7 eksenli KUKA iiwa'da işe yarıyordu; kendi
    kolumuzda 24 pozun 24'ü de erişilemez çıktı ve kalibrasyon SIFIR kare
    topladı.

    İki dal vardır (asin'in iki çözümü); tohuma en yakın olan seçilir ki
    bilek aralığının ortasında kalsın.
    """
    radius = float(np.hypot(camera_offset_m[0], camera_offset_m[1]))
    if radius < 1e-12:
        # Kamera alet ekseninin üstünde: kısıt kendiliğinden sağlanır ama
        # ancak tahta da düzlemdeyse. Bu montaj bugün kullanılmıyor.
        return 0.0

    left_side = -float(board_center_in_base[0]) * math.sin(q1_rad) + float(
        board_center_in_base[1]
    ) * math.cos(q1_rad)
    if abs(left_side / radius) > 1.0:
        return None

    phase = math.atan2(-float(camera_offset_m[1]), -float(camera_offset_m[0]))
    intrinsics = math.asin(left_side / radius)
    candidates = (intrinsics - phase, math.pi - intrinsics - phase)
    return min(candidates, key=lambda angle: abs(math.atan2(math.sin(angle), math.cos(angle))))


def camera_poses(
    calib_cfg: dict[str, Any],
    board_pose_in_world: Pose,
    cell_cfg: dict[str, Any],
) -> list[Pose]:
    """Tahtaya bakan, KOLUN ULAŞABİLECEĞİ kalibrasyon pozları (dünya çerçevesi).

    Kalibrasyon kötü şartlanmış bir problemdir: bütün kareler aynı mesafeden
    ve dik alınırsa odak uzaklığı ile mesafe birbirine karışır ve çözüm
    ayrışmaz. Bu yüzden hem mesafe hem eğim hem de azimut değiştirilir.

    POZLAR 5 EKSENİN KISITINA GÖRE KURULUR, sonradan elenmez. Üç serbest
    parametre kolun kendi parametreleridir:

        q1     kol düzleminin azimutu   (azimuth_range_rad)
        egim   alet ekseninin düşeyden sapması — aralığı MESAFEYE
               bağlıdır (near_tilt_range_rad / _uzak_rad)
        h      kameranın tahtaya uzaklığı (height_range_m)

    Bilek dönüşü q5 SERBEST DEĞİLDİR; kısıttan çözülür (bilek_donusu_rad).
    Çözülemeyen azimutlar atlanır ve sayılır — sessizce yutulmaz.

    Dönen poz KAMERANIN pozudur, kolun değil; kola verilecek TCP hedefine
    çeviren yer _uc_pozu_tabanda'dır.
    """
    pose_cfg = settings.get(calib_cfg, "poses")
    count = int(settings.get(pose_cfg, "count"))
    height_low, height_high = settings.get(pose_cfg, "height_range_m")
    near_tilt = settings.get(pose_cfg, "near_tilt_range_rad")
    far_tilt = settings.get(pose_cfg, "far_tilt_range_rad")
    azimuth_low, azimuth_high = settings.get(pose_cfg, "azimuth_range_rad")
    maker = np.random.default_rng(int(settings.get(pose_cfg, "random_seed")))

    base = _pose_from_settings(settings.get(cell_cfg, "cell.robot_base_in_world"))
    offset = np.asarray(
        settings.get(cell_cfg, "camera.on_tip.offset_in_flange_frame.position_m"),
        dtype=np.float64,
    )
    center_in_base = np.asarray(
        frames.express_in_frame(board_pose_in_world, base).position_m, dtype=np.float64
    )

    poses: list[Pose] = []
    out_of_bounds = 0
    for order in range(count):
        # Mesafe ve eğim DÜZENLİ taranır (bütün aralığın kapsandığı garanti
        # olsun), azimut RASTGELE seçilir (pozlar tek bir düzlemde
        # hizalanmasın). Eski araçtaki bölüşümün aynısı; değişen yalnız
        # rastgele bırakılan eksenin hangisi olduğu.
        margin = order / max(1, count - 1)
        height = float(height_low + margin * (height_high - height_low))
        # EĞİM ARALIĞI MESAFEYE BAĞLIDIR — dikdörtgen bir tarama kolun
        # erişebildiği bölgeye sığmıyor. Ayrıntı ve harita: config/cell.yaml,
        # kalibrasyon.ic.pozlar.
        tilt_low = float(near_tilt[0] + margin * (far_tilt[0] - near_tilt[0]))
        tilt_high = float(near_tilt[1] + margin * (far_tilt[1] - near_tilt[1]))
        slope = float(tilt_low + (tilt_high - tilt_low) * ((order % 4) / 3.0))
        q1 = float(maker.uniform(azimuth_low, azimuth_high))

        q5 = wrist_turn_rad(center_in_base, offset, q1)
        if q5 is None:
            out_of_bounds += 1
            continue

        # t4 = alet ekseninin toplam eğimi. pi = dik aşağı; egim kadar
        # geri alınca kamera tahtaya eğik bakar.
        t4 = math.pi - slope
        rotation_matrix = _rz(q1) @ _ry(t4) @ _rz(q5) @ _FLANGE_ROTATION
        view_direction = rotation_matrix[:, 2]
        position_in_base = center_in_base - height * view_direction
        poses.append(
            frames.collides(base, frames.from_matrix(rotation_matrix, position_in_base))
        )

    log.event(
        _logger,
        "calibration_poses_generated",
        requested=count,
        generated=len(poses),
        out_of_bounds_azimuth=out_of_bounds,
    )
    return poses


def _tip_pose_in_base(
    camera_pose_in_world: Pose, cell_cfg: dict[str, Any]
) -> Pose:
    """İstenen kamera pozunu, kola verilebilecek TCP pozuna çevirir.

    ZİNCİR ÜÇ HALKADIR ve ortadaki bir süre eksikti (2026-09-05'te bulundu):

        kamera = FLANŞ * kamera_ofseti      (braket flanşa cıvatalı)
        TCP    = FLANŞ * alet_ofseti        (alet flanşa takılı)

    yani  TCP = kamera * kamera_ofseti^-1 * alet_ofseti.

    Ofset anahtarı `offset_in_flange_frame` adını Faz 8'de aldı — o güne
    kadar TCP'ye göreydi. Bu araç yeni adı okuyor ama eski zinciri
    kuruyordu: kameradan flanşa iniyor, sonucu TCP hedefiymiş gibi kola
    veriyordu. Fark tam olarak alet boyudur (60 mm) ve hiçbir yerde hata
    vermez — kamera sessizce 60 mm yanlış yerden bakar.
    """
    camera_offset = _pose_from_settings(
        settings.get(cell_cfg, "camera.on_tip.offset_in_flange_frame")
    )
    flange_in_world = frames.collides(camera_pose_in_world, frames.inverse(camera_offset))
    tip_in_world = frames.collides(flange_in_world, factory.tool_offset(cell_cfg))
    base = _pose_from_settings(settings.get(cell_cfg, "cell.robot_base_in_world"))
    return frames.express_in_frame(tip_in_world, base)


def _pose_from_settings(section: dict[str, Any]) -> Pose:
    return Pose.from_rpy(settings.get(section, "position_m"), settings.get(section, "rpy_rad"))


def _collect_corners(
    arm: RobotDriver,
    camera: Camera,
    target,
    cell_cfg: dict[str, Any],
    poses: list[Pose],
) -> tuple[list[np.ndarray], list[np.ndarray], list[Pose], tuple[int, int]]:
    """Her poza gidip kareyi alır, iç köşeleri ve FLANŞ POZUNU kaydeder.

    Flanş pozu iç parametre kalibrasyonu için gereksizdir ama el-göz
    kalibrasyonunun ham verisidir; iki araç aynı taramayı iki kez
    koşmasın diye burada toplanır.

    Erişilemeyen ya da tahtanın görünmediği pozlar sessizce atlanmaz —
    sayılır ve raporlanır. Kalibrasyonun kaç kareye dayandığı, sonucun
    ne kadar güvenilir olduğunun ilk göstergesidir.
    """
    inner_corners = target.inner_corners()
    object_template = target.object_points()

    object_points: list[np.ndarray] = []
    image_points: list[np.ndarray] = []
    flange_poses: list[Pose] = []
    unreachable = 0
    not_visible = 0
    resolution: tuple[int, int] | None = None

    for order, camera_pose in enumerate(poses):
        try:
            arm.move_to_pose(_tip_pose_in_base(camera_pose, cell_cfg))
        except DriverError:
            unreachable += 1
            continue
        while not arm.is_done():
            pass

        # Poz ve görüntü aynı andan alınır; kol sükûnete erdiği için
        # aralarında kayma yoktur.
        #
        # KAYDEDİLEN FLANŞTIR, TCP DEĞİL. Kamera braketi flanşa cıvatalıdır
        # (driver/base.py, RobotDurumu). El-göz çözücüsü bu zincirden
        # kameranın ÇÖZÜCÜYE VERİLEN çerçevedeki pozunu çıkarır; TCP
        # verilseydi sonuç kameranın TCP'ye göre pozu olurdu ve
        # cell.yaml'daki flanş çerçevesindeki tasarım değeriyle
        # karşılaştırılamazdı — aradaki fark alet boyudur (60 mm).
        state = arm.get_state()
        gray = cv2.cvtColor(camera.capture_frame().color, cv2.COLOR_BGR2GRAY)
        resolution = (gray.shape[1], gray.shape[0])
        was_found, corners = cv2.findChessboardCorners(gray, inner_corners, None)
        if not was_found:
            not_visible += 1
            continue

        object_points.append(object_template.copy())
        image_points.append(
            cv2.cornerSubPix(gray, corners, _SUBPIXEL_WINDOW, (-1, -1), _SUBPIXEL_CRITERIA)
        )
        flange_poses.append(state.flange_pose_in_robot_base)

    log.event(
        _logger,
        "corner_collection_done",
        requested_pose=len(poses),
        used=len(object_points),
        unreachable=unreachable,
        not_visible=not_visible,
    )
    if resolution is None:
        # Hiçbir poza gidilemedi: çözünürlük ayardan okunur. Eskiden burada
        # son karenin boyutuna bakılıyordu ve tek kare bile alınamayınca
        # UnboundLocalError ile patlıyordu — asıl arıza (hiçbir poz
        # erişilemiyor) yukarıdaki logda yazılıyken.
        resolution = (
            int(settings.get(cell_cfg, "camera.resolution.width")),
            int(settings.get(cell_cfg, "camera.resolution.height")),
        )
    return object_points, image_points, flange_poses, resolution


def perform_scan(
    arm: RobotDriver,
    camera: Camera,
    target,
    cell_cfg: dict[str, Any],
) -> tuple[list[np.ndarray], list[np.ndarray], list[Pose], tuple[int, int]]:
    """Tahtayı koyar, pozları dolaşır ve ham veriyi toplar.

    Çözmeden AYRI durur: iç parametre ve el-göz kalibrasyonları aynı taramayı
    kullanır. Testlerde bir kez koşulup iki çözüme birden verilir; aksi hâlde
    test takımı aynı 24 pozu iki kez dolaşırdı.
    """
    calib_cfg = settings.get(cell_cfg, "calibration.intrinsics")
    board_pose = _pose_from_settings(settings.get(calib_cfg, "pose_in_world"))
    target.place(board_pose)
    return _collect_corners(
        arm, camera, target, cell_cfg,
        camera_poses(calib_cfg, board_pose, cell_cfg),
    )


def calibrate(
    arm: RobotDriver,
    camera: Camera,
    target,
    cell_cfg: dict[str, Any],
    collected: Optional[tuple] = None,
) -> Optional[dict[str, Any]]:
    """İç parametreleri çözer. Yeterli kare yoksa None.

    toplanan verilirse tarama tekrarlanmaz — tarama_yap()'ın çıktısı beklenir.
    """
    calib_cfg = settings.get(cell_cfg, "calibration.intrinsics")
    obj, image, _, resolution = collected or perform_scan(arm, camera, target, cell_cfg)

    # Beş kare altında çözüm sayısal olarak anlamsızdır: dokuz bilinmeyen
    # (fx, fy, cx, cy, beş distorsiyon) ve kare başına altı serbestlik.
    if len(obj) < 5:
        log.error(_logger, "calibration_not_possible", frame=len(obj), minimum_value=5)
        return None

    residual, matrix, distortion, _, _ = cv2.calibrateCamera(
        obj, image, resolution, None, None, flags=_model_flags(calib_cfg)
    )
    return {
        "frame_count": len(obj),
        "fx": float(matrix[0, 0]),
        "fy": float(matrix[1, 1]),
        "cx": float(matrix[0, 2]),
        "cy": float(matrix[1, 2]),
        "distortion": [float(k) for k in np.asarray(distortion).ravel()],
        "width": int(resolution[0]),
        "height": int(resolution[1]),
        "residual_px": float(residual),
    }


def _model_flags(calib_cfg: dict[str, Any]) -> int:
    """Distorsiyon modelinin hangi terimlerinin serbest olduğunu ayardan okur.

    Serbestlik fazlaysa çözücü köşe gürültüsünü distorsiyon sanıp emer:
    ölçüldü, k3 serbestken simülasyonda (gerçek distorsiyon sıfır) |k|max
    0.29 çıkıyor, k3 sabitken 0.028.
    """
    model = settings.if_present(calib_cfg, "model", {}) or {}
    flags_value = 0
    if bool(model.get("fix_k3", True)):
        flags_value |= cv2.CALIB_FIX_K3
    if bool(model.get("zero_tangential", False)):
        flags_value |= cv2.CALIB_ZERO_TANGENT_DIST
    return flags_value


def compare_with_truth(result: dict[str, Any], camera: Camera) -> dict[str, float]:
    """Geri kazanılan değerleri simülasyonun bildiği gerçekle karşılaştırır.

    Yalnız simülasyonda anlamlıdır; gerçek kamerada karşılaştırılacak bir
    doğru yoktur — orada güven ölçütü artık hatasıdır.
    """
    actual = camera.intrinsics_of()
    return {
        "fx_error_percent": 100.0 * abs(result["fx"] - actual.fx) / actual.fx,
        "fy_error_percent": 100.0 * abs(result["fy"] - actual.fy) / actual.fy,
        "cx_error_px": abs(result["cx"] - actual.cx),
        "cy_error_px": abs(result["cy"] - actual.cy),
        "max_distortion": max(abs(k) for k in result["distortion"]),
    }


def evaluate_thresholds(
    result: dict[str, Any], camera: Camera, cell_cfg: dict[str, Any]
) -> list[str]:
    """Eşiği aşan ölçüleri döndürür. Boş liste = geçti.

    Simülasyonda kalibrasyonun DOĞRULUĞU sınanabilir çünkü gerçek değerler
    biliniyor. Gerçek kamerada karşılaştırılacak bir doğru yoktur; orada
    yalnız artık hata ve kare sayısı anlamlıdır.
    """
    thresholds = settings.if_present(cell_cfg, "calibration.intrinsics.thresholds", None)
    if not thresholds:
        log.warning(
            _logger, "threshold_undefined", reason="calibration.intrinsics.thresholds is empty"
        )
        return []

    comparison = compare_with_truth(result, camera)
    measured_ones = (
        ("fx_error_percent", comparison["fx_error_percent"],
         float(settings.get(thresholds, "max_focal_error_percent"))),
        ("fy_error_percent", comparison["fy_error_percent"],
         float(settings.get(thresholds, "max_focal_error_percent"))),
        ("cx_error_px", comparison["cx_error_px"],
         float(settings.get(thresholds, "max_principal_point_error_px"))),
        ("cy_error_px", comparison["cy_error_px"],
         float(settings.get(thresholds, "max_principal_point_error_px"))),
        # Simülasyonda gerçek distorsiyon sıfır; buradaki her katsayı
        # çözücünün gürültüden uydurduğu kadardır.
        ("phantom_distortion", comparison["max_distortion"],
         float(settings.get(thresholds, "max_phantom_distortion"))),
        ("residual_px", result["residual_px"],
         float(settings.get(thresholds, "max_residual_px"))),
    )

    exceeding = [
        f"{dimension}: {measured:.4f} > {limit}"
        for dimension, measured, limit in measured_ones
        if measured > limit
    ]
    min_frames = int(settings.get(thresholds, "min_frames"))
    if result["frame_count"] < min_frames:
        exceeding.append(f"frame_count: {result['frame_count']} < {min_frames}")

    for message in exceeding:
        log.error(_logger, "threshold_exceeded", details=message)
    return exceeding


def main() -> int:
    parser = argparse.ArgumentParser(description="Intrinsic calibration (§9)")
    parser.add_argument(
        "--write", action="store_true", help=(
            "write the result to config/calib/camera_intrinsics.yaml"
        )
    )
    options = parser.parse_args()

    robot_cfg = settings.load("robot.yaml")
    cell_cfg = settings.load("cell.yaml")
    log.setup(settings.get(cell_cfg, "log"))
    cell_cfg["simulation"]["gui"] = False
    cell_cfg["simulation"]["real_time"] = False

    arm = factory.make_robot_driver(robot_cfg, cell_cfg)
    arm.connect()
    camera = factory.make_camera(cell_cfg, arm)
    camera.connect()
    target = factory.make_calibration_target(cell_cfg, arm)

    if target is None:
        log.error(
            _logger, "no_target", reason="on_a_real_cell_the_operator_places_the_board"
        )
        camera.disconnect()
        arm.disconnect()
        return 1

    try:
        result = calibrate(arm, camera, target, cell_cfg)
    finally:
        camera.disconnect()
        arm.disconnect()

    if result is None:
        return 1

    log.event(_logger, "calibration_done", **{
        key: value for key, value in result.items() if key != "distortion"
    })
    log.event(_logger, "distortion", coefficients=result["distortion"])
    log.event(_logger, "compared_with_truth", **compare_with_truth(result, camera))

    if options.write:
        written = calibration.write_intrinsics(
            Intrinsics(
                fx=result["fx"], fy=result["fy"], cx=result["cx"], cy=result["cy"],
                width=result["width"], height=result["height"],
                distortion=tuple(result["distortion"]),
            ),
            residual_px=result["residual_px"],
            frame_count=result["frame_count"],
        )
        log.event(_logger, "written", path=str(written))

    return 1 if evaluate_thresholds(result, camera, cell_cfg) else 0


if __name__ == "__main__":
    raise SystemExit(main())
