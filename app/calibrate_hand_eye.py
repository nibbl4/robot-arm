"""El-göz kalibrasyonu — PROJE.md §9, kalibrasyonun 3. işi.

Sorulan soru: **kamera, FLANŞIN neresinde?** Görüntüden çıkan her dünya
koordinatı bu dönüşümden geçer; yanlışsa dedektör deliği doğru bulur ama kol
yanlış yere gider ve hata görüntü kodunda aranır.

Kurulum "göz elde" (eye-in-hand): tahta masada sabit durur, kamera kolla
birlikte hareket eder. Her karede iki şey bilinir — FLANŞIN robot tabanındaki
pozu (koldan) ve tahtanın kameradaki pozu (solvePnP'den). AX = XB denklemi
bu iki zincirden flanş ↔ kamera dönüşümünü verir; çözücü kinematics/hand_eye.py'de
(OpenCV 5.0'da cv2.calibrateHandEye Python bağlarından kaldırılmış).

ZİNCİRE FLANŞ GİRER, TCP DEĞİL (2026-09-05'te düzeltildi). Braket flanşa
cıvatalıdır; uçtaki alet değiştiğinde kamera kıpırdamaz. TCP verilseydi
çözüm kameranın TCP'ye göre pozu olurdu ve cell.yaml'daki flanş çerçevesindeki
tasarım değeriyle karşılaştırılamazdı — aradaki fark alet boyudur (60 mm).

NEDEN ŞİMDİ: simülasyonda doğru cevap biliniyor —
cell.yaml'daki `kamera.ucta.ofset_flans_cercevesinde`. Kalibrasyonun bulduğu
değer onunla karşılaştırılır. Gerçek kolda karşılaştırılacak bir doğru
olmayacak; orada güven ölçütü pozlar arası saçılmadır.

ÖNEMLİ AYRIM: cell.yaml'daki ofset **tasarımdır** (kamera nereye monte
edilecek), bu aracın ürettiği el_goz.yaml ise **ölçümdür** (fiilen nereye
monte edilmiş). Gerçek hücrede ikisi tutmaz ve doğru olan ölçümdür.
"""

from __future__ import annotations

import argparse
import logging
import sys
from pathlib import Path
from typing import Any, Optional

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from app import calibrate_intrinsics  # noqa: E402
from common import (  # noqa: E402
    calibration,
    factory,
    log,  # noqa: E402
    settings,
)
from driver.base import Pose, RobotDriver  # noqa: E402
from driver.camera import Camera, Intrinsics  # noqa: E402
from kinematics import frames, hand_eye  # noqa: E402

_logger = logging.getLogger("app.calibrate_hand_eye")

# Güven ölçütü için kaç alt küme çözülecek. Gerçek kolda karşılaştırılacak
# bir doğru olmadığı için tek ölçüt, aynı verinin farklı parçalarının aynı
# cevabı verip vermediğidir.
_SUBSET_COUNT = 8


def select_intrinsics(camera: Camera) -> tuple[Intrinsics, str]:
    """Kalibre edilmiş iç parametreler varsa onlar, yoksa kameranın bildiği.

    Üretimde daima kalibrasyon dosyası kullanılır — gerçek kameranın kendi
    bildiği bir doğrusu yoktur. Simülasyonda dosya yoksa kameranın ideal
    değerleri kullanılır ve bu durum raporlanır: o zaman ölçülen şey saf
    el-göz hatasıdır, iç parametre hatası karışmaz.
    """
    from_file = calibration.read_intrinsics()
    if from_file is not None:
        return from_file, "kalibrasyon_dosyasi"
    log.warning(
        _logger,
        "ic_parametre_dosyasi_yok",
        reason="once app/calibrate_intrinsics.py --write kosulmali",
    )
    return camera.intrinsics_of(), "kameranin_kendi_degeri"


def board_pose_in_camera(
    object_points: np.ndarray, corners: np.ndarray, intrinsics: Intrinsics
) -> Optional[tuple[np.ndarray, np.ndarray]]:
    """Tahtanın kamera çerçevesindeki pozu (donme_matrisi, oteleme)."""
    success, rotation_vector, translation = cv2.solvePnP(
        object_points, corners, intrinsics.matrix(), intrinsics.distortion_array()
    )
    if not success:
        return None
    return cv2.Rodrigues(rotation_vector)[0], translation


def _subset_spread(
    flange_poses: list[Pose], board_poses: list[Pose], seed: int
) -> tuple[float, float, int]:
    """Verinin farklı yarılarından çıkan çözümlerin saçılması.

    GERÇEK KOLDAKİ TEK GÜVEN ÖLÇÜTÜ BUDUR: orada karşılaştırılacak bir doğru
    yoktur. Aynı verinin farklı parçaları aynı cevabı vermiyorsa çözüm
    veriye değil gürültüye oturmuştur — genelde sebebi dönme çeşitliliğinin
    azlığıdır.

    Saçılma, çözülebilen alt kümeler arasındaki EN BÜYÜK farktır; ortalama
    değil. Ortalama, tek bir kötü alt kümeyi gizler.
    """
    if len(flange_poses) < 6:
        return 0.0, 0.0, 0

    maker = np.random.default_rng(seed)
    solutions: list[Pose] = []
    for _ in range(_SUBSET_COUNT):
        choice = maker.permutation(len(flange_poses))[: max(3, len(flange_poses) // 2)]
        try:
            solutions.append(
                hand_eye.solve(
                    [flange_poses[i] for i in choice], [board_poses[i] for i in choice]
                )
            )
        except hand_eye.HandEyeError:
            continue

    if len(solutions) < 2:
        return 0.0, 0.0, len(solutions)

    max_position = max(
        left_side.position_distance_m(right_side)
        for order, left_side in enumerate(solutions)
        for right_side in solutions[order + 1 :]
    )
    max_angle = max(
        left_side.angle_distance_rad(right_side)
        for order, left_side in enumerate(solutions)
        for right_side in solutions[order + 1 :]
    )
    return max_position, max_angle, len(solutions)


def calibrate(
    arm: RobotDriver,
    camera: Camera,
    target,
    cell_cfg: dict[str, Any],
    intrinsics_of: Optional[Intrinsics] = None,
    collected: Optional[tuple] = None,
) -> Optional[dict[str, Any]]:
    """Taramayı koşar ve uç ↔ kamera dönüşümünü çözer. Yetersiz veride None.

    ic_parametreler verilmezse üretim yolu izlenir: kalibrasyon dosyası varsa
    o, yoksa kameranın kendi değeri. Testler bunu AÇIKÇA verir, çünkü
    kalibrasyon dosyası makineye özeldir (.gitignore) ve varlığına bağlı bir
    test temiz bir klonda başka sonuç verir.
    """
    calib_cfg = settings.get(cell_cfg, "kalibrasyon.ic")

    if intrinsics_of is None:
        intrinsics, intrinsics_source = select_intrinsics(camera)
    else:
        intrinsics, intrinsics_source = intrinsics_of, "cagirandan"
    obj, image, flange_poses, _ = collected or calibrate_intrinsics.perform_scan(
        arm, camera, target, cell_cfg
    )

    # calibrateHandEye en az üç poz ister ve dönme çeşitliliği şarttır;
    # bütün kareler aynı yönelimden alınırsa çözüm tek türlü değildir.
    if len(obj) < 3:
        log.error(_logger, "elgoz_yapilamadi", frame=len(obj), minimum_value=3)
        return None

    used_flange: list[Pose] = []
    board_in_camera: list[Pose] = []

    for object_points, corners, flange_pose in zip(obj, image, flange_poses):
        solution = board_pose_in_camera(object_points, corners, intrinsics)
        if solution is None:
            continue
        board_in_camera.append(frames.from_matrix(solution[0], np.asarray(solution[1]).ravel()))
        used_flange.append(flange_pose)

    if len(used_flange) < 3:
        log.error(
            _logger, "elgoz_yapilamadi", solved_pose=len(used_flange), minimum_value=3
        )
        return None

    try:
        solution = hand_eye.solve(used_flange, board_in_camera)
    except hand_eye.HandEyeError as error_of:
        log.error(_logger, "elgoz_cozulemedi", message=str(error_of))
        return None

    spread_m, spread_rad, subset = _subset_spread(
        used_flange,
        board_in_camera,
        int(settings.get(calib_cfg, "pozlar.rastgele_tohumu")),
    )
    return {
        "kare_sayisi": len(used_flange),
        "ic_parametre_kaynagi": intrinsics_source,
        "kamera_pozu_flans_cercevesinde": solution,
        "saclima_m": spread_m,
        "saclima_rad": spread_rad,
        "alt_kume_sayisi": subset,
    }


def compare_with_design(result: dict[str, Any], cell_cfg: dict[str, Any]) -> dict[str, float]:
    """Ölçülen dönüşümü ayar dosyasındaki TASARIM değeriyle karşılaştırır.

    Simülasyonda tasarım ile gerçek aynıdır, dolayısıyla bu karşılaştırma
    kalibrasyonun doğruluğunu ölçer. Gerçek hücrede ikisi tutmaz ve fark
    montaj hatasıdır — kalibrasyonun hatası değil.
    """
    design = calibrate_intrinsics._pose_from_settings(
        settings.get(cell_cfg, "kamera.ucta.ofset_flans_cercevesinde")
    )
    measured = result["kamera_pozu_flans_cercevesinde"]
    return {
        "konum_hatasi_mm": 1000.0 * measured.position_distance_m(design),
        "aci_hatasi_mrad": 1000.0 * measured.angle_distance_rad(design),
    }


def evaluate_thresholds(result: dict[str, Any], cell_cfg: dict[str, Any]) -> list[str]:
    """Eşiği aşan ölçüleri döndürür. Boş liste = geçti."""
    thresholds = settings.if_present(cell_cfg, "kalibrasyon.el_goz.esikler", None)
    if not thresholds:
        log.warning(_logger, "esik_tanimsiz", reason="kalibrasyon.el_goz.esikler bos")
        return []

    comparison = compare_with_design(result, cell_cfg)
    measured_ones = (
        ("konum_hatasi_mm", comparison["konum_hatasi_mm"],
         float(settings.get(thresholds, "azami_konum_hatasi_mm"))),
        ("aci_hatasi_mrad", comparison["aci_hatasi_mrad"],
         float(settings.get(thresholds, "azami_aci_hatasi_mrad"))),
        ("saclima_mm", 1000.0 * result["saclima_m"],
         float(settings.get(thresholds, "azami_saclima_mm"))),
    )
    exceeding = [
        f"{dimension}: {measured:.4f} > {limit}"
        for dimension, measured, limit in measured_ones
        if measured > limit
    ]
    min_frames = int(settings.get(thresholds, "asgari_kare"))
    if result["kare_sayisi"] < min_frames:
        exceeding.append(f"kare_sayisi: {result['kare_sayisi']} < {min_frames}")

    for message in exceeding:
        log.error(_logger, "esik_asildi", details=message)
    return exceeding


def main() -> int:
    parser = argparse.ArgumentParser(description="El-göz kalibrasyonu (§9)")
    parser.add_argument(
        "--write", action="store_true", help="sonucu config/calib/el_goz.yaml'a yaz"
    )
    options = parser.parse_args()

    robot_cfg = settings.load("robot.yaml")
    cell_cfg = settings.load("cell.yaml")
    log.setup(settings.get(cell_cfg, "log"))
    cell_cfg["simulasyon"]["gui"] = False
    cell_cfg["simulasyon"]["gercek_zamanli"] = False

    arm = factory.make_robot_driver(robot_cfg, cell_cfg)
    arm.connect()
    camera = factory.make_camera(cell_cfg, arm)
    camera.connect()
    target = factory.make_calibration_target(cell_cfg, arm)

    if target is None:
        log.error(_logger, "hedef_yok", reason="gercek_hucrede_tahtayi_operator_koyar")
        camera.disconnect()
        arm.disconnect()
        return 1

    try:
        result = calibrate(arm, camera, target, cell_cfg)
        reference_records = (
            _measure_reference(arm, camera, cell_cfg, result)
            if (options.write and result is not None)
            else []
        )
    finally:
        camera.disconnect()
        arm.disconnect()

    if result is None:
        return 1

    measured = result["kamera_pozu_flans_cercevesinde"]
    log.event(
        _logger,
        "elgoz_bitti",
        frame_count=result["kare_sayisi"],
        intrinsics_source_name=result["ic_parametre_kaynagi"],
        position_m=[round(value, 6) for value in measured.position_m],
        spread_mm=round(1000.0 * result["saclima_m"], 4),
        spread_mrad=round(1000.0 * result["saclima_rad"], 4),
        subset_count=result["alt_kume_sayisi"],
    )
    log.event(_logger, "tasarimla_karsilastirma", **compare_with_design(result, cell_cfg))

    if options.write:
        written = calibration.write_hand_eye(
            measured,
            residual_m=result["saclima_m"],
            residual_rad=result["saclima_rad"],
            frame_count=result["kare_sayisi"],
        )
        log.event(_logger, "yazildi", path=str(written))

        # Seans başı kontrolünün referansı AYNI GÜN yazılır (§9). Başka bir
        # gün alınsaydı arada gerçekleşmiş bir kayma referansın içine girer
        # ve kontrol onu bir daha göremezdi.
        if reference_records:
            written = calibration.write_check_reference(
                reference_records, hand_eye_residual_m=result["saclima_m"]
            )
            log.event(
                _logger, "kontrol_referansi_yazildi",
                path=str(written), pose=len(reference_records),
            )
        else:
            log.warning(
                _logger, "kontrol_referansi_yazilamadi",
                reason="hicbir kontrol pozunda isaret gorulemedi",
            )

    return 1 if evaluate_thresholds(result, cell_cfg) else 0


def _measure_reference(
    arm: RobotDriver, camera: Camera, cell_cfg: dict[str, Any], result
) -> list[dict]:
    """Seans başı kontrolünün referansını ölçer (§9).

    Çözülen el-göz dönüşümü DOSYADAN değil buradan verilir: dosya bu
    fonksiyondan sonra yazılıyor ve okumaya kalkışmak bir önceki
    kalibrasyonun değerini kullanmak olurdu — yani referans, ölçüldüğü
    zincirden BAŞKA bir zincirle hesaplanırdı.

    İçe aktarma fonksiyonun içinde: app/calibration_check.py bu modülü
    zaten aktarıyor ve tepede yazılsaydı döngüsel olurdu.
    """
    from app import calibration_check

    if result is None:
        return []
    return calibration_check.make_reference(
        arm, camera, cell_cfg, result["kamera_pozu_flans_cercevesinde"]
    )


if __name__ == "__main__":
    raise SystemExit(main())
