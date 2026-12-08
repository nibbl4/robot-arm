"""Dedektör sapma ölçümü — PROJE.md §3'ün birincil ölçütünü sayıya çevirir.

Kol bir tarama pozuna gider, kamera bakar, dedektör çalışır ve bulunan delik
merkezleri gerçek delik merkezleriyle karşılaştırılır. Çıktı milimetredir:
"simülasyonda güzel çalışıyor" değil, "100 turda ortalama 0.09 mm, en kötü
0.28 mm".

HIZ NOTU: kol her turda hareket ettirilmez. Bir kez tarama pozuna gider, sonra
parça ışınlanarak yeni yerleşimlere konur. Yüz tur böylece dakikalar yerine
saniyeler sürer. Bakış geometrisine körleşmemek için ayardaki bütün tarama
pozları sırayla dolaşılır.

Ölçüm yalnızca simülasyonda yapılabilir: gerçek delik konumlarını bilmek
gerekir. Gerçek hücrede bu sayı komparatörle üretilir (PROJE.md §9).
"""

from __future__ import annotations

import argparse
import dataclasses
import logging
import statistics
import sys
from pathlib import Path
from typing import Any, Optional, Sequence

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from common import (  # noqa: E402
    factory,
    log,  # noqa: E402
    part_model,  # noqa: E402
    settings,
)
from common.part_model import PartModel  # noqa: E402
from driver.base import DriverError, Pose, RobotDriver, StatusCode  # noqa: E402
from driver.camera import Camera  # noqa: E402
from kinematics import frames  # noqa: E402
from skills import targets as target_selector  # noqa: E402
from vision import matcher  # noqa: E402
from vision.detector import KIND_HOLE, KIND_PART, Detection, Detector  # noqa: E402

_logger = logging.getLogger("app.measure_detection")


class Result:
    """Bir ölçüm koşusunun biriktirilmiş sonuçları."""

    def __init__(self) -> None:
        self.errors_mm: list[float] = []
        self.off_axis_distances_mm: list[float] = []
        # Plaka sapması YATAY ölçülür. Eskiden 3B mesafe alınıyordu ve
        # ölçülen 3.0 mm'nin tamamı z farkından geliyordu: dedektör plaka
        # pozunu delik ağzının bulunduğu ÜST YÜZEYDE raporlar, gerçek değer
        # ise parça MERKEZİDİR — arada tam yarım kalınlık (3 mm) vardır.
        # Yani ölçülen şey dedektörün hatası değil, iki farklı noktanın
        # karşılaştırılmasıydı. Yatay bileşen 0.008 mm çıkıyor.
        self.plate_horizontal_errors_mm: list[float] = []
        self.plate_angle_errors_deg: list[float] = []
        self.missed = 0
        self.false_detections = 0
        self.misclassified = 0
        self.true_holes = 0

        # --- model eşleştirme metrikleri ---
        self.fit_count = 0
        self.invalid_fits = 0
        self.ambiguous_fits = 0
        self.identity_correct = 0
        self.identity_total = 0
        self.fitted_errors_mm: list[float] = []
        self.fit_residuals_mm: list[float] = []
        self.fit_horizontal_errors_mm: list[float] = []
        self.fit_angle_errors_deg: list[float] = []
        self.reported_missing = 0
        self.unmatched_detection_count = 0
        self.target_count = 0
        self.wrong_targets = 0

    def report(self) -> dict[str, Any]:
        if not self.errors_mm:
            return {"status": "no hole was matched"}
        return {
            "matched_holes": len(self.errors_mm),
            "true_holes": self.true_holes,
            "missed": self.missed,
            "false_detections": self.false_detections,
            "misclassified": self.misclassified,
            "mean_error_mm": round(statistics.mean(self.errors_mm), 3),
            "median_error_mm": round(statistics.median(self.errors_mm), 3),
            "worst_error_mm": round(max(self.errors_mm), 3),
            "plate_mean_lateral_error_mm": _rounded(
                self.plate_horizontal_errors_mm, statistics.mean
            ),
            "plate_worst_angle_error_deg": _rounded(
                self.plate_angle_errors_deg, max
            ),
            # --- model eşleştirme ---
            "fit": self.fit_count,
            "invalid_fit": self.invalid_fits,
            "ambiguous_fit": self.ambiguous_fits,
            "identity_accuracy_percent": round(
                100.0 * self.identity_correct / self.identity_total, 2
            )
            if self.identity_total
            else None,
            "fitted_mean_error_mm": _rounded(
                self.fitted_errors_mm, statistics.mean
            ),
            "fitted_worst_error_mm": _rounded(self.fitted_errors_mm, max),
            "fit_mean_residual_mm": _rounded(
                self.fit_residuals_mm, statistics.mean
            ),
            "fit_part_lateral_error_mm": _rounded(
                self.fit_horizontal_errors_mm, statistics.mean
            ),
            "fit_part_angle_error_deg": _rounded(
                self.fit_angle_errors_deg, max
            ),
            "reported_missing": self.reported_missing,
            "unmatched_detections": self.unmatched_detection_count,
            "target": self.target_count,
            "wrong_targets": self.wrong_targets,
        }


def _rounded(values: list[float], function, digits: int = 4):
    """Boş listede None döner — "ölçülmedi" ile "sıfır çıktı" karışmasın."""
    return round(function(values), digits) if values else None


def main(argv: Optional[list[str]] = None) -> int:
    options = _read_options(argv)

    robot_cfg = settings.load("robot.yaml")
    cell_cfg = settings.load("cell.yaml")
    vision_cfg = settings.load("vision.yaml")
    log.setup(settings.get(cell_cfg, "log"))

    # --part SAHNENİN parçasını değiştirir, yalnız modeli değil: dedektör,
    # eşleştirici ve sahne aynı tarifi görmek zorunda. Yalnız model
    # değiştirilseydi dedektör yanlış ölçüde plaka arar ve bütün tespit
    # sessizce boşa düşerdi.
    if options.part:
        cell_cfg["cell"]["part"]["definition_file"] = options.part

    # Ölçüm penceresiz ve gerçek zamansız koşar: yüz turu duvar saatine
    # yaslanarak beklemenin bir anlamı yok.
    cell_cfg["simulation"]["gui"] = False
    cell_cfg["simulation"]["real_time"] = False

    arm = factory.make_robot_driver(robot_cfg, cell_cfg)
    arm.connect()
    camera = factory.make_camera(cell_cfg, arm)
    camera.connect()

    part_scene = factory.make_part_scene(cell_cfg, arm)
    if part_scene is None:
        log.error(_logger, (
            "measurement_not_possible"
        ), reason="true_position_unknown_on_a_real_cell")
        return 1

    part_cfg = settings.load(settings.get(cell_cfg, "cell.part.definition_file"))
    detector = factory.make_detector(vision_cfg, part_cfg, cell_cfg)
    # Eşleştiricinin oturtacağı model. Sahne de aynı modeli okur; tarif tek
    # yerden geldiği için ölçüm ile sahne asla ayrışmaz.
    model = part_model.load(part_cfg)

    # ÖLÇÜM SEÇENEĞİ, üretim davranışı değil: yönelim öncelini kaldırıp
    # kimlik belirsizliğinin ne sıklıkla kalktığını ölçmek için. Simetrik
    # bir parçada öncel yoksa eşleştirici belirsizliği RAPORLAR, uydurmaz
    # (vision/matcher.py, _yaw_kabul) — ölçülen şey o raporun sıklığıdır.
    if options.no_yaw_prior:
        model = dataclasses.replace(model, yaw_range_rad=None)
        log.event(_logger, "yaw_prior_removed", part=model.name)

    # Tur sayısı ayardan gelir (§3 koşusu 100 tur). `--rounds` yalnız onu EZER
    # ve varsayılanı yoktur: CI'ın bu aracı kısa modda kapı olarak koşması
    # için var. Kısa koşu §3 rakamı ÜRETMEZ — ölçüm günlüğüne yazılacak sayı
    # her zaman tam koşudan gelir; buradaki iş bozulmayı yakalamaktır.
    round_count = int(
        options.rounds
        if options.rounds is not None
        else settings.get(vision_cfg, "measurement.round_count")
    )
    match_factor = float(settings.get(vision_cfg, "measurement.match_radius_factor"))
    scan_poses = settings.get(cell_cfg, "scan.poses")

    wait_s = float(settings.get(cell_cfg, "scan.wait_s"))

    result = Result()
    log.event(_logger, "measurement_started", round_no=round_count, scan_pose=len(scan_poses))

    try:
        # Dış döngü tarama pozu, iç döngü tur. Bu sıralama kasıtlı: kol her
        # tarama pozuna BİR kez gider, turlar parça ışınlanarak dönülür.
        # Ters sıralama (her turda kolu yeniden götürmek) aynı ölçümü onlarca
        # kat yavaş yapıyor, üstelik hiçbir şey kazandırmıyor.
        for pose_number, scan in enumerate(scan_poses):
            round_margin = _round_margin(round_count, len(scan_poses), pose_number)
            if round_margin == 0:
                continue

            if not _go_to_scan_pose(arm, robot_cfg, scan, wait_s):
                result.missed += round_margin * len(part_scene.holes())
                continue

            for _ in range(round_margin):
                part_scene.place()
                _measure_round(
                    detector, camera, part_scene, result, match_factor, model, vision_cfg
                )
    except DriverError as error_of:
        log.error(_logger, (
            "measurement_interrupted"
        ), reason=type(error_of).__name__, message=str(error_of))
        return 1
    finally:
        camera.disconnect()
        arm.disconnect()

    report = result.report()
    log.event(_logger, "measurement_done", **report)
    return _evaluate_target(report, vision_cfg)


def _round_margin(round_count: int, pose_count: int, pose_number: int) -> int:
    """Turları tarama pozlarına eşit böler; artan turlar ilk pozlara dağıtılır."""
    return round_count // pose_count + (1 if pose_number < round_count % pose_count else 0)


def _go_to_scan_pose(
    arm: RobotDriver,
    robot_cfg: dict,
    scan: dict,
    wait_s: float,
) -> bool:
    """Kolu tarama pozuna götürür.

    Önce başlangıç duruşuna dönülür. Ters kinematik yerel bir çözücüdür ve
    mevcut eklem durumundan tohumlanır; bir tarama pozundan diğerine doğrudan
    geçildiğinde bilek limite dayanıp çözüm bulunamayabiliyor (ölçüldü).
    Bilinen bir duruştan gitmek diziyi belirlenimci kılar.
    """
    arm.move_joints(settings.get(robot_cfg, "robot.start_joint_angles_rad"))
    while not arm.is_done():
        pass

    target = Pose.from_rpy(settings.get(scan, "position_m"), settings.get(scan, "rpy_rad"))
    arm.move_to_pose(target)
    while not arm.is_done():
        pass

    if arm.get_state().state is not StatusCode.READY:
        log.warning(_logger, "scan_pose_not_reached", name=settings.get(scan, "name"))
        return False

    if wait_s > 0.0:
        start = arm.get_state().timestamp_s
        while arm.get_state().timestamp_s - start < wait_s:
            pass
    return True


def _measure_round(
    detector: Detector,
    camera: Camera,
    part_scene: Any,
    result: Result,
    match_factor: float,
    model: PartModel,
    vision_cfg: dict,
) -> None:
    """Tek bir turu ölçer ve sonuçları biriktirir."""
    # Poz ve kare aynı anda alınır; arası açılırsa dünya koordinatları kayar.
    camera_pose_in_world = camera.get_pose_in_world()
    frame = camera.capture_frame()
    detections = detector.find(frame, camera.intrinsics_of(), camera_pose_in_world)

    true_hole_list = list(part_scene.holes())
    result.true_holes += len(true_hole_list)

    for detection in detections:
        if detection.kind == KIND_PART:
            true_part = part_scene.part_pose_in_world()
            # Yatay ölçülür: z karşılaştırması iki farklı noktayı (üst yüzey
            # ile parça merkezi) kıyaslamak olurdu, dosya başındaki nota bak.
            result.plate_horizontal_errors_mm.append(
                _horizontal_distance_m(detection.pose_in_world, true_part) * 1000.0
            )
            result.plate_angle_errors_deg.append(
                abs(_yaw_difference_deg(detection.pose_in_world, true_part))
            )

    hole_detections = [t for t in detections if t.kind == KIND_HOLE]
    matches: set[str] = set()

    for detection in hole_detections:
        nearest, dist_m = _nearest_truth(detection, true_hole_list)
        if nearest is None:
            result.false_detections += 1
            continue

        # Eşleme yarıçapı bir KALİTE ölçütü değil, "bu tespit hangi deliğe ait"
        # sorusunun cevabıdır. Gevşek olması kasıtlı; kalite ayrı raporlanıyor.
        if dist_m > (nearest.diameter_m / 2.0) * match_factor:
            result.false_detections += 1
            continue

        matches.add(nearest.name)
        result.errors_mm.append(dist_m * 1000.0)
        result.off_axis_distances_mm.append(
            _off_axis_distance_mm(nearest, camera_pose_in_world)
        )
        if detection.state() != nearest.state:
            result.misclassified += 1

    result.missed += sum(1 for d in true_hole_list if d.name not in matches)

    _measure_fit(detections, true_hole_list, part_scene, result, model, vision_cfg)


def _measure_fit(
    detections: Sequence[Detection],
    true_hole_list: Sequence[Any],
    part_scene: Any,
    result: Result,
    model: PartModel,
    vision_cfg: dict,
) -> None:
    """Model eşleştirmesini ölçer: kimlik, poz, sqrt(n) kazancı, eksik delik.

    Ham tespit metrikleri (yukarıda) KORUNUR. İkisi yan yana durmalı ki
    eşleştirmenin ne kattığı görülebilsin ve dedektörde bir gerileme
    olduğunda oturtmanın arkasına saklanmasın.
    """
    pose_fit = matcher.fit_pose(detections, model, vision_cfg)
    result.fit_count += 1
    if not pose_fit.valid:
        result.invalid_fits += 1
        return
    if pose_fit.ambiguous:
        result.ambiguous_fits += 1

    result.fit_residuals_mm.append(pose_fit.residual_rms_m * 1000.0)
    result.reported_missing += len(pose_fit.missing_model_holes)
    result.unmatched_detection_count += len(pose_fit.unmatched_detections)

    true_part = part_scene.part_pose_in_world()
    result.fit_horizontal_errors_mm.append(
        _horizontal_distance_m(pose_fit.part_pose_in_world, true_part) * 1000.0
    )
    result.fit_angle_errors_deg.append(
        abs(_yaw_difference_deg(pose_fit.part_pose_in_world, true_part))
    )

    truths = {hole.name: hole for hole in true_hole_list}
    top_surface_z_in_part = model.body_size_m[2] / 2.0

    for matched in pose_fit.matches:
        actual = truths.get(matched.model.name)
        result.identity_total += 1
        if actual is None:
            continue

        # Kimlik doğru mu: eşleştiricinin dediği delik, tespite fiilen en
        # yakın gerçek delikle aynı mı. Yanlış kimlik, kolu komşu deliğe
        # gönderir ve bu sapma ölçüsünde görünmez — ayrı sayılması şart.
        nearest, _ = _nearest_truth(matched.detection, true_hole_list)
        if nearest is not None and nearest.name == matched.model.name:
            result.identity_correct += 1

        wrapped = frames.collides(
            pose_fit.part_pose_in_world,
            Pose(
                position_m=(*matched.model.center_xy_in_part_m, top_surface_z_in_part),
                orientation_quat=(0.0, 0.0, 0.0, 1.0),
            ),
        )
        result.fitted_errors_mm.append(
            _horizontal_distance_m(wrapped, actual.center_pose_in_world) * 1000.0
        )

    _measure_targets(pose_fit, truths, result, model, vision_cfg)


def _measure_targets(
    pose_fit: Any,
    truths: dict,
    result: Result,
    model: PartModel,
    vision_cfg: dict,
) -> None:
    """Hedef listesi doğru mu: hedef olmayan bir deliğe gidilecek mi.

    "wrong_targets" sıfırdan farklıysa kol pim deliğine ya da dolu deliğe
    gidiyor demektir — sapma ölçüsünde asla görünmeyecek, ama üretimde
    parçayı bozacak bir hata.
    """
    items_list = target_selector.select(pose_fit, model, vision_cfg)
    if not items_list.valid:
        return
    result.target_count += len(items_list.targets)
    for target in items_list.targets:
        actual = truths.get(target.model_name)
        model_hole_ref = model.hole(target.model_name)
        if actual is None or not model_hole_ref.target or actual.state != "empty":
            result.wrong_targets += 1


def _nearest_truth(detection: Detection, true_hole_list: Sequence[Any]):
    if not true_hole_list:
        return None, 0.0
    nearest = min(
        true_hole_list,
        key=lambda d: _horizontal_distance_m(d.center_pose_in_world, detection.pose_in_world),
    )
    return nearest, _horizontal_distance_m(nearest.center_pose_in_world, detection.pose_in_world)


def _horizontal_distance_m(left_side: Pose, right_side: Pose) -> float:
    """Yalnız x-y düzlemindeki uzaklık.

    Dikey bileşen kasıtlı olarak dışarıda: delik ağzının z'si zaten bilinen
    yüzey yüksekliğidir, ölçülen bir büyüklük değildir. Onu sapmaya katmak
    dedektörü ölçmeyi bırakıp ayar dosyasını ölçmek olurdu.
    """
    return (
        (left_side.position_m[0] - right_side.position_m[0]) ** 2
        + (left_side.position_m[1] - right_side.position_m[1]) ** 2
    ) ** 0.5


def _off_axis_distance_mm(hole: Any, camera_pose_in_world: Pose) -> float:
    """Deliğin, kameranın tam altındaki noktadan uzaklığı.

    Sapmanın bu uzaklıkla büyüyüp büyümediği, geometrik bir sistematiğin
    kaldığını gösterir.
    """
    return (
        (hole.center_pose_in_world.position_m[0] - camera_pose_in_world.position_m[0]) ** 2
        + (hole.center_pose_in_world.position_m[1] - camera_pose_in_world.position_m[1]) ** 2
    ) ** 0.5 * 1000.0


def _yaw_difference_deg(left_side: Pose, right_side: Pose) -> float:
    import math

    def yaw(pose: Pose) -> float:
        x, y, z, w = pose.orientation_quat
        return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))

    # Dikdörtgen plaka yarım turda simetriktir.
    difference = (yaw(left_side) - yaw(right_side) + math.pi / 2.0) % math.pi - math.pi / 2.0
    return math.degrees(difference)


def _evaluate_target(report: dict[str, Any], vision_cfg: dict) -> int:
    """Hedefe ulaşıldı mı — çıkış kodu bunu bildirir."""
    if "mean_error_mm" not in report:
        return 1

    target_avg = float(settings.get(vision_cfg, "measurement.target_mean_error_mm"))
    target_worst = float(settings.get(vision_cfg, "measurement.target_worst_error_mm"))
    # Kimlik ve hedef doğruluğu da kabul ölçütüdür: yanlış kimlik sapma
    # ölçüsünde GÖRÜNMEZ (kol komşu deliğe gider, tespit yine "yakın" çıkar),
    # o yüzden ayrıca şart koşulur.
    held = (
        report["mean_error_mm"] <= target_avg
        and report["worst_error_mm"] <= target_worst
        and report["missed"] == 0
        and report["misclassified"] == 0
        and report.get("invalid_fit") == 0
        and report.get("ambiguous_fit") == 0
        and report.get("identity_accuracy_percent") == 100.0
        and report.get("wrong_targets") == 0
    )
    log.event(
        _logger,
        "target_evaluation",
        held=held,
        target_mean_mm=target_avg,
        target_worst_mm=target_worst,
    )
    return 0 if held else 1


def _read_options(argv: Optional[list[str]]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Detector and matcher error measurement (PROJE.md §3)"
    )
    parser.add_argument(
        "--part", help="take the scene part recipe from here (e.g. parts/plate.yaml)"
    )
    parser.add_argument(
        "--rounds", type=int, default=None,
        help="number of rounds instead of the configured one (short CI run)",
    )
    parser.add_argument(
        "--no-yaw-prior", action="store_true",
        help="remove the orientation prior, to measure how often identity is ambiguous",
    )
    return parser.parse_args(argv)


if __name__ == "__main__":
    sys.exit(main())
