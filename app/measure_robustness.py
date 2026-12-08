"""Dedektör nerede kopuyor — sentetik bozunum süpürmesi (PROJE.md §3, Faz 15).

ÜRETİM KODU DEĞİŞMEZ. Bu araç, kamera ile dedektör ARASINA girip kareyi
bozar ve şiddeti artırarak kopma noktasını arar. Dedektör bozunumdan
habersizdir; ölçtüğümüz şey bugünkü hâlinin dayanıklılığıdır.

NEDEN ŞİMDİ: bugünkü bütün eşikler PyBullet'ın gürültüsüz, gölgesiz, tek
parçalı sahnesine göre ayarlı. Gerçek kamera geldiğinde hangi sürprizin
çıkacağını önceden bilmek, o gün "kalibrasyon mu yanlış, mercek mi kötü, kod
mu eksik" sorusunu aynı anda sormaktan ucuzdur.

ÇIKTI KAYITTIR, DÜZELTME DEĞİL. Hangi bozunumun düzeltileceği ayrı ve
sonraki bir karardır — ölçmeden düzeltmek, simülasyonda kazanıp gerçekte
kaybetmektir.

    .venv/bin/python app/measure_robustness.py
    .venv/bin/python app/measure_robustness.py --degradation gama parlama
"""

from __future__ import annotations

import argparse
import dataclasses
import logging
import statistics
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Optional

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from common import (  # noqa: E402
    factory,
    log,  # noqa: E402
    settings,
)
from driver.base import DriverError, Pose, StatusCode  # noqa: E402
from driver.camera import Frame  # noqa: E402
from vision import degradation as degradation_module  # noqa: E402
from vision.detector import KIND_HOLE  # noqa: E402

_logger = logging.getLogger("app.dayaniklilik")


@dataclass
class LevelResult:
    """Bir bozunum şiddetinde toplanan sayılar."""

    severity: float
    true_holes: int = 0
    missed: int = 0
    false_detections: int = 0
    errors_mm: list[float] = field(default_factory=list)

    @property
    def mean_error_mm(self) -> float:
        return statistics.mean(self.errors_mm) if self.errors_mm else 0.0

    @property
    def worst_error_mm(self) -> float:
        return max(self.errors_mm) if self.errors_mm else 0.0

    @property
    def found_ratio(self) -> float:
        if self.true_holes == 0:
            return 0.0
        return (self.true_holes - self.missed) / self.true_holes


def is_breakdown(
    level: LevelResult,
    max_missed: int,
    max_false: int,
    target_mean_mm: float,
    target_worst_mm: float,
    invisibility_expected: bool = False,
) -> str:
    """Bu şiddet kopma sayılır mı; sayılıyorsa SEBEBİ döner, yoksa boş dize.

    Sebep döndürmek kasıtlı: "koptu" demek yetmez, ölçümü okuyan kişi neyin
    koptuğunu bilmeli. Kaçırılan delik ile büyüyen sapma bambaşka iki
    arızadır — biri kolu deliğe hiç göndermez, öteki yanlış yere gönderir.

    `gorunmezlik_bekleniyor`: örtüşme ve kadraj kaymasında delik KAYBI
    beklenen sonuçtur, kusur değil — delik gerçekten görünmüyor ve
    görünmeyeni bulmadı diye dedektöre "koptu" demek yanlış olur. O iki
    bozunumda sorulan soru şudur: görünmeye devam eden delikler hâlâ doğru
    okunuyor mu, ve olmayan delik uyduruluyor mu.
    """
    if not invisibility_expected and level.missed > max_missed:
        return f"kacirilan={level.missed}"
    if level.false_detections > max_false:
        return f"yanlis_tespit={level.false_detections}"
    if level.mean_error_mm > target_mean_mm:
        return f"ortalama_sapma={level.mean_error_mm:.3f}mm"
    if level.worst_error_mm > target_worst_mm:
        return f"en_kotu_sapma={level.worst_error_mm:.3f}mm"
    return ""


def _degraded_frame(frame: Frame, name: str, severity: float, intrinsics_of=None) -> Frame:
    """Kareyi bozar. Kadraj kayması burada UYGULANMAZ — parça dünyada kayar."""
    if severity == 0.0 and name not in (
        degradation_module.GAMMA_DARKEN,
        degradation_module.GAMMA_BRIGHTEN,
    ):
        return frame
    return Frame(
        color=degradation_module.apply(frame.color, name, severity, intrinsics_of),
        depth_m=frame.depth_m,
        timestamp_s=frame.timestamp_s,
    )


def _measure_round(
    detector,
    camera,
    part_scene,
    level: LevelResult,
    name: str,
    match_factor: float,
) -> None:
    camera_pose_in_world = camera.get_pose_in_world()
    frame = camera.capture_frame()
    intrinsics_of = camera.intrinsics_of()
    if name in degradation_module.IMAGE_DEGRADATIONS:
        frame = _degraded_frame(frame, name, level.severity, intrinsics_of)
    if name == degradation_module.LENS_DISTORTION_CALIBRATED:
        # Kalibrasyon bükülmeyi BİLİYOR: dedektöre aynı k1 verilir. Bilmeyen
        # durum (`mercek_bukulmesi`) iç parametrelere dokunmaz.
        intrinsics_of = dataclasses.replace(
            intrinsics_of, distortion=(-level.severity, 0.0, 0.0, 0.0, 0.0)
        )

    detections = detector.find(frame, intrinsics_of, camera_pose_in_world)
    hole_detections = [t for t in detections if t.kind == KIND_HOLE]

    true_hole_list = list(part_scene.holes())
    level.true_holes += len(true_hole_list)
    matches: set[str] = set()

    for detection in hole_detections:
        nearest, dist_m = None, float("inf")
        for hole in true_hole_list:
            difference = _horizontal_distance_m(detection.pose_in_world, hole.center_pose_in_world)
            if difference < dist_m:
                nearest, dist_m = hole, difference
        if nearest is None or dist_m > (nearest.diameter_m / 2.0) * match_factor:
            level.false_detections += 1
            continue
        matches.add(nearest.name)
        level.errors_mm.append(dist_m * 1000.0)

    level.missed += sum(1 for d in true_hole_list if d.name not in matches)


def _horizontal_distance_m(left_side: Pose, right_side: Pose) -> float:
    return float(
        ((left_side.position_m[0] - right_side.position_m[0]) ** 2
         + (left_side.position_m[1] - right_side.position_m[1]) ** 2) ** 0.5
    )


def _placement_pose(part_scene, cell_cfg, part_cfg, shift_m: float) -> Optional[Pose]:
    """Kadraj kayması için parçanın dünyadaki yeri — zarf merkezinden itilmiş.

    Görüntüyü ötelemek yerine parça kaydırılıyor: boşalan piksellere olmayan
    bir içerik uydurmak ölçümü yalancı yapardı. Parçayı gerçekten kadrajın
    dışına itmek ise kameranın göreceği şeyin ta kendisidir.
    """
    if shift_m == 0.0:
        return None
    interval = settings.if_present(part_cfg, "simulasyon.yerlesim.rastgele")
    if interval is None:
        interval = settings.get(
            cell_cfg, "hucre.parca.simulasyon_varsayilanlari.yerlesim.rastgele"
        )
    x_low, x_high = (float(d) for d in settings.get(interval, "x_araligi_m"))
    y_low, y_high = (float(d) for d in settings.get(interval, "y_araligi_m"))
    z = float(settings.get(cell_cfg, "hucre.calisma_yuzeyi_yuksekligi_m")) + float(
        settings.get(part_cfg, "parca.govde.boyut_m")[2]
    ) / 2.0
    # Kayma +y yönünde: tarama_merkez pozunda kamera oraya bakıyor ve parça
    # o eksende kadrajdan çıkıyor.
    return Pose.from_rpy(
        [(x_low + x_high) / 2.0, (y_low + y_high) / 2.0 + shift_m, z],
        [0.0, 0.0, 0.0],
    )


def _sweep_degradation(
    name: str,
    severities: list[float],
    cell: dict[str, Any],
    setting: dict[str, Any],
) -> list[tuple[LevelResult, str]]:
    lines: list[tuple[LevelResult, str]] = []
    for severity in severities:
        level = LevelResult(severity=float(severity))
        for _ in range(setting["tur_sayisi"]):
            pose = None
            if name == degradation_module.FRAMING_SHIFT:
                pose = _placement_pose(
                    cell["sahne"], cell["hucre_cfg"], cell["parca_cfg"], float(severity)
                )
            cell["sahne"].place(pose)
            _measure_round(
                cell["dedektor"], cell["kamera"], cell["sahne"],
                level, name, setting["eslesme_kati"],
            )
        reason = is_breakdown(
            level, setting["azami_kacirilan"], setting["azami_yanlis_tespit"],
            setting["hedef_ortalama_mm"], setting["hedef_en_kotu_mm"],
            invisibility_expected=name in setting["gorunmezlik_bekleniyor"],
        )
        lines.append((level, reason))
        log.event(
            _logger, "dayaniklilik_seviyesi", degradation=name, severity=float(severity),
            found_ratio=round(level.found_ratio, 3),
            missed=level.missed, false_detections=level.false_detections,
            mean_error_mm=round(level.mean_error_mm, 3),
            worst_error_mm=round(level.worst_error_mm, 3),
            drops=reason or "-",
        )
        if reason:
            # Kopma noktası bulundu; daha yüksek şiddet yeni bilgi vermez.
            break
    return lines


def _write_table(name: str, lines: list[tuple[LevelResult, str]]) -> None:
    print(f"\n### {name}")
    print(f"{'siddet':>8} {'bulunma':>8} {'kacirilan':>10} {'yanlis':>7} "
          f"{'ort_mm':>8} {'en_kotu_mm':>11}  kopma")
    for level, reason in lines:
        print(
            f"{level.severity:8.2f} {level.found_ratio:7.0%} "
            f"{level.missed:10d} {level.false_detections:7d} "
            f"{level.mean_error_mm:8.3f} {level.worst_error_mm:11.3f}"
            f"  {reason or '-'}"
        )
    breaking = [s for s, reason in lines if reason]
    if breaking:
        print(f"  -> KOPMA {breaking[0].severity:g} seviyesinde")
    else:
        print(f"  -> denenen en yuksek seviyede ({lines[-1][0].severity:g}) KOPMADI")


def main(argv: Optional[list[str]] = None) -> int:
    options = _read_options(argv)

    robot_cfg = settings.load("robot.yaml")
    cell_cfg = settings.load("cell.yaml")
    vision_cfg = settings.load("vision.yaml")
    log.setup(settings.get(cell_cfg, "log"))
    cell_cfg["simulasyon"]["gui"] = False
    cell_cfg["simulasyon"]["gercek_zamanli"] = False

    arm = factory.make_robot_driver(robot_cfg, cell_cfg)
    arm.connect()
    camera = factory.make_camera(cell_cfg, arm)
    camera.connect()
    part_scene = factory.make_part_scene(cell_cfg, arm)
    if part_scene is None:
        log.error(_logger, "olcum_yapilamaz", reason="gercek_konum_bilinmiyor")
        return 1

    part_cfg = settings.load(settings.get(cell_cfg, "hucre.parca.tanim_dosyasi"))
    detector = factory.make_detector(vision_cfg, part_cfg, cell_cfg)

    recipes_path = settings.get(vision_cfg, "dayaniklilik")
    setting = {
        "tur_sayisi": int(settings.get(recipes_path, "tur_sayisi")),
        "azami_kacirilan": int(settings.get(recipes_path, "azami_kacirilan")),
        "azami_yanlis_tespit": int(settings.get(recipes_path, "azami_yanlis_tespit")),
        # Sapma sınırı §3'ün hedefinden gelir, burada tekrar yazılmaz.
        "hedef_ortalama_mm": float(settings.get(vision_cfg, "olcum.hedef_ortalama_sapma_mm")),
        "hedef_en_kotu_mm": float(settings.get(vision_cfg, "olcum.hedef_en_kotu_sapma_mm")),
        "eslesme_kati": float(settings.get(vision_cfg, "olcum.eslesme_yaricap_kati")),
        "gorunmezlik_bekleniyor": set(settings.get(recipes_path, "gorunmezlik_bekleniyor")),
    }
    degradations = settings.get(recipes_path, "bozunumlar")
    chosen = options.degradation or list(degradations)

    cell = {
        "dedektor": detector, "kamera": camera, "sahne": part_scene,
        "hucre_cfg": cell_cfg, "parca_cfg": part_cfg,
    }

    try:
        if not _go_to_scan_pose(arm, robot_cfg, cell_cfg):
            log.error(_logger, "tarama_pozuna_gidilemedi")
            return 1
        log.event(
            _logger, "dayaniklilik_basladi",
            degradation=len(chosen), round_no=setting["tur_sayisi"],
        )
        summary = {}
        for name in chosen:
            if name not in degradations:
                log.error(_logger, "bilinmeyen_bozunum", degradation=name)
                return 1
            lines = _sweep_degradation(
                name, list(settings.get(degradations, name)), cell, setting
            )
            _write_table(name, lines)
            breaking = [s for s, reason in lines if reason]
            summary[name] = breaking[0].severity if breaking else None
    except DriverError as error_of:
        log.error(
            _logger, "dayaniklilik_kesildi",
            reason=type(error_of).__name__, message=str(error_of),
        )
        return 1
    finally:
        camera.disconnect()
        arm.disconnect()

    log.event(
        _logger,
        "dayaniklilik_bitti",
        **{
            name: ("kopmadi" if severity is None else severity)
            for name, severity in summary.items()
        },
    )
    return 0


def _go_to_scan_pose(arm, robot_cfg: dict, cell_cfg: dict) -> bool:
    arm.move_joints(settings.get(robot_cfg, "robot.baslangic_eklem_acilari_rad"))
    while not arm.is_done():
        pass
    scan = settings.get(cell_cfg, "tarama.pozlar")[0]
    arm.move_to_pose(
        Pose.from_rpy(settings.get(scan, "konum_m"), settings.get(scan, "rpy_rad"))
    )
    while not arm.is_done():
        pass
    return arm.get_state().state is StatusCode.READY


def _read_options(argv: Optional[list[str]]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Dedektörün sentetik bozunumlar altında kopma noktalarını ölçer"
    )
    parser.add_argument(
        "--degradation", nargs="+",
        help="yalnız bu bozunumlar süpürülür (varsayılan: hepsi)",
    )
    return parser.parse_args(argv)


if __name__ == "__main__":
    sys.exit(main())
