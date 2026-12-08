"""Senaryo koşucusu — tarifteki yetenekleri dizer ve sapmayı ölçer.

Bu dosyada **tek bir koordinat sayısı yoktur**. Nereye gidileceği görüntüden,
nasıl gidileceği tariften gelir. PROJE.md §4'ün "uygulama kodunda sabit
koordinat" yasağının sınavı budur: `git(0.3, 0.2, 0.1)` yazıldığı an ikinci
müşteride kod forklanmış olur.

Ölçtüğü şey §3'ün BİRİNCİL ölçütüdür: uç indiğinde delik merkezinden sapma.
Sayı tek başına yetmez, bileşenlerine ayrılır:

    toplam  = uç TCP'si (fiili)  ↔ gerçek delik merkezi
    ├─ hedef bileşeni = hedef poz ↔ gerçek delik merkezi   (görüntü hatası)
    └─ kol bileşeni   = uç TCP'si ↔ hedef poz              (kinematik+kontrol)

Ayrım olmazsa sapma büyüdüğünde nereye bakılacağı bilinmez.

Gerçek delik konumları YALNIZCA ölçüm içindir; senaryonun kendisi onları
görmez (sim/scene.py dosya başındaki nota bakınız).
"""

from __future__ import annotations

import argparse
import logging
import math
import statistics
import sys
from collections import Counter
from pathlib import Path
from typing import Any, Optional

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from common import (  # noqa: E402
    factory,
    log,  # noqa: E402
    part_model,
    settings,
)
from driver.base import DriverError  # noqa: E402
from skills import cycle  # noqa: E402
from skills import gate as gate_module  # noqa: E402
from skills import guard as guard_module
from skills.cell import Cell  # noqa: E402

_logger = logging.getLogger("app.scenario")


class Result:
    """Bir senaryo koşusunun biriktirilmiş ölçümleri."""

    def __init__(self) -> None:
        self.round_no = 0
        self.completed_rounds = 0
        self.failed_scans = 0

        # §3 birincil ölçüt ve bileşenleri (mm) — hepsi YATAY
        self.total_errors: list[float] = []
        self.target_components: list[float] = []
        self.arm_components: list[float] = []

        # DİKEY bileşen (mm), İŞARETLİ: negatif = plakaya bastırıyor,
        # pozitif = hedefe değmemiş. Yatay ölçütün yerine değil YANINA
        # tutulur — §3'teki bütün geçmiş sayılar yatay ve ölçüt
        # değiştirilirse hiçbiri eskisiyle karşılaştırılamaz.
        # İşaret korunur: ortalaması alınırken bastırma ile değmeme
        # birbirini götürmesin diye en derin ve en yüksek AYRI raporlanır.
        self.vertical_errors: list[float] = []

        self.hole_durations_s: list[float] = []
        self.round_durations_s: list[float] = []
        self.touch_record = 0
        self.failed_touches = 0
        self.reasons: Counter = Counter()
        # Hedef olmaması gereken bir deliğe gidildi mi — sapma ölçüsünde
        # ASLA görünmeyecek, ama üretimde parçayı bozacak hata.
        self.wrong_hole_visits = 0
        # Uç indi ama yakınında gerçek bir delik yok: tarif hayalet delik
        # içeriyor olabilir. Sapma ortalamasında GÖRÜNMEZ (o iniş hiç
        # sayılmaz), o yüzden ayrıca sayılır.
        self.unmatched_touches = 0

    def report(self) -> dict[str, Any]:
        if not self.total_errors:
            return {"status": "no hole was approached", "round": self.round_no}
        return {
            "round": self.round_no,
            "completed_rounds": self.completed_rounds,
            "failed_scan_count": self.failed_scans,
            "touches": self.touch_record,
            "failed_touches": self.failed_touches,
            "went_to_wrong_hole": self.wrong_hole_visits,
            "unmatched_touches": self.unmatched_touches,
            "reasons": dict(self.reasons),
            # --- §3 birincil ölçüt ---
            "total_mean_error_mm": _rounded(self.total_errors, statistics.mean),
            "total_median_error_mm": _rounded(self.total_errors, statistics.median),
            "total_worst_error_mm": _rounded(self.total_errors, max),
            # --- bileşenler ---
            "target_mean_mm": _rounded(self.target_components, statistics.mean),
            "target_worst_mm": _rounded(self.target_components, max),
            "arm_mean_mm": _rounded(self.arm_components, statistics.mean),
            "arm_worst_mm": _rounded(self.arm_components, max),
            # --- DİKEY bileşen (işaretli; negatif = bastırma) ---
            "vertical_mean_mm": _rounded(self.vertical_errors, statistics.mean),
            "vertical_deepest_mm": _rounded(self.vertical_errors, min),
            "vertical_highest_mm": _rounded(self.vertical_errors, max),
            "vertical_abs_worst_mm": _rounded(
                [abs(value) for value in self.vertical_errors], max
            ),
            "pressing_descents": sum(1 for value in self.vertical_errors if value < 0.0),
            # --- ikincil ölçütler (§3) ---
            "time_per_hole_s": _rounded(self.hole_durations_s, statistics.mean, 2),
            "round_time_s": _rounded(self.round_durations_s, statistics.mean, 2),
            # Dağılım: --fixed-part ile koşulduğunda tekrarlanabilirliktir.
            "error_std_mm": round(statistics.pstdev(self.total_errors), 4)
            if len(self.total_errors) > 1
            else None,
        }


def main(argv: Optional[list[str]] = None) -> int:
    options = _read_options(argv)

    robot_cfg = settings.load("robot.yaml")
    cell_cfg = settings.load("cell.yaml")
    vision_cfg = settings.load("vision.yaml")
    scenario_cfg = settings.load(options.scenario)
    log.setup(settings.get(cell_cfg, "log"))

    # Senaryo penceresiz koşar; GUI istenirse ayardan değil bayraktan gelir
    # çünkü bu bir ölçüm koşusudur, gösteri değil.
    cell_cfg["simulation"]["gui"] = options.gui
    cell_cfg["simulation"]["real_time"] = options.gui

    arm = factory.make_robot_driver(robot_cfg, cell_cfg)
    arm.connect()
    camera = factory.make_camera(cell_cfg, arm)
    camera.connect()
    part_scene = factory.make_part_scene(cell_cfg, arm)
    if part_scene is None:
        log.error(_logger, "measurement_not_possible", reason="no_true_position_on_a_real_cell")
        return 1

    # Parça tarifi normalde senaryodan gelir; --part onu geçersiz kılar.
    # Öğretme modunun ürettiği tarifi sınamanın yolu budur (Faz B, B3):
    # SAHNE gerçek plakayı koyar (cell.yaml'dan), SİSTEM öğretilmiş tarifle
    # onu bulmaya çalışır. İkisinin ayrı olması testin bütün anlamı —
    # aynı dosya olsaydı sistem kendi kendini doğrulamış olurdu.
    part_cfg = settings.load(
        options.part or settings.get(scenario_cfg, "scenario.part")
    )
    cell = Cell(
        arm=arm,
        camera=camera,
        detector=factory.make_detector(vision_cfg, part_cfg, cell_cfg),
        model=part_model.load(part_cfg),
        robot_cfg=robot_cfg,
        cell_cfg=cell_cfg,
        vision_cfg=vision_cfg,
        # Kapı TARİFTEN kurulur: müdahale sınıfı bir hatada operatörsüz
        # koşunun ne yapacağını senaryo söyler (senaryo.otomatik_cevap).
        gate=gate_module.from_settings(scenario_cfg),
    )

    result = Result()
    log.event(
        _logger,
        "scenario_started",
        name=settings.get(scenario_cfg, "scenario.name"),
        round_no=options.rounds,
    )

    try:
        # Tekrarlanabilirlik ölçümünde parça SABİT durur. Doğruluk ile
        # tekrarlanabilirlik farklı şeylerdir (PROJE.md §15): kamera
        # doğruluğu düzeltir, tekrarlanabilirliği DÜZELTEMEZ. Parça
        # oynarken ölçülen dağılım ikisinin toplamıdır; ayırmak için
        # fikstürsüzlüğü kapatmak gerekir.
        fixed_pose = part_scene.place() if options.fixed_part else None
        for _ in range(options.rounds):
            result.round_no += 1
            part_scene.place(fixed_pose)
            _run_round(cell, scenario_cfg, part_scene, result)
    except DriverError as error_of:
        log.error(
            _logger, "scenario_interrupted", reason=type(error_of).__name__, message=str(error_of)
        )
        return 1
    finally:
        camera.disconnect()
        arm.disconnect()

    report = result.report()
    guard_module.clearance_report(cell.guard)
    log.event(_logger, "scenario_done", **report)
    return _evaluate_target(report, vision_cfg, scenario_cfg)


def _run_round(cell: Cell, scenario_cfg: dict, part_scene: Any, result: Result) -> None:
    """Bir tur koşar ve ÖLÇÜMÜ ekler.

    Çevrimin kendisi skills/cycle.py'dedir ve gerçek delik konumlarını
    görmez; ölçüm burada, sonucun üstüne eklenir. Ayrım sayesinde operatör
    ekranı (app/panel.py) aynı çevrimi ölçüm olmadan koşabiliyor — gerçek
    hücrede ölçülecek bir "gerçek konum" yoktur.
    """
    round_no = cycle.run_one_round(cell, scenario_cfg)

    if round_no.failed_scan is not None:
        result.failed_scans += 1
        result.reasons[round_no.failed_scan.reason] += 1
        return

    for record in round_no.tours:
        _measure_touches(
            record.tour, record.scan, part_scene, result, cell.vision_cfg
        )

    if round_no.completed:
        result.completed_rounds += 1
        result.round_durations_s.append(round_no.round_duration_s)


def _measure_touches(
    tour: Any, scan_result: Any, part_scene: Any, result: Result, vision_cfg: dict
) -> None:
    """Her inişi §3'ün birincil ölçütüne çevirir.

    Gerçek delik konumları buradan okunur — senaryonun kendisi onları
    görmez. Bu ayrım şart: ölçüm için gereken bilgiyi karar yoluna sokmak,
    simülasyonda çalışıp gerçekte çalışmayan bir sistem üretir.

    Gerçek delik ADA göre değil KONUMA göre bulunur. Ad tabanlı eşleme,
    tarifin sahneyle aynı delik adlarını kullanmasını şart koşar; öğretme
    modunun ürettiği tarifte (Faz B) adlar `hole_0`, `hole_1`... olur ve
    sahnenin `vida_0_0` adlarını tutmaz — tutması da BEKLENMEZ, öğretme
    sahnenin iç adlarını bilmez ve bilmemelidir. Ad eşlemesi kullanıldığında
    bu sessizce "hiçbir deliğe inilmedi" olarak görünüyordu: kol aslında üç
    deliğe de inmişti, ölçüm onları tanıyamadı (ölçüldü).
    """
    truths = part_scene.holes()
    target_poses = {target.model_name: target.pose_in_world for target in scan_result.targets}
    match_factor = float(settings.get(vision_cfg, "measurement.match_radius_factor"))

    for touch_record in tour.touches:
        result.touch_record += 1
        result.reasons[touch_record.reason] += 1
        if not touch_record.success:
            result.failed_touches += 1
            continue

        actual = _find_true_hole(touch_record, truths, match_factor)
        if actual is None:
            result.unmatched_touches += 1
            continue

        # Hedef olmaması gereken bir deliğe gidildi mi.
        if actual.state != "empty" or actual.kind != "screw":
            result.wrong_hole_visits += 1

        true_xy = actual.center_pose_in_world.position_m[:2]
        tip_xy = touch_record.tip_pose_in_world.position_m[:2]
        target_pose = target_poses.get(touch_record.model_name)

        result.total_errors.append(math.dist(tip_xy, true_xy) * 1000.0)
        result.arm_components.append(touch_record.error_m * 1000.0)
        result.vertical_errors.append(touch_record.vertical_error_m * 1000.0)
        if target_pose is not None:
            result.target_components.append(
                math.dist(target_pose.position_m[:2], true_xy) * 1000.0
            )
        result.hole_durations_s.append(touch_record.duration_s)


def _find_true_hole(touch_record: Any, truths: Any, match_factor: float) -> Any:
    """Ucun indiği noktaya en yakın gerçek deliği bulur.

    Eşik delik yarıçapının katıdır (config/vision.yaml: measurement.match_radius_factor).
    Bu bir KALİTE ölçütü değil EŞLEME ölçütüdür: "bu iniş hangi deliğe aitti"
    sorusunu cevaplar, "iyi mi" sorusunu değil. Kalite ayrıca ölçülür — ikisi
    karıştırılırsa kötü bir sistem her inişi bir deliğe eşleyip iyi görünür.
    """
    tip_xy = touch_record.tip_pose_in_world.position_m[:2]
    nearest, nearest_dist = None, float("inf")
    for hole in truths:
        dist_value = math.dist(tip_xy, hole.center_pose_in_world.position_m[:2])
        if dist_value < nearest_dist:
            nearest, nearest_dist = hole, dist_value

    if nearest is None:
        return None
    return nearest if nearest_dist <= nearest.diameter_m / 2.0 * match_factor else None


def cycle_time_exceeded(
    report: dict[str, Any], scenario_cfg: dict
) -> Optional[float]:
    """Çevrim süresi regresyon sınırını aştı mı; aştıysa SINIRI döner.

    Sınır bir HEDEF DEĞİL (§3'ün hedef alanı boş ve öyle kalıyor — onu ilk
    gerçek işin şartnamesi belirleyecek). Yaptığı iş BOZULMAYI yakalamak:
    doğrusal hızı düşüren, yaklaşma yüksekliğini artıran ya da yola bir adım
    ekleyen bir değişiklik çevrim süresini uzatır ve bu bugüne kadar hiçbir
    yerde görünmüyordu — araç sayıyı basıyor, kimse bakmıyordu.

    Süre DUVAR SAATİ DEĞİL, sürücünün kendi zaman damgasından geliyor
    (skills/tour.py), yani simülasyonda adım sayısı x dt. Makineden ve
    CI yükünden bağımsız; iki ayrı koşu birebir aynı sayıyı veriyor.
    """
    limit = settings.if_present(scenario_cfg, "scenario.max_time_per_hole_s")
    measured = report.get("time_per_hole_s")
    if limit is None or measured is None:
        return None
    return float(limit) if float(measured) > float(limit) else None


def _evaluate_target(
    report: dict[str, Any], vision_cfg: dict, scenario_cfg: dict
) -> int:
    """Hedefe ulaşıldı mı — çıkış kodu bunu bildirir."""
    if "total_mean_error_mm" not in report:
        return 1

    target_avg = float(settings.get(vision_cfg, "measurement.target_mean_error_mm"))
    target_worst = float(settings.get(vision_cfg, "measurement.target_worst_error_mm"))
    exceeded_limit = cycle_time_exceeded(report, scenario_cfg)
    held = (
        report["total_mean_error_mm"] <= target_avg
        and report["total_worst_error_mm"] <= target_worst
        and report["failed_touches"] == 0
        and report["failed_scan_count"] == 0
        and report["went_to_wrong_hole"] == 0
        and report["unmatched_touches"] == 0
        and exceeded_limit is None
    )
    log.event(
        _logger,
        "target_evaluation",
        held=held,
        target_mean_mm=target_avg,
        target_worst_mm=target_worst,
        cycle_time_limit_s=exceeded_limit if exceeded_limit is not None else "-",
    )
    return 0 if held else 1


def _rounded(values: list[float], function, digits: int = 4):
    """Boş listede None — "ölçülmedi" ile "sıfır çıktı" karışmasın."""
    return round(function(values), digits) if values else None


def _read_options(argv: Optional[list[str]]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Scenario runner and error measurement")
    parser.add_argument(
        "--rounds", type=int, default=5,
        help="number of rounds (each round puts the part in a new pose)",
    )
    parser.add_argument(
        "--scenario", default="scenarios/hole_tour.yaml", help="scenario recipe file",
    )
    parser.add_argument(
        "--part",
        help="take the part recipe from here instead of the scenario (e.g. a taught recipe)",
    )
    parser.add_argument(
        "--gui", action="store_true", help="open a window and run in real time (demonstration)",
    )
    parser.add_argument(
        "--fixed-part", action="store_true",
        help=(
            "put the part in the same pose every round (repeatability measurement: removes the "
            "fixtureless placement and measures the arm alone)"
        ),
    )
    return parser.parse_args(argv)


if __name__ == "__main__":
    sys.exit(main())
