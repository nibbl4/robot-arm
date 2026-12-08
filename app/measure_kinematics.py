"""FK/IK doğrulaması — PROJE.md §8 adım 2'yi sayıya çevirir.

Sorulan soru: **erişilebilir olduğu bilinen** bir poz verildiğinde çözücü onu
ne kadar tutturuyor, ne sıklıkla pes ediyor ve hangi duruşla cevap veriyor?

Yöntem, tur başına:

1. Eklem limitleri içinde rastgele bir duruş üretilir.
2. O duruşun TCP pozu ileri kinematikle hesaplanır — **hedef budur.**
   Hedefin erişilebilir olduğu böylece garanti edilir. Rastgele kartezyen poz
   üretmek çoğunlukla çalışma alanı dışına düşer; ölçülen şey çözücünün hatası
   değil "hedef zaten erişilemezdi" olur.
3. Ters kinematik o pozu çözer.
4. Çözüm ileri kinematikle geri hesaplanır, hedefle karşılaştırılır.

İki tohumlama ilkesi AYNI hedefler üzerinde ölçülür, çünkü çözücünün hatası
tek bir sayı değildir — nereden başladığına bağlıdır:

- **uzak tohum:** kol başlangıç duruşundadır, hedefle ilgisi yoktur. Kolun
  çalışma alanının öbür ucundaki bir poza ilk gidişidir; zor durum.
- **yakın tohum:** kol hedef duruşun yakınındadır (ayardaki gürültü kadar).
  İnce yaklaşma anıdır — §3'teki 0.073 mm'lik "kol bileşeni" buradan gelir.

Hedef duruşun kendisiyle tohumlamak ölçülmez: o, cevabı çözücüye söylemektir.

BU SAYI SİMÜLASYONDANDIR. PyBullet çözücüsünün kendi tutarlılığını ölçer.
Gerçek koldaki kinematik hata buradan çıkmaz — o, kalibre edilmiş uzuv
uzunluklarıyla Faz 7'de ölçülür (PROJE.md §9). Buradaki sayı alt sınırdır.

Kol hareket etmez: bütün hesap kinematik ikiz üzerinde yapılır.
"""

from __future__ import annotations

import argparse
import logging
import random
import statistics
import sys
from pathlib import Path
from typing import Any, Sequence

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from common import (  # noqa: E402
    factory,
    log,  # noqa: E402
    settings,
)
from driver.base import DriverError, IKUnsolvable, Pose, RobotDriver  # noqa: E402

_logger = logging.getLogger("app.measure_kinematics")

# Tohumlama ilkelerinin adları. Rapor anahtarlarında da bunlar kullanılır.
FAR_SEED = "far_seed"
NEAR_SEED = "near_seed"

# Çalışma alanı kırılımında kaç kuşak olacağı. Kuşak SINIRLARI sabit değildir:
# örneklenen yarıçapların dilimlerinden türetilir, böylece kuşaklar bu kola ve
# bu limitlere göre kendiliğinden oluşur.
BAND_COUNT = 3


class Strategy:
    """Bir tohumlama ilkesinin biriktirilmiş sonuçları."""

    def __init__(self, name: str) -> None:
        self.name = name
        self.position_errors_mm: list[float] = []
        self.orientation_errors_mrad: list[float] = []
        self.configuration_jumps_rad: list[float] = []
        # Hedefin yarıçapı — kırılım için sapmalarla aynı sırada tutulur.
        self.radii_m: list[float] = []
        self.unsolved = 0
        self.round_no = 0

    def record_success(
        self,
        position_error_m: float,
        orientation_error_rad: float,
        configuration_jump_rad: float,
        radius_m: float,
    ) -> None:
        self.round_no += 1
        self.position_errors_mm.append(position_error_m * 1000.0)
        self.orientation_errors_mrad.append(orientation_error_rad * 1000.0)
        self.configuration_jumps_rad.append(configuration_jump_rad)
        self.radii_m.append(radius_m)

    def record_unsolved(self) -> None:
        self.round_no += 1
        self.unsolved += 1

    def unsolved_ratio(self) -> float:
        return self.unsolved / self.round_no if self.round_no else 0.0

    def report(self) -> dict[str, Any]:
        report: dict[str, Any] = {
            "round": self.round_no,
            "unsolved": self.unsolved,
            "unsolved_ratio": round(self.unsolved_ratio(), 4),
        }
        report.update(_distribution("position_mm", self.position_errors_mm))
        report.update(_distribution("orientation_mrad", self.orientation_errors_mrad))
        report.update(_distribution("posture_jump_rad", self.configuration_jumps_rad))
        return report

    def bands(self) -> list[dict[str, Any]]:
        """Sapmayı hedefin yarıçapına göre kuşaklara böler.

        Tek ortalama, çözücünün nerede bozulduğunu gizler: çalışma alanının
        sınırındaki birkaç kötü poz binlerce iyi pozun içinde kaybolur.
        """
        if len(self.radii_m) < BAND_COUNT:
            return []

        ordered = sorted(self.radii_m)
        # Kuşak sınırları örneklenen veriden gelir; kodda sabit mesafe yoktur.
        bounds = [
            ordered[len(ordered) * (order + 1) // BAND_COUNT - 1]
            for order in range(BAND_COUNT)
        ]

        buckets: list[list[float]] = [[] for _ in range(BAND_COUNT)]
        for radius, deviation in zip(self.radii_m, self.position_errors_mm):
            for order, limit in enumerate(bounds):
                if radius <= limit:
                    buckets[order].append(deviation)
                    break

        output: list[dict[str, Any]] = []
        lower = ordered[0]
        for order, bucket in enumerate(buckets):
            if bucket:
                output.append(
                    {
                        "radius_low_m": round(lower, 3),
                        "radius_high_m": round(bounds[order], 3),
                        "count": len(bucket),
                        "mean_mm": round(statistics.fmean(bucket), 5),
                        "worst_mm": round(max(bucket), 5),
                    }
                )
            lower = bounds[order]
        return output


def _distribution(prefix: str, values: Sequence[float]) -> dict[str, float]:
    """Ortalama / p95 / en kötü. Tek başına ortalama yanıltıcıdır."""
    if not values:
        return {}
    ordered = sorted(values)
    # p95 için indeks: en az bir eleman kalacak biçimde kırpılır.
    p95_index = min(len(ordered) - 1, int(len(ordered) * 0.95))
    return {
        f"{prefix}_mean": round(statistics.fmean(ordered), 5),
        f"{prefix}_p95": round(ordered[p95_index], 5),
        f"{prefix}_worst": round(ordered[-1], 5),
    }


def _random_configuration(
    limits: Sequence[tuple[float, float]], maker: random.Random
) -> list[float]:
    """Eklem limitleri içinde düzgün dağılımlı rastgele duruş."""
    return [maker.uniform(lower, upper) for lower, upper in limits]


def _near_seed(
    configuration: Sequence[float],
    limits: Sequence[tuple[float, float]],
    noise_rad: float,
    maker: random.Random,
) -> list[float]:
    """Hedef duruşun yakınındaki bir tohum. Limit dışına taşmaz."""
    return [
        min(upper, max(lower, angle + maker.uniform(-noise_rad, noise_rad)))
        for angle, (lower, upper) in zip(configuration, limits)
    ]


def _configuration_jump_rad(solution: Sequence[float], generated: Sequence[float]) -> float:
    """Çözümün, hedefi üreten duruştan eklem başına en büyük farkı.

    Hata DEĞİLDİR: aynı poza birden çok duruş çözüm olabilir ve çözücünün
    başka bir duruş bulması yanlış değildir. Ama gerçek kolda önemlidir —
    kol beklenmedik bir duruşa geçerek çevresine çarpabilir.
    """
    return max(abs(a - b) for a, b in zip(solution, generated))


def _radius_m(pose: Pose) -> float:
    """Robot tabanı ekseninden yatay uzaklık."""
    x, y, _ = pose.position_m
    return (x * x + y * y) ** 0.5


def _measure_round(
    arm: RobotDriver,
    target: Pose,
    generated_configuration: Sequence[float],
    seed: Sequence[float],
    strategy: Strategy,
) -> None:
    """Tek hedefi tek tohumlama ilkesiyle çözer ve sonucu biriktirir."""
    try:
        solution = arm.inverse_kinematics(target, seed_angles_rad=seed)
    except IKUnsolvable:
        # Hedefin erişilebilir olduğu KESİN — onu bir duruştan ürettik.
        # Buradaki her sayım çözücünün kendi başarısızlığıdır.
        strategy.record_unsolved()
        return

    back_pose = arm.forward_kinematics(solution)
    strategy.record_success(
        position_error_m=back_pose.position_distance_m(target),
        orientation_error_rad=back_pose.angle_distance_rad(target),
        configuration_jump_rad=_configuration_jump_rad(solution, generated_configuration),
        radius_m=_radius_m(target),
    )


def perform_scan(
    arm: RobotDriver,
    robot_cfg: dict[str, Any],
    round_count: int,
    random_seed: int,
) -> dict[str, Strategy]:
    """Taramayı koşar ve ilke adına göre sonuçları döndürür.

    Testten de çağrılabilsin diye main()'den ayrıdır: aynı ölçüm hem araçta
    hem regresyon testinde koşar, iki ayrı uygulama olmaz.
    """
    limits = arm.joint_limits_rad()
    start_configuration = list(settings.get(robot_cfg, "robot.start_joint_angles_rad"))
    noise_rad = float(settings.get(robot_cfg, "ik.verification.near_seed_noise_rad"))

    maker = random.Random(random_seed)
    strategies = {FAR_SEED: Strategy(FAR_SEED), NEAR_SEED: Strategy(NEAR_SEED)}

    for _ in range(round_count):
        generated_configuration = _random_configuration(limits, maker)
        target = arm.forward_kinematics(generated_configuration)

        # İki ilke AYNI hedef üzerinde ölçülür; aradaki fark yalnız tohumdur.
        _measure_round(
            arm, target, generated_configuration, start_configuration, strategies[FAR_SEED]
        )
        _measure_round(
            arm,
            target,
            generated_configuration,
            _near_seed(generated_configuration, limits, noise_rad, maker),
            strategies[NEAR_SEED],
        )

    return strategies


def evaluate_thresholds(strategies: dict[str, Strategy], robot_cfg: dict[str, Any]) -> list[str]:
    """Eşiği aşan ölçüleri döndürür. Boş liste = geçti.

    Eşikler ilke başına ayrıdır: uzak ve yakın tohumun çözümsüz oranları
    beş kat farklıdır, ortak bir eşik ikisinden birini işe yaramaz kılar.

    Eşik tanımlı değilse ölçüm yine raporlanır ve geçmiş sayılır — eşikler
    ilk kez ÖLÇTÜKTEN sonra yazılır.
    """
    thresholds = settings.if_present(robot_cfg, "ik.verification.thresholds", None)
    if not thresholds:
        log.warning(_logger, "threshold_undefined", reason="ik.verification.thresholds is empty")
        return []

    exceeding: list[str] = []
    for name, strategy in strategies.items():
        strategy_threshold = settings.get(thresholds, name)
        report = strategy.report()
        measured_ones = (
            ("position_mm_worst", report.get("position_mm_worst", 0.0),
             float(settings.get(strategy_threshold, "max_position_error_m")) * 1000.0),
            ("orientation_mrad_worst", report.get("orientation_mrad_worst", 0.0),
             float(settings.get(strategy_threshold, "max_orientation_error_rad")) * 1000.0),
            ("unsolved_ratio", report["unsolved_ratio"],
             float(settings.get(strategy_threshold, "max_unsolved_ratio"))),
        )
        for dimension, measured, limit in measured_ones:
            if measured > limit:
                exceeding.append(f"{name}.{dimension}: {measured} > {limit}")
                log.error(
                    _logger,
                    "threshold_exceeded",
                    strategy=name,
                    dimension=dimension,
                    measured=measured,
                    limit=limit,
                )
    return exceeding


def main() -> int:
    parser = argparse.ArgumentParser(description="FK/IK verification (PROJE.md §8, step 2)")
    parser.add_argument("--rounds", type=int, default=None, help=(
        "number of rounds (overrides the setting)"
    ))
    parser.add_argument("--seed", type=int, default=None, help=(
        "random seed (overrides the setting)"
    ))
    options = parser.parse_args()

    robot_cfg = settings.load("robot.yaml")
    cell_cfg = settings.load("cell.yaml")
    log.setup(settings.get(cell_cfg, "log"))

    # Ölçüm penceresiz ve gerçek zamansız koşar; kol zaten hiç hareket etmiyor.
    cell_cfg["simulation"]["gui"] = False
    cell_cfg["simulation"]["real_time"] = False

    round_count = options.rounds or int(settings.get(robot_cfg, "ik.verification.round_count"))
    random_seed = (
        options.seed
        if options.seed is not None
        else int(settings.get(robot_cfg, "ik.verification.random_seed"))
    )

    arm = factory.make_robot_driver(robot_cfg, cell_cfg)
    arm.connect()
    log.event(
        _logger, "kinematics_measurement_started", round_no=round_count, random_seed=random_seed
    )

    try:
        strategies = perform_scan(arm, robot_cfg, round_count, random_seed)
    except DriverError as error_of:
        log.error(
            _logger,
            "kinematics_measurement_interrupted",
            reason=type(error_of).__name__,
            message=str(error_of),
        )
        return 1
    finally:
        arm.disconnect()

    for name in (FAR_SEED, NEAR_SEED):
        strategy = strategies[name]
        log.event(_logger, "principle_result", strategy=name, **strategy.report())
        for band in strategy.bands():
            log.event(_logger, "band_result", strategy=name, **band)

    return 1 if evaluate_thresholds(strategies, robot_cfg) else 0


if __name__ == "__main__":
    raise SystemExit(main())
