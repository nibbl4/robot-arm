"""Kalite hükmü — "bu parça sağlam mı?" sorusunun cevabı.

Dedektör leke ölçer, eşleştirici o lekelere delik kimliği verir. Bu modül
ikisinin çıktısını tarifle karşılaştırır ve parça için tek bir hüküm üretir:

  GECTI      her delik açılmış, yerinde, doğru çapta, içi beklenen gibi.
  KALDI      en az bir delikte kesin kusur var.
  TEKRAR_BAK görüntü hüküm vermeye yetmiyor.

**TEKRAR_BAK bilinçli bir üçüncü cevap.** Bozuk görüntüde "geçti" demek
kusurlu parçayı hatta salmaktır; "kaldı" demek sağlam parçayı atmaktır.
İkisi de yanlış, ama birincisi pahalıdır. Emin olamayan sistem bunu
söylemelidir.

Modül saftır: cv2 tanımaz, kamera bilmez. Yalnız `Oturtma` ve tarifle çalışır.
Her delik için dört soru sorulur: açılmış mı, yerinde mi, çapı doğru mu, içi
beklenen gibi mi.
"""

from __future__ import annotations

import math
import statistics
from dataclasses import dataclass
from typing import Any, Optional

from common import settings
from common.part_model import HoleModel, PartModel
from vision.detector import STATE_FAULTY
from vision.matcher import Fit

VERDICT_PASS = "passed"
VERDICT_FAIL = "failed"
VERDICT_RECHECK = "recheck"

# Bir deliğin bulgusu. TAMAM dışındakiler kusur ya da belirsizliktir.
FINDING_OK = "ok"
FINDING_NOT_DRILLED = "not_drilled"  # görüntüde hiç delik yok
FINDING_SHIFTED = "shifted"  # delik var ama tarifteki yerinde değil
FINDING_BAD_DIAMETER = "wrong_diameter"
FINDING_WRONG_CONTENT = "wrong_content"  # pim eksik / vida deliği dolu
FINDING_UNCERTAIN = "uncertain"  # tespit var ama güvenilmez

_DEFECTS = (FINDING_NOT_DRILLED, FINDING_SHIFTED, FINDING_BAD_DIAMETER, FINDING_WRONG_CONTENT)

REASON_INVALID_FIT = "invalid_fit"
REASON_AMBIGUOUS_IDENTITY = "ambiguous_identity"
REASON_SATURATION = "saturation"
REASON_GLOBAL_ERROR = "global_error"
REASON_OK = "ok"


@dataclass(frozen=True)
class HoleFinding:
    """Tek bir model deliğinin kalite sonucu.

    sapma_mm / cap_mm: ölçülen değerler (kayıp deliklerde None). Küçük sapma
    iyidir; cap_mm beyan edilen çapa ne kadar yakınsa o kadar iyidir.
    """

    name: str
    kind: str
    finding: str
    error_mm: Optional[float] = None
    diameter_mm: Optional[float] = None
    description_text: str = ""


@dataclass(frozen=True)
class QualityVerdict:
    verdict: str
    findings: tuple[HoleFinding, ...]
    reason: str = REASON_OK

    def defects(self) -> tuple[HoleFinding, ...]:
        return tuple(b for b in self.findings if b.finding in _DEFECTS)

    def summary(self) -> str:
        """Operatör için tek satır: 'KALDI: screw_1_2 not_drilled, pin_0_0 wrong_content'."""
        if self.verdict == VERDICT_PASS:
            return "PASS"
        if self.verdict == VERDICT_RECHECK:
            return f"RECHECK ({self.reason})"
        pieces = ", ".join(f"{b.name} {b.finding}" for b in self.defects())
        return f"FAIL: {pieces}"


def evaluate(
    pose_fit: Fit,
    model: PartModel,
    vision_cfg: dict[str, Any],
    saturation_ratio: Optional[float] = None,
) -> QualityVerdict:
    """Oturtmayı tarifle karşılaştırıp parçanın hükmünü verir.

    doygunluk_orani: dedektörün tanısından (`Tani.doygunluk_orani`), plakanın
        ne kadarının beyaza dayandığı. Verilirse ve eşiği aşarsa hüküm
        TEKRAR_BAK olur: parlayan yüzeyde boş bir delik pimli görünebilir
        (simülasyonda pimi eksik parçaların %20'sine "geçti" denmişti).
    """
    if saturation_ratio is not None and saturation_ratio > float(
        settings.get(vision_cfg, "quality.max_saturation_ratio")
    ):
        return QualityVerdict(VERDICT_RECHECK, (), REASON_SATURATION)
    if not pose_fit.valid:
        # Parça bu model değil ya da yeterince görünmüyor. Bu bir DELİK
        # kusuru değil, o yüzden tek tek bulgu üretilmez.
        return QualityVerdict(VERDICT_RECHECK, (), REASON_INVALID_FIT)

    max_shift_m = float(settings.get(vision_cfg, "quality.max_shift_m"))
    max_diameter_ratio = float(settings.get(vision_cfg, "quality.max_diameter_error_ratio"))
    diameter_factor = float(settings.get(vision_cfg, "quality.diameter_measurement_factor"))
    absolute_diameter_ratio = float(
        settings.get(vision_cfg, "quality.max_absolute_diameter_error_ratio")
    )
    min_peer_count = int(settings.get(vision_cfg, "quality.min_diameter_peers"))
    peer_diameter_mm = _peer_diameter_mm(pose_fit, min_peer_count)
    expected_state = settings.get(vision_cfg, "quality.expected_state")
    search_m = float(settings.get(vision_cfg, "quality.missing_search_radius_m"))
    min_confidence = float(settings.get(vision_cfg, "detector.hole.min_confidence"))

    # Konum, deliğin KENDİSİ dışarıda bırakılarak ölçülür: kaymış tek bir
    # delik en küçük kareler çözümünü kendine doğru çeker ve komşularına da
    # sahte artık bulaştırır; bulaşan artık sağlam delikleri de "kaymış"
    # gösterir (sentetik testte 1 kaymış delik 6 kusur olarak çıktı).
    shift_m = _leave_one_out_shift(pose_fit.matches, max_shift_m)

    findings: list[HoleFinding] = []
    for hole in model.holes:
        matched = pose_fit.hole(hole.name)
        if matched is None:
            findings.append(_missing_hole(hole, pose_fit, search_m))
            continue

        detection = matched.detection
        diameter_mm = float(detection.attributes.get("diameter_m", 0.0)) * 1000.0
        error_mm = shift_m[hole.name] * 1000.0

        if detection.state() == STATE_FAULTY or detection.confidence < min_confidence:
            findings.append(
                HoleFinding(hole.name, hole.kind, FINDING_UNCERTAIN, error_mm, diameter_mm,
                             "detection is not reliable")
            )
            continue

        expected = str(expected_state[hole.kind])
        if detection.state() != expected:
            findings.append(
                HoleFinding(hole.name, hole.kind, FINDING_WRONG_CONTENT, error_mm, diameter_mm,
                             f"expected {expected}, saw {detection.state()}")
            )
            continue

        # Çap İKİ yoldan sınanır. (1) Aynı çaptaki komşu deliklerin ortancasına
        # göre: bulanıklık gibi her deliği aynı oranda şişiren bozulma sağlam
        # parçayı kusurlu göstermesin (sabit katsayıyla sınanınca bulanıklıkta
        # 5/5 sağlam parça reddedildi). (2) Katsayılı mutlak çapa göre, GEVŞEK:
        # bütün delikler birden yanlış delinmişse komşu karşılaştırması bunu
        # göremez.
        absolute_error = abs(diameter_mm / (hole.diameter_m * 1000.0 * diameter_factor) - 1.0)
        peer_key = (hole.diameter_m, detection.state())
        if peer_key in peer_diameter_mm:
            diameter_ratio = abs(diameter_mm / peer_diameter_mm[peer_key] - 1.0)
            diameter_defective = (
                diameter_ratio > max_diameter_ratio or absolute_error > absolute_diameter_ratio
            )
        else:
            # Tek başına kalan delik (ör. grubunda yalnız o pimli): karşılaştıracak
            # komşu yok, yalnız gevşek mutlak sınır. Sıkı sınır bulanıklıkta
            # sağlam pimli deliği reddediyordu (13.6 mm, +%5.4).
            diameter_ratio = absolute_error
            diameter_defective = diameter_ratio > absolute_diameter_ratio
        if diameter_defective:
            findings.append(
                HoleFinding(hole.name, hole.kind, FINDING_BAD_DIAMETER, error_mm, diameter_mm,
                             f"diameter error {diameter_ratio:.0%}")
            )
            continue

        if shift_m[hole.name] > max_shift_m:
            findings.append(
                HoleFinding(hole.name, hole.kind, FINDING_SHIFTED, error_mm, diameter_mm,
                             f"shift {error_mm:.2f} mm")
            )
            continue

        findings.append(HoleFinding(hole.name, hole.kind, FINDING_OK, error_mm, diameter_mm))

    return _decide_verdict(
        tuple(findings), pose_fit,
        float(settings.get(vision_cfg, "quality.global_error_ratio")),
    )


def _missing_hole(
    hole: HoleModel, pose_fit: Fit, search_m: float
) -> HoleFinding:
    """Eşleşmeyen model deliği: yakında artık bir leke varsa kaymıştır.

    Eşleştirici 3 mm'den uzak lekeyi eşleştirmez; uzakta duran bir delik
    "yok" görünür. Yakında eşleşmemiş leke aranır, bulunursa delik açılmamış
    değil kaymış sayılır.
    """
    if pose_fit.part_pose_in_world is not None:
        from skills.targets import hole_pose

        location = hole_pose(pose_fit.part_pose_in_world, hole, 0.0).position_m
        for detection in pose_fit.unmatched_detections:
            dist_value = math.hypot(
                detection.pose_in_world.position_m[0] - location[0],
                detection.pose_in_world.position_m[1] - location[1],
            )
            if dist_value <= search_m:
                return HoleFinding(
                    hole.name, hole.kind, FINDING_SHIFTED, dist_value * 1000.0, None,
                    f"{dist_value * 1000.0:.2f} mm from its recipe position",
                )
    return HoleFinding(hole.name, hole.kind, FINDING_NOT_DRILLED, None, None,
                        "no hole at the recipe position")


def _peer_diameter_mm(pose_fit: Fit, min_count: int) -> dict[tuple[float, str], float]:
    """(beyan çapı, içi durumu) çiftine göre deliklerin ölçülen çap ortancası (mm).

    DURUMA GÖRE de ayrılır: dolu (pimli) delik parlak bir leke, boş delik
    koyu bir leke olarak ölçülüyor ve bulanıklık ikisini farklı şişiriyor
    (bulanıklık 1.5'te pimli delik 13.6 mm, boşlar ~12.9 mm çıktı). Karışık
    grupta sağlam pimli delik "çapı yanlış" görünüyordu.

    Ortanca ortalamadan seçildi: tek büyük delinmiş delik ortalamayı çeker,
    ortancayı çekmez. Grupta `asgari_sayi`dan az delik varsa gruba karşılaştırma
    yapılmaz (iki delikte ortanca bir kusurlu deliği kendine referans alırdı).
    """
    groups: dict[tuple[float, str], list[float]] = {}
    for matched in pose_fit.matches:
        diameter = float(matched.detection.attributes.get("diameter_m", 0.0)) * 1000.0
        if diameter > 0.0:
            key = (matched.model.diameter_m, matched.detection.state())
            groups.setdefault(key, []).append(diameter)
    return {
        declaration: statistics.median(measured_ones)
        for declaration, measured_ones in groups.items()
        if len(measured_ones) >= min_count
    }


def _decide_verdict(
    findings: tuple[HoleFinding, ...], pose_fit: Fit, global_error_ratio: float
) -> QualityVerdict:
    # Deliklerin çoğu BİRDEN kayma/çap kusuru gösteriyorsa sebep büyük ihtimalle
    # parça değil ölçümdür (kalibrasyonsuz mercek, kamera oynamış). Altı delik
    # birden kayıp diye parçayı çöpe atmak yerine "tekrar bak" denir.
    # Açılmamış delik delik BAŞINA gerçek kusurdur; sayıma girmez.
    # İçi yanlış da buraya girer: bulanıklık 3 pikselde dedektör BÜTÜN boş
    # delikleri dolu okudu (ölçüldü) ve 5 vida deliği birden "ici_yanlis" çıktı.
    # Delik başına 1-2 yanlış içerik gerçek kusurdur, yarısı birden ölçümdür.
    measurement_fault = sum(
        1 for b in findings
        if b.finding in (FINDING_SHIFTED, FINDING_BAD_DIAMETER, FINDING_WRONG_CONTENT)
    )
    if findings and measurement_fault / len(findings) >= global_error_ratio:
        return QualityVerdict(VERDICT_RECHECK, findings, REASON_GLOBAL_ERROR)
    # Kesin kusur, belirsizlikten ağırdır: bir deliği açılmamış gören hüküm
    # diğerinin belirsizliği yüzünden "tekrar bak"a dönmemeli.
    if any(b.finding in _DEFECTS for b in findings):
        return QualityVerdict(VERDICT_FAIL, findings)
    if pose_fit.ambiguous:
        return QualityVerdict(VERDICT_RECHECK, findings, REASON_AMBIGUOUS_IDENTITY)
    if any(b.finding == FINDING_UNCERTAIN for b in findings):
        return QualityVerdict(VERDICT_RECHECK, findings, FINDING_UNCERTAIN)
    return QualityVerdict(VERDICT_PASS, findings)


def _leave_one_out_shift(matches, threshold_m: float) -> dict[str, float]:
    """Her delik için: pozdan beklenen yer ile görülen arası (m).

    İki aşamalı, çünkü tek geçiş yetmedi (sentetik testte 2 mm kaymış TEK delik
    5 sağlam komşuyu da 0.3-0.7 mm "kaymış" gösterdi: onların pozu kaymış
    deliği de içeriyordu):
      1. Her delik kendisi dışarıda bırakılarak ölçülür. Eşiği en çok aşan
         delik şüpheli ilan edilir ve havuzdan çıkarılır.
      2. Kalanlar şüpheli çıkarılmış havuza göre yeniden ölçülür; şüpheliler
         de aynı sağlam havuza göre ölçülür. Eşiği aşan şüpheli kalmayana
         kadar tekrar.
    Havuzda en az üç delik kalmalıdır; kalmazsa eşleştirici artığına düşülür.
    """
    result = {e.model.name: e.residual_m for e in matches}
    suspect: set[str] = set()
    while True:
        pool_points = [e for e in matches if e.model.name not in suspect]
        if len(pool_points) < 4:  # 3 delik havuzda kalıp biri ölçülecek
            return result
        shift = {}
        for target in matches:
            pool = [e for e in pool_points if e is not target]
            shift[target.model.name] = _shift_from_pose(target, pool)
        # Yalnız şüpheli olmayanlar arasında en kötüsüne bak.
        candidate = max(
            (e for e in pool_points), key=lambda e: shift[e.model.name]
        )
        result = shift
        if shift[candidate.model.name] <= threshold_m:
            return result
        suspect.add(candidate.model.name)


def _shift_from_pose(target, pool_points) -> float:
    """`havuz`daki deliklerden kurulan pozla `hedef`in beklenen yeri ile görüleni arası."""
    model_xy = [e.model.center_xy_in_part_m for e in pool_points]
    seen_xy = [
        (e.detection.pose_in_world.position_m[0], e.detection.pose_in_world.position_m[1])
        for e in pool_points
    ]
    model_center = (
        sum(p[0] for p in model_xy) / len(model_xy),
        sum(p[1] for p in model_xy) / len(model_xy),
    )
    seen_center = (
        sum(p[0] for p in seen_xy) / len(seen_xy),
        sum(p[1] for p in seen_xy) / len(seen_xy),
    )
    cross_sum = point = 0.0
    for (mx, my), (gx, gy) in zip(model_xy, seen_xy):
        mx, my = mx - model_center[0], my - model_center[1]
        gx, gy = gx - seen_center[0], gy - seen_center[1]
        cross_sum += mx * gy - my * gx
        point += mx * gx + my * gy
    yaw = math.atan2(cross_sum, point)
    run, sin = math.cos(yaw), math.sin(yaw)
    mx = target.model.center_xy_in_part_m[0] - model_center[0]
    my = target.model.center_xy_in_part_m[1] - model_center[1]
    expected = (
        seen_center[0] + run * mx - sin * my,
        seen_center[1] + sin * mx + run * my,
    )
    seen = target.detection.pose_in_world.position_m
    return math.hypot(seen[0] - expected[0], seen[1] - expected[1])
