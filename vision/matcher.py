"""Ölçümü parça modeline oturtan katman — deliklere kimlik veren yer.

Dedektör "şurada koyu bir leke var" der; model "bu parçada şu delikler var"
der. Aradaki köprü burasıdır: hangi lekenin hangi delik olduğunu ve dolayısıyla
parçanın nerede durduğunu söyler.

Bunun olmadığı bir hatta hangi deliğe vida gideceği söylenemez: dedektörün
döndürdüğü n tane leke isimsizdir. Vidalama sırası, atlanacak pim delikleri,
eksik delik uyarısı — hepsi kimlik ister.

**Dedektör arayüzü bu modül için değişmez** (PROJE.md §12). Eşleştirici
dedektörün çıktısını tüketir; dedektör eşleştiriciyi tanımaz.

Çözülen dönüşüm 2 boyutlu ve KATIDIR: x, y, yaw. Ölçek serbest bırakılmaz,
çünkü ölçek biliniyor (1.0) ve serbest bırakılırsa çözücü parçayı büyütüp
küçülterek artığı yapay olarak düşürür — 144 mm yarı köşegende %1'lik bir
ölçek sapması 1.44 mm konum hatası gizler. Ölçeğin 1.0'dan sapması bizim için
bir hata sinyalidir (yanlış parça, yanlış yüzey yüksekliği); onu serbest
bırakmak sinyali yok etmek olurdu.
"""

from __future__ import annotations

import itertools
import logging
import math
from dataclasses import dataclass
from typing import Any, Optional, Sequence

from common import log, settings
from common.part_model import HoleModel, PartModel
from driver.base import Pose
from vision.detector import KIND_HOLE, Detection

_logger = logging.getLogger(__name__)

# Oturtma neden geçersiz — operatöre gösterilecek sebepler.
REASON_OK = "ok"
REASON_TOO_FEW_DETECTIONS = "too_few_detections"
REASON_NO_HYPOTHESIS = "no_hypothesis"
REASON_RESIDUAL_TOO_LARGE = "residual_too_large"
REASON_TOO_FEW_INLIERS = "too_few_inliers"


@dataclass(frozen=True)
class MatchedHole:
    """Bir model deliği ile onu gösteren tespitin eşleşmesi."""

    model: HoleModel
    detection: Detection
    residual_m: float


@dataclass(frozen=True)
class Fit:
    """Modelin görüntüye oturtulmuş hâli.

    parca_pozu_dunyada: n delikten en küçük karelerle çözülmüş poz. Tek bir
        delikten ya da konturdan değil, bütün eşleşen deliklerden geldiği için
        rastgele hata ~sqrt(n) azalır.
    eksik_model_delikleri: modelde var, görüntüde yok. Delik açılmamış ya da
        tıkanmış olabilir — bu bilgi modelsiz bir hatta HİÇ elde edilemez.
    eslesmeyen_tespitler: görüntüde var, modelde yok. Işık yansıması, çapak,
        yabancı cisim.
    belirsiz: aynı tespitleri BAŞKA deliklere atayan, neredeyse aynı iyilikte
        bir çözüm daha var. Simetrik parçada olur; kimlik güvenilmez demektir.
    gecerli: False ise bu parça bu model değildir — hat durdurulmalıdır.
    """

    part_pose_in_world: Optional[Pose]
    matches: tuple[MatchedHole, ...]
    missing_model_holes: tuple[str, ...]
    unmatched_detections: tuple[Detection, ...]
    residual_rms_m: float
    ambiguous: bool
    valid: bool
    reason: str

    def hole(self, model_name: str) -> Optional[MatchedHole]:
        for matched in self.matches:
            if matched.model.name == model_name:
                return matched
        return None


def fit_pose(
    detections: Sequence[Detection],
    model: PartModel,
    vision_cfg: dict[str, Any],
) -> Fit:
    """Delik tespitlerini modele oturtur ve kimlikleri atar.

    Yöntem: tam numaralandırmalı inlier oylaması. Her (tespit çifti, model
    çifti) bir dönüşüm hipotezi verir; hipotezler oy sayısına (eşiği tutan
    eşleşme sayısı) göre yarışır; kazananın inlier'larıyla nihai çözüm
    en küçük karelerle hesaplanır.

    Skor olarak artık RMS'i KULLANILMAZ. RMS bütün noktaları eşit dinler:
    tek bir sahte leke (yansıma, çapak) çözümü kendine çeker ve açıyı bozar.
    Oy sayısı bu etkiye kapalıdır — aykırı değer oy veremez, sadece oy
    veremeyenler arasında kalır. Bu, RANSAC'ın çekirdek fikridir; burada
    rastgele örnekleme yerine TAM numaralandırmayla uygulanır, çünkü delik
    sayısı küçüktür (7 nokta -> 21 çift): bütün hipotezler zaten sayılabiliyorken
    rastgele örneklemenin garantili aramaya üstünlüğü yoktur, üstelik
    belirlenimcilik kazanırız — aynı görüntü her koşuda aynı sonucu verir.
    """
    cfg = settings.get(vision_cfg, "matcher")
    max_residual_m = float(settings.get(cfg, "max_residual_m"))
    min_detections = int(settings.get(cfg, "min_detections"))
    min_inlier_ratio = float(settings.get(cfg, "min_inlier_ratio"))
    distance_margin_factor = float(settings.get(cfg, "hypothesis_distance_factor"))

    hole_detections = [t for t in detections if t.kind == KIND_HOLE]
    model_holes = model.holes

    if len(hole_detections) < min_detections or len(model_holes) < 2:
        return _invalid(REASON_TOO_FEW_DETECTIONS, hole_detections, model)

    detection_xy = [
        (t.pose_in_world.position_m[0], t.pose_in_world.position_m[1]) for t in hole_detections
    ]
    model_xy = [d.center_xy_in_part_m for d in model_holes]

    # Hipotez ön elemesi: iki nokta arasındaki MESAFE dönmeyle değişmez.
    # Mesafeleri uyuşmayan çiftler hiç denenmez — hipotez sayısını düşürür.
    distance_margin = max_residual_m * distance_margin_factor

    best: Optional[_Candidate] = None
    best_distinct: Optional[_Candidate] = None

    for quantity in _hypotheses(detection_xy, model_xy, distance_margin, model.yaw_range_rad):
        candidate = _evaluate_candidate(quantity, detection_xy, model_xy, max_residual_m)
        if candidate is None:
            continue
        if best is None or candidate.is_better(best):
            # Eski en iyi, yeni en iyiden FARKLI bir atama yapıyorsa
            # belirsizlik adayı olarak saklanır.
            if best is not None and best.assignment != candidate.assignment:
                if best_distinct is None or best.is_better(best_distinct):
                    best_distinct = best
            best = candidate
        elif candidate.assignment != best.assignment:
            if best_distinct is None or candidate.is_better(best_distinct):
                best_distinct = candidate

    if best is None:
        return _invalid(REASON_NO_HYPOTHESIS, hole_detections, model)

    return _build_result(
        best=best,
        best_distinct=best_distinct,
        detections=hole_detections,
        detection_xy=detection_xy,
        model=model,
        model_xy=model_xy,
        max_residual_m=max_residual_m,
        min_inlier_ratio=min_inlier_ratio,
        ambiguity_ratio=float(settings.get(cfg, "ambiguity_ratio")),
    )


# --- iç yapılar -----------------------------------------------------------


@dataclass(frozen=True)
class _Candidate:
    """Bir dönüşüm hipotezi ve onun oyu.

    atama: (tespit indeksi -> model indeksi) eşleşmeleri, sıralı demet.
        Belirsizlik bu kümeye bakılarak anlaşılır: iki çözüm aynı tespitleri
        FARKLI deliklere atıyorsa gerçekten rakiptirler. Aynı atamayı veren
        yüzlerce hipotez (aynı çözüme götüren farklı nokta çiftleri) birbirinin
        rakibi değildir; onları rakip saymak her oturtmayı "belirsiz"
        göstermek olurdu.
    """

    yaw_rad: float
    translation_m: tuple[float, float]
    assignment: tuple[tuple[int, int], ...]
    residual_rms_m: float

    def is_better(self, other: "_Candidate") -> bool:
        """Önce oy sayısı, eşitlikte artık. Artık ASLA tek başına karar vermez."""
        if len(self.assignment) != len(other.assignment):
            return len(self.assignment) > len(other.assignment)
        return self.residual_rms_m < other.residual_rms_m


def _hypotheses(
    detection_xy: list[tuple[float, float]],
    model_xy: list[tuple[float, float]],
    distance_margin: float,
    yaw_range: Optional[tuple[float, float]],
):
    """(yaw, öteleme) hipotezlerini üretir.

    İki nokta bir katı dönüşümü tam belirler: yaw kenarın yön farkından,
    öteleme ise ağırlık merkezlerinden çıkar.
    """
    for i, j in itertools.combinations(range(len(detection_xy)), 2):
        t_first, t_last = detection_xy[i], detection_xy[j]
        t_distance = math.dist(t_first, t_last)

        for a, b in itertools.combinations(range(len(model_xy)), 2):
            m_first, m_last = model_xy[a], model_xy[b]
            if abs(math.dist(m_first, m_last) - t_distance) > distance_margin:
                continue

            # İki yönlendirme: (i->a, j->b) ve (i->b, j->a).
            for model_first, model_last in ((m_first, m_last), (m_last, m_first)):
                yaw = math.atan2(t_last[1] - t_first[1], t_last[0] - t_first[0]) - math.atan2(
                    model_last[1] - model_first[1], model_last[0] - model_first[0]
                )
                yaw = (yaw + math.pi) % (2.0 * math.pi) - math.pi
                if not _yaw_allowed(yaw, yaw_range):
                    continue
                yield yaw, _translation(yaw, (m_first, m_last), (t_first, t_last))


def _yaw_allowed(yaw: float, interval: Optional[tuple[float, float]]) -> bool:
    """Yönelim önceli — 180° simetri belirsizliğini kıran adım.

    Bu plakanın hem delik ızgarası hem dikdörtgen konturu 180° dönme altında
    kendisiyle örtüşür; görüntüde ayırt edici hiçbir şey yoktur. Parça fiziksel
    olarak simetrikse kamera da simetrik görür — bunun görüntüden çözümü
    yoktur. Çözüm bilgiden gelir: bantta besleme yönü bellidir.

    Aralık None ise eleme yapılmaz; belirsizlik raporlanır, uydurulmaz.
    """
    if interval is None:
        return True
    lower, upper = interval
    center = (lower + upper) / 2.0
    half_width = (upper - lower) / 2.0
    difference = (yaw - center + math.pi) % (2.0 * math.pi) - math.pi
    return abs(difference) <= half_width


def _translation(
    yaw: float,
    model_pairs: tuple[tuple[float, float], tuple[float, float]],
    detection_pairs: tuple[tuple[float, float], tuple[float, float]],
) -> tuple[float, float]:
    cosine, sinus = math.cos(yaw), math.sin(yaw)
    model_center = _center(model_pairs)
    detection_center = _center(detection_pairs)
    return (
        detection_center[0] - (cosine * model_center[0] - sinus * model_center[1]),
        detection_center[1] - (sinus * model_center[0] + cosine * model_center[1]),
    )


def _center(points) -> tuple[float, float]:
    return (
        sum(point[0] for point in points) / len(points),
        sum(point[1] for point in points) / len(points),
    )


def _apply(yaw: float, translation: tuple[float, float], point: tuple[float, float]):
    cosine, sinus = math.cos(yaw), math.sin(yaw)
    return (
        cosine * point[0] - sinus * point[1] + translation[0],
        sinus * point[0] + cosine * point[1] + translation[1],
    )


def _evaluate_candidate(
    hypothesis: tuple[float, tuple[float, float]],
    detection_xy: list[tuple[float, float]],
    model_xy: list[tuple[float, float]],
    max_residual_m: float,
) -> Optional[_Candidate]:
    yaw, translation = hypothesis
    assignment = _one_to_one_match(yaw, translation, detection_xy, model_xy, max_residual_m)
    if len(assignment) < 2:
        return None

    squared = 0.0
    for detection_index, model_index in assignment:
        moved = _apply(yaw, translation, model_xy[model_index])
        squared += (
            (moved[0] - detection_xy[detection_index][0]) ** 2
            + (moved[1] - detection_xy[detection_index][1]) ** 2
        )
    return _Candidate(
        yaw_rad=yaw,
        translation_m=translation,
        assignment=assignment,
        residual_rms_m=math.sqrt(squared / len(assignment)),
    )


def _one_to_one_match(
    yaw: float,
    translation: tuple[float, float],
    detection_xy: list[tuple[float, float]],
    model_xy: list[tuple[float, float]],
    max_residual_m: float,
) -> tuple[tuple[int, int], ...]:
    """Eşiği tutan eşleşmeleri bire bir kurar — inlier'lar.

    Bire birlik şart: iki ayrı leke aynı deliğe eşlenirse delik sayısı
    doğru görünür ama kimlikler yanlıştır. En yakın çift önce alınır.
    """
    candidates = []
    for detection_index, detection_point in enumerate(detection_xy):
        for model_index, model_point in enumerate(model_xy):
            dist_value = math.dist(_apply(yaw, translation, model_point), detection_point)
            if dist_value <= max_residual_m:
                candidates.append((dist_value, detection_index, model_index))

    candidates.sort()
    used_detections: set[int] = set()
    used_model: set[int] = set()
    assignment: list[tuple[int, int]] = []
    for _, detection_index, model_index in candidates:
        if detection_index in used_detections or model_index in used_model:
            continue
        used_detections.add(detection_index)
        used_model.add(model_index)
        assignment.append((detection_index, model_index))
    return tuple(sorted(assignment))


def _least_squares(
    assignment: tuple[tuple[int, int], ...],
    detection_xy: list[tuple[float, float]],
    model_xy: list[tuple[float, float]],
) -> tuple[float, tuple[float, float]]:
    """Katı 2B dönüşümün kapalı form çözümü (x, y, yaw; ölçek sabit 1.0).

    Ağırlık merkezleri üst üste getirilir, kalan dönme tek bir atan2 ile
    çıkar. Yalnız inlier'larla çağrılır.
    """
    detection_points = [detection_xy[i] for i, _ in assignment]
    model_points = [model_xy[j] for _, j in assignment]
    detection_center = _center(detection_points)
    model_center = _center(model_points)

    cross_sum = 0.0
    dot_sum = 0.0
    for model_point, detection_point in zip(model_points, detection_points):
        model_x = model_point[0] - model_center[0]
        model_y = model_point[1] - model_center[1]
        detection_x = detection_point[0] - detection_center[0]
        detection_y = detection_point[1] - detection_center[1]
        cross_sum += model_x * detection_y - model_y * detection_x
        dot_sum += model_x * detection_x + model_y * detection_y

    yaw = math.atan2(cross_sum, dot_sum)
    cosine, sinus = math.cos(yaw), math.sin(yaw)
    return yaw, (
        detection_center[0] - (cosine * model_center[0] - sinus * model_center[1]),
        detection_center[1] - (sinus * model_center[0] + cosine * model_center[1]),
    )


def _build_result(
    best: _Candidate,
    best_distinct: Optional[_Candidate],
    detections: list[Detection],
    detection_xy: list[tuple[float, float]],
    model: PartModel,
    model_xy: list[tuple[float, float]],
    max_residual_m: float,
    min_inlier_ratio: float,
    ambiguity_ratio: float,
) -> Fit:
    """Kazanan hipotezi en küçük karelerle rafine eder ve raporu kurar."""
    # İki noktadan çıkan hipotez kaba bir başlangıçtır; nihai çözüm bütün
    # inlier'lardan gelir. Rastgele hata burada ~sqrt(n) azalır.
    yaw, translation = _least_squares(best.assignment, detection_xy, model_xy)
    assignment = _one_to_one_match(yaw, translation, detection_xy, model_xy, max_residual_m)
    if len(assignment) >= 2:
        # Rafine çözüm daha çok delik yakalamış olabilir; bir kez daha çöz.
        yaw, translation = _least_squares(assignment, detection_xy, model_xy)
    else:
        assignment = best.assignment

    matches = []
    squared = 0.0
    for detection_index, model_index in assignment:
        moved = _apply(yaw, translation, model_xy[model_index])
        residual = math.dist(moved, detection_xy[detection_index])
        squared += residual * residual
        matches.append(
            MatchedHole(
                model=model.holes[model_index],
                detection=detections[detection_index],
                residual_m=residual,
            )
        )
    residual_rms = math.sqrt(squared / len(assignment)) if assignment else float("inf")

    matched_detection_indices = {i for i, _ in assignment}
    matched_model_indices = {j for _, j in assignment}

    # Belirsizlik: aynı tespitleri BAŞKA deliklere atayan, neredeyse aynı
    # iyilikte bir çözüm daha varsa kimlik güvenilmezdir. Simetrik parçada
    # yönelim önceli yoksa tam olarak bu olur.
    ambiguous = bool(
        best_distinct is not None
        and len(best.assignment) > 0
        and len(best_distinct.assignment) >= ambiguity_ratio * len(best.assignment)
    )

    inlier_ratio = len(assignment) / len(model.holes)
    if residual_rms > max_residual_m:
        valid, reason = False, REASON_RESIDUAL_TOO_LARGE
    elif inlier_ratio < min_inlier_ratio:
        valid, reason = False, REASON_TOO_FEW_INLIERS
    else:
        valid, reason = True, REASON_OK

    if not valid or ambiguous:
        log.warning(
            _logger,
            "oturtma_supheli",
            part=model.name,
            reason=reason,
            ambiguous=ambiguous,
            inlier=len(assignment),
            model_hole=len(model.holes),
            residual_mm=round(residual_rms * 1000.0, 4),
        )

    return Fit(
        part_pose_in_world=_part_pose(yaw, translation, detections, model),
        matches=tuple(matches),
        missing_model_holes=tuple(
            hole.name
            for idx, hole in enumerate(model.holes)
            if idx not in matched_model_indices
        ),
        unmatched_detections=tuple(
            detection
            for idx, detection in enumerate(detections)
            if idx not in matched_detection_indices
        ),
        residual_rms_m=residual_rms,
        ambiguous=ambiguous,
        valid=valid,
        reason=reason,
    )


def _part_pose(
    yaw: float,
    translation: tuple[float, float],
    detections: list[Detection],
    model: PartModel,
) -> Pose:
    """Parça merkezinin dünya pozu.

    x-y çözümden gelir. z ölçülen bir büyüklük değildir: delik ağızları
    plakanın ÜST yüzeyindedir, parça merkezi ise yarım kalınlık altındadır.
    Bu çıkarma yapılmazsa poz sistematik olarak yarım kalınlık kadar yüksek
    çıkar ve gerçek pozla karşılaştırıldığında tam o kadar "sapma" ölçülür —
    ölçülen şey dedektörün hatası değil, iki farklı noktanın karşılaştırılması
    olur.
    """
    top_surface_z = sum(t.pose_in_world.position_m[2] for t in detections) / len(detections)
    center_z = top_surface_z - model.body_size_m[2] / 2.0
    return Pose.from_rpy([translation[0], translation[1], center_z], [0.0, 0.0, yaw])


def _invalid(reason: str, detections: list[Detection], model: PartModel) -> Fit:
    log.warning(
        _logger,
        "oturtma_yapilamadi",
        part=model.name,
        reason=reason,
        detection=len(detections),
    )
    return Fit(
        part_pose_in_world=None,
        matches=(),
        missing_model_holes=tuple(hole.name for hole in model.holes),
        unmatched_detections=tuple(detections),
        residual_rms_m=float("inf"),
        ambiguous=False,
        valid=False,
        reason=reason,
    )
