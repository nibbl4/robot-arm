"""Operatör ekranının verisi — PROJE.md §2 madde 7'nin karşılığı.

    "Ekranda gösterir: bulunan delik sayısı, işlenen, atlanan ve sebebi,
     ortalama sapma, çevrim süresi."

Bu modül **saf**tır: cv2 tanımaz, pencere bilmez, biçimlendirme yapmaz.
Yalnız sayı üretir. Sunumun ayrı tutulması bilinçli — §6 ilerde FastAPI +
tarayıcı öngörüyor; o gün gelirse yalnız yeni bir sunum yazılır, bu katman
aynen kalır.

**EN ÖNEMLİ KURAL: yalnız gerçek hücrede de elde edilebilen sayı.**

app/scenario.py TOPLAM sapmayı ölçer: ucun fiili konumu ile deliğin GERÇEK
merkezi arasındaki fark. O sayı sim/scene.py'den gelir ve gerçek hücrede
YOKTUR — bilinseydi görmeye gerek kalmazdı.

Buradaki sapma başka bir şeydir: komutlanan hedef ile ucun fiilen vardığı yer
arasındaki fark (DokunSonucu.sapma_m). Bu KOL bileşenidir ve gerçek hücrede
de eklem geri beslemesi + ileri kinematikle ölçülebilir.

Ayrım şart. Ölçüm için gereken bilgiyi operatör yoluna sokmak, simülasyonda
dolu görünüp gerçek hücrede yarısı boş kalan bir ekran üretir: orada
`parca_sahnesi` None'dur (common/factory.py) ve gerçek konum diye bir şey
gelmez.
"""

from __future__ import annotations

import statistics
from collections import Counter
from dataclasses import dataclass, field
from typing import Optional

from skills.cycle import RoundResult
from skills.guard import GuardSummary
from skills.results import REASON_OK


@dataclass(frozen=True)
class OperatorSummary:
    """Bir turun operatöre gösterilecek hâli.

    bulunan_delik: görüntüde bulunup modele oturan delik sayısı. Modelde olup
        bulunamayanlar buraya girmez, `eksik_delikler`de sayılır.
    islenen: kolun inip kalktığı delik sayısı.
    atlananlar: model adı -> sebep. Sebepler skills/targets.py ve
        skills/results.py'deki SEBEP_* sabitleridir; metin koda gömülmez,
        ekranda aynen bu değerler görünür.
    ortalama_sapma_mm / en_kotu_sapma_mm: KOL sapması (komutlanan ↔ varılan).
        Gerçeğe karşı ölçülen toplam sapma DEĞİLDİR — modül docstring'ine
        bakınız.
    oturtma_artigi_mm: tespitlerin modele ne kadar oturduğu (RMS). Gerçek
        hücrede de elde edilir ve "bu parça bu model mi" sorusunun cevabıdır.
    kimlik_belirsiz: aynı tespitleri BAŞKA deliklere atayan rakip bir çözüm
        var. Simetrik parçada olur ve kimlikler güvenilmez demektir; operatör
        bunu görmezse kol her turda yanlış deliğe gider ve sapma ölçüsünde
        bu HİÇ görünmez.
    """

    found_holes: int = 0
    processed: int = 0
    failed: int = 0
    skipped_items: tuple[tuple[str, str], ...] = field(default_factory=tuple)
    reasons: Counter = field(default_factory=Counter)
    missing_holes: tuple[str, ...] = field(default_factory=tuple)
    unmatched_detection_count: int = 0

    mean_error_mm: Optional[float] = None
    worst_error_mm: Optional[float] = None

    round_duration_s: float = 0.0
    time_per_hole_s: Optional[float] = None
    scan_duration_s: float = 0.0

    fit_residual_mm: Optional[float] = None
    identity_ambiguous: bool = False

    completed: bool = False
    reason: str = REASON_OK

    # Çarpışma koruması. None = çağıran hiç bildirmedi (eski çağrı biçimi);
    # `KorumaOzeti(kurulu=False)` = bildirdi ve koruma YOK. İkisi ayrı
    # şeylerdir ve ekran yalnız ikincisini uyarı olarak basar — bilinmeyen
    # bir şeyi "kapalı" diye göstermek yanlış alarm olurdu.
    guard: Optional[GuardSummary] = None

    # Karenin teşhis sayıları (vision/diagnostics.py). Dedektörün tanı üretmesi
    # İSTEĞE BAĞLI, o yüzden hepsi None olabilir.
    #
    # Dördü de modülün §11-24'teki kuralına uyuyor: GERÇEK HÜCREDE DE elde
    # edilebilir. Yüzey parlaklığı, doygunluk ve ölçek kameranın gördüğünden
    # ölçülüyor; eleme sayaçları dedektörün kendi kapılarından geliyor.
    surface_brightness: Optional[float] = None
    saturation_ratio: Optional[float] = None
    scale_mm: Optional[float] = None
    # Sözlük DEĞİL sıralı çift: sunum katmanı sıralama varsayımı yapmasın.
    # Yalnız sıfırdan büyük kapılar taşınır — "0 eleme" satırı bilgi değil
    # gürültüdür.
    hole_filtering: tuple[tuple[str, int], ...] = field(default_factory=tuple)

    def skipped_count(self) -> int:
        return len(self.skipped_items)


def summarize(
    round_no: RoundResult, guard_summary: Optional[GuardSummary] = None
) -> OperatorSummary:
    """Bir turun ham sonucunu operatör ekranının sayılarına çevirir.

    Tarama başarısız olduğunda bile özet üretilir — boş bir ekran "sistem
    dondu mu" sorusunu doğurur, oysa masada parça olmaması olağan bir
    durumdur ve sebebi söylenmelidir.

    `koruma_ozeti` AYRI PARAMETRE, `TurSonucu`nun alanı DEĞİL. İki sebep:
    `TurSonucu` ham ve yorumlanmamış sonuçtur (skills/cycle.py:59-61),
    koruma sayaçları ise SEANS boyu birikir — bir turun ham sonucu değil.
    Varsayılanı None olması da bilinçli: bütün eski `ozetle(tur)`
    çağrıları çalışmaya devam ediyor ve §3 ölçüm araçları kıpırdamıyor.
    """
    if round_no.failed_scan is not None:
        scan = round_no.failed_scan
        return OperatorSummary(
            found_holes=_found(scan),
            skipped_items=_skipped_items(scan),
            reasons=Counter({scan.reason: 1}),
            missing_holes=_missing(scan),
            unmatched_detection_count=_unmatched(scan),
            scan_duration_s=scan.duration_s,
            round_duration_s=round_no.round_duration_s,
            fit_residual_mm=_residual_mm(scan),
            identity_ambiguous=_ambiguous(scan),
            completed=False,
            reason=scan.reason,
            guard=guard_summary,
            **_diagnostic_fields(scan),
        )

    record = round_no.last_record()
    if record is None:
        return OperatorSummary(
            round_duration_s=round_no.round_duration_s,
            completed=round_no.completed,
            guard=guard_summary,
        )

    scan, tour = record.scan, record.tour

    errors_mm = [
        touch_record.error_m * 1000.0 for touch_record in tour.touches if touch_record.success
    ]
    durations_s = [touch_record.duration_s for touch_record in tour.touches if touch_record.success]

    reasons: Counter = Counter(skipped[1] for skipped in _skipped_items(scan))
    for touch_record in tour.touches:
        if not touch_record.success:
            reasons[touch_record.reason] += 1

    return OperatorSummary(
        found_holes=_found(scan),
        processed=sum(1 for touch_record in tour.touches if touch_record.success),
        failed=tour.failed_count,
        skipped_items=_skipped_items(scan),
        reasons=reasons,
        missing_holes=_missing(scan),
        unmatched_detection_count=_unmatched(scan),
        mean_error_mm=_rounded(statistics.mean(errors_mm)) if errors_mm else None,
        worst_error_mm=_rounded(max(errors_mm)) if errors_mm else None,
        round_duration_s=round_no.round_duration_s,
        time_per_hole_s=(
            round(statistics.mean(durations_s), 2) if durations_s else None
        ),
        scan_duration_s=scan.duration_s,
        fit_residual_mm=_residual_mm(scan),
        identity_ambiguous=_ambiguous(scan),
        completed=round_no.completed,
        reason=round_no.reason if not round_no.completed else REASON_OK,
        guard=guard_summary,
        **_diagnostic_fields(scan),
    )


def _diagnostic_fields(scan) -> dict:
    """Tanıyı özetin alanlarına çevirir — yokluğu olağan.

    `getattr` ile okunuyor, `isinstance` ile değil: bu modül `vision/`
    katmanını TANIMAMALI (PROJE.md §4 katman yönü yetenek → vision ve
    tests/test_screen.py:248 ters yönü yasaklıyor). Tanı buraya yolcu
    olarak geliyor ve alanları ördek tipiyle okunuyor.
    """
    diagnostics = getattr(scan, "diagnostics", None)
    if diagnostics is None:
        return {}
    scale_m = getattr(diagnostics, "scale_m", None)
    return {
        "surface_brightness": getattr(diagnostics, "surface_brightness", None),
        "saturation_ratio": getattr(diagnostics, "saturation_ratio", None),
        "scale_mm": None if scale_m is None else round(scale_m * 1000.0, 4),
        "hole_filtering": _filtering_pairs(getattr(diagnostics, "hole_filtering", None)),
    }


def _filtering_pairs(filtering) -> tuple[tuple[str, int], ...]:
    """Eleme sayaçlarını (ad, sayı) çiftlerine çevirir.

    Delik hiç aranmadıysa (plaka bulunamadı) `None` gelir ve boş dönülür:
    "hiç aranmadı" ile "arandı, hepsi elendi" ayrı şeylerdir ve sıfır
    göstermek ikincisini söylerdi (vision/diagnostics.py).

    Sıra SABİT ve kaynak sırasıdır, sayıya göre değil: bunlar bir
    histogram değil bir HUNİ — kontur girer, kapılardan geçer, kabul
    çıkar. Sayıya göre dizmek huniyi okunmaz kılardı.
    """
    if filtering is None:
        return ()
    pairs = []
    for name in ("contour", "out_of_area", "clipped", "no_center", "projection_error", "accepted"):
        value = getattr(filtering, name, None)
        if value:
            pairs.append((name, int(value)))
    return tuple(pairs)


# --- oturtmadan okunanlar ------------------------------------------------
#
# Oturtma tarama başarısızken None olabilir; her erişim ona göre korunur.
# Ekranın çökmemesi, sistemin bir şey bulamadığı anda en çok gereken şeydir.


def _found(scan) -> int:
    pose_fit = scan.pose_fit
    return len(pose_fit.matches) if pose_fit is not None else 0


def _skipped_items(scan) -> tuple[tuple[str, str], ...]:
    return tuple((skipped.model_name, skipped.reason) for skipped in scan.skipped_items)


def _missing(scan) -> tuple[str, ...]:
    pose_fit = scan.pose_fit
    return tuple(pose_fit.missing_model_holes) if pose_fit is not None else ()


def _unmatched(scan) -> int:
    pose_fit = scan.pose_fit
    return len(pose_fit.unmatched_detections) if pose_fit is not None else 0


def _residual_mm(scan) -> Optional[float]:
    pose_fit = scan.pose_fit
    return _rounded(pose_fit.residual_rms_m * 1000.0) if pose_fit is not None else None


def _ambiguous(scan) -> bool:
    pose_fit = scan.pose_fit
    return bool(pose_fit.ambiguous) if pose_fit is not None else False


def _rounded(value: float) -> float:
    return round(value, 4)
