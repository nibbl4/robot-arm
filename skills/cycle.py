"""Bir çevrimin yürütülmesi — tarifteki adımları sırayla koşar.

Bu modül **ölçüm yapmaz ve ekran bilmez.** Yalnız tarifi yürütür ve ne olduğunu
sonuç nesnesiyle bildirir. Sebebi iki ayrı tüketicisi olması:

    app/scenario.py  → sonuca GERÇEK delik konumlarını katıp sapmayı ölçer
                      (yalnız simülasyonda mümkün, §3'ün birincil ölçütü)
    app/panel.py    → aynı sonucu operatör ekranına çevirir
                      (gerçek hücrede de çalışmak zorunda)

Çevrim ikisinde ayrı ayrı yazılsaydı biri değişip diğeri unutulduğunda ekran
ile ölçüm sessizce ayrışırdı: operatör bir şey görür, rapor başka şey söyler.

Tarifte döngü ve koşul YOKTUR (PROJE.md §4). "tour_targets" bir yetenektir,
döngü onun içindedir. Buradaki döngü tarifin adımları üzerindedir, tekrar
üzerinde değil — tur sayısını çağıran belirler.
"""

from __future__ import annotations

import logging
from dataclasses import dataclass, field
from typing import Any, Optional

from common import log, settings
from driver.base import DriverError
from skills import scan as scan_skill
from skills.cell import Cell
from skills.errors import CLASS_FATAL, ErrorClasses
from skills.results import (
    REASON_OK,
    REASON_OPERATOR_STOPPED,
    ScanResult,
    TourResult,
)
from skills.tour import tour_targets

_logger = logging.getLogger(__name__)

_SKILL_SCAN = "scan_part"
_SKILL_TOUR = "tour_targets"


@dataclass(frozen=True)
class TourRecord:
    """Bir dolaşma ve onu besleyen tarama.

    İkisi birlikte taşınır çünkü dolaşmadaki her iniş, o taramanın ürettiği
    bir hedefe aittir: hedefin komutlanan pozu tarama sonucunda, ucun fiilen
    vardığı yer dolaşma sonucunda. Sapma ikisinin farkıdır ve çiftten ayrı
    düşen bir dolaşmayla hesaplanamaz.
    """

    scan: ScanResult
    tour: TourResult


@dataclass(frozen=True)
class RoundResult:
    """Bir turun ham sonucu — yorumlanmamış.

    tamamlandi: bütün adımlar koşuldu mu. Tarama hedef üretemediğinde tur
        yarıda kalır ve bu False olur; çağıran tarafın onu nasıl sayacağı
        (hata mı, olağan mı) kendi kararıdır.
    failed_scans: turu yarıda bırakan tarama. Dolu olması tek başına
        "arıza" demek değildir — masada parça olmayabilir.
    sebep: tur tamamlanmadıysa NİÇİN. Tarama sebebinden ayrı bir alan olması
        şart: operatör turun sonunda, tarama çoktan başarıyla bittikten sonra
        da durdurabilir. O anda `tarama.sebep` "tamam" der ve turun neden
        yarım kaldığını söyleyemez.
    """

    completed: bool
    round_duration_s: float
    tours: tuple[TourRecord, ...] = field(default_factory=tuple)
    failed_scan: Optional[ScanResult] = None
    reason: str = REASON_OK

    # Tur ÖLÜMCÜL bir hatayla kesildi mi (§4: "dur ve kilitlen"). Sınıflandırma
    # tarifte durduğu için kararı BURADA veriyoruz ve bayrak olarak taşıyoruz:
    # çağıranın (app/panel.py) tarifi yeniden okuyup sınıflandırmayı ikinci kez
    # türetmesi, iki yerin ayrışabileceği bir kopya olurdu.
    fatal: bool = False

    def last_record(self) -> Optional[TourRecord]:
        """En son tarama+dolaşma çifti — operatör ekranının gösterdiği şey."""
        return self.tours[-1] if self.tours else None


def run_one_round(cell: Cell, scenario_cfg: dict[str, Any]) -> RoundResult:
    """Tarifteki adımları sırayla koşar.

    Tarama hedef üretemezse tur ORADA biter: dolaşacak bir şey yoktur ve
    başlangıç duruşuna dönüş de yapılmaz — kol zaten tarama pozundadır ve
    bir sonraki tur oraya kendi gidecektir.
    """
    round_start_s = cell.arm.get_state().timestamp_s
    error_behaviour = str(settings.get(scenario_cfg, "scenario.on_error"))
    classes = ErrorClasses.from_settings(scenario_cfg)

    scan_result: Optional[ScanResult] = None
    tours: list[TourRecord] = []

    for step in settings.get(scenario_cfg, "scenario.steps"):
        skill_name = str(settings.get(step, "skill"))

        if skill_name == _SKILL_SCAN:
            scan_result = scan_skill.scan_part(cell, step)
            # Parçanın yeri korumaya BURADAN gider: oturtmanın bulduğu poz,
            # sahnenin bildiği gerçek poz değil. Tarama düşse bile bildirilir
            # (None geçer) — eski bir parça pozuyla korumak, korumamaktan
            # kötüdür: engel artık orada olmayabilir.
            pose_fit = getattr(scan_result, "pose_fit", None)
            cell.report_part(
                getattr(pose_fit, "part_pose_in_world", None) if pose_fit else None
            )
            if not scan_result.success:
                return RoundResult(
                    completed=False,
                    round_duration_s=_elapsed_s(cell, round_start_s),
                    tours=tuple(tours),
                    failed_scan=scan_result,
                    reason=scan_result.reason,
                )

        elif skill_name == _SKILL_TOUR:
            if scan_result is None:
                raise DriverError(
                    f"the recipe has no {_SKILL_SCAN!r} before {_SKILL_TOUR!r}"
                )
            tour_result = tour_targets(
                cell,
                scan_result.targets,
                settings.get(step, "at_each_target"),
                error_behaviour,
                classes,
            )
            tours.append(
                TourRecord(scan=scan_result, tour=tour_result)
            )
            if tour_result.reason == REASON_OPERATOR_STOPPED:
                # Tur ORADA biter ve başlangıç duruşuna dönüş de yapılmaz:
                # dönüş bir harekettir ve operatör kolun durmasını istedi.
                return RoundResult(
                    completed=False,
                    round_duration_s=_elapsed_s(cell, round_start_s),
                    tours=tuple(tours),
                    reason=REASON_OPERATOR_STOPPED,
                )

            # ÖLÜMCÜL SINIF — §4: "dur ve kilitlen". 2026-09-21'e kadar bu
            # kontrol YOKTU ve belgeyle kod ayrışıyordu: `skills/tour.py`
            # ölümcül sebepte yalnız HEDEF döngüsünü kırıyor, tur ise aşağıda
            # `tur_sonunda_baslangica_don` ile KOLU HAREKET ETTİRİP
            # `tamamlandi=True` dönüyordu. Panel de onu HAZIR sayıp bir
            # sonraki tura giriyordu — yani sürücüyle haberleşme koptuğunda
            # sistem koşmaya devam ediyordu.
            #
            # Dönüş YAPILMAZ, çünkü dönüş bir harekettir ve ölümcül hata tam
            # olarak "artık bu kola komut verme" demektir.
            if classes.category(tour_result.reason) == CLASS_FATAL:
                # Hangi delikte koptuğu son dokunuştan gelir: `DolasmaSonucu`
                # sebebi taşır ama deliği taşımaz.
                last_touch = (
                    tour_result.touches[-1]
                    if tour_result.touches
                    else None
                )
                log.error(
                    _logger,
                    "round_interrupted_by_fatal_error",
                    reason=tour_result.reason,
                    hole=last_touch.model_name if last_touch else "-",
                    failed=tour_result.failed_count,
                )
                return RoundResult(
                    completed=False,
                    round_duration_s=_elapsed_s(cell, round_start_s),
                    tours=tuple(tours),
                    reason=tour_result.reason,
                    fatal=True,
                )

        else:
            raise DriverError(f"unknown skill in the recipe: {skill_name!r}")

    return_reason = REASON_OK
    if bool(settings.if_present(scenario_cfg, "scenario.return_to_start_after_round", True)):
        return_reason = scan_skill.return_to_start(cell)

    return RoundResult(
        # Başlangıca dönüş DURDURULDUYSA tur tamamlanmış sayılmaz: kol
        # bilinmeyen bir yerde duruyor ve sonraki tur oraya kendi gideceğini
        # varsayamaz. Sürücü hatası eski davranışta da turu düşürmüyordu ve
        # düşürmemeye devam eder — orada kol en azından komutu almıştı.
        completed=return_reason != REASON_OPERATOR_STOPPED,
        reason=return_reason,
        round_duration_s=_elapsed_s(cell, round_start_s),
        tours=tuple(tours),
    )


def _elapsed_s(cell: Cell, start_s: float) -> float:
    """Sürücünün kendi zaman tabanında geçen süre — duvar saati değil.

    Simülasyon gerçek zamansız koşabilir; duvar saatiyle ölçmek makinenin
    hızını ölçmek olurdu, çevrimin süresini değil.
    """
    return cell.arm.get_state().timestamp_s - start_s
