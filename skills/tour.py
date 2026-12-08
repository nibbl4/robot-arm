"""Hedef listesinin tamamını dolaşan bileşik yetenek.

Döngü neden burada, senaryo tarifinde değil: tarif düz kalmalı. Tarife
döngü, koşul ve değişken girdiği an YAML bir programlama diline dönüşür ve
"senaryo kod değil, tariftir" (PROJE.md §4) iddiası çöker. Tarif "hedefleri
dolaş" der; kaç hedef olduğu, hangi sırayla gidileceği, biri düşerse ne
olacağı buranın bilgisidir.
"""

from __future__ import annotations

import logging
from typing import Any, Optional, Sequence

from common import log
from skills.cell import Cell
from skills.errors import (
    CLASS_FATAL,
    CLASS_INTERVENTION,
    ErrorClasses,
)
from skills.gate import (
    ANSWER_END_ROUND,
    ANSWER_RETRY,
    ANSWER_SKIP,
    ANSWER_STOP,
    Question,
)
from skills.motion import touch
from skills.results import (
    REASON_NO_TARGET,
    REASON_OK,
    REASON_OPERATOR_STOPPED,
    TouchResult,
    TourResult,
)

_logger = logging.getLogger(__name__)

# Bir delik düşerse ne olacak.
ON_ERROR_SKIP = "atla_devam_et"
ON_ERROR_STOP = "durdur"


def tour_targets(
    cell: Cell,
    targets: Sequence[Any],
    touch_cfg: dict[str, Any],
    error_behaviour: str = ON_ERROR_SKIP,
    classes: Optional[ErrorClasses] = None,
) -> TourResult:
    """Her hedefe sırayla dokunur.

    Varsayılan davranış **atla ve devam et**: sanayide bir deliğin
    tutmaması olağandır, bütün çevrimi düşürmesi değil. Atlanan delik
    sayılır ve sebebiyle raporlanır (PROJE.md §2 madde 7). `durdur`
    seçeneği, hatanın parçayı bozabileceği işlemler için durur.

    `siniflar` verilirse §4'ün üç hata sınıfı uygulanır (Faz 11):
    müdahale gerektiren bir sebepte OPERATÖRE SORULUR, ölümcül sebepte
    dolaşma durur. Verilmezse her sebep kurtarılabilir sayılır — yani
    Faz 11 öncesinin davranışı.
    """
    if not targets:
        return TourResult(False, REASON_NO_TARGET)

    classes = classes or ErrorClasses({})
    start_s = cell.arm.get_state().timestamp_s
    touches: list[TouchResult] = []
    failed = 0

    for target in targets:
        result, interrupted = _try_one_target(cell, target, touch_cfg, classes)
        touches.append(result)
        if result.success:
            continue

        failed += 1
        log.warning(
            _logger, "hedef_atlandi", hole=result.model_name, reason=result.reason
        )
        # OPERATÖR DURDURMASI hata davranışını DİNLEMEZ (Faz 11). Varsayılan
        # `atla_devam_et` burada da uygulansaydı kol durdurulduktan hemen sonra
        # bir sonraki deliğe gider ve tuşun anlamı kalmazdı. Operatörün
        # "turu bitir" cevabı ve ölümcül sınıf da aynı sebeple dinlenmez.
        if interrupted or error_behaviour == ON_ERROR_STOP:
            break

    duration_s = cell.arm.get_state().timestamp_s - start_s
    log.event(
        _logger,
        "dolasma_bitti",
        target=len(targets),
        success=len(touches) - failed,
        failed=failed,
        duration_s=round(duration_s, 3),
    )
    return TourResult(
        success=failed == 0,
        reason=REASON_OK if failed == 0 else touches[-1].reason,
        touches=tuple(touches),
        failed_count=failed,
        duration_s=duration_s,
    )


def _try_one_target(
    cell: Cell,
    target: Any,
    touch_cfg: dict[str, Any],
    classes: ErrorClasses,
) -> tuple[TouchResult, bool]:
    """Bir hedefe dokunur; müdahale sınıfı hatada operatöre sorar.

    İkinci dönüş değeri DOLAŞMANIN KESİLİP kesilmeyeceğidir. Ayrı taşınmak
    zorunda: "bu delik düştü" ile "bu turda başka deliğe gidilmeyecek" iki
    ayrı karardır ve ikincisi sebebe değil, sınıfa ve operatörün cevabına
    bağlıdır.

    Yeniden deneme sayısı tarifle sınırlıdır (`azami_yeniden_deneme`).
    Sınırsız bırakılsaydı `otomatik_cevap: yeniden_dene` yazan bir tarif,
    operatörsüz koşuda çevrimi sonsuz döngüye sokardı.

    KURTARILABİLİR sınıf da artık tekrar dener (`azami_otomatik_deneme`) ve
    bu 2026-09-09'a kadar EKSİKTİ: kod o sınıfta doğrudan atlıyordu, yani
    §4'ün "tekrar dene, atla" dediği yerde yalnız "atla" vardı. İki sayaç
    AYRI tutulur — operatörün "yeniden dene"si ile otomatik deneme aynı
    bütçeyi paylaşsaydı, bir hatada otomatik denemeler tükenir ve operatör
    sonradan "dene" dediğinde hakkı kalmamış olurdu.
    """
    attempt = 0
    auto_attempt = 0
    while True:
        result = touch(cell, target.model_name, target.pose_in_world, touch_cfg)
        if result.success:
            return result, False
        if result.reason == REASON_OPERATOR_STOPPED:
            return result, True

        category = classes.category(result.reason)
        if category == CLASS_FATAL:
            log.error(
                _logger, "olumcul_hata", hole=result.model_name, reason=result.reason
            )
            return result, True
        if category != CLASS_INTERVENTION:
            # Kurtarılabilir: operatöre SORULMADAN tekrar denenir, sonra
            # atlanır. Ölümcül sınıf yukarıda döndü, buraya düşmez.
            if auto_attempt < classes.max_auto_attempts:
                auto_attempt += 1
                log.event(
                    _logger, "otomatik_yeniden_deneme",
                    hole=result.model_name, reason=result.reason,
                    attempt=auto_attempt,
                )
                continue
            return result, False

        answer = cell.gate.ask(Question(reason=result.reason, model_name=result.model_name))
        log.event(
            _logger, "operatore_soruldu",
            hole=result.model_name, reason=result.reason, answer=answer.choice,
        )
        if answer.choice == ANSWER_STOP or answer.choice == ANSWER_END_ROUND:
            return result, True
        if answer.choice == ANSWER_SKIP:
            return result, False
        if answer.choice == ANSWER_RETRY and attempt < classes.max_retries:
            attempt += 1
            continue
        # Yeniden deneme hakkı bitti: atlanır. Sonsuza kadar denemek, bir
        # deliğin bütün çevrimi tutmasıdır.
        return result, False
