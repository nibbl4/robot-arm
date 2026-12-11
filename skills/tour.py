"""Composite skill that visits the whole target list.

Why the loop is here and not in the scenario recipe: the recipe has to stay
flat. The moment loops, conditions and variables enter it, YAML turns into a
programming language and the claim "a scenario is a recipe, not code"
(PROJECT.md §4) collapses. The recipe says "visit the targets"; how many there
are, in which order and what happens if one fails is knowledge of this module.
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

# What happens if a hole fails.
ON_ERROR_SKIP = "skip_and_continue"
ON_ERROR_STOP = "stop"


def tour_targets(
    cell: Cell,
    targets: Sequence[Any],
    touch_cfg: dict[str, Any],
    error_behaviour: str = ON_ERROR_SKIP,
    classes: Optional[ErrorClasses] = None,
) -> TourResult:
    """Touches every target in turn.

    The default behaviour is skip and continue: in industry one hole failing is
    normal, bringing down the whole cycle is not. A skipped hole is counted and
    reported with its reason (PROJECT.md §2 item 7). The `stop` option exists for
    operations where an error could damage the part.

    With `classes`, the three error classes of §4 apply (phase 11): on a reason that
    needs intervention the operator is asked, and on a fatal one the tour stops.
    Without it every reason counts as recoverable, the behaviour before phase 11.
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
            _logger, "target_skipped", hole=result.model_name, reason=result.reason
        )
        # An operator stop ignores the error behaviour (phase 11). If the default
        # `skip_and_continue` applied here too, the arm would go to the next hole
        # right after being stopped and the key would mean nothing. The operator's
        # "end the round" answer and the fatal class are not overridden either, for
        # the same reason.
        if interrupted or error_behaviour == ON_ERROR_STOP:
            break

    duration_s = cell.arm.get_state().timestamp_s - start_s
    log.event(
        _logger,
        "tour_done",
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
    """Touches one target; asks the operator on an intervention class error.

    The second return value says whether the tour should be cut. It has to be
    carried separately: "this hole failed" and "no more holes in this round" are two
    decisions, and the second depends not on the reason but on the class and the
    operator's answer.

    The number of retries is limited by the recipe (`max_retries`). Left unlimited,
    a recipe with `auto_answer: retry` would put the cycle into an endless loop in a
    run without an operator.

    The recoverable class retries too (`max_auto_attempts`), and this was missing
    until 2026-09-09: the code skipped straight away in that class, so where §4 says
    "retry, skip" there was only "skip". The two counters are kept apart: had the
    operator's "retry" and the automatic one shared a budget, automatic tries on one
    error would use it up and leave the operator none when they later said "retry".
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
                _logger, "fatal_error", hole=result.model_name, reason=result.reason
            )
            return result, True
        if category != CLASS_INTERVENTION:
            # Recoverable: retried without asking the operator, then skipped. The
            # fatal class returned above and does not get here.
            if auto_attempt < classes.max_auto_attempts:
                auto_attempt += 1
                log.event(
                    _logger, "automatic_retry",
                    hole=result.model_name, reason=result.reason,
                    attempt=auto_attempt,
                )
                continue
            return result, False

        answer = cell.gate.ask(Question(reason=result.reason, model_name=result.model_name))
        log.event(
            _logger, "operator_asked",
            hole=result.model_name, reason=result.reason, answer=answer.choice,
        )
        if answer.choice == ANSWER_STOP or answer.choice == ANSWER_END_ROUND:
            return result, True
        if answer.choice == ANSWER_SKIP:
            return result, False
        if answer.choice == ANSWER_RETRY and attempt < classes.max_retries:
            attempt += 1
            continue
        # Retries used up: skip. Retrying forever would let one hole hold the whole
        # cycle.
        return result, False
