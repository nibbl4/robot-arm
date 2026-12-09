"""Error classes: the code form of the three classes in PROJECT.md §4.

The document has listed three classes since 2026-08-17:

    Recoverable          part not gripped, not detected    -> retry, skip
    Needs intervention   tray empty, no IK solution        -> ask the operator
    Fatal                communication lost, limit passed  -> stop and lock

The code did not make this distinction: all reasons were on one level and got
`skip_and_continue`, so "needs intervention" in effect meant "skip and carry
on" (PROJECT.md §10, one of the four gaps of phase 11).

The classification is not buried in code, it goes into the recipe. Not only
because of the rule in §4 ("no constants in application code"): which error
calls the operator differs from job to job. The same `collision_risk` means
"skip it, we will look later" in one job and "nobody touches the arm, come and
look" in another.

Recipe side, `config/scenarios/*.yaml`:

    scenario:
      error_classes:
        recoverable:  [...]
        intervention: [...]
        fatal:        [...]
      auto_answer: skip
      max_retries: 2           # when the operator says "retry"
      max_auto_attempts: 1     # recoverable class, without asking

The "retry" of the recoverable class was added on 2026-09-09. Until then the
code skipped straight away in this class, so where the document said "retry,
skip" there was only "skip" (PROJECT.md §4). It has to be admitted that the
difference does not show in simulation: the sim is deterministic, the same
command gives the same result, so retrying rescues nothing. On a real arm most
recoverable errors are temporary: posture oscillation, vibration that has not
died down, a part that moved a little. The feature is pinned by a test, not a
measurement (tests/test_panel.py).

An undefined reason counts as recoverable, on purpose: if the cycle stopped
when a new reason not named in the recipe appeared, that would surprise whoever
added it. The classification is not a safety mechanism; safety lives in the
guard (skills/guard.py) and in the hardware emergency stop (§5).
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Optional

from common import settings

CLASS_RECOVERABLE = "recoverable"
CLASS_INTERVENTION = "intervention"
CLASS_FATAL = "fatal"

CLASSES = (CLASS_RECOVERABLE, CLASS_INTERVENTION, CLASS_FATAL)


@dataclass(frozen=True)
class ErrorClasses:
    """Mapping from reason to class, and the retry counts.

    An empty mapping treats every reason as recoverable, so that calls without a
    gate or recipe (tests, direct use of a skill) behave exactly as before phase 11.
    """

    match: dict[str, str]

    # How many tries when the operator says "retry" (intervention class).
    max_retries: int = 0

    # How many tries without asking the operator, in the recoverable class.
    # A separate number, deliberately: an intervention retry happens after a
    # person has looked into the cell and said "try now", an automatic one
    # happens with nobody looking. The first costs human time and the second
    # cycle time; there is no reason to tie them to one number.
    max_auto_attempts: int = 0

    @classmethod
    def from_settings(cls, scenario_cfg: Optional[dict[str, Any]]) -> "ErrorClasses":
        if not scenario_cfg:
            return cls({})
        record = settings.if_present(scenario_cfg, "scenario.error_classes", None)
        match: dict[str, str] = {}
        for category in CLASSES:
            for reason in (record or {}).get(category, ()) or ():
                match[str(reason)] = category
        return cls(
            match,
            int(settings.if_present(scenario_cfg, "scenario.max_retries", 0)),
            int(settings.if_present(scenario_cfg, "scenario.max_auto_attempts", 0)),
        )

    def category(self, reason: str) -> str:
        return self.match.get(reason, CLASS_RECOVERABLE)
