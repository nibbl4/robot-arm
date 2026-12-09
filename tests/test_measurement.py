"""Does the measuring tool of §3 really run: `app/measure_detection.py`.

Why this file exists: until 2026-09-21 this tool passed through no test, and it is
the tool that produces the numbers of the primary table of §3. So the only support
for the sentence "raw detection error 0.047 mm" was a record in docs/PROJECT.md;
nothing verified that the tool still ran and still produced numbers of that order.
Had the tool silently broken, only someone running it by hand would have seen.

A short run is enough, and the reason was measured (2026-09-21): detection is
deterministic. Five repeats on the same placement differ by 4e-8 mm (float noise),
and run in a separate process all 17 significant digits come out the same; the
placement generator is seeded from settings too (`sim/scene.py`, `random.Random`).
So 100 rounds and 3 rounds say the same thing; 100 rounds only samples the tail
better. Cost: 3 rounds ~2.2 s, 100 rounds ~30 s.

This short run does not produce a §3 figure. The number to be written into the
measurement log always comes from the full run; the job here is to catch
degradation. The pattern is the same as the cycle time test of
`tests/test_scenario.py`.
"""

from __future__ import annotations

from common import settings

# Round count of the short run. There are three scan poses, and since
# `_round_share` divides the rounds between poses, a number below 3 never tries some
# of them.
_SHORT_ROUNDS = 3


def test_measurement_tool_runs_and_meets_target() -> None:
    """The tool runs end to end and meets the targets of §3; the exit code is the gate.

    The exit code of `main()` comes from `_evaluate_target` and looks at more than the
    error thresholds: missed holes, misclassifications, invalid or ambiguous fits,
    identity accuracy below 100% and a wrong target list all have to be zero. So this
    single assert is a gate covering the whole image chain.

    When it turns red the question is not "shall we loosen the threshold" but which
    criterion failed and why. The answer is in the `measurement_done` log line.
    """
    from app import measure_detection as measurement_tool

    assert measurement_tool.main(["--rounds", str(_SHORT_ROUNDS)]) == 0


def test_measurement_targets_live_in_config() -> None:
    """The targets are not in code but in `vision.yaml`; the tool reads them (docs/CODING_RULES.md).
    """
    vision_cfg = settings.load("vision.yaml")
    mean_value = float(settings.get(vision_cfg, "measurement.target_mean_error_mm"))
    worst = float(settings.get(vision_cfg, "measurement.target_worst_error_mm"))

    assert 0.0 < mean_value <= worst, "targets are inconsistent"


def test_without_round_flag_config_value_used() -> None:
    """Without `--rounds` the round count comes from settings: the flag is not a default.

    If the flag had a default, the full §3 run would silently get shorter and the
    number in the table would no longer stand for 100 rounds.
    """
    from app import measure_detection as measurement_tool

    options = measurement_tool._read_options([])
    assert options.rounds is None

    options = measurement_tool._read_options(["--rounds", "5"])
    assert options.rounds == 5
