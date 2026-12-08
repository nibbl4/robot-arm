"""Sentences and counters of the inspection screen, without Qt."""

from __future__ import annotations

import pytest

from skills import quality
from skills.inspection import FindingRow, InspectionPacket
from ui import inspection_view as g


def _packet(verdict, findings=(), reason="ok") -> InspectionPacket:
    return InspectionPacket(None, verdict, reason, "", tuple(findings), 0.0, 0.1)


def _b(name, finding, kind="screw", deviation=None, diameter=None):
    return FindingRow(name, kind, finding, deviation, diameter, "")


def test_pass_green_fail_red_recheck_yellow():
    assert g.verdict_view(_packet(quality.VERDICT_PASS)).color == g.COLOR_PASS
    assert (
        g.verdict_view(_packet(quality.VERDICT_FAIL, [_b("v", quality.FINDING_NOT_DRILLED)])).color
        == g.COLOR_FAIL
    )
    assert (
        g.verdict_view(_packet(quality.VERDICT_RECHECK, reason=quality.REASON_SATURATION)).color
        == g.COLOR_RECHECK
    )


@pytest.mark.parametrize(
    "reason",
    [quality.REASON_SATURATION, quality.REASON_GLOBAL_ERROR, quality.REASON_INVALID_FIT,
     quality.REASON_AMBIGUOUS_IDENTITY, quality.FINDING_UNCERTAIN],
)
def test_every_recheck_reason_tells_operator_what_to_do(reason):
    view = g.verdict_view(_packet(quality.VERDICT_RECHECK, reason=reason))
    assert view.description_text != "The image is not good enough to decide. Inspect again."
    # The code name must not leak onto the screen.
    assert reason not in view.description_text


def test_unknown_recheck_reason_still_gives_sentence():
    assert g.verdict_view(_packet(quality.VERDICT_RECHECK, reason="new_reason")).description_text


def test_defect_sentences_name_hole_with_number():
    assert "not drilled" in g.defect_sentence(_b("screw_1_1", quality.FINDING_NOT_DRILLED))
    assert "0.80 mm" in g.defect_sentence(_b("screw_1_1", quality.FINDING_SHIFTED, deviation=0.8))
    assert "14.9 mm" in g.defect_sentence(
        _b("screw_0_1", quality.FINDING_BAD_DIAMETER, diameter=14.9)
    )
    assert "the pin does not appear to be fitted" in g.defect_sentence(
        _b("pin_0_0", quality.FINDING_WRONG_CONTENT, kind="pin")
    )
    assert "should be empty" in g.defect_sentence(_b("screw_1_2", quality.FINDING_WRONG_CONTENT))
    assert g.defect_sentence(_b("screw_0_2", quality.FINDING_OK)) is None


def test_counter_counts_and_finds_most_common_defect():
    s = g.InspectionCounter()
    s.add(_packet(quality.VERDICT_PASS))
    s.add(_packet(quality.VERDICT_FAIL, [_b("a", quality.FINDING_SHIFTED)]))
    s.add(
        _packet(
            quality.VERDICT_FAIL,
            [_b("b", quality.FINDING_SHIFTED), _b("c", quality.FINDING_NOT_DRILLED)],
        )
    )
    s.add(_packet(quality.VERDICT_RECHECK, reason=quality.REASON_SATURATION))
    assert (s.total, s.passed, s.failed_parts, s.recheck) == (4, 1, 2, 1)
    assert s.most_common_defect() == "shifted hole"
    assert s.lines()[0] == "Parts inspected: 4"
    s.reset()
    assert s.total == 0 and s.most_common_defect() is None
    assert s.lines()[-1].endswith("—")


def test_hole_rows_and_defect_rows_use_same_number():
    """The badge in the frame, the No in the table and the number on the defect line are
    the same number: all start from 1 in the order of `packet.findings`.
    """
    packet = _packet(
        quality.VERDICT_FAIL,
        [_b("pin_0", quality.FINDING_OK), _b("screw_1", quality.FINDING_SHIFTED, deviation=2.0),
         _b("screw_2", quality.FINDING_OK), _b("screw_3", quality.FINDING_NOT_DRILLED)],
    )
    assert [s.number for s in g.hole_rows(packet)] == [1, 2, 3, 4]
    assert [number for number, _ in g.defect_rows(packet)] == [2, 4]


def test_banner_does_not_repeat_duration():
    packet = _packet(quality.VERDICT_FAIL, [_b("v", quality.FINDING_NOT_DRILLED)])
    assert "s" not in g.machine_status("result", packet).lower.split()  # duration: quality panel


def test_metrics_follow_packet_and_dash_without_packet() -> None:
    assert g.dimensions(None) == [("Largest error", "—", "mm"), ("Defective holes", "—", "pcs")]
    shifted = FindingRow("v1", "screw", quality.FINDING_SHIFTED, -1.97, 13.2, "")
    good = FindingRow("v2", "screw", quality.FINDING_OK, 0.03, 13.3, "")
    p = InspectionPacket(None, quality.VERDICT_FAIL, "ok", "", (good, shifted), 0.0, 0.5)
    # The size of the error, not its sign: -1.97 > 0.03.
    assert g.dimensions(p) == [("Largest error", "1.97", "mm"), ("Defective holes", "1", "pcs")]


def test_event_rows_and_counters() -> None:
    passed = InspectionPacket(None, quality.VERDICT_PASS, "ok", "", (), 0.0, 0.5)
    s = g.event_row(passed)
    assert (s.kind, s.tone) == ("Verdict", "good") and "PASS" in s.text
    recheck = InspectionPacket(
        None, quality.VERDICT_RECHECK, quality.REASON_SATURATION, "", (), 0.0, 0.5
    )
    assert g.event_row(recheck).tone == "caution"
    lines = [s, g.event_row(recheck), g.error_event("x"), g.connection_event(1.2)]
    assert g.event_counts(lines) == (1, 1, 2)
    assert "1.2 s" in g.connection_event(1.2).text
