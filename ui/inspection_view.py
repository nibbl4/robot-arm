"""Texts and counters of the inspection screen, without Qt.

The same split as in `ui/form.py` and `ui/formatting.py`: what is written on
screen and which colour key is used is decided here, and the window only shows it.
So the sentences are tested without opening a window.

Language rule: an error message tells the operator what to do and shows no code
name. "ambiguous_identity" is not something an operator understands; "the part is
lying symmetrically, so it could not be told which hole is which" is.
"""

from __future__ import annotations

from collections import Counter
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional

from skills import quality
from skills.inspection import FindingRow, InspectionPacket

# Palette keys (operator.qt.colors.<theme>). No new colour was invented: defect =
# "error", not sure = "warning"; only "success" was added.
COLOR_PASS = "success"
COLOR_FAIL = "error"
COLOR_RECHECK = "warning"
COLOR_PENDING = "text_secondary"

# Tone names of the industrial panel (`TONES` in ui/formatting.py). The colour key
# of a verdict corresponds to a tone in the panel; the palette gives the colour
# value.
TONE = {
    COLOR_PASS: "good",
    COLOR_FAIL: "bad",
    COLOR_RECHECK: "caution",
    COLOR_PENDING: "idle",
}


def count(value: Optional[float], digits: int) -> str:
    """Number as shown on screen; a long dash if unknown."""
    if value is None:
        return "—"
    return f"{value:.{digits}f}"

_RECHECK_REASON = {
    quality.REASON_SATURATION: (
        "The image is too bright; on a glaring surface an empty hole can look filled. Change the "
        "light or the angle of the part and inspect again."
    ),
    quality.REASON_GLOBAL_ERROR: (
        "Most holes look wrong at once; the cause is more likely the camera than the part. Check "
        "the focus, the camera position and the calibration."
    ),
    quality.REASON_INVALID_FIT: (
        "The part was not found or does not match the recipe. Make sure the right part is in "
        "front of the camera."
    ),
    quality.REASON_AMBIGUOUS_IDENTITY: (
        "The part is symmetric in this position, so the holes cannot be told apart. Place it "
        "according to the feed direction and inspect again."
    ),
    quality.FINDING_UNCERTAIN: (
        "One or more holes could not be read clearly. Check the focus and the light and inspect "
        "again."
    ),
}


@dataclass(frozen=True)
class VerdictView:
    title_text: str
    description_text: str
    color: str


def pending() -> VerdictView:
    return VerdictView("READY", (
        "Place the part in front of the camera and press Inspect."
    ), COLOR_PENDING)


def verdict_view(packet: InspectionPacket) -> VerdictView:
    if packet.verdict == quality.VERDICT_PASS:
        return VerdictView("PASS", "All holes are in place and as expected.", COLOR_PASS)
    if packet.verdict == quality.VERDICT_FAIL:
        quantity = sum(1 for b in packet.findings if b.finding in _DEFECTS)
        return VerdictView(
            "FAIL",
            f"Defects in {quantity} hole(s); they are listed below.",
            COLOR_FAIL,
        )
    return VerdictView(
        "RECHECK",
        _RECHECK_REASON.get(
            packet.reason, "The image is not good enough to decide. Inspect again."
        ),
        COLOR_RECHECK,
    )


_DEFECTS = (
    quality.FINDING_NOT_DRILLED,
    quality.FINDING_SHIFTED,
    quality.FINDING_BAD_DIAMETER,
    quality.FINDING_WRONG_CONTENT,
)


def defect_sentence(finding: FindingRow) -> Optional[str]:
    """The one sentence of a defective hole; None for a hole without a defect."""
    if finding.finding == quality.FINDING_NOT_DRILLED:
        return f"{finding.name}: no hole at the recipe position (not drilled)."
    if finding.finding == quality.FINDING_SHIFTED:
        mm = count(finding.error_mm, 2) if finding.error_mm is not None else "?"
        return f"{finding.name}: shifted {mm} mm from its position."
    if finding.finding == quality.FINDING_BAD_DIAMETER:
        mm = count(finding.diameter_mm, 1) if finding.diameter_mm is not None else "?"
        return f"{finding.name}: diameter differs from neighbouring holes (measured {mm} mm)."
    if finding.finding == quality.FINDING_WRONG_CONTENT:
        if finding.kind == "pin":
            return f"{finding.name}: the pin does not appear to be fitted."
        return f"{finding.name}: should be empty but looks filled."
    if finding.finding == quality.FINDING_UNCERTAIN:
        return f"{finding.name}: could not be read clearly."
    return None


def defect_sentences(packet: InspectionPacket) -> list[str]:
    return [c for c in (defect_sentence(b) for b in packet.findings) if c is not None]


# "Result" column of the hole table: finding -> (short text, tone).
_FINDING_LABEL = {
    quality.FINDING_OK: ("Good", "good"),
    quality.FINDING_NOT_DRILLED: ("Not drilled", "bad"),
    quality.FINDING_SHIFTED: ("Shifted", "bad"),
    quality.FINDING_BAD_DIAMETER: ("Wrong size", "bad"),
    quality.FINDING_WRONG_CONTENT: ("Wrong fill", "bad"),
    quality.FINDING_UNCERTAIN: ("Unclear", "caution"),
}


@dataclass(frozen=True)
class HoleRow:
    """One row of the hole table: text and tone only, no Qt.

    `emphasis`: which measurement the defect is in (error, diameter or None). The
    panel colours only that cell; the rest of the row stays neutral, because the
    operator has one cell to look at.
    """

    number: int
    name: str
    kind: str
    result: str
    tone: str
    deviation: str
    diameter: str
    accent: Optional[str]


def hole_rows(packet: InspectionPacket) -> list[HoleRow]:
    """Table rows. `number` is the same number as the badge in the picture: both start at 1
    from the order of `packet.findings` (`ui/inspection_process.py`).
    """
    lines = []
    for number, b in enumerate(packet.findings, start=1):
        text, tone = _FINDING_LABEL.get(b.finding, (b.finding, "caution"))
        accent = None
        if b.finding == quality.FINDING_SHIFTED:
            accent = "deviation"
        elif b.finding == quality.FINDING_BAD_DIAMETER:
            accent = "diameter"
        lines.append(
            HoleRow(
                number,
                b.name,
                b.kind,
                text,
                tone,
                count(b.error_mm, 2),
                count(b.diameter_mm, 1),
                accent,
            )
        )
    return lines


def defect_rows(packet: InspectionPacket) -> list[tuple[int, str]]:
    """(number, one sentence) pairs of defective holes; the number matches the table."""
    result = []
    for number, b in enumerate(packet.findings, start=1):
        sentence = defect_sentence(b)
        if sentence is not None:
            result.append((number, sentence))
    return result


@dataclass(frozen=True)
class MachineStatus:
    """State area of the top bar: a large word, a short explanation below, a tone."""

    word: str
    lower: str
    tone: str


def machine_status(
    stage: str, packet: Optional[InspectionPacket] = None
) -> MachineStatus:
    """Stage of the window -> state to show in the bar.

    Stages: "connecting", "ready", "inspecting", "result" (needs a packet), "error";
    for the teaching tab "teaching" and "teaching_measuring". The words are upper
    case, the rest of the screen is not: the state area is the one place the operator
    reads from a distance.
    """
    if stage == "connecting":
        return MachineStatus("CONNECTING", "Preparing camera and arm", "idle")
    if stage == "ready":
        return MachineStatus("READY", "Waiting for a part", "idle")
    if stage == "inspecting":
        return MachineStatus("INSPECTING", "Camera is looking at the part", "running")
    if stage == "error":
        return MachineStatus("ERROR", "Inspection did not complete", "bad")
    if stage == "teaching":
        return MachineStatus("PART TEACHING", "Arm still, waiting for input", "idle")
    if stage == "teaching_measuring":
        return MachineStatus("MEASURING", "Arm is moving", "running")
    if stage == "result" and packet is not None:
        # The duration is not here: it is in the title of the quality panel; writing the
        # same information in two places cluttered the screen.
        if packet.verdict == quality.VERDICT_PASS:
            return MachineStatus("PASS", "Part is good", "good")
        if packet.verdict == quality.VERDICT_FAIL:
            return MachineStatus("FAIL", "Part is defective", "bad")
        return MachineStatus("RECHECK", "Image not good enough", "caution")
    raise ValueError(f"unknown stage: {stage!r}")


_DEFECT_NAME = {
    quality.FINDING_NOT_DRILLED: "hole not drilled",
    quality.FINDING_SHIFTED: "shifted hole",
    quality.FINDING_BAD_DIAMETER: "wrong hole size",
    quality.FINDING_WRONG_CONTENT: "wrong fill (pin/screw)",
}


@dataclass
class InspectionCounter:
    """Session counters: how many parts were looked at, how many failed, the most common defect."""

    total: int = 0
    passed: int = 0
    failed_parts: int = 0
    recheck: int = 0
    defect_kinds: Counter = field(default_factory=Counter)

    def add(self, packet: InspectionPacket) -> None:
        self.total += 1
        if packet.verdict == quality.VERDICT_PASS:
            self.passed += 1
        elif packet.verdict == quality.VERDICT_FAIL:
            self.failed_parts += 1
            for finding in packet.findings:
                if finding.finding in _DEFECTS:
                    self.defect_kinds[finding.finding] += 1
        else:
            self.recheck += 1

    def reset(self) -> None:
        self.total = self.passed = self.failed_parts = self.recheck = 0
        self.defect_kinds.clear()

    def most_common_defect(self) -> Optional[str]:
        if not self.defect_kinds:
            return None
        kind, _ = self.defect_kinds.most_common(1)[0]
        return _DEFECT_NAME[kind]

    def fields(self) -> list[tuple[str, str, str]]:
        """Fields of the counter strip: (label, value, tone). An empty tone is neutral."""
        most = self.most_common_defect()
        return [
            ("Inspected", str(self.total), ""),
            ("Passed", str(self.passed), "good" if self.passed else ""),
            ("Failed", str(self.failed_parts), "bad" if self.failed_parts else ""),
            ("To recheck", str(self.recheck), "caution" if self.recheck else ""),
            ("Top defect", most if most else "—", ""),
        ]

    def lines(self) -> list[str]:
        """Counter rows to show one under another in the panel."""
        most = self.most_common_defect()
        return [
            f"Parts inspected: {self.total}",
            f"Passed: {self.passed}",
            f"Failed: {self.failed_parts}",
            f"To recheck: {self.recheck}",
            f"Top defect: {most if most else '—'}",
        ]


def dimensions(packet: Optional[InspectionPacket]) -> list[tuple[str, str, str]]:
    """Large measurement values of the quality panel: (label, value, unit).

    With no packet (no inspection yet) the values are a long dash. "Largest error" is
    only over holes that could be measured; a long dash if none has an error.
    "Defective holes" is the number of findings counted as defects.
    """
    if packet is None:
        return [("Largest error", "—", "mm"), ("Defective holes", "—", "pcs")]
    errors = [abs(b.error_mm) for b in packet.findings if b.error_mm is not None]
    defective = sum(1 for b in packet.findings if b.finding in _DEFECTS)
    return [
        ("Largest error", count(max(errors), 2) if errors else "—", "mm"),
        ("Defective holes", str(defective), "pcs"),
    ]


@dataclass(frozen=True)
class EventRow:
    """One row of the event log. `kind`: verdict, error or information."""

    kind: str
    tone: str
    text: str


def event_row(packet: InspectionPacket) -> EventRow:
    """The single row of an inspection in the event log."""
    g = verdict_view(packet)
    if packet.verdict == quality.VERDICT_PASS:
        text = f"{g.title_text} · all {len(packet.findings)} holes good"
    elif packet.verdict == quality.VERDICT_FAIL:
        text = f"{g.title_text} · " + " ".join(defect_sentences(packet))
    else:
        text = f"{g.title_text} · {g.description_text}"
    return EventRow("Verdict", TONE[g.color], text)


def recipe_event(name: str, hole_quantity: int) -> EventRow:
    return EventRow("Info", "idle", f"Inspection recipe: {name} ({hole_quantity} holes).")


def saved_event(name: str) -> EventRow:
    return EventRow("Info", "good", f"New part saved: {name}.")


def recipe_list(directory: Path) -> list[tuple[str, str]]:
    """Selectable part recipes: [(name, path relative to the config root)], sorted by name.

    Only `<directory>/*.yaml`; the `.yaml.bak` style backup files teaching leaves do
    not enter the list. The path is in the form `settings.load` expects
    ("parts/x.yaml").
    """
    return [(y.stem, f"{directory.name}/{y.name}") for y in sorted(directory.glob("*.yaml"))]


def error_event(message: str) -> EventRow:
    return EventRow("Error", "bad", message)


def connection_event(setup_s: float) -> EventRow:
    return EventRow(
        "Info", "idle", f"Camera and arm ready; connecting took {count(setup_s, 1)} s."
    )


def event_counts(lines: list[EventRow]) -> tuple[int, int, int]:
    """Alarm counters of the top bar: (defect/error, to recheck, information).

    Red = rows with the bad tone (FAIL and error), yellow = attention (RECHECK), blue =
    the rest (PASS, connection notes).
    """
    bad = sum(1 for s in lines if s.tone == "bad")
    caution = sum(1 for s in lines if s.tone == "caution")
    return bad, caution, len(lines) - bad - caution
