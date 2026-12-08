"""Denetim ekranının METNİ ve SAYAÇLARI — Qt tanımaz.

`ui/form.py` ve `ui/formatting.py` ile aynı ayrım: ekranda ne yazacağına ve
hangi renk anahtarının kullanılacağına burada karar verilir, pencere yalnız
gösterir. Böylece cümleler pencere açılmadan sınanır.

Dil kuralı: hata mesajı operatöre NE YAPACAĞINI söyler ve kod adı
göstermez. "ambiguous_identity" bir operatörün anlayacağı şey değil; "parça
simetrik durduğu için hangi delik hangisi anlaşılamadı" öyledir.
"""

from __future__ import annotations

from collections import Counter
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional

from skills import quality
from skills.inspection import FindingRow, InspectionPacket

# Palet anahtarları (operator.qt.renkler.<tema>). Yeni renk icat edilmedi:
# kusur = "hata", emin değilim = "uyari"; yalnız "basari" eklendi.
COLOR_PASS = "success"
COLOR_FAIL = "error"
COLOR_RECHECK = "warning"
COLOR_PENDING = "text_secondary"

# Endüstriyel panelin ton adları (`ui/formatting.py: TONLAR`). Hükmün renk
# anahtarı panelde bir TONA karşılık gelir; renk değerini palet verir.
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
    """Kusurlu deliğin tek cümlesi; kusuru olmayan delik için None."""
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


# Delik tablosunun "Sonuç" sütunu: bulgu -> (kısa metin, ton).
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
    """Delik tablosunun bir satırı — yalnız metin ve ton, Qt yok.

    `vurgu`: kusurun hangi ölçüde olduğu ("sapma", "cap" ya da None). Panel
    YALNIZ o hücreyi renklendirir; satırın geri kalanı nötr kalır, çünkü
    operatörün bakması gereken yer tek hücredir.
    """

    no: int
    name: str
    kind: str
    result: str
    tone: str
    deviation: str
    diameter: str
    accent: Optional[str]


def hole_rows(packet: InspectionPacket) -> list[HoleRow]:
    """Tablo satırları. `no` kadrajdaki rozetle AYNI sayıdır: ikisi de
    `paket.bulgular` sırasından 1'den başlar (`ui/inspection_process.py`)."""
    lines = []
    for no, b in enumerate(packet.findings, start=1):
        text, tone = _FINDING_LABEL.get(b.finding, (b.finding, "caution"))
        accent = None
        if b.finding == quality.FINDING_SHIFTED:
            accent = "deviation"
        elif b.finding == quality.FINDING_BAD_DIAMETER:
            accent = "diameter"
        lines.append(
            HoleRow(
                no,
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
    """Kusurlu deliklerin (numara, tek cümle) çiftleri; numara tablodakiyle aynı."""
    result = []
    for no, b in enumerate(packet.findings, start=1):
        sentence = defect_sentence(b)
        if sentence is not None:
            result.append((no, sentence))
    return result


@dataclass(frozen=True)
class MachineStatus:
    """Üst banttaki durum alanı: büyük kelime, altında kısa açıklama, ton."""

    word: str
    lower: str
    tone: str


def machine_status(
    stage: str, packet: Optional[InspectionPacket] = None
) -> MachineStatus:
    """Pencerenin aşaması -> bantta gösterilecek durum.

    Aşamalar: "baglaniyor", "hazir", "denetleniyor", "sonuc" (paket gerekir),
    "hata"; Parça tanıt sekmesi için "ogretme" ve "teaching_measuring".
    Kelimeler büyük harf; ekranın geri kalanı değil — durum alanı operatörün
    uzaktan okuduğu tek yer.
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
        # Süre burada YOK: kalite panelinin başlığında duruyor; aynı bilgiyi
        # iki yerde yazmak ekranı kalabalıklaştırıyordu.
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
    """Oturum sayaçları: kaç parça bakıldı, kaçı kaldı, en çok hangi kusur."""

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
        round_no, _ = self.defect_kinds.most_common(1)[0]
        return _DEFECT_NAME[round_no]

    def fields(self) -> list[tuple[str, str, str]]:
        """Sayaç şeridinin alanları: (etiket, değer, ton). Ton boşsa nötr."""
        most = self.most_common_defect()
        return [
            ("Inspected", str(self.total), ""),
            ("Passed", str(self.passed), "good" if self.passed else ""),
            ("Failed", str(self.failed_parts), "bad" if self.failed_parts else ""),
            ("To recheck", str(self.recheck), "caution" if self.recheck else ""),
            ("Top defect", most if most else "—", ""),
        ]

    def lines(self) -> list[str]:
        """Panelde alt alta gösterilecek sayaç satırları."""
        most = self.most_common_defect()
        return [
            f"Parts inspected: {self.total}",
            f"Passed: {self.passed}",
            f"Failed: {self.failed_parts}",
            f"To recheck: {self.recheck}",
            f"Top defect: {most if most else '—'}",
        ]


def dimensions(packet: Optional[InspectionPacket]) -> list[tuple[str, str, str]]:
    """Kalite panelindeki büyük ölçü değerleri: (etiket, değer, birim).

    Paket yoksa (henüz denetim yapılmadı) değerler uzun çizgidir. "En büyük
    sapma" yalnız ölçülebilen delikler arasındadır; hiçbirinde sapma yoksa
    uzun çizgi. "Kusurlu delik" kusur sayılan bulguların adedidir.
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
    """Olay kaydının bir satırı. `tur`: "Hüküm", "Hata" ya da "Bilgi"."""

    round_no: str
    tone: str
    text: str


def event_row(packet: InspectionPacket) -> EventRow:
    """Bir denetimin olay kaydındaki tek satırı."""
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
    """Seçilebilir parça tarifleri: [(ad, config köküne göre yol)], ada göre sıralı.

    Yalnız `<dizin>/*.yaml`; öğretmenin bıraktığı `.yaml.yedek` dosyaları
    listeye girmez. Yol `ayarlar.yukle`nin beklediği biçimde ("parts/x.yaml").
    """
    return [(y.stem, f"{directory.name}/{y.name}") for y in sorted(directory.glob("*.yaml"))]


def error_event(message: str) -> EventRow:
    return EventRow("Error", "bad", message)


def connection_event(setup_s: float) -> EventRow:
    return EventRow(
        "Info", "idle", f"Camera and arm ready; connecting took {count(setup_s, 1)} s."
    )


def event_counts(lines: list[EventRow]) -> tuple[int, int, int]:
    """Üst banttaki alarm sayaçları: (kusur/hata, tekrar bakılacak, bilgi).

    Kırmızı = `kotu` tonlu satırlar (KALDI ve hata), sarı = `dikkat` (TEKRAR
    BAK), mavi = geri kalanı (GEÇTİ, bağlantı bilgisi).
    """
    bad = sum(1 for s in lines if s.tone == "bad")
    caution = sum(1 for s in lines if s.tone == "caution")
    return bad, caution, len(lines) - bad - caution
