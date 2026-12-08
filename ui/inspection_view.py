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
    """Ekrandaki sayı: Türkçe ondalık virgülü; bilinmiyorsa uzun çizgi."""
    if value is None:
        return "—"
    return f"{value:.{digits}f}".replace(".", ",")

_RECHECK_REASON = {
    quality.REASON_SATURATION: (
        "Görüntü fazla parlak; parlayan yüzeyde boş delik dolu görünebilir. "
        "Işığı ya da parçanın açısını değiştirip tekrar bakın."
    ),
    quality.REASON_GLOBAL_ERROR: (
        "Deliklerin çoğu aynı anda yanlış görünüyor; bu parçadan çok kameradan "
        "geliyor olabilir. Odağı, kameranın yerini ve kalibrasyonu kontrol edin."
    ),
    quality.REASON_INVALID_FIT: (
        "Parça bulunamadı ya da tarife uymuyor. Doğru parçanın kameranın "
        "önünde olduğundan emin olun."
    ),
    quality.REASON_AMBIGUOUS_IDENTITY: (
        "Parça simetrik durduğu için hangi deliğin hangisi olduğu anlaşılamadı. "
        "Parçayı besleme yönüne göre koyup tekrar bakın."
    ),
    quality.FINDING_UNCERTAIN: (
        "Bir ya da daha çok delik net okunamadı. Odağı ve ışığı kontrol edip "
        "tekrar bakın."
    ),
}


@dataclass(frozen=True)
class VerdictView:
    title_text: str
    description_text: str
    color: str


def pending() -> VerdictView:
    return VerdictView("HAZIR", "Parçayı kameranın önüne koyup Denetle'ye basın.", COLOR_PENDING)


def verdict_view(packet: InspectionPacket) -> VerdictView:
    if packet.verdict == quality.VERDICT_PASS:
        return VerdictView("GEÇTİ", "Bütün delikler yerinde ve beklenen gibi.", COLOR_PASS)
    if packet.verdict == quality.VERDICT_FAIL:
        quantity = sum(1 for b in packet.findings if b.finding in _DEFECTS)
        return VerdictView(
            "KALDI",
            f"{quantity} delikte kusur var; aşağıda hangileri olduğu yazıyor.",
            COLOR_FAIL,
        )
    return VerdictView(
        "TEKRAR BAK",
        _RECHECK_REASON.get(
            packet.reason, "Görüntü karar vermeye yetmiyor. Tekrar bakın."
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
        return f"{finding.name}: tarifteki yerde delik yok (açılmamış)."
    if finding.finding == quality.FINDING_SHIFTED:
        mm = count(finding.error_mm, 2) if finding.error_mm is not None else "?"
        return f"{finding.name}: yerinden {mm} mm kaymış."
    if finding.finding == quality.FINDING_BAD_DIAMETER:
        mm = count(finding.diameter_mm, 1) if finding.diameter_mm is not None else "?"
        return f"{finding.name}: çapı komşu deliklerden farklı ({mm} mm ölçüldü)."
    if finding.finding == quality.FINDING_WRONG_CONTENT:
        if finding.kind == "pin":
            return f"{finding.name}: pim takılı görünmüyor."
        return f"{finding.name}: içi boş olmalıydı ama dolu görünüyor."
    if finding.finding == quality.FINDING_UNCERTAIN:
        return f"{finding.name}: net okunamadı."
    return None


def defect_sentences(packet: InspectionPacket) -> list[str]:
    return [c for c in (defect_sentence(b) for b in packet.findings) if c is not None]


# Delik tablosunun "Sonuç" sütunu: bulgu -> (kısa metin, ton).
_FINDING_LABEL = {
    quality.FINDING_OK: ("Uygun", "good"),
    quality.FINDING_NOT_DRILLED: ("Açılmamış", "bad"),
    quality.FINDING_SHIFTED: ("Kaymış", "bad"),
    quality.FINDING_BAD_DIAMETER: ("Çap hatalı", "bad"),
    quality.FINDING_WRONG_CONTENT: ("İçi yanlış", "bad"),
    quality.FINDING_UNCERTAIN: ("Belirsiz", "caution"),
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
        return MachineStatus("BAĞLANIYOR", "Kamera ve kol hazırlanıyor", "idle")
    if stage == "ready":
        return MachineStatus("HAZIR", "Parça bekleniyor", "idle")
    if stage == "inspecting":
        return MachineStatus("DENETLENİYOR", "Kamera parçaya bakıyor", "running")
    if stage == "error":
        return MachineStatus("HATA", "Denetim tamamlanamadı", "bad")
    if stage == "teaching":
        return MachineStatus("PARÇA TANITMA", "Kol sabit, beyan bekleniyor", "idle")
    if stage == "teaching_measuring":
        return MachineStatus("ÖLÇÜYOR", "Kol hareket ediyor", "running")
    if stage == "result" and packet is not None:
        # Süre burada YOK: kalite panelinin başlığında duruyor; aynı bilgiyi
        # iki yerde yazmak ekranı kalabalıklaştırıyordu.
        if packet.verdict == quality.VERDICT_PASS:
            return MachineStatus("GEÇTİ", "Parça uygun", "good")
        if packet.verdict == quality.VERDICT_FAIL:
            return MachineStatus("KALDI", "Parça kusurlu", "bad")
        return MachineStatus("TEKRAR BAK", "Görüntü yetersiz", "caution")
    raise ValueError(f"bilinmeyen asama: {stage!r}")


_DEFECT_NAME = {
    quality.FINDING_NOT_DRILLED: "açılmamış delik",
    quality.FINDING_SHIFTED: "kaymış delik",
    quality.FINDING_BAD_DIAMETER: "yanlış çaplı delik",
    quality.FINDING_WRONG_CONTENT: "içi yanlış (pim/vida)",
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
            ("Bakılan", str(self.total), ""),
            ("Geçti", str(self.passed), "good" if self.passed else ""),
            ("Kaldı", str(self.failed_parts), "bad" if self.failed_parts else ""),
            ("Tekrar bakılacak", str(self.recheck), "caution" if self.recheck else ""),
            ("En sık kusur", most if most else "—", ""),
        ]

    def lines(self) -> list[str]:
        """Panelde alt alta gösterilecek sayaç satırları."""
        most = self.most_common_defect()
        return [
            f"Bakılan parça: {self.total}",
            f"Geçti: {self.passed}",
            f"Kaldı: {self.failed_parts}",
            f"Tekrar bakılacak: {self.recheck}",
            f"En sık kusur: {most if most else '—'}",
        ]


def dimensions(packet: Optional[InspectionPacket]) -> list[tuple[str, str, str]]:
    """Kalite panelindeki büyük ölçü değerleri: (etiket, değer, birim).

    Paket yoksa (henüz denetim yapılmadı) değerler uzun çizgidir. "En büyük
    sapma" yalnız ölçülebilen delikler arasındadır; hiçbirinde sapma yoksa
    uzun çizgi. "Kusurlu delik" kusur sayılan bulguların adedidir.
    """
    if packet is None:
        return [("En büyük sapma", "—", "mm"), ("Kusurlu delik", "—", "adet")]
    errors = [abs(b.error_mm) for b in packet.findings if b.error_mm is not None]
    defective = sum(1 for b in packet.findings if b.finding in _DEFECTS)
    return [
        ("En büyük sapma", count(max(errors), 2) if errors else "—", "mm"),
        ("Kusurlu delik", str(defective), "adet"),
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
        text = f"{g.title_text} · {len(packet.findings)} delik de uygun"
    elif packet.verdict == quality.VERDICT_FAIL:
        text = f"{g.title_text} · " + " ".join(defect_sentences(packet))
    else:
        text = f"{g.title_text} · {g.description_text}"
    return EventRow("Hüküm", TONE[g.color], text)


def recipe_event(name: str, hole_quantity: int) -> EventRow:
    return EventRow("Bilgi", "idle", f"Denetim tarifi: {name} ({hole_quantity} delik).")


def saved_event(name: str) -> EventRow:
    return EventRow("Bilgi", "good", f"Yeni parça kaydedildi: {name}.")


def recipe_list(directory: Path) -> list[tuple[str, str]]:
    """Seçilebilir parça tarifleri: [(ad, config köküne göre yol)], ada göre sıralı.

    Yalnız `<dizin>/*.yaml`; öğretmenin bıraktığı `.yaml.yedek` dosyaları
    listeye girmez. Yol `ayarlar.yukle`nin beklediği biçimde ("parts/x.yaml").
    """
    return [(y.stem, f"{directory.name}/{y.name}") for y in sorted(directory.glob("*.yaml"))]


def error_event(message: str) -> EventRow:
    return EventRow("Hata", "bad", message)


def connection_event(setup_s: float) -> EventRow:
    return EventRow(
        "Bilgi", "idle", f"Kamera ve kol hazır, bağlantı {count(setup_s, 1)} s sürdü."
    )


def event_counts(lines: list[EventRow]) -> tuple[int, int, int]:
    """Üst banttaki alarm sayaçları: (kusur/hata, tekrar bakılacak, bilgi).

    Kırmızı = `kotu` tonlu satırlar (KALDI ve hata), sarı = `dikkat` (TEKRAR
    BAK), mavi = geri kalanı (GEÇTİ, bağlantı bilgisi).
    """
    bad = sum(1 for s in lines if s.tone == "bad")
    caution = sum(1 for s in lines if s.tone == "caution")
    return bad, caution, len(lines) - bad - caution
