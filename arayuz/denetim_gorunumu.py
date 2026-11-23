"""Denetim ekranının METNİ ve SAYAÇLARI — Qt tanımaz.

`arayuz/form.py` ve `arayuz/bicim.py` ile aynı ayrım: ekranda ne yazacağına ve
hangi renk anahtarının kullanılacağına burada karar verilir, pencere yalnız
gösterir. Böylece cümleler pencere açılmadan sınanır.

Dil kuralı: hata mesajı operatöre NE YAPACAĞINI söyler ve kod adı
göstermez. "kimlik_belirsiz" bir operatörün anlayacağı şey değil; "parça
simetrik durduğu için hangi delik hangisi anlaşılamadı" öyledir.
"""

from __future__ import annotations

from collections import Counter
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional

from yetenek import kalite
from yetenek.denetim import BulguSatiri, DenetimPaketi

# Palet anahtarları (operator.qt.renkler.<tema>). Yeni renk icat edilmedi:
# kusur = "hata", emin değilim = "uyari"; yalnız "basari" eklendi.
RENK_GECTI = "basari"
RENK_KALDI = "hata"
RENK_TEKRAR = "uyari"
RENK_BEKLIYOR = "yazi_ikincil"

# Endüstriyel panelin ton adları (`arayuz/bicim.py: TONLAR`). Hükmün renk
# anahtarı panelde bir TONA karşılık gelir; renk değerini palet verir.
TON = {
    RENK_GECTI: "iyi",
    RENK_KALDI: "kotu",
    RENK_TEKRAR: "dikkat",
    RENK_BEKLIYOR: "bosta",
}


def sayi(deger: Optional[float], basamak: int) -> str:
    """Ekrandaki sayı: Türkçe ondalık virgülü; bilinmiyorsa uzun çizgi."""
    if deger is None:
        return "—"
    return f"{deger:.{basamak}f}".replace(".", ",")

_TEKRAR_SEBEBI = {
    kalite.SEBEP_DOYGUNLUK: (
        "Görüntü fazla parlak; parlayan yüzeyde boş delik dolu görünebilir. "
        "Işığı ya da parçanın açısını değiştirip tekrar bakın."
    ),
    kalite.SEBEP_GENEL_SAPMA: (
        "Deliklerin çoğu aynı anda yanlış görünüyor; bu parçadan çok kameradan "
        "geliyor olabilir. Odağı, kameranın yerini ve kalibrasyonu kontrol edin."
    ),
    kalite.SEBEP_OTURTMA_GECERSIZ: (
        "Parça bulunamadı ya da tarife uymuyor. Doğru parçanın kameranın "
        "önünde olduğundan emin olun."
    ),
    kalite.SEBEP_KIMLIK_BELIRSIZ: (
        "Parça simetrik durduğu için hangi deliğin hangisi olduğu anlaşılamadı. "
        "Parçayı besleme yönüne göre koyup tekrar bakın."
    ),
    kalite.BULGU_BELIRSIZ: (
        "Bir ya da daha çok delik net okunamadı. Odağı ve ışığı kontrol edip "
        "tekrar bakın."
    ),
}


@dataclass(frozen=True)
class HukumGorunumu:
    baslik: str
    aciklama: str
    renk: str


def bekleyen() -> HukumGorunumu:
    return HukumGorunumu("HAZIR", "Parçayı kameranın önüne koyup Denetle'ye basın.", RENK_BEKLIYOR)


def hukum_gorunumu(paket: DenetimPaketi) -> HukumGorunumu:
    if paket.hukum == kalite.HUKUM_GECTI:
        return HukumGorunumu("GEÇTİ", "Bütün delikler yerinde ve beklenen gibi.", RENK_GECTI)
    if paket.hukum == kalite.HUKUM_KALDI:
        adet = sum(1 for b in paket.bulgular if b.bulgu in _KUSURLAR)
        return HukumGorunumu(
            "KALDI",
            f"{adet} delikte kusur var; aşağıda hangileri olduğu yazıyor.",
            RENK_KALDI,
        )
    return HukumGorunumu(
        "TEKRAR BAK",
        _TEKRAR_SEBEBI.get(
            paket.sebep, "Görüntü karar vermeye yetmiyor. Tekrar bakın."
        ),
        RENK_TEKRAR,
    )


_KUSURLAR = (
    kalite.BULGU_ACILMAMIS,
    kalite.BULGU_KAYMIS,
    kalite.BULGU_CAP_HATALI,
    kalite.BULGU_ICI_YANLIS,
)


def kusur_cumlesi(bulgu: BulguSatiri) -> Optional[str]:
    """Kusurlu deliğin tek cümlesi; kusuru olmayan delik için None."""
    if bulgu.bulgu == kalite.BULGU_ACILMAMIS:
        return f"{bulgu.ad}: tarifteki yerde delik yok (açılmamış)."
    if bulgu.bulgu == kalite.BULGU_KAYMIS:
        mm = sayi(bulgu.sapma_mm, 2) if bulgu.sapma_mm is not None else "?"
        return f"{bulgu.ad}: yerinden {mm} mm kaymış."
    if bulgu.bulgu == kalite.BULGU_CAP_HATALI:
        mm = sayi(bulgu.cap_mm, 1) if bulgu.cap_mm is not None else "?"
        return f"{bulgu.ad}: çapı komşu deliklerden farklı ({mm} mm ölçüldü)."
    if bulgu.bulgu == kalite.BULGU_ICI_YANLIS:
        if bulgu.tip == "pim":
            return f"{bulgu.ad}: pim takılı görünmüyor."
        return f"{bulgu.ad}: içi boş olmalıydı ama dolu görünüyor."
    if bulgu.bulgu == kalite.BULGU_BELIRSIZ:
        return f"{bulgu.ad}: net okunamadı."
    return None


def kusur_cumleleri(paket: DenetimPaketi) -> list[str]:
    return [c for c in (kusur_cumlesi(b) for b in paket.bulgular) if c is not None]


# Delik tablosunun "Sonuç" sütunu: bulgu -> (kısa metin, ton).
_BULGU_ETIKETI = {
    kalite.BULGU_TAMAM: ("Uygun", "iyi"),
    kalite.BULGU_ACILMAMIS: ("Açılmamış", "kotu"),
    kalite.BULGU_KAYMIS: ("Kaymış", "kotu"),
    kalite.BULGU_CAP_HATALI: ("Çap hatalı", "kotu"),
    kalite.BULGU_ICI_YANLIS: ("İçi yanlış", "kotu"),
    kalite.BULGU_BELIRSIZ: ("Belirsiz", "dikkat"),
}


@dataclass(frozen=True)
class DelikSatiri:
    """Delik tablosunun bir satırı — yalnız metin ve ton, Qt yok.

    `vurgu`: kusurun hangi ölçüde olduğu ("sapma", "cap" ya da None). Panel
    YALNIZ o hücreyi renklendirir; satırın geri kalanı nötr kalır, çünkü
    operatörün bakması gereken yer tek hücredir.
    """

    no: int
    ad: str
    tip: str
    sonuc: str
    ton: str
    sapma: str
    cap: str
    vurgu: Optional[str]


def delik_satirlari(paket: DenetimPaketi) -> list[DelikSatiri]:
    """Tablo satırları. `no` kadrajdaki rozetle AYNI sayıdır: ikisi de
    `paket.bulgular` sırasından 1'den başlar (`arayuz/denetim_sureci.py`)."""
    satirlar = []
    for no, b in enumerate(paket.bulgular, start=1):
        metin, ton = _BULGU_ETIKETI.get(b.bulgu, (b.bulgu, "dikkat"))
        vurgu = None
        if b.bulgu == kalite.BULGU_KAYMIS:
            vurgu = "sapma"
        elif b.bulgu == kalite.BULGU_CAP_HATALI:
            vurgu = "cap"
        satirlar.append(
            DelikSatiri(
                no, b.ad, b.tip, metin, ton, sayi(b.sapma_mm, 2), sayi(b.cap_mm, 1), vurgu
            )
        )
    return satirlar


def kusur_satirlari(paket: DenetimPaketi) -> list[tuple[int, str]]:
    """Kusurlu deliklerin (numara, tek cümle) çiftleri; numara tablodakiyle aynı."""
    sonuc = []
    for no, b in enumerate(paket.bulgular, start=1):
        cumle = kusur_cumlesi(b)
        if cumle is not None:
            sonuc.append((no, cumle))
    return sonuc


@dataclass(frozen=True)
class MakineDurumu:
    """Üst banttaki durum alanı: büyük kelime, altında kısa açıklama, ton."""

    kelime: str
    alt: str
    ton: str


def makine_durumu(
    asama: str, paket: Optional[DenetimPaketi] = None
) -> MakineDurumu:
    """Pencerenin aşaması -> bantta gösterilecek durum.

    Aşamalar: "baglaniyor", "hazir", "denetleniyor", "sonuc" (paket gerekir),
    "hata"; Parça tanıt sekmesi için "ogretme" ve "ogretme_olcuyor".
    Kelimeler büyük harf; ekranın geri kalanı değil — durum alanı operatörün
    uzaktan okuduğu tek yer.
    """
    if asama == "baglaniyor":
        return MakineDurumu("BAĞLANIYOR", "Kamera ve kol hazırlanıyor", "bosta")
    if asama == "hazir":
        return MakineDurumu("HAZIR", "Parça bekleniyor", "bosta")
    if asama == "denetleniyor":
        return MakineDurumu("DENETLENİYOR", "Kamera parçaya bakıyor", "calisiyor")
    if asama == "hata":
        return MakineDurumu("HATA", "Denetim tamamlanamadı", "kotu")
    if asama == "ogretme":
        return MakineDurumu("PARÇA TANITMA", "Kol sabit, beyan bekleniyor", "bosta")
    if asama == "ogretme_olcuyor":
        return MakineDurumu("ÖLÇÜYOR", "Kol hareket ediyor", "calisiyor")
    if asama == "sonuc" and paket is not None:
        # Süre burada YOK: kalite panelinin başlığında duruyor; aynı bilgiyi
        # iki yerde yazmak ekranı kalabalıklaştırıyordu.
        if paket.hukum == kalite.HUKUM_GECTI:
            return MakineDurumu("GEÇTİ", "Parça uygun", "iyi")
        if paket.hukum == kalite.HUKUM_KALDI:
            return MakineDurumu("KALDI", "Parça kusurlu", "kotu")
        return MakineDurumu("TEKRAR BAK", "Görüntü yetersiz", "dikkat")
    raise ValueError(f"bilinmeyen asama: {asama!r}")


_KUSUR_ADI = {
    kalite.BULGU_ACILMAMIS: "açılmamış delik",
    kalite.BULGU_KAYMIS: "kaymış delik",
    kalite.BULGU_CAP_HATALI: "yanlış çaplı delik",
    kalite.BULGU_ICI_YANLIS: "içi yanlış (pim/vida)",
}


@dataclass
class Sayac:
    """Oturum sayaçları: kaç parça bakıldı, kaçı kaldı, en çok hangi kusur."""

    toplam: int = 0
    gecti: int = 0
    kaldi: int = 0
    tekrar: int = 0
    kusur_turleri: Counter = field(default_factory=Counter)

    def ekle(self, paket: DenetimPaketi) -> None:
        self.toplam += 1
        if paket.hukum == kalite.HUKUM_GECTI:
            self.gecti += 1
        elif paket.hukum == kalite.HUKUM_KALDI:
            self.kaldi += 1
            for bulgu in paket.bulgular:
                if bulgu.bulgu in _KUSURLAR:
                    self.kusur_turleri[bulgu.bulgu] += 1
        else:
            self.tekrar += 1

    def sifirla(self) -> None:
        self.toplam = self.gecti = self.kaldi = self.tekrar = 0
        self.kusur_turleri.clear()

    def en_cok_kusur(self) -> Optional[str]:
        if not self.kusur_turleri:
            return None
        tur, _ = self.kusur_turleri.most_common(1)[0]
        return _KUSUR_ADI[tur]

    def alanlar(self) -> list[tuple[str, str, str]]:
        """Sayaç şeridinin alanları: (etiket, değer, ton). Ton boşsa nötr."""
        en_cok = self.en_cok_kusur()
        return [
            ("Bakılan", str(self.toplam), ""),
            ("Geçti", str(self.gecti), "iyi" if self.gecti else ""),
            ("Kaldı", str(self.kaldi), "kotu" if self.kaldi else ""),
            ("Tekrar bakılacak", str(self.tekrar), "dikkat" if self.tekrar else ""),
            ("En sık kusur", en_cok if en_cok else "—", ""),
        ]

    def satirlar(self) -> list[str]:
        """Panelde alt alta gösterilecek sayaç satırları."""
        en_cok = self.en_cok_kusur()
        return [
            f"Bakılan parça: {self.toplam}",
            f"Geçti: {self.gecti}",
            f"Kaldı: {self.kaldi}",
            f"Tekrar bakılacak: {self.tekrar}",
            f"En sık kusur: {en_cok if en_cok else '—'}",
        ]


def olculer(paket: Optional[DenetimPaketi]) -> list[tuple[str, str, str]]:
    """Kalite panelindeki büyük ölçü değerleri: (etiket, değer, birim).

    Paket yoksa (henüz denetim yapılmadı) değerler uzun çizgidir. "En büyük
    sapma" yalnız ölçülebilen delikler arasındadır; hiçbirinde sapma yoksa
    uzun çizgi. "Kusurlu delik" kusur sayılan bulguların adedidir.
    """
    if paket is None:
        return [("En büyük sapma", "—", "mm"), ("Kusurlu delik", "—", "adet")]
    sapmalar = [abs(b.sapma_mm) for b in paket.bulgular if b.sapma_mm is not None]
    kusurlu = sum(1 for b in paket.bulgular if b.bulgu in _KUSURLAR)
    return [
        ("En büyük sapma", sayi(max(sapmalar), 2) if sapmalar else "—", "mm"),
        ("Kusurlu delik", str(kusurlu), "adet"),
    ]


@dataclass(frozen=True)
class OlaySatiri:
    """Olay kaydının bir satırı. `tur`: "Hüküm", "Hata" ya da "Bilgi"."""

    tur: str
    ton: str
    metin: str


def olay_satiri(paket: DenetimPaketi) -> OlaySatiri:
    """Bir denetimin olay kaydındaki tek satırı."""
    g = hukum_gorunumu(paket)
    if paket.hukum == kalite.HUKUM_GECTI:
        metin = f"{g.baslik} · {len(paket.bulgular)} delik de uygun"
    elif paket.hukum == kalite.HUKUM_KALDI:
        metin = f"{g.baslik} · " + " ".join(kusur_cumleleri(paket))
    else:
        metin = f"{g.baslik} · {g.aciklama}"
    return OlaySatiri("Hüküm", TON[g.renk], metin)


def tarif_olayi(ad: str, delik_adedi: int) -> OlaySatiri:
    return OlaySatiri("Bilgi", "bosta", f"Denetim tarifi: {ad} ({delik_adedi} delik).")


def kaydedildi_olayi(ad: str) -> OlaySatiri:
    return OlaySatiri("Bilgi", "iyi", f"Yeni parça kaydedildi: {ad}.")


def tarif_listesi(dizin: Path) -> list[tuple[str, str]]:
    """Seçilebilir parça tarifleri: [(ad, config köküne göre yol)], ada göre sıralı.

    Yalnız `<dizin>/*.yaml`; öğretmenin bıraktığı `.yaml.yedek` dosyaları
    listeye girmez. Yol `ayarlar.yukle`nin beklediği biçimde ("parts/x.yaml").
    """
    return [(y.stem, f"{dizin.name}/{y.name}") for y in sorted(dizin.glob("*.yaml"))]


def hata_olayi(mesaj: str) -> OlaySatiri:
    return OlaySatiri("Hata", "kotu", mesaj)


def baglanti_olayi(kurulus_s: float) -> OlaySatiri:
    return OlaySatiri(
        "Bilgi", "bosta", f"Kamera ve kol hazır, bağlantı {sayi(kurulus_s, 1)} s sürdü."
    )


def olay_sayilari(satirlar: list[OlaySatiri]) -> tuple[int, int, int]:
    """Üst banttaki alarm sayaçları: (kusur/hata, tekrar bakılacak, bilgi).

    Kırmızı = `kotu` tonlu satırlar (KALDI ve hata), sarı = `dikkat` (TEKRAR
    BAK), mavi = geri kalanı (GEÇTİ, bağlantı bilgisi).
    """
    kotu = sum(1 for s in satirlar if s.ton == "kotu")
    dikkat = sum(1 for s in satirlar if s.ton == "dikkat")
    return kotu, dikkat, len(satirlar) - kotu - dikkat
