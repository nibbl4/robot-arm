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
from typing import Optional

from yetenek import kalite
from yetenek.denetim import BulguSatiri, DenetimPaketi

# Palet anahtarları (operator.qt.renkler.<tema>). Yeni renk icat edilmedi:
# kusur = "hata", emin değilim = "uyari"; yalnız "basari" eklendi.
RENK_GECTI = "basari"
RENK_KALDI = "hata"
RENK_TEKRAR = "uyari"
RENK_BEKLIYOR = "yazi_ikincil"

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
        mm = f"{bulgu.sapma_mm:.2f}" if bulgu.sapma_mm is not None else "?"
        return f"{bulgu.ad}: yerinden {mm} mm kaymış."
    if bulgu.bulgu == kalite.BULGU_CAP_HATALI:
        mm = f"{bulgu.cap_mm:.1f}" if bulgu.cap_mm is not None else "?"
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
