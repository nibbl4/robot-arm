"""Operatör kapısı — yetenek katmanının operatöre bakan tek sözleşmesi.

PROJE.md §4'ün katman şemasında en üstte "Operatör arayüzü" duruyor ve §10
Faz 11'i bu yüzden ayrı bir faz yaptı: bugün orada yalnız okunur bir pencere
var. Kolun hareket ederken durdurulabilmesi, yetenek katmanının bekleme
döngülerinin bir yere SORMASINI gerektirir.

**Bu dosyada cv2 yoktur ve olmayacak.** Yetenek katmanı sunum bilmez; burada
tanımlanan yalnızca sözleşmedir. Onu uygulayan cv2 penceresi app/panel.py'de
durur. FastAPI günü gelirse değişecek yer yalnız o dosyadır.

**Neden `dur()` ile "duraklat" arasında fark var:** sürücünün `dur()` metodu
aktif komutu İPTAL eder (driver/base.py) — kaldığı yerden sürdürme diye bir
şey yoktur. Bu yüzden "devam et", hareketi yeniden komutlamak demektir ve
yeniden komutlamadan önce çarpışma koruması YENİDEN koşar: durulan noktadan
hedefe olan doğru, ilk taranan doğru değildir (yetenek/hareket.py).

**Acil stop burada YOKTUR ve olmayacak.** Acil stop donanımsaldır ve
yazılımdan bağımsızdır (PROJE.md §5, §13; driver/base.py `dur()`). Buradaki
durdurma onun yerine geçmez, yanında durur.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from enum import Enum
from typing import Callable, Optional


class Karar(Enum):
    """Bekleme döngüsünün operatörden aldığı cevap."""

    DEVAM = "devam"
    DURAKLA = "durakla"
    DURDUR = "durdur"


# Müdahale gerektiren hatada operatöre sunulan seçenekler (PROJE.md §4:
# "Müdahale gerektiren → operatöre sor"). Metin değil SABİT: ekrana, loga ve
# ayar dosyasına aynı değer çıkar.
CEVAP_YENIDEN_DENE = "yeniden_dene"
CEVAP_ATLA = "atla"
CEVAP_TURU_BITIR = "turu_bitir"
CEVAP_DURDUR = "durdur"

CEVAPLAR = (CEVAP_YENIDEN_DENE, CEVAP_ATLA, CEVAP_TURU_BITIR, CEVAP_DURDUR)


@dataclass(frozen=True)
class Soru:
    """Operatöre sorulan şey: ne oldu, nerede oldu, hangi cevaplar geçerli.

    Soru metni burada ÜRETİLMEZ. `sebep` yetenek/sonuclar.py'deki SEBEP_*
    sabitlerinden biridir ve ekrana aynen çıkar; cümleye çevirmek sunum
    katmanının işidir.
    """

    sebep: str
    model_adi: str = ""
    secenekler: tuple[str, ...] = field(default_factory=lambda: CEVAPLAR)


@dataclass(frozen=True)
class Cevap:
    secim: str


class OperatorKapisi(ABC):
    """Yetenek katmanı ile operatör arasındaki kapı.

    Üç metot, üç ayrı bloklama sözleşmesi — karıştırılırsa ya kol
    durdurulamaz ya çevrim donar:

      yokla()       ASLA bloklamaz. Hareket sürerken saniyede çok kez çağrılır.
      devam_bekle() BLOKLAR. Yalnız kol DURDURULDUKTAN sonra çağrılır.
      sor()         BLOKLAR. Yalnız kol duruyorken çağrılır.
    """

    @abstractmethod
    def yokla(self) -> Karar:
        """Operatör bir şeye bastı mı. Bloklamaz.

        Bekleme döngüsünün içinden çağrıldığı için maliyeti çevrim süresine
        doğrudan yazılır; kısma (throttle) gerekiyorsa UYGULAMANIN işidir,
        yetenek katmanının değil.
        """

    @abstractmethod
    def devam_bekle(self) -> Karar:
        """Kol durmuş hâlde operatörün kararını bekler.

        DEVAM dönerse hareket yeniden komutlanır; DURDUR dönerse hareket
        başarısız sayılır ve kol güvenli yüksekliğe çekilir.
        """

    @abstractmethod
    def sor(self, soru: Soru) -> Cevap:
        """Müdahale gerektiren hatada operatöre sorar (PROJE.md §4)."""


class OtomatikKapi(OperatorKapisi):
    """Operatörsüz koşu: hiç bloklamaz, hiç durdurmaz.

    VARSAYILAN BUDUR ve öyle olması şart. `app/senaryo.py` ölçüm koşar, CI
    başsız koşar, testler pencere açmaz — üçü de operatör tuşu bekleyemez.
    Kapı takılmamış bir hücrede yetenekler bugünkü davranışlarını birebir
    sürdürür; §3'ün ölçüm sayıları bu yüzden kıpırdamaz.

    `varsayilan_cevap` müdahale sınıfı bir hatada ne yapılacağını söyler ve
    ayar dosyasından gelir (senaryo.otomatik_cevap). Kodda karşılığı yoktur:
    sessizce "atla" varsaymak, tarifte "sor" yazan bir hatayı görünmez kılardı.
    """

    def __init__(self, varsayilan_cevap: str = CEVAP_ATLA) -> None:
        if varsayilan_cevap not in CEVAPLAR:
            raise ValueError(f"bilinmeyen otomatik cevap: {varsayilan_cevap!r}")
        self._varsayilan_cevap = varsayilan_cevap

    def yokla(self) -> Karar:
        return Karar.DEVAM

    def devam_bekle(self) -> Karar:
        # Buraya hiç gelinmemeli: yokla() DEVAM'dan başka bir şey dönmediği
        # için duraklatma da olmaz. Gelinirse hareket sürsün — operatörsüz bir
        # koşuda beklemek, çevrimi sonsuza kadar dondurmak olurdu.
        return Karar.DEVAM

    def sor(self, soru: Soru) -> Cevap:
        return Cevap(self._varsayilan_cevap)


def ayardan(senaryo_cfg: Optional[dict]) -> OtomatikKapi:
    """Tariften otomatik kapıyı kurar. Tarif yoksa sabit varsayılan.

    `senaryo.otomatik_cevap` bulunamazsa `atla` kullanılır: bugünkü davranış
    budur ve kapı eklenirken davranışın sessizce değişmemesi şarttır.
    """
    from common import ayarlar

    if not senaryo_cfg:
        return OtomatikKapi()
    return OtomatikKapi(str(ayarlar.varsa(senaryo_cfg, "senaryo.otomatik_cevap", CEVAP_ATLA)))


class BayrakKapisi(OperatorKapisi):
    """Tek bir boole'a bakan kapı — durdurmanın süreç sınırını geçen hâli.

    ÖĞRETME ÖLÇÜMÜ İÇİN YAZILDI (Faz 18 PR 5). Öğretme ayrı bir süreçte
    koşuyor (arayuz/olcum_sureci.py) ve orada tuş okuyacak bir pencere yok;
    operatörün "Durdur"u ana süreçte bir olayı kurar, çocuk süreç bu kapıdan
    onu görür. Kolu durduran kod yeniden yazılmıyor: yetenek/bekleme.py
    zaten her hareket yoklama döngüsünün İÇİNDE `yokla()` çağırıyor.

    ÇAĞRILABİLİR ALIR, `multiprocessing.Event` DEĞİL. Bu dosyanın kuralı
    "burada yalnız sözleşme durur" (modül açıklaması); `multiprocessing`
    import etmek yetenek katmanına bir taşıma teknolojisi sokardı. Çağrılabilir
    olunca aynı kapı `threading.Event().is_set`, `multiprocessing.Event().is_set`,
    bir ağ yoklaması ya da testte `lambda: True` ile çalışır.

    MALİYET: `yokla()` hareket döngüsünde saniyede çok kez çağrılıyor
    (OperatorKapisi sözleşmesi). `Event.is_set` bir bayrak okumasıdır;
    kısma gerekmiyor.
    """

    def __init__(self, durduruldu_mu: Callable[[], bool]) -> None:
        self._durduruldu_mu = durduruldu_mu

    def yokla(self) -> Karar:
        return Karar.DURDUR if self._durduruldu_mu() else Karar.DEVAM

    def devam_bekle(self) -> Karar:
        """DURDUR döner — bu kapıda DURAKLATMA YOKTUR.

        `yokla()` hiç `DURAKLA` üretmediği için buraya normalde gelinmez
        (yetenek/hareket.py kısa devre yapıyor). Gelinirse durulur: DEVAM
        dönseydi kol durdurulduktan sonra yeniden komutlanırdı, yani
        operatörün bastığı düğme kolu yeniden başlatırdı. Beklemek de
        seçenek değil — çocuk süreçte operatörden cevap alacak kanal yok,
        bloklamak ölçümü sonsuza kadar dondururdu.
        """
        return Karar.DURDUR

    def sor(self, soru: Soru) -> Cevap:
        """Müdahale gerektiren hatada da durdurur.

        Öğretme ölçümünde bu yola girilmiyor (soru soran yetenek
        yetenek/dolasma.py). Yine de doğru cevap `durdur`: operatörsüz bir
        kanalda "yeniden dene" demek, kimsenin bakmadığı bir döngü kurmaktır.
        """
        return Cevap(CEVAP_DURDUR)
