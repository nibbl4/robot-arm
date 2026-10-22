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

import logging
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from enum import Enum
from typing import Callable, Optional, Protocol, runtime_checkable

from common import log as loglama

_kayitci = logging.getLogger(__name__)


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

        **BU SINIRI `KanalKapisi` KALDIRIYOR** — aşağıda. `BayrakKapisi`
        tek yönlüdür (yalnız okur); iki yönlü kanalı olan bir kapı
        operatöre gerçekten sorabilir.
        """
        return Cevap(CEVAP_DURDUR)


@runtime_checkable
class OperatorKanali(Protocol):
    """Kapının süreç sınırını geçme yolu — TAŞIMA TEKNOLOJİSİ BİLİNMEZ.

    `BayrakKapisi`nin `durduruldu_mu` için koyduğu kuralın aynısı
    (bkz. oradaki açıklama): bu dosya `multiprocessing` import etmez, çünkü
    yetenek katmanına bir taşıma teknolojisi sokardı. Kanal ÖRDEK TİPLİDİR;
    `multiprocessing.Queue` sarmalayıcısı uygulama katmanında durur, testte
    yerine düz bir liste geçer.
    """

    def bekleme_gonder(self, jeton: int, secenekler: tuple[str, ...]) -> None:
        """Operatöre "kol durdu, karar bekliyorum" der."""

    def soru_gonder(
        self, jeton: int, sebep: str, model_adi: str, secenekler: tuple[str, ...]
    ) -> None:
        """Müdahale sorusunu operatöre iletir."""

    def cevap_al(self, zaman_asimi_s: float) -> Optional[tuple[int, str]]:
        """`(jeton, secim)` ya da süre dolduysa None. BLOKLAR, ama kısa."""

    def bekleme_bitti(self, jeton: int, karar: str) -> None:
        """Beklemenin kapandığını bildirir — cevapla da, durdurmayla da.

        Operatör pencereyi kapatarak durdurduğunda cevap HİÇ gelmez; bu
        çağrı olmasaydı ekranda cevaplanmış bir soru asılı kalırdı.
        """


class KanalKapisi(OperatorKapisi):
    """Süreç sınırını İKİ YÖNLÜ geçen kapı — operatöre gerçekten sorabilen.

    `BayrakKapisi` tek yönlüdür ve docstring'i sınırı adıyla söylüyor:
    *"çocuk süreçte operatörden cevap alacak kanal yok"*. Bu sınıf o kanalı
    kuruyor, böylece çevrim ayrı bir süreçte koşarken bile duraklatma ve
    müdahale sorusu ÇALIŞIYOR.

    Çevrimin ayrı süreçte koşması tercih değil ZORUNLULUK: PyBullet'ın
    yazılım oluşturucusu render boyunca GIL'i bırakmıyor, `QThread` ile
    arayüz 7.2 saniyenin 6.56'sında bloklu kalıyordu (ölçüldü, Faz 17).

    DÖRT KARAR:

    1. **`yokla()` KUYRUĞA DOKUNMAZ.** Hareket döngüsünün içinden saniyede
       çok kez çağrılıyor (tur başına ~1370 kez ölçüldü). İki bayrak
       okuması; kısma (throttle) da YOK ve gerekmiyor — `CviKapisi`deki
       kısmanın sebebi `cv2.waitKey`in ~1 ms sürmesi ve yalnız canlı
       pencereyle çalışmasıydı; burada pencere başka süreçte ve olay
       döngüsü zaten canlı.

    2. **Kesinti KUYRUK DEĞİL BAYRAK.** Beklerken pencere kapanırsa cevap
       hiç gelmez. Çıplak bloklayan bir okuma orada sonsuza kadar asılırdı;
       döngü kısa zaman aşımıyla okuyup HER TURDA durdurma bayrağını
       yokluyor.

    3. **Beklemeye TOPLAM SON TARİH YOK, bilinçli.** `devam_bekle()` yalnız
       kol DURMUŞKEN çağrılıyor (sözleşme yukarıda). Son tarih koymak "N
       saniyede karar ver, yoksa kol kendiliğinden devam etsin / iş iptal
       olsun" demek olurdu; iki yön de güvensiz ve o N kimsenin ölçmediği
       bir sayı olurdu. Operatör kola bakarken geçen süre bir arıza değil.

    4. **JETON ŞART.** Jetonsuz, 1. soru için tıklanan ama geç ulaşan bir
       cevabı 2. soru yerdi. Eşleşmeyen cevap DÜŞÜRÜLÜR ve LOGLANIR, yani
       yarış görünür olur; sessizce yutulmaz.
    """

    def __init__(
        self,
        kanal: OperatorKanali,
        durduruldu_mu: Callable[[], bool],
        yoklama_araligi_s: float,
        duraklatildi_mu: Optional[Callable[[], bool]] = None,
    ) -> None:
        """`yoklama_araligi_s` ZORUNLU: varsayılanı olsaydı kodda sabit sayı olurdu.

        Ayar `operator.yoklama_araligi_s`den geliyor ve anlamı orada yazılı.
        """
        self._kanal = kanal
        self._durduruldu_mu = durduruldu_mu
        self._duraklatildi_mu = duraklatildi_mu
        self._yoklama_araligi_s = yoklama_araligi_s
        self._son_jeton = 0

    def _yeni_jeton(self) -> int:
        self._son_jeton += 1
        return self._son_jeton

    def yokla(self) -> Karar:
        if self._durduruldu_mu():
            return Karar.DURDUR
        if self._duraklatildi_mu is not None and self._duraklatildi_mu():
            return Karar.DURAKLA
        return Karar.DEVAM

    def devam_bekle(self) -> Karar:
        secenekler = (Karar.DEVAM.value, Karar.DURDUR.value)
        secim = self._cevap_bekle(
            lambda jeton: self._kanal.bekleme_gonder(jeton, secenekler), secenekler
        )
        return Karar(secim)

    def sor(self, soru: Soru) -> Cevap:
        secenekler = tuple(soru.secenekler)
        secim = self._cevap_bekle(
            lambda jeton: self._kanal.soru_gonder(
                jeton, soru.sebep, soru.model_adi, secenekler
            ),
            secenekler,
            durdurma_cevabi=CEVAP_DURDUR,
        )
        return Cevap(secim)

    def _cevap_bekle(
        self,
        gonder: Callable[[int], None],
        secenekler: tuple[str, ...],
        durdurma_cevabi: str = Karar.DURDUR.value,
    ) -> str:
        """Operatörün cevabını bekler; durdurma bayrağı onu her an kesebilir.

        Daha SORMADAN durdurulmuşsa hiç sorulmaz: operatör kararını zaten
        vermiş ve ekranda bir an için beliren soru kafa karıştırırdı.
        """
        if self._durduruldu_mu():
            return durdurma_cevabi

        jeton = self._yeni_jeton()
        gonder(jeton)
        while True:
            if self._durduruldu_mu():
                self._kanal.bekleme_bitti(jeton, durdurma_cevabi)
                return durdurma_cevabi

            cevap = self._kanal.cevap_al(self._yoklama_araligi_s)
            if cevap is None:
                continue  # süre dolması BURADA başarısızlık değil, nabız

            gelen_jeton, secim = cevap
            if gelen_jeton != jeton:
                # Bayat cevap: önceki bir soruya aitti ve geç ulaştı.
                loglama.uyari(
                    _kayitci,
                    "bayat_operator_cevabi",
                    beklenen_jeton=jeton,
                    gelen_jeton=gelen_jeton,
                    secim=secim,
                )
                continue
            if secim not in secenekler:
                # Tahmin EDİLMEZ. `CviKapisi.sor` da geçerli tuşu bekliyor;
                # burada "herhâlde durdur demek istedi" demek, operatörün
                # vermediği bir kararı ona atfetmek olurdu.
                loglama.uyari(
                    _kayitci,
                    "gecersiz_operator_cevabi",
                    secim=secim,
                    secenekler=",".join(secenekler),
                )
                continue

            self._kanal.bekleme_bitti(jeton, secim)
            return secim
