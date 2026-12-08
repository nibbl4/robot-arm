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
hedefe olan doğru, ilk taranan doğru değildir (skills/motion.py).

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

from common import log

_logger = logging.getLogger(__name__)


class Decision(Enum):
    """Bekleme döngüsünün operatörden aldığı cevap."""

    CONTINUE = "devam"
    PAUSE = "durakla"
    STOP = "durdur"


# Müdahale gerektiren hatada operatöre sunulan seçenekler (PROJE.md §4:
# "Müdahale gerektiren → operatöre sor"). Metin değil SABİT: ekrana, loga ve
# ayar dosyasına aynı değer çıkar.
ANSWER_RETRY = "yeniden_dene"
ANSWER_SKIP = "atla"
ANSWER_END_ROUND = "turu_bitir"
ANSWER_STOP = "durdur"

ANSWERS = (ANSWER_RETRY, ANSWER_SKIP, ANSWER_END_ROUND, ANSWER_STOP)


@dataclass(frozen=True)
class Question:
    """Operatöre sorulan şey: ne oldu, nerede oldu, hangi cevaplar geçerli.

    Soru metni burada ÜRETİLMEZ. `sebep` skills/results.py'deki SEBEP_*
    sabitlerinden biridir ve ekrana aynen çıkar; cümleye çevirmek sunum
    katmanının işidir.
    """

    reason: str
    model_name: str = ""
    options: tuple[str, ...] = field(default_factory=lambda: ANSWERS)


@dataclass(frozen=True)
class Answer:
    choice: str


class OperatorGate(ABC):
    """Yetenek katmanı ile operatör arasındaki kapı.

    Üç metot, üç ayrı bloklama sözleşmesi — karıştırılırsa ya kol
    durdurulamaz ya çevrim donar:

      yokla()       ASLA bloklamaz. Hareket sürerken saniyede çok kez çağrılır.
      devam_bekle() BLOKLAR. Yalnız kol DURDURULDUKTAN sonra çağrılır.
      sor()         BLOKLAR. Yalnız kol duruyorken çağrılır.
    """

    @abstractmethod
    def poll(self) -> Decision:
        """Operatör bir şeye bastı mı. Bloklamaz.

        Bekleme döngüsünün içinden çağrıldığı için maliyeti çevrim süresine
        doğrudan yazılır; kısma (throttle) gerekiyorsa UYGULAMANIN işidir,
        yetenek katmanının değil.
        """

    @abstractmethod
    def wait_to_resume(self) -> Decision:
        """Kol durmuş hâlde operatörün kararını bekler.

        DEVAM dönerse hareket yeniden komutlanır; DURDUR dönerse hareket
        başarısız sayılır ve kol güvenli yüksekliğe çekilir.
        """

    @abstractmethod
    def ask(self, question: Question) -> Answer:
        """Müdahale gerektiren hatada operatöre sorar (PROJE.md §4)."""


class AutoGate(OperatorGate):
    """Operatörsüz koşu: hiç bloklamaz, hiç durdurmaz.

    VARSAYILAN BUDUR ve öyle olması şart. `app/scenario.py` ölçüm koşar, CI
    başsız koşar, testler pencere açmaz — üçü de operatör tuşu bekleyemez.
    Kapı takılmamış bir hücrede yetenekler bugünkü davranışlarını birebir
    sürdürür; §3'ün ölçüm sayıları bu yüzden kıpırdamaz.

    `varsayilan_cevap` müdahale sınıfı bir hatada ne yapılacağını söyler ve
    ayar dosyasından gelir (senaryo.otomatik_cevap). Kodda karşılığı yoktur:
    sessizce "atla" varsaymak, tarifte "sor" yazan bir hatayı görünmez kılardı.
    """

    def __init__(self, default_answer: str = ANSWER_SKIP) -> None:
        if default_answer not in ANSWERS:
            raise ValueError(f"bilinmeyen otomatik cevap: {default_answer!r}")
        self._default_answer = default_answer

    def poll(self) -> Decision:
        return Decision.CONTINUE

    def wait_to_resume(self) -> Decision:
        # Buraya hiç gelinmemeli: yokla() DEVAM'dan başka bir şey dönmediği
        # için duraklatma da olmaz. Gelinirse hareket sürsün — operatörsüz bir
        # koşuda beklemek, çevrimi sonsuza kadar dondurmak olurdu.
        return Decision.CONTINUE

    def ask(self, question: Question) -> Answer:
        return Answer(self._default_answer)


def from_settings(scenario_cfg: Optional[dict]) -> AutoGate:
    """Tariften otomatik kapıyı kurar. Tarif yoksa sabit varsayılan.

    `senaryo.otomatik_cevap` bulunamazsa `atla` kullanılır: bugünkü davranış
    budur ve kapı eklenirken davranışın sessizce değişmemesi şarttır.
    """
    from common import settings

    if not scenario_cfg:
        return AutoGate()
    return AutoGate(str(settings.if_present(scenario_cfg, "senaryo.otomatik_cevap", ANSWER_SKIP)))


class FlagGate(OperatorGate):
    """Tek bir boole'a bakan kapı — durdurmanın süreç sınırını geçen hâli.

    ÖĞRETME ÖLÇÜMÜ İÇİN YAZILDI (Faz 18 PR 5). Öğretme ayrı bir süreçte
    koşuyor (ui/measurement_process.py) ve orada tuş okuyacak bir pencere yok;
    operatörün "Durdur"u ana süreçte bir olayı kurar, çocuk süreç bu kapıdan
    onu görür. Kolu durduran kod yeniden yazılmıyor: skills/waiting.py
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

    def __init__(self, is_stopped: Callable[[], bool]) -> None:
        self._is_stopped = is_stopped

    def poll(self) -> Decision:
        return Decision.STOP if self._is_stopped() else Decision.CONTINUE

    def wait_to_resume(self) -> Decision:
        """DURDUR döner — bu kapıda DURAKLATMA YOKTUR.

        `yokla()` hiç `DURAKLA` üretmediği için buraya normalde gelinmez
        (skills/motion.py kısa devre yapıyor). Gelinirse durulur: DEVAM
        dönseydi kol durdurulduktan sonra yeniden komutlanırdı, yani
        operatörün bastığı düğme kolu yeniden başlatırdı. Beklemek de
        seçenek değil — çocuk süreçte operatörden cevap alacak kanal yok,
        bloklamak ölçümü sonsuza kadar dondururdu.
        """
        return Decision.STOP

    def ask(self, question: Question) -> Answer:
        """Müdahale gerektiren hatada da durdurur.

        Öğretme ölçümünde bu yola girilmiyor (soru soran yetenek
        skills/tour.py). Yine de doğru cevap `durdur`: operatörsüz bir
        kanalda "yeniden dene" demek, kimsenin bakmadığı bir döngü kurmaktır.

        **BU SINIRI `KanalKapisi` KALDIRIYOR** — aşağıda. `BayrakKapisi`
        tek yönlüdür (yalnız okur); iki yönlü kanalı olan bir kapı
        operatöre gerçekten sorabilir.
        """
        return Answer(ANSWER_STOP)


@runtime_checkable
class OperatorChannel(Protocol):
    """Kapının süreç sınırını geçme yolu — TAŞIMA TEKNOLOJİSİ BİLİNMEZ.

    `BayrakKapisi`nin `durduruldu_mu` için koyduğu kuralın aynısı
    (bkz. oradaki açıklama): bu dosya `multiprocessing` import etmez, çünkü
    yetenek katmanına bir taşıma teknolojisi sokardı. Kanal ÖRDEK TİPLİDİR;
    `multiprocessing.Queue` sarmalayıcısı uygulama katmanında durur, testte
    yerine düz bir liste geçer.
    """

    def send_waiting(self, token: int, options: tuple[str, ...]) -> None:
        """Operatöre "kol durdu, karar bekliyorum" der."""

    def send_question(
        self, token: int, reason: str, model_name: str, options: tuple[str, ...]
    ) -> None:
        """Müdahale sorusunu operatöre iletir."""

    def receive_answer(self, timeout_s: float) -> Optional[tuple[int, str]]:
        """`(jeton, secim)` ya da süre dolduysa None. BLOKLAR, ama kısa."""

    def waiting_done(self, token: int, decision: str) -> None:
        """Beklemenin kapandığını bildirir — cevapla da, durdurmayla da.

        Operatör pencereyi kapatarak durdurduğunda cevap HİÇ gelmez; bu
        çağrı olmasaydı ekranda cevaplanmış bir soru asılı kalırdı.
        """


class ChannelGate(OperatorGate):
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
        channel: OperatorChannel,
        is_stopped: Callable[[], bool],
        poll_interval_s: float,
        is_paused: Optional[Callable[[], bool]] = None,
    ) -> None:
        """`yoklama_araligi_s` ZORUNLU: varsayılanı olsaydı kodda sabit sayı olurdu.

        Ayar `operator.yoklama_araligi_s`den geliyor ve anlamı orada yazılı.
        """
        self._channel = channel
        self._is_stopped = is_stopped
        self._is_paused = is_paused
        self._poll_interval_s = poll_interval_s
        self._last_token = 0

    def _new_token(self) -> int:
        self._last_token += 1
        return self._last_token

    def poll(self) -> Decision:
        if self._is_stopped():
            return Decision.STOP
        if self._is_paused is not None and self._is_paused():
            return Decision.PAUSE
        return Decision.CONTINUE

    def wait_to_resume(self) -> Decision:
        options = (Decision.CONTINUE.value, Decision.STOP.value)
        choice = self._wait_for_answer(
            lambda token: self._channel.send_waiting(token, options), options
        )
        return Decision(choice)

    def ask(self, question: Question) -> Answer:
        options = tuple(question.options)
        choice = self._wait_for_answer(
            lambda token: self._channel.send_question(
                token, question.reason, question.model_name, options
            ),
            options,
            stop_answer=ANSWER_STOP,
        )
        return Answer(choice)

    def _wait_for_answer(
        self,
        send: Callable[[int], None],
        options: tuple[str, ...],
        stop_answer: str = Decision.STOP.value,
    ) -> str:
        """Operatörün cevabını bekler; durdurma bayrağı onu her an kesebilir.

        Daha SORMADAN durdurulmuşsa hiç sorulmaz: operatör kararını zaten
        vermiş ve ekranda bir an için beliren soru kafa karıştırırdı.
        """
        if self._is_stopped():
            return stop_answer

        token = self._new_token()
        send(token)
        while True:
            if self._is_stopped():
                self._channel.waiting_done(token, stop_answer)
                return stop_answer

            answer = self._channel.receive_answer(self._poll_interval_s)
            if answer is None:
                continue  # süre dolması BURADA başarısızlık değil, nabız

            incoming_token, choice = answer
            if incoming_token != token:
                # Bayat cevap: önceki bir soruya aitti ve geç ulaştı.
                log.warning(
                    _logger,
                    "bayat_operator_cevabi",
                    expected_token=token,
                    incoming_token=incoming_token,
                    choice=choice,
                )
                continue
            if choice not in options:
                # Tahmin EDİLMEZ. `CviKapisi.sor` da geçerli tuşu bekliyor;
                # burada "herhâlde durdur demek istedi" demek, operatörün
                # vermediği bir kararı ona atfetmek olurdu.
                log.warning(
                    _logger,
                    "gecersiz_operator_cevabi",
                    choice=choice,
                    options=",".join(options),
                )
                continue

            self._channel.waiting_done(token, choice)
            return choice
