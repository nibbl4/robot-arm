"""Seans durum makinesi — PROJE.md §4'ün altı durumu.

**NEDEN SÜRÜCÜDE DEĞİL DE BURADA.** §4 bir durum makinesi tarif ediyor ve
`driver/base.py`'deki `DurumKodu` uzun süre onun karşılığı sayıldı. Faz 11'de
sayıldığında görüldü ki altı durumun **ikisi kodun hiçbir yerinde
atanmıyor**: `KALIBRASYON` ve `ACIL_STOP`. Sürücü fiilen dört durumlu bir
makine koşuyor (KAPALI, HAZIR, CALISIYOR, HATA) ve doğrusu da bu — kalibrasyon
bir sürücü durumu değil, bir SEANS durumudur; sürücü kalibre edildiğini
bilmez, bilmesi de gerekmez.

İkisi ayrıldı:

    sürücü makinesi   donanım bağımsızlık sınırının ALTINDA, dört durum.
                      Faz 14'te MCU firmware'inin uygulayacağı sözleşme budur
                      ve ona yeni durum dayatmıyoruz.
    seans makinesi    bu dosya. Operatörün gördüğü ve değiştirdiği şey.

Panel ikisini de ayrı satırda gösterir (app/panel.py).

**ACIL_STOP burada tanımlıdır ama YAZILIMDAN ASLA ATANMAZ.** Acil stop
donanımsaldır ve yazılımdan bağımsızdır (§5 elektronik şartnamesi, §13
güvenlik). `driver/base.py`'nin `dur()` açıklaması da bunu söylüyor:
"Acil stop değildir — acil stop donanımsaldır." Operatörün durdurma tuşu
`DURDURULDU`'ya götürür, `ACIL_STOP`'a değil. Durumun tanımda durmasının
sebebi, gerçek hücrede acil stop zincirinin bir geri besleme hattı olacak
olması (Faz 13); o gün buraya DIŞARIDAN gelecek.
"""

from __future__ import annotations

import logging
from enum import Enum
from typing import Optional

from common import log

_logger = logging.getLogger("app.session")


class SessionState(Enum):
    OFF = "off"
    CALIBRATION = "calibration"
    READY = "ready"
    RUNNING = "running"
    STOPPED = "stopped"
    ERROR = "error"
    EMERGENCY_STOP = "emergency_stop"


# Geçiş tablosu: hangi durumdan hangilerine geçilebilir.
#
# HATA'DAN ÇIKIŞ YALNIZ KAPALI'YA: §4 ölümcül hata için "dur ve kilitlen"
# diyor. HATA'dan HAZIR'a bir tuşla dönülebilseydi "kilitlen" sözü tutulmamış
# olurdu; operatör sebebi giderip seansı yeniden başlatır.
#
# ACIL_STOP hiçbir geçişin HEDEFİ değildir (dosya başlığı). Kaynağı olması
# ise gerekli: gerçek hücrede zincir çözüldüğünde oradan çıkılacak.
_TRANSITIONS: dict[SessionState, frozenset] = {
    SessionState.OFF: frozenset({SessionState.CALIBRATION}),
    SessionState.CALIBRATION: frozenset({SessionState.READY, SessionState.ERROR, SessionState.OFF}),
    # HAZIR -> HATA 2026-09-21'de eklendi. Yokluğu ÖZGÜN HATAYI MASKELİYORDU:
    # `app/panel.py` bir `SurucuHatasi` yakalayıp HATA'ya geçmeye çalıştığında,
    # seans o sırada HAZIR ise `gec()` `GecersizGecis` fırlatıyor ve operatör
    # gerçek sebep yerine durum makinesi hatası görüyordu. Somut yol: tur
    # bittiğinde seans HAZIR'a geçer, sonra `_ekrani_sun` -> `_kaydet`
    # "ekran yazilamadi" diye düşer.
    #
    # "Kilitlen" sözü HATA'dan ÇIKIŞIN kısıtlı olmasıyla tutulur (aşağıda
    # yalnız KAPALI), HATA'ya GİRİŞİ kısıtlamakla değil: ölümcül hata her
    # çalışma durumunda olabilir.
    SessionState.READY: frozenset(
        {SessionState.RUNNING, SessionState.CALIBRATION, SessionState.ERROR, SessionState.OFF}
    ),
    SessionState.RUNNING: frozenset(
        {SessionState.STOPPED, SessionState.READY, SessionState.ERROR, SessionState.OFF}
    ),
    SessionState.STOPPED: frozenset(
        {SessionState.RUNNING, SessionState.READY, SessionState.ERROR, SessionState.OFF}
    ),
    SessionState.ERROR: frozenset({SessionState.OFF}),
    SessionState.EMERGENCY_STOP: frozenset({SessionState.OFF}),
}


class InvalidTransition(Exception):
    """Durum makinesinin izin vermediği geçiş denendi."""


class Session:
    """Bir operatör seansının durumu. Her geçiş loglanır (PROJE.md §4).

    Sebebi taşımak zorunlu: "HATA'ya geçildi" tek başına operatöre hiçbir şey
    söylemez. Sebep ekranda durumun yanında görünür.
    """

    def __init__(self) -> None:
        self._state = SessionState.OFF
        self._reason = ""

    @property
    def state(self) -> SessionState:
        return self._state

    @property
    def reason(self) -> str:
        return self._reason

    def transition(self, target: SessionState, reason: str = "") -> None:
        """Duruma geçer. İzinsiz geçişte GecersizGecis yükseltir.

        İstisna yutulmaz: izinsiz bir geçiş bir programlama hatasıdır, bir
        çalışma zamanı olayı değil. Sessizce yok sayılsaydı panel gerçekte
        olmayan bir durumu gösterirdi ve operatörün gördüğü ile kolun yaptığı
        ayrışırdı — bu ekranın var oluş sebebine aykırı.
        """
        if target is self._state:
            self._reason = reason or self._reason
            return
        if target not in _TRANSITIONS[self._state]:
            raise InvalidTransition(f"no transition {self._state.value} -> {target.value}")

        previous = self._state
        self._state, self._reason = target, reason
        log.event(
            _logger, "session_transition",
            previous=previous.value, new=target.value, reason=reason or "-",
        )

    def can_transition(self, target: SessionState) -> bool:
        return target is self._state or target in _TRANSITIONS[self._state]

    def can_run(self) -> bool:
        """Kola komut verilebilir mi."""
        return self._state in (SessionState.READY, SessionState.RUNNING)

    def row(self) -> str:
        """Panelde gösterilecek tek satırlık hâl."""
        return self._state.value if not self._reason else f"{self._state.value} ({self._reason})"


def driver_line(driver_state: Optional[object]) -> str:
    """Sürücünün kendi durumu — seansınkinin YANINDA gösterilir, yerine değil.

    İkisi ayrı satır olmalı: seans DURDURULDU iken sürücü HAZIR'dır (kol
    komut kabul eder ama operatör istemiyor) ve bu ayrım, "kol neden
    kıpırdamıyor" sorusunun cevabıdır.
    """
    return getattr(driver_state, "value", "-") if driver_state is not None else "-"
