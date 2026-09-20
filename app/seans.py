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

from common import log as loglama

_kayitci = logging.getLogger("app.seans")


class SeansDurumu(Enum):
    KAPALI = "kapali"
    KALIBRASYON = "kalibrasyon"
    HAZIR = "hazir"
    CALISIYOR = "calisiyor"
    DURDURULDU = "durduruldu"
    HATA = "hata"
    ACIL_STOP = "acil_stop"


# Geçiş tablosu: hangi durumdan hangilerine geçilebilir.
#
# HATA'DAN ÇIKIŞ YALNIZ KAPALI'YA: §4 ölümcül hata için "dur ve kilitlen"
# diyor. HATA'dan HAZIR'a bir tuşla dönülebilseydi "kilitlen" sözü tutulmamış
# olurdu; operatör sebebi giderip seansı yeniden başlatır.
#
# ACIL_STOP hiçbir geçişin HEDEFİ değildir (dosya başlığı). Kaynağı olması
# ise gerekli: gerçek hücrede zincir çözüldüğünde oradan çıkılacak.
_GECISLER: dict[SeansDurumu, frozenset] = {
    SeansDurumu.KAPALI: frozenset({SeansDurumu.KALIBRASYON}),
    SeansDurumu.KALIBRASYON: frozenset({SeansDurumu.HAZIR, SeansDurumu.HATA, SeansDurumu.KAPALI}),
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
    SeansDurumu.HAZIR: frozenset(
        {SeansDurumu.CALISIYOR, SeansDurumu.KALIBRASYON, SeansDurumu.HATA, SeansDurumu.KAPALI}
    ),
    SeansDurumu.CALISIYOR: frozenset(
        {SeansDurumu.DURDURULDU, SeansDurumu.HAZIR, SeansDurumu.HATA, SeansDurumu.KAPALI}
    ),
    SeansDurumu.DURDURULDU: frozenset(
        {SeansDurumu.CALISIYOR, SeansDurumu.HAZIR, SeansDurumu.HATA, SeansDurumu.KAPALI}
    ),
    SeansDurumu.HATA: frozenset({SeansDurumu.KAPALI}),
    SeansDurumu.ACIL_STOP: frozenset({SeansDurumu.KAPALI}),
}


class GecersizGecis(Exception):
    """Durum makinesinin izin vermediği geçiş denendi."""


class Seans:
    """Bir operatör seansının durumu. Her geçiş loglanır (PROJE.md §4).

    Sebebi taşımak zorunlu: "HATA'ya geçildi" tek başına operatöre hiçbir şey
    söylemez. Sebep ekranda durumun yanında görünür.
    """

    def __init__(self) -> None:
        self._durum = SeansDurumu.KAPALI
        self._sebep = ""

    @property
    def durum(self) -> SeansDurumu:
        return self._durum

    @property
    def sebep(self) -> str:
        return self._sebep

    def gec(self, hedef: SeansDurumu, sebep: str = "") -> None:
        """Duruma geçer. İzinsiz geçişte GecersizGecis yükseltir.

        İstisna yutulmaz: izinsiz bir geçiş bir programlama hatasıdır, bir
        çalışma zamanı olayı değil. Sessizce yok sayılsaydı panel gerçekte
        olmayan bir durumu gösterirdi ve operatörün gördüğü ile kolun yaptığı
        ayrışırdı — bu ekranın var oluş sebebine aykırı.
        """
        if hedef is self._durum:
            self._sebep = sebep or self._sebep
            return
        if hedef not in _GECISLER[self._durum]:
            raise GecersizGecis(f"{self._durum.value} -> {hedef.value} gecisi yok")

        onceki = self._durum
        self._durum, self._sebep = hedef, sebep
        loglama.olay(
            _kayitci, "seans_gecisi",
            onceki=onceki.value, yeni=hedef.value, sebep=sebep or "-",
        )

    def gecebilir_mi(self, hedef: SeansDurumu) -> bool:
        return hedef is self._durum or hedef in _GECISLER[self._durum]

    def calisir_mi(self) -> bool:
        """Kola komut verilebilir mi."""
        return self._durum in (SeansDurumu.HAZIR, SeansDurumu.CALISIYOR)

    def satir(self) -> str:
        """Panelde gösterilecek tek satırlık hâl."""
        return self._durum.value if not self._sebep else f"{self._durum.value} ({self._sebep})"


def surucu_satiri(surucu_durumu: Optional[object]) -> str:
    """Sürücünün kendi durumu — seansınkinin YANINDA gösterilir, yerine değil.

    İkisi ayrı satır olmalı: seans DURDURULDU iken sürücü HAZIR'dır (kol
    komut kabul eder ama operatör istemiyor) ve bu ayrım, "kol neden
    kıpırdamıyor" sorusunun cevabıdır.
    """
    return getattr(surucu_durumu, "value", "-") if surucu_durumu is not None else "-"
