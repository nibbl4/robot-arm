"""Plaka çiziminin metre ↔ piksel dönüşümü. **Qt YOKTUR ve olmamalı.**

`arayuz/form.py` ile aynı ayrımın geometrik yarısı: sınanan şey pencerenin
çizimi değil KARARIDIR — hangi ölçek seçildi, bir tıklama hangi deliğe
düşüyor, +y yukarı mı gidiyor. Testleri pencere açmadan koşar.

**NEDEN AYRI MODÜL — üçüncü tüketici geldi.** Bu dönüşüm 2026-09-09'dan beri
`PlakaCizimi.paintEvent` içinde gömülüydü ve tek tüketicisi vardı; oradan
çıkarmak spekülatif genelleme olurdu. Faz 18 PR 5 iki tüketici daha ekledi:
simetri gölgesi aynı ölçekle çiziliyor ve tıklama isabet testi aynı ölçeği
TERSİNE çeviriyor. Üç kopya, ikisinin sessizce ayrışması demekti — ölçek
kayması ekranda "delik orada değil" diye görünürdü ve sebebi çizimde mi
tıklamada mı belli olmazdı.

BİRİM: girdi METRE (çekirdeğin birimi), çıktı PİKSEL (ekranın birimi).
Çeviri tek yerde; `arayuz/form.py`'nin mm/derece kuralının ikizi.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Sequence


@dataclass(frozen=True)
class Yerlesim:
    """Plakanın widget üzerindeki yeri ve ölçeği.

    sol_px / ust_px: plaka dikdörtgeninin sol üst köşesi.
    olcek_px_m: bir metrenin kaç piksel ettiği.
    """

    sol_px: float
    ust_px: float
    genislik_px: float
    yukseklik_px: float
    olcek_px_m: float


def yerlesim_kur(
    widget_genislik_px: float,
    widget_yukseklik_px: float,
    boyut_m: Sequence[float],
    pay_px: float,
) -> Optional[Yerlesim]:
    """Plakayı widget'a EN-BOY ORANINI KORUYARAK sığdırır ve ortalar.

    Boyut sıfır ya da negatifse None döner: beyan henüz girilmemiş ya da
    geçersiz demektir ve çizecek bir şey yoktur. `paintEvent` içinde sessiz
    bir `return`'dü; ayrı durunca sınanabiliyor.

    İki eksenin ölçeğinden KÜÇÜĞÜ seçilir. Ayrı ayrı ölçeklemek plakayı
    widget'a tam oturturdu ama delik örüntüsünü GERERDİ — ve operatörün bu
    çizimden okuduğu tek şey örüntünün biçimi.
    """
    genislik_m = float(boyut_m[0])
    yukseklik_m = float(boyut_m[1])
    if genislik_m <= 0.0 or yukseklik_m <= 0.0:
        return None

    kullanilabilir_g = widget_genislik_px - 2.0 * pay_px
    kullanilabilir_y = widget_yukseklik_px - 2.0 * pay_px
    if kullanilabilir_g <= 0.0 or kullanilabilir_y <= 0.0:
        return None

    olcek = min(kullanilabilir_g / genislik_m, kullanilabilir_y / yukseklik_m)
    genislik_px = genislik_m * olcek
    yukseklik_px = yukseklik_m * olcek
    return Yerlesim(
        sol_px=(widget_genislik_px - genislik_px) / 2.0,
        ust_px=(widget_yukseklik_px - yukseklik_px) / 2.0,
        genislik_px=genislik_px,
        yukseklik_px=yukseklik_px,
        olcek_px_m=olcek,
    )


def noktayi_ekrana(
    yerlesim: Yerlesim, x_m: float, y_m: float
) -> tuple[float, float]:
    """Parça çerçevesindeki bir noktayı piksele çevirir.

    Parça çerçevesinin merkezi plakanın ORTASIDIR. Ekranda +y YUKARI olsun
    diye işaret çevrilir: görüntü koordinatı aşağı büyür, ve çevrilmeseydi
    çizim gerçek örüntünün AYNA görüntüsü olurdu — simetrik olmayan bir
    parçada operatör "delikler ters" derdi ve sebebi ölçümde sanırdı.
    """
    return (
        yerlesim.sol_px + yerlesim.genislik_px / 2.0 + x_m * yerlesim.olcek_px_m,
        yerlesim.ust_px + yerlesim.yukseklik_px / 2.0 - y_m * yerlesim.olcek_px_m,
    )


def noktayi_parcaya(
    yerlesim: Yerlesim, x_px: float, y_px: float
) -> tuple[float, float]:
    """`noktayi_ekrana`'nın tersi — tıklamanın düştüğü parça koordinatı."""
    return (
        (x_px - yerlesim.sol_px - yerlesim.genislik_px / 2.0) / yerlesim.olcek_px_m,
        (yerlesim.ust_px + yerlesim.yukseklik_px / 2.0 - y_px) / yerlesim.olcek_px_m,
    )


def en_yakin_delik(
    yerlesim: Yerlesim,
    delikler: Sequence,
    x_px: float,
    y_px: float,
    isabet_yaricapi_px: float,
) -> Optional[str]:
    """Tıklamaya en yakın deliğin adı — yarıçap dışındaysa None.

    YARIÇAP SINIRI ŞART: sınırsız olsaydı plakanın boş bir köşesine tıklamak
    metrelerce uzaktaki bir deliği seçerdi ve operatör hangi deliğin tipini
    değiştirdiğini göremezdi.

    Eşitlikte LİSTEDEKİ İLK delik kazanır — belirlenimci olması testin
    şartı; iki delik tam üst üsteyse zaten ölçüm bozuktur.
    """
    en_iyi_ad: Optional[str] = None
    en_iyi_uzaklik = math.inf

    for delik in delikler:
        delik_x_px, delik_y_px = noktayi_ekrana(
            yerlesim, delik.merkez_xy_parcada_m[0], delik.merkez_xy_parcada_m[1]
        )
        uzaklik = math.hypot(delik_x_px - x_px, delik_y_px - y_px)
        # Kesin küçüklük: eşitlikte listedeki ilk delik kazanır.
        if uzaklik < en_iyi_uzaklik:
            en_iyi_ad = delik.ad
            en_iyi_uzaklik = uzaklik

    return en_iyi_ad if en_iyi_uzaklik <= isabet_yaricapi_px else None
