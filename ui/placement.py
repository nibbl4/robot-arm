"""Plaka çiziminin metre ↔ piksel dönüşümü. **Qt YOKTUR ve olmamalı.**

`ui/form.py` ile aynı ayrımın geometrik yarısı: sınanan şey pencerenin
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
Çeviri tek yerde; `ui/form.py`'nin mm/derece kuralının ikizi.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Sequence


@dataclass(frozen=True)
class Placement:
    """Plakanın widget üzerindeki yeri ve ölçeği.

    sol_px / ust_px: plaka dikdörtgeninin sol üst köşesi.
    olcek_px_m: bir metrenin kaç piksel ettiği.
    """

    left_px: float
    top_px: float
    width_px: float
    height_px: float
    scale_px_per_m: float


def build_placement(
    widget_width_px: float,
    widget_height_px: float,
    size_m: Sequence[float],
    margin_px: float,
) -> Optional[Placement]:
    """Plakayı widget'a EN-BOY ORANINI KORUYARAK sığdırır ve ortalar.

    Boyut sıfır ya da negatifse None döner: beyan henüz girilmemiş ya da
    geçersiz demektir ve çizecek bir şey yoktur. `paintEvent` içinde sessiz
    bir `return`'dü; ayrı durunca sınanabiliyor.

    İki eksenin ölçeğinden KÜÇÜĞÜ seçilir. Ayrı ayrı ölçeklemek plakayı
    widget'a tam oturturdu ama delik örüntüsünü GERERDİ — ve operatörün bu
    çizimden okuduğu tek şey örüntünün biçimi.
    """
    width_m = float(size_m[0])
    height_m = float(size_m[1])
    if width_m <= 0.0 or height_m <= 0.0:
        return None

    usable_w = widget_width_px - 2.0 * margin_px
    usable_h = widget_height_px - 2.0 * margin_px
    if usable_w <= 0.0 or usable_h <= 0.0:
        return None

    scale = min(usable_w / width_m, usable_h / height_m)
    width_px = width_m * scale
    height_px = height_m * scale
    return Placement(
        left_px=(widget_width_px - width_px) / 2.0,
        top_px=(widget_height_px - height_px) / 2.0,
        width_px=width_px,
        height_px=height_px,
        scale_px_per_m=scale,
    )


def point_to_screen(
    layout_math: Placement, x_m: float, y_m: float
) -> tuple[float, float]:
    """Parça çerçevesindeki bir noktayı piksele çevirir.

    Parça çerçevesinin merkezi plakanın ORTASIDIR. Ekranda +y YUKARI olsun
    diye işaret çevrilir: görüntü koordinatı aşağı büyür, ve çevrilmeseydi
    çizim gerçek örüntünün AYNA görüntüsü olurdu — simetrik olmayan bir
    parçada operatör "delikler ters" derdi ve sebebi ölçümde sanırdı.
    """
    return (
        layout_math.left_px + layout_math.width_px / 2.0 + x_m * layout_math.scale_px_per_m,
        layout_math.top_px + layout_math.height_px / 2.0 - y_m * layout_math.scale_px_per_m,
    )


def point_to_part(
    layout_math: Placement, x_px: float, y_px: float
) -> tuple[float, float]:
    """`noktayi_ekrana`'nın tersi — tıklamanın düştüğü parça koordinatı."""
    return (
        (x_px - layout_math.left_px - layout_math.width_px / 2.0) / layout_math.scale_px_per_m,
        (layout_math.top_px + layout_math.height_px / 2.0 - y_px) / layout_math.scale_px_per_m,
    )


def nearest_hole(
    layout_math: Placement,
    holes: Sequence,
    x_px: float,
    y_px: float,
    hit_radius_px: float,
) -> Optional[str]:
    """Tıklamaya en yakın deliğin adı — yarıçap dışındaysa None.

    YARIÇAP SINIRI ŞART: sınırsız olsaydı plakanın boş bir köşesine tıklamak
    metrelerce uzaktaki bir deliği seçerdi ve operatör hangi deliğin tipini
    değiştirdiğini göremezdi.

    Eşitlikte LİSTEDEKİ İLK delik kazanır — belirlenimci olması testin
    şartı; iki delik tam üst üsteyse zaten ölçüm bozuktur.
    """
    best_name: Optional[str] = None
    best_distance = math.inf

    for hole in holes:
        hole_x_px, hole_y_px = point_to_screen(
            layout_math, hole.center_xy_in_part_m[0], hole.center_xy_in_part_m[1]
        )
        dist_value = math.hypot(hole_x_px - x_px, hole_y_px - y_px)
        # Kesin küçüklük: eşitlikte listedeki ilk delik kazanır.
        if dist_value < best_distance:
            best_name = hole.name
            best_distance = dist_value

    return best_name if best_distance <= hit_radius_px else None
