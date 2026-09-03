"""Yapılandırılmış log. print kullanılmaz (PROJE.md §12).

Her satır: zaman damgası, seviye, kaynak, olay tipi ve anahtar=deger alanları.
Bu biçim sonradan makine tarafından ayrıştırılabilir; çevrim numarası, sapma
ölçümü gibi veriler alan olarak yazılır, cümlenin içine gömülmez.
"""

from __future__ import annotations

import logging
from typing import Any

from common import ayarlar


def kur(log_cfg: dict[str, Any]) -> None:
    """Kök logger'ı ayar dosyasındaki seviye ve biçimle yapılandırır."""
    logging.basicConfig(
        level=getattr(logging, str(ayarlar.al(log_cfg, "seviye")).upper()),
        format=ayarlar.al(log_cfg, "bicim"),
        datefmt=ayarlar.al(log_cfg, "zaman_bicimi"),
        force=True,
    )


def olay(kayitci: logging.Logger, olay_tipi: str, /, **veri: Any) -> None:
    """Bir olayı INFO seviyesinde alan=deger biçiminde yazar.

    Örnek çıktı::

        2026-08-07 15:12:03 INFO app.demo poz_basladi ad=masa_ustu tip=poz
    """
    _yaz(kayitci, logging.INFO, olay_tipi, veri)


def uyari(kayitci: logging.Logger, olay_tipi: str, /, **veri: Any) -> None:
    """olay() ile aynı biçim, WARNING seviyesinde."""
    _yaz(kayitci, logging.WARNING, olay_tipi, veri)


def hata(kayitci: logging.Logger, olay_tipi: str, /, **veri: Any) -> None:
    """olay() ile aynı biçim, ERROR seviyesinde."""
    _yaz(kayitci, logging.ERROR, olay_tipi, veri)


def _yaz(kayitci: logging.Logger, seviye: int, olay_tipi: str, veri: dict[str, Any]) -> None:
    alanlar = " ".join(f"{ad}={_bicimle(deger)}" for ad, deger in veri.items())
    kayitci.log(seviye, "%s %s", olay_tipi, alanlar)


def _bicimle(deger: Any) -> str:
    """Sayıları okunur, dizileri tek parça hâlde yazar (alan ayracı bozulmasın)."""
    if isinstance(deger, float):
        return f"{deger:.6g}"
    if isinstance(deger, (list, tuple)):
        return "[" + ",".join(_bicimle(oge) for oge in deger) + "]"
    metin = str(deger)
    return metin.replace(" ", "_") if " " in metin else metin
