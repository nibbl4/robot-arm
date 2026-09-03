"""Ayar dosyası yükleme. Kodda sabit sayı yok; hepsi buradan gelir."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import yaml

DEPO_KOKU = Path(__file__).resolve().parent.parent
CONFIG_KOKU = DEPO_KOKU / "config"


class AyarHatasi(Exception):
    """Ayar dosyası eksik, bozuk ya da beklenen anahtarı içermiyor."""


def yukle(dosya_adi: str) -> dict[str, Any]:
    """config/ altındaki bir YAML dosyasını okur.

    dosya_adi mutlak bir yol da olabilir; değilse config/ köküne göre çözülür.
    """
    yol = Path(dosya_adi)
    if not yol.is_absolute():
        yol = CONFIG_KOKU / yol
    if not yol.is_file():
        raise AyarHatasi(f"ayar dosyasi bulunamadi: {yol}")

    with yol.open("r", encoding="utf-8") as dosya:
        icerik = yaml.safe_load(dosya)

    if not isinstance(icerik, dict):
        raise AyarHatasi(f"ayar dosyasi sozluk degil: {yol}")
    return icerik


def al(kaynak: dict[str, Any], yol: str) -> Any:
    """İç içe anahtarı 'a.b.c' biçiminde okur; yoksa anlamlı hata verir.

    Varsayılan değer kabul etmez — bilinçli bir karardır. Bir ayarın
    varsayılanı varsa YAML dosyasında yazılı olmalıdır, koda gömülü değil.
    """
    dugum: Any = kaynak
    gezilen: list[str] = []
    for anahtar in yol.split("."):
        gezilen.append(anahtar)
        if not isinstance(dugum, dict) or anahtar not in dugum:
            raise AyarHatasi(f"ayar anahtari eksik: {'.'.join(gezilen)}")
        dugum = dugum[anahtar]
    return dugum


def varsa(kaynak: dict[str, Any], yol: str, varsayilan: Any = None) -> Any:
    """İsteğe bağlı anahtarı okur; yoksa verilen varsayılanı döndürür.

    Yalnızca gerçekten isteğe bağlı ayarlar için kullanılır (ör. eklem başına
    limit daraltması). Zorunlu ayarlarda al() kullanılır.
    """
    try:
        return al(kaynak, yol)
    except AyarHatasi:
        return varsayilan
