"""Ayar dosyası yükleme. Kodda sabit sayı yok; hepsi buradan gelir."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import yaml

REPO_ROOT = Path(__file__).resolve().parent.parent
CONFIG_ROOT = REPO_ROOT / "config"


class SettingsError(Exception):
    """Ayar dosyası eksik, bozuk ya da beklenen anahtarı içermiyor."""


def load(file_name: str) -> dict[str, Any]:
    """config/ altındaki bir YAML dosyasını okur.

    dosya_adi mutlak bir yol da olabilir; değilse config/ köküne göre çözülür.
    """
    path = Path(file_name)
    if not path.is_absolute():
        path = CONFIG_ROOT / path
    if not path.is_file():
        raise SettingsError(f"settings file not found: {path}")

    with path.open("r", encoding="utf-8") as file:
        content = yaml.safe_load(file)

    if not isinstance(content, dict):
        raise SettingsError(f"settings file is not a mapping: {path}")
    return content


def get(source: dict[str, Any], path: str) -> Any:
    """İç içe anahtarı 'a.b.c' biçiminde okur; yoksa anlamlı hata verir.

    Varsayılan değer kabul etmez — bilinçli bir karardır. Bir ayarın
    varsayılanı varsa YAML dosyasında yazılı olmalıdır, koda gömülü değil.
    """
    node: Any = source
    walked: list[str] = []
    for key in path.split("."):
        walked.append(key)
        if not isinstance(node, dict) or key not in node:
            raise SettingsError(f"setting key missing: {'.'.join(walked)}")
        node = node[key]
    return node


def if_present(source: dict[str, Any], path: str, default: Any = None) -> Any:
    """İsteğe bağlı anahtarı okur; yoksa verilen varsayılanı döndürür.

    Yalnızca gerçekten isteğe bağlı ayarlar için kullanılır (ör. eklem başına
    limit daraltması). Zorunlu ayarlarda al() kullanılır.
    """
    try:
        return get(source, path)
    except SettingsError:
        return default
