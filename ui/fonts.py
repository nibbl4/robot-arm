"""Panel yazılarını yükler ve GERÇEKTEN uygulandıklarını doğrular.

NEDEN AYRI BİR DOĞRULAMA. Qt istenen yazıyı bulamazsa hata vermez; en yakın
yazıyla devam eder ve ekran "çalışıyor" görünür. Bu sessizlik ölçüldü
(2026-11-23):

- `QFontDatabase.addApplicationFont("assets/fonts/...")` GÖRELİ yolla -1
  döndü ve hiçbir uyarı basmadı; "IBM Plex Sans" istenen her yazı
  `.AppleSystemUIFont`'a düştü. Mutlak yolla aynı dosya yüklendi.
- IBM Plex Mono'nun 600 ağırlığı yok; 600 istendiğinde Qt sessizce 500'ü
  verdi (`QFontInfo.exactMatch() == False`).

Bu yüzden: (1) yol her zaman depo köküne göre MUTLAK yapılır, (2) yüklenmeyen
dosya, (3) ekranda kullanılan bir (aile, ağırlık) çiftinin gerçek bir yüze
eşleşmemesi — üçü de `YaziYuklenemedi` ile pencereyi açtırmaz. Yanlış yazıyla
açılan bir panel, doğru yazıyla açılmayan bir panelden daha kötüdür: ikincisini
herkes görür.

Kullanılan ağırlıklar ayarda (`operator.hmi.yazi.agirliklar`); stil dosyası
(`ui/formatting.py: hmi_qss`) yalnız onları ister.
"""

from __future__ import annotations

import logging
from pathlib import Path
from typing import Any, Mapping

from PySide6.QtGui import QFont, QFontDatabase, QFontInfo

from common import log, settings

_REPO_ROOT = Path(__file__).resolve().parent.parent
_logger = logging.getLogger(__name__)

# Aynı dosya iki kez eklenmesin (testler pencereyi defalarca kuruyor):
# mutlak yol -> Qt'nin verdiği kimlik.
_loaded: dict[str, int] = {}


class FontNotLoaded(RuntimeError):
    """Panel yazısı yüklenemedi ya da istenen ağırlık bulunamadı."""


def load(hmi_cfg: Mapping[str, Any]) -> None:
    """Ayardaki yazı dosyalarını yükler; kullanılacak her yüzü doğrular.

    `QGuiApplication` kurulmuş olmalı. Tekrar çağrılması zararsızdır.
    """
    font_cfg = settings.get(hmi_cfg, "yazi")
    directory = (_REPO_ROOT / str(settings.get(font_cfg, "dizin"))).resolve()
    for name in settings.get(font_cfg, "dosyalar"):
        path = (directory / str(name)).resolve()
        key = str(path)
        if key in _loaded:
            continue
        if not path.is_file():
            raise FontNotLoaded(f"yazı dosyası bulunamadı: {path}")
        identity = QFontDatabase.addApplicationFont(key)
        if identity < 0:
            raise FontNotLoaded(f"Qt yazı dosyasını reddetti: {path}")
        _loaded[key] = identity

    missing = missing_faces(font_cfg)
    if missing:
        items_list = ", ".join(
            f"{family_name} {weight_value}" for family_name, weight_value in missing
        )
        raise FontNotLoaded(
            f"istenen yazı yüzleri bulunamadı (Qt başka yazıya düşerdi): {items_list}"
        )
    log.event(
        _logger,
        "panel_yazilari_yuklendi",
        file=len(_loaded),
        main_font=str(settings.get(font_cfg, "ana")),
        technical_font=str(settings.get(font_cfg, "teknik")),
    )


def missing_faces(font_cfg: Mapping[str, Any]) -> list[tuple[str, int]]:
    """Ayarda istenen (aile, ağırlık) çiftlerinden gerçek bir yüze OTURMAYANLAR.

    Ölçüt `QFontInfo`: Qt'nin o yazıyı çizerken FİİLEN kullanacağı yüz. Aile
    adı ya da ağırlık istenenden farklıysa yedek yazıya düşülmüş demektir.
    """
    missing: list[tuple[str, int]] = []
    for role, weights in settings.get(font_cfg, "agirliklar").items():
        family_name = str(settings.get(font_cfg, role))
        for weight_value in weights:
            text_ink = QFont(family_name)
            text_ink.setWeight(QFont.Weight(int(weight_value)))
            info = QFontInfo(text_ink)
            if info.family() != family_name or int(info.weight()) != int(weight_value):
                missing.append((family_name, int(weight_value)))
    return missing


def font(hmi_cfg: Mapping[str, Any], role: str, size: str, weight_value: int) -> QFont:
    """Ayardan bir `QFont`: `rol` 'ana' ya da 'teknik', `boyut` `boyut_px` anahtarı."""
    font_cfg = settings.get(hmi_cfg, "yazi")
    result = QFont(str(settings.get(font_cfg, role)))
    result.setPixelSize(int(settings.get(font_cfg, f"boyut_px.{size}")))
    result.setWeight(QFont.Weight(int(weight_value)))
    return result
