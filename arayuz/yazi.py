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
(`arayuz/bicim.py: hmi_qss`) yalnız onları ister.
"""

from __future__ import annotations

import logging
from pathlib import Path
from typing import Any, Mapping

from PySide6.QtGui import QFont, QFontDatabase, QFontInfo

from common import ayarlar
from common import log as loglama

_DEPO_KOKU = Path(__file__).resolve().parent.parent
_kayitci = logging.getLogger(__name__)

# Aynı dosya iki kez eklenmesin (testler pencereyi defalarca kuruyor):
# mutlak yol -> Qt'nin verdiği kimlik.
_yuklenenler: dict[str, int] = {}


class YaziYuklenemedi(RuntimeError):
    """Panel yazısı yüklenemedi ya da istenen ağırlık bulunamadı."""


def yukle(hmi_cfg: Mapping[str, Any]) -> None:
    """Ayardaki yazı dosyalarını yükler; kullanılacak her yüzü doğrular.

    `QGuiApplication` kurulmuş olmalı. Tekrar çağrılması zararsızdır.
    """
    yazi_cfg = ayarlar.al(hmi_cfg, "yazi")
    dizin = (_DEPO_KOKU / str(ayarlar.al(yazi_cfg, "dizin"))).resolve()
    for ad in ayarlar.al(yazi_cfg, "dosyalar"):
        yol = (dizin / str(ad)).resolve()
        anahtar = str(yol)
        if anahtar in _yuklenenler:
            continue
        if not yol.is_file():
            raise YaziYuklenemedi(f"yazı dosyası bulunamadı: {yol}")
        kimlik = QFontDatabase.addApplicationFont(anahtar)
        if kimlik < 0:
            raise YaziYuklenemedi(f"Qt yazı dosyasını reddetti: {yol}")
        _yuklenenler[anahtar] = kimlik

    eksik = eksik_yuzler(yazi_cfg)
    if eksik:
        liste = ", ".join(f"{aile} {agirlik}" for aile, agirlik in eksik)
        raise YaziYuklenemedi(
            f"istenen yazı yüzleri bulunamadı (Qt başka yazıya düşerdi): {liste}"
        )
    loglama.olay(
        _kayitci,
        "panel_yazilari_yuklendi",
        dosya=len(_yuklenenler),
        ana=str(ayarlar.al(yazi_cfg, "ana")),
        teknik=str(ayarlar.al(yazi_cfg, "teknik")),
    )


def eksik_yuzler(yazi_cfg: Mapping[str, Any]) -> list[tuple[str, int]]:
    """Ayarda istenen (aile, ağırlık) çiftlerinden gerçek bir yüze OTURMAYANLAR.

    Ölçüt `QFontInfo`: Qt'nin o yazıyı çizerken FİİLEN kullanacağı yüz. Aile
    adı ya da ağırlık istenenden farklıysa yedek yazıya düşülmüş demektir.
    """
    eksik: list[tuple[str, int]] = []
    for rol, agirliklar in ayarlar.al(yazi_cfg, "agirliklar").items():
        aile = str(ayarlar.al(yazi_cfg, rol))
        for agirlik in agirliklar:
            yazi = QFont(aile)
            yazi.setWeight(QFont.Weight(int(agirlik)))
            bilgi = QFontInfo(yazi)
            if bilgi.family() != aile or int(bilgi.weight()) != int(agirlik):
                eksik.append((aile, int(agirlik)))
    return eksik


def font(hmi_cfg: Mapping[str, Any], rol: str, boyut: str, agirlik: int) -> QFont:
    """Ayardan bir `QFont`: `rol` 'ana' ya da 'teknik', `boyut` `boyut_px` anahtarı."""
    yazi_cfg = ayarlar.al(hmi_cfg, "yazi")
    sonuc = QFont(str(ayarlar.al(yazi_cfg, rol)))
    sonuc.setPixelSize(int(ayarlar.al(yazi_cfg, f"boyut_px.{boyut}")))
    sonuc.setWeight(QFont.Weight(int(agirlik)))
    return sonuc
