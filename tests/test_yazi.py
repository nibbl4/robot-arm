"""Panel yazılarının yüklenmesi ve doğrulanması — `arayuz/yazi.py`.

Qt istenen yazıyı bulamazsa HATA VERMEZ, sessizce başka yazıya düşer. İki
biçimi bu dosyada ölçüm olarak kayıtlı (2026-11-23):

- Göreli yolla `addApplicationFont` -1 döndü ve hiçbir şey söylemedi.
- IBM Plex Mono 600 yok; 600 istenince Qt 500 verdi (`exactMatch() == False`).

`yazi.yukle` ikisini de ÖNLEMELİ: yanlış yazıyla açılan bir panel,
açılmayan bir panelden kötüdür.
"""

from __future__ import annotations

import copy
import importlib.util
import os

import pytest

from common import ayarlar

_QT_VAR = importlib.util.find_spec("PySide6") is not None
qt_gerekli = pytest.mark.skipif(not _QT_VAR, reason="PySide6 kurulu degil")


@pytest.fixture(scope="module")
def qapp():
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PySide6.QtWidgets import QApplication

    return QApplication.instance() or QApplication([])


@pytest.fixture()
def hmi_cfg() -> dict:
    return copy.deepcopy(ayarlar.al(ayarlar.yukle("cell.yaml"), "operator.hmi"))


@qt_gerekli
def test_ayardaki_yazilar_yukleniyor_ve_her_agirlik_gercek_bir_yuz(qapp, hmi_cfg):
    from arayuz import yazi

    yazi.yukle(hmi_cfg)
    assert yazi.eksik_yuzler(ayarlar.al(hmi_cfg, "yazi")) == []


@qt_gerekli
def test_yazi_dosyalari_depoda_ve_lisans_yaninda():
    from pathlib import Path

    hmi = ayarlar.al(ayarlar.yukle("cell.yaml"), "operator.hmi.yazi")
    koku = Path(__file__).resolve().parent.parent / str(hmi["dizin"])
    for ad in hmi["dosyalar"]:
        assert (koku / ad).is_file(), ad
    assert (koku / "LICENSE-IBMPlex.txt").is_file()


@qt_gerekli
def test_olmayan_agirlik_SESSIZCE_kabul_edilmiyor(qapp, hmi_cfg):
    """IBM Plex Mono 600 yok: ayarda istenirse pencere açılmamalı."""
    from arayuz import yazi

    hmi_cfg["yazi"]["agirliklar"]["teknik"] = [400, 500, 600]
    with pytest.raises(yazi.YaziYuklenemedi, match="IBM Plex Mono 600"):
        yazi.yukle(hmi_cfg)


@qt_gerekli
def test_olmayan_dosya_pencereyi_acmiyor(qapp, hmi_cfg):
    from arayuz import yazi

    hmi_cfg["yazi"]["dosyalar"] = [*hmi_cfg["yazi"]["dosyalar"], "YOK.ttf"]
    with pytest.raises(yazi.YaziYuklenemedi, match="YOK.ttf"):
        yazi.yukle(hmi_cfg)


@qt_gerekli
def test_olmayan_aile_yedek_yazi_olarak_ALGILANIYOR(qapp, hmi_cfg):
    """Ailenin adı yanlış yazılırsa Qt sistem yazısına düşer; bu yakalanmalı."""
    from arayuz import yazi

    hmi_cfg["yazi"]["ana"] = "IBM Plex Sansss"
    assert yazi.eksik_yuzler(hmi_cfg["yazi"]), "yanlis aile adi yakalanmadi"


@qt_gerekli
def test_yol_depo_kokune_gore_mutlak_cozuluyor(qapp, hmi_cfg, tmp_path, monkeypatch):
    """Çalışma dizini nereye değişirse değişsin yazılar bulunmalı: göreli yol
    Qt'de sessizce -1 vermişti."""
    from arayuz import yazi

    monkeypatch.chdir(tmp_path)
    yazi.yukle(hmi_cfg)
