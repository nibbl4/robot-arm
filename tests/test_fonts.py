"""Panel yazılarının yüklenmesi ve doğrulanması — `ui/fonts.py`.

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

from common import settings

_HAS_QT = importlib.util.find_spec("PySide6") is not None
requires_qt = pytest.mark.skipif(not _HAS_QT, reason="PySide6 is not installed")


@pytest.fixture(scope="module")
def qapp():
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PySide6.QtWidgets import QApplication

    return QApplication.instance() or QApplication([])


@pytest.fixture()
def hmi_cfg() -> dict:
    return copy.deepcopy(settings.get(settings.load("cell.yaml"), "operator.hmi"))


@requires_qt
def test_configured_fonts_load_and_weights_are_real_faces(qapp, hmi_cfg):
    from ui import fonts

    fonts.load(hmi_cfg)
    assert fonts.missing_faces(settings.get(hmi_cfg, "font")) == []


@requires_qt
def test_font_files_in_repo_with_license():
    from pathlib import Path

    hmi = settings.get(settings.load("cell.yaml"), "operator.hmi.font")
    root_dir = Path(__file__).resolve().parent.parent / str(hmi["directory"])
    for name in hmi["files"]:
        assert (root_dir / name).is_file(), name
    assert (root_dir / "LICENSE-IBMPlex.txt").is_file()


@requires_qt
def test_missing_weight_not_accepted_silently(qapp, hmi_cfg):
    """IBM Plex Mono 600 yok: ayarda istenirse pencere açılmamalı."""
    from ui import fonts

    hmi_cfg["font"]["weights"]["mono"] = [400, 500, 600]
    with pytest.raises(fonts.FontNotLoaded, match="IBM Plex Mono 600"):
        fonts.load(hmi_cfg)


@requires_qt
def test_missing_file_blocks_window(qapp, hmi_cfg):
    from ui import fonts

    hmi_cfg["font"]["files"] = [*hmi_cfg["font"]["files"], "MISSING.ttf"]
    with pytest.raises(fonts.FontNotLoaded, match="MISSING.ttf"):
        fonts.load(hmi_cfg)


@requires_qt
def test_missing_family_detected_as_fallback(qapp, hmi_cfg):
    """Ailenin adı yanlış yazılırsa Qt sistem yazısına düşer; bu yakalanmalı."""
    from ui import fonts

    hmi_cfg["font"]["sans"] = "IBM Plex Sansss"
    assert fonts.missing_faces(hmi_cfg["font"]), "the wrong family name was not caught"


@requires_qt
def test_path_resolved_absolute_from_repo_root(qapp, hmi_cfg, tmp_path, monkeypatch):
    """Çalışma dizini nereye değişirse değişsin yazılar bulunmalı: göreli yol
    Qt'de sessizce -1 vermişti."""
    from ui import fonts

    monkeypatch.chdir(tmp_path)
    fonts.load(hmi_cfg)
