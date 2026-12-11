"""Loading and verification of the panel fonts: `ui/fonts.py`.

If Qt cannot find the requested font it raises no error but silently falls back to
another. Two forms of this are on record in this file as measurements
(2026-11-23):

- `addApplicationFont` with a relative path returned -1 and said nothing.
- IBM Plex Mono has no 600; asked for 600, Qt gave 500 (`exactMatch() == False`).

`fonts.load` must prevent both: a panel opened with the wrong font is worse than a
panel that does not open.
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
    """IBM Plex Mono has no 600: if settings ask for it the window must not open."""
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
    """If the family name is misspelled Qt falls back to the system font; that must be caught."""
    from ui import fonts

    hmi_cfg["font"]["sans"] = "IBM Plex Sansss"
    assert fonts.missing_faces(hmi_cfg["font"]), "the wrong family name was not caught"


@requires_qt
def test_path_resolved_absolute_from_repo_root(qapp, hmi_cfg, tmp_path, monkeypatch):
    """The fonts must be found wherever the working directory changes to: a relative
    path had silently returned -1 in Qt.
    """
    from ui import fonts

    monkeypatch.chdir(tmp_path)
    fonts.load(hmi_cfg)
