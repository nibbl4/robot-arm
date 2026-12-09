"""Loads the panel fonts and verifies that they are really applied.

Why a separate verification: if Qt cannot find the requested font it raises no
error; it continues with the closest one and the screen looks like it "works".
This silence was measured (2026-11-23):

- `QFontDatabase.addApplicationFont("assets/fonts/...")` with a relative path
  returned -1 and printed no warning; every text requesting "IBM Plex Sans" fell
  back to `.AppleSystemUIFont`. The same file loaded with an absolute path.
- IBM Plex Mono has no 600 weight; asked for 600, Qt silently gave 500
  (`QFontInfo.exactMatch() == False`).

Therefore: (1) the path is always made absolute from the repository root, and (2)
a file that does not load, or (3) a (family, weight) pair used on screen that does
not match a real face, stop the window from opening with `FontNotLoaded`. A panel
opening with the wrong font is worse than one not opening with the right one:
everybody sees the second.

The weights used are in settings (`operator.hmi.font.weights`); the style sheet
(`hmi_qss` in ui/formatting.py) requests only those.
"""

from __future__ import annotations

import logging
from pathlib import Path
from typing import Any, Mapping

from PySide6.QtGui import QFont, QFontDatabase, QFontInfo

from common import log, settings

_REPO_ROOT = Path(__file__).resolve().parent.parent
_logger = logging.getLogger(__name__)

# Do not add the same file twice (tests build the window many times):
# absolute path -> id given by Qt.
_loaded: dict[str, int] = {}


class FontNotLoaded(RuntimeError):
    """A panel font could not be loaded or a requested weight was not found."""


def load(hmi_cfg: Mapping[str, Any]) -> None:
    """Loads the font files in settings and verifies every face to be used.

    A `QGuiApplication` must exist. Calling it again is harmless.
    """
    font_cfg = settings.get(hmi_cfg, "font")
    directory = (_REPO_ROOT / str(settings.get(font_cfg, "directory"))).resolve()
    for name in settings.get(font_cfg, "files"):
        path = (directory / str(name)).resolve()
        key = str(path)
        if key in _loaded:
            continue
        if not path.is_file():
            raise FontNotLoaded(f"font file not found: {path}")
        identity = QFontDatabase.addApplicationFont(key)
        if identity < 0:
            raise FontNotLoaded(f"Qt rejected the font file: {path}")
        _loaded[key] = identity

    missing = missing_faces(font_cfg)
    if missing:
        items_list = ", ".join(
            f"{family_name} {weight_value}" for family_name, weight_value in missing
        )
        raise FontNotLoaded(
            f"requested font faces not found (Qt would fall back to another font): {items_list}"
        )
    log.event(
        _logger,
        "panel_fonts_loaded",
        file=len(_loaded),
        main_font=str(settings.get(font_cfg, "sans")),
        technical_font=str(settings.get(font_cfg, "mono")),
    )


def missing_faces(font_cfg: Mapping[str, Any]) -> list[tuple[str, int]]:
    """The (family, weight) pairs requested in settings that do not resolve to a real face.

    Two checks. The family must be the one Qt will actually draw with (`QFontInfo`), which
    catches a misspelled family name that Qt silently replaces with a system font. The
    weight must be one the family really contains, read from the font database.

    The weight is not read from `QFontInfo`: on macOS it reports the face Qt falls back to
    (asked for 600, got 500), but on Linux it reports the requested weight because the
    text is emboldened artificially, so a missing weight would pass unnoticed.
    """
    missing: list[tuple[str, int]] = []
    for role, weights in settings.get(font_cfg, "weights").items():
        family_name = str(settings.get(font_cfg, role))
        has_family = QFontInfo(QFont(family_name)).family() == family_name
        real_weights = {
            int(QFontDatabase.weight(family_name, style))
            for style in QFontDatabase.styles(family_name)
        }
        for weight_value in weights:
            if not has_family or int(weight_value) not in real_weights:
                missing.append((family_name, int(weight_value)))
    return missing


def font(hmi_cfg: Mapping[str, Any], role: str, size: str, weight_value: int) -> QFont:
    """A `QFont` from settings: `role` is the main or technical font, `size` a `size_px` key."""
    font_cfg = settings.get(hmi_cfg, "font")
    result = QFont(str(settings.get(font_cfg, role)))
    result.setPixelSize(int(settings.get(font_cfg, f"size_px.{size}")))
    result.setWeight(QFont.Weight(int(weight_value)))
    return result
