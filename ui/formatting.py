"""Format of the Qt panel: the stylesheet is produced from settings. This file does
not know Qt.

The same split as in `ui/form.py` (`ui/__init__.py`): the logic that decides can
be imported without PySide6, so its tests run without opening a window. The
"decision" here is not the colours but their selection: which theme applies, which
palette is used, whether the saved window placement is still on screen.

Why it is generated rather than plain text: today the teaching window has a
stylesheet embedded as text (`_STYLE_SHEET` in ui/teaching_window.py) with twelve
hex values in it. The rule of docs/CODING_RULES.md that there are no constant
numbers in code applies to colours too: a colour that cannot be read in the
operator's workshop has to be changeable from the settings file. The second gain
is theming: generating the same stylesheet with two palettes gives light and dark
from one code path.

The `_STYLE_SHEET` of the teaching window is not moved in this round. It is 1306
lines and sits under 79 Qt tests; the honest acceptance criterion of moving it is
a before/after screenshot, which is a separate job (phase 19 Q8). But the source
of the palette became this one: `operator.qt.colors.dark` is the twelve values
taken from that file, not chosen ones. So that the two themes do not diverge, Q8
connects it to this generator.
"""

from __future__ import annotations

from typing import Any, Mapping, Optional, Sequence

from common import settings

THEME_DARK = "dark"
THEME_LIGHT = "light"
THEME_SYSTEM = "system"

# Theme to fall back on when the system preference cannot be asked. Dark, because
# the cell lighting is controlled (PROJECT.md §8: brightness is measured and the
# detector thresholds follow it), and a bright screen facing the operator both
# reflects into the camera and dazzles the eye. The light theme exists for reading
# the panel in a bright workshop or on a projector; it is not the default.
THEME_FALLBACK = THEME_DARK

_THEMES = (THEME_DARK, THEME_LIGHT)


def select_theme(requested: str, system_is_dark: Optional[bool]) -> str:
    """Turns the preference in settings into a valid theme name.

    `system_is_dark` has three values and the third is required: `True` dark, `False`
    light, `None` could not be asked. This really happens in Qt: `colorScheme()`
    returns `Unknown` depending on the platform, and then instead of guessing the
    documented fallback is used (`THEME_FALLBACK`).

    Because the resolver is pure it is tested without Qt: all the window does is pass
    the result of `QGuiApplication.styleHints().colorScheme()` here. Without the
    decision here, "is the system dark" could not be tested without opening a window.

    An unknown theme name is not accepted silently: someone writing `theme: darkk` in
    settings could not see anywhere why the panel opened light.
    """
    if requested in _THEMES:
        return requested
    if requested != THEME_SYSTEM:
        raise ValueError(
            f"unknown theme: {requested!r}; expected {THEME_DARK}, {THEME_LIGHT}, {THEME_SYSTEM}"
        )
    if system_is_dark is None:
        return THEME_FALLBACK
    return THEME_DARK if system_is_dark else THEME_LIGHT


def palette(qt_cfg: Mapping[str, Any], theme: str) -> dict[str, str]:
    """Colour dictionary of the theme. The theme name must have gone through `select_theme`."""
    if theme not in _THEMES:
        raise ValueError(f"unresolved theme: {theme!r}")
    return {
        str(name): str(value)
        for name, value in settings.get(qt_cfg, f"colors.{theme}").items()
    }


def qss(qt_cfg: Mapping[str, Any], theme: str) -> str:
    """Produces the Qt stylesheet from settings.

    The touch target goes into buttons and inputs as `min-height`, not as padding:
    padding grows and shrinks with the font size, whereas the target size is a floor
    set by the operator's finger (`operator.qt.touch_target_px`, 48 px, with the
    reason in settings).

    The distinction between `QPushButton#primary` and `#warning` comes from the
    teaching window and is kept with the reason written there: the button of an
    irreversible action cannot be primary blue, because blue in this interface means
    "the intended path".
    """
    r = palette(qt_cfg, theme)
    target_px = int(settings.get(qt_cfg, "touch_target_px"))
    font_px = int(settings.get(qt_cfg, "font_size_px"))
    title_px = int(settings.get(qt_cfg, "title_size_px"))
    padding = [int(count) for count in settings.get(qt_cfg, "button_padding_px")]
    input_px = int(settings.get(qt_cfg, "input_padding_px"))
    radius_px = int(settings.get(qt_cfg, "corner_radius_px"))

    return "\n".join(
        [
            f"QWidget {{ background: {r['ground']}; color: {r['text']};"
            f" font-size: {font_px}px; }}",
            f"QLabel#title {{ font-size: {title_px}px; font-weight: 600; }}",
            f"QLabel#description {{ color: {r['text_secondary']}; }}",
            f"QLabel#warning {{ color: {r['warning']}; }}",
            f"QLabel#error {{ color: {r['error']}; }}",
            f"QLabel#success {{ color: {r['success']}; }}",
            f"QGroupBox {{ border: 1px solid {r['border']};"
            f" border-radius: {radius_px + 2}px; margin-top: 12px; padding: 12px; }}",
            f"QGroupBox::title {{ subcontrol-origin: margin; left: 10px;"
            f" color: {r['text_secondary']}; }}",
            f"QLineEdit, QComboBox {{ background: {r['surface']};"
            f" border: 1px solid {r['border']}; border-radius: {radius_px}px;"
            f" padding: {input_px}px; min-height: {target_px}px; }}",
            f"QLineEdit:focus, QComboBox:focus {{ border-color: {r['focus']}; }}",
            f"QPushButton {{ background: {r['surface_raised']};"
            f" border: 1px solid {r['border']}; border-radius: {radius_px}px;"
            f" padding: {padding[0]}px {padding[1]}px; min-height: {target_px}px; }}",
            f"QPushButton:hover {{ background: {r['surface_highlight']}; }}",
            f"QPushButton#primary {{ background: {r['primary']};"
            f" border-color: {r['primary']}; color: {r['on_primary']};"
            f" font-weight: 600; }}",
            f"QPushButton#primary:disabled {{ background: {r['border']};"
            f" color: {r['text_faint']}; border-color: {r['border']}; }}",
            f"QPushButton#warning {{ border-color: {r['warning']}; color: {r['warning']}; }}",
            f"QTableWidget {{ background: {r['surface']};"
            f" gridline-color: {r['border']}; }}",
            f"QHeaderView::section {{ background: {r['surface_raised']};"
            f" border: 0; padding: {input_px}px; }}",
            f"QProgressBar {{ border: 1px solid {r['border']};"
            f" border-radius: {radius_px}px; height: 22px; text-align: center; }}",
            f"QProgressBar::chunk {{ background: {r['primary']}; }}",
        ]
    )


# : Machine state / verdict tone -> keys of (background colour, text colour on it).
# : Tone names are produced in `ui/inspection_view.py`; here they are only painted.
TONES = {
    "idle": ("idle", "on_status"),
    "running": ("running", "on_status"),
    "good": ("good", "on_status"),
    "bad": ("bad", "on_status"),
    "caution": ("caution", "on_caution"),
}


def hmi_palette(hmi_cfg: Mapping[str, Any], theme: str) -> dict[str, str]:
    """One theme of the industrial panel palette (`operator.hmi.colors.<theme>`)."""
    if theme not in _THEMES:
        raise ValueError(f"unresolved theme: {theme!r}")
    return {
        str(name): str(value)
        for name, value in settings.get(hmi_cfg, f"colors.{theme}").items()
    }


def hmi_qss(hmi_cfg: Mapping[str, Any], theme: str) -> str:
    """Style sheet of the inspection window, produced from the `operator.hmi` settings.

    Object names (`#bar`, `#panel`, `#key` ...) match the parts the window builds one
    to one; tones are chosen with the dynamic `tone` property (`[tone="bad"]`), so the
    colour decision lives here and not in code.

    Only the font weights in settings: main family 400/500/600, technical family
    400/500. If another weight is requested here, `ui/fonts.py` does not verify it and
    Qt silently falls to the nearest; the test (tests/test_formatting.py) catches
    that.
    """
    r = hmi_palette(hmi_cfg, theme)
    font_cfg = settings.get(hmi_cfg, "font")
    main_font = str(settings.get(font_cfg, "sans"))
    technical_font = str(settings.get(font_cfg, "mono"))

    def heading_px(name: str) -> int:
        return int(settings.get(font_cfg, f"size_px.{name}"))

    corner = int(settings.get(hmi_cfg, "dimensions.corner_px"))
    table_header = int(settings.get(hmi_cfg, "dimensions.panel_header_px")) - 4
    line_px = int(settings.get(hmi_cfg, "dimensions.panel_line_px"))

    rules = [
        f'* {{ font-family: "{main_font}"; font-size: {heading_px("body")}px; color: {r["text"]}; }}',
        f'*[mono="true"] {{ font-family: "{technical_font}"; }}',
        f"QWidget#hmi {{ background: {r['ground']}; }}",
        # --- top bar: light grey in the light theme, dark in the dark one; message area inside ---
        f"QFrame#bar {{ background: {r['bar']}; border-bottom: 1px solid {r['bar_separator']}; }}",
        f"QFrame#bar QLabel {{ color: {r['bar_text']}; }}",
        f"QFrame#bar QLabel#barTitle {{ font-size: {heading_px('body')}px; font-weight: 600; }}",
        f"QFrame#bar QLabel#barSecondary {{ color: {r['bar_secondary']}; font-size: {heading_px('small')}px; }}",
        f"QFrame#bar QLabel#barValue {{ font-weight: 500; }}",
        f"QFrame#barSeparator {{ background: {r['bar_separator']}; }}",
    ]
    for tone, (ground, text_ink) in TONES.items():
        rules += [
            f'QFrame#statusArea[tone="{tone}"] {{ background: {r[ground]}; }}',
            f'QFrame#statusArea[tone="{tone}"] QLabel {{ color: {r[text_ink]}; }}',
        ]
    rules += [
        f"QFrame#statusArea QLabel#statusWord {{ font-size: {heading_px('status')}px; font-weight: 600; }}",
        f"QFrame#statusArea QLabel#statusSub {{ font-size: {heading_px('small')}px; }}",
        # --- message area: in the middle of the bar, not a separate strip ---
        f"QFrame#message {{ background: {r['raised']}; border: 1px solid {r['line']}; border-radius: {corner}px; }}",
        f'QFrame#message[tone="bad"] {{ background: {r["bad_ground"]}; border-color: {r["bad"]}; }}',
        f'QFrame#message[tone="caution"] {{ background: {r["caution_ground"]}; border-color: {r["caution"]}; }}',
        f"QFrame#message QLabel#messageText {{ color: {r['text']}; font-size: {heading_px('title')}px; }}",
        f'QFrame#message[tone="bad"] QLabel#messageText {{ color: {r["bad_text"]}; font-weight: 500; }}',
        f'QFrame#message[tone="caution"] QLabel#messageText {{ color: {r["caution_text"]}; font-weight: 500; }}',
        # --- alarm counters (top bar) ---
        f"QPushButton#alarmCounter {{ background: transparent; border: 0; padding: 0 6px; min-width: 46px;"
        f" font-size: {heading_px('value')}px; font-weight: 500; color: {r['accent_text']}; }}",
        f'QPushButton#alarmCounter[tone="bad"] {{ color: {r["bad_text"]}; }}',
        f'QPushButton#alarmCounter[tone="caution"] {{ color: {r["caution_text"]}; }}',
        f'QPushButton#alarmCounter[empty="true"] {{ color: {r["bar_secondary"]}; }}',
        f"QPushButton#alarmCounter:hover {{ background: {r['panel_header']}; }}",
        # --- panels: surface tone + thin line, corners almost sharp ---
        f"QFrame#panel {{ background: {r['panel']}; border: 1px solid {r['line_thin']}; border-top: {line_px}px solid {r['accent']}; border-radius: {corner}px; }}",
        f"QFrame#panelTitle {{ background: transparent; border: 0; border-bottom: 1px solid {r['line_thin']}; }}",
        f"QFrame#panelTitle QLabel {{ color: {r['text']}; font-size: {heading_px('body')}px; font-weight: 600; }}",
        f"QFrame#panelTitle QLabel#panelMeta {{ font-size: {heading_px('small')}px; font-weight: 400; }}",
        f"QFrame#cameraPanel {{ background: {r['camera']}; border: 1px solid {r['camera_header']}; border-top: {line_px}px solid {r['accent']}; border-radius: {corner}px; }}",
        f"QFrame#cameraTitle {{ background: {r['camera_header']}; border: 0; }}",
        f"QFrame#cameraTitle QLabel {{ color: {r['camera_text']}; font-size: {heading_px('title')}px; font-weight: 600; }}",
        f"QFrame#cameraTitle QLabel#panelMeta {{ font-size: {heading_px('small')}px; font-weight: 400; }}",
        # --- quality result: a small badge. The large state is already in the bar above;
        # a second box of the same size repeated the same information. ---
        f"QLabel#verdictBadge {{ background: {r['panel_header']}; color: {r['text_secondary']}; border-radius: {corner}px;"
        f" padding: 5px 12px; font-size: {heading_px('value')}px; font-weight: 600; }}",
        f'QLabel#verdictBadge[tone="good"] {{ background: {r["good"]}; color: {r["on_status"]}; }}',
        f'QLabel#verdictBadge[tone="bad"] {{ background: {r["bad"]}; color: {r["on_status"]}; }}',
        f'QLabel#verdictBadge[tone="caution"] {{ background: {r["caution"]}; color: {r["on_caution"]}; }}',
        f"QLabel#description {{ color: {r['text_secondary']}; }}",
        # --- large measurement values: mono, blue, with a small unit beside ---
        f"QLabel#metricLabel {{ color: {r['text_secondary']}; font-size: {heading_px('small')}px; font-weight: 500; }}",
        f"QLabel#largeValue {{ color: {r['accent_text']}; font-size: {heading_px('large')}px; font-weight: 500; }}",
        f"QLabel#unit {{ color: {r['text_secondary']}; font-size: {heading_px('small')}px; }}",
        # --- defect rows: the number badge is the same number as the badge in the picture ---
        f"QFrame#defectRow {{ border: 0; border-top: 1px solid {r['line_thin']}; background: transparent; }}",
        f"QLabel#numberBadge {{ background: {r['bad']}; color: {r['on_status']}; border-radius: {corner}px;"
        f" font-size: {heading_px('small')}px; font-weight: 500; }}",
        # --- hole table: no vertical lines, thin row separator ---
        f"QTableWidget#holeTable, QTableWidget#eventTable {{ background: {r['panel']}; border: 0; font-size: {heading_px('title')}px; }}",
        f"QTableWidget#holeTable::item, QTableWidget#eventTable::item {{ border: 0; border-bottom: 1px solid {r['line_thin']}; padding: 0 8px; }}",
        f"QHeaderView::section {{ background: {r['panel']}; color: {r['text_secondary']}; border: 0;"
        f" border-bottom: 1px solid {r['line']}; padding: 0 8px; height: {table_header}px;"
        f" font-size: {heading_px('small')}px; font-weight: 600; }}",
        # --- counter strip at the bottom of the page ---
        f"QFrame#counterStrip {{ background: {r['panel']}; border: 0; border-top: 1px solid {r['line']}; }}",
        f"QLabel#counterLabel {{ color: {r['text_secondary']}; font-size: {heading_px('small')}px; font-weight: 500; }}",
        f"QLabel#counterValue {{ font-size: {heading_px('value')}px; font-weight: 500; }}",
        f'QLabel#counterValue[tone="good"] {{ color: {r["good_text"]}; }}',
        f'QLabel#counterValue[tone="bad"] {{ color: {r["bad_text"]}; }}',
        f'QLabel#counterValue[tone="caution"] {{ color: {r["caution_text"]}; }}',
        f"QFrame#separator {{ background: {r['line_thin']}; }}",
        # --- bottom navigation: icon + label; the selected one has a light blue background
        # and a blue underline ---
        f"QFrame#nav {{ background: {r['bar']}; border: 0; border-top: 1px solid {r['bar_separator']}; }}",
        f"QToolButton#navKey {{ background: transparent; border: 0; border-bottom: 3px solid transparent;"
        f" color: {r['text_secondary']}; font-size: {heading_px('small')}px; font-weight: 500; padding: 6px 12px 4px 12px; }}",
        f"QToolButton#navKey:hover {{ background: {r['panel_header']}; }}",
        f"QToolButton#navKey:checked {{ background: {r['selected_ground']}; color: {r['selected_text']};"
        f" border-bottom: 3px solid {r['accent']}; font-weight: 600; }}",
        # --- keys: flat face, bottom edge slightly thicker (feel of a pressed key), no
        # gradient. The border is `control_line`: the edge of a place pressed with a finger
        # must pass the 3:1 of WCAG 1.4.11 (panel lines are deliberately faint, keys are
        # not). ---
        f"QPushButton#key {{ background: {r['raised']}; color: {r['text']}; border: 1px solid {r['control_line']};"
        f" border-bottom: 2px solid {r['control_line']}; border-radius: {corner}px; padding: 0 20px;"
        f" font-size: {heading_px('button')}px; font-weight: 500; }}",
        f"QPushButton#key:hover {{ border-color: {r['text_secondary']}; }}",
        f"QPushButton#key:pressed {{ background: {r['panel_header']}; border-bottom-width: 1px; border-top-width: 2px; }}",
        f"QPushButton#primaryKey {{ background: {r['accent']}; color: {r['on_accent']}; border: 1px solid {r['accent_dark']};"
        f" border-bottom: 2px solid {r['accent_dark']}; border-radius: {corner}px; padding: 0 24px;"
        f" font-size: {heading_px('button')}px; font-weight: 600; }}",
        f"QPushButton#primaryKey:pressed {{ background: {r['accent_dark']}; border-bottom-width: 1px; border-top-width: 2px; }}",
        f"QPushButton#key:disabled, QPushButton#primaryKey:disabled {{ background: {r['panel']}; color: {r['text_faint']};"
        f" border: 1px solid {r['line_thin']}; }}",
        f"QLabel#simLabel {{ color: {r['text_secondary']}; font-size: {heading_px('small')}px; font-weight: 600; }}",
        f"QComboBox#simSelector {{ background: {r['raised']}; border: 1px solid {r['control_line']}; border-radius: {corner}px;"
        f" padding: 0 10px; color: {r['text']}; }}",
        f"QComboBox#simSelector::drop-down {{ border: 0; width: 26px; }}",
        f"QComboBox#simSelector QAbstractItemView {{ background: {r['raised']}; color: {r['text']};"
        f" selection-background-color: {r['accent']}; selection-color: {r['on_accent']}; border: 1px solid {r['control_line']}; }}",
        f"QToolTip {{ background: {r['bar']}; color: {r['bar_text']}; border: 0; padding: 4px 8px; }}",
    ]
    return "\n".join(rules)


def valid_geometry(
    saved: Optional[Sequence[int]], screens: Sequence[Sequence[int]]
) -> bool:
    """Whether the saved window placement is still on a screen.

    Against a lost monitor. If the operator opens and closes the panel on a second
    screen, once that screen is removed the saved position points to coordinates that
    no longer exist and the window opens somewhere invisible: for the operator the
    program "did not open", though it is running.

    The criterion is intersection, not containment: spreading a window across screens
    is legitimate use and counting it invalid would throw away the saved placement for
    nothing. A non empty intersection is enough: if one corner of the window shows,
    the operator can grab and drag it.

    Rectangles are `(x, y, width, height)`. Qt's `QRect` gives the same four
    (`getRect()`), but this file does not know it: leaking the type would make the
    resolver untestable without Qt.
    """
    if saved is None:
        return False
    x, y, width, height = (int(count) for count in saved)
    if width <= 0 or height <= 0:
        return False
    for screen in screens:
        ex, ey, screen_width, screen_height = (int(count) for count in screen)
        if (
            x < ex + screen_width
            and ex < x + width
            and y < ey + screen_height
            and ey < y + height
        ):
            return True
    return False
