"""Tests of the Qt formatting (phase 19 Q3); they run without PySide6 installed.

No test in this file needs Qt, and that says what is tested: not colour but the
choice of colour, not layout but the validity of a layout. The same relationship as
between `ui/form.py` and `tests/test_panel.py`.

The criterion for the light palette is set in numbers. The dark palette was taken
from the teaching window (it runs in production, which is its own evidence), but the
light palette was derived, and a derived thing being "pleasing to the eye" is not a
criterion. Here the WCAG 2.1 contrast ratio is computed for every text/background
pair and has to be above the AA limit. In the cell, light falls onto the screen
from above; an unreadable warning line is a warning that does not exist.
"""

from __future__ import annotations

import pytest

from common import settings
from ui import formatting

# WCAG 2.1 AA: 4.5:1 for normal text, 3:1 for large text. The large text allowance
# is not used: the real information of the panel (numbers, reasons) is at normal
# size, and taking a loose limit for headings would withhold the strict one from the
# actual text.
_AA_LIMIT = 4.5
# Borders and separators are not text: WCAG sets a separate 3:1 criterion for them
# (graphical components), and that is applied here.
_GRAPHIC_LIMIT = 3.0


@pytest.fixture(scope="module")
def qt_cfg() -> dict:
    return settings.get(settings.load("cell.yaml"), "operator.qt")


# --- WCAG contrast computation (a measuring tool, not production code) ---


def _channel(component: float) -> float:
    """Linearises an sRGB component (WCAG 2.1 relative luminance)."""
    return component / 12.92 if component <= 0.04045 else ((component + 0.055) / 1.055) ** 2.4


def _luminance(hex_color: str) -> float:
    raw = hex_color.lstrip("#")
    r, g, b = (int(raw[order : order + 2], 16) / 255.0 for order in (0, 2, 4))
    return 0.2126 * _channel(r) + 0.7152 * _channel(g) + 0.0722 * _channel(b)


def contrast(one: str, two: str) -> float:
    """WCAG contrast ratio of two colours: from 1.0 (same) to 21.0 (black/white)."""
    a, b = _luminance(one), _luminance(two)
    lighter, darker = max(a, b), min(a, b)
    return (lighter + 0.05) / (darker + 0.05)


def test_contrast_calculation_gives_known_values() -> None:
    """Test of the measuring tool itself: measuring with a wrong tool is worse than not measuring.

    Black/white 21:1, same colour 1:1 (the extremes WCAG defines).
    """
    assert contrast("#000000", "#ffffff") == pytest.approx(21.0, abs=0.01)
    assert contrast("#777777", "#777777") == pytest.approx(1.0, abs=0.001)


# --- readability of the palettes -----------------------------------------

# (text colour, background colour) pairs: the combinations that actually meet on
# the panel. The list follows whatever colour `ui/formatting.py:qss` puts on
# whatever background; no pair is made up.
_TEXT_PAIRS = (
    ("text", "ground"),
    ("text", "surface"),
    ("text", "surface_raised"),
    ("text", "surface_highlight"),
    ("text_secondary", "ground"),
    ("warning", "ground"),
    ("error", "ground"),
    ("success", "ground"),
    ("success", "surface"),
    ("on_primary", "primary"),
)
# Component and state indicators: the focus ring and the button of the primary
# action. `border` is not in this list, and the reason is written in two separate
# tests below: a decorative line and the boundary of a control are not the same
# thing.
_GRAPHIC_PAIRS = (
    ("focus", "surface"),
    ("primary", "ground"),
)


@pytest.mark.parametrize("theme", [formatting.THEME_DARK, formatting.THEME_LIGHT])
@pytest.mark.parametrize("text_ink,ground", _TEXT_PAIRS)
def test_text_contrast_above_aa_limit(qt_cfg, theme, text_ink, ground) -> None:
    palette = formatting.palette(qt_cfg, theme)
    ratio = contrast(palette[text_ink], palette[ground])
    assert ratio >= _AA_LIMIT, (
        f"{theme}: contrast of {text_ink} on {ground} is {ratio:.2f}:1, AA limit {_AA_LIMIT}:1; "
        "this text is unreadable on the "
        "shop floor"
    )


@pytest.mark.parametrize("theme", [formatting.THEME_DARK, formatting.THEME_LIGHT])
@pytest.mark.parametrize("color,ground", _GRAPHIC_PAIRS)
def test_graphic_contrast_above_limit(qt_cfg, theme, color, ground) -> None:
    """Border, focus ring and primary button are not text: the limit is 3:1."""
    palette = formatting.palette(qt_cfg, theme)
    ratio = contrast(palette[color], palette[ground])
    assert ratio >= _GRAPHIC_LIMIT, (
        f"{theme}: contrast of {color} on {ground} is {ratio:.2f}:1, limit {_GRAPHIC_LIMIT}:1"
    )


def test_input_field_border_visible_in_light_theme(qt_cfg) -> None:
    """In the light theme the only thing saying where a control is, is its border.

    Measured: the white fill (`surface`) separates from the page background by only
    1.07:1, so the difference in fill is practically invisible. So the border is
    subject to the WCAG 2.1 (1.4.11) component boundary criterion: 3:1.

    The first derived palette failed here (`#c2cad4`, 1.54:1), and the colour was
    darkened because the test said so, not because it "looked nice".
    """
    palette = formatting.palette(qt_cfg, formatting.THEME_LIGHT)
    assert contrast(palette["surface"], palette["ground"]) < 1.2, (
        "the fill difference is now visible; the basis of this test has changed"
    )
    ratio = contrast(palette["border"], palette["ground"])
    assert ratio >= _GRAPHIC_LIMIT, (
        f"in the light theme the input border is {ratio:.2f}:1, limit {_GRAPHIC_LIMIT}:1; the "
        "operator cannot see "
        "where the field ends"
    )


def test_dark_theme_inherited_border_contrast_is_recorded(qt_cfg) -> None:
    """The border of the dark palette does not pass the WCAG component criterion: on record.

    Measured: `border` / `ground` 1.38:1, required 3:1. This palette was not chosen
    but taken from the teaching window; so the finding is not of phase 19 but of the
    interface running in production today. It is not fixed here, and the reason is not
    scope but method: changing the dark palette also changes the look of the teaching
    window, and the honest acceptance criterion for that is before/after screenshots
    (Q8 in the plan is exactly that job).

    The test is here all the same, because a measured shortfall silently getting
    worse is a separate matter: the bound below locks today's value. When Q8 fixes the
    palette this test turns red and is revised that day on purpose.
    """
    palette = formatting.palette(qt_cfg, formatting.THEME_DARK)
    ratio = contrast(palette["border"], palette["ground"])
    assert ratio == pytest.approx(1.38, abs=0.01), (
        f"the inherited dark palette moved: {ratio:.2f}:1 (recorded 1.38:1)"
    )
    assert ratio < _GRAPHIC_LIMIT, (
        "the dark palette border now passes WCAG; if Q8 is done remove this test, the debt is paid"
    )


def test_both_themes_have_same_color_names(qt_cfg) -> None:
    """If the palettes diverge, `qss` fails with `KeyError` in one theme.

    This test catches that failure at the settings level, without opening a window.
    """
    dark = set(formatting.palette(qt_cfg, formatting.THEME_DARK))
    light = set(formatting.palette(qt_cfg, formatting.THEME_LIGHT))
    assert dark == light, f"missing: {sorted(dark ^ light)}"


def test_dark_palette_taken_from_teaching_window(qt_cfg) -> None:
    """The dark palette was not chosen but taken: the values must be running in production.

    The embedded stylesheet of the teaching window still carries its own hex values
    (moving them is Q8), and the dark palette in settings was taken from it. This test
    catches the two diverging: if one changes and the other stays, Q8 would be trying
    to merge two different dark themes.
    """
    import pathlib

    source = (
        pathlib.Path(__file__).resolve().parent.parent
        / "ui"
        / "teaching_window.py"
    ).read_text(encoding="utf-8")

    # Colours added later, not taken from the teaching window. Each is written here by
    # name: a colour silently exempted would be exactly the divergence this test wants to
    # catch.
    #   success:    the PASS colour of quality inspection (phase 20); the teaching
    #               window does not show a "passed".
    #   on_primary: text colour of the primary button (phase 20); the teaching window
    #               does not define the button text as a separate colour.
    added_later = {"success", "on_primary"}
    palette = formatting.palette(qt_cfg, formatting.THEME_DARK)
    for name, color in palette.items():
        if name in added_later:
            continue
        assert color in source, (
            f"dark palette colour '{name}' ({color}) is not in the teaching window; the palette "
            "was "
            "edited by hand or the style moved"
        )


# --- stylesheet generation ------------------------------------------------


def test_qss_takes_colors_from_config(qt_cfg) -> None:
    """The generated text must contain the palette colours, with no embedded hex."""
    text = formatting.qss(qt_cfg, formatting.THEME_DARK)
    palette = formatting.palette(qt_cfg, formatting.THEME_DARK)

    assert palette["ground"] in text
    assert palette["primary"] in text
    # A colour of the light theme must not show in the dark stylesheet.
    assert formatting.palette(qt_cfg, formatting.THEME_LIGHT)["ground"] not in text


def test_qss_sets_touch_target_as_min_height(qt_cfg) -> None:
    """The target goes into `min-height`, not into padding: padding moves with the font
    size, while the height of a target is a floor set by the finger.
    """
    target_px = int(settings.get(qt_cfg, "touch_target_px"))
    text = formatting.qss(qt_cfg, formatting.THEME_DARK)

    assert f"min-height: {target_px}px" in text
    # Button and input field: both are targets to be touched.
    assert text.count(f"min-height: {target_px}px") >= 2


def test_touch_target_above_hig_limits(qt_cfg) -> None:
    """48 px is a preference, and the reason is in settings: 44 px Apple, 48 dp Android;
    the top of the range is taken because a gloved finger was not measured.
    """
    assert int(settings.get(qt_cfg, "touch_target_px")) >= 48


def test_unknown_theme_produces_no_qss(qt_cfg) -> None:
    with pytest.raises(ValueError):
        formatting.qss(qt_cfg, "mor")


# --- theme selection ------------------------------------------------------


def test_light_and_dark_pass_through() -> None:
    assert formatting.select_theme(formatting.THEME_DARK, None) == formatting.THEME_DARK
    assert formatting.select_theme(formatting.THEME_LIGHT, True) == formatting.THEME_LIGHT, (
        "an explicitly requested theme must not be overridden by the system preference"
    )


def test_system_preference_is_read() -> None:
    assert formatting.select_theme(formatting.THEME_SYSTEM, True) == formatting.THEME_DARK
    assert formatting.select_theme(formatting.THEME_SYSTEM, False) == formatting.THEME_LIGHT


def test_unqueryable_system_falls_back_to_documented_default() -> None:
    """In Qt `colorScheme()` returns `Unknown` on some platforms; then no guess is made,
    the fallback is used (`THEME_FALLBACK`, reason in formatting.py).
    """
    assert formatting.select_theme(formatting.THEME_SYSTEM, None) == formatting.THEME_FALLBACK
    assert formatting.THEME_FALLBACK == formatting.THEME_DARK


def test_configured_theme_is_a_valid_value(qt_cfg) -> None:
    """The setting in the repository must pass its own rule, otherwise the panel fails at startup.
    """
    assert formatting.select_theme(str(settings.get(qt_cfg, "theme")), None) in (
        formatting.THEME_DARK,
        formatting.THEME_LIGHT,
    )


def test_typo_is_not_accepted_silently() -> None:
    """Someone who writes `theme: darkk` in settings would see nowhere why the panel
    opened light.
    """
    with pytest.raises(ValueError):
        formatting.select_theme("darkk", None)


# --- saved layout ---------------------------------------------------------

_SCREEN = (0, 0, 1920, 1080)
_SECOND_SCREEN = (1920, 0, 1920, 1080)


def test_on_screen_geometry_is_valid() -> None:
    assert formatting.valid_geometry((100, 100, 800, 600), [_SCREEN])


def test_geometry_on_removed_monitor_is_invalid() -> None:
    """If the window opens at an invisible coordinate, to the operator the program "did
    not open", although it is running.
    """
    assert not formatting.valid_geometry((2500, 200, 800, 600), [_SCREEN])


def test_same_geometry_valid_with_second_screen() -> None:
    assert formatting.valid_geometry((2500, 200, 800, 600), [_SCREEN, _SECOND_SCREEN])


def test_window_spanning_screens_is_valid() -> None:
    """The criterion is intersection, not containment: spreading across screens is a
    legitimate use, and counting it invalid would throw the saved layout away for
    nothing.
    """
    assert formatting.valid_geometry((1800, 100, 400, 600), [_SCREEN, _SECOND_SCREEN])


def test_no_record_is_invalid() -> None:
    """On first launch there is no record; the window uses its own default size."""
    assert not formatting.valid_geometry(None, [_SCREEN])


def test_zero_size_record_is_invalid() -> None:
    """If a minimised or corrupted record is restored, the window opens at 0x0 and the
    operator cannot find it.
    """
    assert not formatting.valid_geometry((100, 100, 0, 600), [_SCREEN])


def test_no_screens_is_invalid() -> None:
    """If the screen list comes back empty (headless environment) the record is not used."""
    assert not formatting.valid_geometry((100, 100, 800, 600), [])


# --- industrial panel design system (operator.hmi, phase 20) ----------------
#
# The principle of the design that "colour tells state" is tied to numbers here: the
# two themes carry the same keys, every text/background pair passes AA, the button
# border passes 3:1, and the style sheet asks only for the font weights in settings
# (asked for a weight it does not have, Qt silently falls back to the nearest).


@pytest.fixture(scope="module")
def hmi_cfg() -> dict:
    return settings.get(settings.load("cell.yaml"), "operator.hmi")


_HMI_TEXT_PAIRS = [
    ("text", "panel"), ("text", "panel_header"), ("text", "raised"),
    ("text_secondary", "panel"), ("text_secondary", "panel_header"),
    ("text_secondary", "raised"), ("text_secondary", "ground"),
    ("on_status", "idle"), ("on_status", "running"),
    ("on_status", "good"), ("on_status", "bad"),
    ("on_caution", "caution"),
    ("good_text", "good_ground"), ("bad_text", "bad_ground"),
    ("caution_text", "caution_ground"),
    ("good_text", "panel"), ("bad_text", "panel"), ("caution_text", "panel"),
    ("good_text", "panel_header"), ("bad_text", "panel_header"),
    ("bar_text", "bar"), ("bar_secondary", "bar"),
    ("on_accent", "accent"), ("on_accent", "accent_dark"),
    ("camera_text", "camera_header"), ("camera_text", "camera"),
    # Alarm counters on the bottom navigation and top bar / large measurement values
    ("accent_text", "panel"), ("accent_text", "bar"), ("selected_text", "selected_ground"),
    ("bad_text", "bar"), ("caution_text", "bar"), ("text_secondary", "bar"),
    ("text", "raised"),
]


def test_hmi_both_themes_have_same_color_names(hmi_cfg) -> None:
    light = set(formatting.hmi_palette(hmi_cfg, formatting.THEME_LIGHT))
    dark = set(formatting.hmi_palette(hmi_cfg, formatting.THEME_DARK))
    assert light == dark, f"the themes differ: {sorted(light ^ dark)}"


@pytest.mark.parametrize("theme", [formatting.THEME_LIGHT, formatting.THEME_DARK])
@pytest.mark.parametrize("text_ink,ground", _HMI_TEXT_PAIRS)
def test_hmi_text_contrast_above_aa_limit(hmi_cfg, theme, text_ink, ground) -> None:
    palette = formatting.hmi_palette(hmi_cfg, theme)
    ratio = contrast(palette[text_ink], palette[ground])
    assert ratio >= _AA_LIMIT, f"{theme} {text_ink}/{ground}: {ratio:.2f}:1"


@pytest.mark.parametrize("theme", [formatting.THEME_LIGHT, formatting.THEME_DARK])
@pytest.mark.parametrize("ground", ["raised", "panel", "ground"])
def test_hmi_button_border_above_graphic_limit(hmi_cfg, theme, ground) -> None:
    """The boundary of a place pressed with a finger: WCAG 1.4.11 (3:1). Panel lines are
    deliberately faint (`line`, `line_thin`): that separation is decorative, not a
    button; measured 1.68:1, and the test does not ask it of them.
    """
    palette = formatting.hmi_palette(hmi_cfg, theme)
    assert contrast(palette["control_line"], palette[ground]) >= _GRAPHIC_LIMIT


def test_hmi_qss_requests_only_configured_font_weights(hmi_cfg) -> None:
    """Asked for a weight it does not have, Qt silently falls back to the nearest
    (measured: IBM Plex Mono has no 600, Qt gave 500). `ui/fonts.py` verifies the
    weights in settings at startup; this test verifies that the style sheet does not
    step outside them, so the two together leave no gap.
    """
    import re

    font_cfg = settings.get(hmi_cfg, "font")
    allowed = {
        int(a) for items_list in settings.get(font_cfg, "weights").values() for a in items_list
    }
    text = formatting.hmi_qss(hmi_cfg, formatting.THEME_DARK)
    requested = {int(a) for a in re.findall(r"font-weight:\s*(\d+)", text)}
    assert requested, "the stylesheet requests no weight at all"
    assert requested <= allowed, f"weight not in the settings: {sorted(requested - allowed)}"
    # Only the two family names in settings are used.
    families = set(re.findall(r'font-family:\s*"([^"]+)"', text))
    assert families == {str(settings.get(font_cfg, "sans")), str(settings.get(font_cfg, "mono"))}


def test_hmi_qss_built_for_both_themes_with_config_colors(hmi_cfg) -> None:
    for theme in (formatting.THEME_LIGHT, formatting.THEME_DARK):
        palette = formatting.hmi_palette(hmi_cfg, theme)
        text = formatting.hmi_qss(hmi_cfg, theme)
        assert palette["panel"] in text and palette["bad"] in text
    # The light theme's panel must not show in the dark style sheet.
    light_panel = formatting.hmi_palette(hmi_cfg, formatting.THEME_LIGHT)["panel"]
    assert light_panel not in formatting.hmi_qss(
        hmi_cfg, formatting.THEME_DARK
    )


def test_hmi_buttons_above_touch_target(hmi_cfg, qt_cfg) -> None:
    assert int(settings.get(hmi_cfg, "dimensions.button_px")) >= int(
        settings.get(qt_cfg, "touch_target_px")
    )
