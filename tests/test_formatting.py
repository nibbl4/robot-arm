"""Qt biçiminin testleri (Faz 19 Q3) — PySide6 KURULU OLMADAN KOŞAR.

Bu dosyanın hiçbir testi Qt istemiyor ve bu, sınanan şeyin ne olduğunu
söylüyor: renk değil renk SEÇİMİ, yerleşim değil yerleşimin GEÇERLİLİĞİ.
`ui/form.py` ile `tests/test_panel.py` arasındaki ilişkinin aynısı.

AÇIK PALETİN ÖLÇÜTÜ SAYIYLA KONULDU. Koyu palet öğretme penceresinden
çıkarıldı (üretimde koşuyor, kanıtı kendisi), ama açık palet TÜRETİLDİ ve
türetilen bir şeyin "göze hoş gelmesi" bir ölçüt değil. Burada her
metin/zemin çifti için WCAG 2.1 kontrast oranı hesaplanıyor ve AA sınırının
üstünde olmak zorunda. Hücrede ekrana tepeden ışık düşüyor; okunmayan bir
uyarı satırı, olmayan bir uyarıdır.
"""

from __future__ import annotations

import pytest

from common import settings
from ui import formatting

# WCAG 2.1 AA: normal metin için 4.5:1, büyük metin için 3:1. Büyük metin
# ayrıcalığı KULLANILMIYOR — panelin asıl bilgisi (sayılar, sebepler) normal
# boyutta ve başlık için gevşek bir sınır almak, sıkı sınırı asıl metinden
# esirgemek olurdu.
_AA_LIMIT = 4.5
# Çerçeve ve ayırıcılar METİN DEĞİL: WCAG onlar için 3:1'lik ayrı bir ölçüt
# (grafik bileşenler) koyuyor ve burada o uygulanıyor.
_GRAPHIC_LIMIT = 3.0


@pytest.fixture(scope="module")
def qt_cfg() -> dict:
    return settings.get(settings.load("cell.yaml"), "operator.qt")


# --- WCAG kontrast hesabı (ölçüm aracı, üretim kodu değil) ---------------


def _channel(component: float) -> float:
    """sRGB bileşenini doğrusallaştırır (WCAG 2.1 relative luminance)."""
    return component / 12.92 if component <= 0.04045 else ((component + 0.055) / 1.055) ** 2.4


def _luminance(hex_color: str) -> float:
    raw = hex_color.lstrip("#")
    r, g, b = (int(raw[order : order + 2], 16) / 255.0 for order in (0, 2, 4))
    return 0.2126 * _channel(r) + 0.7152 * _channel(g) + 0.0722 * _channel(b)


def contrast(one: str, two: str) -> float:
    """İki rengin WCAG kontrast oranı — 1.0 (aynı) ile 21.0 (siyah/beyaz)."""
    a, b = _luminance(one), _luminance(two)
    lighter, darker = max(a, b), min(a, b)
    return (lighter + 0.05) / (darker + 0.05)


def test_contrast_calculation_gives_known_values() -> None:
    """Ölçüm aracının kendi testi — yanlış bir araçla ölçmek, ölçmemekten kötü.

    Siyah/beyaz 21:1, aynı renk 1:1 (WCAG'in tanımladığı uç değerler).
    """
    assert contrast("#000000", "#ffffff") == pytest.approx(21.0, abs=0.01)
    assert contrast("#777777", "#777777") == pytest.approx(1.0, abs=0.001)


# --- paletlerin okunabilirliği -------------------------------------------

# (yazı rengi, zemin rengi) çiftleri: panelde fiilen üst üste gelen
# kombinasyonlar. `ui/formatting.py:qss` hangi rengi hangi zemine koyuyorsa
# liste onu izliyor; uydurma çift yok.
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
# Bileşen ve DURUM göstergeleri: odak halkası ile birincil eylemin düğmesi.
# `cerceve` BU LİSTEDE DEĞİL ve sebebi aşağıda iki ayrı testte yazılı —
# dekoratif çizgi ile bir denetimin sınırı aynı şey değil.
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
    """Çerçeve, odak halkası ve birincil düğme METİN DEĞİL: sınır 3:1."""
    palette = formatting.palette(qt_cfg, theme)
    ratio = contrast(palette[color], palette[ground])
    assert ratio >= _GRAPHIC_LIMIT, (
        f"{theme}: contrast of {color} on {ground} is {ratio:.2f}:1, limit {_GRAPHIC_LIMIT}:1"
    )


def test_input_field_border_visible_in_light_theme(qt_cfg) -> None:
    """Açık temada bir denetimin NEREDE olduğunu söyleyen tek şey çerçevesi.

    Ölçüldü: beyaz dolgu (`yuzey`) sayfa zemininden yalnız **1.07:1**
    ayrılıyor, yani dolgu farkı pratikte görünmüyor. O yüzden çerçeve WCAG
    2.1 (1.4.11) bileşen sınırı ölçütüne tabi: 3:1.

    İlk türetilen palet burada DÜŞTÜ (`#c2cad4`, 1.54:1) ve renk testin
    söylediği için koyulaştırıldı — "göze hoş geldi" diye değil.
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
    """Koyu paletin çerçevesi WCAG bileşen ölçütünü GEÇMİYOR — kayıt altında.

    Ölçüldü: `cerceve` / `zemin` **1.38:1**, gereken 3:1. Bu palet
    SEÇİLMEDİ, öğretme penceresinden ÇIKARILDI; yani bulgu Faz 19'un değil,
    bugün üretimde koşan arayüzün. Burada düzeltilmiyor ve sebebi kapsam
    değil YÖNTEM: koyu paleti değiştirmek öğretme penceresinin görünümünü de
    oynatır ve onun dürüst kabul ölçütü önce/sonra ekran görüntüsüdür
    (plandaki Q8 tam bu iş).

    Test yine de burada, çünkü ölçülmüş bir eksiğin sessizce KÖTÜLEŞMESİ
    ayrı bir şey: aşağıdaki sınır bugünkü değeri kilitliyor. Q8'de palet
    düzeltilince bu test kırmızı yanar ve o gün bilerek elden geçirilir.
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
    """Paletler ayrışırsa `qss` bir temada `KeyError` ile düşer.

    Bu test o düşmeyi ayar düzeyinde yakalıyor: pencere açılmadan.
    """
    dark = set(formatting.palette(qt_cfg, formatting.THEME_DARK))
    light = set(formatting.palette(qt_cfg, formatting.THEME_LIGHT))
    assert dark == light, f"missing: {sorted(dark ^ light)}"


def test_dark_palette_taken_from_teaching_window(qt_cfg) -> None:
    """Koyu palet seçilmedi, ÇIKARILDI: değerler üretimde koşuyor olmalı.

    Öğretme penceresinin gömülü stylesheet'i hâlâ kendi hex'lerini taşıyor
    (taşınması Q8) ve ayardaki koyu palet ondan alındı. Bu test ikisinin
    ayrışmasını yakalıyor: biri değişip diğeri kalırsa Q8 iki farklı koyu
    tema birleştirmeye çalışır.
    """
    import pathlib

    source = (
        pathlib.Path(__file__).resolve().parent.parent
        / "ui"
        / "teaching_window.py"
    ).read_text(encoding="utf-8")

    # Öğretme penceresinden ÇIKARILMAYAN, sonradan eklenen renkler. Her biri
    # burada adıyla yazılır: sessizce muaf kalan bir renk, bu testin
    # yakalamak istediği ayrışmanın tam kendisi olurdu.
    #   basari: kalite denetimi GEÇTİ rengi (Faz 20); öğretme penceresi
    #           "geçti" göstermez.
    #   birincil_yazi: birincil düğmenin yazı rengi (Faz 20); öğretme
    #           penceresinde düğme yazısı ayrı bir renk olarak tanımlı değil.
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


# --- stylesheet üretimi ---------------------------------------------------


def test_qss_takes_colors_from_config(qt_cfg) -> None:
    """Üretilen metinde paletin renkleri geçmeli, gömülü hex OLMAMALI."""
    text = formatting.qss(qt_cfg, formatting.THEME_DARK)
    palette = formatting.palette(qt_cfg, formatting.THEME_DARK)

    assert palette["ground"] in text
    assert palette["primary"] in text
    # Açık temanın rengi koyu stylesheet'inde görünmemeli.
    assert formatting.palette(qt_cfg, formatting.THEME_LIGHT)["ground"] not in text


def test_qss_sets_touch_target_as_min_height(qt_cfg) -> None:
    """Hedef DOLGUYA değil `min-height`e giriyor: dolgu yazı boyutuyla
    oynar, hedefin boyu ise parmağa göre belirlenmiş bir tabandır."""
    target_px = int(settings.get(qt_cfg, "touch_target_px"))
    text = formatting.qss(qt_cfg, formatting.THEME_DARK)

    assert f"min-height: {target_px}px" in text
    # Düğme ve giriş alanı: ikisi de dokunulacak hedef.
    assert text.count(f"min-height: {target_px}px") >= 2


def test_touch_target_above_hig_limits(qt_cfg) -> None:
    """48 px bir tercih ve gerekçesi ayarda: 44 px Apple, 48 dp Android,
    aralığın ÜSTÜ alınıyor çünkü eldivenli parmak ölçülmedi."""
    assert int(settings.get(qt_cfg, "touch_target_px")) >= 48


def test_unknown_theme_produces_no_qss(qt_cfg) -> None:
    with pytest.raises(ValueError):
        formatting.qss(qt_cfg, "mor")


# --- tema seçimi ----------------------------------------------------------


def test_light_and_dark_pass_through() -> None:
    assert formatting.select_theme(formatting.THEME_DARK, None) == formatting.THEME_DARK
    assert formatting.select_theme(formatting.THEME_LIGHT, True) == formatting.THEME_LIGHT, (
        "an explicitly requested theme must not be overridden by the system preference"
    )


def test_system_preference_is_read() -> None:
    assert formatting.select_theme(formatting.THEME_SYSTEM, True) == formatting.THEME_DARK
    assert formatting.select_theme(formatting.THEME_SYSTEM, False) == formatting.THEME_LIGHT


def test_unqueryable_system_falls_back_to_documented_default() -> None:
    """Qt'de `colorScheme()` platforma göre `Unknown` döner; o zaman tahmin
    edilmiyor, yedeğe düşülüyor (`TEMA_YEDEGI`, gerekçesi bicim.py'de)."""
    assert formatting.select_theme(formatting.THEME_SYSTEM, None) == formatting.THEME_FALLBACK
    assert formatting.THEME_FALLBACK == formatting.THEME_DARK


def test_configured_theme_is_a_valid_value(qt_cfg) -> None:
    """Depodaki ayar kendi kuralını geçmeli — yoksa panel açılışta düşer."""
    assert formatting.select_theme(str(settings.get(qt_cfg, "theme")), None) in (
        formatting.THEME_DARK,
        formatting.THEME_LIGHT,
    )


def test_typo_is_not_accepted_silently() -> None:
    """Ayarda `tema: koyyu` yazan biri, panelin neden açık açıldığını
    hiçbir yerde göremezdi."""
    with pytest.raises(ValueError):
        formatting.select_theme("darkk", None)


# --- kaydedilmiş yerleşim -------------------------------------------------

_SCREEN = (0, 0, 1920, 1080)
_SECOND_SCREEN = (1920, 0, 1920, 1080)


def test_on_screen_geometry_is_valid() -> None:
    assert formatting.valid_geometry((100, 100, 800, 600), [_SCREEN])


def test_geometry_on_removed_monitor_is_invalid() -> None:
    """Pencere görünmeyen bir koordinatta açılırsa operatör için program
    "açılmadı" demektir — oysa koşuyordur."""
    assert not formatting.valid_geometry((2500, 200, 800, 600), [_SCREEN])


def test_same_geometry_valid_with_second_screen() -> None:
    assert formatting.valid_geometry((2500, 200, 800, 600), [_SCREEN, _SECOND_SCREEN])


def test_window_spanning_screens_is_valid() -> None:
    """Ölçüt KESİŞİM, içerme değil: yaymak meşru bir kullanım ve geçersiz
    saymak kaydedilmiş yerleşimi boşuna atardı."""
    assert formatting.valid_geometry((1800, 100, 400, 600), [_SCREEN, _SECOND_SCREEN])


def test_no_record_is_invalid() -> None:
    """İlk açılışta kayıt yoktur; pencere kendi varsayılan boyutunu kullanır."""
    assert not formatting.valid_geometry(None, [_SCREEN])


def test_zero_size_record_is_invalid() -> None:
    """Küçültülmüş ya da bozulmuş bir kayıt geri yüklenirse pencere
    0x0 açılır ve operatör onu bulamaz."""
    assert not formatting.valid_geometry((100, 100, 0, 600), [_SCREEN])


def test_no_screens_is_invalid() -> None:
    """Ekran listesi boş gelirse (başsız ortam) kayıt kullanılmaz."""
    assert not formatting.valid_geometry((100, 100, 800, 600), [])


# --- endüstriyel panel tasarım sistemi (operator.hmi, Faz 20) --------------
#
# Tasarımın "renk durum anlatır" ilkesi burada SAYIYA bağlanıyor: iki tema
# aynı anahtarları taşıyor, her metin/zemin çifti AA'yı geçiyor, tuşun
# çerçevesi 3:1'i geçiyor ve stil dosyası yalnız ayardaki yazı ağırlıklarını
# istiyor (Qt olmayan bir ağırlık istenirse sessizce en yakınına düşer).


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
    # Alt gezinti ve üst banttaki alarm sayaçları / büyük ölçü değerleri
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
    """Parmakla basılan yerin sınırı: WCAG 1.4.11 (3:1). Panel çizgileri
    BİLEREK soluk (`cizgi`, `line_thin`) — o ayrım dekoratif, tuş değil;
    ölçüldü: 1.68:1 ve test onları istemiyor."""
    palette = formatting.hmi_palette(hmi_cfg, theme)
    assert contrast(palette["control_line"], palette[ground]) >= _GRAPHIC_LIMIT


def test_hmi_qss_requests_only_configured_font_weights(hmi_cfg) -> None:
    """Qt olmayan bir ağırlık istenirse SESSİZCE en yakınına düşer (ölçüldü:
    IBM Plex Mono 600 yok, Qt 500 verdi). `ui/fonts.py` açılışta ayardaki
    ağırlıkları doğrular; bu test stil dosyasının onların dışına çıkmadığını
    doğrular, yani ikisi birlikte boşluksuz."""
    import re

    font_cfg = settings.get(hmi_cfg, "font")
    allowed = {
        int(a) for items_list in settings.get(font_cfg, "weights").values() for a in items_list
    }
    text = formatting.hmi_qss(hmi_cfg, formatting.THEME_DARK)
    requested = {int(a) for a in re.findall(r"font-weight:\s*(\d+)", text)}
    assert requested, "the stylesheet requests no weight at all"
    assert requested <= allowed, f"weight not in the settings: {sorted(requested - allowed)}"
    # Yalnız ayardaki iki aile adı kullanılıyor.
    families = set(re.findall(r'font-family:\s*"([^"]+)"', text))
    assert families == {str(settings.get(font_cfg, "sans")), str(settings.get(font_cfg, "mono"))}


def test_hmi_qss_built_for_both_themes_with_config_colors(hmi_cfg) -> None:
    for theme in (formatting.THEME_LIGHT, formatting.THEME_DARK):
        palette = formatting.hmi_palette(hmi_cfg, theme)
        text = formatting.hmi_qss(hmi_cfg, theme)
        assert palette["panel"] in text and palette["bad"] in text
    # Açık temanın paneli koyu stil dosyasında görünmemeli.
    light_panel = formatting.hmi_palette(hmi_cfg, formatting.THEME_LIGHT)["panel"]
    assert light_panel not in formatting.hmi_qss(
        hmi_cfg, formatting.THEME_DARK
    )


def test_hmi_buttons_above_touch_target(hmi_cfg, qt_cfg) -> None:
    assert int(settings.get(hmi_cfg, "dimensions.button_px")) >= int(
        settings.get(qt_cfg, "touch_target_px")
    )
