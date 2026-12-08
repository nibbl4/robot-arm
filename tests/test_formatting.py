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


def _channel(compose: float) -> float:
    """sRGB bileşenini doğrusallaştırır (WCAG 2.1 relative luminance)."""
    return compose / 12.92 if compose <= 0.04045 else ((compose + 0.055) / 1.055) ** 2.4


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
    ("yazi", "zemin"),
    ("yazi", "yuzey"),
    ("yazi", "yuzey_yukseltilmis"),
    ("yazi", "yuzey_vurgulu"),
    ("yazi_ikincil", "zemin"),
    ("uyari", "zemin"),
    ("hata", "zemin"),
    ("basari", "zemin"),
    ("basari", "yuzey"),
    ("birincil_yazi", "birincil"),
)
# Bileşen ve DURUM göstergeleri: odak halkası ile birincil eylemin düğmesi.
# `cerceve` BU LİSTEDE DEĞİL ve sebebi aşağıda iki ayrı testte yazılı —
# dekoratif çizgi ile bir denetimin sınırı aynı şey değil.
_GRAPHIC_PAIRS = (
    ("odak", "yuzey"),
    ("birincil", "zemin"),
)


@pytest.mark.parametrize("theme", [formatting.THEME_DARK, formatting.THEME_LIGHT])
@pytest.mark.parametrize("text_ink,ground", _TEXT_PAIRS)
def test_text_contrast_above_aa_limit(qt_cfg, theme, text_ink, ground) -> None:
    palet = formatting.palet(qt_cfg, theme)
    ratio = contrast(palet[text_ink], palet[ground])
    assert ratio >= _AA_LIMIT, (
        f"{theme}: {text_ink} / {ground} kontrasti {ratio:.2f}:1, AA siniri "
        f"{_AA_LIMIT}:1 -- bu metin atolyede okunmaz"
    )


@pytest.mark.parametrize("theme", [formatting.THEME_DARK, formatting.THEME_LIGHT])
@pytest.mark.parametrize("color,ground", _GRAPHIC_PAIRS)
def test_graphic_contrast_above_limit(qt_cfg, theme, color, ground) -> None:
    """Çerçeve, odak halkası ve birincil düğme METİN DEĞİL: sınır 3:1."""
    palet = formatting.palet(qt_cfg, theme)
    ratio = contrast(palet[color], palet[ground])
    assert ratio >= _GRAPHIC_LIMIT, (
        f"{theme}: {color} / {ground} kontrasti {ratio:.2f}:1, sinir "
        f"{_GRAPHIC_LIMIT}:1"
    )


def test_input_field_border_visible_in_light_theme(qt_cfg) -> None:
    """Açık temada bir denetimin NEREDE olduğunu söyleyen tek şey çerçevesi.

    Ölçüldü: beyaz dolgu (`yuzey`) sayfa zemininden yalnız **1.07:1**
    ayrılıyor, yani dolgu farkı pratikte görünmüyor. O yüzden çerçeve WCAG
    2.1 (1.4.11) bileşen sınırı ölçütüne tabi: 3:1.

    İlk türetilen palet burada DÜŞTÜ (`#c2cad4`, 1.54:1) ve renk testin
    söylediği için koyulaştırıldı — "göze hoş geldi" diye değil.
    """
    palet = formatting.palet(qt_cfg, formatting.THEME_LIGHT)
    assert contrast(palet["yuzey"], palet["zemin"]) < 1.2, (
        "dolgu farki artik gorunur hale gelmis -- bu testin dayanagi degismis"
    )
    ratio = contrast(palet["cerceve"], palet["zemin"])
    assert ratio >= _GRAPHIC_LIMIT, (
        f"acik temada giris alaninin siniri {ratio:.2f}:1, sinir "
        f"{_GRAPHIC_LIMIT}:1 -- operatör alanin nerede bittigini goremez"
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
    palet = formatting.palet(qt_cfg, formatting.THEME_DARK)
    ratio = contrast(palet["cerceve"], palet["zemin"])
    assert ratio == pytest.approx(1.38, abs=0.01), (
        f"devralinan koyu palet oynadi: {ratio:.2f}:1 (kayitli 1.38:1)"
    )
    assert ratio < _GRAPHIC_LIMIT, (
        "koyu paletin siniri artik WCAG olcutunu geciyor -- Q8 yapildiysa "
        "bu testi kaldir, borc kapandi"
    )


def test_both_themes_have_same_color_names(qt_cfg) -> None:
    """Paletler ayrışırsa `qss` bir temada `KeyError` ile düşer.

    Bu test o düşmeyi ayar düzeyinde yakalıyor: pencere açılmadan.
    """
    dark = set(formatting.palet(qt_cfg, formatting.THEME_DARK))
    light = set(formatting.palet(qt_cfg, formatting.THEME_LIGHT))
    assert dark == light, f"eksik: {sorted(dark ^ light)}"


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
    added_later = {"basari", "birincil_yazi"}
    palet = formatting.palet(qt_cfg, formatting.THEME_DARK)
    for name, color in palet.items():
        if name in added_later:
            continue
        assert color in source, (
            f"koyu paletin '{name}' rengi ({color}) ogretme penceresinde YOK -- "
            "palet ya elle degistirildi ya da _BICIM oynadi"
        )


# --- stylesheet üretimi ---------------------------------------------------


def test_qss_takes_colors_from_config(qt_cfg) -> None:
    """Üretilen metinde paletin renkleri geçmeli, gömülü hex OLMAMALI."""
    text = formatting.qss(qt_cfg, formatting.THEME_DARK)
    palet = formatting.palet(qt_cfg, formatting.THEME_DARK)

    assert palet["zemin"] in text
    assert palet["birincil"] in text
    # Açık temanın rengi koyu stylesheet'inde görünmemeli.
    assert formatting.palet(qt_cfg, formatting.THEME_LIGHT)["zemin"] not in text


def test_qss_sets_touch_target_as_min_height(qt_cfg) -> None:
    """Hedef DOLGUYA değil `min-height`e giriyor: dolgu yazı boyutuyla
    oynar, hedefin boyu ise parmağa göre belirlenmiş bir tabandır."""
    target_px = int(settings.get(qt_cfg, "dokunma_hedefi_px"))
    text = formatting.qss(qt_cfg, formatting.THEME_DARK)

    assert f"min-height: {target_px}px" in text
    # Düğme ve giriş alanı: ikisi de dokunulacak hedef.
    assert text.count(f"min-height: {target_px}px") >= 2


def test_touch_target_above_hig_limits(qt_cfg) -> None:
    """48 px bir tercih ve gerekçesi ayarda: 44 px Apple, 48 dp Android,
    aralığın ÜSTÜ alınıyor çünkü eldivenli parmak ölçülmedi."""
    assert int(settings.get(qt_cfg, "dokunma_hedefi_px")) >= 48


def test_unknown_theme_produces_no_qss(qt_cfg) -> None:
    with pytest.raises(ValueError):
        formatting.qss(qt_cfg, "mor")


# --- tema seçimi ----------------------------------------------------------


def test_light_and_dark_pass_through() -> None:
    assert formatting.select_theme(formatting.THEME_DARK, None) == formatting.THEME_DARK
    assert formatting.select_theme(formatting.THEME_LIGHT, True) == formatting.THEME_LIGHT, (
        "acikca istenen tema sistemin tercihine EZDIRILMEMELI"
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
    assert formatting.select_theme(str(settings.get(qt_cfg, "tema")), None) in (
        formatting.THEME_DARK,
        formatting.THEME_LIGHT,
    )


def test_typo_is_not_accepted_silently() -> None:
    """Ayarda `tema: koyyu` yazan biri, panelin neden açık açıldığını
    hiçbir yerde göremezdi."""
    with pytest.raises(ValueError):
        formatting.select_theme("koyyu", None)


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
    ("yazi", "panel"), ("yazi", "panel_baslik"), ("yazi", "yukseltilmis"),
    ("yazi_ikincil", "panel"), ("yazi_ikincil", "panel_baslik"),
    ("yazi_ikincil", "yukseltilmis"), ("yazi_ikincil", "zemin"),
    ("durum_yazi", "bosta"), ("durum_yazi", "calisiyor"),
    ("durum_yazi", "iyi"), ("durum_yazi", "kotu"),
    ("dikkat_ust_yazi", "dikkat"),
    ("iyi_metin", "iyi_zemin"), ("kotu_metin", "kotu_zemin"),
    ("dikkat_metin", "dikkat_zemin"),
    ("iyi_metin", "panel"), ("kotu_metin", "panel"), ("dikkat_metin", "panel"),
    ("iyi_metin", "panel_baslik"), ("kotu_metin", "panel_baslik"),
    ("bant_yazi", "bant"), ("bant_ikincil", "bant"),
    ("vurgu_yazi", "vurgu"), ("vurgu_yazi", "vurgu_koyu"),
    ("kamera_yazi", "kamera_baslik"), ("kamera_yazi", "kamera"),
    # Alt gezinti ve üst banttaki alarm sayaçları / büyük ölçü değerleri
    ("vurgu_metin", "panel"), ("vurgu_metin", "bant"), ("secili_yazi", "secili_zemin"),
    ("kotu_metin", "bant"), ("dikkat_metin", "bant"), ("yazi_ikincil", "bant"),
    ("yazi", "yukseltilmis"),
]


def test_hmi_both_themes_have_same_color_names(hmi_cfg) -> None:
    light = set(formatting.hmi_palet(hmi_cfg, formatting.THEME_LIGHT))
    dark = set(formatting.hmi_palet(hmi_cfg, formatting.THEME_DARK))
    assert light == dark, f"temalar ayrisiyor: {sorted(light ^ dark)}"


@pytest.mark.parametrize("theme", [formatting.THEME_LIGHT, formatting.THEME_DARK])
@pytest.mark.parametrize("text_ink,ground", _HMI_TEXT_PAIRS)
def test_hmi_text_contrast_above_aa_limit(hmi_cfg, theme, text_ink, ground) -> None:
    palet = formatting.hmi_palet(hmi_cfg, theme)
    ratio = contrast(palet[text_ink], palet[ground])
    assert ratio >= _AA_LIMIT, f"{theme} {text_ink}/{ground}: {ratio:.2f}:1"


@pytest.mark.parametrize("theme", [formatting.THEME_LIGHT, formatting.THEME_DARK])
@pytest.mark.parametrize("ground", ["yukseltilmis", "panel", "zemin"])
def test_hmi_button_border_above_graphic_limit(hmi_cfg, theme, ground) -> None:
    """Parmakla basılan yerin sınırı: WCAG 1.4.11 (3:1). Panel çizgileri
    BİLEREK soluk (`cizgi`, `cizgi_ince`) — o ayrım dekoratif, tuş değil;
    ölçüldü: 1.68:1 ve test onları istemiyor."""
    palet = formatting.hmi_palet(hmi_cfg, theme)
    assert contrast(palet["kontrol_cizgi"], palet[ground]) >= _GRAPHIC_LIMIT


def test_hmi_qss_requests_only_configured_font_weights(hmi_cfg) -> None:
    """Qt olmayan bir ağırlık istenirse SESSİZCE en yakınına düşer (ölçüldü:
    IBM Plex Mono 600 yok, Qt 500 verdi). `ui/fonts.py` açılışta ayardaki
    ağırlıkları doğrular; bu test stil dosyasının onların dışına çıkmadığını
    doğrular, yani ikisi birlikte boşluksuz."""
    import re

    font_cfg = settings.get(hmi_cfg, "yazi")
    allowed = {
        int(a) for items_list in settings.get(font_cfg, "agirliklar").values() for a in items_list
    }
    text = formatting.hmi_qss(hmi_cfg, formatting.THEME_DARK)
    requested = {int(a) for a in re.findall(r"font-weight:\s*(\d+)", text)}
    assert requested, "stil dosyasi hic agirlik istemiyor"
    assert requested <= allowed, f"ayarda olmayan agirlik: {sorted(requested - allowed)}"
    # Yalnız ayardaki iki aile adı kullanılıyor.
    families = set(re.findall(r'font-family:\s*"([^"]+)"', text))
    assert families == {str(settings.get(font_cfg, "ana")), str(settings.get(font_cfg, "teknik"))}


def test_hmi_qss_built_for_both_themes_with_config_colors(hmi_cfg) -> None:
    for theme in (formatting.THEME_LIGHT, formatting.THEME_DARK):
        palet = formatting.hmi_palet(hmi_cfg, theme)
        text = formatting.hmi_qss(hmi_cfg, theme)
        assert palet["panel"] in text and palet["kotu"] in text
    # Açık temanın paneli koyu stil dosyasında görünmemeli.
    assert formatting.hmi_palet(hmi_cfg, formatting.THEME_LIGHT)["panel"] not in formatting.hmi_qss(
        hmi_cfg, formatting.THEME_DARK
    )


def test_hmi_buttons_above_touch_target(hmi_cfg, qt_cfg) -> None:
    assert int(settings.get(hmi_cfg, "olcu.dugme_px")) >= int(
        settings.get(qt_cfg, "dokunma_hedefi_px")
    )
