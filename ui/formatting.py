"""Qt panelinin BİÇİMİ: stylesheet ayardan ÜRETİLİR — bu dosya Qt tanımaz.

`ui/form.py`'nin ayrımının aynısı (`ui/__init__.py`): karar veren
mantık PySide6 yüklü olmadan import edilebilir, dolayısıyla testleri pencere
açmadan koşar. Buradaki "karar" renk değil, renk SEÇİMİ: hangi tema geçerli,
hangi palet kullanılıyor, kaydedilmiş pencere yerleşimi hâlâ ekranda mı.

NEDEN ÜRETİLİYOR, NEDEN DÜZ METİN DEĞİL. Bugün öğretme penceresinde
stylesheet gömülü bir metin (`ui/teaching_window.py`, `_STYLE_SHEET`) ve
içinde on iki hex değer var. docs/CODING_RULES.md'nin "kodda sabit sayı olmaz" kuralı
renkler için de geçerli: operatörün atölyesinde okunmayan bir renk, ayar
dosyasından değiştirilebilir olmalı. İkinci kazanç tema: aynı stylesheet iki
paletle üretilince açık/koyu tek kod yolundan çıkıyor.

ÖĞRETME PENCERESİNİN `_STYLE_SHEET`'İ BU TURDA TAŞINMIYOR. 1306 satır ve 79 Qt
testinin altında duruyor; taşımanın dürüst kabul ölçütü önce/sonra ekran
görüntüsüdür ve o ayrı bir işin konusu (Faz 19 Q8). Ama paletin KAYNAĞI
burası oldu: `operator.qt.colors.dark`, o dosyadan çıkarılmış on iki
değerdir — seçilmiş değil. İki tema ayrışmasın diye Q8 onu bu üretece bağlar.
"""

from __future__ import annotations

from typing import Any, Mapping, Optional, Sequence

from common import settings

THEME_DARK = "dark"
THEME_LIGHT = "light"
THEME_SYSTEM = "system"

# Sistemin tercihi sorulamadığında düşülecek tema. KOYU, çünkü hücrenin
# aydınlatması kontrollü (PROJE.md §8: parlaklık ölçülüyor ve dedektörün
# eşikleri ona göre) ve operatörün karşısındaki parlak bir ekran hem kameraya
# yansır hem gözü karartır. Açık tema panelin aydınlık bir atölyede ya da
# projeksiyonda okunması gereken durum için var; varsayılan değil.
THEME_FALLBACK = THEME_DARK

_THEMES = (THEME_DARK, THEME_LIGHT)


def select_theme(requested: str, system_is_dark: Optional[bool]) -> str:
    """Ayardaki tercihi GEÇERLİ bir tema adına çevirir.

    `sistem_koyu` üç değerli ve üçüncüsü şart: `True` koyu, `False` açık,
    `None` **sorulamadı**. Qt'de bu gerçekten olur — `colorScheme()`
    platforma göre `Unknown` döner ve o zaman tahmin etmek yerine
    belgelenmiş yedeğe düşülür (`TEMA_YEDEGI`).

    ÇÖZÜCÜ SAF olduğu için Qt'siz sınanır: pencerenin yaptığı tek şey
    `QGuiApplication.styleHints().colorScheme()` sonucunu buraya vermektir.
    Karar burada olmasaydı "sistem koyu mu" sorusunun cevabı pencere
    açılmadan test edilemezdi.

    Tanınmayan tema adı SESSİZCE kabul edilmez: ayarda `tema: koyyu` yazan
    biri, panelin neden açık açıldığını hiçbir yerde göremezdi.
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
    """Temanın renk sözlüğü. Tema adı önce `tema_sec`ten geçmiş olmalı."""
    if theme not in _THEMES:
        raise ValueError(f"unresolved theme: {theme!r}")
    return {
        str(name): str(value)
        for name, value in settings.get(qt_cfg, f"colors.{theme}").items()
    }


def qss(qt_cfg: Mapping[str, Any], theme: str) -> str:
    """Qt stylesheet'ini ayardan üretir.

    DOKUNMA HEDEFİ DÜĞMEYE VE GİRİŞE `min-height` OLARAK GİRİYOR, dolguya
    değil: dolgu yazı boyutuna göre büyüyüp küçülür, hedefin boyu ise
    operatörün parmağına göre belirlenmiş bir TABANDIR
    (`operator.qt.touch_target_px`, 48 px ve gerekçesi ayarda).

    `QPushButton#primary` ile `#warning` ayrımı öğretme penceresinden geliyor
    ve orada yazılı gerekçesiyle korunuyor: geri alınamaz bir işlemin düğmesi
    birincil MAVİ olamaz, çünkü mavi bu arayüzde "istenen yol" demek.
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


#: Makine durumu / hüküm tonu -> (zemin rengi, üstündeki yazı rengi) anahtarları.
#: Ton adları `ui/inspection_view.py`'de üretilir; burada yalnız boyanır.
TONES = {
    "idle": ("idle", "on_status"),
    "running": ("running", "on_status"),
    "good": ("good", "on_status"),
    "bad": ("bad", "on_status"),
    "caution": ("caution", "on_caution"),
}


def hmi_palette(hmi_cfg: Mapping[str, Any], theme: str) -> dict[str, str]:
    """Endüstriyel panel paletinin bir teması (`operator.hmi.colors.<tema>`)."""
    if theme not in _THEMES:
        raise ValueError(f"unresolved theme: {theme!r}")
    return {
        str(name): str(value)
        for name, value in settings.get(hmi_cfg, f"colors.{theme}").items()
    }


def hmi_qss(hmi_cfg: Mapping[str, Any], theme: str) -> str:
    """Denetim penceresinin stil dosyası — `operator.hmi` ayarından üretilir.

    Nesne adları (`#bar`, `#panel`, `#key` ...) pencerenin kurduğu
    parçalarla birebir eşleşir; ton seçimleri dinamik `ton` özelliğiyle
    yapılır (`[tone="bad"]`), böylece renk kararı kodda değil burada durur.

    YAZI AĞIRLIKLARI YALNIZ AYARDAKİLER: ana aile 400/500/600, teknik aile
    400/500. Burada başka bir ağırlık istenirse `ui/fonts.py` onu
    doğrulamaz ve Qt sessizce en yakınına düşer; testi
    (`tests/test_formatting.py`) bunu yakalar.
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
        # --- üst bant: açık temada açık gri, koyu temada koyu; mesaj alanı bandın içinde ---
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
        # --- mesaj alanı: bandın ortasında, ayrı şerit değil ---
        f"QFrame#message {{ background: {r['raised']}; border: 1px solid {r['line']}; border-radius: {corner}px; }}",
        f'QFrame#message[tone="bad"] {{ background: {r["bad_ground"]}; border-color: {r["bad"]}; }}',
        f'QFrame#message[tone="caution"] {{ background: {r["caution_ground"]}; border-color: {r["caution"]}; }}',
        f"QFrame#message QLabel#messageText {{ color: {r['text']}; font-size: {heading_px('title')}px; }}",
        f'QFrame#message[tone="bad"] QLabel#messageText {{ color: {r["bad_text"]}; font-weight: 500; }}',
        f'QFrame#message[tone="caution"] QLabel#messageText {{ color: {r["caution_text"]}; font-weight: 500; }}',
        # --- alarm sayaçları (üst bant) ---
        f"QPushButton#alarmCounter {{ background: transparent; border: 0; padding: 0 6px; min-width: 46px;"
        f" font-size: {heading_px('value')}px; font-weight: 500; color: {r['accent_text']}; }}",
        f'QPushButton#alarmCounter[tone="bad"] {{ color: {r["bad_text"]}; }}',
        f'QPushButton#alarmCounter[tone="caution"] {{ color: {r["caution_text"]}; }}',
        f'QPushButton#alarmCounter[empty="true"] {{ color: {r["bar_secondary"]}; }}',
        f"QPushButton#alarmCounter:hover {{ background: {r['panel_header']}; }}",
        # --- paneller: yüzey tonu + ince çizgi, köşe neredeyse keskin ---
        f"QFrame#panel {{ background: {r['panel']}; border: 1px solid {r['line_thin']}; border-top: {line_px}px solid {r['accent']}; border-radius: {corner}px; }}",
        f"QFrame#panelTitle {{ background: transparent; border: 0; border-bottom: 1px solid {r['line_thin']}; }}",
        f"QFrame#panelTitle QLabel {{ color: {r['text']}; font-size: {heading_px('body')}px; font-weight: 600; }}",
        f"QFrame#panelTitle QLabel#panelMeta {{ font-size: {heading_px('small')}px; font-weight: 400; }}",
        f"QFrame#cameraPanel {{ background: {r['camera']}; border: 1px solid {r['camera_header']}; border-top: {line_px}px solid {r['accent']}; border-radius: {corner}px; }}",
        f"QFrame#cameraTitle {{ background: {r['camera_header']}; border: 0; }}",
        f"QFrame#cameraTitle QLabel {{ color: {r['camera_text']}; font-size: {heading_px('title')}px; font-weight: 600; }}",
        f"QFrame#cameraTitle QLabel#panelMeta {{ font-size: {heading_px('small')}px; font-weight: 400; }}",
        # --- kalite sonucu: KÜÇÜK rozet. Büyük durum bantta (üstte) zaten var;
        # aynı büyüklükte ikinci bir kutu aynı bilgiyi tekrar ediyordu. ---
        f"QLabel#verdictBadge {{ background: {r['panel_header']}; color: {r['text_secondary']}; border-radius: {corner}px;"
        f" padding: 5px 12px; font-size: {heading_px('value')}px; font-weight: 600; }}",
        f'QLabel#verdictBadge[tone="good"] {{ background: {r["good"]}; color: {r["on_status"]}; }}',
        f'QLabel#verdictBadge[tone="bad"] {{ background: {r["bad"]}; color: {r["on_status"]}; }}',
        f'QLabel#verdictBadge[tone="caution"] {{ background: {r["caution"]}; color: {r["on_caution"]}; }}',
        f"QLabel#description {{ color: {r['text_secondary']}; }}",
        # --- büyük ölçü değerleri: mono, mavi, yanında küçük birim ---
        f"QLabel#metricLabel {{ color: {r['text_secondary']}; font-size: {heading_px('small')}px; font-weight: 500; }}",
        f"QLabel#largeValue {{ color: {r['accent_text']}; font-size: {heading_px('large')}px; font-weight: 500; }}",
        f"QLabel#unit {{ color: {r['text_secondary']}; font-size: {heading_px('small')}px; }}",
        # --- kusur satırları: numara rozeti kadrajdaki rozetle aynı sayı ---
        f"QFrame#defectRow {{ border: 0; border-top: 1px solid {r['line_thin']}; background: transparent; }}",
        f"QLabel#numberBadge {{ background: {r['bad']}; color: {r['on_status']}; border-radius: {corner}px;"
        f" font-size: {heading_px('small')}px; font-weight: 500; }}",
        # --- delik tablosu: dikey çizgi yok, satır ayırıcı ince ---
        f"QTableWidget#holeTable, QTableWidget#eventTable {{ background: {r['panel']}; border: 0; font-size: {heading_px('title')}px; }}",
        f"QTableWidget#holeTable::item, QTableWidget#eventTable::item {{ border: 0; border-bottom: 1px solid {r['line_thin']}; padding: 0 8px; }}",
        f"QHeaderView::section {{ background: {r['panel']}; color: {r['text_secondary']}; border: 0;"
        f" border-bottom: 1px solid {r['line']}; padding: 0 8px; height: {table_header}px;"
        f" font-size: {heading_px('small')}px; font-weight: 600; }}",
        # --- sayfanın altındaki sayaç şeridi ---
        f"QFrame#counterStrip {{ background: {r['panel']}; border: 0; border-top: 1px solid {r['line']}; }}",
        f"QLabel#counterLabel {{ color: {r['text_secondary']}; font-size: {heading_px('small')}px; font-weight: 500; }}",
        f"QLabel#counterValue {{ font-size: {heading_px('value')}px; font-weight: 500; }}",
        f'QLabel#counterValue[tone="good"] {{ color: {r["good_text"]}; }}',
        f'QLabel#counterValue[tone="bad"] {{ color: {r["bad_text"]}; }}',
        f'QLabel#counterValue[tone="caution"] {{ color: {r["caution_text"]}; }}',
        f"QFrame#separator {{ background: {r['line_thin']}; }}",
        # --- alt gezinti: ikon + etiket; seçili olan açık mavi zeminli, mavi alt çizgili ---
        f"QFrame#nav {{ background: {r['bar']}; border: 0; border-top: 1px solid {r['bar_separator']}; }}",
        f"QToolButton#navKey {{ background: transparent; border: 0; border-bottom: 3px solid transparent;"
        f" color: {r['text_secondary']}; font-size: {heading_px('small')}px; font-weight: 500; padding: 6px 12px 4px 12px; }}",
        f"QToolButton#navKey:hover {{ background: {r['panel_header']}; }}",
        f"QToolButton#navKey:checked {{ background: {r['selected_ground']}; color: {r['selected_text']};"
        f" border-bottom: 3px solid {r['accent']}; font-weight: 600; }}",
        # --- tuşlar: düz yüz, alt kenar biraz kalın (basılı tuş hissi), gradient yok.
        # Çerçeve `kontrol_cizgi`: parmakla basılan yerin sınırı WCAG 1.4.11'in
        # 3:1'ini geçmeli (panel çizgileri bilerek soluk, tuş değil). ---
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
    """Kaydedilmiş pencere yerleşimi hâlâ bir ekranın üstünde mi.

    KAYBOLMUŞ MONİTÖRE KARŞI. Operatör paneli ikinci bir ekranda açıp
    kapatırsa, o ekran sökülünce kaydedilmiş konum artık var olmayan bir
    koordinatı gösterir ve pencere görünmeyen bir yerde açılır: operatör
    için program "açılmadı" demektir, oysa koşuyordur.

    ÖLÇÜT KESİŞİM, İÇERME DEĞİL: pencereyi ekranlar arasına yaymak meşru bir
    kullanım ve bunu geçersiz saymak kaydedilmiş yerleşimi boşuna atardı.
    Kesişimin BOŞ olmaması yeterli — pencerenin bir köşesi görünüyorsa
    operatör onu tutup çekebilir.

    Dikdörtgenler `(x, y, genislik, yukseklik)`. Qt'nin `QRect`'i de bu
    dörtlüyü verir (`getRect()`), ama bu dosya onu TANIMAZ: tip sızdırmak,
    çözücüyü Qt'siz sınanamaz hâle getirirdi.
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
