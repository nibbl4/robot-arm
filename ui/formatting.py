"""Qt panelinin BİÇİMİ: stylesheet ayardan ÜRETİLİR — bu dosya Qt tanımaz.

`ui/form.py`'nin ayrımının aynısı (`ui/__init__.py`): karar veren
mantık PySide6 yüklü olmadan import edilebilir, dolayısıyla testleri pencere
açmadan koşar. Buradaki "karar" renk değil, renk SEÇİMİ: hangi tema geçerli,
hangi palet kullanılıyor, kaydedilmiş pencere yerleşimi hâlâ ekranda mı.

NEDEN ÜRETİLİYOR, NEDEN DÜZ METİN DEĞİL. Bugün öğretme penceresinde
stylesheet gömülü bir metin (`ui/teaching_window.py`, `_BICIM`) ve
içinde on iki hex değer var. docs/CODING_RULES.md'nin "kodda sabit sayı olmaz" kuralı
renkler için de geçerli: operatörün atölyesinde okunmayan bir renk, ayar
dosyasından değiştirilebilir olmalı. İkinci kazanç tema: aynı stylesheet iki
paletle üretilince açık/koyu tek kod yolundan çıkıyor.

ÖĞRETME PENCERESİNİN `_BICIM`'İ BU TURDA TAŞINMIYOR. 1306 satır ve 79 Qt
testinin altında duruyor; taşımanın dürüst kabul ölçütü önce/sonra ekran
görüntüsüdür ve o ayrı bir işin konusu (Faz 19 Q8). Ama paletin KAYNAĞI
burası oldu: `operator.qt.renkler.koyu`, o dosyadan çıkarılmış on iki
değerdir — seçilmiş değil. İki tema ayrışmasın diye Q8 onu bu üretece bağlar.
"""

from __future__ import annotations

from typing import Any, Mapping, Optional, Sequence

from common import settings

THEME_DARK = "koyu"
THEME_LIGHT = "acik"
THEME_SYSTEM = "sistem"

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
            f"bilinmeyen tema: {requested!r} — beklenen: "
            f"{THEME_DARK}, {THEME_LIGHT}, {THEME_SYSTEM}"
        )
    if system_is_dark is None:
        return THEME_FALLBACK
    return THEME_DARK if system_is_dark else THEME_LIGHT


def palet(qt_cfg: Mapping[str, Any], theme: str) -> dict[str, str]:
    """Temanın renk sözlüğü. Tema adı önce `tema_sec`ten geçmiş olmalı."""
    if theme not in _THEMES:
        raise ValueError(f"cozulmemis tema: {theme!r}")
    return {
        str(name): str(value)
        for name, value in settings.get(qt_cfg, f"renkler.{theme}").items()
    }


def qss(qt_cfg: Mapping[str, Any], theme: str) -> str:
    """Qt stylesheet'ini ayardan üretir.

    DOKUNMA HEDEFİ DÜĞMEYE VE GİRİŞE `min-height` OLARAK GİRİYOR, dolguya
    değil: dolgu yazı boyutuna göre büyüyüp küçülür, hedefin boyu ise
    operatörün parmağına göre belirlenmiş bir TABANDIR
    (`operator.qt.dokunma_hedefi_px`, 48 px ve gerekçesi ayarda).

    `QPushButton#birincil` ile `#uyari` ayrımı öğretme penceresinden geliyor
    ve orada yazılı gerekçesiyle korunuyor: geri alınamaz bir işlemin düğmesi
    birincil MAVİ olamaz, çünkü mavi bu arayüzde "istenen yol" demek.
    """
    r = palet(qt_cfg, theme)
    target_px = int(settings.get(qt_cfg, "dokunma_hedefi_px"))
    font_px = int(settings.get(qt_cfg, "yazi_boyutu_px"))
    title_px = int(settings.get(qt_cfg, "baslik_boyutu_px"))
    padding = [int(count) for count in settings.get(qt_cfg, "dugme_dolgusu_px")]
    input_px = int(settings.get(qt_cfg, "giris_dolgusu_px"))
    radius_px = int(settings.get(qt_cfg, "kenar_yaricapi_px"))

    return "\n".join(
        [
            f"QWidget {{ background: {r['zemin']}; color: {r['yazi']};"
            f" font-size: {font_px}px; }}",
            f"QLabel#baslik {{ font-size: {title_px}px; font-weight: 600; }}",
            f"QLabel#aciklama {{ color: {r['yazi_ikincil']}; }}",
            f"QLabel#uyari {{ color: {r['uyari']}; }}",
            f"QLabel#hata {{ color: {r['hata']}; }}",
            f"QLabel#basari {{ color: {r['basari']}; }}",
            f"QGroupBox {{ border: 1px solid {r['cerceve']};"
            f" border-radius: {radius_px + 2}px; margin-top: 12px; padding: 12px; }}",
            f"QGroupBox::title {{ subcontrol-origin: margin; left: 10px;"
            f" color: {r['yazi_ikincil']}; }}",
            f"QLineEdit, QComboBox {{ background: {r['yuzey']};"
            f" border: 1px solid {r['cerceve']}; border-radius: {radius_px}px;"
            f" padding: {input_px}px; min-height: {target_px}px; }}",
            f"QLineEdit:focus, QComboBox:focus {{ border-color: {r['odak']}; }}",
            f"QPushButton {{ background: {r['yuzey_yukseltilmis']};"
            f" border: 1px solid {r['cerceve']}; border-radius: {radius_px}px;"
            f" padding: {padding[0]}px {padding[1]}px; min-height: {target_px}px; }}",
            f"QPushButton:hover {{ background: {r['yuzey_vurgulu']}; }}",
            f"QPushButton#birincil {{ background: {r['birincil']};"
            f" border-color: {r['birincil']}; color: {r['birincil_yazi']};"
            f" font-weight: 600; }}",
            f"QPushButton#birincil:disabled {{ background: {r['cerceve']};"
            f" color: {r['yazi_soluk']}; border-color: {r['cerceve']}; }}",
            f"QPushButton#uyari {{ border-color: {r['uyari']}; color: {r['uyari']}; }}",
            f"QTableWidget {{ background: {r['yuzey']};"
            f" gridline-color: {r['cerceve']}; }}",
            f"QHeaderView::section {{ background: {r['yuzey_yukseltilmis']};"
            f" border: 0; padding: {input_px}px; }}",
            f"QProgressBar {{ border: 1px solid {r['cerceve']};"
            f" border-radius: {radius_px}px; height: 22px; text-align: center; }}",
            f"QProgressBar::chunk {{ background: {r['birincil']}; }}",
        ]
    )


#: Makine durumu / hüküm tonu -> (zemin rengi, üstündeki yazı rengi) anahtarları.
#: Ton adları `ui/inspection_view.py`'de üretilir; burada yalnız boyanır.
TONES = {
    "bosta": ("bosta", "durum_yazi"),
    "calisiyor": ("calisiyor", "durum_yazi"),
    "iyi": ("iyi", "durum_yazi"),
    "kotu": ("kotu", "durum_yazi"),
    "dikkat": ("dikkat", "dikkat_ust_yazi"),
}


def hmi_palet(hmi_cfg: Mapping[str, Any], theme: str) -> dict[str, str]:
    """Endüstriyel panel paletinin bir teması (`operator.hmi.renkler.<tema>`)."""
    if theme not in _THEMES:
        raise ValueError(f"cozulmemis tema: {theme!r}")
    return {
        str(name): str(value)
        for name, value in settings.get(hmi_cfg, f"renkler.{theme}").items()
    }


def hmi_qss(hmi_cfg: Mapping[str, Any], theme: str) -> str:
    """Denetim penceresinin stil dosyası — `operator.hmi` ayarından üretilir.

    Nesne adları (`#bant`, `#panel`, `#tus` ...) pencerenin kurduğu
    parçalarla birebir eşleşir; ton seçimleri dinamik `ton` özelliğiyle
    yapılır (`[ton="kotu"]`), böylece renk kararı kodda değil burada durur.

    YAZI AĞIRLIKLARI YALNIZ AYARDAKİLER: ana aile 400/500/600, teknik aile
    400/500. Burada başka bir ağırlık istenirse `ui/fonts.py` onu
    doğrulamaz ve Qt sessizce en yakınına düşer; testi
    (`tests/test_formatting.py`) bunu yakalar.
    """
    r = hmi_palet(hmi_cfg, theme)
    font_cfg = settings.get(hmi_cfg, "yazi")
    main_font = str(settings.get(font_cfg, "ana"))
    technical_font = str(settings.get(font_cfg, "teknik"))

    def heading_px(name: str) -> int:
        return int(settings.get(font_cfg, f"boyut_px.{name}"))

    corner = int(settings.get(hmi_cfg, "olcu.kose_px"))
    table_header = int(settings.get(hmi_cfg, "olcu.panel_baslik_px")) - 4
    line_px = int(settings.get(hmi_cfg, "olcu.panel_cizgi_px"))

    rules = [
        f'* {{ font-family: "{main_font}"; font-size: {heading_px("govde")}px; color: {r["yazi"]}; }}',
        f'*[mono="true"] {{ font-family: "{technical_font}"; }}',
        f"QWidget#hmi {{ background: {r['zemin']}; }}",
        # --- üst bant: açık temada açık gri, koyu temada koyu; mesaj alanı bandın içinde ---
        f"QFrame#bant {{ background: {r['bant']}; border-bottom: 1px solid {r['bant_ayirici']}; }}",
        f"QFrame#bant QLabel {{ color: {r['bant_yazi']}; }}",
        f"QFrame#bant QLabel#bantBaslik {{ font-size: {heading_px('govde')}px; font-weight: 600; }}",
        f"QFrame#bant QLabel#bantIkincil {{ color: {r['bant_ikincil']}; font-size: {heading_px('kucuk')}px; }}",
        f"QFrame#bant QLabel#bantDeger {{ font-weight: 500; }}",
        f"QFrame#bantAyirici {{ background: {r['bant_ayirici']}; }}",
    ]
    for tone, (ground, text_ink) in TONES.items():
        rules += [
            f'QFrame#durumAlani[ton="{tone}"] {{ background: {r[ground]}; }}',
            f'QFrame#durumAlani[ton="{tone}"] QLabel {{ color: {r[text_ink]}; }}',
        ]
    rules += [
        f"QFrame#durumAlani QLabel#durumKelime {{ font-size: {heading_px('durum')}px; font-weight: 600; }}",
        f"QFrame#durumAlani QLabel#durumAlt {{ font-size: {heading_px('kucuk')}px; }}",
        # --- mesaj alanı: bandın ortasında, ayrı şerit değil ---
        f"QFrame#mesaj {{ background: {r['yukseltilmis']}; border: 1px solid {r['cizgi']}; border-radius: {corner}px; }}",
        f'QFrame#mesaj[ton="kotu"] {{ background: {r["kotu_zemin"]}; border-color: {r["kotu"]}; }}',
        f'QFrame#mesaj[ton="dikkat"] {{ background: {r["dikkat_zemin"]}; border-color: {r["dikkat"]}; }}',
        f"QFrame#mesaj QLabel#mesajMetin {{ color: {r['yazi']}; font-size: {heading_px('baslik')}px; }}",
        f'QFrame#mesaj[ton="kotu"] QLabel#mesajMetin {{ color: {r["kotu_metin"]}; font-weight: 500; }}',
        f'QFrame#mesaj[ton="dikkat"] QLabel#mesajMetin {{ color: {r["dikkat_metin"]}; font-weight: 500; }}',
        # --- alarm sayaçları (üst bant) ---
        f"QPushButton#alarmSayac {{ background: transparent; border: 0; padding: 0 6px; min-width: 46px;"
        f" font-size: {heading_px('deger')}px; font-weight: 500; color: {r['vurgu_metin']}; }}",
        f'QPushButton#alarmSayac[ton="kotu"] {{ color: {r["kotu_metin"]}; }}',
        f'QPushButton#alarmSayac[ton="dikkat"] {{ color: {r["dikkat_metin"]}; }}',
        f'QPushButton#alarmSayac[bos="true"] {{ color: {r["bant_ikincil"]}; }}',
        f"QPushButton#alarmSayac:hover {{ background: {r['panel_baslik']}; }}",
        # --- paneller: yüzey tonu + ince çizgi, köşe neredeyse keskin ---
        f"QFrame#panel {{ background: {r['panel']}; border: 1px solid {r['cizgi_ince']}; border-top: {line_px}px solid {r['vurgu']}; border-radius: {corner}px; }}",
        f"QFrame#panelBaslik {{ background: transparent; border: 0; border-bottom: 1px solid {r['cizgi_ince']}; }}",
        f"QFrame#panelBaslik QLabel {{ color: {r['yazi']}; font-size: {heading_px('govde')}px; font-weight: 600; }}",
        f"QFrame#panelBaslik QLabel#panelMeta {{ font-size: {heading_px('kucuk')}px; font-weight: 400; }}",
        f"QFrame#kameraPanel {{ background: {r['kamera']}; border: 1px solid {r['kamera_baslik']}; border-top: {line_px}px solid {r['vurgu']}; border-radius: {corner}px; }}",
        f"QFrame#kameraBaslik {{ background: {r['kamera_baslik']}; border: 0; }}",
        f"QFrame#kameraBaslik QLabel {{ color: {r['kamera_yazi']}; font-size: {heading_px('baslik')}px; font-weight: 600; }}",
        f"QFrame#kameraBaslik QLabel#panelMeta {{ font-size: {heading_px('kucuk')}px; font-weight: 400; }}",
        # --- kalite sonucu: KÜÇÜK rozet. Büyük durum bantta (üstte) zaten var;
        # aynı büyüklükte ikinci bir kutu aynı bilgiyi tekrar ediyordu. ---
        f"QLabel#hukumRozet {{ background: {r['panel_baslik']}; color: {r['yazi_ikincil']}; border-radius: {corner}px;"
        f" padding: 5px 12px; font-size: {heading_px('deger')}px; font-weight: 600; }}",
        f'QLabel#hukumRozet[ton="iyi"] {{ background: {r["iyi"]}; color: {r["durum_yazi"]}; }}',
        f'QLabel#hukumRozet[ton="kotu"] {{ background: {r["kotu"]}; color: {r["durum_yazi"]}; }}',
        f'QLabel#hukumRozet[ton="dikkat"] {{ background: {r["dikkat"]}; color: {r["dikkat_ust_yazi"]}; }}',
        f"QLabel#aciklama {{ color: {r['yazi_ikincil']}; }}",
        # --- büyük ölçü değerleri: mono, mavi, yanında küçük birim ---
        f"QLabel#olcuEtiket {{ color: {r['yazi_ikincil']}; font-size: {heading_px('kucuk')}px; font-weight: 500; }}",
        f"QLabel#buyukDeger {{ color: {r['vurgu_metin']}; font-size: {heading_px('buyuk')}px; font-weight: 500; }}",
        f"QLabel#birim {{ color: {r['yazi_ikincil']}; font-size: {heading_px('kucuk')}px; }}",
        # --- kusur satırları: numara rozeti kadrajdaki rozetle aynı sayı ---
        f"QFrame#kusurSatiri {{ border: 0; border-top: 1px solid {r['cizgi_ince']}; background: transparent; }}",
        f"QLabel#noRozet {{ background: {r['kotu']}; color: {r['durum_yazi']}; border-radius: {corner}px;"
        f" font-size: {heading_px('kucuk')}px; font-weight: 500; }}",
        # --- delik tablosu: dikey çizgi yok, satır ayırıcı ince ---
        f"QTableWidget#delikTablosu, QTableWidget#olayTablosu {{ background: {r['panel']}; border: 0; font-size: {heading_px('baslik')}px; }}",
        f"QTableWidget#delikTablosu::item, QTableWidget#olayTablosu::item {{ border: 0; border-bottom: 1px solid {r['cizgi_ince']}; padding: 0 8px; }}",
        f"QHeaderView::section {{ background: {r['panel']}; color: {r['yazi_ikincil']}; border: 0;"
        f" border-bottom: 1px solid {r['cizgi']}; padding: 0 8px; height: {table_header}px;"
        f" font-size: {heading_px('kucuk')}px; font-weight: 600; }}",
        # --- sayfanın altındaki sayaç şeridi ---
        f"QFrame#sayacSeridi {{ background: {r['panel']}; border: 0; border-top: 1px solid {r['cizgi']}; }}",
        f"QLabel#sayacEtiket {{ color: {r['yazi_ikincil']}; font-size: {heading_px('kucuk')}px; font-weight: 500; }}",
        f"QLabel#sayacDeger {{ font-size: {heading_px('deger')}px; font-weight: 500; }}",
        f'QLabel#sayacDeger[ton="iyi"] {{ color: {r["iyi_metin"]}; }}',
        f'QLabel#sayacDeger[ton="kotu"] {{ color: {r["kotu_metin"]}; }}',
        f'QLabel#sayacDeger[ton="dikkat"] {{ color: {r["dikkat_metin"]}; }}',
        f"QFrame#ayirici {{ background: {r['cizgi_ince']}; }}",
        # --- alt gezinti: ikon + etiket; seçili olan açık mavi zeminli, mavi alt çizgili ---
        f"QFrame#gezinti {{ background: {r['bant']}; border: 0; border-top: 1px solid {r['bant_ayirici']}; }}",
        f"QToolButton#gezintiTus {{ background: transparent; border: 0; border-bottom: 3px solid transparent;"
        f" color: {r['yazi_ikincil']}; font-size: {heading_px('kucuk')}px; font-weight: 500; padding: 6px 12px 4px 12px; }}",
        f"QToolButton#gezintiTus:hover {{ background: {r['panel_baslik']}; }}",
        f"QToolButton#gezintiTus:checked {{ background: {r['secili_zemin']}; color: {r['secili_yazi']};"
        f" border-bottom: 3px solid {r['vurgu']}; font-weight: 600; }}",
        # --- tuşlar: düz yüz, alt kenar biraz kalın (basılı tuş hissi), gradient yok.
        # Çerçeve `kontrol_cizgi`: parmakla basılan yerin sınırı WCAG 1.4.11'in
        # 3:1'ini geçmeli (panel çizgileri bilerek soluk, tuş değil). ---
        f"QPushButton#tus {{ background: {r['yukseltilmis']}; color: {r['yazi']}; border: 1px solid {r['kontrol_cizgi']};"
        f" border-bottom: 2px solid {r['kontrol_cizgi']}; border-radius: {corner}px; padding: 0 20px;"
        f" font-size: {heading_px('dugme')}px; font-weight: 500; }}",
        f"QPushButton#tus:hover {{ border-color: {r['yazi_ikincil']}; }}",
        f"QPushButton#tus:pressed {{ background: {r['panel_baslik']}; border-bottom-width: 1px; border-top-width: 2px; }}",
        f"QPushButton#tusBirincil {{ background: {r['vurgu']}; color: {r['vurgu_yazi']}; border: 1px solid {r['vurgu_koyu']};"
        f" border-bottom: 2px solid {r['vurgu_koyu']}; border-radius: {corner}px; padding: 0 24px;"
        f" font-size: {heading_px('dugme')}px; font-weight: 600; }}",
        f"QPushButton#tusBirincil:pressed {{ background: {r['vurgu_koyu']}; border-bottom-width: 1px; border-top-width: 2px; }}",
        f"QPushButton#tus:disabled, QPushButton#tusBirincil:disabled {{ background: {r['panel']}; color: {r['yazi_soluk']};"
        f" border: 1px solid {r['cizgi_ince']}; }}",
        f"QLabel#simEtiket {{ color: {r['yazi_ikincil']}; font-size: {heading_px('kucuk')}px; font-weight: 600; }}",
        f"QComboBox#simSecici {{ background: {r['yukseltilmis']}; border: 1px solid {r['kontrol_cizgi']}; border-radius: {corner}px;"
        f" padding: 0 10px; color: {r['yazi']}; }}",
        f"QComboBox#simSecici::drop-down {{ border: 0; width: 26px; }}",
        f"QComboBox#simSecici QAbstractItemView {{ background: {r['yukseltilmis']}; color: {r['yazi']};"
        f" selection-background-color: {r['vurgu']}; selection-color: {r['vurgu_yazi']}; border: 1px solid {r['kontrol_cizgi']}; }}",
        f"QToolTip {{ background: {r['bant']}; color: {r['bant_yazi']}; border: 0; padding: 4px 8px; }}",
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
