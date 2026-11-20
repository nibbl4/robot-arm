"""Qt panelinin BİÇİMİ: stylesheet ayardan ÜRETİLİR — bu dosya Qt tanımaz.

`arayuz/form.py`'nin ayrımının aynısı (`arayuz/__init__.py`): karar veren
mantık PySide6 yüklü olmadan import edilebilir, dolayısıyla testleri pencere
açmadan koşar. Buradaki "karar" renk değil, renk SEÇİMİ: hangi tema geçerli,
hangi palet kullanılıyor, kaydedilmiş pencere yerleşimi hâlâ ekranda mı.

NEDEN ÜRETİLİYOR, NEDEN DÜZ METİN DEĞİL. Bugün öğretme penceresinde
stylesheet gömülü bir metin (`arayuz/ogretme_penceresi.py`, `_BICIM`) ve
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

from common import ayarlar

TEMA_KOYU = "koyu"
TEMA_ACIK = "acik"
TEMA_SISTEM = "sistem"

# Sistemin tercihi sorulamadığında düşülecek tema. KOYU, çünkü hücrenin
# aydınlatması kontrollü (PROJE.md §8: parlaklık ölçülüyor ve dedektörün
# eşikleri ona göre) ve operatörün karşısındaki parlak bir ekran hem kameraya
# yansır hem gözü karartır. Açık tema panelin aydınlık bir atölyede ya da
# projeksiyonda okunması gereken durum için var; varsayılan değil.
TEMA_YEDEGI = TEMA_KOYU

_TEMALAR = (TEMA_KOYU, TEMA_ACIK)


def tema_sec(istenen: str, sistem_koyu: Optional[bool]) -> str:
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
    if istenen in _TEMALAR:
        return istenen
    if istenen != TEMA_SISTEM:
        raise ValueError(
            f"bilinmeyen tema: {istenen!r} — beklenen: "
            f"{TEMA_KOYU}, {TEMA_ACIK}, {TEMA_SISTEM}"
        )
    if sistem_koyu is None:
        return TEMA_YEDEGI
    return TEMA_KOYU if sistem_koyu else TEMA_ACIK


def palet(qt_cfg: Mapping[str, Any], tema: str) -> dict[str, str]:
    """Temanın renk sözlüğü. Tema adı önce `tema_sec`ten geçmiş olmalı."""
    if tema not in _TEMALAR:
        raise ValueError(f"cozulmemis tema: {tema!r}")
    return {
        str(ad): str(deger)
        for ad, deger in ayarlar.al(qt_cfg, f"renkler.{tema}").items()
    }


def qss(qt_cfg: Mapping[str, Any], tema: str) -> str:
    """Qt stylesheet'ini ayardan üretir.

    DOKUNMA HEDEFİ DÜĞMEYE VE GİRİŞE `min-height` OLARAK GİRİYOR, dolguya
    değil: dolgu yazı boyutuna göre büyüyüp küçülür, hedefin boyu ise
    operatörün parmağına göre belirlenmiş bir TABANDIR
    (`operator.qt.dokunma_hedefi_px`, 48 px ve gerekçesi ayarda).

    `QPushButton#birincil` ile `#uyari` ayrımı öğretme penceresinden geliyor
    ve orada yazılı gerekçesiyle korunuyor: geri alınamaz bir işlemin düğmesi
    birincil MAVİ olamaz, çünkü mavi bu arayüzde "istenen yol" demek.
    """
    r = palet(qt_cfg, tema)
    hedef_px = int(ayarlar.al(qt_cfg, "dokunma_hedefi_px"))
    yazi_px = int(ayarlar.al(qt_cfg, "yazi_boyutu_px"))
    baslik_px = int(ayarlar.al(qt_cfg, "baslik_boyutu_px"))
    dolgu = [int(sayi) for sayi in ayarlar.al(qt_cfg, "dugme_dolgusu_px")]
    giris_px = int(ayarlar.al(qt_cfg, "giris_dolgusu_px"))
    yaricap_px = int(ayarlar.al(qt_cfg, "kenar_yaricapi_px"))

    return "\n".join(
        [
            f"QWidget {{ background: {r['zemin']}; color: {r['yazi']};"
            f" font-size: {yazi_px}px; }}",
            f"QLabel#baslik {{ font-size: {baslik_px}px; font-weight: 600; }}",
            f"QLabel#aciklama {{ color: {r['yazi_ikincil']}; }}",
            f"QLabel#uyari {{ color: {r['uyari']}; }}",
            f"QLabel#hata {{ color: {r['hata']}; }}",
            f"QLabel#basari {{ color: {r['basari']}; }}",
            f"QGroupBox {{ border: 1px solid {r['cerceve']};"
            f" border-radius: {yaricap_px + 2}px; margin-top: 12px; padding: 12px; }}",
            f"QGroupBox::title {{ subcontrol-origin: margin; left: 10px;"
            f" color: {r['yazi_ikincil']}; }}",
            f"QLineEdit, QComboBox {{ background: {r['yuzey']};"
            f" border: 1px solid {r['cerceve']}; border-radius: {yaricap_px}px;"
            f" padding: {giris_px}px; min-height: {hedef_px}px; }}",
            f"QLineEdit:focus, QComboBox:focus {{ border-color: {r['odak']}; }}",
            f"QPushButton {{ background: {r['yuzey_yukseltilmis']};"
            f" border: 1px solid {r['cerceve']}; border-radius: {yaricap_px}px;"
            f" padding: {dolgu[0]}px {dolgu[1]}px; min-height: {hedef_px}px; }}",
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
            f" border: 0; padding: {giris_px}px; }}",
            f"QProgressBar {{ border: 1px solid {r['cerceve']};"
            f" border-radius: {yaricap_px}px; height: 22px; text-align: center; }}",
            f"QProgressBar::chunk {{ background: {r['birincil']}; }}",
        ]
    )


def gecerli_yerlesim(
    kayitli: Optional[Sequence[int]], ekranlar: Sequence[Sequence[int]]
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
    if kayitli is None:
        return False
    x, y, genislik, yukseklik = (int(sayi) for sayi in kayitli)
    if genislik <= 0 or yukseklik <= 0:
        return False
    for ekran in ekranlar:
        ex, ey, egenislik, eyukseklik = (int(sayi) for sayi in ekran)
        if (
            x < ex + egenislik
            and ex < x + genislik
            and y < ey + eyukseklik
            and ey < y + yukseklik
        ):
            return True
    return False
