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


#: Makine durumu / hüküm tonu -> (zemin rengi, üstündeki yazı rengi) anahtarları.
#: Ton adları `arayuz/denetim_gorunumu.py`'de üretilir; burada yalnız boyanır.
TONLAR = {
    "bosta": ("bosta", "durum_yazi"),
    "calisiyor": ("calisiyor", "durum_yazi"),
    "iyi": ("iyi", "durum_yazi"),
    "kotu": ("kotu", "durum_yazi"),
    "dikkat": ("dikkat", "dikkat_ust_yazi"),
}


def hmi_palet(hmi_cfg: Mapping[str, Any], tema: str) -> dict[str, str]:
    """Endüstriyel panel paletinin bir teması (`operator.hmi.renkler.<tema>`)."""
    if tema not in _TEMALAR:
        raise ValueError(f"cozulmemis tema: {tema!r}")
    return {
        str(ad): str(deger)
        for ad, deger in ayarlar.al(hmi_cfg, f"renkler.{tema}").items()
    }


def hmi_qss(hmi_cfg: Mapping[str, Any], tema: str) -> str:
    """Denetim penceresinin stil dosyası — `operator.hmi` ayarından üretilir.

    Nesne adları (`#bant`, `#panel`, `#tus` ...) pencerenin kurduğu
    parçalarla birebir eşleşir; ton seçimleri dinamik `ton` özelliğiyle
    yapılır (`[ton="kotu"]`), böylece renk kararı kodda değil burada durur.

    YAZI AĞIRLIKLARI YALNIZ AYARDAKİLER: ana aile 400/500/600, teknik aile
    400/500. Burada başka bir ağırlık istenirse `arayuz/yazi.py` onu
    doğrulamaz ve Qt sessizce en yakınına düşer; testi
    (`tests/test_bicim.py`) bunu yakalar.
    """
    r = hmi_palet(hmi_cfg, tema)
    yazi_cfg = ayarlar.al(hmi_cfg, "yazi")
    ana = str(ayarlar.al(yazi_cfg, "ana"))
    teknik = str(ayarlar.al(yazi_cfg, "teknik"))

    def bp(ad: str) -> int:
        return int(ayarlar.al(yazi_cfg, f"boyut_px.{ad}"))

    kose = int(ayarlar.al(hmi_cfg, "olcu.kose_px"))
    tablo_baslik = int(ayarlar.al(hmi_cfg, "olcu.panel_baslik_px")) - 4
    cizgi_px = int(ayarlar.al(hmi_cfg, "olcu.panel_cizgi_px"))

    kurallar = [
        f'* {{ font-family: "{ana}"; font-size: {bp("govde")}px; color: {r["yazi"]}; }}',
        f'*[mono="true"] {{ font-family: "{teknik}"; }}',
        f"QWidget#hmi {{ background: {r['zemin']}; }}",
        # --- üst bant: açık temada açık gri, koyu temada koyu; mesaj alanı bandın içinde ---
        f"QFrame#bant {{ background: {r['bant']}; border-bottom: 1px solid {r['bant_ayirici']}; }}",
        f"QFrame#bant QLabel {{ color: {r['bant_yazi']}; }}",
        f"QFrame#bant QLabel#bantBaslik {{ font-size: {bp('govde')}px; font-weight: 600; }}",
        f"QFrame#bant QLabel#bantIkincil {{ color: {r['bant_ikincil']}; font-size: {bp('kucuk')}px; }}",
        f"QFrame#bant QLabel#bantDeger {{ font-weight: 500; }}",
        f"QFrame#bantAyirici {{ background: {r['bant_ayirici']}; }}",
    ]
    for ton, (zemin, yazi) in TONLAR.items():
        kurallar += [
            f'QFrame#durumAlani[ton="{ton}"] {{ background: {r[zemin]}; }}',
            f'QFrame#durumAlani[ton="{ton}"] QLabel {{ color: {r[yazi]}; }}',
        ]
    kurallar += [
        f"QFrame#durumAlani QLabel#durumKelime {{ font-size: {bp('durum')}px; font-weight: 600; }}",
        f"QFrame#durumAlani QLabel#durumAlt {{ font-size: {bp('kucuk')}px; }}",
        # --- mesaj alanı: bandın ortasında, ayrı şerit değil ---
        f"QFrame#mesaj {{ background: {r['yukseltilmis']}; border: 1px solid {r['cizgi']}; border-radius: {kose}px; }}",
        f'QFrame#mesaj[ton="kotu"] {{ background: {r["kotu_zemin"]}; border-color: {r["kotu"]}; }}',
        f'QFrame#mesaj[ton="dikkat"] {{ background: {r["dikkat_zemin"]}; border-color: {r["dikkat"]}; }}',
        f"QFrame#mesaj QLabel#mesajMetin {{ color: {r['yazi']}; font-size: {bp('baslik')}px; }}",
        f'QFrame#mesaj[ton="kotu"] QLabel#mesajMetin {{ color: {r["kotu_metin"]}; font-weight: 500; }}',
        f'QFrame#mesaj[ton="dikkat"] QLabel#mesajMetin {{ color: {r["dikkat_metin"]}; font-weight: 500; }}',
        # --- alarm sayaçları (üst bant) ---
        f"QPushButton#alarmSayac {{ background: transparent; border: 0; padding: 0 6px; min-width: 46px;"
        f" font-size: {bp('deger')}px; font-weight: 500; color: {r['vurgu_metin']}; }}",
        f'QPushButton#alarmSayac[ton="kotu"] {{ color: {r["kotu_metin"]}; }}',
        f'QPushButton#alarmSayac[ton="dikkat"] {{ color: {r["dikkat_metin"]}; }}',
        f'QPushButton#alarmSayac[bos="true"] {{ color: {r["bant_ikincil"]}; }}',
        f"QPushButton#alarmSayac:hover {{ background: {r['panel_baslik']}; }}",
        # --- paneller: yüzey tonu + ince çizgi, köşe neredeyse keskin ---
        f"QFrame#panel {{ background: {r['panel']}; border: 1px solid {r['cizgi_ince']}; border-top: {cizgi_px}px solid {r['vurgu']}; border-radius: {kose}px; }}",
        f"QFrame#panelBaslik {{ background: transparent; border: 0; border-bottom: 1px solid {r['cizgi_ince']}; }}",
        f"QFrame#panelBaslik QLabel {{ color: {r['yazi']}; font-size: {bp('govde')}px; font-weight: 600; }}",
        f"QFrame#panelBaslik QLabel#panelMeta {{ font-size: {bp('kucuk')}px; font-weight: 400; }}",
        f"QFrame#kameraPanel {{ background: {r['kamera']}; border: 1px solid {r['kamera_baslik']}; border-top: {cizgi_px}px solid {r['vurgu']}; border-radius: {kose}px; }}",
        f"QFrame#kameraBaslik {{ background: {r['kamera_baslik']}; border: 0; }}",
        f"QFrame#kameraBaslik QLabel {{ color: {r['kamera_yazi']}; font-size: {bp('baslik')}px; font-weight: 600; }}",
        f"QFrame#kameraBaslik QLabel#panelMeta {{ font-size: {bp('kucuk')}px; font-weight: 400; }}",
        # --- kalite sonucu: KÜÇÜK rozet. Büyük durum bantta (üstte) zaten var;
        # aynı büyüklükte ikinci bir kutu aynı bilgiyi tekrar ediyordu. ---
        f"QLabel#hukumRozet {{ background: {r['panel_baslik']}; color: {r['yazi_ikincil']}; border-radius: {kose}px;"
        f" padding: 5px 12px; font-size: {bp('deger')}px; font-weight: 600; }}",
        f'QLabel#hukumRozet[ton="iyi"] {{ background: {r["iyi"]}; color: {r["durum_yazi"]}; }}',
        f'QLabel#hukumRozet[ton="kotu"] {{ background: {r["kotu"]}; color: {r["durum_yazi"]}; }}',
        f'QLabel#hukumRozet[ton="dikkat"] {{ background: {r["dikkat"]}; color: {r["dikkat_ust_yazi"]}; }}',
        f"QLabel#aciklama {{ color: {r['yazi_ikincil']}; }}",
        # --- büyük ölçü değerleri: mono, mavi, yanında küçük birim ---
        f"QLabel#olcuEtiket {{ color: {r['yazi_ikincil']}; font-size: {bp('kucuk')}px; font-weight: 500; }}",
        f"QLabel#buyukDeger {{ color: {r['vurgu_metin']}; font-size: {bp('buyuk')}px; font-weight: 500; }}",
        f"QLabel#birim {{ color: {r['yazi_ikincil']}; font-size: {bp('kucuk')}px; }}",
        # --- kusur satırları: numara rozeti kadrajdaki rozetle aynı sayı ---
        f"QFrame#kusurSatiri {{ border: 0; border-top: 1px solid {r['cizgi_ince']}; background: transparent; }}",
        f"QLabel#noRozet {{ background: {r['kotu']}; color: {r['durum_yazi']}; border-radius: {kose}px;"
        f" font-size: {bp('kucuk')}px; font-weight: 500; }}",
        # --- delik tablosu: dikey çizgi yok, satır ayırıcı ince ---
        f"QTableWidget#delikTablosu, QTableWidget#olayTablosu {{ background: {r['panel']}; border: 0; font-size: {bp('baslik')}px; }}",
        f"QTableWidget#delikTablosu::item, QTableWidget#olayTablosu::item {{ border: 0; border-bottom: 1px solid {r['cizgi_ince']}; padding: 0 8px; }}",
        f"QHeaderView::section {{ background: {r['panel']}; color: {r['yazi_ikincil']}; border: 0;"
        f" border-bottom: 1px solid {r['cizgi']}; padding: 0 8px; height: {tablo_baslik}px;"
        f" font-size: {bp('kucuk')}px; font-weight: 600; }}",
        # --- sayfanın altındaki sayaç şeridi ---
        f"QFrame#sayacSeridi {{ background: {r['panel']}; border: 0; border-top: 1px solid {r['cizgi']}; }}",
        f"QLabel#sayacEtiket {{ color: {r['yazi_ikincil']}; font-size: {bp('kucuk')}px; font-weight: 500; }}",
        f"QLabel#sayacDeger {{ font-size: {bp('deger')}px; font-weight: 500; }}",
        f'QLabel#sayacDeger[ton="iyi"] {{ color: {r["iyi_metin"]}; }}',
        f'QLabel#sayacDeger[ton="kotu"] {{ color: {r["kotu_metin"]}; }}',
        f'QLabel#sayacDeger[ton="dikkat"] {{ color: {r["dikkat_metin"]}; }}',
        f"QFrame#ayirici {{ background: {r['cizgi_ince']}; }}",
        # --- alt gezinti: ikon + etiket; seçili olan açık mavi zeminli, mavi alt çizgili ---
        f"QFrame#gezinti {{ background: {r['bant']}; border: 0; border-top: 1px solid {r['bant_ayirici']}; }}",
        f"QToolButton#gezintiTus {{ background: transparent; border: 0; border-bottom: 3px solid transparent;"
        f" color: {r['yazi_ikincil']}; font-size: {bp('kucuk')}px; font-weight: 500; padding: 6px 12px 4px 12px; }}",
        f"QToolButton#gezintiTus:hover {{ background: {r['panel_baslik']}; }}",
        f"QToolButton#gezintiTus:checked {{ background: {r['secili_zemin']}; color: {r['secili_yazi']};"
        f" border-bottom: 3px solid {r['vurgu']}; font-weight: 600; }}",
        # --- tuşlar: düz yüz, alt kenar biraz kalın (basılı tuş hissi), gradient yok.
        # Çerçeve `kontrol_cizgi`: parmakla basılan yerin sınırı WCAG 1.4.11'in
        # 3:1'ini geçmeli (panel çizgileri bilerek soluk, tuş değil). ---
        f"QPushButton#tus {{ background: {r['yukseltilmis']}; color: {r['yazi']}; border: 1px solid {r['kontrol_cizgi']};"
        f" border-bottom: 2px solid {r['kontrol_cizgi']}; border-radius: {kose}px; padding: 0 20px;"
        f" font-size: {bp('dugme')}px; font-weight: 500; }}",
        f"QPushButton#tus:hover {{ border-color: {r['yazi_ikincil']}; }}",
        f"QPushButton#tus:pressed {{ background: {r['panel_baslik']}; border-bottom-width: 1px; border-top-width: 2px; }}",
        f"QPushButton#tusBirincil {{ background: {r['vurgu']}; color: {r['vurgu_yazi']}; border: 1px solid {r['vurgu_koyu']};"
        f" border-bottom: 2px solid {r['vurgu_koyu']}; border-radius: {kose}px; padding: 0 24px;"
        f" font-size: {bp('dugme')}px; font-weight: 600; }}",
        f"QPushButton#tusBirincil:pressed {{ background: {r['vurgu_koyu']}; border-bottom-width: 1px; border-top-width: 2px; }}",
        f"QPushButton#tus:disabled, QPushButton#tusBirincil:disabled {{ background: {r['panel']}; color: {r['yazi_soluk']};"
        f" border: 1px solid {r['cizgi_ince']}; }}",
        f"QLabel#simEtiket {{ color: {r['yazi_ikincil']}; font-size: {bp('kucuk')}px; font-weight: 600; }}",
        f"QComboBox#simSecici {{ background: {r['yukseltilmis']}; border: 1px solid {r['kontrol_cizgi']}; border-radius: {kose}px;"
        f" padding: 0 10px; color: {r['yazi']}; }}",
        f"QComboBox#simSecici::drop-down {{ border: 0; width: 26px; }}",
        f"QComboBox#simSecici QAbstractItemView {{ background: {r['yukseltilmis']}; color: {r['yazi']};"
        f" selection-background-color: {r['vurgu']}; selection-color: {r['vurgu_yazi']}; border: 1px solid {r['kontrol_cizgi']}; }}",
        f"QToolTip {{ background: {r['bant']}; color: {r['bant_yazi']}; border: 0; padding: 4px 8px; }}",
    ]
    return "\n".join(kurallar)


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
