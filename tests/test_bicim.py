"""Qt biçiminin testleri (Faz 19 Q3) — PySide6 KURULU OLMADAN KOŞAR.

Bu dosyanın hiçbir testi Qt istemiyor ve bu, sınanan şeyin ne olduğunu
söylüyor: renk değil renk SEÇİMİ, yerleşim değil yerleşimin GEÇERLİLİĞİ.
`arayuz/form.py` ile `tests/test_panel.py` arasındaki ilişkinin aynısı.

AÇIK PALETİN ÖLÇÜTÜ SAYIYLA KONULDU. Koyu palet öğretme penceresinden
çıkarıldı (üretimde koşuyor, kanıtı kendisi), ama açık palet TÜRETİLDİ ve
türetilen bir şeyin "göze hoş gelmesi" bir ölçüt değil. Burada her
metin/zemin çifti için WCAG 2.1 kontrast oranı hesaplanıyor ve AA sınırının
üstünde olmak zorunda. Hücrede ekrana tepeden ışık düşüyor; okunmayan bir
uyarı satırı, olmayan bir uyarıdır.
"""

from __future__ import annotations

import pytest

from arayuz import bicim
from common import ayarlar

# WCAG 2.1 AA: normal metin için 4.5:1, büyük metin için 3:1. Büyük metin
# ayrıcalığı KULLANILMIYOR — panelin asıl bilgisi (sayılar, sebepler) normal
# boyutta ve başlık için gevşek bir sınır almak, sıkı sınırı asıl metinden
# esirgemek olurdu.
_AA_SINIRI = 4.5
# Çerçeve ve ayırıcılar METİN DEĞİL: WCAG onlar için 3:1'lik ayrı bir ölçüt
# (grafik bileşenler) koyuyor ve burada o uygulanıyor.
_GRAFIK_SINIRI = 3.0


@pytest.fixture(scope="module")
def qt_cfg() -> dict:
    return ayarlar.al(ayarlar.yukle("cell.yaml"), "operator.qt")


# --- WCAG kontrast hesabı (ölçüm aracı, üretim kodu değil) ---------------


def _kanal(bilesen: float) -> float:
    """sRGB bileşenini doğrusallaştırır (WCAG 2.1 relative luminance)."""
    return bilesen / 12.92 if bilesen <= 0.04045 else ((bilesen + 0.055) / 1.055) ** 2.4


def _parlaklik(hex_renk: str) -> float:
    ham = hex_renk.lstrip("#")
    r, g, b = (int(ham[sira : sira + 2], 16) / 255.0 for sira in (0, 2, 4))
    return 0.2126 * _kanal(r) + 0.7152 * _kanal(g) + 0.0722 * _kanal(b)


def kontrast(bir: str, iki: str) -> float:
    """İki rengin WCAG kontrast oranı — 1.0 (aynı) ile 21.0 (siyah/beyaz)."""
    a, b = _parlaklik(bir), _parlaklik(iki)
    aydinlik, karanlik = max(a, b), min(a, b)
    return (aydinlik + 0.05) / (karanlik + 0.05)


def test_kontrast_hesabi_bilinen_degerleri_veriyor() -> None:
    """Ölçüm aracının kendi testi — yanlış bir araçla ölçmek, ölçmemekten kötü.

    Siyah/beyaz 21:1, aynı renk 1:1 (WCAG'in tanımladığı uç değerler).
    """
    assert kontrast("#000000", "#ffffff") == pytest.approx(21.0, abs=0.01)
    assert kontrast("#777777", "#777777") == pytest.approx(1.0, abs=0.001)


# --- paletlerin okunabilirliği -------------------------------------------

# (yazı rengi, zemin rengi) çiftleri: panelde fiilen üst üste gelen
# kombinasyonlar. `arayuz/bicim.py:qss` hangi rengi hangi zemine koyuyorsa
# liste onu izliyor; uydurma çift yok.
_METIN_CIFTLERI = (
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
_GRAFIK_CIFTLERI = (
    ("odak", "yuzey"),
    ("birincil", "zemin"),
)


@pytest.mark.parametrize("tema", [bicim.TEMA_KOYU, bicim.TEMA_ACIK])
@pytest.mark.parametrize("yazi,zemin", _METIN_CIFTLERI)
def test_metin_kontrasti_AA_siniri_ustunde(qt_cfg, tema, yazi, zemin) -> None:
    palet = bicim.palet(qt_cfg, tema)
    oran = kontrast(palet[yazi], palet[zemin])
    assert oran >= _AA_SINIRI, (
        f"{tema}: {yazi} / {zemin} kontrasti {oran:.2f}:1, AA siniri "
        f"{_AA_SINIRI}:1 -- bu metin atolyede okunmaz"
    )


@pytest.mark.parametrize("tema", [bicim.TEMA_KOYU, bicim.TEMA_ACIK])
@pytest.mark.parametrize("renk,zemin", _GRAFIK_CIFTLERI)
def test_grafik_kontrasti_siniri_ustunde(qt_cfg, tema, renk, zemin) -> None:
    """Çerçeve, odak halkası ve birincil düğme METİN DEĞİL: sınır 3:1."""
    palet = bicim.palet(qt_cfg, tema)
    oran = kontrast(palet[renk], palet[zemin])
    assert oran >= _GRAFIK_SINIRI, (
        f"{tema}: {renk} / {zemin} kontrasti {oran:.2f}:1, sinir "
        f"{_GRAFIK_SINIRI}:1"
    )


def test_ACIK_temada_giris_alaninin_siniri_gorunur(qt_cfg) -> None:
    """Açık temada bir denetimin NEREDE olduğunu söyleyen tek şey çerçevesi.

    Ölçüldü: beyaz dolgu (`yuzey`) sayfa zemininden yalnız **1.07:1**
    ayrılıyor, yani dolgu farkı pratikte görünmüyor. O yüzden çerçeve WCAG
    2.1 (1.4.11) bileşen sınırı ölçütüne tabi: 3:1.

    İlk türetilen palet burada DÜŞTÜ (`#c2cad4`, 1.54:1) ve renk testin
    söylediği için koyulaştırıldı — "göze hoş geldi" diye değil.
    """
    palet = bicim.palet(qt_cfg, bicim.TEMA_ACIK)
    assert kontrast(palet["yuzey"], palet["zemin"]) < 1.2, (
        "dolgu farki artik gorunur hale gelmis -- bu testin dayanagi degismis"
    )
    oran = kontrast(palet["cerceve"], palet["zemin"])
    assert oran >= _GRAFIK_SINIRI, (
        f"acik temada giris alaninin siniri {oran:.2f}:1, sinir "
        f"{_GRAFIK_SINIRI}:1 -- operatör alanin nerede bittigini goremez"
    )


def test_KOYU_temanin_devralinan_sinir_kontrasti_KAYIT_ALTINDA(qt_cfg) -> None:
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
    palet = bicim.palet(qt_cfg, bicim.TEMA_KOYU)
    oran = kontrast(palet["cerceve"], palet["zemin"])
    assert oran == pytest.approx(1.38, abs=0.01), (
        f"devralinan koyu palet oynadi: {oran:.2f}:1 (kayitli 1.38:1)"
    )
    assert oran < _GRAFIK_SINIRI, (
        "koyu paletin siniri artik WCAG olcutunu geciyor -- Q8 yapildiysa "
        "bu testi kaldir, borc kapandi"
    )


def test_iki_tema_AYNI_renk_adlarini_tasiyor(qt_cfg) -> None:
    """Paletler ayrışırsa `qss` bir temada `KeyError` ile düşer.

    Bu test o düşmeyi ayar düzeyinde yakalıyor: pencere açılmadan.
    """
    koyu = set(bicim.palet(qt_cfg, bicim.TEMA_KOYU))
    acik = set(bicim.palet(qt_cfg, bicim.TEMA_ACIK))
    assert koyu == acik, f"eksik: {sorted(koyu ^ acik)}"


def test_koyu_palet_OGRETME_PENCERESINDEN_cikarildi(qt_cfg) -> None:
    """Koyu palet seçilmedi, ÇIKARILDI: değerler üretimde koşuyor olmalı.

    Öğretme penceresinin gömülü stylesheet'i hâlâ kendi hex'lerini taşıyor
    (taşınması Q8) ve ayardaki koyu palet ondan alındı. Bu test ikisinin
    ayrışmasını yakalıyor: biri değişip diğeri kalırsa Q8 iki farklı koyu
    tema birleştirmeye çalışır.
    """
    import pathlib

    kaynak = (
        pathlib.Path(__file__).resolve().parent.parent
        / "arayuz"
        / "ogretme_penceresi.py"
    ).read_text(encoding="utf-8")

    # Öğretme penceresinden ÇIKARILMAYAN, sonradan eklenen renkler. Her biri
    # burada adıyla yazılır: sessizce muaf kalan bir renk, bu testin
    # yakalamak istediği ayrışmanın tam kendisi olurdu.
    #   basari: kalite denetimi GEÇTİ rengi (Faz 20); öğretme penceresi
    #           "geçti" göstermez.
    #   birincil_yazi: birincil düğmenin yazı rengi (Faz 20); öğretme
    #           penceresinde düğme yazısı ayrı bir renk olarak tanımlı değil.
    sonradan_eklenen = {"basari", "birincil_yazi"}
    palet = bicim.palet(qt_cfg, bicim.TEMA_KOYU)
    for ad, renk in palet.items():
        if ad in sonradan_eklenen:
            continue
        assert renk in kaynak, (
            f"koyu paletin '{ad}' rengi ({renk}) ogretme penceresinde YOK -- "
            "palet ya elle degistirildi ya da _BICIM oynadi"
        )


# --- stylesheet üretimi ---------------------------------------------------


def test_qss_renkleri_AYARDAN_aliyor(qt_cfg) -> None:
    """Üretilen metinde paletin renkleri geçmeli, gömülü hex OLMAMALI."""
    metin = bicim.qss(qt_cfg, bicim.TEMA_KOYU)
    palet = bicim.palet(qt_cfg, bicim.TEMA_KOYU)

    assert palet["zemin"] in metin
    assert palet["birincil"] in metin
    # Açık temanın rengi koyu stylesheet'inde görünmemeli.
    assert bicim.palet(qt_cfg, bicim.TEMA_ACIK)["zemin"] not in metin


def test_qss_dokunma_hedefini_min_height_olarak_koyuyor(qt_cfg) -> None:
    """Hedef DOLGUYA değil `min-height`e giriyor: dolgu yazı boyutuyla
    oynar, hedefin boyu ise parmağa göre belirlenmiş bir tabandır."""
    hedef_px = int(ayarlar.al(qt_cfg, "dokunma_hedefi_px"))
    metin = bicim.qss(qt_cfg, bicim.TEMA_KOYU)

    assert f"min-height: {hedef_px}px" in metin
    # Düğme ve giriş alanı: ikisi de dokunulacak hedef.
    assert metin.count(f"min-height: {hedef_px}px") >= 2


def test_dokunma_hedefi_HIG_sinirlarinin_ustunde(qt_cfg) -> None:
    """48 px bir tercih ve gerekçesi ayarda: 44 px Apple, 48 dp Android,
    aralığın ÜSTÜ alınıyor çünkü eldivenli parmak ölçülmedi."""
    assert int(ayarlar.al(qt_cfg, "dokunma_hedefi_px")) >= 48


def test_bilinmeyen_tema_qss_uretmiyor(qt_cfg) -> None:
    with pytest.raises(ValueError):
        bicim.qss(qt_cfg, "mor")


# --- tema seçimi ----------------------------------------------------------


def test_acik_ve_koyu_dogrudan_geciyor() -> None:
    assert bicim.tema_sec(bicim.TEMA_KOYU, None) == bicim.TEMA_KOYU
    assert bicim.tema_sec(bicim.TEMA_ACIK, True) == bicim.TEMA_ACIK, (
        "acikca istenen tema sistemin tercihine EZDIRILMEMELI"
    )


def test_sistem_tercihi_okunuyor() -> None:
    assert bicim.tema_sec(bicim.TEMA_SISTEM, True) == bicim.TEMA_KOYU
    assert bicim.tema_sec(bicim.TEMA_SISTEM, False) == bicim.TEMA_ACIK


def test_sistem_SORULAMAZSA_belgelenmis_yedege_dusuyor() -> None:
    """Qt'de `colorScheme()` platforma göre `Unknown` döner; o zaman tahmin
    edilmiyor, yedeğe düşülüyor (`TEMA_YEDEGI`, gerekçesi bicim.py'de)."""
    assert bicim.tema_sec(bicim.TEMA_SISTEM, None) == bicim.TEMA_YEDEGI
    assert bicim.TEMA_YEDEGI == bicim.TEMA_KOYU


def test_ayardaki_tema_gecerli_bir_deger(qt_cfg) -> None:
    """Depodaki ayar kendi kuralını geçmeli — yoksa panel açılışta düşer."""
    assert bicim.tema_sec(str(ayarlar.al(qt_cfg, "tema")), None) in (
        bicim.TEMA_KOYU,
        bicim.TEMA_ACIK,
    )


def test_yazim_hatasi_SESSIZCE_kabul_edilmiyor() -> None:
    """Ayarda `tema: koyyu` yazan biri, panelin neden açık açıldığını
    hiçbir yerde göremezdi."""
    with pytest.raises(ValueError):
        bicim.tema_sec("koyyu", None)


# --- kaydedilmiş yerleşim -------------------------------------------------

_EKRAN = (0, 0, 1920, 1080)
_IKINCI_EKRAN = (1920, 0, 1920, 1080)


def test_ekranin_uzerindeki_yerlesim_gecerli() -> None:
    assert bicim.gecerli_yerlesim((100, 100, 800, 600), [_EKRAN])


def test_SOKULMUS_monitordeki_yerlesim_gecersiz() -> None:
    """Pencere görünmeyen bir koordinatta açılırsa operatör için program
    "açılmadı" demektir — oysa koşuyordur."""
    assert not bicim.gecerli_yerlesim((2500, 200, 800, 600), [_EKRAN])


def test_ikinci_ekran_takiliyken_ayni_yerlesim_gecerli() -> None:
    assert bicim.gecerli_yerlesim((2500, 200, 800, 600), [_EKRAN, _IKINCI_EKRAN])


def test_ekranlar_arasina_yayilan_pencere_gecerli() -> None:
    """Ölçüt KESİŞİM, içerme değil: yaymak meşru bir kullanım ve geçersiz
    saymak kaydedilmiş yerleşimi boşuna atardı."""
    assert bicim.gecerli_yerlesim((1800, 100, 400, 600), [_EKRAN, _IKINCI_EKRAN])


def test_kayit_yoksa_gecersiz() -> None:
    """İlk açılışta kayıt yoktur; pencere kendi varsayılan boyutunu kullanır."""
    assert not bicim.gecerli_yerlesim(None, [_EKRAN])


def test_sifir_boyutlu_kayit_gecersiz() -> None:
    """Küçültülmüş ya da bozulmuş bir kayıt geri yüklenirse pencere
    0x0 açılır ve operatör onu bulamaz."""
    assert not bicim.gecerli_yerlesim((100, 100, 0, 600), [_EKRAN])


def test_ekran_yokken_gecersiz() -> None:
    """Ekran listesi boş gelirse (başsız ortam) kayıt kullanılmaz."""
    assert not bicim.gecerli_yerlesim((100, 100, 800, 600), [])


# --- endüstriyel panel tasarım sistemi (operator.hmi, Faz 20) --------------
#
# Tasarımın "renk durum anlatır" ilkesi burada SAYIYA bağlanıyor: iki tema
# aynı anahtarları taşıyor, her metin/zemin çifti AA'yı geçiyor, tuşun
# çerçevesi 3:1'i geçiyor ve stil dosyası yalnız ayardaki yazı ağırlıklarını
# istiyor (Qt olmayan bir ağırlık istenirse sessizce en yakınına düşer).


@pytest.fixture(scope="module")
def hmi_cfg() -> dict:
    return ayarlar.al(ayarlar.yukle("cell.yaml"), "operator.hmi")


_HMI_METIN_CIFTLERI = [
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


def test_hmi_iki_tema_AYNI_renk_adlarini_tasiyor(hmi_cfg) -> None:
    acik = set(bicim.hmi_palet(hmi_cfg, bicim.TEMA_ACIK))
    koyu = set(bicim.hmi_palet(hmi_cfg, bicim.TEMA_KOYU))
    assert acik == koyu, f"temalar ayrisiyor: {sorted(acik ^ koyu)}"


@pytest.mark.parametrize("tema", [bicim.TEMA_ACIK, bicim.TEMA_KOYU])
@pytest.mark.parametrize("yazi,zemin", _HMI_METIN_CIFTLERI)
def test_hmi_metin_kontrasti_AA_siniri_ustunde(hmi_cfg, tema, yazi, zemin) -> None:
    palet = bicim.hmi_palet(hmi_cfg, tema)
    oran = kontrast(palet[yazi], palet[zemin])
    assert oran >= _AA_SINIRI, f"{tema} {yazi}/{zemin}: {oran:.2f}:1"


@pytest.mark.parametrize("tema", [bicim.TEMA_ACIK, bicim.TEMA_KOYU])
@pytest.mark.parametrize("zemin", ["yukseltilmis", "panel", "zemin"])
def test_hmi_tus_cercevesi_grafik_sinirinin_ustunde(hmi_cfg, tema, zemin) -> None:
    """Parmakla basılan yerin sınırı: WCAG 1.4.11 (3:1). Panel çizgileri
    BİLEREK soluk (`cizgi`, `cizgi_ince`) — o ayrım dekoratif, tuş değil;
    ölçüldü: 1.68:1 ve test onları istemiyor."""
    palet = bicim.hmi_palet(hmi_cfg, tema)
    assert kontrast(palet["kontrol_cizgi"], palet[zemin]) >= _GRAFIK_SINIRI


def test_hmi_qss_yalniz_ayardaki_yazi_agirliklarini_istiyor(hmi_cfg) -> None:
    """Qt olmayan bir ağırlık istenirse SESSİZCE en yakınına düşer (ölçüldü:
    IBM Plex Mono 600 yok, Qt 500 verdi). `arayuz/yazi.py` açılışta ayardaki
    ağırlıkları doğrular; bu test stil dosyasının onların dışına çıkmadığını
    doğrular, yani ikisi birlikte boşluksuz."""
    import re

    yazi_cfg = ayarlar.al(hmi_cfg, "yazi")
    izinli = {
        int(a) for liste in ayarlar.al(yazi_cfg, "agirliklar").values() for a in liste
    }
    metin = bicim.hmi_qss(hmi_cfg, bicim.TEMA_KOYU)
    istenen = {int(a) for a in re.findall(r"font-weight:\s*(\d+)", metin)}
    assert istenen, "stil dosyasi hic agirlik istemiyor"
    assert istenen <= izinli, f"ayarda olmayan agirlik: {sorted(istenen - izinli)}"
    # Yalnız ayardaki iki aile adı kullanılıyor.
    aileler = set(re.findall(r'font-family:\s*"([^"]+)"', metin))
    assert aileler == {str(ayarlar.al(yazi_cfg, "ana")), str(ayarlar.al(yazi_cfg, "teknik"))}


def test_hmi_qss_iki_temada_uretiliyor_ve_renk_ayardan_geliyor(hmi_cfg) -> None:
    for tema in (bicim.TEMA_ACIK, bicim.TEMA_KOYU):
        palet = bicim.hmi_palet(hmi_cfg, tema)
        metin = bicim.hmi_qss(hmi_cfg, tema)
        assert palet["panel"] in metin and palet["kotu"] in metin
    # Açık temanın paneli koyu stil dosyasında görünmemeli.
    assert bicim.hmi_palet(hmi_cfg, bicim.TEMA_ACIK)["panel"] not in bicim.hmi_qss(
        hmi_cfg, bicim.TEMA_KOYU
    )


def test_hmi_dugmeleri_dokunma_hedefinin_ustunde(hmi_cfg, qt_cfg) -> None:
    assert int(ayarlar.al(hmi_cfg, "olcu.dugme_px")) >= int(
        ayarlar.al(qt_cfg, "dokunma_hedefi_px")
    )
