"""Dedektörün karar yolları — SENTETİK kare, render yok, simülatör yok.

tests/test_dedektor.py pahalıdır: PyBullet kurar ve kare başına ~0.65 s
render eder, o yüzden az sayıda yerleşim dener. Burada sınanan şey görüntü
kalitesi değil KARAR YOLLARI olduğu için kare elle çizilir; bütün dosya
saniyenin altında koşar ve her testte plakanın nerede durduğu tam olarak
bilinir.

Kare elle çizildiği için "gerçekten böyle mi görünüyor" sorusunu bu dosya
CEVAPLAMAZ; o soru render eden diğer dosyanın işidir. Buradaki testlerin
kapsadığı şey, render ile üretilmesi ya pahalı ya imkânsız olan durumlardır:
kadraj dışına taşan plaka, plakanın hiç bulunamaması ve sıfırdan farklı
mercek distorsiyonu (simülasyon ideal pinhole olduğu için orada katsayılar
her zaman sıfırdır).
"""

from __future__ import annotations

import copy
import math

import cv2
import numpy as np
import pytest

from common import ayarlar, fabrika
from driver.base import Poz
from driver.camera import IcParametreler, Kare
from vision import projeksiyon
from vision.detector import TIP_DELIK, TIP_PARCA
from vision.tani import TaniVerebilen

# Ölçülen gri değerler (config/vision.yaml, leke_esik_orani açıklaması):
# plaka yüzeyi 174, boş delik 17. Masa plakadan koyu.
_PLAKA_GRI = 174
_DELIK_GRI = 17
_MASA_GRI = 60

# Gerçek kurulumun sayıları: 640x480, 55 derece dikey görüş açısı ve
# tarama_merkez'in 0.250 m bakış mesafesi (config/cell.yaml). Ölçek böylece
# gerçekteki 0.542 mm/piksel çıkar — eşiklerin anlamlı kalması için şart.
_GENISLIK = 640
_YUKSEKLIK = 480
_GORUS_ACISI_DERECE = 55.0
_BAKIS_MESAFESI_M = 0.250


@pytest.fixture(scope="module")
def hucre_cfg() -> dict:
    return ayarlar.yukle("cell.yaml")


@pytest.fixture(scope="module")
def parca_cfg(hucre_cfg: dict) -> dict:
    return ayarlar.yukle(ayarlar.al(hucre_cfg, "hucre.parca.tanim_dosyasi"))


@pytest.fixture(scope="module")
def vision_cfg() -> dict:
    return ayarlar.yukle("vision.yaml")


@pytest.fixture(scope="module")
def duzlem_z(hucre_cfg: dict, parca_cfg: dict) -> float:
    """Plakanın üst yüzeyi — dedektörün ışını kestiği düzlem."""
    return float(ayarlar.al(hucre_cfg, "hucre.calisma_yuzeyi_yuksekligi_m")) + float(
        ayarlar.al(parca_cfg, "parca.govde.boyut_m")[2]
    )


def _ic_parametreler(distorsiyon: tuple[float, ...] = (0.0,) * 5) -> IcParametreler:
    odak = (_YUKSEKLIK / 2.0) / math.tan(math.radians(_GORUS_ACISI_DERECE) / 2.0)
    return IcParametreler(
        fx=odak,
        fy=odak,
        cx=_GENISLIK / 2.0,
        cy=_YUKSEKLIK / 2.0,
        genislik=_GENISLIK,
        yukseklik=_YUKSEKLIK,
        distorsiyon=distorsiyon,
    )


def _kamera_pozu(duzlem_z: float) -> Poz:
    """Düzleme tam tepeden bakan kamera; +Z bakış yönü aşağı."""
    return Poz.rpy_den([0.0, 0.0, duzlem_z + _BAKIS_MESAFESI_M], [math.pi, 0.0, 0.0])


def _delik_merkezleri_m(parca_cfg: dict, merkez_m, yaw_rad: float) -> list[tuple]:
    """Izgaradaki deliklerin dünya konumları — tarif dosyasından türetilir."""
    izgara = ayarlar.al(parca_cfg, "parca.delikler.izgara")
    satir = int(ayarlar.al(izgara, "satir"))
    sutun = int(ayarlar.al(izgara, "sutun"))
    satir_araligi = float(ayarlar.al(izgara, "satir_araligi_m"))
    sutun_araligi = float(ayarlar.al(izgara, "sutun_araligi_m"))

    merkezler = []
    for i in range(satir):
        for j in range(sutun):
            x = (j - (sutun - 1) / 2.0) * sutun_araligi
            y = (i - (satir - 1) / 2.0) * satir_araligi
            merkezler.append(
                (
                    merkez_m[0] + x * math.cos(yaw_rad) - y * math.sin(yaw_rad),
                    merkez_m[1] + x * math.sin(yaw_rad) + y * math.cos(yaw_rad),
                )
            )
    return merkezler


def _kare_ciz(
    ic_parametreler: IcParametreler,
    kamera_pozu: Poz,
    duzlem_z: float,
    parca_cfg: dict,
    merkez_m,
    yaw_rad: float = 0.0,
    plaka_ciz: bool = True,
) -> tuple[Kare, list[tuple]]:
    """Plakayı ve deliklerini çizer; (kare, delik merkezleri dünyada) döner.

    Dünya noktaları piksele projeksiyon.piksele_dusur ile düşürülür, yani
    dedektörün kullandığı modelin TA KENDİSİ ile. Böylece testin beklediği
    konum ile karenin gösterdiği konum arasında yorum farkı kalmaz.
    """
    goruntu = np.full((_YUKSEKLIK, _GENISLIK, 3), _MASA_GRI, dtype=np.uint8)
    boyut_m = ayarlar.al(parca_cfg, "parca.govde.boyut_m")
    cap_m = float(ayarlar.al(parca_cfg, "parca.delikler.cap_m"))

    def piksele(x: float, y: float) -> tuple[float, float]:
        return projeksiyon.piksele_dusur(
            ic_parametreler, kamera_pozu, (x, y, duzlem_z)
        )

    if plaka_ciz:
        yari_x, yari_y = float(boyut_m[0]) / 2.0, float(boyut_m[1]) / 2.0
        koseler = []
        for isaret_x, isaret_y in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
            yerel_x, yerel_y = isaret_x * yari_x, isaret_y * yari_y
            koseler.append(
                piksele(
                    merkez_m[0]
                    + yerel_x * math.cos(yaw_rad)
                    - yerel_y * math.sin(yaw_rad),
                    merkez_m[1]
                    + yerel_x * math.sin(yaw_rad)
                    + yerel_y * math.cos(yaw_rad),
                )
            )
        cv2.fillPoly(
            goruntu,
            [np.round(np.array(koseler)).astype(np.int32)],
            (_PLAKA_GRI,) * 3,
        )
    else:
        goruntu[:] = _PLAKA_GRI

    merkezler = _delik_merkezleri_m(parca_cfg, merkez_m, yaw_rad)
    for x, y in merkezler:
        merkez_px = piksele(x, y)
        kenar_px = piksele(x + cap_m / 2.0, y)
        yaricap_px = math.dist(merkez_px, kenar_px)
        cv2.circle(
            goruntu,
            (int(round(merkez_px[0])), int(round(merkez_px[1]))),
            int(round(yaricap_px)),
            (_DELIK_GRI,) * 3,
            thickness=cv2.FILLED,
            lineType=cv2.LINE_AA,
        )

    return Kare(renk=goruntu, derinlik_m=None, zaman_damgasi_s=0.0), merkezler


def _sapma_mm(tespit, merkez_m) -> float:
    return math.dist(tespit.poz_dunyada.konum_m[:2], merkez_m) * 1000.0


def _en_yakin_sapma_mm(tespitler, merkez_m) -> float:
    delikler = [t for t in tespitler if t.tip == TIP_DELIK]
    return min((_sapma_mm(t, merkez_m) for t in delikler), default=float("inf"))


# --- referans: sentetik kare gerçekten çalışıyor mu -----------------------


def test_sentetik_karede_butun_delikler_bulunuyor(
    vision_cfg, parca_cfg, hucre_cfg, duzlem_z
) -> None:
    """Dosyanın geri kalanı buna dayanır: kare doğru çizilmiş ve tespit ediliyor."""
    ic = _ic_parametreler()
    poz = _kamera_pozu(duzlem_z)
    kare, merkezler = _kare_ciz(ic, poz, duzlem_z, parca_cfg, (0.0, 0.0))

    dedektor = fabrika.dedektor_yap(vision_cfg, parca_cfg, hucre_cfg)
    tespitler = dedektor.bul(kare, ic, poz)

    assert sum(1 for t in tespitler if t.tip == TIP_PARCA) == 1
    assert sum(1 for t in tespitler if t.tip == TIP_DELIK) == len(merkezler)
    for merkez in merkezler:
        assert _en_yakin_sapma_mm(tespitler, merkez) < 0.5


# --- kırpılmış leke ------------------------------------------------------


def test_kadraj_disina_tasan_delik_bildirilmiyor(
    vision_cfg, parca_cfg, hucre_cfg, duzlem_z
) -> None:
    """Görüntü kenarında kesilen delik tespit olarak DÖNMEMELİ.

    Kırpılmış leke mevcut süzgeçlerin ikisini de geçiyordu: alan süzgeci
    (asgari_alan_orani 0.30) lekenin %63'ü kesilene kadar eleme yapmıyor,
    solidity ise hiç yapamıyor — daireyi düz bir kenarla kesince kalan parça
    yine dışbükeydir (ölçüldü: solidity %63 kırpmada bile 0.959).

    Bildirilseydi merkezi milimetrelerce kaymış olurdu; sinsi olan da bu:
    kayma eşleştiricinin azami_artik_m sınırının (3 mm) altında kaldığı
    sürece tespit GEÇERLİ inlier sayılır, oturtmayı içeriden bozar ve sapma
    istatistiğinde hiç görünmez.
    """
    ic = _ic_parametreler()
    poz = _kamera_pozu(duzlem_z)

    # Plakayı sola kaydır: sol sütundaki iki delik kadrajın dışına taşsın.
    # Kayma piksel değil METRE olarak verilir ve ölçekten türetilir.
    olcek_m = projeksiyon.piksel_basina_metre(ic, poz, duzlem_z)
    yari_genislik_m = (_GENISLIK / 2.0) * olcek_m
    sutun_araligi = float(
        ayarlar.al(parca_cfg, "parca.delikler.izgara.sutun_araligi_m")
    )
    merkez = (-(yari_genislik_m - sutun_araligi), 0.0)

    kare, merkezler = _kare_ciz(ic, poz, duzlem_z, parca_cfg, merkez)
    dedektor = fabrika.dedektor_yap(vision_cfg, parca_cfg, hucre_cfg)
    tespitler = dedektor.bul(kare, ic, poz)

    kirpilan = [m for m in merkezler if m[0] < merkez[0]]
    saglam = [m for m in merkezler if m[0] > merkez[0]]
    assert kirpilan and saglam, "yerlesim testi anlamsiz kiliyor"

    for merkez_m in kirpilan:
        assert _en_yakin_sapma_mm(tespitler, merkez_m) > 3.0, (
            f"kadraj disina tasan delik {merkez_m} bildirildi"
        )
    for merkez_m in saglam:
        assert _en_yakin_sapma_mm(tespitler, merkez_m) < 0.5, (
            f"saglam delik {merkez_m} kayboldu; eleme fazla genis"
        )


# --- plaka bulunamazsa ---------------------------------------------------


def _plakasiz_kare(ic, poz, duzlem_z, parca_cfg):
    """Plaka konturunun bulunamadığı kare: yüzey tüm kadrajı dolduruyor.

    Konturun alanı beklenenin azami_alan_orani katını (2.5) çok aşar, o
    yüzden plaka süzgeçten geçemez — gerçek hücrede plakanın kadrajı
    doldurması ya da kenardan taşmasıyla aynı durum.
    """
    return _kare_ciz(ic, poz, duzlem_z, parca_cfg, (0.0, 0.0), plaka_ciz=False)


def test_plaka_bulunamazsa_tum_goruntude_araniyor(
    vision_cfg, parca_cfg, hucre_cfg, duzlem_z
) -> None:
    """bulunamazsa_tum_goruntu: true iken delikler yine bulunmalı."""
    ic = _ic_parametreler()
    poz = _kamera_pozu(duzlem_z)
    kare, merkezler = _plakasiz_kare(ic, poz, duzlem_z, parca_cfg)

    dedektor = fabrika.dedektor_yap(vision_cfg, parca_cfg, hucre_cfg)
    tespitler = dedektor.bul(kare, ic, poz)

    assert not [t for t in tespitler if t.tip == TIP_PARCA], "plaka bulunmamaliydi"
    assert len([t for t in tespitler if t.tip == TIP_DELIK]) == len(merkezler)
    for merkez in merkezler:
        assert _en_yakin_sapma_mm(tespitler, merkez) < 0.5


def test_plaka_bulunamazsa_kapaliyken_hic_tespit_yok(
    vision_cfg, parca_cfg, hucre_cfg, duzlem_z
) -> None:
    """Ayar false iken dedektör erken döner — dalın diğer yarısı.

    Bu dal 2026-09-08'e kadar hiç koşulmamıştı. Satranç tahtasının 10 sahte
    leke ürettiği olay (PROJE.md §14) tam buradan gelmişti: plaka
    bulunamayınca tüm görüntü aranıyor ve masadaki her koyu şey aday oluyor.
    """
    kapali = copy.deepcopy(vision_cfg)
    kapali["dedektor"]["plaka"]["bulunamazsa_tum_goruntu"] = False

    ic = _ic_parametreler()
    poz = _kamera_pozu(duzlem_z)
    kare, _ = _plakasiz_kare(ic, poz, duzlem_z, parca_cfg)

    dedektor = fabrika.dedektor_yap(kapali, parca_cfg, hucre_cfg)
    assert dedektor.bul(kare, ic, poz) == []


# --- mercek distorsiyonu -------------------------------------------------
#
# SİMÜLASYONDA BU YOL HİÇ KOŞULMUYOR: sim/pybullet_camera.py iç parametreleri
# render görüş açısından türetiyor ve distorsiyonu (0,0,0,0,0) veriyor. Yani
# vision/projeksiyon.py'nin undistortPoints çağrısı bugüne kadar yalnız
# katsayıların sıfır olduğu durumda sınandı. Gerçek kameraya geçişte
# (PROJE.md Faz 15) ilk kırılacak yer burasıdır; aşağıdaki iki test o yolu
# şimdiden koşturuyor.

_K1 = -0.10  # sıradan bir USB merceğin büyüklük mertebesi (projeksiyon.py)


def _kadraj_kosesi_m(ic_parametreler, kamera_pozu, duzlem_z, parca_cfg):
    """Plakayı kadrajda tutan EN UÇ merkez konumu.

    Distorsiyon görüntü merkezinde neredeyse yoktur; yarıçapın karesiyle
    büyür. Plaka kadrajın ortasındayken k1 = -0.10 bile deliği yalnız 0.30 mm
    kaydırıyor (ölçüldü) — yani ortada yapılan bir sınama düzeltmenin çalışıp
    çalışmadığını AYIRT EDEMEZ. Bu yüzden plaka, tümüyle kadrajda kalacak
    şekilde köşeye kadar itilir. Sınır ölçekten türetilir, elle yazılmaz:
    kadrajın yarısı eksi plakanın yarısı eksi bir delik çapı pay.
    """
    olcek_m = projeksiyon.piksel_basina_metre(
        ic_parametreler, kamera_pozu, duzlem_z
    )
    boyut_m = ayarlar.al(parca_cfg, "parca.govde.boyut_m")
    cap_m = float(ayarlar.al(parca_cfg, "parca.delikler.cap_m"))
    return (
        (_GENISLIK / 2.0) * olcek_m - float(boyut_m[0]) / 2.0 - cap_m,
        (_YUKSEKLIK / 2.0) * olcek_m - float(boyut_m[1]) / 2.0 - cap_m,
    )


def test_distorsiyonlu_kamerada_konumlar_dogru(
    vision_cfg, parca_cfg, hucre_cfg, duzlem_z
) -> None:
    """Katsayılar sıfır olmadığında da delik konumu doğru çıkmalı."""
    ic = _ic_parametreler((_K1, 0.0, 0.0, 0.0, 0.0))
    poz = _kamera_pozu(duzlem_z)
    merkez = _kadraj_kosesi_m(ic, poz, duzlem_z, parca_cfg)
    kare, merkezler = _kare_ciz(ic, poz, duzlem_z, parca_cfg, merkez)

    dedektor = fabrika.dedektor_yap(vision_cfg, parca_cfg, hucre_cfg)
    tespitler = dedektor.bul(kare, ic, poz)

    assert len([t for t in tespitler if t.tip == TIP_DELIK]) == len(merkezler)
    for merkez in merkezler:
        assert _en_yakin_sapma_mm(tespitler, merkez) < 0.5


def test_distorsiyon_yok_sayilirsa_hata_butcesi_asiliyor(
    vision_cfg, parca_cfg, hucre_cfg, duzlem_z
) -> None:
    """Kontrol testi: düzeltme uygulanmazsa sapma gerçekten büyümeli.

    Bu olmadan yukarıdaki test bir şey KANITLAMAZ — düzeltme sessizce
    kaldırılsa bile geçmeye devam edebilirdi. Burada aynı bozuk kare, ideal
    (distorsiyonsuz) iç parametrelerle çözülüyor ve sapmanın §3'ün 3.0 mm'lik
    hata bütçesini aştığı gösteriliyor.
    """
    bozuk_ic = _ic_parametreler((_K1, 0.0, 0.0, 0.0, 0.0))
    ideal_ic = _ic_parametreler()
    poz = _kamera_pozu(duzlem_z)
    merkez = _kadraj_kosesi_m(bozuk_ic, poz, duzlem_z, parca_cfg)
    kare, merkezler = _kare_ciz(bozuk_ic, poz, duzlem_z, parca_cfg, merkez)

    dedektor = fabrika.dedektor_yap(vision_cfg, parca_cfg, hucre_cfg)
    tespitler = dedektor.bul(kare, ideal_ic, poz)

    en_kotu = max(_en_yakin_sapma_mm(tespitler, m) for m in merkezler)
    assert en_kotu > 3.0, (
        f"distorsiyon yok sayildiginda en kotu sapma {en_kotu:.2f} mm; "
        "kontrol testi ayirt edemiyor"
    )


# --- yüzey parlaklığı UZAMSAL bir alan (2026-09-22) ----------------------
#
# `_yuzey_parlakligi` maskenin tamamından TEK 75. persentil döndürüyordu ve
# hem eşiklemeyi hem boş/dolu sınıflandırmasını besliyordu. Gradyan altında
# — plakanın bir ucu diğerinden koyuyken — delik SAYISI doğru kalıyor ama
# konumlar kayıyordu; §3'te ölçülen 2.48 mm, hata bütçesinin %83'ü. Sinsi
# olan buydu: sayıya bakan operatör hiçbir şeyin bozulmadığını sanıyordu.
#
# Burada render yok: gradyan kareye elle uygulanıyor, testler saniyenin
# altında koşuyor.


def _gradyan_uygula(kare: Kare, siddet: float) -> Kare:
    """Soldan sağa doğrusal kararma — `vision/bozunum.parlaklik_gradyani`
    ile aynı biçim, ama o modül ÜRETİM YOLUNDA KOŞMUYOR (AST testiyle
    zorlanıyor) ve testten de import edilemez; o yüzden burada kuruluyor.
    """
    goruntu = kare.renk.astype(np.float32)
    genislik = goruntu.shape[1]
    carpan = np.linspace(1.0, 1.0 - siddet, genislik, dtype=np.float32)
    goruntu *= carpan[None, :, None]
    return Kare(
        renk=np.clip(goruntu, 0, 255).astype(np.uint8),
        derinlik_m=kare.derinlik_m,
        zaman_damgasi_s=kare.zaman_damgasi_s,
    )


def test_parlaklik_alani_duz_isikta_kuresel_degerle_ayni(
    hucre_cfg, parca_cfg, vision_cfg, duzlem_z
) -> None:
    """DÜZ aydınlatmada yerel kestirim, global persentille aynı olmalı.

    Düzeltmenin doğru olduğunun asıl kanıtı budur: bozulmamış sahnede
    hiçbir şey değişmemeli. Bu tutmazsa yapılan şey düzeltme değil,
    eşiklerin sessizce kaydırılmasıdır.
    """
    ic = _ic_parametreler()
    kamera_pozu = _kamera_pozu(duzlem_z)
    # Kamera (0,0)'a tepeden bakıyor (`_kamera_pozu`); plaka oraya konur.
    kare, _ = _kare_ciz(ic, kamera_pozu, duzlem_z, parca_cfg, (0.0, 0.0))

    gri = cv2.cvtColor(kare.renk, cv2.COLOR_BGR2GRAY)
    maske = np.zeros(gri.shape, dtype=np.uint8)
    maske[gri > (_MASA_GRI + _PLAKA_GRI) // 2] = 255

    dedektor = fabrika.dedektor_yap(vision_cfg, parca_cfg, hucre_cfg)
    kuresel = dedektor._yuzey_parlakligi(gri, maske)
    alan = dedektor._yuzey_parlaklik_alani(gri, maske, 40.0, kuresel)

    plaka_icinde = alan[maske > 0]
    assert np.allclose(plaka_icinde, kuresel, atol=1.0), (
        f"duz isikta alan kuresel degerden ayrildi: "
        f"{plaka_icinde.min():.1f}..{plaka_icinde.max():.1f} vs {kuresel:.1f}"
    )


def test_parlaklik_alani_gradyani_izliyor(
    hucre_cfg, parca_cfg, vision_cfg, duzlem_z
) -> None:
    """Gradyan altında alan UZAMSAL olarak değişmeli — tek sayı olamaz."""
    ic = _ic_parametreler()
    kamera_pozu = _kamera_pozu(duzlem_z)
    kare, _ = _kare_ciz(ic, kamera_pozu, duzlem_z, parca_cfg, (0.0, 0.0))
    kare = _gradyan_uygula(kare, 0.4)

    gri = cv2.cvtColor(kare.renk, cv2.COLOR_BGR2GRAY)
    maske = np.zeros(gri.shape, dtype=np.uint8)
    maske[gri > _MASA_GRI + 10] = 255

    dedektor = fabrika.dedektor_yap(vision_cfg, parca_cfg, hucre_cfg)
    kuresel = dedektor._yuzey_parlakligi(gri, maske)
    alan = dedektor._yuzey_parlaklik_alani(gri, maske, 40.0, kuresel)

    icerde = alan[maske > 0]
    yayilim = float(icerde.max() - icerde.min())
    assert yayilim > 10.0, (
        f"alan gradyani izlemiyor; yayilim yalniz {yayilim:.1f} gri seviye"
    )


# NOT — GRADYAN ALTINDA KONUM TESTİ BURADA DEĞİL, `tests/test_dedektor.py`'de.
#
# Önce burada denendi ve ÇALIŞMADI: elle çizilen karede eski kod da yeni kod
# da aynı sapmayı veriyor (0.2548 mm, gradyan 0.0 ile 0.8 arasında
# değişmiyor). Sebep, sentetik karenin kusuru değil doğası: plaka 174, delik
# 17 olarak DÜZ boyanıyor, yani aradaki geçiş bir pikselle bitiyor. Eşiğin
# nereye düştüğü o rampada bir şeyi kıpırdatmıyor. Render'lı karede geçiş
# gölgeyle birlikte birkaç piksele yayılıyor ve 2.48 mm'lik kayma tam orada
# doğuyor.
#
# Kareyi düşecek şekilde çizmek mümkündü ve yapılmadı: o, testin hatayı
# yakalaması değil, hatayı taklit eden bir kare uydurulması olurdu.



# --- tanı: ölçülür ve bildirilir, karara girmez --------------------------
#
# Faz 18 PR 4. Bu bölümdeki hiçbir sayı bir eşiği beslemiyor; testler de
# bunu ayrıca kanıtlıyor (aşağıdaki ilk test).


def test_bul_ve_tani_ayni_tespitleri_veriyor(
    vision_cfg, parca_cfg, hucre_cfg, duzlem_z
) -> None:
    """`bul()` ile `bul_ve_tani()[0]` TAM FLOAT EŞİTLİKTE aynı olmalı.

    Refactor'ün bekçisi: `bul()` artık `bul_ve_tani`'nin ince bir
    sarmalayıcısı ve yüzey parlaklığı `_delikleri_bul`dan yukarı taşındı.
    Yaklaşık karşılaştırma bu testi işe yaramaz kılardı — yakalaması
    gereken kayma zaten son basamaklarda doğar.
    """
    ic = _ic_parametreler()
    poz = _kamera_pozu(duzlem_z)
    kare, _ = _kare_ciz(ic, poz, duzlem_z, parca_cfg, (0.0, 0.0))

    dedektor = fabrika.dedektor_yap(vision_cfg, parca_cfg, hucre_cfg)
    sade = dedektor.bul(kare, ic, poz)
    tanili, tani = dedektor.bul_ve_tani(kare, ic, poz)

    assert len(sade) == len(tanili)
    for a, b in zip(sade, tanili):
        assert a.tip == b.tip
        assert a.poz_dunyada.konum_m == b.poz_dunyada.konum_m
        assert a.guven == b.guven
    assert tani.plaka_bulundu is True


def test_tani_verebilen_sozlesmesi(vision_cfg, parca_cfg, hucre_cfg) -> None:
    """Dedektör isteğe bağlı tanı yeteneğini gerçekten ilan etmeli.

    Çağıran taraf `isinstance(..., TaniVerebilen)` ile soruyor; protokol
    ile uygulama ayrışırsa tanı sessizce hiç üretilmez.
    """
    dedektor = fabrika.dedektor_yap(vision_cfg, parca_cfg, hucre_cfg)
    assert isinstance(dedektor, TaniVerebilen)


def test_doygunluk_orani_olculuyor(
    vision_cfg, parca_cfg, hucre_cfg, duzlem_z
) -> None:
    """Plakanın bilinen bir kesri doygunluğa itilir; oran onu bulmalı."""
    ic = _ic_parametreler()
    poz = _kamera_pozu(duzlem_z)
    kare, _ = _kare_ciz(ic, poz, duzlem_z, parca_cfg, (0.0, 0.0))

    dedektor = fabrika.dedektor_yap(vision_cfg, parca_cfg, hucre_cfg)
    _, temiz = dedektor.bul_ve_tani(kare, ic, poz)
    assert temiz.doygunluk_orani == pytest.approx(0.0, abs=1e-6)

    # Plakanın sol yarısını doyur. Plaka merkezi kadrajın ortasında, yani
    # sol yarı plakanın da sol yarısını kesiyor.
    parlak = kare.renk.copy()
    parlak[:, : _GENISLIK // 2] = np.where(
        parlak[:, : _GENISLIK // 2] == _PLAKA_GRI, 255, parlak[:, : _GENISLIK // 2]
    )
    _, doygun = dedektor.bul_ve_tani(
        Kare(renk=parlak, derinlik_m=None, zaman_damgasi_s=0.0), ic, poz
    )

    assert doygun.doygunluk_orani > 0.3, (
        f"plakanin yarisi 255 iken oran yalniz {doygun.doygunluk_orani:.3f}"
    )
    assert doygun.doygunluk_orani < 0.7


def test_doygunluk_arama_bolgesinden_degil_plakadan_olculuyor(
    vision_cfg, parca_cfg, hucre_cfg, duzlem_z
) -> None:
    """Oran GENİŞLETİLMEMİŞ plaka maskesinden ölçülmeli, arama bölgesinden değil.

    Arama maskesi kenardaki deliği kırpmamak için plakanın dışına bilerek
    taşıyor (`maske_payi_delik_capi_kati`). Oradaki pikseller PLAKADAKİ
    ışığın kırpılıp kırpılmadığı hakkında hiçbir şey söylemez. Aynı ayrım
    PR 2'de yüzey parlaklığı alanında ölçülmüştü ve gözden kaçtığında
    10 turda 13 yanlış tespit üretmişti.

    Sınama iki maskeyi DOĞRUDAN karşılaştırıyor (dosyadaki parlaklık alanı
    testiyle aynı kalıp): taşma bölgesi doyurulur, iki maskenin verdiği
    oran ayrışmalıdır. Kareyi baştan öyle çizmek mümkün değildi — plakanın
    çevresine 255'lik bir bant koymak Otsu'nun ayırdığı kümeyi değiştirir
    ve plakanın konturunu da büyütürdü.
    """
    ic = _ic_parametreler()
    poz = _kamera_pozu(duzlem_z)
    kare, _ = _kare_ciz(ic, poz, duzlem_z, parca_cfg, (0.0, 0.0))

    dedektor = fabrika.dedektor_yap(vision_cfg, parca_cfg, hucre_cfg)
    gri = cv2.cvtColor(kare.renk, cv2.COLOR_BGR2GRAY)
    olcek_m = projeksiyon.piksel_basina_metre(ic, poz, duzlem_z)

    arama = dedektor._plakayi_bul(gri, olcek_m)
    assert arama.kutu is not None

    arama_maskesi = dedektor._delik_arama_maskesi(gri.shape, arama.kutu, olcek_m)
    referans_maske = dedektor._plaka_maskesi(gri.shape, arama.kutu)

    tasma = (arama_maskesi > 0) & (referans_maske == 0)
    assert tasma.any(), "arama maskesi plakanin disina hic tasmamis"
    gri[tasma] = 255

    plakadan = dedektor._doygunluk_orani(gri, referans_maske)
    aramadan = dedektor._doygunluk_orani(gri, arama_maskesi)

    assert plakadan == pytest.approx(0.0, abs=1e-6), (
        f"tasma bolgesi plakaya sayildi: {plakadan:.3f}"
    )
    assert aramadan > 0.2, (
        "test kendini sinamiyor: tasma bolgesi arama maskesinde de gorunmuyor"
    )


def test_olcek_mm_piksel_bildiriliyor(
    vision_cfg, parca_cfg, hucre_cfg, duzlem_z
) -> None:
    """Bildirilen ölçek, projeksiyonun bağımsız hesabıyla aynı olmalı."""
    ic = _ic_parametreler()
    poz = _kamera_pozu(duzlem_z)
    kare, _ = _kare_ciz(ic, poz, duzlem_z, parca_cfg, (0.0, 0.0))

    dedektor = fabrika.dedektor_yap(vision_cfg, parca_cfg, hucre_cfg)
    _, tani = dedektor.bul_ve_tani(kare, ic, poz)

    beklenen = projeksiyon.piksel_basina_metre(ic, poz, duzlem_z)
    assert tani.olcek_m == pytest.approx(beklenen, rel=1e-12)


def test_plaka_koseleri_dunyada_bildiriliyor(
    vision_cfg, parca_cfg, hucre_cfg, duzlem_z
) -> None:
    """Dört köşe DÜNYA koordinatında gelmeli — piksel sızmamalı.

    Kanıt z'dedir: piksel olsaydı üçüncü bileşen olmazdı. Her köşenin z'si
    ışının kestiği düzlemdir, yani plakanın üst yüzeyi.
    """
    ic = _ic_parametreler()
    poz = _kamera_pozu(duzlem_z)
    merkez_m = (0.0, 0.0)
    kare, _ = _kare_ciz(ic, poz, duzlem_z, parca_cfg, merkez_m)

    dedektor = fabrika.dedektor_yap(vision_cfg, parca_cfg, hucre_cfg)
    tespitler = dedektor.bul(kare, ic, poz)
    plaka = next(t for t in tespitler if t.tip == TIP_PARCA)

    koseler = plaka.nitelikler["koseler_dunyada"]
    assert len(koseler) == 4
    for kose in koseler:
        assert len(kose) == 3
        assert kose[2] == pytest.approx(duzlem_z, abs=1e-9)

    boyut_m = ayarlar.al(parca_cfg, "parca.govde.boyut_m")
    yari_x, yari_y = float(boyut_m[0]) / 2.0, float(boyut_m[1]) / 2.0
    for kose in koseler:
        assert abs(abs(kose[0] - merkez_m[0]) - yari_x) < 0.002
        assert abs(abs(kose[1] - merkez_m[1]) - yari_y) < 0.002


def test_plaka_yokken_tani_yine_uretiliyor(
    vision_cfg, parca_cfg, hucre_cfg, duzlem_z
) -> None:
    """Plaka bulunamadığında tanı SUSMAMALI.

    Operatörün sayılara en çok ihtiyaç duyduğu an tam olarak budur: ekranda
    "plaka yok"tan başka bir şey yoksa kadraj mı, ışık mı, beyan mı yanlış
    söylenmemiş olur.
    """
    ic = _ic_parametreler()
    poz = _kamera_pozu(duzlem_z)
    # Plaka hiç çizilmiyor: tüm kare düz plaka grisi, kontur yok.
    kare, _ = _kare_ciz(ic, poz, duzlem_z, parca_cfg, (0.0, 0.0), plaka_ciz=False)

    dedektor = fabrika.dedektor_yap(vision_cfg, parca_cfg, hucre_cfg)
    _, tani = dedektor.bul_ve_tani(kare, ic, poz)

    assert tani.plaka_bulundu is False
    assert tani.olcek_m > 0.0
    assert tani.yuzey_parlakligi > 0.0
    assert 0.0 <= tani.doygunluk_orani <= 1.0


def test_dusen_adayin_kenarlari_bildiriliyor(
    vision_cfg, parca_cfg, hucre_cfg, duzlem_z
) -> None:
    """Beyan 10 kat büyükse plaka elenir — ve ELENEN ADAY bildirilmeli.

    `arayuz/form.py:17-19`'un işaret ettiği boşluk budur: plaka boyu için
    çapraz kontrol yok, 0.12 yerine 12 yazılırsa dedektör alan süzgecini
    geçemez ve "sebebi operatöre hiç anlatılmaz". Elenen adayın dünya
    ölçüsü o cümleyi kurabilen tek sayıdır.
    """
    ic = _ic_parametreler()
    poz = _kamera_pozu(duzlem_z)
    kare, _ = _kare_ciz(ic, poz, duzlem_z, parca_cfg, (0.0, 0.0))

    gercek_boyut_m = ayarlar.al(parca_cfg, "parca.govde.boyut_m")
    sisirilmis = copy.deepcopy(parca_cfg)
    sisirilmis["parca"]["govde"]["boyut_m"] = [
        float(gercek_boyut_m[0]) * 10.0,
        float(gercek_boyut_m[1]) * 10.0,
        float(gercek_boyut_m[2]),
    ]

    dedektor = fabrika.dedektor_yap(vision_cfg, sisirilmis, hucre_cfg)
    tespitler, tani = dedektor.bul_ve_tani(kare, ic, poz)

    assert not [t for t in tespitler if t.tip == TIP_PARCA], (
        "10 kat sisirilmis beyanda plaka BULUNMAMALIYDI"
    )
    assert tani.plaka_bulundu is False
    assert tani.en_buyuk_aday_kenarlari_m is not None

    uzun_m, kisa_m = tani.en_buyuk_aday_kenarlari_m
    assert uzun_m == pytest.approx(float(gercek_boyut_m[0]), abs=0.004)
    assert kisa_m == pytest.approx(float(gercek_boyut_m[1]), abs=0.004)


# --- eleme sayaçları (Faz 18 PR 6a) --------------------------------------
#
# Sayaçlar TEŞHİSTİR: hiçbiri bir eşiğe geri beslenmez. Testlerin sınadığı
# şey de bu -- sayı doğru mu, ve tespitler sayaç eklendikten sonra AYNI mı.


def test_eleme_sayaclari_bozulmamis_sahnede_toplami_tutturuyor(
    vision_cfg, parca_cfg, hucre_cfg, duzlem_z
) -> None:
    """Dört kapı + kabul edilenler, ham kontur sayısına EŞİT olmalı.

    Toplam tutmazsa bir eleme yolu sayılmıyor demektir ve 6a'nın çözdüğü
    sorun (sessizce düşen aday) geri gelmiş demektir.
    """
    ic = _ic_parametreler()
    poz = _kamera_pozu(duzlem_z)
    kare, merkezler = _kare_ciz(ic, poz, duzlem_z, parca_cfg, (0.0, 0.0))

    dedektor = fabrika.dedektor_yap(vision_cfg, parca_cfg, hucre_cfg)
    _tespitler, tani = dedektor.bul_ve_tani(kare, ic, poz)

    eleme = tani.delik_elemesi
    assert eleme is not None
    toplam = (
        eleme.alan_disi
        + eleme.kirpilan
        + eleme.merkez_yok
        + eleme.projeksiyon_hatasi
        + eleme.kabul
    )
    assert toplam == eleme.kontur, f"eleme toplami tutmuyor: {eleme}"
    assert eleme.kabul == len(merkezler)


def test_plaka_bulunamazsa_eleme_None_kaliyor(
    vision_cfg, parca_cfg, hucre_cfg, duzlem_z
) -> None:
    """"Hiç aranmadı" ile "arandı, hepsi elendi" ayrı şeyler.

    Sıfır göstermek ikincisini söylerdi ve operatör deliklerin arandığını
    ama bulunamadığını sanırdı; oysa plaka yoksa delik hiç aranmıyor.
    """
    cfg = copy.deepcopy(vision_cfg)
    cfg["dedektor"]["plaka"]["bulunamazsa_tum_goruntu"] = False
    ic = _ic_parametreler()
    poz = _kamera_pozu(duzlem_z)
    kare, _ = _plakasiz_kare(ic, poz, duzlem_z, parca_cfg)

    dedektor = fabrika.dedektor_yap(cfg, parca_cfg, hucre_cfg)
    _tespitler, tani = dedektor.bul_ve_tani(kare, ic, poz)

    assert tani.plaka_bulundu is False
    assert tani.delik_elemesi is None


def test_beyan_edilen_cap_yanlissa_eleme_ALAN_kapisini_gosteriyor(
    vision_cfg, parca_cfg, hucre_cfg, duzlem_z
) -> None:
    """Sayaçların işe yaradığı asıl an: operatör çapı yanlış beyan etti.

    Gerçek hücrede görünen şey "delik bulunamadı" olurdu ve sebebi
    söylenemezdi. Çap dört katına çıkarıldığında beklenen alan 16 kat
    büyür, gerçek delikler alan süzgecine takılır ve sayaç bunu ADIYLA
    söyler.
    """
    ic = _ic_parametreler()
    poz = _kamera_pozu(duzlem_z)
    kare, _ = _kare_ciz(ic, poz, duzlem_z, parca_cfg, (0.0, 0.0))

    yanlis_parca = copy.deepcopy(parca_cfg)
    gercek_cap = float(ayarlar.al(parca_cfg, "parca.delikler.cap_m"))
    yanlis_parca["parca"]["delikler"]["cap_m"] = gercek_cap * 4.0

    dedektor = fabrika.dedektor_yap(vision_cfg, yanlis_parca, hucre_cfg)
    _tespitler, tani = dedektor.bul_ve_tani(kare, ic, poz)

    eleme = tani.delik_elemesi
    assert eleme is not None
    assert eleme.kabul == 0, "yanlis capla delik kabul edilmemeliydi"
    assert eleme.alan_disi > 0, f"eleme ALAN kapisinda gorunmuyor: {eleme}"


def test_eleme_ozeti_kare_basina_TEK_satir_yaziliyor(
    vision_cfg, parca_cfg, hucre_cfg, duzlem_z, caplog
) -> None:
    """Aday başına satır günlüğü kullanılamaz hâle getirirdi.

    Bozulmamış sahnede bile kare başına onlarca leke eleniyor; sınanan şey
    özetin TEK satır olduğu.
    """
    ic = _ic_parametreler()
    poz = _kamera_pozu(duzlem_z)
    kare, _ = _kare_ciz(ic, poz, duzlem_z, parca_cfg, (0.0, 0.0))
    dedektor = fabrika.dedektor_yap(vision_cfg, parca_cfg, hucre_cfg)

    with caplog.at_level("INFO", logger="vision.plaka_dedektoru"):
        dedektor.bul_ve_tani(kare, ic, poz)

    satirlar = [k for k in caplog.records if "delik_elemesi" in k.message]
    assert len(satirlar) == 1, f"kare basina tek satir bekleniyordu: {satirlar}"
    assert "kabul=" in satirlar[0].message and "projeksiyon_hatasi=" in satirlar[0].message
