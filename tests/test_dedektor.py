"""Plaka dedektörünün testleri.

Testler render ettiği için pahalıdır (tek kare ~0.65 s, yazılım oluşturucu),
bu yüzden az sayıda yerleşimle çalışırlar. Yüz turluk asıl ölçüm
app/olcum.py'nin işidir.

Sapma eşikleri tahminle değil ÖLÇÜLEREK konuldu. ÖLÇÜM 2026-09-05'te KÜÇÜK
PLAKA VE YENİ KOLLA TEKRARLANDI (app/olcum.py, 100 tur / 600 tespit):

    ham tespit    ortalama 0.047 mm · medyan 0.042 · en kötü 0.210
    oturtulmuş    ortalama 0.020 mm · en kötü 0.054
    kaçırılan 0 · yanlış tespit 0 · yanlış sınıflandırma 0 · kimlik %100

Eski sayı 0.082 / 0.393 mm idi (tam boy plaka, eski kol). Ölçek 0.78'den
0.54 mm/piksele iyileşti (1.4 kat) ve sapma 1.7-1.9 kat düştü — config/cell.yaml
tarama bölümünün "benzer oranda düşmesi BEKLENİR" öngörüsü ÖLÇÜLEREK
doğrulandı, yani değişen tek şey gerçekten ölçekti.

Buradaki eşikler ölçülenin birkaç katı; gerçek bir bozulma (ör. asal nokta
kayması geri gelirse ortalama 0.78 mm'ye çıkıyor) eşiği rahatça aşar.
"""

from __future__ import annotations

import ast
import copy
import math
import pathlib

import numpy as np
import pytest

from common import ayarlar, fabrika
from driver.base import DurumKodu, Poz, RobotDriver
from vision.detector import (
    DURUM_BOS,
    DURUM_DOLU,
    TIP_DELIK,
    TIP_PARCA,
    DedektorHatasi,
    Detector,
    Tespit,
)

# BU DOSYA AĞIR: PyBullet bağlantısı kuruyor ve/veya kare render ediyor
# (Faz 18 PR 6g). `pytest -m "not agir"` ile dışarıda bırakılabilir.
pytestmark = pytest.mark.agir


# Regresyon sınırları AYARDAN gelir, burada sabit durmaz (docs/CODING_RULES.md "kodda
# sabit sayı olmaz"). Ölçüm günlüğü ve her sınırın payı config/regresyon.yaml
# içinde; oraya bakılmadan bu sayılar değiştirilmemeli.
#
# 2026-09-21'e kadar bu iki sayı burada 0.30 / 1.00 olarak duruyordu ve
# ölçülenin 5-6 katıydı: dedektörün doğruluğu o kadar bozulabilir, CI yine
# yeşil kalırdı. Daraltmanın ön koşulu belirlenimciliğin ÖLÇÜLMESİYDİ ve
# ölçüldü (aynı yerleşim 5 tekrar: fark 4e-8 mm; ayrı süreç: birebir aynı).
_REGRESYON_CFG = ayarlar.yukle("regresyon.yaml")
_ORTALAMA_ESIK_MM = float(
    ayarlar.al(_REGRESYON_CFG, "dedektor.sabit_yerlesim.azami_ortalama_sapma_mm")
)
_EN_KOTU_ESIK_MM = float(
    ayarlar.al(_REGRESYON_CFG, "dedektor.sabit_yerlesim.azami_en_kotu_sapma_mm")
)
_ARTIK_RMS_ESIK_MM = float(
    ayarlar.al(_REGRESYON_CFG, "dedektor.sabit_yerlesim.azami_artik_rms_mm")
)
# Rastgele yerleşim zarfın her yerini deniyor ve kuyruk oradan geliyor;
# sabit yerleşimden ayrı ve daha gevşek bir sınır bu yüzden.
_RASTGELE_EN_KOTU_ESIK_MM = float(
    ayarlar.al(_REGRESYON_CFG, "dedektor.rastgele_yerlesim.azami_en_kotu_sapma_mm")
)


# `robot_cfg` tests/conftest.py'den; `hucre_cfg` burada EZİLİYOR çünkü bu
# dosya uçtaki kamerayı sınıyor (Faz 18 PR 6g).
@pytest.fixture(scope="module")
def hucre_cfg(hucre_ayari) -> dict:
    cfg = hucre_ayari()
    cfg["kamera"]["mod"] = "ucta"
    return cfg


@pytest.fixture(scope="module")
def parca_cfg(hucre_cfg: dict) -> dict:
    """Dedektöre HÜCREDEKİ parçanın tarifi verilir, sabit bir dosya adı değil.

    Sahneyi kuran da (sim/sahne.py) dedektöre ne aradığını söyleyen de aynı
    dosyayı okumak zorunda. Ayrı yazıldıklarında hiçbir şey patlamaz: dedektör
    yanlış ölçüde bir plaka arar, kontur alan süzgecini geçemez ve bütün
    tespit sessizce boşa düşer. Faz 8'de tam bu oldu — hücre plaka_kucuk'e
    geçti, test dosyası plaka.yaml'da kaldı.
    """
    return ayarlar.yukle(ayarlar.al(hucre_cfg, "hucre.parca.tanim_dosyasi"))


@pytest.fixture(scope="module")
def vision_cfg() -> dict:
    return ayarlar.yukle("vision.yaml")


@pytest.fixture(scope="module")
def hucre(robot_cfg: dict, hucre_cfg: dict, parca_cfg: dict, vision_cfg: dict):
    """Tarama pozuna gitmiş kol, kamera, sahne ve dedektör.

    Modül kapsamlı: kolu her test için yeniden hareket ettirmek gereksiz,
    testler yalnız parçayı taşıyor.
    """
    kol: RobotDriver = fabrika.robot_surucusu_yap(robot_cfg, hucre_cfg)
    kol.baglan()
    kamera = fabrika.kamera_yap(hucre_cfg, kol)
    kamera.baglan()
    parca_sahnesi = fabrika.parca_sahnesi_yap(hucre_cfg, kol)
    dedektor = fabrika.dedektor_yap(vision_cfg, parca_cfg, hucre_cfg)

    kol.eklem_git(ayarlar.al(robot_cfg, "robot.baslangic_eklem_acilari_rad"))
    while not kol.bitti_mi():
        pass
    tarama = ayarlar.al(hucre_cfg, "tarama.pozlar")[0]
    kol.poz_git(Poz.rpy_den(ayarlar.al(tarama, "konum_m"), ayarlar.al(tarama, "rpy_rad")))
    while not kol.bitti_mi():
        pass
    assert kol.durum_al().durum is DurumKodu.HAZIR, "tarama pozuna gidilemedi"

    yield parca_sahnesi, kamera, dedektor

    kamera.kes()
    kol.kes()


def _bul(hucre, poz_dunyada: Poz | None = None):
    """Parçayı yerleştirir, bir kare alır ve tespitleri döndürür."""
    parca_sahnesi, kamera, dedektor = hucre
    parca_sahnesi.yerlestir(poz_dunyada)
    kamera_pozu_dunyada = kamera.poz_al_dunyada()
    kare = kamera.kare_al()
    tespitler = dedektor.bul(kare, kamera.ic_parametreler(), kamera_pozu_dunyada)
    return parca_sahnesi, tespitler


def _yatay_sapma_mm(tespit: Tespit, delik) -> float:
    return (
        math.dist(
            tespit.poz_dunyada.konum_m[:2], delik.merkez_pozu_dunyada.konum_m[:2]
        )
        * 1000.0
    )


def _yerlesim(hucre_cfg: dict, parca_cfg: dict, kose: str) -> tuple[list[float], float]:
    """Parçanın gezinme zarfından üç belirlenimci yerleşim türetir.

    Zarf parça tarifinde durur (simulasyon.yerlesim.rastgele); yükseklik
    hücrenin çalışma yüzeyi artı plaka kalınlığının yarısıdır — sim/sahne.py
    parçayı tam oraya koyar. Hiçbiri burada elle yazılmaz.
    """
    aralik = ayarlar.al(parca_cfg, "simulasyon.yerlesim.rastgele")
    x_alt, x_ust = (float(deger) for deger in ayarlar.al(aralik, "x_araligi_m"))
    y_alt, y_ust = (float(deger) for deger in ayarlar.al(aralik, "y_araligi_m"))
    yaw_alt, yaw_ust = (
        float(deger) for deger in ayarlar.al(parca_cfg, "parca.yonelim_onceli.yaw_araligi_rad")
    )
    z = float(ayarlar.al(hucre_cfg, "hucre.calisma_yuzeyi_yuksekligi_m")) + float(
        ayarlar.al(parca_cfg, "parca.govde.boyut_m")[2]
    ) / 2.0

    yerlesimler = {
        "merkez": ([(x_alt + x_ust) / 2.0, (y_alt + y_ust) / 2.0, z], 0.0),
        "yakin_kose": ([x_alt, y_alt, z], yaw_ust * 0.8),
        "uzak_kose": ([x_ust, y_ust, z], yaw_alt * 0.9),
    }
    return yerlesimler[kose]


def _eslestir(tespitler, gercek_delikler):
    """Her gerçek deliği en yakın tespitle eşler; (delik, tespit, sapma_mm)."""
    delik_tespitleri = [t for t in tespitler if t.tip == TIP_DELIK]
    eslesmeler = []
    for delik in gercek_delikler:
        if not delik_tespitleri:
            break
        en_yakin = min(delik_tespitleri, key=lambda t: _yatay_sapma_mm(t, delik))
        eslesmeler.append((delik, en_yakin, _yatay_sapma_mm(en_yakin, delik)))
    return eslesmeler


# --- arayüz uyumu --------------------------------------------------------


def test_dedektor_soyut_arayuzu_uygular(
    vision_cfg: dict, parca_cfg: dict, hucre_cfg: dict
) -> None:
    """Fabrika soyut tipte nesne verir; üst katman somut sınıfı görmez."""
    dedektor = fabrika.dedektor_yap(vision_cfg, parca_cfg, hucre_cfg)
    assert isinstance(dedektor, Detector)
    assert callable(dedektor.bul)


def test_tespitte_piksel_bilgisi_yok(hucre) -> None:
    """Dedektör piksel değil dünya koordinatı döndürür (PROJE.md §4).

    Piksel alanı sızarsa üst katman ona bakmaya başlar ve gerçek kameraya
    geçişte her şey kırılır.
    """
    _, tespitler = _bul(hucre)
    assert tespitler
    for tespit in tespitler:
        alanlar = set(tespit.nitelikler)
        assert not any("piksel" in ad for ad in alanlar), alanlar
        # Konum metre cinsinden dünya koordinatıdır; piksel olsaydı yüzlerce
        # büyüklüğünde olurdu.
        assert all(abs(bilesen) < 10.0 for bilesen in tespit.poz_dunyada.konum_m)


# --- tespit doğruluğu ----------------------------------------------------


def test_butun_delikler_bulunuyor(hucre) -> None:
    parca_sahnesi, tespitler = _bul(hucre)
    delik_tespitleri = [t for t in tespitler if t.tip == TIP_DELIK]
    assert len(delik_tespitleri) == len(parca_sahnesi.delikler())


def test_plaka_da_bulunuyor(hucre) -> None:
    _, tespitler = _bul(hucre)
    assert sum(1 for t in tespitler if t.tip == TIP_PARCA) == 1


@pytest.mark.parametrize("kose", ["merkez", "yakin_kose", "uzak_kose"])
def test_bilinen_yerlesimde_sapma_esik_icinde(hucre, hucre_cfg, parca_cfg, kose) -> None:
    """Sapma milimetre olarak ölçülür ve eşikle karşılaştırılır.

    Yerleşimler elle DEĞİL, parça tarifindeki gezinme zarfının köşelerinden
    türetilir; üçü birlikte görüş alanının merkezini ve kenarlarını dener.
    Elle yazılmış dünya koordinatları hücre yerleşimi değiştiğinde (Faz 8'de
    değişti) sessizce zarfın dışına düşüyordu.
    """
    konum_m, yaw_rad = _yerlesim(hucre_cfg, parca_cfg, kose)
    parca_sahnesi, tespitler = _bul(hucre, Poz.rpy_den(konum_m, [0.0, 0.0, yaw_rad]))
    eslesmeler = _eslestir(tespitler, parca_sahnesi.delikler())
    assert len(eslesmeler) == len(parca_sahnesi.delikler())

    sapmalar = [sapma for _, _, sapma in eslesmeler]
    ortalama = sum(sapmalar) / len(sapmalar)
    assert ortalama <= _ORTALAMA_ESIK_MM, f"ortalama sapma {ortalama:.3f} mm"
    assert max(sapmalar) <= _EN_KOTU_ESIK_MM, f"en kotu sapma {max(sapmalar):.3f} mm"


@pytest.mark.parametrize("kose", ["merkez", "yakin_kose", "uzak_kose"])
def test_oturtma_artigi_sinir_icinde(
    hucre, hucre_cfg, parca_cfg: dict, vision_cfg: dict, kose
) -> None:
    """Oturtma artığının MUTLAK sınırı — göreli testin yakalayamadığı şey.

    `test_oturtulmus_konum_ham_tespitten_iyi` yalnız "oturtulmuş < ham" diyor
    ve bu, KİMLİK KAYBINI görmez: yaw önceli kaldırıldığında ham tespit bit
    düzeyinde aynı kalmıştı, oturtulmuş sapma 0.0196 mm'den 37.58 mm'ye
    çıkmıştı. Ham iyiyken oturtma çökebilir ve göreli karşılaştırma yine
    geçerdi.

    Yerleşim BELİRLENİMCİ olanlardan seçiliyor (rastgele değil): sınırın sıkı
    tutulabilmesi buna bağlı. Ölçülen artık RMS — merkez 0.0330 mm,
    yakın köşe 0.0674 mm, uzak köşe 0.0779 mm.
    """
    from common import parca_modeli
    from vision import eslestirici

    konum_m, yaw_rad = _yerlesim(hucre_cfg, parca_cfg, kose)
    _, tespitler = _bul(hucre, Poz.rpy_den(konum_m, [0.0, 0.0, yaw_rad]))

    oturtma = eslestirici.oturt(tespitler, parca_modeli.yukle(parca_cfg), vision_cfg)
    assert oturtma.gecerli, f"oturtma gecersiz: {oturtma.sebep}"
    assert not oturtma.belirsiz, "oturtma belirsiz; kimlik guvenilmez"

    artik_rms_mm = oturtma.artik_rms_m * 1000.0
    assert artik_rms_mm <= _ARTIK_RMS_ESIK_MM, (
        f"{kose}: oturtma artigi {artik_rms_mm:.4f} mm, "
        f"sinir {_ARTIK_RMS_ESIK_MM} mm"
    )


# --- parlaklık gradyanı: SESSİZ kayma (2026-09-22) -----------------------


def _gradyan_uygula(kare, siddet: float):
    """Soldan sağa doğrusal kararma — tek yönlü aydınlatmanın karşılığı.

    `vision/bozunum.py` burada import EDİLEMEZ: bir AST testi onu yalnız
    `app/dayaniklilik_olcum.py` ve kendi testine açık tutuyor, çünkü modül
    üretim yolunda koşmamalı. Biçim aynı, dört satır.
    """
    from driver.camera import Kare

    goruntu = kare.renk.astype(np.float32)
    carpan = np.linspace(1.0, 1.0 - siddet, goruntu.shape[1], dtype=np.float32)
    return Kare(
        renk=np.clip(goruntu * carpan[None, :, None], 0, 255).astype(np.uint8),
        derinlik_m=kare.derinlik_m,
        zaman_damgasi_s=kare.zaman_damgasi_s,
    )


@pytest.mark.parametrize("kose", ["merkez", "uzak_kose"])
def test_gradyan_altinda_konumlar_kaymiyor(
    hucre, hucre_cfg, parca_cfg: dict, kose
) -> None:
    """ASIL REGRESYON TESTİ — §3'ün dayanıklılık tablosundaki SESSİZ satır.

    Gradyan 0.4'te (plakanın bir kenarı %40 karanlık) delik SAYISI doğru
    kalıyordu; kayan şey KONUMDU: 2.48 mm, hata bütçesinin %83'ü. Sayıya
    bakan operatör hiçbir şeyin bozulmadığını sanardı — tablodaki "sinsi"
    kelimesi bunu anlatıyor.

    Sebep dedektörde tek satırdı: yüzey parlaklığı maskenin TAMAMINDAN tek
    bir 75. persentil olarak alınıyordu. Karanlık uçta eşik fazla yüksek
    kalıp leke şişer, aydınlık uçta fazla düşük kalıp incelir; ağırlık
    merkezi iki uçta iki yöne kayar.

    Bu test sentetik karede YAZILAMADI (gerekçesi
    tests/test_dedektor_sentetik.py sonunda): elle çizilen plakada geçiş tek
    piksellik olduğu için eski kod da aynı sapmayı veriyor.
    """
    gradyan_cfg = ayarlar.al(_REGRESYON_CFG, "dedektor.gradyan")
    siddet = float(ayarlar.al(gradyan_cfg, "siddet"))
    sinir_mm = float(ayarlar.al(gradyan_cfg, "azami_en_kotu_sapma_mm"))

    parca_sahnesi, kamera, dedektor = hucre
    konum_m, yaw_rad = _yerlesim(hucre_cfg, parca_cfg, kose)
    parca_sahnesi.yerlestir(Poz.rpy_den(konum_m, [0.0, 0.0, yaw_rad]))

    kamera_pozu_dunyada = kamera.poz_al_dunyada()
    bozuk = _gradyan_uygula(kamera.kare_al(), siddet)
    tespitler = dedektor.bul(bozuk, kamera.ic_parametreler(), kamera_pozu_dunyada)

    eslesmeler = _eslestir(tespitler, parca_sahnesi.delikler())
    assert len(eslesmeler) == len(parca_sahnesi.delikler()), (
        "gradyan altinda delik sayisi degisti"
    )

    en_kotu = max(sapma for _, _, sapma in eslesmeler)
    assert en_kotu <= sinir_mm, (
        f"{kose}: gradyan {siddet} altinda en kotu sapma {en_kotu:.3f} mm, "
        f"sinir {sinir_mm} mm"
    )


def test_dolu_delikler_bos_sanilmiyor(hucre) -> None:
    """Dolu deliği boş sanmak kolu vidanın üstüne gönderir; en pahalı hata."""
    parca_sahnesi, tespitler = _bul(hucre)
    for delik, tespit, _ in _eslestir(tespitler, parca_sahnesi.delikler()):
        assert tespit.durum() == delik.durum, f"{delik.ad}: {tespit.durum()} != {delik.durum}"
    assert any(d.durum == DURUM_DOLU for d in parca_sahnesi.delikler())
    assert any(d.durum == DURUM_BOS for d in parca_sahnesi.delikler())


def test_plaka_acisi_gercekle_tutarli(hucre, hucre_cfg, parca_cfg) -> None:
    konum_m, _ = _yerlesim(hucre_cfg, parca_cfg, "merkez")
    parca_sahnesi, tespitler = _bul(hucre, Poz.rpy_den(konum_m, [0.0, 0.0, 0.3]))
    plaka = next(t for t in tespitler if t.tip == TIP_PARCA)
    fark_derece = math.degrees(
        plaka.poz_dunyada.aci_farki_rad(parca_sahnesi.parca_pozu_dunyada())
    )
    assert fark_derece < 2.0, f"plaka aci sapmasi {fark_derece:.2f} derece"


def test_farkli_yerlesimlerde_kararli(hucre) -> None:
    """Ardışık rastgele yerleşimlerde tespit sayısı ve sapma bozulmuyor."""
    for _ in range(4):
        parca_sahnesi, tespitler = _bul(hucre)
        eslesmeler = _eslestir(tespitler, parca_sahnesi.delikler())
        assert len(eslesmeler) == len(parca_sahnesi.delikler())
        assert (
            max(sapma for _, _, sapma in eslesmeler) <= _RASTGELE_EN_KOTU_ESIK_MM
        )


def test_bos_masada_delik_bildirilmiyor(hucre) -> None:
    """Parça yoksa boş liste döner — bu hata değil, olağan bir sonuçtur."""
    parca_sahnesi, kamera, dedektor = hucre
    parca_sahnesi.yerlestir()
    parca_sahnesi.kaldir()

    kamera_pozu_dunyada = kamera.poz_al_dunyada()
    tespitler = dedektor.bul(
        kamera.kare_al(), kamera.ic_parametreler(), kamera_pozu_dunyada
    )
    assert not [t for t in tespitler if t.tip == TIP_DELIK]


# --- eşleştirme entegrasyonu ---------------------------------------------
#
# Buradaki testler hattın tamamını koşar: render -> dedektör -> eşleştirici
# -> hedef listesi. Birim testleri (test_eslestirici.py) sentetik veriyle
# matematiği sınar; bunlar gerçek görüntüde kimliğin tutup tutmadığını sınar.


def test_kimlikler_gercek_goruntude_dogru(hucre, parca_cfg: dict, vision_cfg: dict) -> None:
    """Her tespit DOĞRU deliğe bağlanıyor mu — bu adımın asıl kazancı."""
    from common import parca_modeli
    from vision import eslestirici

    model = parca_modeli.yukle(parca_cfg)
    parca_sahnesi, tespitler = _bul(hucre)
    oturtma = eslestirici.oturt(tespitler, model, vision_cfg)

    assert oturtma.gecerli, f"oturtma basarisiz: {oturtma.sebep}"
    assert not oturtma.belirsiz
    assert len(oturtma.eslesenler) == len(parca_sahnesi.delikler())

    gercekler = {delik.ad: delik for delik in parca_sahnesi.delikler()}
    for eslesen in oturtma.eslesenler:
        gercek = gercekler[eslesen.model.ad]
        sapma_m = math.dist(
            gercek.merkez_pozu_dunyada.konum_m[:2],
            eslesen.tespit.poz_dunyada.konum_m[:2],
        )
        # Doğru deliğe bağlandıysa sapma delik yarıçapından çok küçük olmalı;
        # komşuya bağlanmış olsaydı en az bir delik aralığı (70 mm) çıkardı.
        assert sapma_m < gercek.cap_m / 2.0, (
            f"{eslesen.model.ad} yanlis lekeye baglandi: {sapma_m * 1000:.2f} mm"
        )


def test_oturtulmus_konum_ham_tespitten_iyi(hucre, parca_cfg: dict, vision_cfg: dict) -> None:
    """sqrt(n) kazancı gerçek görüntüde de görünüyor mu.

    Ölçülen: ham 0.078 mm ort / 0.297 mm en kötü, oturtulmuş 0.033 / 0.101 mm.
    Tek bir deliğin gürültüsü yerine bütün deliklerin ortalaması kullanılıyor.
    """
    from common import parca_modeli
    from kinematics import cerceveler
    from vision import eslestirici

    model = parca_modeli.yukle(parca_cfg)
    ust_yuzey_z_parcada = model.govde_boyut_m[2] / 2.0

    ham_toplam = oturtulmus_toplam = 0.0
    sayac = 0
    for _ in range(3):
        parca_sahnesi, tespitler = _bul(hucre)
        oturtma = eslestirici.oturt(tespitler, model, vision_cfg)
        assert oturtma.gecerli

        gercekler = {delik.ad: delik for delik in parca_sahnesi.delikler()}
        for eslesen in oturtma.eslesenler:
            gercek_xy = gercekler[eslesen.model.ad].merkez_pozu_dunyada.konum_m[:2]
            oturtulmus = cerceveler.carp(
                oturtma.parca_pozu_dunyada,
                Poz(
                    konum_m=(*eslesen.model.merkez_xy_parcada_m, ust_yuzey_z_parcada),
                    yonelim_quat=(0.0, 0.0, 0.0, 1.0),
                ),
            )
            ham_toplam += math.dist(gercek_xy, eslesen.tespit.poz_dunyada.konum_m[:2])
            oturtulmus_toplam += math.dist(gercek_xy, oturtulmus.konum_m[:2])
            sayac += 1

    assert oturtulmus_toplam < ham_toplam, (
        f"oturtma iyilestirmedi: ham {ham_toplam / sayac * 1000:.4f} mm, "
        f"oturtulmus {oturtulmus_toplam / sayac * 1000:.4f} mm"
    )


def test_pim_deligi_hedef_listesine_girmiyor(hucre, parca_cfg: dict, vision_cfg: dict) -> None:
    """Uçtan uca: gerçek görüntüde pim deliği boş bulunuyor ama hedef olmuyor."""
    from common import parca_modeli
    from vision import eslestirici
    from yetenek import hedefler

    model = parca_modeli.yukle(parca_cfg)
    parca_sahnesi, tespitler = _bul(hucre)
    oturtma = eslestirici.oturt(tespitler, model, vision_cfg)
    liste = hedefler.sec(oturtma, model, vision_cfg)

    assert liste.gecerli
    pim_adlari = {delik.ad for delik in model.delikler if not delik.hedef}
    assert pim_adlari, "tarif dosyasinda hic hedef disi delik yok; test anlamsiz"
    assert not (pim_adlari & {hedef.model_adi for hedef in liste.hedefler})

    # Pim deliği görüntüde BULUNMUŞ olmalı — atlanmasının sebebi tipi, kaçırılmış
    # olması değil. İkisi karışırsa dedektör bozulduğunda test yine yeşil kalır.
    atlananlar = {atlanan.model_adi: atlanan.sebep for atlanan in liste.atlananlar}
    for ad in pim_adlari:
        assert atlananlar.get(ad) == hedefler.SEBEP_TIP_HEDEF_DEGIL

    # Dolu delikler de hedef değildir.
    dolu_adlari = {
        delik.ad for delik in parca_sahnesi.delikler() if delik.durum == DURUM_DOLU
    }
    assert not (dolu_adlari & {hedef.model_adi for hedef in liste.hedefler})
    assert liste.hedefler, "hic hedef kalmadi; test anlamsiz"


# --- ayar şeması: parca.* / simulasyon.* ayrımı (Faz B, B0) ---------------
#
# Bu testler render etmez, saniyenin altında koşarlar. Koruduğu şey bir sayı
# değil bir SINIR: parça tarifi ikiye ayrıldı ve ayrımın kod tarafında da
# tutulması gerekiyor.


def test_calisma_yuzeyi_masa_ustuyle_ayni(hucre_cfg: dict) -> None:
    """Çalışma yüzeyi yüksekliği masa kutusunun üst yüzeyiyle aynı olmalı.

    Bu sayı iki yerde duruyor: bir kez açık değer olarak, bir kez de masa
    kutusunun geometrisinden türeyerek. Kaçınılmaz, çünkü masa sahnenin
    mobilyası, yüzey yüksekliği ise dedektörün ışını kestiği düzlem.

    Ayrışırlarsa hiçbir şey PATLAMAZ: dedektör yanlış düzlemle keser ve bütün
    delik konumları sessizce kayar. Eğik bakışta kayma yüzey hatasıyla doğru
    orantılıdır — 1 cm'lik masa yüksekliği hatası, 40 derece geliş açısında
    ~8 mm konum hatası demektir, yani 3.0 mm'lik bütçenin iki katı.
    """
    masalar = [
        kutu
        for kutu in ayarlar.al(hucre_cfg, "hucre.kutular")
        if ayarlar.al(kutu, "ad") == "masa"
    ]
    assert len(masalar) == 1, "hucrede tam olarak bir 'masa' kutusu bekleniyor"

    masa = masalar[0]
    masa_ust_yuzeyi = (
        float(ayarlar.al(masa, "poz_dunyada.konum_m")[2])
        + float(ayarlar.al(masa, "boyut_m")[2]) / 2.0
    )
    beyan_edilen = float(ayarlar.al(hucre_cfg, "hucre.calisma_yuzeyi_yuksekligi_m"))

    assert masa_ust_yuzeyi == pytest.approx(beyan_edilen, abs=1e-9), (
        f"masa ust yuzeyi {masa_ust_yuzeyi} m ama "
        f"hucre.calisma_yuzeyi_yuksekligi_m {beyan_edilen} m"
    )


def _okunan_ayar_anahtarlari(dosya_yolu: pathlib.Path) -> set[str]:
    """Bir modülün ayarlar.al / ayarlar.varsa ile okuduğu anahtarları toplar.

    Kaynak metinde düz arama yapmak yetmez: yorumlar ve docstring'ler de
    anahtar adı geçirir. Sözdizimi ağacında yalnız gerçek çağrılara bakılır.
    """
    agac = ast.parse(dosya_yolu.read_text(encoding="utf-8"))
    anahtarlar: set[str] = set()
    for dugum in ast.walk(agac):
        if not isinstance(dugum, ast.Call):
            continue
        islev = dugum.func
        if not isinstance(islev, ast.Attribute) or islev.attr not in ("al", "varsa"):
            continue
        if len(dugum.args) < 2:
            continue
        yol_dugumu = dugum.args[1]
        if isinstance(yol_dugumu, ast.Constant) and isinstance(yol_dugumu.value, str):
            anahtarlar.add(yol_dugumu.value)
    return anahtarlar


def test_goruntu_katmani_simulasyon_ayarina_bakmaz(parca_cfg: dict) -> None:
    """Dedektör parça tarifinin simulasyon.* bölümünü OKUMAMALI.

    PROJE.md §3'ün mimari ölçütü: aynı uygulama kodu simülasyonda ve gerçek
    kolda çalışır. Görüntü katmanı renk, kütle, yerleşim tohumu ya da hangi
    deliğin dolu olduğu gibi bir sim verisine dayanırsa o ölçüt çöker —
    gerçek hücrede o anahtarların karşılığı YOKTUR.

    Kaçak bir okuma çalışma anında hata VERMEZ: simülasyonda anahtar
    mevcuttur, test yeşil kalır, gerçek hücrede ilk koşuda AyarHatasi ile
    düşer. O yüzden kontrol koşuya değil kaynağa bakar.
    """
    vision_koku = pathlib.Path(__file__).resolve().parent.parent / "vision"
    for kaynak in sorted(vision_koku.glob("*.py")):
        kacaklar = {
            anahtar
            for anahtar in _okunan_ayar_anahtarlari(kaynak)
            if anahtar.startswith("simulasyon.")
        }
        assert not kacaklar, (
            f"{kaynak.name} parca tarifinin simulasyon.* bolumune bakiyor "
            f"({sorted(kacaklar)}); o bolumun gercek hucrede karsiligi yok"
        )


def test_sim_alanlari_fiziksel_bolumden_ayrildi(parca_cfg: dict) -> None:
    """Sim'e ait anahtarlar simulasyon.* altında, parca.* altında değil.

    Ayrımın diğer yarısı. Biri parca.* altına geri sızarsa öğretme modu
    (app/ogretme.py) onu dolduramaz: operatör kumpasla renk ölçemez, hangi
    deliğin dolu olduğunu da önceden bilemez — o bilgi görüntüden gelir.
    """
    for anahtar in (
        "govde.renk_rgba",
        "govde.kutle_kg",
        "delikler.renk_rgba",
        "delikler.dolu_renk_rgba",
        "delikler.dolu_olanlar",
        "yerlesim.tohum",
    ):
        assert ayarlar.varsa(parca_cfg, f"simulasyon.{anahtar}") is not None, (
            f"simulasyon.{anahtar} tarif dosyasinda yok"
        )
        assert ayarlar.varsa(parca_cfg, f"parca.{anahtar}") is None, (
            f"parca.{anahtar} hala fiziksel bolumde; simulasyon.* altina tasinmali"
        )

    # Ters yön: fiziksel ölçüler parca.* altında KALMALI. Dedektör bunları
    # okuyor (delik capi, derinligi, vida basi cikintisi) ve gerçek hücrede
    # hepsinin kumpasla ölçülen bir karşılığı var.
    for anahtar in (
        "govde.boyut_m",
        "delikler.cap_m",
        "delikler.derinlik_m",
        "delikler.dolu_cikinti_m",
    ):
        assert ayarlar.varsa(parca_cfg, f"parca.{anahtar}") is not None, (
            f"parca.{anahtar} kayboldu; fiziksel olcu tarifte kalmali"
        )

    # Çalışma yüzeyi parçanın değil hücrenin bilgisidir; tarifte durmamalı.
    assert ayarlar.varsa(parca_cfg, "parca.yerlesim.yuzey_yuksekligi_m") is None, (
        "yuzey yuksekligi parca tarifinde; hucre ayarina tasinmali"
    )


def _kod_klasorleri() -> list[pathlib.Path]:
    """Ayar okuyan bütün üretim paketleri. tests/ ve .venv hariç."""
    kok = pathlib.Path(__file__).resolve().parent.parent
    return [
        kok / ad
        for ad in (
            "app",
            "arayuz",
            "common",
            "driver",
            "kinematics",
            "sim",
            "vision",
            "yetenek",
        )
    ]


def _yaprak_anahtarlar(dugum, onek: str = ""):
    """Bir ayar sözlüğündeki bütün yaprakları noktalı yol olarak verir."""
    if isinstance(dugum, dict) and dugum:
        for ad, alt in dugum.items():
            yield from _yaprak_anahtarlar(alt, f"{onek}.{ad}" if onek else str(ad))
    else:
        yield onek


def _yol_dilimi_mi(okunan: tuple[str, ...], anahtar: tuple[str, ...]) -> bool:
    """Okunan yol, anahtar yolunun kesintisiz bir dilimi mi."""
    if not okunan or len(okunan) > len(anahtar):
        return False
    return any(
        anahtar[bas : bas + len(okunan)] == okunan
        for bas in range(len(anahtar) - len(okunan) + 1)
    )


def test_vision_ayarlarinin_hepsi_kodda_okunuyor() -> None:
    """config/vision.yaml'daki HER anahtarın kodda bir okuyucusu olmalı.

    Şema denetiminin ters yönü. Diğer testler "kod olmayan ayarı okumasın"
    diyor; bu "ayar okunmayan davranışı ANLATMASIN" diyor.

    İhlal sessizdir ve yalan söyler: 2026-09-08'e kadar iki ölü ayar vardı —
    `dedektor.plaka.esikleme` ve `dedektor.delik.dairesellik_bildir`. İkisi de
    gerekçeli yorumlarıyla dosyada duruyordu, ikisini de kod hiç okumuyordu.
    Değerini değiştiren biri davranışın değişmesini bekler, hiçbir şey olmaz.
    docs/CODING_RULES.md'nin "kodda sabit sayı olmaz" kuralının tersten ihlalidir:
    sayı ayarda, davranış kodda sabit.

    EŞLEŞME PARÇA YOLA BAKAR, tam yola değil: okunan yol, anahtarın
    parçalarının kesintisiz bir dilimiyse anahtar okunmuş sayılır. İki meşru
    kalıp bunu gerektiriyor ve ikisi de gerçekten var:

      - alt sözlük okuma: eşleştirici kendi bölümünü alıp içinden
        "azami_artik_m" diyor — okunan yol anahtarın SONU.
      - alt ağaç okuma: `ogretme.delik_tipleri` bütün katalog olarak tek
        seferde okunuyor, altındaki her tip ve alanı onunla birlikte
        tüketiliyor — okunan yol anahtarın BAŞI.

    Tam yol aransaydı ikisi de yanlış alarm üretirdi.
    """
    vision_yolu = (
        pathlib.Path(__file__).resolve().parent.parent / "config" / "vision.yaml"
    )
    anahtarlar = sorted(_yaprak_anahtarlar(ayarlar.yukle("vision.yaml")))
    assert anahtarlar, "vision.yaml bos okundu; test anlamsiz"

    okunan: set[str] = set()
    for klasor in _kod_klasorleri():
        for kaynak in sorted(klasor.rglob("*.py")):
            okunan |= _okunan_ayar_anahtarlari(kaynak)

    okunan_parcalar = [tuple(okuma.split(".")) for okuma in okunan]
    oluler = [
        anahtar
        for anahtar in anahtarlar
        if not any(
            _yol_dilimi_mi(parcalar, tuple(anahtar.split(".")))
            for parcalar in okunan_parcalar
        )
    ]
    assert not oluler, (
        f"{vision_yolu.name} icindeki su anahtarlari kod hic okumuyor: {oluler}. "
        "Ya okunmali ya silinmeli; davranissiz ayar yalan soyler."
    )


def test_bilinmeyen_esikleme_yontemi_reddediliyor(
    vision_cfg: dict, parca_cfg: dict, hucre_cfg: dict
) -> None:
    """esikleme ayarı gerçekten okunuyor: bilinmeyen değer hata verir.

    Ayarın ölü olmadığının kanıtı budur. Sessizce Otsu'ya düşseydi ayar
    yeniden yalan söylemeye başlardı ve yukarıdaki şema testi bunu
    yakalayamazdı — orada 'okunuyor mu' sorulur, 'sonucu var mı' değil.
    """
    bozuk = copy.deepcopy(vision_cfg)
    bozuk["dedektor"]["plaka"]["esikleme"] = "adaptif"
    with pytest.raises(DedektorHatasi):
        fabrika.dedektor_yap(bozuk, parca_cfg, hucre_cfg)
