"""Koruma gerçekten koruyor mu — KASTEN BOZULMUŞ iki senaryo (Faz 10, adım 3).

NEDEN BU BİÇİMDE. Geçen bir test, koruduğunu iddia ettiği şeyi koruduğunu
KANITLAMAZ. Adım 1'de aynı ders çıkmıştı: hücre yerleşimi testi yazıldıktan
sonra yedi ayrı mutasyonla sınandı ve yedisi de yakalandı; ancak ondan sonra
"bağlıyor" denebildi.

Burada aynı yöntem korumaya uygulanıyor. İki senaryo bilinçli seçildi, çünkü
ikisi de korumanın VAR OLMA sebebidir:

  1. Hedef, delik örüntüsünün DIŞINA kaydırılır. Alet plakanın dolu yüzeyine
     inecektir — öğretilen poz yanlışsa, hedef listesi kaymışsa ya da oturtma
     başka bir deliğe oturmuşsa gerçek hücrede olan tam budur.
  2. Masaya YAPAY BİR ENGEL konur. Yol taraması onu görmelidir; görmezse
     koruma yalnız kendi bildiği dünyayı korur ve o dünya eksiktir.

Üçüncü bir kontrol de burada: korumanın görev yolunu REDDETMEDİĞİ. Her şeyi
reddeden bir koruma da "güvenlidir" ve işe yaramaz.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from common import ayarlar, fabrika, parca_modeli
from driver.base import Poz
from kinematics import carpisma
from yetenek import koruma as koruma_modulu
from yetenek.hareket import dokun
from yetenek.hucre import Hucre
from yetenek.sonuclar import SEBEP_CARPISMA_RISKI

# BU DOSYA AĞIR: PyBullet bağlantısı kuruyor ve/veya kare render ediyor
# (Faz 18 PR 6g). `pytest -m "not agir"` ile dışarıda bırakılabilir.
pytestmark = pytest.mark.agir




@pytest.fixture(scope="module")
def hucre(robot_cfg, hucre_cfg):
    # Ayarlar tests/conftest.py'den (Faz 18 PR 6g); burada da kopyalanmadan
    # değiştiriliyordu.
    vision_cfg = ayarlar.yukle("vision.yaml")
    parca_cfg = ayarlar.yukle(str(ayarlar.al(hucre_cfg, "hucre.parca.tanim_dosyasi")))

    kol = fabrika.robot_surucusu_yap(robot_cfg, hucre_cfg)
    kol.baglan()
    sahne = fabrika.parca_sahnesi_yap(hucre_cfg, kol)
    parca_pozu = sahne.yerlestir()

    birim = Hucre(
        kol=kol,
        kamera=None,
        dedektor=None,
        model=parca_modeli.yukle(parca_cfg),
        robot_cfg=robot_cfg,
        hucre_cfg=hucre_cfg,
        vision_cfg=vision_cfg,
    )
    # Gerçek çevrimde bunu tarama yapar (yetenek/cevrim.py); burada parçanın
    # yeri doğrudan bildiriliyor çünkü sınanan şey görüntü değil koruma.
    birim.parcayi_bildir(parca_pozu)
    try:
        yield birim
    finally:
        kol.kes()


def _dokun_ayari(hucre: Hucre) -> dict:
    senaryo = ayarlar.yukle("senaryo/delik_dolasma.yaml")
    for adim in ayarlar.al(senaryo, "senaryo.adimlar"):
        her_hedefte = ayarlar.varsa(adim, "her_hedefte")
        if her_hedefte is not None and str(ayarlar.al(her_hedefte, "yetenek")) == "dokun":
            return her_hedefte
    raise AssertionError("senaryoda dokun adimi yok")


def _hedef_delik(hucre: Hucre):
    """Erişilebilir bir hedef delik ve DÜNYA pozu."""
    parca_pozu = hucre.parca_pozu_dunyada
    assert parca_pozu is not None
    for delik in hucre.model.hedef_delikler():
        x, y = delik.merkez_xy_parcada_m
        dunyada = Poz.rpy_den(
            list(
                np.asarray(
                    __import__("kinematics", fromlist=["cerceveler"]).cerceveler.nokta_donustur(
                        parca_pozu, (float(x), float(y), 0.0)
                    )
                )
            ),
            [math.pi, 0.0, 0.0],
        )
        yuzey_z = float(ayarlar.al(hucre.hucre_cfg, "hucre.calisma_yuzeyi_yuksekligi_m"))
        kalinlik = float(hucre.model.govde_boyut_m[2])
        hedef = Poz(
            konum_m=(dunyada.konum_m[0], dunyada.konum_m[1], yuzey_z + kalinlik),
            yonelim_quat=dunyada.yonelim_quat,
        )
        if koruma_modulu.hedef_durusu(
            hucre.kol, hucre.dunyadan_tabana(hedef), [0.0, 0.6981, 1.3963, 1.0472, 0.0]
        ):
            return delik, hedef
    raise AssertionError("erisilebilir hedef delik bulunamadi")


def test_gorev_hedefine_dokunus_reddedilmiyor(hucre: Hucre) -> None:
    """Koruma görev yolunu ENGELLEMEMELİ — her şeyi reddeden koruma işe yaramaz.

    Ölçülen dayanak: 20 turluk koşuda 200 hareketin 0'ı reddedildi ve
    görev yolunda gözlenen en dar boşluk 5.0 mm (alet ↔ masa; plakanın
    kalınlığı eksi örnekleme payı). Pay bunun berisine kondu.
    """
    _, hedef = _hedef_delik(hucre)
    sonuc = dokun(hucre, hucre.model.hedef_delikler()[0].ad, hedef, _dokun_ayari(hucre))
    assert sonuc.sebep != SEBEP_CARPISMA_RISKI


def test_dolu_yuzeye_inis_reddediliyor(hucre: Hucre) -> None:
    """Hedef delik örüntüsünün DIŞINA kaydırılırsa koruma durdurmalı.

    Kaydırma, deliklerin arasına denk gelecek kadar (delik aralığı 35-40 mm,
    kaydırma yarısı) ve plakanın üstünde kalacak kadar seçildi: alet dolu
    yüzeye inecek. Muafiyet silindiri OTURTULMUŞ deliğin üstünde durduğu için
    hedefle birlikte kaymaz — kontrolün çalışmasının sebebi budur.
    """
    delik, hedef = _hedef_delik(hucre)
    kaydirilmis = Poz(
        konum_m=(hedef.konum_m[0] + 0.018, hedef.konum_m[1], hedef.konum_m[2]),
        yonelim_quat=hedef.yonelim_quat,
    )
    sonuc = dokun(hucre, delik.ad, kaydirilmis, _dokun_ayari(hucre))
    assert sonuc.sebep == SEBEP_CARPISMA_RISKI, (
        f"dolu yuzeye inis reddedilmedi, sebep={sonuc.sebep}"
    )


def test_masadaki_yapay_engel_goruluyor(hucre: Hucre) -> None:
    """Yol taramasına konan bir engel, hareketi reddettirmeli.

    Engel doğrudan koruma modeline eklenir (sahneye değil): sınanan şey
    fiziğin engeli durdurup durdurmadığı değil, TARAMANIN onu görüp
    görmediğidir. Görmezse koruma yalnız kendi bildiği dünyayı korur.
    """
    delik, hedef = _hedef_delik(hucre)
    hedef_tabanda = hucre.dunyadan_tabana(hedef)
    baslangic = hucre.kol.durum_al().eklem_acilari_rad
    hedef_acilar = koruma_modulu.hedef_durusu(hucre.kol, hedef_tabanda, baslangic)
    assert hedef_acilar is not None

    koruma = hucre.koruma
    # Muafiyet `dokun`daki gibi verilir: yol deliğin ağzında bitiyor ve o
    # temas görevin kendisi. Verilmezse yol engelsiz hâlde bile riskli çıkar.
    izinli = koruma.izinli_delik(
        delik.ad,
        float(ayarlar.varsa(hucre.robot_cfg, "carpisma.oturtma_payi_m", 0.0)),
    )
    yol = koruma.eklem_yolu(baslangic, hedef_acilar)
    assert koruma.denetle(yol, izinli).guvenli, "engel yokken yol zaten riskli cikti"

    # Engeli, yolun ORTASINDAKİ duruşta flanşın bulunduğu yere koy.
    orta = yol[len(yol) // 2]
    flans = koruma._model.govdeler(orta)[-1].uc_a_m
    engel = carpisma.Kutu.pozdan(
        "yapay_engel",
        Poz.rpy_den([float(flans[0]), float(flans[1]), float(flans[2])], [0.0, 0.0, 0.0]),
        [0.05, 0.05, 0.05],
    )
    koruma._mobilya.append(engel)
    try:
        sonuc = koruma.denetle(yol, izinli)
        assert not sonuc.guvenli, "yol uzerindeki engel gorulmedi"
        assert "yapay_engel" in sonuc.cift
    finally:
        koruma._mobilya.remove(engel)


def test_bastirma_butcesi_olculen_sayiyla_tutarli() -> None:
    """Bütçe, komutlanan derinlik + ÖLÇÜLEN aşma toplamını karşılamalı.

    Üç sayı üç ayrı yerde duruyor ve hiçbiri diğerini kontrol etmiyordu:

        config/senaryo/delik_dolasma.yaml   inis_derinligi_m
        config/robot.yaml                   olculen_en_derin_bastirma_m
        config/robot.yaml                   bastirma_butcesi_m

    Kırılma yolu somut: iniş derinliği negatife çekilir (gerçek tornavida ucu
    takıldığında olacak) ya da bütçe yeniden ölçüm yapılmadan daraltılır; o
    an her iniş bütçeyi aşar ve çevrim baştan sona `bastirma_butcesi_asildi`
    verir. Test bunu ayar düzeyinde, koşmadan yakalar.
    """
    robot_cfg = ayarlar.yukle("robot.yaml")
    senaryo_cfg = ayarlar.yukle("senaryo/delik_dolasma.yaml")
    dokun_cfg = None
    for adim in ayarlar.al(senaryo_cfg, "senaryo.adimlar"):
        her_hedefte = ayarlar.varsa(adim, "her_hedefte")
        if her_hedefte is not None and str(ayarlar.al(her_hedefte, "yetenek")) == "dokun":
            dokun_cfg = her_hedefte
    assert dokun_cfg is not None

    inis_m = float(ayarlar.al(dokun_cfg, "inis_derinligi_m"))
    olculen_m = float(ayarlar.al(robot_cfg, "carpisma.olculen_en_derin_bastirma_m"))
    butce_m = float(ayarlar.al(robot_cfg, "carpisma.bastirma_butcesi_m"))

    assert inis_m + olculen_m <= butce_m, (
        f"komutlanan derinlik {inis_m*1000:.2f} mm + olculen asma "
        f"{olculen_m*1000:.2f} mm, butce {butce_m*1000:.2f} mm'yi asiyor"
    )
    # Bütçe ölçülenin en az iki katı olmalı: bir kat, bugünkü koşunun
    # kendisini onaylamaktır ve hiçbir bozulmaya pay bırakmaz.
    assert butce_m >= 2.0 * (inis_m + olculen_m), (
        "butce olculenin iki katindan az; bozulmaya pay kalmiyor"
    )


# --- koruma kapandığında SESSİZ kalmamalı (2026-09-21) -------------------
#
# `Koruma.ayardan` `carpisma` bölümünü `ayarlar.varsa` ile okuyor ve bölüm
# yoksa `None` dönüyordu — TEK SATIR LOG BİLE DÜŞMEDEN. Bölümün silinmesi de
# adının YANLIŞ YAZILMASI da aynı sonucu veriyordu: her hareket korumasız
# koşar, hiçbir yerde görünmez. Fonksiyonun kendi docstring'i bunun tersini
# söylüyordu: "korumanın sessizce devre dışı kalması, olmamasından kötüdür".


def test_carpisma_bolumu_yoksa_koruma_kurulmaz_ama_uyarir(caplog) -> None:
    """Bölüm hiç yoksa (ya da adı yanlış yazılmışsa) uyarı düşmeli."""
    hucre_cfg = ayarlar.yukle("cell.yaml")

    with caplog.at_level("WARNING"):
        koruma = koruma_modulu.Koruma.ayardan({"robot": {}}, hucre_cfg)

    assert koruma is None
    assert any("koruma_kurulamadi" in kayit.message for kayit in caplog.records), (
        "koruma sessizce kapandi; log yok"
    )


def test_carpisma_kapaliysa_koruma_kurulmaz_ama_uyarir(caplog) -> None:
    """Bilinçli kapatma da loglanır: hangi ölçümün korumasız alındığı sorulur."""
    robot_cfg = ayarlar.yukle("robot.yaml")
    hucre_cfg = ayarlar.yukle("cell.yaml")
    robot_cfg["carpisma"]["etkin"] = False

    with caplog.at_level("WARNING"):
        koruma = koruma_modulu.Koruma.ayardan(robot_cfg, hucre_cfg)

    assert koruma is None
    assert any("koruma_kapali" in kayit.message for kayit in caplog.records)


def test_ayar_yerindeyken_koruma_kuruluyor_ve_uyarmiyor(caplog) -> None:
    """Olağan yolda uyarı ÇIKMAMALI — çıksaydı uyarı anlamsızlaşırdı."""
    robot_cfg = ayarlar.yukle("robot.yaml")
    hucre_cfg = ayarlar.yukle("cell.yaml")

    with caplog.at_level("WARNING"):
        koruma = koruma_modulu.Koruma.ayardan(robot_cfg, hucre_cfg)

    assert koruma is not None, "olagan ayarla koruma kurulamadi"
    assert not any(
        "koruma_kurulamadi" in kayit.message or "koruma_kapali" in kayit.message
        for kayit in caplog.records
    )

