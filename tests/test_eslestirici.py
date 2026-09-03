"""Eşleştirici testleri — simülatör açılmadan, sentetik nokta takımlarıyla.

Bu testler bilerek PyBullet'siz koşar: eşleştirici saf geometri yapar, ve
görüntü hattının tamamını kurmadan sınanabilmesi onun iyi bir arayüzü
olduğunun kanıtıdır. Ayrıca bu sayede aykırı değer, eksik delik ve simetri
gibi simülasyonda üretmesi zor durumlar tam denetimle kurulabilir.
"""

from __future__ import annotations

import math

import pytest

from common import ayarlar
from common.parca_modeli import DelikModeli, ParcaModeli
from driver.base import Poz
from vision import eslestirici
from vision.detector import TIP_DELIK, TIP_PARCA, Tespit

# Modelin gerçek plakayla aynı ölçüde olması kasıtlı: eşikler (azami_artik_m)
# gerçek delik aralıklarına göre ayarlı, sentetik model başka ölçekte olursa
# test ayarları değil kendi uydurduğu sayıları sınar.
SATIR_ARALIGI_M = 0.08
SUTUN_ARALIGI_M = 0.07
UST_YUZEY_Z_M = 0.306
KALINLIK_M = 0.006


@pytest.fixture(scope="module")
def vision_cfg() -> dict:
    return ayarlar.yukle("vision.yaml")


def _model(yaw_araligi=(-0.5, 0.5), hedef_disi: str = "pim_0_0") -> ParcaModeli:
    """2x3 ızgara — gerçek plakanın deseni."""
    delikler = []
    for satir in range(2):
        for sutun in range(3):
            ad = f"delik_{satir}_{sutun}"
            delikler.append(
                DelikModeli(
                    ad=ad,
                    satir=satir,
                    sutun=sutun,
                    merkez_xy_parcada_m=(
                        (sutun - 1) * SUTUN_ARALIGI_M,
                        (satir - 0.5) * SATIR_ARALIGI_M,
                    ),
                    cap_m=0.012,
                    tip="pim" if ad == hedef_disi else "vida",
                    hedef=ad != hedef_disi,
                )
            )
    return ParcaModeli(
        ad="sentetik_plaka",
        delikler=tuple(delikler),
        govde_boyut_m=(0.24, 0.16, KALINLIK_M),
        yaw_araligi_rad=yaw_araligi,
    )


def _tespit(x: float, y: float, durum: str = "bos", guven: float = 0.9) -> Tespit:
    return Tespit(
        tip=TIP_DELIK,
        poz_dunyada=Poz(konum_m=(x, y, UST_YUZEY_Z_M), yonelim_quat=(0.0, 0.0, 0.0, 1.0)),
        guven=guven,
        nitelikler={"durum": durum, "cap_m": 0.012},
    )


def _tasi(model: ParcaModeli, x: float, y: float, yaw: float, gurultu=None) -> list[Tespit]:
    """Modeli bilinen bir poza taşıyıp tespit listesi üretir."""
    kosinus, sinus = math.cos(yaw), math.sin(yaw)
    tespitler = []
    for sira, delik in enumerate(model.delikler):
        mx, my = delik.merkez_xy_parcada_m
        gx, gy = (gurultu[sira] if gurultu else (0.0, 0.0))
        tespitler.append(
            _tespit(x + kosinus * mx - sinus * my + gx, y + sinus * mx + kosinus * my + gy)
        )
    return tespitler


# --- temel çözüm ---------------------------------------------------------


@pytest.mark.parametrize("yaw", [0.0, 0.3, -0.45])
def test_bilinen_donusum_geri_cikar(vision_cfg: dict, yaw: float) -> None:
    """Gürültüsüz veride çözüm tam olmalı — matematiğin kendisinin testi."""
    model = _model()
    oturtma = eslestirici.oturt(_tasi(model, 0.55, 0.02, yaw), model, vision_cfg)

    assert oturtma.gecerli
    assert not oturtma.belirsiz
    assert len(oturtma.eslesenler) == len(model.delikler)
    assert oturtma.artik_rms_m < 1e-9
    konum = oturtma.parca_pozu_dunyada.konum_m
    assert konum[0] == pytest.approx(0.55, abs=1e-9)
    assert konum[1] == pytest.approx(0.02, abs=1e-9)
    # z ölçülmez, delik ağzından yarım kalınlık çıkarılarak türetilir.
    assert konum[2] == pytest.approx(UST_YUZEY_Z_M - KALINLIK_M / 2.0, abs=1e-9)


def test_kimlikler_dogru_atanir(vision_cfg: dict) -> None:
    """Asıl kazanç: her lekenin HANGİ delik olduğu."""
    model = _model()
    tespitler = _tasi(model, 0.55, 0.0, 0.25)
    oturtma = eslestirici.oturt(tespitler, model, vision_cfg)

    for eslesen in oturtma.eslesenler:
        beklenen = tespitler[[d.ad for d in model.delikler].index(eslesen.model.ad)]
        assert eslesen.tespit is beklenen, f"{eslesen.model.ad} yanlis lekeye baglandi"


def test_gurultu_altinda_artik_gurultu_mertebesinde(vision_cfg: dict) -> None:
    model = _model()
    gurultu = [(0.0002, -0.0001), (-0.0001, 0.0002), (0.0001, 0.0001),
               (-0.0002, 0.0), (0.0, -0.0002), (0.0001, -0.0001)]
    oturtma = eslestirici.oturt(_tasi(model, 0.55, 0.0, 0.1, gurultu), model, vision_cfg)

    assert oturtma.gecerli
    assert oturtma.artik_rms_m < 0.0005, "artik gurultuden buyuk cikti"


# --- aykırı değer dayanıklılığı (planın asıl sınavı) ---------------------


def test_sahte_leke_cozumu_bozmaz(vision_cfg: dict) -> None:
    """Işık yansıması senaryosu.

    Bu test, hipotez skorunun neden artık RMS'i değil INLIER SAYISI olduğunun
    gerekçesidir: RMS bütün noktaları eşit dinler, tek bir sahte leke çözümü
    kendine çeker ve açıyı bozar. Oy sayısına aykırı değer katkı veremez.
    """
    model = _model()
    temiz = _tasi(model, 0.55, 0.0, 0.2)
    kirli = list(temiz) + [_tespit(0.62, 0.09)]

    temiz_oturtma = eslestirici.oturt(temiz, model, vision_cfg)
    kirli_oturtma = eslestirici.oturt(kirli, model, vision_cfg)

    assert kirli_oturtma.gecerli
    assert len(kirli_oturtma.eslesmeyen_tespitler) == 1
    assert len(kirli_oturtma.eslesenler) == len(model.delikler)
    # Çözüm sahte lekeden etkilenmemeli — temiz çözümle aynı kalmalı.
    temiz_konum = temiz_oturtma.parca_pozu_dunyada.konum_m
    kirli_konum = kirli_oturtma.parca_pozu_dunyada.konum_m
    assert kirli_konum[0] == pytest.approx(temiz_konum[0], abs=1e-9)
    assert kirli_konum[1] == pytest.approx(temiz_konum[1], abs=1e-9)


def test_eksik_delik_bildirilir(vision_cfg: dict) -> None:
    """Delik açılmamış / tıkanmış. Modelsiz bir hatta bu HİÇ fark edilmez."""
    model = _model()
    tespitler = _tasi(model, 0.55, 0.0, 0.15)
    eksik_ad = model.delikler[2].ad
    del tespitler[2]

    oturtma = eslestirici.oturt(tespitler, model, vision_cfg)

    assert oturtma.gecerli, "bir delik eksik diye oturtma reddedilmemeli"
    assert oturtma.eksik_model_delikleri == (eksik_ad,)
    assert len(oturtma.eslesenler) == len(model.delikler) - 1


def test_eksik_ve_sahte_birlikte(vision_cfg: dict) -> None:
    model = _model()
    tespitler = _tasi(model, 0.55, 0.0, -0.3)
    eksik_ad = model.delikler[4].ad
    del tespitler[4]
    tespitler.append(_tespit(0.50, -0.06))

    oturtma = eslestirici.oturt(tespitler, model, vision_cfg)

    assert oturtma.gecerli
    assert oturtma.eksik_model_delikleri == (eksik_ad,)
    assert len(oturtma.eslesmeyen_tespitler) == 1
    assert oturtma.parca_pozu_dunyada.konum_m[0] == pytest.approx(0.55, abs=1e-9)


# --- simetri ve yönelim önceli -------------------------------------------


def test_yonelim_onceli_180_derece_ikizi_eler(vision_cfg: dict) -> None:
    """2x3 düzgün ızgara 180° dönme altında kendisiyle örtüşür.

    Öncel varken tek çözüm kalır ve kimlik tekildir.
    """
    model = _model(yaw_araligi=(-0.5, 0.5))
    oturtma = eslestirici.oturt(_tasi(model, 0.55, 0.0, 0.2), model, vision_cfg)

    assert oturtma.gecerli
    assert not oturtma.belirsiz, "oncel varken belirsizlik kalmamali"


def test_oncel_yoksa_simetri_belirsizligi_bildirilir(vision_cfg: dict) -> None:
    """Öncel yoksa eşleştirici UYDURMAZ, belirsizliği söyler.

    Parça fiziksel olarak simetrikse kamera da simetrik görür; bunun
    görüntüden çözümü yoktur. Doğru davranış tahmin etmek değil, bildirmektir.
    """
    model = _model(yaw_araligi=None)
    oturtma = eslestirici.oturt(_tasi(model, 0.55, 0.0, 0.2), model, vision_cfg)

    assert oturtma.belirsiz, "simetrik parcada belirsizlik yakalanmali"


def test_oncel_disindaki_poz_reddedilir(vision_cfg: dict) -> None:
    """Parça beklenen besleme yönünün dışında gelirse oturtma geçersizdir."""
    model = _model(yaw_araligi=(-0.5, 0.5))
    oturtma = eslestirici.oturt(_tasi(model, 0.55, 0.0, 1.2), model, vision_cfg)

    assert not oturtma.gecerli


# --- geçersizlik yolları -------------------------------------------------


def test_farkli_desen_yanlis_parca_sayilir(vision_cfg: dict) -> None:
    """Oturtma artığı aynı zamanda yanlış-ürün dedektörüdür (bedava gelir)."""
    model = _model()
    tespitler = [_tespit(0.50 + 0.03 * sira, 0.0) for sira in range(6)]

    oturtma = eslestirici.oturt(tespitler, model, vision_cfg)

    assert not oturtma.gecerli
    assert oturtma.sebep in (
        eslestirici.SEBEP_INLIER_AZ,
        eslestirici.SEBEP_ARTIK_BUYUK,
        eslestirici.SEBEP_HIPOTEZ_YOK,
    )


def test_tek_tespitte_cokmez(vision_cfg: dict) -> None:
    """Tek noktadan yönelim çözülemez — hata değil, geçersiz sonuç."""
    model = _model()
    oturtma = eslestirici.oturt([_tespit(0.55, 0.0)], model, vision_cfg)

    assert not oturtma.gecerli
    assert oturtma.sebep == eslestirici.SEBEP_YETERSIZ_TESPIT
    assert oturtma.parca_pozu_dunyada is None


def test_bos_liste_cokmez(vision_cfg: dict) -> None:
    model = _model()
    oturtma = eslestirici.oturt([], model, vision_cfg)
    assert not oturtma.gecerli


def test_plaka_tespiti_yok_sayilir(vision_cfg: dict) -> None:
    """Eşleştirici yalnız delik tespitlerine bakar; plaka tespiti girdiye karışmaz."""
    model = _model()
    tespitler = _tasi(model, 0.55, 0.0, 0.1)
    plaka = Tespit(
        tip=TIP_PARCA,
        poz_dunyada=Poz(konum_m=(0.55, 0.0, UST_YUZEY_Z_M), yonelim_quat=(0.0, 0.0, 0.0, 1.0)),
        guven=1.0,
    )

    oturtma = eslestirici.oturt([plaka] + tespitler, model, vision_cfg)

    assert oturtma.gecerli
    assert len(oturtma.eslesenler) == len(model.delikler)
    assert not oturtma.eslesmeyen_tespitler


# --- literatür standardıyla çapraz doğrulama -----------------------------


def test_cozum_opencv_ile_ayni(vision_cfg: dict) -> None:
    """Kendi kapalı form matematiğimiz cv2 ile aynı sonucu veriyor mu.

    cv2.estimateAffinePartial2D ÜRETİMDE kullanılmıyor: eşleşmeyi kendisi
    çözmüyor (sırası eşleşmiş çift ister) ve ölçeği serbest bırakıyor —
    144 mm yarı köşegende %1 ölçek sapması 1.44 mm konum hatası gizler.
    Ama eşleşme elle verildiğinde aynı cevabı vermeli; matematiğimizin
    bağımsız kontrolü budur.
    """
    cv2 = pytest.importorskip("cv2")
    import numpy as np

    model = _model()
    tespitler = _tasi(model, 0.55, 0.02, 0.31)
    oturtma = eslestirici.oturt(tespitler, model, vision_cfg)

    kaynak = np.array([d.merkez_xy_parcada_m for d in model.delikler], dtype=np.float64)
    hedef = np.array(
        [
            oturtma.delik(d.ad).tespit.poz_dunyada.konum_m[:2]
            for d in model.delikler
        ],
        dtype=np.float64,
    )
    matris, _ = cv2.estimateAffinePartial2D(kaynak, hedef, method=cv2.LMEDS)

    cv_yaw = math.atan2(matris[1, 0], matris[0, 0])
    bizim_yaw = math.atan2(
        2.0 * oturtma.parca_pozu_dunyada.yonelim_quat[2]
        * oturtma.parca_pozu_dunyada.yonelim_quat[3],
        1.0 - 2.0 * oturtma.parca_pozu_dunyada.yonelim_quat[2] ** 2,
    )
    assert cv_yaw == pytest.approx(bizim_yaw, abs=1e-6)
    assert matris[0, 2] == pytest.approx(oturtma.parca_pozu_dunyada.konum_m[0], abs=1e-6)
    assert matris[1, 2] == pytest.approx(oturtma.parca_pozu_dunyada.konum_m[1], abs=1e-6)
