"""Kalite hükmü testleri — simülatörsüz, bilinen kusurlu sentetik parçalarla.

Her test parçaya TEK bir kusur takar ve hükmün onu adıyla yakaladığını
doğrular. Sağlam parçanın "geçti" demesi de ayrı testtir: her şeye "kaldı"
diyen bir kontrol hiçbir kusuru kaçırmaz ama işe de yaramaz.
"""

from __future__ import annotations

import pytest

from common import ayarlar
from tests.test_eslestirici import UST_YUZEY_Z_M, _model, _tasi, _tespit
from driver.base import Poz
from vision import eslestirici
from vision.detector import TIP_DELIK, Tespit
from yetenek import kalite


@pytest.fixture(scope="module")
def vision_cfg() -> dict:
    return ayarlar.yukle("vision.yaml")


def _olculen_cap_m(vision_cfg, cap_m=0.012):
    """Dedektör sağlam bir deliği ayarlardaki katsayı kadar büyük ölçer."""
    return cap_m * float(ayarlar.al(vision_cfg, "kalite.cap_olcum_katsayisi"))


def _saglam(model, vision_cfg, x=0.55, y=0.0, yaw=0.1):
    """Sağlam parça: pim deliği dolu (pim takılı), vida delikleri boş."""
    tespitler = _tasi(model, x, y, yaw)
    for sira, delik in enumerate(model.delikler):
        tespitler[sira] = _degistir(
            tespitler[sira],
            durum="dolu" if delik.tip == "pim" else None,
            cap_m=_olculen_cap_m(vision_cfg),
        )
    return tespitler


def _degistir(t: Tespit, durum=None, cap_m=None, dx=0.0, dy=0.0) -> Tespit:
    nit = dict(t.nitelikler)
    if durum is not None:
        nit["durum"] = durum
    if cap_m is not None:
        nit["cap_m"] = cap_m
    x, y, z = t.poz_dunyada.konum_m
    return Tespit(
        tip=TIP_DELIK,
        poz_dunyada=Poz(konum_m=(x + dx, y + dy, z), yonelim_quat=(0.0, 0.0, 0.0, 1.0)),
        guven=t.guven,
        nitelikler=nit,
    )


def _hukum(vision_cfg, model, tespitler):
    oturtma = eslestirici.oturt(tespitler, model, vision_cfg)
    return kalite.degerlendir(oturtma, model, vision_cfg)


def test_saglam_parca_gecer(vision_cfg):
    model = _model(hedef_disi="delik_0_0")  # pimli parca: dolu pim da gecer
    h = _hukum(vision_cfg, model, _saglam(model, vision_cfg))
    assert h.hukum == kalite.HUKUM_GECTI
    assert h.kusurlar() == ()


def test_acilmamis_delik_yakalanir(vision_cfg):
    model = _model()
    t = _saglam(model, vision_cfg)
    del t[4]
    h = _hukum(vision_cfg, model, t)
    assert h.hukum == kalite.HUKUM_KALDI
    assert [(b.ad, b.bulgu) for b in h.kusurlar()] == [
        (model.delikler[4].ad, kalite.BULGU_ACILMAMIS)
    ]


def test_pim_eksikse_yakalanir(vision_cfg):
    model = _model(hedef_disi="delik_0_0")  # bu delik pim tipinde
    t = _saglam(model, vision_cfg)
    sira = [d.tip for d in model.delikler].index("pim")
    t[sira] = _degistir(t[sira], durum="bos")
    h = _hukum(vision_cfg, model, t)
    assert h.hukum == kalite.HUKUM_KALDI
    assert h.kusurlar()[0].bulgu == kalite.BULGU_ICI_YANLIS


def test_vida_deligi_dolu_ise_yakalanir(vision_cfg):
    """Vida deliği vidalanmayı bekler; içi dolu ise yabancı cisim ya da
    önceden takılmış vida vardır."""
    model = _model()
    t = _saglam(model, vision_cfg)
    t[3] = _degistir(t[3], durum="dolu")
    h = _hukum(vision_cfg, model, t)
    assert h.hukum == kalite.HUKUM_KALDI
    assert h.kusurlar()[0].bulgu == kalite.BULGU_ICI_YANLIS


def test_buyuk_delinmis_delik_yakalanir(vision_cfg):
    model = _model()
    t = _saglam(model, vision_cfg)
    t[5] = _degistir(t[5], cap_m=_olculen_cap_m(vision_cfg, 0.016))  # 12 -> 16 mm
    h = _hukum(vision_cfg, model, t)
    assert h.hukum == kalite.HUKUM_KALDI
    assert h.kusurlar()[0].bulgu == kalite.BULGU_CAP_HATALI


@pytest.mark.parametrize("kayma_m", [0.002, 0.004])
def test_kaymis_delik_acilmamis_degil_kaymis_denir(vision_cfg, kayma_m):
    """2 mm: eşleşir, kayma eşiğini (1.5 mm) aşar. 4 mm: eşleştirici
    (3 mm) bırakır, yakındaki artık lekeden 'kaymış' çıkarılır."""
    model = _model()
    t = _saglam(model, vision_cfg)
    t[2] = _degistir(t[2], dx=kayma_m)
    h = _hukum(vision_cfg, model, t)
    assert h.hukum == kalite.HUKUM_KALDI
    assert [b.bulgu for b in h.kusurlar()] == [kalite.BULGU_KAYMIS]


def test_guvensiz_tespit_tekrar_bak_der(vision_cfg):
    model = _model()
    t = _saglam(model, vision_cfg)
    t[1] = _degistir(t[1], durum="hatali")
    h = _hukum(vision_cfg, model, t)
    assert h.hukum == kalite.HUKUM_TEKRAR_BAK


def test_oturmayan_parca_tekrar_bak_der(vision_cfg):
    model = _model()
    h = _hukum(vision_cfg, model, _saglam(model, vision_cfg)[:1])
    assert h.hukum == kalite.HUKUM_TEKRAR_BAK
    assert h.sebep == kalite.SEBEP_OTURTMA_GECERSIZ


def test_kesin_kusur_belirsizlikten_agirdir(vision_cfg):
    model = _model()
    t = _saglam(model, vision_cfg)
    t[1] = _degistir(t[1], durum="hatali")
    del t[4]
    h = _hukum(vision_cfg, model, t)
    assert h.hukum == kalite.HUKUM_KALDI


def test_ozet_okunur(vision_cfg):
    model = _model()
    t = _saglam(model, vision_cfg)
    del t[4]
    assert _hukum(vision_cfg, model, t).ozet().startswith("KALDI: delik_1_1")


def test_sahne_kusur_kayitlari_okunur_ve_bilinmeyen_tur_reddedilir():
    from sim.sahne import _kusurlari_oku

    okunan = _kusurlari_oku([{"satir_sutun": [1, 1], "tur": "kaymis", "deger": 0.002}])
    assert okunan == {(1, 1): ("kaymis", 0.002)}
    with pytest.raises(ValueError):
        _kusurlari_oku([{"satir_sutun": [0, 0], "tur": "yanlis_tur"}])


# --- Faz 20 Aşama 2: bozulma altında "emin değilim" -----------------------


def test_doygunluk_yuksekse_tekrar_bak(vision_cfg):
    """Parlayan yüzeyde boş delik pimli görünür; hüküm vermek yerine tekrar bak."""
    model = _model(hedef_disi="delik_0_0")
    oturtma = eslestirici.oturt(_saglam(model, vision_cfg), model, vision_cfg)
    esik = float(ayarlar.al(vision_cfg, "kalite.azami_doygunluk_orani"))
    h = kalite.degerlendir(oturtma, model, vision_cfg, doygunluk_orani=esik * 2)
    assert h.hukum == kalite.HUKUM_TEKRAR_BAK
    assert h.sebep == kalite.SEBEP_DOYGUNLUK
    # Eşiğin altında ve hiç verilmediğinde hüküm değişmez.
    assert kalite.degerlendir(oturtma, model, vision_cfg, doygunluk_orani=0.0).hukum == kalite.HUKUM_GECTI
    assert kalite.degerlendir(oturtma, model, vision_cfg).hukum == kalite.HUKUM_GECTI


def test_deliklerin_yarisi_birden_yanlissa_olcum_suphelidir(vision_cfg):
    """Altı delikten üçü birden kusurlu = parça değil ölçüm (kalibrasyonsuz mercek,
    bulanıklık). Parçayı çöpe atmak yerine tekrar bak."""
    model = _model(hedef_disi="delik_0_0")
    t = _saglam(model, vision_cfg)
    for sira in (1, 2, 3):
        t[sira] = _degistir(t[sira], durum="dolu")  # vida deliği "dolu" okundu
    h = _hukum(vision_cfg, model, t)
    assert h.hukum == kalite.HUKUM_TEKRAR_BAK
    assert h.sebep == kalite.SEBEP_GENEL_SAPMA


def test_iki_dolu_vida_deligi_hala_gercek_kusurdur(vision_cfg):
    model = _model(hedef_disi="delik_0_0")
    t = _saglam(model, vision_cfg)
    for sira in (1, 2):
        t[sira] = _degistir(t[sira], durum="dolu")
    assert _hukum(vision_cfg, model, t).hukum == kalite.HUKUM_KALDI


def test_butun_deliklerde_ayni_oranda_sisme_sagliami_reddetmez(vision_cfg):
    """Bulanıklık her deliği aynı oranda büyük ölçtürür; komşu ortancası bunu
    sıfırlar. Mutlak sınır (%25) altında kaldıkça parça geçer."""
    model = _model(hedef_disi="delik_0_0")
    t = _saglam(model, vision_cfg)
    carpan = 1.12
    for sira, delik in enumerate(model.delikler):
        t[sira] = _degistir(t[sira], cap_m=_olculen_cap_m(vision_cfg) * carpan)
    assert _hukum(vision_cfg, model, t).hukum == kalite.HUKUM_GECTI


def test_tek_delik_komsulara_gore_buyukse_yakalanir(vision_cfg):
    model = _model(hedef_disi="delik_0_0")
    t = _saglam(model, vision_cfg)
    t[4] = _degistir(t[4], cap_m=_olculen_cap_m(vision_cfg) * 1.10)
    h = _hukum(vision_cfg, model, t)
    assert h.hukum == kalite.HUKUM_KALDI
    assert [b.bulgu for b in h.kusurlar()] == [kalite.BULGU_CAP_HATALI]


def test_simulasyon_senaryolarindaki_bulgu_adlari_kalite_sabitleriyle_ayni():
    """sim katmanı yetenek katmanını import etmez; düz metin ayrışmasın."""
    from sim import kusur_senaryolari

    gecerli = {kalite.BULGU_ACILMAMIS, kalite.BULGU_KAYMIS, kalite.BULGU_CAP_HATALI,
               kalite.BULGU_ICI_YANLIS}
    for ad, _, _, beklenen in kusur_senaryolari.SENARYOLAR:
        assert beklenen is None or beklenen in gecerli, ad
