"""Hedef seçimi testleri — "kol nereye gider" kararının sınavı.

Buradaki her test bir üretim hatası senaryosudur: pim deliğine vida sıkmak,
dolu deliğe ikinci vida sıkmak, kimliği karışmış bir plakada körlemesine
devam etmek. Hepsi sessizce olur ve hiçbiri simülasyonda gözle görülmez.
"""

from __future__ import annotations

import pytest

from yetenek import hedefler
from common import ayarlar
from common.parca_modeli import DelikModeli, ParcaModeli
from driver.base import Poz
from vision.detector import TIP_DELIK, Tespit
from vision.eslestirici import EslesenDelik, Oturtma

UST_YUZEY_Z_M = 0.306
KALINLIK_M = 0.006


@pytest.fixture(scope="module")
def vision_cfg() -> dict:
    return ayarlar.yukle("vision.yaml")


def _delik(ad: str, tip: str, hedef: bool, x: float) -> DelikModeli:
    return DelikModeli(
        ad=ad, satir=0, sutun=0, merkez_xy_parcada_m=(x, 0.0),
        cap_m=0.012, tip=tip, hedef=hedef,
    )


def _model(delikler) -> ParcaModeli:
    return ParcaModeli(
        ad="sentetik", delikler=tuple(delikler),
        govde_boyut_m=(0.24, 0.16, KALINLIK_M), yaw_araligi_rad=(-0.5, 0.5),
    )


def _oturtma(model, durumlar, guvenler=None, eksik=(), gecerli=True, belirsiz=False) -> Oturtma:
    eslesenler = []
    for sira, delik in enumerate(model.delikler):
        if delik.ad in eksik:
            continue
        eslesenler.append(
            EslesenDelik(
                model=delik,
                tespit=Tespit(
                    tip=TIP_DELIK,
                    poz_dunyada=Poz(
                        konum_m=(0.55 + delik.merkez_xy_parcada_m[0], 0.0, UST_YUZEY_Z_M),
                        yonelim_quat=(0.0, 0.0, 0.0, 1.0),
                    ),
                    guven=(guvenler or {}).get(delik.ad, 0.9),
                    nitelikler={"durum": durumlar.get(delik.ad, "bos")},
                ),
                artik_m=0.0001,
            )
        )
    return Oturtma(
        parca_pozu_dunyada=Poz(konum_m=(0.55, 0.0, 0.303), yonelim_quat=(0.0, 0.0, 0.0, 1.0)),
        eslesenler=tuple(eslesenler),
        eksik_model_delikleri=tuple(eksik),
        eslesmeyen_tespitler=(),
        artik_rms_m=0.0001,
        belirsiz=belirsiz,
        gecerli=gecerli,
        sebep="tamam" if gecerli else "artik_buyuk",
    )


def test_pim_deligi_hedef_degil(vision_cfg: dict) -> None:
    """Projenin bu adımdaki asıl kazancı: her delik vida deliği değil.

    Pim deliği boş görünür, doğru sınıflanır, ama kol oraya GİTMEZ. Bu ayrımı
    dedektör yapamaz — pim ile vida deliği optik olarak aynıdır.
    """
    model = _model([
        _delik("vida_a", "vida", True, -0.07),
        _delik("pim_a", "pim", False, 0.0),
        _delik("gecis_a", "gecis", False, 0.07),
    ])

    liste = hedefler.sec(_oturtma(model, {}), model, vision_cfg)

    assert [h.model_adi for h in liste.hedefler] == ["vida_a"]
    atlanan = {a.model_adi: a.sebep for a in liste.atlananlar}
    assert atlanan["pim_a"] == hedefler.SEBEP_TIP_HEDEF_DEGIL
    assert atlanan["gecis_a"] == hedefler.SEBEP_TIP_HEDEF_DEGIL


def test_dolu_delik_atlanir_sebebiyle(vision_cfg: dict) -> None:
    model = _model([_delik("vida_a", "vida", True, -0.07), _delik("vida_b", "vida", True, 0.07)])

    liste = hedefler.sec(_oturtma(model, {"vida_b": "dolu"}), model, vision_cfg)

    assert [h.model_adi for h in liste.hedefler] == ["vida_a"]
    assert liste.atlananlar == (hedefler.Atlanan("vida_b", hedefler.SEBEP_DOLU),)


def test_hatali_delik_atlanir(vision_cfg: dict) -> None:
    model = _model([_delik("vida_a", "vida", True, 0.0)])
    liste = hedefler.sec(_oturtma(model, {"vida_a": "hatali"}), model, vision_cfg)

    assert not liste.hedefler
    assert liste.atlananlar[0].sebep == hedefler.SEBEP_HATALI


def test_dusuk_guvenli_tespit_atlanir(vision_cfg: dict) -> None:
    """Eşiğin altındaki tespit bildirilir ama hedef listesine girmez."""
    model = _model([_delik("vida_a", "vida", True, 0.0)])
    liste = hedefler.sec(_oturtma(model, {}, guvenler={"vida_a": 0.1}), model, vision_cfg)

    assert not liste.hedefler
    assert liste.atlananlar[0].sebep == hedefler.SEBEP_GUVEN_DUSUK


def test_bulunamayan_hedef_delik_bildirilir(vision_cfg: dict) -> None:
    """Delik açılmamış ya da tıkanmış — modelsiz bir hatta hiç fark edilmez."""
    model = _model([_delik("vida_a", "vida", True, -0.07), _delik("vida_b", "vida", True, 0.07)])

    liste = hedefler.sec(_oturtma(model, {}, eksik=("vida_b",)), model, vision_cfg)

    assert [h.model_adi for h in liste.hedefler] == ["vida_a"]
    assert liste.atlananlar == (hedefler.Atlanan("vida_b", hedefler.SEBEP_BULUNAMADI),)


def test_bulunamayan_pim_deligi_atlanan_sayilmaz(vision_cfg: dict) -> None:
    """Zaten gidilmeyecek bir delik bulunamadıysa bu bir eksiklik değildir."""
    model = _model([_delik("vida_a", "vida", True, -0.07), _delik("pim_a", "pim", False, 0.07)])

    liste = hedefler.sec(_oturtma(model, {}, eksik=("pim_a",)), model, vision_cfg)

    assert [h.model_adi for h in liste.hedefler] == ["vida_a"]
    assert not liste.atlananlar


def test_belirsiz_oturtmada_hedef_uretilmez(vision_cfg: dict) -> None:
    """Kimlikler karışmış olabilir; "muhtemelen doğrudur" diye kol gönderilmez."""
    model = _model([_delik("vida_a", "vida", True, 0.0)])
    liste = hedefler.sec(_oturtma(model, {}, belirsiz=True), model, vision_cfg)

    assert not liste.gecerli
    assert not liste.hedefler
    assert liste.sebep == "oturtma_belirsiz"


def test_gecersiz_oturtmada_hedef_uretilmez(vision_cfg: dict) -> None:
    """Yanlış parça geldiyse hat durur, kol hareket etmez."""
    model = _model([_delik("vida_a", "vida", True, 0.0)])
    liste = hedefler.sec(_oturtma(model, {}, gecerli=False), model, vision_cfg)

    assert not liste.gecerli
    assert not liste.hedefler


def test_hedef_konumu_oturtmadan_turetilir(vision_cfg: dict) -> None:
    """Ham tespit değil, oturtulmuş model kullanılır.

    Ölçüldü: ham tespit 0.078 mm ort / 0.297 mm en kötü, oturtulmuş
    0.033 / 0.101 mm. Kazanç sqrt(n)'den gelir.
    """
    model = _model([_delik("vida_a", "vida", True, 0.05)])
    oturtma = _oturtma(model, {})
    # Ham tespiti bilerek kaydır: hedef konumu ondan etkilenmemeli.
    kaymis = EslesenDelik(
        model=oturtma.eslesenler[0].model,
        tespit=Tespit(
            tip=TIP_DELIK,
            poz_dunyada=Poz(konum_m=(9.0, 9.0, UST_YUZEY_Z_M), yonelim_quat=(0.0, 0.0, 0.0, 1.0)),
            guven=0.9,
            nitelikler={"durum": "bos"},
        ),
        artik_m=0.0001,
    )
    oturtma = Oturtma(
        parca_pozu_dunyada=oturtma.parca_pozu_dunyada, eslesenler=(kaymis,),
        eksik_model_delikleri=(), eslesmeyen_tespitler=(), artik_rms_m=0.0001,
        belirsiz=False, gecerli=True, sebep="tamam",
    )

    liste = hedefler.sec(oturtma, model, vision_cfg)

    hedef = liste.hedefler[0]
    assert hedef.poz_dunyada.konum_m[0] == pytest.approx(0.60, abs=1e-9)
    assert hedef.poz_dunyada.konum_m[1] == pytest.approx(0.0, abs=1e-9)
    # Delik ağzı üst yüzeydedir: parça merkezi + yarım kalınlık.
    assert hedef.poz_dunyada.konum_m[2] == pytest.approx(0.303 + KALINLIK_M / 2.0, abs=1e-9)


def test_siralama_belirlenimci(vision_cfg: dict) -> None:
    model = _model([
        _delik("vida_c", "vida", True, 0.07),
        _delik("vida_a", "vida", True, -0.07),
        _delik("vida_b", "vida", True, 0.0),
    ])

    liste = hedefler.sec(_oturtma(model, {}), model, vision_cfg)

    assert [h.model_adi for h in liste.hedefler] == ["vida_a", "vida_b", "vida_c"]
