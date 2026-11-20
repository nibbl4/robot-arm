"""Denetim ekranının cümleleri ve sayaçları — Qt'siz."""

from __future__ import annotations

import pytest

from arayuz import denetim_gorunumu as g
from yetenek import kalite
from yetenek.denetim import BulguSatiri, DenetimPaketi


def _paket(hukum, bulgular=(), sebep="tamam") -> DenetimPaketi:
    return DenetimPaketi(None, hukum, sebep, "", tuple(bulgular), 0.0, 0.1)


def _b(ad, bulgu, tip="vida", sapma=None, cap=None):
    return BulguSatiri(ad, tip, bulgu, sapma, cap, "")


def test_gecti_yesil_kaldi_kirmizi_tekrar_sari():
    assert g.hukum_gorunumu(_paket(kalite.HUKUM_GECTI)).renk == g.RENK_GECTI
    assert g.hukum_gorunumu(_paket(kalite.HUKUM_KALDI, [_b("v", kalite.BULGU_ACILMAMIS)])).renk == g.RENK_KALDI
    assert g.hukum_gorunumu(_paket(kalite.HUKUM_TEKRAR_BAK, sebep=kalite.SEBEP_DOYGUNLUK)).renk == g.RENK_TEKRAR


@pytest.mark.parametrize(
    "sebep",
    [kalite.SEBEP_DOYGUNLUK, kalite.SEBEP_GENEL_SAPMA, kalite.SEBEP_OTURTMA_GECERSIZ,
     kalite.SEBEP_KIMLIK_BELIRSIZ, kalite.BULGU_BELIRSIZ],
)
def test_her_tekrar_sebebinin_operatore_ne_yapacagini_soyleyen_cumlesi_var(sebep):
    gorunum = g.hukum_gorunumu(_paket(kalite.HUKUM_TEKRAR_BAK, sebep=sebep))
    assert gorunum.aciklama != "Görüntü karar vermeye yetmiyor. Tekrar bakın."
    # Kod adı ekrana sızmamalı.
    assert sebep not in gorunum.aciklama


def test_bilinmeyen_tekrar_sebebi_yine_de_cumle_verir():
    assert g.hukum_gorunumu(_paket(kalite.HUKUM_TEKRAR_BAK, sebep="yeni_sebep")).aciklama


def test_kusur_cumleleri_deligi_adiyla_ve_sayiyla_anlatir():
    assert "açılmamış" in g.kusur_cumlesi(_b("vida_1_1", kalite.BULGU_ACILMAMIS))
    assert "0.80 mm" in g.kusur_cumlesi(_b("vida_1_1", kalite.BULGU_KAYMIS, sapma=0.8))
    assert "14.9 mm" in g.kusur_cumlesi(_b("vida_0_1", kalite.BULGU_CAP_HATALI, cap=14.9))
    assert "pim takılı görünmüyor" in g.kusur_cumlesi(_b("pim_0_0", kalite.BULGU_ICI_YANLIS, tip="pim"))
    assert "içi boş olmalıydı" in g.kusur_cumlesi(_b("vida_1_2", kalite.BULGU_ICI_YANLIS))
    assert g.kusur_cumlesi(_b("vida_0_2", kalite.BULGU_TAMAM)) is None


def test_sayac_sayar_ve_en_sik_kusuru_bulur():
    s = g.Sayac()
    s.ekle(_paket(kalite.HUKUM_GECTI))
    s.ekle(_paket(kalite.HUKUM_KALDI, [_b("a", kalite.BULGU_KAYMIS)]))
    s.ekle(_paket(kalite.HUKUM_KALDI, [_b("b", kalite.BULGU_KAYMIS), _b("c", kalite.BULGU_ACILMAMIS)]))
    s.ekle(_paket(kalite.HUKUM_TEKRAR_BAK, sebep=kalite.SEBEP_DOYGUNLUK))
    assert (s.toplam, s.gecti, s.kaldi, s.tekrar) == (4, 1, 2, 1)
    assert s.en_cok_kusur() == "kaymış delik"
    assert s.satirlar()[0] == "Bakılan parça: 4"
    s.sifirla()
    assert s.toplam == 0 and s.en_cok_kusur() is None
    assert s.satirlar()[-1].endswith("—")
