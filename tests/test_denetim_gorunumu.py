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
    assert "0,80 mm" in g.kusur_cumlesi(_b("vida_1_1", kalite.BULGU_KAYMIS, sapma=0.8))
    assert "14,9 mm" in g.kusur_cumlesi(_b("vida_0_1", kalite.BULGU_CAP_HATALI, cap=14.9))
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


def test_delik_satirlari_ve_kusur_satirlari_ayni_numarayi_veriyor():
    """Kadrajdaki rozet, tablodaki No ve kusur satırının numarası AYNI sayı:
    hepsi `paket.bulgular` sırasından 1'den başlıyor."""
    paket = _paket(
        kalite.HUKUM_KALDI,
        [_b("pim_0", kalite.BULGU_TAMAM), _b("vida_1", kalite.BULGU_KAYMIS, sapma=2.0),
         _b("vida_2", kalite.BULGU_TAMAM), _b("vida_3", kalite.BULGU_ACILMAMIS)],
    )
    assert [s.no for s in g.delik_satirlari(paket)] == [1, 2, 3, 4]
    assert [no for no, _ in g.kusur_satirlari(paket)] == [2, 4]


def test_banttaki_durum_suresi_tekrar_etmiyor():
    paket = _paket(kalite.HUKUM_KALDI, [_b("v", kalite.BULGU_ACILMAMIS)])
    assert "s" not in g.makine_durumu("sonuc", paket).alt.split()  # süre kalite panelinde


def test_olculer_pakete_gore_ve_paket_yoksa_cizgi() -> None:
    assert g.olculer(None) == [("En büyük sapma", "—", "mm"), ("Kusurlu delik", "—", "adet")]
    kayik = BulguSatiri("v1", "vida", kalite.BULGU_KAYMIS, -1.97, 13.2, "")
    iyi = BulguSatiri("v2", "vida", kalite.BULGU_TAMAM, 0.03, 13.3, "")
    p = DenetimPaketi(None, kalite.HUKUM_KALDI, "tamam", "", (iyi, kayik), 0.0, 0.5)
    # Sapmanın İŞARETİ değil büyüklüğü: -1,97 > 0,03.
    assert g.olculer(p) == [("En büyük sapma", "1,97", "mm"), ("Kusurlu delik", "1", "adet")]


def test_olay_satirlari_ve_sayaclari() -> None:
    gecti = DenetimPaketi(None, kalite.HUKUM_GECTI, "tamam", "", (), 0.0, 0.5)
    s = g.olay_satiri(gecti)
    assert (s.tur, s.ton) == ("Hüküm", "iyi") and "GEÇTİ" in s.metin
    tekrar = DenetimPaketi(None, kalite.HUKUM_TEKRAR_BAK, kalite.SEBEP_DOYGUNLUK, "", (), 0.0, 0.5)
    assert g.olay_satiri(tekrar).ton == "dikkat"
    satirlar = [s, g.olay_satiri(tekrar), g.hata_olayi("x"), g.baglanti_olayi(1.2)]
    assert g.olay_sayilari(satirlar) == (1, 1, 2)
    assert "1,2 s" in g.baglanti_olayi(1.2).metin
