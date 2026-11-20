"""Denetci entegrasyon testi — gerçek simülasyon sahnesi, kamera ve dedektörle.

AĞIR: PyBullet kare render'ı yapar. Çocuk süreç ve Qt BU TESTTE YOK; onlar
`tests/test_denetim_penceresi.py` (sahte işçi) ve elle ekran görüntüsüyle
sınandı. Burada sınanan, çekirdeğin sağlam parçaya GEÇTİ, kusurluya KALDI
demesi ve paketin turşulanabilir olması.
"""

from __future__ import annotations

import pickle

import pytest

from arayuz import denetim_sureci
from common import ayarlar, fabrika
from common import parca_modeli
from driver.base import DurumKodu
from sim import kusur_senaryolari
from yetenek import kalite
from yetenek.denetim import Denetci

pytestmark = pytest.mark.agir


@pytest.fixture(scope="module")
def ortam(robot_cfg, hucre_cfg):
    vision_cfg = ayarlar.yukle("vision.yaml")
    kol = fabrika.robot_surucusu_yap(robot_cfg, hucre_cfg)
    kol.baglan()
    kamera = fabrika.kamera_yap(hucre_cfg, kol)
    kamera.baglan()
    sahne = fabrika.parca_sahnesi_yap(hucre_cfg, kol)
    kol.eklem_git(ayarlar.al(robot_cfg, "robot.baslangic_eklem_acilari_rad"))
    while not kol.bitti_mi():
        pass
    from driver.base import Poz

    tarama = ayarlar.al(hucre_cfg, "tarama.pozlar")[0]
    kol.poz_git(Poz.rpy_den(ayarlar.al(tarama, "konum_m"), ayarlar.al(tarama, "rpy_rad")))
    while not kol.bitti_mi():
        pass
    assert kol.durum_al().durum is DurumKodu.HAZIR
    parca_cfg = ayarlar.yukle(ayarlar.al(hucre_cfg, "hucre.parca.tanim_dosyasi"))
    denetci = Denetci(
        kamera,
        fabrika.dedektor_yap(vision_cfg, parca_cfg, hucre_cfg),
        parca_modeli.yukle(parca_cfg),
        vision_cfg,
        hucre_cfg,
    )
    yield denetci, sahne
    kamera.kes()
    kol.kes()


def _denetle(ortam, senaryo, hucre_cfg):
    denetci, sahne = ortam
    _, dolu, kusurlar, _ = kusur_senaryolari.bul(senaryo)
    sahne.kusur_ayarla([tuple(d) for d in dolu], kusurlar)
    sahne.yerlestir()
    return denetim_sureci.cizilmis_paket(denetci.denetle(), hucre_cfg)


def test_saglam_parca_gecer(ortam, hucre_cfg):
    paket = _denetle(ortam, "saglam", hucre_cfg)
    assert paket.hukum == kalite.HUKUM_GECTI
    assert paket.kare_cizilmis_bgr.ndim == 3 and paket.kare_cizilmis_bgr.shape[2] == 3


@pytest.mark.parametrize(
    "senaryo,beklenen",
    [
        ("acilmamis_vida", kalite.BULGU_ACILMAMIS),
        ("kayma_2mm", kalite.BULGU_KAYMIS),
        ("cap_x1.25", kalite.BULGU_CAP_HATALI),
        ("pim_eksik", kalite.BULGU_ICI_YANLIS),
    ],
)
def test_kusurlu_parca_kalir_ve_kusur_adiyla_soylenir(ortam, hucre_cfg, senaryo, beklenen):
    paket = _denetle(ortam, senaryo, hucre_cfg)
    assert paket.hukum == kalite.HUKUM_KALDI
    assert [b.bulgu for b in paket.bulgular if b.bulgu != kalite.BULGU_TAMAM] == [beklenen]


def test_paket_tursulanabilir(ortam, hucre_cfg):
    """Çocuk süreçten kuyrukla geçer; turşulanamazsa süreç sessizce ölür."""
    paket = _denetle(ortam, "acilmamis_vida", hucre_cfg)
    geri = pickle.loads(pickle.dumps(paket))
    assert geri.hukum == paket.hukum
    assert (geri.kare_cizilmis_bgr == paket.kare_cizilmis_bgr).all()
