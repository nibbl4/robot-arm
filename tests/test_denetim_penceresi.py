"""Denetim penceresi testleri — `QT_QPA_PLATFORM=offscreen`, süreç DOĞMADAN.

İşçi sahte: gerçek `DenetimIscisi` `run()` içinde PyBullet süreci doğurur ve
bu testlerin işi pencerenin davranışı, hattın kendisi değil (hat
`app/kalite_olcum.py` ve elle ekran görüntüsüyle sınandı).
"""

from __future__ import annotations

import importlib.util
import os

import numpy as np
import pytest

from common import ayarlar
from yetenek import kalite
from yetenek.denetim import BulguSatiri, DenetimPaketi

_QT_VAR = importlib.util.find_spec("PySide6") is not None
qt_gerekli = pytest.mark.skipif(not _QT_VAR, reason="PySide6 kurulu degil")


@pytest.fixture(scope="module")
def qapp():
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PySide6.QtWidgets import QApplication

    return QApplication.instance() or QApplication([])


def _sahte_isci():
    from PySide6.QtCore import QObject, Signal

    class Sahte(QObject):
        hazir = Signal(float, object)
        sonuc = Signal(object)
        basarisiz = Signal(str)

        def __init__(self):
            super().__init__()
            self.istekler = []
            self.kapatildi = False

        def start(self):
            pass

        def isRunning(self):  # noqa: N802
            return True

        def wait(self, ms=0):
            return True

        def kapat(self):
            self.kapatildi = True

        def denetle(self, senaryo=None):
            self.istekler.append(senaryo)

    return Sahte()


def _pencere(qapp, tema="koyu"):
    from arayuz.denetim_penceresi import DenetimPenceresi

    hucre_cfg = ayarlar.yukle("cell.yaml")
    hucre_cfg["operator"]["qt"]["tema"] = tema
    isci = _sahte_isci()
    return DenetimPenceresi({}, hucre_cfg, {}, isci=isci), isci


def _paket(hukum, bulgular=(), sebep="tamam"):
    kare = np.zeros((48, 64, 3), dtype=np.uint8)
    return DenetimPaketi(kare, hukum, sebep, "", tuple(bulgular), 0.0, 0.5)


@qt_gerekli
def test_baglanmadan_denetle_dugmesi_kapali(qapp):
    pencere, isci = _pencere(qapp)
    assert not pencere._denetle.isEnabled()
    pencere._denetle_istendi()  # kısayol / tıklama yine de bir şey göndermemeli
    assert isci.istekler == []


@qt_gerekli
def test_hazir_olunca_dugme_acilir_ve_istek_gider(qapp):
    pencere, isci = _pencere(qapp)
    isci.hazir.emit(1.2, ["saglam", "pim_eksik"])
    assert pencere._denetle.isEnabled()
    assert pencere._senaryo.count() == 2  # simülasyonda parça seçici görünür
    pencere._senaryo.setCurrentIndex(1)
    pencere._denetle_istendi()
    assert isci.istekler == ["pim_eksik"]
    # Denetim sürerken ikinci istek gönderilmez, düğme kilitli.
    assert not pencere._denetle.isEnabled()
    pencere._denetle_istendi()
    assert isci.istekler == ["pim_eksik"]


@qt_gerekli
def test_gercek_hucrede_parca_secici_gizli(qapp):
    pencere, isci = _pencere(qapp)
    isci.hazir.emit(0.5, [])  # parca_sahnesi None -> senaryo listesi boş
    assert pencere._senaryo.count() == 0
    assert pencere._senaryo.isHidden()
    pencere._denetle_istendi()
    assert isci.istekler == [None]


@qt_gerekli
@pytest.mark.parametrize("tema", ["koyu", "acik"])
def test_hukumler_ekrana_yansir_iki_temada(qapp, tema):
    pencere, isci = _pencere(qapp, tema)
    isci.hazir.emit(0.1, [])

    isci.sonuc.emit(_paket(kalite.HUKUM_GECTI))
    assert pencere._hukum.text() == "GEÇTİ"
    assert pencere._hukum.objectName() == "basari"
    assert pencere._kusurlar.count() == 0

    kusur = BulguSatiri("vida_1_1", "vida", kalite.BULGU_ACILMAMIS, None, None, "")
    isci.sonuc.emit(_paket(kalite.HUKUM_KALDI, [kusur]))
    assert pencere._hukum.text() == "KALDI"
    assert pencere._hukum.objectName() == "hata"
    assert pencere._kusurlar.count() == 1
    assert "açılmamış" in pencere._kusurlar.item(0).text()

    isci.sonuc.emit(_paket(kalite.HUKUM_TEKRAR_BAK, sebep=kalite.SEBEP_DOYGUNLUK))
    assert pencere._hukum.text() == "TEKRAR BAK"
    assert pencere._hukum.objectName() == "uyari"
    assert "parlak" in pencere._aciklama.text()
    # Önceki denetimin kusur listesi yeni hükümde KALMAZ.
    assert pencere._kusurlar.count() == 0

    assert "Bakılan parça: 3" in pencere._sayac_etiketi.text()
    pencere._sayaclari_sifirla()
    assert "Bakılan parça: 0" in pencere._sayac_etiketi.text()


@qt_gerekli
def test_hata_gelince_dugme_yeniden_acilir(qapp):
    pencere, isci = _pencere(qapp)
    isci.hazir.emit(0.1, [])
    pencere._denetle_istendi()
    assert not pencere._denetle.isEnabled()
    isci.basarisiz.emit("RuntimeError: kamera yok")
    assert pencere._denetle.isEnabled()
    assert "kamera yok" in pencere._durum.text()


@qt_gerekli
def test_kapanista_isci_kapatilir(qapp):
    pencere, isci = _pencere(qapp)
    pencere.close()
    assert isci.kapatildi


@qt_gerekli
def test_erisilebilir_adlar_tamam(qapp):
    """Ekran okuyucu ve test için: her etkileşimli parçanın adı var."""
    pencere, _ = _pencere(qapp)
    for parca in (pencere._kare, pencere._hukum, pencere._kusurlar, pencere._denetle,
                  pencere._sifirla, pencere._senaryo):
        assert parca.accessibleName(), parca
