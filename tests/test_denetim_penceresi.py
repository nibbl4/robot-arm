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
        tarif_degisti = Signal(str, int)

        def __init__(self):
            super().__init__()
            self.istekler = []
            self.tarif_istekleri = []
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

        def tarif_degistir(self, yol):
            self.tarif_istekleri.append(yol)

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
    assert pencere._hukum.property("ton") == "iyi"
    assert pencere._durum_alani.property("ton") == "iyi"
    assert pencere._kusurlar.count() == 0

    kusur = BulguSatiri("vida_1_1", "vida", kalite.BULGU_ACILMAMIS, None, None, "")
    isci.sonuc.emit(_paket(kalite.HUKUM_KALDI, [kusur]))
    assert pencere._hukum.text() == "KALDI"
    assert pencere._hukum.property("ton") == "kotu"
    assert pencere._durum_alani.property("ton") == "kotu"
    assert pencere._kusurlar.count() == 1
    assert "açılmamış" in pencere._kusurlar.metin(0)

    isci.sonuc.emit(_paket(kalite.HUKUM_TEKRAR_BAK, sebep=kalite.SEBEP_DOYGUNLUK))
    assert pencere._hukum.text() == "TEKRAR BAK"
    assert pencere._hukum.property("ton") == "dikkat"
    assert "parlak" in pencere._aciklama.text()
    # Önceki denetimin kusur listesi yeni hükümde KALMAZ.
    assert pencere._kusurlar.count() == 0

    assert "Bakılan parça: 3" in pencere._sayac_etiketi.text()
    pencere._sayaclari_sifirla()
    assert "Bakılan parça: 0" in pencere._sayac_etiketi.text()


@qt_gerekli
def test_delik_tablosu_kusuru_yalniz_ilgili_hucrede_boyar(qapp):
    """Renk durum anlatır: tablo nötr, yalnız kusurlu hücre ve sonuç boyanır."""
    pencere, isci = _pencere(qapp)
    isci.hazir.emit(0.1, [])
    saglam = BulguSatiri("pim_0", "pim", kalite.BULGU_TAMAM, 0.04, 12.0, "")
    kayik = BulguSatiri("vida_2", "vida", kalite.BULGU_KAYMIS, 3.9, 12.1, "")
    isci.sonuc.emit(_paket(kalite.HUKUM_KALDI, [saglam, kayik]))

    t = pencere._tablo
    assert t.rowCount() == 2
    assert [t.item(0, j).text() for j in range(6)] == ["1", "pim_0", "pim", "0,04", "12,0", "Uygun"]
    assert t.item(1, 3).text() == "3,90"  # Türkçe ondalık virgülü
    assert t.item(1, 0).text() == "2"  # numara kadrajdaki rozetle aynı
    arka_plan = lambda s, j: t.item(s, j).background().color().name()  # noqa: E731
    kotu_zemin = pencere._r["kotu_zemin"]
    # Kusurlu satırda yalnız sapma ve sonuç boyanır...
    assert arka_plan(1, 3) == kotu_zemin and arka_plan(1, 5) == kotu_zemin
    assert arka_plan(1, 1) != kotu_zemin and arka_plan(1, 4) != kotu_zemin
    # ...sağlam satır tamamen nötr.
    assert all(arka_plan(0, j) != kotu_zemin for j in range(6))


@qt_gerekli
def test_pencere_yazisi_gercekten_IBM_Plex(qapp):
    """Qt istenen yazıyı bulamazsa SESSİZCE başka yazıya düşer; ölçülen budur."""
    from PySide6.QtGui import QFontInfo

    pencere, _ = _pencere(qapp)
    pencere.show()
    qapp.processEvents()
    ana = QFontInfo(pencere._aciklama.font()).family()
    mono = QFontInfo(pencere._saat.font()).family()
    hukum = pencere._hukum
    hukum.ensurePolished()
    assert ana == "IBM Plex Sans", ana
    assert mono == "IBM Plex Mono", mono
    assert QFontInfo(hukum.font()).family() == "IBM Plex Sans"
    pencere.close()


@qt_gerekli
def test_makine_durumu_asamalari_banda_yansir(qapp):
    pencere, isci = _pencere(qapp)
    assert pencere._makine_kelime.text() == "BAĞLANIYOR"
    isci.hazir.emit(0.1, [])
    assert pencere._makine_kelime.text() == "HAZIR"
    pencere._denetle_istendi()
    assert pencere._makine_kelime.text() == "DENETLENİYOR"
    assert pencere._durum_alani.property("ton") == "calisiyor"
    isci.basarisiz.emit("RuntimeError: kamera yok")
    assert pencere._makine_kelime.text() == "HATA"
    assert pencere._durum_alani.property("ton") == "kotu"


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


@qt_gerekli
def test_kusur_listesi_numarayi_tabloyla_ayni_tasir_ve_bosken_yer_kaplamaz(qapp):
    pencere, isci = _pencere(qapp)
    pencere.show()
    isci.hazir.emit(0.1, [])
    isci.sonuc.emit(_paket(kalite.HUKUM_GECTI))
    assert pencere._kusurlar.isHidden(), "kusur yokken liste yer tutuyor"

    saglam = BulguSatiri("pim_0", "pim", kalite.BULGU_TAMAM, 0.04, 12.0, "")
    kayik = BulguSatiri("vida_1_1", "vida", kalite.BULGU_KAYMIS, 1.9, 12.0, "")
    isci.sonuc.emit(_paket(kalite.HUKUM_KALDI, [saglam, kayik]))
    assert not pencere._kusurlar.isHidden()
    assert pencere._kusurlar.count() == 1
    # Kusurlu delik tabloda 2. satır; kusur satırı da onu 2 diye gösteriyor.
    assert pencere._tablo.item(1, 0).text() == "2"
    rozet = pencere._kusurlar.findChildren(type(pencere._hukum), "noRozet")
    assert [r.text() for r in rozet] == ["2"]
    pencere.close()


@qt_gerekli
def test_kalite_rozeti_kucuk_ve_durum_bantta_tek_kez_buyuk(qapp):
    """Aynı büyüklükte iki durum kutusu yok: büyük kelime yalnız bantta, kalite
    panelinde rozet (yükseklik bandın durum alanının çok altında)."""
    pencere, isci = _pencere(qapp)
    pencere.show()
    qapp.processEvents()
    isci.hazir.emit(0.1, [])
    isci.sonuc.emit(_paket(kalite.HUKUM_GECTI))
    qapp.processEvents()
    assert pencere._hukum.height() < pencere._durum_alani.height()
    assert pencere._makine_kelime.text() == pencere._hukum.text() == "GEÇTİ"
    pencere.close()


@qt_gerekli
def test_kusurlu_hucrenin_zemini_EKRANDA_boyaniyor(qapp):
    """GÖRÜNTÜDEN ölçülür, modelden değil. Stil dosyasındaki `::item` kuralı
    Qt'nin hücre zemini çizimini sessizce kapatıyordu: model doğruydu
    (`item.background()`), ekrandaki piksel panel rengiydi. Bu test render
    edilmiş pikseli okur."""
    pencere, isci = _pencere(qapp)
    pencere.show()
    isci.hazir.emit(0.1, [])
    saglam = BulguSatiri("pim_0", "pim", kalite.BULGU_TAMAM, 0.04, 12.0, "")
    kayik = BulguSatiri("vida_2", "vida", kalite.BULGU_KAYMIS, 3.9, 12.1, "")
    isci.sonuc.emit(_paket(kalite.HUKUM_KALDI, [saglam, kayik]))
    qapp.processEvents()

    t = pencere._tablo
    imge = t.viewport().grab().toImage()

    def piksel(satir, sutun):
        kutu = t.visualItemRect(t.item(satir, sutun))
        return imge.pixelColor(kutu.left() + 3, kutu.top() + 3).name()

    kotu_zemin = pencere._r["kotu_zemin"].lower()
    panel = pencere._r["panel"].lower()
    assert piksel(1, 3) == kotu_zemin, "kusurlu sapma hucresi boyanmadi"
    assert piksel(1, 5) == kotu_zemin, "kusurlu sonuc hucresi boyanmadi"
    assert piksel(0, 3) == panel and piksel(0, 5) == panel, "saglam satir nötr olmali"
    pencere.close()


@qt_gerekli
def test_tablo_satirlari_alani_dolduruyor_ama_tavani_gecmiyor(qapp):
    pencere, isci = _pencere(qapp)
    pencere.show()
    isci.hazir.emit(0.1, [])
    bulgular = [BulguSatiri(f"vida_{i}", "vida", kalite.BULGU_TAMAM, 0.02, 12.0, "") for i in range(6)]
    isci.sonuc.emit(_paket(kalite.HUKUM_GECTI, bulgular))
    qapp.processEvents()
    hmi = ayarlar.al(ayarlar.yukle("cell.yaml"), "operator.hmi")
    taban = int(ayarlar.al(hmi, "olcu.tablo_satir_px"))
    tavan = int(ayarlar.al(hmi, "olcu.tablo_satir_azami_px"))
    yuksekler = {pencere._tablo.rowHeight(i) for i in range(6)}
    assert len(yuksekler) == 1 and taban <= yuksekler.pop() <= tavan
    pencere.close()


@qt_gerekli
def test_sonuc_yokken_tablo_yerine_aciklama_gorunur(qapp):
    pencere, isci = _pencere(qapp)
    pencere.show()
    assert pencere._tablo.isHidden() and not pencere._tablo_bos.isHidden()
    isci.hazir.emit(0.1, [])
    isci.sonuc.emit(_paket(kalite.HUKUM_GECTI, [BulguSatiri("v", "vida", kalite.BULGU_TAMAM, 0.0, 12.0, "")]))
    assert not pencere._tablo.isHidden() and pencere._tablo_bos.isHidden()
    pencere.close()


@qt_gerekli
def test_kalite_paneli_kusur_listesi_gizlenince_kuculuyor(qapp):
    """Kusurlu parçadan sağlam parçaya geçince boşalan yükseklik tablo paneline
    gitmeli. Kök yerleşimi `activate()` etmek yetmiyordu: panel kusurlu
    parçadaki boyunda (129 px) donuyordu, olması gereken 84 px'ti."""
    pencere, isci = _pencere(qapp)
    pencere.resize(1280, 800)
    pencere.show()
    qapp.processEvents()
    isci.hazir.emit(0.1, [])
    iyi = [BulguSatiri(f"vida_{i}", "vida", kalite.BULGU_TAMAM, 0.02, 12.0, "") for i in range(6)]
    kayik = iyi[:5] + [BulguSatiri("vida_5", "vida", kalite.BULGU_KAYMIS, 1.9, 12.0, "")]

    def panel_boyu():
        w = pencere._hukum
        while w is not None and w.objectName() != "panel":
            w = w.parentWidget()
        qapp.processEvents()
        return w.height()

    isci.sonuc.emit(_paket(kalite.HUKUM_KALDI, kayik))
    kusurlu = panel_boyu()
    isci.sonuc.emit(_paket(kalite.HUKUM_GECTI, iyi))
    saglam = panel_boyu()
    assert saglam < kusurlu - 20, (saglam, kusurlu)
    # Sağlam parçada panelin boyu, ilk sağlam sonuçtakiyle aynı olmalı.
    pencere.close()


# --- kabuk: sayfalar, gezinti, alarm sayaçları, olay kaydı -----------------


def _kusurlu():
    return BulguSatiri("vida_1_1", "vida", kalite.BULGU_ACILMAMIS, None, None, "")


@qt_gerekli
def test_sayfalar_ayardan_geliyor_ve_gezintide_dugmeleri_var(qapp):
    pencere, _ = _pencere(qapp)
    ayardaki = [str(a) for a in ayarlar.al(ayarlar.yukle("cell.yaml"), "operator.hmi.sayfalar")]
    assert pencere._gezinti.anahtarlar() == ayardaki
    assert ayardaki == ["denetim", "ogretme", "olaylar"]
    assert pencere._yigin.acik() == "denetim"
    pencere.close()


@qt_gerekli
def test_gezinti_dugmesi_sayfayi_degistiriyor_ve_eylem_bolgesi_ona_uyuyor(qapp):
    pencere, _ = _pencere(qapp)
    # Offscreen pencere gösterilmemiş: `isVisible` yerine açıkça gizlenmedi mi.
    pencere._gezinti.tus("olaylar").click()
    assert pencere._yigin.acik() == "olaylar"
    assert pencere._gezinti.tus("olaylar").isChecked()
    assert pencere._denetle.isHidden() and pencere._sifirla.isHidden()
    assert pencere._gezinti.eylem_bolgesi.isHidden()
    pencere._gezinti.tus("denetim").click()
    assert pencere._yigin.acik() == "denetim"
    assert not pencere._denetle.isHidden() and not pencere._sifirla.isHidden()
    pencere.close()


@qt_gerekli
def test_enter_baska_sayfadayken_denetim_baslatmiyor(qapp):
    pencere, isci = _pencere(qapp)
    isci.hazir.emit(0.1, [])
    pencere._gezinti.tus("olaylar").click()
    pencere._denetle_istendi()  # Enter kısayolunun çağırdığı yer
    assert isci.istekler == []
    pencere._gezinti.tus("denetim").click()
    pencere._denetle_istendi()
    assert isci.istekler == [None]
    pencere.close()


@qt_gerekli
def test_olay_kaydi_ve_alarm_sayaclari_ayni_sayiyi_gosteriyor(qapp):
    pencere, isci = _pencere(qapp)
    isci.hazir.emit(0.1, [])
    isci.sonuc.emit(_paket(kalite.HUKUM_GECTI))
    isci.sonuc.emit(_paket(kalite.HUKUM_KALDI, [_kusurlu()]))
    isci.sonuc.emit(_paket(kalite.HUKUM_TEKRAR_BAK, sebep=kalite.SEBEP_DOYGUNLUK))
    isci.basarisiz.emit("kamera kesildi")

    olaylar = pencere._olaylar
    assert [s.tur for s in olaylar.satirlar()] == ["Bilgi", "Hüküm", "Hüküm", "Hüküm", "Hata"]
    # kırmızı: KALDI + hata, sarı: TEKRAR BAK, mavi: bağlantı bilgisi + GEÇTİ
    assert olaylar.sayilar() == (2, 1, 2)
    b = pencere._bant
    assert (b.alarm_kotu.text(), b.alarm_dikkat.text(), b.alarm_bilgi.text()) == ("2", "1", "2")
    # En yeni en üstte.
    assert "kamera kesildi" in olaylar._tablo.item(0, 2).text()
    pencere.close()


@qt_gerekli
def test_alarm_sayacina_tiklamak_olaylari_aciyor(qapp):
    pencere, _ = _pencere(qapp)
    pencere._bant.alarm_kotu.click()
    assert pencere._yigin.acik() == "olaylar"
    pencere.close()


@qt_gerekli
def test_olay_kaydi_azami_adedi_asmiyor(qapp):
    from arayuz import denetim_gorunumu as g
    from arayuz.olay_sayfasi import OlaySayfasi
    from arayuz import bicim

    hmi = ayarlar.al(ayarlar.yukle("cell.yaml"), "operator.hmi")
    from arayuz import yazi

    yazi.yukle(hmi)
    sayfa = OlaySayfasi(hmi, bicim.hmi_palet(hmi, "acik"), 3)
    for i in range(5):
        sayfa.ekle(g.hata_olayi(f"olay {i}"))
    assert len(sayfa.satirlar()) == 3 == sayfa._tablo.rowCount()
    assert sayfa._tablo.item(0, 2).text() == "olay 4"  # en yeni üstte
    assert sayfa.satirlar()[0].metin == "olay 2"  # en eskiler silindi


@qt_gerekli
def test_buyuk_olcu_degerleri_pakete_gore_doluyor(qapp):
    pencere, isci = _pencere(qapp)
    isci.hazir.emit(0.1, [])
    assert [d.text() for d in pencere._olcu_degerleri] == ["—", "—"]
    kayik = BulguSatiri("vida_1_1", "vida", kalite.BULGU_KAYMIS, 1.97, 13.2, "")
    iyi = BulguSatiri("vida_0_1", "vida", kalite.BULGU_TAMAM, 0.03, 13.3, "")
    isci.sonuc.emit(_paket(kalite.HUKUM_KALDI, [iyi, kayik]))
    assert [d.text() for d in pencere._olcu_degerleri] == ["1,97", "1"]
    pencere.close()


@qt_gerekli
def test_bilinmeyen_ya_da_eksik_sayfa_ayari_pencereyi_acmiyor(qapp):
    from arayuz.denetim_penceresi import DenetimPenceresi

    for liste, parca in ((["denetim", "yok_boyle_sayfa"], "tanimsiz"), (["olaylar"], "denetim")):
        cfg = ayarlar.yukle("cell.yaml")
        cfg["operator"]["hmi"]["sayfalar"] = liste
        with pytest.raises(ValueError, match=parca):
            DenetimPenceresi({}, cfg, {}, isci=_sahte_isci())


@qt_gerekli
def test_ikon_dosyalari_var_ve_yukleniyor(qapp):
    from arayuz import hmi_kabuk

    for ad in ("denetim", "olaylar", "kamera", "hata", "uyari", "bilgi"):
        pm = hmi_kabuk.ikon_pixmap(ad, "#1f56a3", 24)
        assert not pm.isNull()
    with pytest.raises(FileNotFoundError):
        hmi_kabuk.ikon_pixmap("yok_boyle_ikon", "#000000", 24)


@qt_gerekli
def test_ikon_rengi_gercekten_uygulaniyor(qapp):
    """`currentColor` yerine verilen renk yazılmalı; yoksa ikon siyah çıkar ve
    koyu temada görünmez olurdu."""
    from arayuz import hmi_kabuk

    img = hmi_kabuk.ikon_pixmap("hata", "#ff0000", 24).toImage()
    kirmizi = sum(
        1 for x in range(img.width()) for y in range(img.height())
        if img.pixelColor(x, y).alpha() > 200 and img.pixelColor(x, y).red() > 200
        and img.pixelColor(x, y).green() < 60
    )
    assert kirmizi > 20, kirmizi


# --- tek pencere: sekmeler, bağlantı sahipliği, tarif seçimi ---------------


def _sahte_ogretme_ic():
    from PySide6.QtCore import Signal
    from PySide6.QtWidgets import QWidget

    class SahteIc(QWidget):
        mesgul_degisti = Signal(bool)
        kaydedildi = Signal(object)

        def __init__(self):
            super().__init__()
            self.mesgul = False
            self.kapatildi = 0

        def mesgul_mu(self):
            return self.mesgul

        def kapat(self):
            self.kapatildi += 1

    return SahteIc()


def _tek_pencere(qapp):
    """(pencere, doğan denetim işçileri, sahte öğretme içi)."""
    from arayuz.denetim_penceresi import DenetimPenceresi

    hucre_cfg = ayarlar.yukle("cell.yaml")
    iscilar = []
    yollar = []

    def yapici(yol):
        yollar.append(yol)
        isci = _sahte_isci()
        iscilar.append(isci)
        return isci

    pencere = DenetimPenceresi({}, hucre_cfg, {}, isci_yapici=yapici)
    ic = _sahte_ogretme_ic()
    pencere._ogretme._yapici = lambda: ic
    pencere._yollar = yollar
    return pencere, iscilar, ic


def _hazir(pencere, isci):
    isci.hazir.emit(0.5, [])


@qt_gerekli
def test_sekme_sirasi_denetim_ogretme_olaylar(qapp):
    pencere, _, _ = _tek_pencere(qapp)
    assert pencere._gezinti.anahtarlar() == ["denetim", "ogretme", "olaylar"]
    assert pencere._yigin.acik() == "denetim"


@qt_gerekli
def test_ogretmeye_gecince_denetim_baglantisi_kapaniyor_donunce_yenisi_doguyor(qapp):
    pencere, iscilar, ic = _tek_pencere(qapp)
    _hazir(pencere, iscilar[0])

    pencere._sayfa_istendi("ogretme")
    assert iscilar[0].kapatildi
    assert pencere._yigin.acik() == "ogretme"
    assert pencere._isci is None  # hiçbir an iki bağlantı yok

    pencere._sayfa_istendi("denetim")
    assert ic.kapatildi == 1
    assert len(iscilar) == 2 and pencere._isci is iscilar[1]
    assert pencere._yigin.acik() == "denetim"
    assert not pencere._denetle.isEnabled()  # yeni bağlantı kurulana kadar


@qt_gerekli
def test_eski_isciden_gec_gelen_sinyal_yeni_oturumu_bozmaz(qapp):
    pencere, iscilar, _ = _tek_pencere(qapp)
    _hazir(pencere, iscilar[0])
    pencere._sayfa_istendi("ogretme")
    iscilar[0].hazir.emit(0.1, [])  # kopuk işçi: dinlenmemeli
    assert not pencere._hazir


@qt_gerekli
def test_denetim_surerken_ogretme_sekmesi_kilitli(qapp):
    pencere, iscilar, _ = _tek_pencere(qapp)
    _hazir(pencere, iscilar[0])
    pencere._denetle_istendi()
    assert not pencere._gezinti.tus("ogretme").isEnabled()
    assert pencere._gezinti.tus("olaylar").isEnabled()  # olaylar hep açık
    pencere._sayfa_istendi("ogretme")  # tıklama gelse bile geçmez
    assert pencere._yigin.acik() == "denetim" and not iscilar[0].kapatildi
    iscilar[0].sonuc.emit(_paket(kalite.HUKUM_GECTI))
    assert pencere._gezinti.tus("ogretme").isEnabled()


@qt_gerekli
def test_olcum_surerken_denetim_sekmesi_kilitli_ve_bant_olcuyor_der(qapp):
    pencere, iscilar, ic = _tek_pencere(qapp)
    _hazir(pencere, iscilar[0])
    pencere._sayfa_istendi("ogretme")
    assert pencere._makine_kelime.text() == "PARÇA TANITMA"
    ic.mesgul = True
    ic.mesgul_degisti.emit(True)
    assert pencere._makine_kelime.text() == "ÖLÇÜYOR"
    assert not pencere._gezinti.tus("denetim").isEnabled()
    pencere._sayfa_istendi("denetim")
    assert pencere._yigin.acik() == "ogretme"
    ic.mesgul = False
    ic.mesgul_degisti.emit(False)
    assert pencere._gezinti.tus("denetim").isEnabled()
    assert pencere._makine_kelime.text() == "PARÇA TANITMA"


@qt_gerekli
def test_enter_ogretme_sekmesinde_denetim_baslatmaz(qapp):
    pencere, iscilar, _ = _tek_pencere(qapp)
    _hazir(pencere, iscilar[0])
    pencere._sayfa_istendi("ogretme")
    pencere._denetle_istendi()
    assert iscilar[0].istekler == []


@qt_gerekli
def test_olaylar_sekmesi_sahibi_degistirmez(qapp):
    pencere, iscilar, _ = _tek_pencere(qapp)
    _hazir(pencere, iscilar[0])
    pencere._sayfa_istendi("olaylar")
    pencere._sayfa_istendi("denetim")
    assert len(iscilar) == 1 and not iscilar[0].kapatildi


@qt_gerekli
def test_kapanista_iki_taraf_da_kapaniyor(qapp):
    pencere, iscilar, ic = _tek_pencere(qapp)
    pencere._sayfa_istendi("ogretme")
    pencere._sayfa_istendi("denetim")
    pencere.close()
    assert ic.kapatildi >= 2 and iscilar[-1].kapatildi


@qt_gerekli
def test_kaydedilen_tarif_secicide_secili_gelir_ve_yeni_isci_onunla_kurulur(qapp, tmp_path):
    pencere, iscilar, ic = _tek_pencere(qapp)
    _hazir(pencere, iscilar[0])
    pencere._sayfa_istendi("ogretme")
    yol = tmp_path / "parts" / "yeni_plaka.yaml"
    ic.kaydedildi.emit(yol)
    assert pencere._tarif_secici.currentData() == "parts/yeni_plaka.yaml"
    assert pencere._tarif_secici.currentText() == "yeni_plaka"
    pencere._sayfa_istendi("denetim")
    assert pencere._yollar[-1] == "parts/yeni_plaka.yaml"
    assert any("Yeni parça kaydedildi: yeni_plaka." in o.metin for o in pencere._olaylar._satirlar)


@qt_gerekli
def test_tarif_secimi_isciye_gider_ve_cevap_gelene_kadar_denetle_kilitli(qapp):
    pencere, iscilar, _ = _tek_pencere(qapp)
    _hazir(pencere, iscilar[0])
    secici = pencere._tarif_secici
    sira = next(i for i in range(secici.count()) if secici.itemData(i) != pencere._etkin_tarif)
    yeni = secici.itemData(sira)
    secici.setCurrentIndex(sira)
    pencere._tarif_secildi(sira)
    assert iscilar[0].tarif_istekleri == [yeni]
    assert not pencere._denetle.isEnabled()
    iscilar[0].tarif_degisti.emit("x", 6)
    assert pencere._denetle.isEnabled()
    assert pencere._etkin_tarif == yeni


@qt_gerekli
def test_bozuk_tarif_secimi_eskisine_geri_doner(qapp):
    pencere, iscilar, _ = _tek_pencere(qapp)
    _hazir(pencere, iscilar[0])
    eski = pencere._etkin_tarif
    secici = pencere._tarif_secici
    sira = next(i for i in range(secici.count()) if secici.itemData(i) != eski)
    secici.setCurrentIndex(sira)
    pencere._tarif_secildi(sira)
    iscilar[0].basarisiz.emit("AyarHatasi: bozuk")
    assert secici.currentData() == eski
    assert pencere._etkin_tarif == eski


@qt_gerekli
def test_tarif_listesi_yedekleri_eler_ve_siralar(tmp_path):
    from arayuz import denetim_gorunumu

    d = tmp_path / "parts"
    d.mkdir()
    for ad in ("b.yaml", "a.yaml", "a.yaml.yedek"):
        (d / ad).write_text("x: 1\n")
    assert denetim_gorunumu.tarif_listesi(d) == [("a", "parts/a.yaml"), ("b", "parts/b.yaml")]
