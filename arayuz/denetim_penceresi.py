"""Kalite denetimi penceresi — operatörün parçaya bakıp hüküm gördüğü ekran.

Soldaki alan kameranın karesidir: her delik hükmüne göre renkli çerçeveli
(yeşil sağlam, kırmızı kusurlu, sarı emin değilim, çarpı açılmamış). Sağda
büyük bir hüküm yazısı (GEÇTİ / KALDI / TEKRAR BAK), neden olduğunu ve ne
yapılacağını söyleyen bir cümle, kusurlu deliklerin listesi ve oturum
sayaçları durur.

Pencere KARAR VERMEZ: cümleler ve sayaçlar `arayuz/denetim_gorunumu.py`'de,
hüküm `yetenek/kalite.py`'de. Burada yalnız gösterilir. cv2 görmez; kare
çocuk süreçte çizilmiş gelir (`arayuz/denetim_sureci.py`).

Kol denetim sırasında hareket etmez; denetim sürerken düğme kilitlenir ve
"Denetleniyor" yazar (bir kare ~0.6 s sürüyor, PROJE.md §8). Pencere
kapatılırsa çocuk süreç düzgün kapatılır: kol ve kamera bağlantısı açık
kalmaz.
"""

from __future__ import annotations

from typing import Any, Mapping, Optional

from PySide6.QtCore import Qt
from PySide6.QtGui import QGuiApplication, QKeySequence, QShortcut
from PySide6.QtWidgets import (
    QComboBox,
    QHBoxLayout,
    QLabel,
    QListWidget,
    QListWidgetItem,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

from arayuz import bicim, denetim_gorunumu
from arayuz.denetim_iscisi import DenetimIscisi
from arayuz.ogretme_penceresi import KareGorunumu
from common import ayarlar

# Palet anahtarı -> QSS'teki nesne adı (arayuz/bicim.py: QLabel#basari, #hata,
# #uyari, #aciklama). Renk ayardan gelir; burada yalnız hangi etiketin hangi
# stile bağlanacağı seçilir.
_NESNE_ADI = {
    denetim_gorunumu.RENK_GECTI: "basari",
    denetim_gorunumu.RENK_KALDI: "hata",
    denetim_gorunumu.RENK_TEKRAR: "uyari",
    denetim_gorunumu.RENK_BEKLIYOR: "aciklama",
}

_SENARYO_ETIKETLERI = {
    "saglam": "Sağlam parça",
    "acilmamis_vida": "Açılmamış vida deliği",
    "kayma_0.5mm": "Delik 0.5 mm kaymış",
    "kayma_1mm": "Delik 1 mm kaymış",
    "kayma_2mm": "Delik 2 mm kaymış",
    "kayma_4mm": "Delik 4 mm kaymış",
    "cap_x1.10": "Delik %10 büyük",
    "cap_x1.25": "Delik %25 büyük",
    "cap_x1.50": "Delik %50 büyük",
    "pim_eksik": "Pim takılı değil",
    "vida_dolu": "Vida deliği dolu",
}


class DenetimPenceresi(QWidget):
    def __init__(
        self,
        robot_cfg: Mapping[str, Any],
        hucre_cfg: Mapping[str, Any],
        vision_cfg: Mapping[str, Any],
        isci: Optional[DenetimIscisi] = None,
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        denetim_cfg = ayarlar.al(hucre_cfg, "operator.denetim")
        qt_cfg = ayarlar.al(hucre_cfg, "operator.qt")
        self.setWindowTitle(str(ayarlar.al(denetim_cfg, "pencere_adi")))
        genislik, yukseklik = (int(x) for x in ayarlar.al(denetim_cfg, "acilis_boyutu_px"))
        self.resize(genislik, yukseklik)

        self._sayac = denetim_gorunumu.Sayac()
        self._hazir = False
        self._mesgul = False

        sistem_koyu = _sistem_koyu_mu()
        tema = bicim.tema_sec(str(ayarlar.al(qt_cfg, "tema")), sistem_koyu)
        self.setStyleSheet(bicim.qss(qt_cfg, tema))

        self._kare = KareGorunumu(ayarlar.al(hucre_cfg, "operator.ogretme.renkler"))
        self._kare.setAccessibleName("Kameranın gördüğü kare, delikler hükmüne göre işaretli")

        self._hukum = QLabel()
        self._hukum.setAccessibleName("Parçanın hükmü")
        # Boyut QSS ile verilir: genel stylesheet'in `font-size`ı QFont'u
        # ezer (ölçüldü: setPointSize hiçbir etki yapmadı). Renk genel
        # stylesheet'teki nesne adı kuralından gelmeye devam eder.
        self._hukum.setStyleSheet(
            f"font-size: {int(ayarlar.al(denetim_cfg, 'hukum_yazi_px'))}px;"
            " font-weight: 700;"
        )
        self._hukum.setAlignment(Qt.AlignLeft | Qt.AlignVCenter)
        self._aciklama = QLabel()
        self._aciklama.setWordWrap(True)
        self._aciklama.setAccessibleName("Hükmün açıklaması")

        self._kusurlar = QListWidget()
        self._kusurlar.setAccessibleName("Kusurlu delikler")
        self._kusurlar.setFocusPolicy(Qt.NoFocus)

        self._durum = QLabel("Kamera ve kol bağlanıyor…")
        self._durum.setObjectName("aciklama")
        self._durum.setWordWrap(True)
        self._durum.setAccessibleName("Bağlantı durumu")

        self._senaryo = QComboBox()
        self._senaryo.setAccessibleName("Simülasyon parçası")
        self._senaryo.setToolTip("Yalnız simülasyonda: kameranın önüne hangi parçanın geleceği")
        self._senaryo_etiketi = QLabel("Simülasyondaki parça")
        self._senaryo_etiketi.setObjectName("aciklama")
        self._senaryo.hide()
        self._senaryo_etiketi.hide()

        self._denetle = QPushButton("Denetle")
        self._denetle.setObjectName("birincil")
        self._denetle.setAccessibleName("Parçayı denetle")
        self._denetle.setToolTip("Parçaya bak ve hükmü göster (Enter)")
        self._denetle.setEnabled(False)
        self._denetle.clicked.connect(self._denetle_istendi)

        self._sifirla = QPushButton("Sayaçları sıfırla")
        self._sifirla.setAccessibleName("Oturum sayaçlarını sıfırla")
        self._sifirla.clicked.connect(self._sayaclari_sifirla)

        self._sayac_etiketi = QLabel()
        self._sayac_etiketi.setAccessibleName("Oturum sayaçları")

        sag = QVBoxLayout()
        sag.addWidget(self._hukum)
        sag.addWidget(self._aciklama)
        sag.addWidget(QLabel("Kusurlu delikler"))
        sag.addWidget(self._kusurlar, 1)
        sag.addWidget(self._sayac_etiketi)
        sag.addWidget(self._senaryo_etiketi)
        sag.addWidget(self._senaryo)
        sag.addWidget(self._denetle)
        sag.addWidget(self._sifirla)
        sag.addWidget(self._durum)
        sag_kutu = QWidget()
        sag_kutu.setLayout(sag)
        sag_kutu.setFixedWidth(int(ayarlar.al(denetim_cfg, "panel_genisligi_px")))

        ana = QHBoxLayout(self)
        ana.addWidget(self._kare, 1)
        ana.addWidget(sag_kutu)

        # Sıra: Denetle → Sıfırla (Tab); kusur listesi odak almaz.
        self.setTabOrder(self._senaryo, self._denetle)
        self.setTabOrder(self._denetle, self._sifirla)
        for tus in ("Return", "Enter"):
            QShortcut(QKeySequence(tus), self, activated=self._denetle_istendi)

        self._goster_bekleyen()

        self._isci = isci or DenetimIscisi(robot_cfg, hucre_cfg, vision_cfg, self)
        self._isci.hazir.connect(self._hazir_oldu)
        self._isci.sonuc.connect(self._sonuc_geldi)
        self._isci.basarisiz.connect(self._hata_geldi)
        self._isci.start()

    # --- işçiden gelenler ---------------------------------------------------

    def _hazir_oldu(self, kurulus_s: float, senaryolar) -> None:
        self._hazir = True
        self._durum.setText(f"Hazır (bağlantı {kurulus_s:.1f} s sürdü).")
        if senaryolar:
            for ad in senaryolar:
                self._senaryo.addItem(_SENARYO_ETIKETLERI.get(ad, ad), ad)
            self._senaryo.show()
            self._senaryo_etiketi.show()
        self._guncelle_dugme()

    def _sonuc_geldi(self, paket) -> None:
        self._mesgul = False
        self._sayac.ekle(paket)
        self._kare.goster(paket.kare_cizilmis_bgr)
        self._hukumu_goster(denetim_gorunumu.hukum_gorunumu(paket))
        self._kusurlar.clear()
        for cumle in denetim_gorunumu.kusur_cumleleri(paket):
            self._kusurlar.addItem(QListWidgetItem(cumle))
        self._sayac_etiketi.setText("\n".join(self._sayac.satirlar()))
        self._durum.setText(f"Son denetim {paket.sure_s:.1f} s sürdü.")
        self._guncelle_dugme()

    def _hata_geldi(self, mesaj: str) -> None:
        self._mesgul = False
        self._durum.setText(f"Hata: {mesaj}")
        self._durum.setObjectName("hata")
        self._stili_yenile(self._durum)
        self._guncelle_dugme()

    # --- operatörden gelenler -------------------------------------------------

    def _denetle_istendi(self) -> None:
        if not self._hazir or self._mesgul:
            return
        self._mesgul = True
        self._durum.setObjectName("aciklama")
        self._stili_yenile(self._durum)
        self._durum.setText("Denetleniyor…")
        self._guncelle_dugme()
        self._isci.denetle(self._senaryo.currentData() if self._senaryo.count() else None)

    def _sayaclari_sifirla(self) -> None:
        self._sayac.sifirla()
        self._sayac_etiketi.setText("\n".join(self._sayac.satirlar()))

    # --- gösterim -----------------------------------------------------------

    def _goster_bekleyen(self) -> None:
        self._hukumu_goster(denetim_gorunumu.bekleyen())
        self._sayac_etiketi.setText("\n".join(self._sayac.satirlar()))

    def _hukumu_goster(self, gorunum) -> None:
        self._hukum.setText(gorunum.baslik)
        self._hukum.setObjectName(_NESNE_ADI[gorunum.renk])
        self._stili_yenile(self._hukum)
        self._aciklama.setText(gorunum.aciklama)

    def _guncelle_dugme(self) -> None:
        self._denetle.setEnabled(self._hazir and not self._mesgul)

    @staticmethod
    def _stili_yenile(parca: QWidget) -> None:
        # setObjectName sonrası stylesheet'in yeniden uygulanması için.
        parca.style().unpolish(parca)
        parca.style().polish(parca)

    def closeEvent(self, olay) -> None:  # noqa: N802 — Qt adı
        """Kapanışta çocuk süreç düzgün kapatılır (kol/kamera bağlantısı açık kalmaz)."""
        if self._isci is not None and self._isci.isRunning():
            self._isci.kapat()
            self._isci.wait(3000)
        super().closeEvent(olay)


def _sistem_koyu_mu() -> Optional[bool]:
    """Sistemin tercihi; sorulamazsa None (bicim.tema_sec yedeğe düşer)."""
    uygulama = QGuiApplication.instance()
    if uygulama is None:
        return None
    from PySide6.QtCore import Qt as _Qt

    sema = uygulama.styleHints().colorScheme()
    if sema == _Qt.ColorScheme.Dark:
        return True
    if sema == _Qt.ColorScheme.Light:
        return False
    return None
