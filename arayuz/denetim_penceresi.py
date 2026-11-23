"""Kalite denetimi penceresi — operatörün parçaya bakıp hüküm gördüğü ekran.

Görsel dil: endüstriyel makine paneli (`operator.hmi`, `arayuz/bicim.py:
hmi_qss`). Pencere bir KABUK (`arayuz/hmi_kabuk.py`): üstte bant (makine
durumu karosu, hücre kimliği, mesaj alanı, kamera lambası, alarm sayaçları,
saat), ortada sayfa alanı, altta ikonlu gezinme çubuğu ve sağında eylem
bölgesi. Sayfalar ayardan gelir (`operator.hmi.sayfalar`): bugün Denetim ve
Olaylar. Denetim sayfasında solda kamera (koyu görüntüleme alanı), sağda
kalite sonucu ve delik tablosu, altta üretim sayaçları. Renk YALNIZ durum
anlatır; panel ayrımı yüzey tonu ve mavi üst çizgiyle.

Pencere KARAR VERMEZ: cümleler, tablo satırları, makine durumu, sayaçlar ve
olay satırları `arayuz/denetim_gorunumu.py`'de, hüküm `yetenek/kalite.py`'de.
Burada yalnız gösterilir. cv2 görmez; kare çocuk süreçte çizilmiş gelir
(`arayuz/denetim_sureci.py`).

Kol denetim sırasında hareket etmez; denetim sürerken düğme kilitlenir (bir
kare ~0.6 s sürüyor, PROJE.md §8). Pencere kapatılırsa çocuk süreç düzgün
kapatılır: kol ve kamera bağlantısı açık kalmaz.

Yazılar `assets/fonts` altından yüklenir ve açılışta DOĞRULANIR
(`arayuz/yazi.py`): istenen yüz bulunamazsa pencere açılmaz, sistem yazısına
sessizce düşmez.
"""

from __future__ import annotations

import time
from pathlib import Path
from typing import Any, Callable, Mapping, Optional

from PySide6.QtCore import Qt, QTimer
from PySide6.QtGui import QBrush, QColor, QGuiApplication, QKeySequence, QShortcut
from PySide6.QtWidgets import (
    QAbstractItemView,
    QComboBox,
    QFrame,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QPushButton,
    QSizePolicy,
    QStyledItemDelegate,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

from arayuz import bicim, denetim_gorunumu, yazi
from arayuz.denetim_iscisi import DenetimIscisi
from arayuz.hmi_kabuk import (  # noqa: F401 — Gosterge eski adıyla da erişilir
    AltGezinti,
    Gosterge,
    Sayfa,
    SayfaYigini,
    UstBant,
    panel_yap,
)
from arayuz.hmi_kabuk import ton_ver as _ton_ver
from arayuz.ogretme_sayfasi import OgretmeSayfasi
from arayuz.olay_sayfasi import OlaySayfasi
from arayuz.ogretme_penceresi import KareGorunumu
from common import ayarlar


_SENARYO_ETIKETLERI = {
    "saglam": "Sağlam parça",
    "acilmamis_vida": "Açılmamış vida deliği",
    "kayma_0.5mm": "Delik 0,5 mm kaymış",
    "kayma_1mm": "Delik 1 mm kaymış",
    "kayma_2mm": "Delik 2 mm kaymış",
    "kayma_4mm": "Delik 4 mm kaymış",
    "cap_x1.10": "Delik %10 büyük",
    "cap_x1.25": "Delik %25 büyük",
    "cap_x1.50": "Delik %50 büyük",
    "pim_eksik": "Pim takılı değil",
    "vida_dolu": "Vida deliği dolu",
}

_SUTUNLAR = ("No", "Delik", "Tip", "Sapma mm", "Çap mm", "Sonuç")
_SAYI_SUTUNLARI = (3, 4)  # sağa dayalı: rakamlar alt alta hizalı kalsın



class _ZeminliCizici(QStyledItemDelegate):
    """Hücrenin `BackgroundRole` zeminini GERÇEKTEN boyar.

    Stil dosyasında `::item` kuralı olunca Qt hücrenin model zeminini yok
    sayıyor (ölçüldü, 2026-11-23: kusurlu hücrenin pikseli panel rengiyle
    birebir aynıydı, `#212b37`, olması gereken kırmızı ton `#442421` değildi;
    veri doğruydu, ekranda görünmüyordu). Zemini burada kendimiz çiziyoruz.
    """

    def paint(self, boya, secenek, indeks) -> None:  # noqa: N802 — Qt adı
        zemin = indeks.data(Qt.BackgroundRole)
        if zemin is not None:
            boya.fillRect(secenek.rect, zemin)
        super().paint(boya, secenek, indeks)



class KusurListesi(QWidget):
    """Kusurlu deliklerin satırları: numara rozeti + tek cümle.

    Rozetin numarası kadrajdaki rozetle ve delik tablosundaki "No" sütunuyla
    AYNI sayıdır. Kusur yoksa liste hiç yer kaplamaz (eski, sabit yükseklikli
    kusur paneli boş durup ekranın dörtte birini yiyordu).
    """

    def __init__(self, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self._dikey = QVBoxLayout(self)
        self._dikey.setContentsMargins(0, 0, 0, 0)
        self._dikey.setSpacing(0)
        self._cumleler: list[str] = []
        self.hide()

    def doldur(self, satirlar: list[tuple[int, str]]) -> None:
        while self._dikey.count():
            oge = self._dikey.takeAt(0)
            if oge.widget() is not None:
                oge.widget().deleteLater()
        self._cumleler = [cumle for _, cumle in satirlar]
        for no, cumle in satirlar:
            satir = QFrame()
            satir.setObjectName("kusurSatiri")
            h = QHBoxLayout(satir)
            h.setContentsMargins(12, 7, 12, 7)
            h.setSpacing(10)
            rozet = QLabel(str(no))
            rozet.setObjectName("noRozet")
            rozet.setProperty("mono", True)
            rozet.setAlignment(Qt.AlignCenter)
            rozet.setFixedSize(22, 22)
            metin = QLabel(cumle)
            metin.setWordWrap(True)
            h.addWidget(rozet, 0, Qt.AlignTop)
            h.addWidget(metin, 1)
            self._dikey.addWidget(satir)
        self.setVisible(bool(satirlar))

    def count(self) -> int:
        return len(self._cumleler)

    def metin(self, sira: int) -> str:
        return self._cumleler[sira]



class DenetimPenceresi(QWidget):
    def __init__(
        self,
        robot_cfg: Mapping[str, Any],
        hucre_cfg: Mapping[str, Any],
        vision_cfg: Mapping[str, Any],
        isci: Optional[DenetimIscisi] = None,
        parent: Optional[QWidget] = None,
        isci_yapici: Optional[Callable[[Optional[str]], Any]] = None,
    ) -> None:
        super().__init__(parent)
        denetim_cfg = ayarlar.al(hucre_cfg, "operator.denetim")
        qt_cfg = ayarlar.al(hucre_cfg, "operator.qt")
        hmi_cfg = ayarlar.al(hucre_cfg, "operator.hmi")
        # Yazılar yüklenemezse BURADA düşer (YaziYuklenemedi): pencere hiç
        # açılmaz, yanlış yazıyla açılmaz.
        yazi.yukle(hmi_cfg)

        self._hmi_cfg = hmi_cfg
        self.setWindowTitle(str(ayarlar.al(denetim_cfg, "pencere_adi")))
        genislik, yukseklik = (int(x) for x in ayarlar.al(denetim_cfg, "acilis_boyutu_px"))
        self.resize(genislik, yukseklik)
        self.setObjectName("hmi")
        self.setAttribute(Qt.WA_StyledBackground, True)

        self._sayac = denetim_gorunumu.Sayac()
        self._hazir = False
        self._mesgul = False

        tema = bicim.tema_sec(str(ayarlar.al(qt_cfg, "tema")), _sistem_koyu_mu())
        self._r = bicim.hmi_palet(hmi_cfg, tema)
        self.setStyleSheet(bicim.hmi_qss(hmi_cfg, tema))

        olcu = lambda ad: int(ayarlar.al(hmi_cfg, f"olcu.{ad}"))  # noqa: E731
        self._aralik = olcu("aralik_px")
        self._satir_px = olcu("tablo_satir_px")
        self._mono_font = yazi.font(hmi_cfg, "teknik", "baslik", 500)
        self._dokunma_px = int(ayarlar.al(qt_cfg, "dokunma_hedefi_px"))

        # --- üst bant ---------------------------------------------------
        self._bant = UstBant(
            hmi_cfg,
            str(ayarlar.al(denetim_cfg, "hucre_adi")),
            str(ayarlar.al(denetim_cfg, "mod_adi")),
        )
        self._durum_alani = self._bant.durum_alani
        self._makine_kelime = self._bant.makine_kelime
        self._makine_alt = self._bant.makine_alt
        self._mesaj_kutusu = self._bant.mesaj_kutusu
        self._durum = self._bant.mesaj_metin  # mesaj alanının metni
        self._kamera_lambasi = self._bant.kamera_lambasi
        self._saat = self._bant.saat
        self._tarih = self._bant.tarih

        # --- parçalar ---------------------------------------------------
        self._kare = KareGorunumu(ayarlar.al(hucre_cfg, "operator.ogretme.renkler"))
        self._kare.setAccessibleName("Kameranın gördüğü kare, delikler hükmüne göre işaretli")
        self._kare.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

        self._hukum = QLabel("—")
        self._hukum.setObjectName("hukumRozet")
        self._hukum.setAccessibleName("Parçanın hükmü")
        self._hukum.setAlignment(Qt.AlignCenter)
        self._hukum.setMinimumWidth(108)
        self._hukum.setProperty("ton", "bosta")
        self._aciklama = QLabel()
        self._aciklama.setObjectName("aciklama")
        self._aciklama.setWordWrap(True)
        self._aciklama.setAccessibleName("Hükmün açıklaması")

        self._tablo = self._tablo_kur()
        self._kusurlar = KusurListesi()
        self._kusurlar.setAccessibleName("Kusurlu delikler")
        self._olcu_degerleri: list[QLabel] = []
        self._olcu_etiketleri: list[QLabel] = []

        self._senaryo = QComboBox()
        self._senaryo.setObjectName("simSecici")
        self._senaryo.setAccessibleName("Simülasyon parçası")
        self._senaryo.setToolTip("Yalnız simülasyonda: kameranın önüne hangi parçanın geleceği")
        self._senaryo.setFixedHeight(self._dokunma_px)
        self._senaryo_etiketi = QLabel("Simülasyondaki parça")
        self._senaryo_etiketi.setObjectName("simEtiket")
        self._senaryo.hide()
        self._senaryo_etiketi.hide()

        # Denetlenecek parça tarifi (config/parts). Simülasyonda masadaki plaka
        # bundan BAĞIMSIZDIR (`hucre.parca`): tarif "neye bakıyoruz", plaka
        # "önümüzde ne var".
        self._tarif_etiketi = QLabel("Parça tarifi")
        self._tarif_etiketi.setObjectName("simEtiket")
        self._tarif_secici = QComboBox()
        self._tarif_secici.setObjectName("simSecici")
        self._tarif_secici.setAccessibleName("Denetlenecek parça tarifi")
        self._tarif_secici.setToolTip("Denetimde kullanılacak parça tarifi (config/parts)")
        self._tarif_secici.setFixedHeight(self._dokunma_px)
        self._tarif_secici.setMinimumWidth(190)
        self._tarif_yolu = str(ayarlar.al(hucre_cfg, "hucre.parca.tanim_dosyasi"))
        self._etkin_tarif = self._tarif_yolu
        self._istenen_tarif = self._tarif_yolu
        self._tarif_bekliyor = False
        self._tarif_doldur()
        self._tarif_secici.activated.connect(self._tarif_secildi)

        self._mod_denetim = str(ayarlar.al(denetim_cfg, "mod_adi"))
        self._mod_ogretme = str(ayarlar.al(denetim_cfg, "ogretme_mod_adi"))
        self._sahip = "denetim"  # kol ve kamerayı şu an hangi sayfa tutuyor
        self._ogretme: Optional[OgretmeSayfasi] = None

        self._denetle = QPushButton("Denetle")
        self._denetle.setObjectName("tusBirincil")
        self._denetle.setAccessibleName("Parçayı denetle")
        self._denetle.setToolTip("Parçaya bak ve hükmü göster (Enter)")
        self._denetle.setEnabled(False)
        self._denetle.setFixedHeight(olcu("dugme_px"))
        self._denetle.setMinimumWidth(180)
        self._denetle.clicked.connect(self._denetle_istendi)

        self._sifirla = QPushButton("Sayaçları sıfırla")
        self._sifirla.setObjectName("tus")
        self._sifirla.setAccessibleName("Oturum sayaçlarını sıfırla")
        self._sifirla.setFixedHeight(olcu("dugme_px"))
        self._sifirla.clicked.connect(self._sayaclari_sifirla)

        self._sayac_degerleri: list[tuple[QLabel, QLabel]] = []
        self._sayac_etiketi = QLabel()  # erişilebilirlik ve test için düz metin özeti
        self._sayac_etiketi.hide()
        self._sayac_etiketi.setAccessibleName("Oturum sayaçları")

        # --- sayfalar ve gezinti ---------------------------------------
        sayfa_adlari = [str(a) for a in ayarlar.al(hmi_cfg, "sayfalar")]
        if "denetim" not in sayfa_adlari:
            raise ValueError("operator.hmi.sayfalar 'denetim' icermiyor: bu pencerenin asil sayfasi")
        yapicilar = {
            "denetim": lambda: self._denetim_sayfasi_kur(denetim_cfg),
            "ogretme": lambda: self._ogretme_yap(robot_cfg, hucre_cfg, vision_cfg),
            "olaylar": lambda: OlaySayfasi(
                hmi_cfg, self._r, int(ayarlar.al(denetim_cfg, "olay_azami_adet"))
            ),
        }
        bilinmeyen = [a for a in sayfa_adlari if a not in yapicilar]
        if bilinmeyen:
            raise ValueError(f"tanimsiz sayfa(lar): {bilinmeyen}; bilinenler: {sorted(yapicilar)}")

        self._yigin = SayfaYigini()
        self._gezinti = AltGezinti(hmi_cfg)
        for ad in sayfa_adlari:
            sayfa = yapicilar[ad]()
            self._yigin.ekle(sayfa)
            self._gezinti.sayfa_ekle(sayfa, self._r["yazi_ikincil"], self._r["secili_yazi"], 24)
        self._olaylar: Optional[OlaySayfasi] = (
            self._yigin.sayfa("olaylar") if "olaylar" in sayfa_adlari else None  # type: ignore[assignment]
        )
        self._gezinti.secildi.connect(self._sayfa_istendi)
        if self._olaylar is not None:
            self._bant.alarm_istendi.connect(lambda: self._sayfa_ac("olaylar"))
        for sayac, renk in (
            (self._bant.alarm_kotu, self._r["kotu_metin"]),
            (self._bant.alarm_dikkat, self._r["dikkat_metin"]),
            (self._bant.alarm_bilgi, self._r["vurgu_metin"]),
        ):
            sayac.ikon_boya(renk, 18)

        # --- yerleşim ---------------------------------------------------
        kok = QVBoxLayout(self)
        kok.setContentsMargins(0, 0, 0, 0)
        kok.setSpacing(0)
        kok.addWidget(self._bant)
        kok.addWidget(self._yigin, 1)
        kok.addWidget(self._gezinti)

        # Sıra: Sıfırla → Denetle (Tab); kusur listesi ve tablo odak almaz.
        self.setTabOrder(self._senaryo, self._sifirla)
        self.setTabOrder(self._sifirla, self._denetle)
        for tus in ("Return", "Enter"):
            QShortcut(QKeySequence(tus), self, activated=self._denetle_istendi)

        self._saat_timer = QTimer(self)
        self._saat_timer.timeout.connect(self._saati_yenile)
        self._saat_timer.start(1000)
        self._saati_yenile()

        self._sayfa_ac("denetim")
        self._baglaniyor()

        self._isci_yapici = isci_yapici or (
            lambda yol: DenetimIscisi(robot_cfg, hucre_cfg, vision_cfg, self, tarif_yolu=yol)
        )
        self._isci: Optional[Any] = None
        self._isci_kur(self._tarif_yolu, isci)
        self._kilit_guncelle()

    # --- kurulum ----------------------------------------------------------

    def _ogretme_yap(self, robot_cfg, hucre_cfg, vision_cfg) -> OgretmeSayfasi:
        sayfa = OgretmeSayfasi(robot_cfg, hucre_cfg, vision_cfg)
        sayfa.mesgul_degisti.connect(self._ogretme_mesgul)
        sayfa.kaydedildi.connect(self._ogretme_kaydetti)
        self._ogretme = sayfa
        return sayfa

    def _isci_kur(self, tarif_yolu: str, hazir_isci: Optional[Any] = None) -> None:
        """Denetim işçisini (kol + kamera bağlantısı) kurar ve başlatır."""
        isci = hazir_isci or self._isci_yapici(tarif_yolu)
        isci.hazir.connect(self._hazir_oldu)
        isci.sonuc.connect(self._sonuc_geldi)
        isci.basarisiz.connect(self._hata_geldi)
        isci.tarif_degisti.connect(self._tarif_degisti_geldi)
        self._isci = isci
        self._etkin_tarif = tarif_yolu
        isci.start()

    def _denetimi_birak(self) -> None:
        """Kol ve kamera bağlantısını bırakır (işçi düzgün kapanır)."""
        isci = self._isci
        if isci is None:
            return
        self._isci = None
        for sinyal, yuva in (
            (isci.hazir, self._hazir_oldu),
            (isci.sonuc, self._sonuc_geldi),
            (isci.basarisiz, self._hata_geldi),
            (isci.tarif_degisti, self._tarif_degisti_geldi),
        ):
            try:
                sinyal.disconnect(yuva)
            except (RuntimeError, TypeError):
                pass
        isci.kapat()
        self._hazir = False
        self._mesgul = False
        self._tarif_bekliyor = False

    def _etiket(self, metin: str = "", nesne: str = "", mono: bool = False) -> QLabel:
        e = QLabel(metin)
        if nesne:
            e.setObjectName(nesne)
        if mono:
            e.setProperty("mono", True)
        return e

    def _sayfa_ac(self, anahtar: str) -> None:
        self._yigin.sec(anahtar)
        self._gezinti.sec(anahtar)

    # --- sekmeler ve bağlantı sahipliği ------------------------------------
    #
    # Kol ve kamera TEK sayfanındır: Denetim ya da Parça tanıt. Sahip
    # değişince eskisi bağlantıyı bırakır (gerçek hücrede tek kamera, tek kol
    # var), yenisi kurar. Olaylar sekmesi bağlantı kullanmaz, hep açılabilir.
    # Sahip iş yaparken (denetim ya da ölçüm sürerken) öteki sekme kilitli.

    def _sayfa_istendi(self, anahtar: str) -> None:
        if anahtar in ("denetim", "ogretme") and anahtar != self._sahip:
            if self._mesgul_mu() or (anahtar == "ogretme" and self._ogretme is None):
                return
            self._sahip_degistir(anahtar)
        self._sayfa_ac(anahtar)

    def _mesgul_mu(self) -> bool:
        return self._mesgul or (self._ogretme is not None and self._ogretme.mesgul_mu())

    def _kilit_guncelle(self) -> None:
        mesgul = self._mesgul_mu()
        anahtarlar = self._gezinti.anahtarlar()
        for anahtar in ("denetim", "ogretme"):
            if anahtar in anahtarlar:
                self._gezinti.tus(anahtar).setEnabled(not (mesgul and anahtar != self._sahip))

    def _sahip_degistir(self, hedef: str) -> None:
        if hedef == "ogretme":
            self._denetimi_birak()
            self._sahip = "ogretme"
            self._ogretme.ac()
            self._bant.mod_etiketi.setText(self._mod_ogretme)
            self._makine_goster(denetim_gorunumu.makine_durumu("ogretme"))
            self._mesaj_goster(
                "Parça tanıtma: kol ve kamera bu sekmede kullanılıyor. "
                "Denetime dönünce bağlantı yeniden kurulur."
            )
            self._kamera_lambasi.renk_ver(self._r["lamba_kapali"])
            self._guncelle_dugme()
        else:
            self._ogretme.kapat()
            self._sahip = "denetim"
            self._bant.mod_etiketi.setText(self._mod_denetim)
            self._baglaniyor()
            # Önceki parçanın sonucu yeni bağlantıda yanlış okunmasın.
            self._tabloyu_doldur([])
            self._kusurlar.doldur([])
            self._kalite_meta.setText("")
            self._yerlesimi_yenile()
            self._isci_kur(self._tarif_yolu)
        self._kilit_guncelle()

    def _ogretme_mesgul(self, mesgul: bool) -> None:
        self._makine_goster(
            denetim_gorunumu.makine_durumu("ogretme_olcuyor" if mesgul else "ogretme")
        )
        self._kilit_guncelle()

    def _ogretme_kaydetti(self, yol) -> None:
        """Yeni tarif yazıldı: listeye gir ve denetimde seçili gelsin."""
        yol = Path(yol)
        self._tarif_yolu = f"{yol.parent.name}/{yol.name}"
        self._tarif_doldur()
        self._olay_yaz(denetim_gorunumu.kaydedildi_olayi(yol.stem))

    # --- tarif seçimi -------------------------------------------------------

    def _tarif_doldur(self) -> None:
        secenekler = denetim_gorunumu.tarif_listesi(ayarlar.CONFIG_KOKU / "parts")
        if self._tarif_yolu not in [y for _, y in secenekler]:
            secenekler.append((Path(self._tarif_yolu).stem, self._tarif_yolu))
        self._tarif_secici.blockSignals(True)
        self._tarif_secici.clear()
        for ad, yol in secenekler:
            self._tarif_secici.addItem(ad, yol)
        self._tarif_secici.setCurrentIndex(self._tarif_secici.findData(self._tarif_yolu))
        self._tarif_secici.blockSignals(False)

    def _tarif_secildi(self, sira: int) -> None:
        yol = self._tarif_secici.itemData(sira)
        if self._isci is None or not self._hazir or self._mesgul or yol == self._etkin_tarif:
            self._tarif_secici.setCurrentIndex(self._tarif_secici.findData(self._etkin_tarif))
            return
        self._istenen_tarif = yol
        self._tarif_bekliyor = True
        self._mesgul = True
        self._mesaj_goster("Parça tarifi değiştiriliyor…")
        self._guncelle_dugme()
        self._isci.tarif_degistir(yol)

    def _tarif_degisti_geldi(self, ad: str, delik_adedi: int) -> None:
        self._mesgul = False
        self._tarif_bekliyor = False
        self._etkin_tarif = self._tarif_yolu = self._istenen_tarif
        self._mesaj_goster(
            f"Denetim tarifi: {ad} ({delik_adedi} delik). Parçayı koyup Denetle'ye basın."
        )
        self._olay_yaz(denetim_gorunumu.tarif_olayi(ad, delik_adedi))
        self._guncelle_dugme()

    def _denetim_sayfasi_kur(self, denetim_cfg) -> Sayfa:
        sayfa = Sayfa("denetim", "Denetim", "denetim", (self._sifirla, self._denetle))
        dikey = QVBoxLayout(sayfa)
        dikey.setContentsMargins(0, 0, 0, 0)
        dikey.setSpacing(0)
        dikey.addWidget(self._icerik_kur(denetim_cfg), 1)
        dikey.addWidget(self._serit_kur())
        return sayfa

    def _panel(self, baslik: str, kamera: bool = False):
        """(çerçeve, gövde yerleşimi, meta etiketi): başlık çubuklu bir bölme."""
        return panel_yap(self._hmi_cfg, baslik, kamera)

    def _olcu_blogu(self, etiket: str, birim: str) -> QVBoxLayout:
        """Etiket üstte, altında büyük mavi mono değer ve küçük birim."""
        e = self._etiket(etiket, "olcuEtiket")
        d = self._etiket("—", "buyukDeger", mono=True)
        b = self._etiket(birim, "birim")
        satir = QHBoxLayout()
        satir.setSpacing(6)
        satir.addWidget(d, 0, Qt.AlignBottom)
        satir.addWidget(b, 0, Qt.AlignBottom)
        satir.addStretch(1)
        kutu = QVBoxLayout()
        kutu.setSpacing(0)
        kutu.addWidget(e)
        kutu.addLayout(satir)
        self._olcu_etiketleri.append(e)
        self._olcu_degerleri.append(d)
        return kutu

    def _icerik_kur(self, denetim_cfg) -> QWidget:
        kutu = QWidget()
        h = QHBoxLayout(kutu)
        h.setContentsMargins(self._aralik, self._aralik, self._aralik, self._aralik)
        h.setSpacing(self._aralik)

        kamera, kv, self._kamera_meta = self._panel("Kamera 1", kamera=True)
        self._kamera_meta.setText("kol sabit")
        kv.addWidget(self._kare, 1)
        h.addWidget(kamera, 1)

        sag = QVBoxLayout()
        sag.setSpacing(self._aralik)

        # KALİTE SONUCU: küçük rozet + tek cümle, altında iki büyük ölçü değeri;
        # kusur varsa en altta numaralı satırlar. Büyük durum kelimesi bantta
        # zaten var, burada tekrarlanmaz.
        kalite, kalite_v, self._kalite_meta = self._panel("Kalite sonucu")
        ust = QHBoxLayout()
        ust.setContentsMargins(12, 10, 12, 6)
        ust.setSpacing(12)
        ust.addWidget(self._hukum, 0, Qt.AlignTop)
        ust.addWidget(self._aciklama, 1, Qt.AlignTop)
        kalite_v.addLayout(ust)
        olculer = QHBoxLayout()
        olculer.setContentsMargins(12, 2, 12, 10)
        olculer.setSpacing(28)
        olculer.addLayout(self._olcu_blogu("En büyük sapma", "mm"))
        olculer.addLayout(self._olcu_blogu("Kusurlu delik", "adet"))
        olculer.addStretch(1)
        kalite_v.addLayout(olculer)
        kalite_v.addWidget(self._kusurlar)
        # İÇERİĞİNDEN BÜYÜMEZ: kusur listesi gizlenince boşalan yükseklik
        # tablo paneline gitmeli. Bu satır olmadan panel kusurlu parçadaki
        # boyunda kalıyordu (ölçüldü: 92 px olacakken 121 px) ve açıklama
        # etiketi şişiyordu.
        kalite.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Maximum)
        sag.addWidget(kalite)

        # DELİKLER: kalan bütün yükseklik. Kusur paneli ayrı durmuyor, boş
        # kalıp yer yemesin diye kalite panelinin içine alındı.
        delik, delik_v, self._delik_meta = self._panel("Delikler")
        self._tablo_bos = QLabel(
            "Henüz denetim yok.\nParçayı kameranın önüne koyup Denetle'ye basın; "
            "delikler burada listelenir."
        )
        self._tablo_bos.setObjectName("aciklama")
        self._tablo_bos.setAlignment(Qt.AlignCenter)
        self._tablo_bos.setWordWrap(True)
        delik_v.addWidget(self._tablo_bos, 1)
        delik_v.addWidget(self._tablo, 1)
        self._tablo.hide()
        sag.addWidget(delik, 1)

        sag_kutu = QWidget()
        sag_kutu.setLayout(sag)
        sag_kutu.setFixedWidth(int(ayarlar.al(denetim_cfg, "sag_sutun_px")))
        h.addWidget(sag_kutu)
        return kutu


    def _serit_kur(self) -> QFrame:
        """Sayfanın altındaki şerit: üretim sayaçları (ince çizgiyle ayrılmış
        hücreler) ve, yalnız simülasyonda, parça seçici. Tuşlar burada DEĞİL,
        alt gezintinin eylem bölgesinde."""
        serit = QFrame()
        serit.setObjectName("sayacSeridi")
        self._serit = serit
        self._serit_dar_px = 40
        self._serit_genis_px = self._dokunma_px + 10
        # Tarif seçici her zaman görünür: şerit hep seçici yüksekliğinde.
        serit.setFixedHeight(self._serit_genis_px)
        sh = QHBoxLayout(serit)
        sh.setContentsMargins(16, 0, 12, 0)
        sh.setSpacing(0)
        alanlar = self._sayac.alanlar()
        for sira, (etiket, _, _) in enumerate(alanlar):
            hucre = QHBoxLayout()
            hucre.setSpacing(8)
            e = self._etiket(etiket, "sayacEtiket")
            # Yalnız SAYILAR mono (rakamlar alt alta hizalı kalsın); "en sık
            # kusur" bir sözcük, mono yazılırsa aralıklı ve teknik görünür.
            d = self._etiket("", "sayacDeger", mono=sira < 4)
            hucre.addWidget(e)
            hucre.addWidget(d)
            sh.addLayout(hucre)
            if sira < len(alanlar) - 1:
                sh.addSpacing(18)
                ayirici = QFrame()
                ayirici.setObjectName("ayirici")
                ayirici.setFixedSize(1, 16)
                sh.addWidget(ayirici)
                sh.addSpacing(18)
            self._sayac_degerleri.append((e, d))
        sh.addStretch(1)
        sh.addWidget(self._tarif_etiketi)
        sh.addSpacing(10)
        sh.addWidget(self._tarif_secici)
        sh.addSpacing(18)

        self._sim_rayi = QWidget()
        sr = QHBoxLayout(self._sim_rayi)
        sr.setContentsMargins(0, 0, 0, 0)
        sr.setSpacing(10)
        sr.addWidget(self._senaryo_etiketi)
        sr.addWidget(self._senaryo)
        self._sim_rayi.hide()
        sh.addWidget(self._sim_rayi)
        return serit

    def _tablo_kur(self) -> QTableWidget:
        t = QTableWidget(0, len(_SUTUNLAR))
        t.setObjectName("delikTablosu")
        t.setItemDelegate(_ZeminliCizici(t))
        t.setAccessibleName("Delik tablosu")
        # Başlık hizası hücrelerle aynı: sayı sütunları sağa dayalı.
        for j, ad in enumerate(_SUTUNLAR):
            oge = QTableWidgetItem(ad)
            sag = j in _SAYI_SUTUNLARI
            oge.setTextAlignment((Qt.AlignRight if sag else Qt.AlignLeft) | Qt.AlignVCenter)
            t.setHorizontalHeaderItem(j, oge)
        t.verticalHeader().setVisible(False)
        t.verticalHeader().setDefaultSectionSize(self._satir_px)
        t.setShowGrid(False)
        t.setEditTriggers(QAbstractItemView.NoEditTriggers)
        t.setSelectionMode(QAbstractItemView.NoSelection)
        t.setFocusPolicy(Qt.NoFocus)
        baslik = t.horizontalHeader()
        baslik.setHighlightSections(False)
        baslik.setSectionsClickable(False)
        baslik.setSectionResizeMode(QHeaderView.Fixed)
        for i, g in enumerate((38, 92, 50, 86, 72)):
            t.setColumnWidth(i, g)
        baslik.setSectionResizeMode(len(_SUTUNLAR) - 1, QHeaderView.Stretch)
        t.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        return t

    # --- aşamalar ---------------------------------------------------------

    def _makine_goster(self, durum: denetim_gorunumu.MakineDurumu) -> None:
        self._makine_kelime.setText(durum.kelime)
        self._makine_alt.setText(durum.alt)
        _ton_ver(self._durum_alani, durum.ton)

    def _mesaj_goster(self, metin: str, ton: str = "") -> None:
        self._durum.setText(metin)
        _ton_ver(self._mesaj_kutusu, ton)

    def _olay_yaz(self, satir: denetim_gorunumu.OlaySatiri) -> None:
        if self._olaylar is None:
            return
        self._olaylar.ekle(satir)
        self._bant.alarm_goster(*self._olaylar.sayilar())

    def _baglaniyor(self) -> None:
        self._makine_goster(denetim_gorunumu.makine_durumu("baglaniyor"))
        self._mesaj_goster("Kamera ve kol bağlanıyor…")
        self._kamera_lambasi.renk_ver(self._r["lamba_kapali"])
        self._hukumu_goster(denetim_gorunumu.bekleyen())
        self._olculeri_goster(None)
        self._sayaclari_goster()
        self._bant.alarm_goster(0, 0, 0)

    # --- işçiden gelenler -------------------------------------------------

    def _hazir_oldu(self, kurulus_s: float, senaryolar) -> None:
        self._hazir = True
        self._makine_goster(denetim_gorunumu.makine_durumu("hazir"))
        self._mesaj_goster(
            f"Hazır, bağlantı {denetim_gorunumu.sayi(kurulus_s, 1)} s sürdü. "
            "Parçayı kameranın önüne koyup Denetle'ye basın."
        )
        self._kamera_lambasi.renk_ver(self._r["iyi"])
        self._olay_yaz(denetim_gorunumu.baglanti_olayi(kurulus_s))
        if senaryolar:
            for ad in senaryolar:
                self._senaryo.addItem(_SENARYO_ETIKETLERI.get(ad, ad), ad)
            self._sim_rayi.show()
            self._senaryo.show()
            self._senaryo_etiketi.show()
            self._serit.setFixedHeight(self._serit_genis_px)
        self._guncelle_dugme()

    def _sonuc_geldi(self, paket) -> None:
        self._mesgul = False
        self._sayac.ekle(paket)
        self._kare.goster(paket.kare_cizilmis_bgr)
        self._makine_goster(denetim_gorunumu.makine_durumu("sonuc", paket))
        self._hukumu_goster(denetim_gorunumu.hukum_gorunumu(paket))
        self._olculeri_goster(paket)
        self._tabloyu_doldur(denetim_gorunumu.delik_satirlari(paket))
        self._kusurlar.doldur(denetim_gorunumu.kusur_satirlari(paket))
        self._kalite_meta.setText(f"denetim {denetim_gorunumu.sayi(paket.sure_s, 1)} s")
        self._sayaclari_goster()
        self._mesaj_goster("Sonuç hazır. Sıradaki parçayı koyup Denetle'ye basın.")
        self._olay_yaz(denetim_gorunumu.olay_satiri(paket))
        # Kusur listesi göründü/gizlendi ve tablo doldu: yerleşimi ŞİMDİ
        # yeniden hesapla, sonra satırları yeni yüksekliğe göre ayarla.
        # Bunsuz kalite paneli kusurlu parçadaki boyunda donuyordu (ölçüldü:
        # ipucu 92 px, gerçek boy 129 px) ve satırlar eski alana göre
        # hesaplanıyordu.
        self._yerlesimi_yenile()
        self._satir_yuksekligini_ayarla()
        self._guncelle_dugme()

    def _hata_geldi(self, mesaj: str) -> None:
        self._mesgul = False
        if self._tarif_bekliyor:  # bozuk tarif: eskisi yerinde, seçici geri döner
            self._tarif_bekliyor = False
            self._tarif_secici.setCurrentIndex(self._tarif_secici.findData(self._etkin_tarif))
        self._makine_goster(denetim_gorunumu.makine_durumu("hata"))
        self._mesaj_goster(f"Hata: {mesaj}", "kotu")
        self._kamera_lambasi.renk_ver(self._r["kotu"])
        self._olay_yaz(denetim_gorunumu.hata_olayi(mesaj))
        self._guncelle_dugme()

    # --- operatörden gelenler ---------------------------------------------

    def _denetle_istendi(self) -> None:
        # Enter kısayolu pencere geneli: başka sayfa açıkken denetim BAŞLAMAZ.
        if self._yigin.acik() != "denetim":
            return
        if not self._hazir or self._mesgul:
            return
        self._mesgul = True
        self._makine_goster(denetim_gorunumu.makine_durumu("denetleniyor"))
        self._mesaj_goster("Denetleniyor…")
        self._guncelle_dugme()
        self._isci.denetle(self._senaryo.currentData() if self._senaryo.count() else None)

    def _sayaclari_sifirla(self) -> None:
        self._sayac.sifirla()
        self._sayaclari_goster()

    # --- gösterim ---------------------------------------------------------

    def _hukumu_goster(self, gorunum) -> None:
        self._hukum.setText(gorunum.baslik)
        self._aciklama.setText(gorunum.aciklama)
        _ton_ver(self._hukum, denetim_gorunumu.TON[gorunum.renk])

    def _olculeri_goster(self, paket) -> None:
        for (etiket, deger, _), e, d in zip(
            denetim_gorunumu.olculer(paket), self._olcu_etiketleri, self._olcu_degerleri
        ):
            e.setText(etiket)
            d.setText(deger)

    def _sayaclari_goster(self) -> None:
        for (_, deger), (_, metin, ton) in zip(self._sayac_degerleri, self._sayac.alanlar()):
            deger.setText(metin)
            _ton_ver(deger, ton)
        self._sayac_etiketi.setText("\n".join(self._sayac.satirlar()))

    def _yerlesimi_yenile(self) -> None:
        """Kusur listesinden pencereye kadar her katmanın yerleşimini yeniler.

        Yalnız kök yerleşimi `activate()` etmek YETMİYOR: iç içe widget'ların
        yerleşimi ayrı çalışır ve gizlenen kusur listesinin boşalttığı
        yükseklik kalite paneli bunu görene kadar paneli şişik bırakıyordu
        (ölçüldü: kök `activate()` 129 px, panelin kendi `activate()`i 84 px).
        """
        w = self._kusurlar.parentWidget()
        while w is not None:
            if w.layout() is not None:
                w.layout().invalidate()
                w.layout().activate()
            w = w.parentWidget()

    def _satir_yuksekligini_ayarla(self) -> None:
        """Satırlar kalan yüksekliği doldurur: taban `tablo_satir_px`, tavan
        `tablo_satir_azami_px`. Sabit 32 px'te altı delikli parçanın tablosu
        panelin yarısını boş bırakıyordu; çok delikli parçada ise taban
        yükseklikte kalır ve tablo kayar."""
        n = self._tablo.rowCount()
        if n == 0:
            return
        azami = int(ayarlar.al(self._hmi_cfg, "olcu.tablo_satir_azami_px"))
        yukseklik = self._tablo.viewport().height()
        h = max(self._satir_px, min(yukseklik // n, azami))
        self._tablo.verticalHeader().setDefaultSectionSize(h)
        for i in range(n):
            self._tablo.setRowHeight(i, h)

    def resizeEvent(self, olay) -> None:  # noqa: N802 — Qt adı
        super().resizeEvent(olay)
        self._satir_yuksekligini_ayarla()

    def _tabloyu_doldur(self, satirlar) -> None:
        r = self._r
        self._tablo_bos.setVisible(not satirlar)
        self._tablo.setVisible(bool(satirlar))
        self._tablo.setRowCount(len(satirlar))
        self._delik_meta.setText(f"{len(satirlar)} delik")
        for i, s in enumerate(satirlar):
            hucreler = (
                (str(s.no), Qt.AlignLeft, True, "no"),
                (s.ad, Qt.AlignLeft, True, None),
                (s.tip, Qt.AlignLeft, False, None),
                (s.sapma, Qt.AlignRight, True, "sapma"),
                (s.cap, Qt.AlignRight, True, "cap"),
                (s.sonuc, Qt.AlignLeft, False, "sonuc"),
            )
            for j, (metin, hiza, mono, rol) in enumerate(hucreler):
                oge = QTableWidgetItem(metin)
                oge.setTextAlignment(hiza | Qt.AlignVCenter)
                if mono:
                    oge.setFont(self._mono_font)
                renk = r["yazi"] if rol is None else r["yazi_ikincil"]
                if rol == "sonuc" and s.ton != "iyi":
                    renk = r[f"{s.ton}_metin"]
                    oge.setBackground(QBrush(QColor(r[f"{s.ton}_zemin"])))
                    oge.setFont(yazi.font(self._hmi_cfg, "ana", "baslik", 600))
                elif rol == s.vurgu and rol is not None:
                    renk = r["kotu_metin"]
                    oge.setBackground(QBrush(QColor(r["kotu_zemin"])))
                oge.setForeground(QBrush(QColor(renk)))
                self._tablo.setItem(i, j, oge)
        self._satir_yuksekligini_ayarla()

    def _guncelle_dugme(self) -> None:
        self._denetle.setEnabled(self._hazir and not self._mesgul)
        self._tarif_secici.setEnabled(self._hazir and not self._mesgul)
        self._kilit_guncelle()

    def _saati_yenile(self) -> None:
        self._saat.setText(time.strftime("%H:%M:%S"))
        self._tarih.setText(time.strftime("%d.%m.%Y"))

    def closeEvent(self, olay) -> None:  # noqa: N802 — Qt adı
        """Kapanışta çocuk süreç düzgün kapatılır (kol/kamera bağlantısı açık kalmaz)."""
        self._saat_timer.stop()
        if self._ogretme is not None:
            self._ogretme.kapat()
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
