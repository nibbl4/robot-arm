"""Kalite denetimi penceresi — operatörün parçaya bakıp hüküm gördüğü ekran.

Görsel dil: endüstriyel makine paneli (`operator.hmi`, `arayuz/bicim.py:
hmi_qss`). Üstte koyu bir bant: hücre adı, makine DURUMU (büyük kelime, renkli
alan), çalışma modu, kamera göstergesi, saat. Altında tek satırlık mesaj
şeridi. Ortada solda kamera (koyu görüntüleme alanı), sağda kalite sonucu,
delik tablosu ve kusur cümleleri. En altta üretim sayaçları ve kontrol
tuşları. Renk YALNIZ durum anlatır; panel ayrımı yüzey tonu ve ince çizgiyle.

Pencere KARAR VERMEZ: cümleler, tablo satırları, makine durumu ve sayaçlar
`arayuz/denetim_gorunumu.py`'de, hüküm `yetenek/kalite.py`'de. Burada yalnız
gösterilir. cv2 görmez; kare çocuk süreçte çizilmiş gelir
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
from typing import Any, Mapping, Optional

from PySide6.QtCore import QSize, Qt, QTimer
from PySide6.QtGui import QBrush, QColor, QGuiApplication, QKeySequence, QPainter, QShortcut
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


def _ton_ver(parca: QWidget, ton: str) -> None:
    """`ton` özelliğini değiştirir ve stil dosyasının yeniden uygulanmasını ister.

    ÇOCUKLAR DA YENİLENİR: `QFrame#durumAlani[ton="dikkat"] QLabel` gibi
    kurallar çocuk etiketin yazı rengini belirler, ama Qt yalnız özelliği
    değişen parçayı yeniden boyar. Yalnız çerçeve yenilenince kırmızı kutuda
    yazı eski (gri) renkte kalıyordu — gerçek ekran görüntüsünden görüldü.
    """
    parca.setProperty("ton", ton)
    for w in (parca, *parca.findChildren(QWidget)):
        w.style().unpolish(w)
        w.style().polish(w)


class Gosterge(QWidget):
    """Kenarı sabit kare durum lambası: yanık (renkli) ya da sönük."""

    def __init__(self, kenar_px: int, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self._kenar = int(kenar_px)
        self._renk = QColor("#000000")
        self.setFixedSize(QSize(self._kenar, self._kenar))

    def renk_ver(self, renk: str) -> None:
        self._renk = QColor(renk)
        self.update()

    def paintEvent(self, olay) -> None:  # noqa: N802 — Qt adı
        boya = QPainter(self)
        boya.fillRect(self.rect(), self._renk)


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

        self._durum = QLabel()  # mesaj şeridinin metni
        self._durum.setObjectName("mesajMetin")
        self._durum.setAccessibleName("Durum mesajı")

        self._senaryo = QComboBox()
        self._senaryo.setObjectName("simSecici")
        self._senaryo.setAccessibleName("Simülasyon parçası")
        self._senaryo.setToolTip("Yalnız simülasyonda: kameranın önüne hangi parçanın geleceği")
        self._senaryo.setFixedHeight(olcu("dugme_px"))
        self._senaryo_etiketi = QLabel("Simülasyondaki parça")
        self._senaryo_etiketi.setObjectName("simEtiket")
        self._senaryo.hide()
        self._senaryo_etiketi.hide()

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

        # --- yerleşim ---------------------------------------------------
        kok = QVBoxLayout(self)
        kok.setContentsMargins(0, 0, 0, 0)
        kok.setSpacing(0)
        kok.addWidget(self._bant_kur(denetim_cfg, olcu))
        kok.addWidget(self._mesaj_kur(olcu))
        kok.addWidget(self._icerik_kur(denetim_cfg, olcu), 1)
        kok.addWidget(self._deste_kur(olcu))

        # Sıra: Denetle → Sıfırla (Tab); kusur listesi ve tablo odak almaz.
        self.setTabOrder(self._senaryo, self._denetle)
        self.setTabOrder(self._denetle, self._sifirla)
        for tus in ("Return", "Enter"):
            QShortcut(QKeySequence(tus), self, activated=self._denetle_istendi)

        self._saat_timer = QTimer(self)
        self._saat_timer.timeout.connect(self._saati_yenile)
        self._saat_timer.start(1000)
        self._saati_yenile()

        self._baglaniyor()

        self._isci = isci or DenetimIscisi(robot_cfg, hucre_cfg, vision_cfg, self)
        self._isci.hazir.connect(self._hazir_oldu)
        self._isci.sonuc.connect(self._sonuc_geldi)
        self._isci.basarisiz.connect(self._hata_geldi)
        self._isci.start()

    # --- kurulum ----------------------------------------------------------

    def _etiket(self, metin: str = "", nesne: str = "", mono: bool = False) -> QLabel:
        e = QLabel(metin)
        if nesne:
            e.setObjectName(nesne)
        if mono:
            e.setProperty("mono", True)
        return e

    def _bant_kur(self, denetim_cfg, olcu) -> QFrame:
        bant = QFrame()
        bant.setObjectName("bant")
        bant.setFixedHeight(olcu("bant_px"))
        h = QHBoxLayout(bant)
        h.setContentsMargins(16, 0, 0, 0)
        h.setSpacing(0)

        kimlik = QVBoxLayout()
        kimlik.setSpacing(1)
        kimlik.addStretch(1)
        kimlik.addWidget(self._etiket(str(ayarlar.al(denetim_cfg, "hucre_adi")), "bantBaslik"))
        kimlik.addWidget(self._etiket(str(ayarlar.al(denetim_cfg, "pencere_adi")), "bantIkincil"))
        kimlik.addStretch(1)
        kimlik_kutu = QWidget()
        kimlik_kutu.setLayout(kimlik)
        kimlik_kutu.setFixedWidth(210)
        h.addWidget(kimlik_kutu)

        self._durum_alani = QFrame()
        self._durum_alani.setObjectName("durumAlani")
        self._durum_alani.setFixedWidth(olcu("durum_alani_px"))
        d = QVBoxLayout(self._durum_alani)
        d.setContentsMargins(16, 0, 12, 0)
        d.setSpacing(1)
        d.addStretch(1)
        self._makine_kelime = self._etiket("", "durumKelime")
        self._makine_kelime.setAccessibleName("Makine durumu")
        self._makine_alt = self._etiket("", "durumAlt")
        d.addWidget(self._makine_kelime)
        d.addWidget(self._makine_alt)
        d.addStretch(1)
        h.addWidget(self._durum_alani)

        mod = QVBoxLayout()
        mod.setSpacing(1)
        mod.addStretch(1)
        mod.addWidget(self._etiket("MOD", "bantIkincil"))
        mod.addWidget(self._etiket(str(ayarlar.al(denetim_cfg, "mod_adi")), "bantDeger"))
        mod.addStretch(1)
        mod_kutu = QWidget()
        mod_kutu.setLayout(mod)
        h.addSpacing(18)
        h.addWidget(mod_kutu)
        h.addStretch(1)

        self._kamera_lambasi = Gosterge(olcu("lamba_px"))
        h.addWidget(self._kamera_lambasi)
        h.addSpacing(8)
        h.addWidget(self._etiket("Kamera", "bantDeger"))
        h.addSpacing(20)
        ayirici = QFrame()
        ayirici.setObjectName("bantAyirici")
        ayirici.setFixedWidth(1)
        ayirici.setFixedHeight(olcu("bant_px") - 24)
        h.addWidget(ayirici)
        self._saat = self._etiket("", "bantDeger", mono=True)
        self._saat.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        self._saat.setContentsMargins(20, 0, 16, 0)
        h.addWidget(self._saat)
        return bant

    def _mesaj_kur(self, olcu) -> QFrame:
        mesaj = QFrame()
        mesaj.setObjectName("mesaj")
        mesaj.setFixedHeight(olcu("mesaj_px"))
        h = QHBoxLayout(mesaj)
        h.setContentsMargins(16, 0, 16, 0)
        h.addWidget(self._durum, 1)
        self._mesaj_kutusu = mesaj
        return mesaj

    def _panel(self, baslik: str, kamera: bool = False):
        """(çerçeve, gövde yerleşimi, meta etiketi): başlık çubuklu bir bölme."""
        cerceve = QFrame()
        cerceve.setObjectName("kameraPanel" if kamera else "panel")
        dikey = QVBoxLayout(cerceve)
        dikey.setContentsMargins(0, 0, 0, 0)
        dikey.setSpacing(0)
        baslik_kutusu = QFrame()
        baslik_kutusu.setObjectName("kameraBaslik" if kamera else "panelBaslik")
        baslik_kutusu.setFixedHeight(int(ayarlar.al(self._hmi_cfg, "olcu.panel_baslik_px")))
        bh = QHBoxLayout(baslik_kutusu)
        bh.setContentsMargins(12, 0, 12, 0)
        bh.addWidget(QLabel(baslik.upper()))
        bh.addStretch(1)
        meta = self._etiket("", "panelMeta", mono=True)
        bh.addWidget(meta)
        dikey.addWidget(baslik_kutusu)
        return cerceve, dikey, meta

    def _icerik_kur(self, denetim_cfg, olcu) -> QWidget:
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

        # KALİTE SONUCU: küçük rozet + tek cümle; kusur varsa altında numaralı
        # satırlar. Büyük durum kelimesi bantta zaten var, burada tekrarlanmaz.
        kalite, kalite_v, self._kalite_meta = self._panel("Kalite sonucu")
        ust = QHBoxLayout()
        ust.setContentsMargins(12, 10, 12, 10)
        ust.setSpacing(12)
        ust.addWidget(self._hukum, 0, Qt.AlignTop)
        ust.addWidget(self._aciklama, 1, Qt.AlignTop)
        kalite_v.addLayout(ust)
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
        for i, g in enumerate((42, 96, 58, 90, 80)):
            t.setColumnWidth(i, g)
        baslik.setSectionResizeMode(len(_SUTUNLAR) - 1, QHeaderView.Stretch)
        t.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        return t

    def _deste_kur(self, olcu) -> QFrame:
        """Alt güverte: üretim sayaçları (ince çizgiyle ayrılmış hücreler) ve
        tuş rayı. Tuşlar panelden bir kademe içerideki bir rayın içinde durur;
        simülasyon seçicisi AYRI bir rayda (gerçek hücrede hiç görünmez)."""
        deste = QFrame()
        deste.setObjectName("deste")
        dikey = QVBoxLayout(deste)
        dikey.setContentsMargins(0, 0, 0, 0)
        dikey.setSpacing(0)

        serit = QFrame()
        serit.setObjectName("sayacSeridi")
        serit.setFixedHeight(36)
        sh = QHBoxLayout(serit)
        sh.setContentsMargins(16, 0, 16, 0)
        sh.setSpacing(0)
        alanlar = self._sayac.alanlar()
        for sira, (etiket, _, _) in enumerate(alanlar):
            hucre = QHBoxLayout()
            hucre.setSpacing(8)
            e = self._etiket(etiket.upper(), "sayacEtiket")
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
        dikey.addWidget(serit)

        tuslar = QHBoxLayout()
        tuslar.setContentsMargins(10, 8, 10, 8)
        tuslar.setSpacing(10)

        ray = QFrame()
        ray.setObjectName("tusRayi")
        rh = QHBoxLayout(ray)
        rh.setContentsMargins(4, 4, 4, 4)
        rh.setSpacing(4)
        rh.addWidget(self._denetle)
        rh.addWidget(self._sifirla)
        tuslar.addWidget(ray)
        tuslar.addStretch(1)

        self._sim_rayi = QFrame()
        self._sim_rayi.setObjectName("tusRayi")
        sr = QHBoxLayout(self._sim_rayi)
        sr.setContentsMargins(14, 4, 4, 4)
        sr.setSpacing(10)
        sr.addWidget(self._senaryo_etiketi)
        sr.addWidget(self._senaryo)
        self._sim_rayi.hide()
        tuslar.addWidget(self._sim_rayi)
        dikey.addLayout(tuslar)
        # Yükseklik: sayaç şeridi + (tuş yüksekliği + ray dolgusu) + güverte dolgusu.
        deste.setFixedHeight(36 + olcu("dugme_px") + 8 + 16)
        return deste

    # --- aşamalar ---------------------------------------------------------

    def _makine_goster(self, durum: denetim_gorunumu.MakineDurumu) -> None:
        self._makine_kelime.setText(durum.kelime)
        self._makine_alt.setText(durum.alt)
        _ton_ver(self._durum_alani, durum.ton)

    def _mesaj_goster(self, metin: str, ton: str = "") -> None:
        self._durum.setText(metin)
        _ton_ver(self._mesaj_kutusu, ton)

    def _baglaniyor(self) -> None:
        self._makine_goster(denetim_gorunumu.makine_durumu("baglaniyor"))
        self._mesaj_goster("Kamera ve kol bağlanıyor…")
        self._kamera_lambasi.renk_ver(self._r["lamba_kapali"])
        self._hukumu_goster(denetim_gorunumu.bekleyen())
        self._sayaclari_goster()

    # --- işçiden gelenler -------------------------------------------------

    def _hazir_oldu(self, kurulus_s: float, senaryolar) -> None:
        self._hazir = True
        self._makine_goster(denetim_gorunumu.makine_durumu("hazir"))
        self._mesaj_goster(
            f"Hazır, bağlantı {denetim_gorunumu.sayi(kurulus_s, 1)} s sürdü. "
            "Parçayı kameranın önüne koyup Denetle'ye basın."
        )
        self._kamera_lambasi.renk_ver(self._r["iyi"])
        if senaryolar:
            for ad in senaryolar:
                self._senaryo.addItem(_SENARYO_ETIKETLERI.get(ad, ad), ad)
            self._sim_rayi.show()
            self._senaryo.show()
            self._senaryo_etiketi.show()
        self._guncelle_dugme()

    def _sonuc_geldi(self, paket) -> None:
        self._mesgul = False
        self._sayac.ekle(paket)
        self._kare.goster(paket.kare_cizilmis_bgr)
        self._makine_goster(denetim_gorunumu.makine_durumu("sonuc", paket))
        self._hukumu_goster(denetim_gorunumu.hukum_gorunumu(paket))
        self._tabloyu_doldur(denetim_gorunumu.delik_satirlari(paket))
        self._kusurlar.doldur(denetim_gorunumu.kusur_satirlari(paket))
        self._kalite_meta.setText(f"denetim {denetim_gorunumu.sayi(paket.sure_s, 1)} s")
        self._sayaclari_goster()
        self._mesaj_goster("Sonuç hazır. Sıradaki parçayı koyup Denetle'ye basın.")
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
        self._makine_goster(denetim_gorunumu.makine_durumu("hata"))
        self._mesaj_goster(f"Hata: {mesaj}", "kotu")
        self._kamera_lambasi.renk_ver(self._r["kotu"])
        self._guncelle_dugme()

    # --- operatörden gelenler ---------------------------------------------

    def _denetle_istendi(self) -> None:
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

    def _saati_yenile(self) -> None:
        self._saat.setText(time.strftime("%H:%M:%S  %d.%m.%Y"))

    def closeEvent(self, olay) -> None:  # noqa: N802 — Qt adı
        """Kapanışta çocuk süreç düzgün kapatılır (kol/kamera bağlantısı açık kalmaz)."""
        self._saat_timer.stop()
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
