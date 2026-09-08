"""Öğretme penceresi — operatörün terminale hiç dokunmadığı yer.

PROJE.md §2 madde 8: *"programcılık bilmeyen bir operatör 10 dakikada yeni
parçayı sisteme tanıtabilmeli."* Ölçülen ise §10'da yazılı:
*"12 bayraklı komut satırı yazmayı bilen biri tanıtır."* Bu dosya o farkı
kapatır.

Faz 17 kapsamının dört maddesi, ekranın üç sayfasına birebir düşer:

    1. tarifin ekrandan girilmesi          -> Beyan sayfası
    2. ölçülen delik konumlarının onayı    -> Onay sayfası
    3. config/parts/ altına yazılması      -> Kaydet düğmesi
    4. panelden tek tuşla açılması         -> app/ogretme_arayuz.py (Adım 4)

**Qt YALNIZ `arayuz/` ALTINDADIR.** `app/panel.py:15`'in cv2 için koyduğu
kuralın aynısı: yetenek katmanı sunum bilmez. Karar veren mantık
`arayuz/form.py`'de saf durur ve testleri pencere açmadan koşar.

**cv2 BURAYA GİRMEZ.** Onay sayfası taramada çekilen fotoğrafı değil,
ÖLÇÜLEN GEOMETRİYİ ölçekli olarak çizer. İki sebebi var ve ikincisi
belirleyici:
  - Operatörün onayladığı şey fotoğraf değil, tarife YAZILACAK sayılardır;
    çizim doğrudan onları gösterir, perspektif bozması araya girmez.
  - Fotoğrafı çizmek `vision/cizim.py` üzerinden cv2'yi bu pakete sokardı ve
    projedeki "cv2 tek dosyada" sınırını kırardı.
Kamera görüntüsü ileride eklenirse yeri burası değil, ayrı bir karardır
(canlı önizleme zaten ayrı bir düşük çözünürlüklü kamera istiyor — §10'da
ölçüldü: 640x480 karesi 565 ms).
"""

from __future__ import annotations

import logging
import time
from pathlib import Path
from typing import Any, Mapping, Optional

from PySide6.QtGui import QColor, QPainter, QPen
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QFormLayout,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QProgressBar,
    QPushButton,
    QStackedWidget,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

from common import ayarlar
from common import log as loglama
from yetenek import ogretme as cekirdek

from arayuz import form
from arayuz.isci import OlcumIscisi

_kayitci = logging.getLogger("arayuz.ogretme")

SAYFA_BEYAN = 0
SAYFA_OLCUM = 1
SAYFA_ONAY = 2

# Ekranda görünen sebep metinleri. Sebep SABİTLERİ yetenek katmanının
# sözleşmesidir (vision/ogretme.py SEBEP_*); cümleye çevirmek sunumun işidir
# — `yetenek/kapi.py`'nin "soru metni burada üretilmez" kuralının aynısı.
_SEBEP_METINLERI = {
    "plaka_yok": "Plaka görülemedi. Parçayı kameranın altına, düz koyun.",
    "delik_yok": "Hiç delik bulunamadı. Aydınlatmayı ve parçayı kontrol edin.",
    "yaw_aralik_disi": "Parça beyan edilen besleme yönünün dışında duruyor.",
    "tur_yetersiz": "Yeterli sayıda delik ölçülemedi.",
    "sacilma_buyuk": "Ölçümler tutarsız (saçılma büyük). Titreşim ya da "
    "kayan parça olabilir.",
}


class PlakaCizimi(QWidget):
    """Ölçülen delik konumlarının ölçekli çizimi — onayın görsel yarısı.

    Tabloda sayılar var; burada onların birbirine göre YERİ var. Operatör
    "altı delik iki sıra üç sütun mu" sorusunu tablodan değil buradan
    cevaplar. Yanlış eşleşmiş ya da hayalet bir delik burada hemen göze
    batar, tabloda batmaz.
    """

    def __init__(self, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self._boyut_m: tuple[float, float] = (0.0, 0.0)
        self._delikler: tuple[Any, ...] = ()
        self._cap_m = 0.0
        self.setMinimumSize(320, 240)

    def goster(self, beyan: cekirdek.Beyan, delikler) -> None:
        self._boyut_m = (beyan.boyut_m[0], beyan.boyut_m[1])
        self._cap_m = beyan.cap_m
        self._delikler = tuple(delikler)
        self.update()

    def paintEvent(self, olay) -> None:  # noqa: N802 — Qt adı
        boya = QPainter(self)
        boya.setRenderHint(QPainter.Antialiasing)
        boya.fillRect(self.rect(), QColor("#1b1f24"))
        if self._boyut_m[0] <= 0.0 or self._boyut_m[1] <= 0.0:
            return

        pay = 24
        olcek = min(
            (self.width() - 2 * pay) / self._boyut_m[0],
            (self.height() - 2 * pay) / self._boyut_m[1],
        )
        genislik = self._boyut_m[0] * olcek
        yukseklik = self._boyut_m[1] * olcek
        sol = (self.width() - genislik) / 2.0
        ust = (self.height() - yukseklik) / 2.0

        boya.setPen(QPen(QColor("#7d8794"), 2))
        boya.drawRect(int(sol), int(ust), int(genislik), int(yukseklik))

        boya.setPen(QPen(QColor("#4ea1ff"), 2))
        yaricap = max(3.0, self._cap_m / 2.0 * olcek)
        for delik in self._delikler:
            x_m, y_m = delik.merkez_xy_parcada_m
            # Parça çerçevesinin merkezi plakanın ortası; ekranda +y YUKARI
            # olsun diye işaret çevrilir (görüntü koordinatı aşağı büyür).
            x_px = sol + genislik / 2.0 + x_m * olcek
            y_px = ust + yukseklik / 2.0 - y_m * olcek
            boya.drawEllipse(
                int(x_px - yaricap), int(y_px - yaricap),
                int(2 * yaricap), int(2 * yaricap),
            )
            boya.drawText(int(x_px + yaricap + 3), int(y_px + 4), delik.ad)


class OgretmePenceresi(QWidget):
    """Beyan -> ölçüm -> onay -> kayıt. Üç sayfa, tek pencere."""

    def __init__(
        self,
        robot_cfg: Mapping[str, Any],
        hucre_cfg: Mapping[str, Any],
        vision_cfg: Mapping[str, Any],
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self._robot_cfg = robot_cfg
        self._hucre_cfg = hucre_cfg
        self._vision_cfg = vision_cfg
        self._tipler = cekirdek.delik_tipleri(vision_cfg)
        # SIRALAMA AYARIN KENDİ SIRASI, alfabetik DEĞİL — ve varsayılan
        # ayardan okunur. Alfabetik sıralanınca listenin başına 'gecis'
        # düşüyordu ve seçili tip o oluyordu: hedef=false, yani öğretilen
        # plakada kol HİÇBİR deliğe gitmezdi. Hiçbir yerde hata görünmez,
        # senaryo sessizce "0 dokunuş" derdi (2026-09-09'da uçtan uca
        # koşuda yakalandı).
        self._tip_sirasi = list(self._tipler)
        self._varsayilan = str(
            ayarlar.al(vision_cfg, "ogretme.varsayilan_delik_tipi")
        )

        self._beyan: Optional[cekirdek.Beyan] = None
        self._sonuc: Optional[cekirdek.OlcumSonucu] = None
        self._isci: Optional[OlcumIscisi] = None
        self.yazilan_yol: Optional[Path] = None
        # §2 madde 8'in kapanış ölçümü için: pencerenin açıldığı an.
        # Ölçülen şey operatörün EKRANDA geçirdiği süredir; kumpasla
        # ölçme süresi buna DAHİL DEĞİLDİR ve asıl darboğaz odur.
        self._acilis_s = time.monotonic()

        self.setWindowTitle("Parça öğretme")
        self.setMinimumSize(880, 620)
        self._sayfalar = QStackedWidget()
        self._sayfalar.addWidget(self._beyan_sayfasi())
        self._sayfalar.addWidget(self._olcum_sayfasi())
        self._sayfalar.addWidget(self._onay_sayfasi())

        duzen = QVBoxLayout(self)
        duzen.setContentsMargins(0, 0, 0, 0)
        duzen.addWidget(self._sayfalar)
        self.setStyleSheet(_BICIM)

    # --- sayfa 1: beyan ---------------------------------------------------

    def _beyan_sayfasi(self) -> QWidget:
        sayfa = QWidget()
        duzen = QVBoxLayout(sayfa)
        duzen.setContentsMargins(28, 24, 28, 24)
        duzen.setSpacing(16)

        baslik = QLabel("Yeni parça tanıt")
        baslik.setObjectName("baslik")
        duzen.addWidget(baslik)

        aciklama = QLabel(
            "Kumpasla ölçtüğünüz değerleri girin. Delik KONUMLARINI sistem "
            "kendisi ölçecek."
        )
        aciklama.setObjectName("aciklama")
        aciklama.setWordWrap(True)
        duzen.addWidget(aciklama)

        self._kutular: dict[str, QLineEdit] = {}
        self._hata_etiketleri: dict[str, QLabel] = {}

        kimlik = QGroupBox("Parça")
        kimlik_duzen = QFormLayout(kimlik)
        kimlik_duzen.addRow(*self._satir(form.AD, "Parça adı", ""))
        self._varsayilan_tip = QComboBox()
        self._varsayilan_tip.addItems(self._tip_sirasi)
        self._varsayilan_tip.setCurrentText(self._varsayilan)
        kimlik_duzen.addRow("Deliklerin varsayılan tipi", self._varsayilan_tip)
        duzen.addWidget(kimlik)

        olculer = QGroupBox("Kumpasla ölçülenler")
        olcu_duzen = QFormLayout(olculer)
        for alan in form.OLCU_ALANLARI:
            olcu_duzen.addRow(*self._satir(alan.anahtar, alan.etiket, alan.birim))
        duzen.addWidget(olculer)

        yon = QGroupBox("Besleme yönü")
        yon_duzen = QFormLayout(yon)
        self._yaw_biliniyor = QCheckBox(
            "Parçanın hattaki yönü biliniyor (simetrik parçada kimlik "
            "belirsizliğini bu kırar)"
        )
        self._yaw_biliniyor.setChecked(True)
        self._yaw_biliniyor.toggled.connect(self._yaw_alanlarini_guncelle)
        yon_duzen.addRow(self._yaw_biliniyor)
        for alan in form.YAW_ALANLARI:
            yon_duzen.addRow(*self._satir(alan.anahtar, alan.etiket, alan.birim))
        duzen.addWidget(yon)

        duzen.addStretch(1)
        self._form_hatasi = QLabel("")
        self._form_hatasi.setObjectName("hata")
        self._form_hatasi.setWordWrap(True)
        duzen.addWidget(self._form_hatasi)

        self.olc_dugmesi = QPushButton("Ölç")
        self.olc_dugmesi.setObjectName("birincil")
        self.olc_dugmesi.clicked.connect(self.olcumu_baslat)
        duzen.addWidget(self.olc_dugmesi)
        return sayfa

    def _satir(self, anahtar: str, etiket: str, birim: str):
        kutu = QLineEdit()
        kutu.setPlaceholderText(birim)
        self._kutular[anahtar] = kutu
        hata = QLabel("")
        hata.setObjectName("hata")
        self._hata_etiketleri[anahtar] = hata
        sarmal = QWidget()
        yatay = QHBoxLayout(sarmal)
        yatay.setContentsMargins(0, 0, 0, 0)
        yatay.addWidget(kutu, 2)
        yatay.addWidget(QLabel(birim), 0)
        yatay.addWidget(hata, 3)
        return etiket, sarmal

    def _yaw_alanlarini_guncelle(self, acik: bool) -> None:
        for alan in form.YAW_ALANLARI:
            self._kutular[alan.anahtar].setEnabled(acik)

    # --- sayfa 2: ölçüm ---------------------------------------------------

    def _olcum_sayfasi(self) -> QWidget:
        sayfa = QWidget()
        duzen = QVBoxLayout(sayfa)
        duzen.setContentsMargins(28, 24, 28, 24)
        duzen.addStretch(1)

        baslik = QLabel("Ölçülüyor")
        baslik.setObjectName("baslik")
        duzen.addWidget(baslik)

        self._ilerleme_etiketi = QLabel("Kol tarama pozuna gidiyor…")
        duzen.addWidget(self._ilerleme_etiketi)

        self._ilerleme = QProgressBar()
        self._ilerleme.setRange(0, 0)
        duzen.addWidget(self._ilerleme)

        uyari = QLabel(
            "Kol hareket ediyor. Çalışma alanına girmeyin."
        )
        uyari.setObjectName("uyari")
        duzen.addWidget(uyari)

        # İptal ancak ölçüm ayrı SÜREÇTE koştuğu için gerçek: koşan bir iş
        # parçacığı güvenle öldürülemez (arayuz/olcum_sureci.py).
        self.iptal_dugmesi = QPushButton("İptal")
        self.iptal_dugmesi.clicked.connect(self.olcumu_iptal_et)
        duzen.addWidget(self.iptal_dugmesi)
        duzen.addStretch(2)
        return sayfa

    # --- sayfa 3: onay ----------------------------------------------------

    def _onay_sayfasi(self) -> QWidget:
        sayfa = QWidget()
        duzen = QVBoxLayout(sayfa)
        duzen.setContentsMargins(28, 24, 28, 24)
        duzen.setSpacing(12)

        baslik = QLabel("Ölçülenleri onaylayın")
        baslik.setObjectName("baslik")
        duzen.addWidget(baslik)

        orta = QGridLayout()
        self._cizim = PlakaCizimi()
        orta.addWidget(self._cizim, 0, 0)

        self.tablo = QTableWidget(0, 6)
        self.tablo.setHorizontalHeaderLabels(
            ["Delik", "X (mm)", "Y (mm)", "Görülme", "Saçılma (mm)", "Tip"]
        )
        self.tablo.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.tablo.verticalHeader().setVisible(False)
        orta.addWidget(self.tablo, 0, 1)
        orta.setColumnStretch(0, 1)
        orta.setColumnStretch(1, 2)
        duzen.addLayout(orta, 1)

        self.uyari_etiketi = QLabel("")
        self.uyari_etiketi.setObjectName("uyari")
        self.uyari_etiketi.setWordWrap(True)
        duzen.addWidget(self.uyari_etiketi)

        dugmeler = QHBoxLayout()
        self.bastan_dugmesi = QPushButton("Baştan")
        self.bastan_dugmesi.clicked.connect(self.bastan_basla)
        dugmeler.addWidget(self.bastan_dugmesi)
        self.kapat_dugmesi = QPushButton("Kapat")
        self.kapat_dugmesi.clicked.connect(self.close)
        dugmeler.addWidget(self.kapat_dugmesi)
        dugmeler.addStretch(1)
        self.kaydet_dugmesi = QPushButton("Kaydet")
        self.kaydet_dugmesi.setObjectName("birincil")
        self.kaydet_dugmesi.clicked.connect(self.kaydet)
        dugmeler.addWidget(self.kaydet_dugmesi)
        duzen.addLayout(dugmeler)
        return sayfa

    # --- akış -------------------------------------------------------------

    def olcumu_baslat(self) -> bool:
        """Formu doğrular ve ölçümü başlatır. Geçersizse HİÇ başlatmaz.

        Doğrulamanın ölçümden önce olması şart: kol yedi saniye gezip
        döndükten sonra "plaka boyu boş bırakılmış" demek, operatörün
        zamanını harcamanın yanında hatayı ölçüme bağlı sanmasına yol açar.
        """
        beyan, hatalar = form.beyani_kur(
            {anahtar: kutu.text() for anahtar, kutu in self._kutular.items()},
            self._tipler,
            self._varsayilan_tip.currentText(),
            self._yaw_biliniyor.isChecked(),
        )
        self._hatalari_goster(hatalar)
        if beyan is None:
            return False

        self._beyan = beyan
        self._sayfalar.setCurrentIndex(SAYFA_OLCUM)
        self._isci = OlcumIscisi(
            beyan, self._robot_cfg, self._hucre_cfg, self._vision_cfg, self
        )
        self._isci.ilerledi.connect(self._ilerlemeyi_goster)
        self._isci.tamamlandi.connect(self.sonucu_goster)
        self._isci.basarisiz.connect(self._hatayi_goster)
        self._isci.start()
        return True

    def olcumu_iptal_et(self) -> None:
        """Ölçümü durdurur ve forma döner. Dosya YAZILMAZ."""
        if self._isci is not None:
            self._isci.iptal_et()
        self._sonuc = None
        self._sayfalar.setCurrentIndex(SAYFA_BEYAN)

    def _hatalari_goster(self, hatalar: Mapping[str, str]) -> None:
        for anahtar, etiket in self._hata_etiketleri.items():
            etiket.setText(hatalar.get(anahtar, ""))
        self._form_hatasi.setText(
            "Eksik ya da geçersiz alanlar var." if hatalar else ""
        )

    def _ilerlemeyi_goster(self, asama: str, sira: int, toplam: int) -> None:
        if asama == cekirdek.ASAMA_POZ:
            self._ilerleme_etiketi.setText(f"Tarama pozu {sira}/{toplam}")
            self._ilerleme.setRange(0, toplam)
            self._ilerleme.setValue(sira)
        else:
            self._ilerleme_etiketi.setText(
                f"{self._ilerleme_etiketi.text().split(' — ')[0]} — "
                f"kare {sira}/{toplam}"
            )

    def _hatayi_goster(self, mesaj: str) -> None:
        self._form_hatasi.setText(f"Ölçüm yapılamadı: {mesaj}")
        self._sayfalar.setCurrentIndex(SAYFA_BEYAN)

    def sonucu_goster(self, sonuc: cekirdek.OlcumSonucu) -> None:
        """Onay sayfasını doldurur ve Kaydet düğmesinin kaderini belirler."""
        self._sonuc = sonuc
        self._sayfalar.setCurrentIndex(SAYFA_ONAY)
        self._tabloyu_doldur(sonuc)
        if self._beyan is not None:
            self._cizim.goster(self._beyan, sonuc.delikler)

        # Kabul edilmeyen ölçüm KAYDEDİLEMEZ. Kötü bir öğretme dosyaya
        # yazılırsa sonraki bütün koşuların referansı olur ve kimse ona
        # şüpheyle bakmaz (yetenek/ogretme.py).
        self.kaydet_dugmesi.setEnabled(sonuc.kabul)
        self.uyari_etiketi.setText(self._uyari_metni(sonuc))

    def _tabloyu_doldur(self, sonuc: cekirdek.OlcumSonucu) -> None:
        self.tablo.setRowCount(len(sonuc.delikler))
        self._tip_kutulari: dict[str, QComboBox] = {}
        for satir, delik in enumerate(sonuc.delikler):
            x_mm, y_mm = (deger * 1000.0 for deger in delik.merkez_xy_parcada_m)
            for sutun, metin in enumerate(
                (
                    delik.ad,
                    f"{x_mm:+.3f}",
                    f"{y_mm:+.3f}",
                    f"{delik.gorulme}/{sonuc.tur_sayisi}",
                    f"{delik.sacilma_m * 1000.0:.3f}",
                )
            ):
                self.tablo.setItem(satir, sutun, QTableWidgetItem(metin))

            # Tip ÖLÇÜLMEZ, BEYAN EDİLİR: kamera pim deliği ile vida deliğini
            # ayıramaz (sim/sahne.py ikisini bilerek aynı çiziyor). Seçim
            # burada, delik adları belli olduktan SONRA yapılır — komut
            # satırında operatörün adları önceden tahmin etmesi gerekiyordu.
            kutu = QComboBox()
            kutu.addItems(self._tip_sirasi)
            kutu.setCurrentText(
                self._beyan.varsayilan_tip
                if self._beyan is not None
                else self._varsayilan
            )
            self._tip_kutulari[delik.ad] = kutu
            self.tablo.setCellWidget(satir, 5, kutu)

    def _uyari_metni(self, sonuc: cekirdek.OlcumSonucu) -> str:
        satirlar: list[str] = []
        if sonuc.simetri_uyarisi:
            # Kaydetmeden ÖNCE görülmesi gereken uyarı budur: sonradan
            # düzeltmek yeniden öğretmek demek. Kol çalışırken de görünür
            # (panelde "!kimlik belirsiz") ama orada bedeli çoktan ödenmiş
            # olur — kol yanlış deliğe gitmiştir ve sapma ölçüsü bunu
            # göstermez.
            satirlar.append(
                "SİMETRİ UYARISI — delik örüntüsü 180° döndürülünce kendisiyle "
                "aynı görünüyor ve besleme yönü beyan edilmedi. Kamera parçanın "
                "hangi ucunun ileri baktığını GÖREMEZ; kol her turda örüntünün "
                "dönmüş hâline gidebilir. Biliyorsanız besleme yönünü girip "
                "yeniden ölçün."
            )
        if not sonuc.kabul:
            satirlar.append(
                "REDDEDİLDİ — "
                + _SEBEP_METINLERI.get(sonuc.sebep, sonuc.sebep)
            )
        for uyari in sonuc.cap_uyarilari:
            satirlar.append(
                f"{uyari.delik}: ölçülen çap {uyari.olculen_mm:.2f} mm, "
                f"beyan {uyari.beyan_mm:.2f} mm (sınır {uyari.sinir_mm:.2f} mm). "
                "Tarife sizin değeriniz yazılır; yine de masadaki parçayı "
                "kontrol edin."
            )
        if sonuc.ogretme.elenen_kume:
            satirlar.append(
                f"{sonuc.ogretme.elenen_kume} leke turların çoğunda "
                "görülmediği için atıldı (yansıma ya da gölge olabilir)."
            )
        return "\n".join(satirlar)

    def kaydet(self) -> Optional[Path]:
        """Onaylanan tarifi `config/parts/<ad>.yaml` altına yazar."""
        if self._sonuc is None or self._beyan is None or not self._sonuc.kabul:
            return None
        beyan = form.tipleri_ata(
            self._beyan,
            {ad: kutu.currentText() for ad, kutu in self._tip_kutulari.items()},
        )
        tarif = cekirdek.tarife_cevir(beyan, self._sonuc)
        yol = cekirdek.yaz(
            cekirdek.cikti_yolu(beyan.ad), tarif, self._sonuc.ogretme
        )
        self.yazilan_yol = yol
        loglama.olay(
            _kayitci,
            "ogretme_arayuz_kaydetti",
            ad=beyan.ad,
            delik=len(self._sonuc.delikler),
            # §2 madde 8: "operatör 10 dakikada tanıtır". Bu sayı o iddianın
            # ÖLÇÜLEBİLEN yarısıdır — ekranın açılmasından dosyanın
            # yazılmasına kadar. Kumpasla ölçme süresi DAHİL DEĞİL.
            arayuz_suresi_s=round(time.monotonic() - self._acilis_s, 1),
            cikti=str(yol),
        )
        self.uyari_etiketi.setText(f"Kaydedildi: {yol}")
        self.kaydet_dugmesi.setEnabled(False)
        return yol

    def bastan_basla(self) -> None:
        self._sonuc = None
        self.yazilan_yol = None
        self._sayfalar.setCurrentIndex(SAYFA_BEYAN)

    def sayfa(self) -> int:
        return self._sayfalar.currentIndex()

    def closeEvent(self, olay) -> None:  # noqa: N802 — Qt adı
        """Pencere ölçüm sürerken kapatılırsa süreç arkada KALMAZ.

        Ölçüm süreci `daemon` olduğu için ana süreçle birlikte ölür, ama
        kolun bağlantısı düzgün kapansın diye açıkça iptal edilir ve
        beklenir. Aksi hâlde kapanış anında yarım kalmış bir PyBullet
        bağlantısı ve çalışan bir QThread kalır (Qt bunu 'Destroyed while
        thread is still running' diye bildirir).
        """
        if self._isci is not None and self._isci.isRunning():
            self._isci.iptal_et()
            self._isci.wait(3000)
        super().closeEvent(olay)


_BICIM = """
QWidget { background: #14181d; color: #e6e9ee; font-size: 14px; }
QLabel#baslik { font-size: 24px; font-weight: 600; }
QLabel#aciklama { color: #9aa4b2; }
QLabel#hata { color: #ff8a7a; }
QLabel#uyari { color: #ffcc66; }
QGroupBox { border: 1px solid #2b323b; border-radius: 6px; margin-top: 12px;
            padding: 12px; }
QGroupBox::title { subcontrol-origin: margin; left: 10px; color: #9aa4b2; }
QLineEdit, QComboBox { background: #1b2027; border: 1px solid #2b323b;
                       border-radius: 4px; padding: 7px; min-height: 20px; }
QLineEdit:focus { border-color: #4ea1ff; }
QPushButton { background: #232a33; border: 1px solid #2b323b;
              border-radius: 4px; padding: 11px 26px; }
QPushButton:hover { background: #2b333d; }
QPushButton#birincil { background: #1f6feb; border-color: #1f6feb;
                       font-weight: 600; }
QPushButton#birincil:disabled { background: #2b323b; color: #6b7280;
                                border-color: #2b323b; }
QTableWidget { background: #1b2027; gridline-color: #2b323b; }
QHeaderView::section { background: #232a33; border: 0; padding: 7px; }
QProgressBar { border: 1px solid #2b323b; border-radius: 4px; height: 22px;
               text-align: center; }
QProgressBar::chunk { background: #1f6feb; }
"""


# Açılan QApplication süreç boyunca yaşar: Qt'de ikinci bir QApplication
# yaratmak hatadır ve panel öğretmeyi birden çok kez açabilir.
_uygulama = None


def pencereyi_kos(robot_cfg, hucre_cfg, vision_cfg) -> Optional[Path]:
    """Öğretme penceresini açar, kapanana kadar BLOKLAR, yazılan yolu döner.

    Panelin çağırdığı kapı budur. Bloklaması doğrudur: kol durmuş hâlde
    bekliyor ve operatör ekranın başında — arkada çevrim koşsaydı operatör
    aynı anda iki şeye bakmak zorunda kalırdı.

    ÖLÇÜLDÜ (macOS, 2026-09-09): cv2 highgui ile Qt aynı süreçte yaşıyor.
    Sırayla sınandı — cv2 penceresi → `destroyAllWindows` → Qt `exec()` →
    yine cv2 penceresi → İKİNCİ Qt `exec()`; beşi de çalıştı. Bu yüzden
    ayrı süreç açılmıyor: ayrı süreç ~2 saniyelik açılış bedeli ve iki
    taraf arasında durum taşıma demekti.

    Ölçümün kendisi yine de ayrı süreçte koşuyor ama o başka bir sebeple
    (GIL — arayuz/olcum_sureci.py).
    """
    global _uygulama

    from PySide6.QtWidgets import QApplication

    _uygulama = QApplication.instance() or QApplication([])
    pencere = OgretmePenceresi(robot_cfg, hucre_cfg, vision_cfg)
    pencere.show()
    pencere.raise_()
    pencere.activateWindow()
    _uygulama.exec()
    return pencere.yazilan_yol
