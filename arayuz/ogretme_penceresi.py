"""Öğretme penceresi — operatörün terminale hiç dokunmadığı yer.

PROJE.md §2 madde 8: *"programcılık bilmeyen bir operatör 10 dakikada yeni
parçayı sisteme tanıtabilmeli."* Ölçülen ise §10'da yazılı:
*"12 bayraklı komut satırı yazmayı bilen biri tanıtır."* Bu dosya o farkı
kapatır.

Faz 17 kapsamının dört maddesi, ekranın sayfalarına birebir düşer:

    1. tarifin ekrandan girilmesi          -> Beyan sayfası
    2. ölçülen delik konumlarının onayı    -> Onay sayfası
    3. config/parts/ altına yazılması      -> Kaydet düğmesi
    4. panelden tek tuşla açılması         -> app/ogretme_arayuz.py (Adım 4)

Faz 18 PR 4 dördüncü sayfayı ekledi: **Önizleme.** Operatör ölçümü
başlatmadan kameranın ne gördüğünü görür, ve ölçüm düştüğünde son kare
orada kalır. Kapattığı boşluk `arayuz/form.py:17-19`'da yazılıydı: plaka
boyu 0.12 yerine 12 yazılırsa dedektör "plaka bulunamadı" der ve *"sebebi
operatöre hiç anlatılmaz."*

**Qt YALNIZ `arayuz/` ALTINDADIR.** `app/panel.py:15`'in cv2 için koyduğu
kuralın aynısı: yetenek katmanı sunum bilmez. Karar veren mantık
`arayuz/form.py`'de saf durur ve testleri pencere açmadan koşar.

**cv2 BURAYA GİRMEZ — VE KAMERA GÖRÜNTÜSÜ EKLENDİKTEN SONRA DA GİRMEDİ.**
Bu dosya 2026-09-09'dan beri "kamera görüntüsü ileride eklenirse yeri
burası değil, ayrı bir karardır" diyordu. Karar 2026-09-23'te verildi:

  - Görüntü AYRI SAYFADA duruyor. Onay sayfası hâlâ fotoğrafı değil
    ÖLÇÜLEN GEOMETRİYİ çiziyor, çünkü operatörün onayladığı şey fotoğraf
    değil tarife YAZILACAK sayılardır ve perspektif bozması araya
    girmemeli. İki sayfa iki farklı soruya bakıyor: önizleme "kamera ne
    görüyor", onay "tarife ne yazılacak".
  - Tespitler kareye ÇOCUK SÜREÇTE çiziliyor (arayuz/olcum_sureci.py),
    cv2'nin zaten bulunduğu yerde. Buraya hazır bir piksel dizisi geliyor
    ve `KareGorunumu` onu yalnız ölçekleyip ortalıyor. "cv2 tek dosyada"
    sınırı kırılmadı; testi de var.
  - CANLI AKIŞ YOK, istek üzerine TEK KARE var. Simülasyonda 640x480 bir
    kare 565 ms sürüyor (§8, ölçüldü) ve akış, iş kamerasının
    çözünürlüğünü düşürmeyi gerektirirdi — o da dedektörün girdisini
    değiştirip §3'ün bütün tablolarını yeniden koşturmak demekti.
"""

from __future__ import annotations

import logging
import time
from pathlib import Path
from typing import Any, Mapping, Optional

from PySide6.QtCore import Qt, Signal
from PySide6.QtGui import (
    QColor,
    QFontMetrics,
    QImage,
    QPainter,
    QPen,
    QPixmap,
)
from PySide6.QtWidgets import (
    QAbstractItemView,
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

from arayuz import form, yerlesim
from arayuz.isci import OlcumIscisi
from common import ayarlar
from common import log as loglama
from vision import ogretme as ogretme_mantigi
from yetenek import ogretme as cekirdek

_kayitci = logging.getLogger("arayuz.ogretme")

SAYFA_BEYAN = 0
SAYFA_OLCUM = 1
SAYFA_ONAY = 2
# Önizleme sayfası (Faz 18 PR 4). Beyan sayfasına gömülü bir panel DEĞİL:
# o sayfa zaten üç grup ve dokuz alanla dolu, 640x480'lik bir kare oraya
# ya incelenemeyecek kadar küçülerek sığar ya pencereyi büyütür. Asıl
# gerekçe ikinci: BAŞARISIZLIK KARESİ DE BU SAYFADA gösteriliyor ve
# düzenlenebilir alanların yanında duran bir görüntü, operatöre o karenin
# şu anki beyana mı bir öncekine mi ait olduğunu söyleyemezdi.
SAYFA_ONIZLEME = 3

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
    # Bir ARIZA değil, operatörün KARARI. Metin bunu söylemeli ve en önemli
    # kısmı son cümle: bağlantı yaşadığı için yeniden denemek ucuz.
    "operator_durdurdu": "Ölçüm durduruldu. Kol durdu ve bağlantı açık "
    "kaldı — beyanı düzeltip hemen yeniden ölçebilirsiniz.",
}


def pixmap_yap(kare_bgr) -> QPixmap:
    """BGR ndarray -> QPixmap. cv2 KULLANMADAN, üç tuzağı da kapatarak.

    1. KANAL SIRASI ÇEVRİLMİYOR. `Kare.renk` BGR (driver/camera.py) ve
       Qt'nin `Format_BGR888`'i onu doğrudan okuyor. numpy ile ters dilim
       almak (`[:, :, ::-1]`) NEGATİF ADIMLI bir görünüm üretir ve Qt'ye
       bitişik olmayan tampon vermek çöp görüntü ya da çökme demektir;
       `ascontiguousarray` ile düzeltmek ise her karede 0.9 MB kopya.
       Doğru biçimi seçmek ikisini birden gereksiz kılıyor — ve `arayuz/`
       numpy'yi import bile etmiyor.

    2. `bytesPerLine` AÇIKÇA VERİLİYOR. Verilmezse Qt satır başına 32-bit
       hizalama varsayar; 640*3 = 1920 tesadüfen 4'e bölündüğü için 640
       genişlikte ÇALIŞIR ve 641'de görüntüyü eğer. Tesadüfe dayanan kod
       sessizce bozulur.

    3. `QImage` TAMPONU KOPYALAMAZ. `kare_bgr` çöpe gidince Qt serbest
       belleği okur ve bozulma ancak SONRAKİ bir repaint'te görünür —
       yani hata, sebebinden uzakta ortaya çıkar. `QPixmap.fromImage`
       kopyalıyor ve bağımlılığı tamamen kaldırıyor.
    """
    yukseklik, genislik = kare_bgr.shape[:2]
    goruntu = QImage(
        kare_bgr.data, genislik, yukseklik, 3 * genislik, QImage.Format_BGR888
    )
    return QPixmap.fromImage(goruntu)


class KareGorunumu(QWidget):
    """Kameranın gördüğü kareyi oranını bozmadan gösterir.

    Kare ÜZERİNE ÇİZİLMİŞ gelir: plaka konturu ve delik adayları ölçüm
    sürecinde, cv2 ile işlenmiştir (arayuz/olcum_sureci.py). Burada yalnız
    ölçeklenip ortalanıyor — `arayuz/` cv2 tanımaz ve tanımamalı.
    """

    def __init__(self, renkler: Mapping[str, str], parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self._arka_plan = QColor(str(ayarlar.al(renkler, "arka_plan")))
        self._pixmap: Optional[QPixmap] = None
        # Taban KÜÇÜK tutuluyor ve alan esneme payıyla büyüyor. Büyük bir
        # taban, altındaki tanı satırını aşağı itip kırpıyordu — üretilen
        # ekran görüntüsüne BAKILARAK bulundu, kodu okuyarak değil.
        self.setMinimumSize(320, 240)

    def goster(self, kare_bgr) -> None:
        self._pixmap = None if kare_bgr is None else pixmap_yap(kare_bgr)
        self.update()

    def kare_var_mi(self) -> bool:
        return self._pixmap is not None

    def paintEvent(self, olay) -> None:  # noqa: N802 — Qt adı
        boya = QPainter(self)
        boya.fillRect(self.rect(), self._arka_plan)
        if self._pixmap is None:
            return
        # Oran KORUNUR: gerilmiş bir kare, operatörün kadraj hakkında
        # vereceği kararı bozar — plaka çarpık görünür.
        olcekli = self._pixmap.scaled(
            self.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation
        )
        boya.drawPixmap(
            (self.width() - olcekli.width()) // 2,
            (self.height() - olcekli.height()) // 2,
            olcekli,
        )


class PlakaCizimi(QWidget):
    """Ölçülen delik konumlarının ölçekli çizimi — onayın görsel yarısı.

    Tabloda sayılar var; burada onların birbirine göre YERİ var. Operatör
    "altı delik iki sıra üç sütun mu" sorusunu tablodan değil buradan
    cevaplar. Yanlış eşleşmiş ya da hayalet bir delik burada hemen göze
    batar, tabloda batmaz.

    SİMETRİ UYARISI ARTIK GÖRÜLÜYOR (Faz 18 PR 5). Uyarı 2026-09-09'dan beri
    yalnız metindi ve metin belirsizliği ANLATIYOR, GÖSTERMİYORDU. Örüntünün
    180° döndürülmüş hâli kesikli çizilince operatör iki kümenin üst üste
    oturduğunu BAKINCA görüyor — ve gölge, uyarıyı üreten kararın kullandığı
    sayıların ta kendisi (`vision/ogretme.yansima_noktalari`).

    TIKLAMA İLE SEÇİM: 20 delikte operatörün baktığı yer tablo değil
    örüntüdür ve "şu iki köşedeki pim" ancak burada gösterilebilir.
    """

    # Tıklamanın bir deliğe sayılacağı azami uzaklık, delik yarıçapının
    # katı olarak. Sınırsız olsaydı boş bir köşeye tıklamak uzaktaki bir
    # deliği seçerdi; çok dar olsaydı küçük çaplı deliklerde operatör
    # birkaç kez denemek zorunda kalırdı.
    _ISABET_KATI = 2.0
    _ASGARI_ISABET_PX = 12.0
    _PAY_PX = 24.0

    # Simetri gölgesi HALE olarak çiziliyor: deliğin çemberinden BÜYÜK.
    #
    # Aynı yarıçapla çizilmişti ve GÖRÜNMÜYORDU (üretilen ekran görüntüsüne
    # bakılarak bulundu). Sebebi uyarının kendisi: örüntü tam simetrikse
    # yansımalar ölçülen deliklerin TAM ÜSTÜNE düşer ve düz çember kesikliyi
    # örter. Yani gösterilmek istenen şey — iki kümenin çakışması — tam da
    # onu görünmez kılıyordu. Hale, çakışmayı örtmek yerine GÖSTERİYOR.
    _GOLGE_KATI = 1.75
    # Etiket çemberin ALTINA, ortalanarak yazılıyor. Sağa yazılınca yatay
    # komşunun çemberine giriyordu (aynı ekran görüntüsünde görüldü);
    # satırlar arası mesafe sütunlar arasından büyük olduğu için alt taraf
    # boş kalıyor.
    _ETIKET_BOSLUGU_PX = 4.0

    secildi = Signal(str)

    def __init__(
        self, renkler: Mapping[str, str], parent: Optional[QWidget] = None
    ) -> None:
        super().__init__(parent)
        self._arka_plan = QColor(str(ayarlar.al(renkler, "arka_plan")))
        self._plaka_kenari = QColor(str(ayarlar.al(renkler, "plaka_kenari")))
        self._delik_rengi = QColor(str(ayarlar.al(renkler, "delik")))
        self._simetri_rengi = QColor(str(ayarlar.al(renkler, "simetri_golgesi")))
        self._secim_rengi = QColor(str(ayarlar.al(renkler, "secim")))
        self._boyut_m: tuple[float, float] = (0.0, 0.0)
        self._delikler: tuple[Any, ...] = ()
        self._yansimalar: tuple[tuple[float, float], ...] = ()
        self._secililer: frozenset = frozenset()
        self._cap_m = 0.0
        self.setMinimumSize(320, 240)

    def goster(
        self, beyan: cekirdek.Beyan, delikler, simetri_uyarisi: bool = False
    ) -> None:
        self._boyut_m = (beyan.boyut_m[0], beyan.boyut_m[1])
        self._cap_m = beyan.cap_m
        self._delikler = tuple(delikler)
        # Yansıma KARARIN kullandığı fonksiyondan geliyor; burada yeniden
        # hesaplansaydı uyarı ile çizim sessizce ayrışabilirdi.
        self._yansimalar = (
            ogretme_mantigi.yansima_noktalari(self._delikler)
            if simetri_uyarisi
            else ()
        )
        self._secililer = frozenset()
        self.update()

    def secimi_bildir(self, adlar) -> None:
        """Tablodan gelen seçimi çizime yansıtır."""
        self._secililer = frozenset(adlar)
        self.update()

    def _yerlesim(self):
        return yerlesim.yerlesim_kur(
            self.width(), self.height(), self._boyut_m, self._PAY_PX
        )

    def _yaricap_px(self, kurulum) -> float:
        return max(3.0, self._cap_m / 2.0 * kurulum.olcek_px_m)

    def mousePressEvent(self, olay) -> None:  # noqa: N802 — Qt adı
        kurulum = self._yerlesim()
        if kurulum is None:
            return
        nokta = olay.position()
        ad = yerlesim.en_yakin_delik(
            kurulum,
            self._delikler,
            nokta.x(),
            nokta.y(),
            max(self._ASGARI_ISABET_PX, self._yaricap_px(kurulum) * self._ISABET_KATI),
        )
        if ad is not None:
            self.secildi.emit(ad)

    def paintEvent(self, olay) -> None:  # noqa: N802 — Qt adı
        boya = QPainter(self)
        boya.setRenderHint(QPainter.Antialiasing)
        boya.fillRect(self.rect(), self._arka_plan)

        kurulum = self._yerlesim()
        if kurulum is None:
            return

        boya.setPen(QPen(self._plaka_kenari, 2))
        boya.drawRect(
            int(kurulum.sol_px), int(kurulum.ust_px),
            int(kurulum.genislik_px), int(kurulum.yukseklik_px),
        )

        yaricap = self._yaricap_px(kurulum)

        # GÖLGE ÖNCE: ölçülen delikler onun üstüne çizilsin, altında kalmasın.
        if self._yansimalar:
            golge_yaricapi = yaricap * self._GOLGE_KATI
            boya.setPen(QPen(self._simetri_rengi, 2, Qt.DashLine))
            for x_m, y_m in self._yansimalar:
                x_px, y_px = yerlesim.noktayi_ekrana(kurulum, x_m, y_m)
                boya.drawEllipse(
                    int(x_px - golge_yaricapi), int(y_px - golge_yaricapi),
                    int(2 * golge_yaricapi), int(2 * golge_yaricapi),
                )
            boya.setPen(QPen(self._simetri_rengi, 1))
            # KIRPILMAK YERİNE KISALTILIYOR. Uzun metin widget'ın sağ
            # kenarından taşıp yarıda kesiliyordu (ekran görüntüsünde
            # görüldü) ve yarım bir açıklama hiç olmamasından kötüdür:
            # operatör eksik cümleyi tamamlamaya çalışır. Uyarının tam
            # metni zaten aşağıdaki `uyari_etiketi`'nde duruyor.
            boya.drawText(
                int(kurulum.sol_px),
                int(kurulum.ust_px + kurulum.yukseklik_px + 20),
                QFontMetrics(boya.font()).elidedText(
                    "kesikli halka: 180° dönmüş örüntü",
                    Qt.ElideRight,
                    int(self.width() - kurulum.sol_px - 4),
                ),
            )

        olculer = QFontMetrics(boya.font())
        for delik in self._delikler:
            secili = delik.ad in self._secililer
            boya.setPen(
                QPen(self._secim_rengi, 3) if secili else QPen(self._delik_rengi, 2)
            )
            x_px, y_px = yerlesim.noktayi_ekrana(
                kurulum, delik.merkez_xy_parcada_m[0], delik.merkez_xy_parcada_m[1]
            )
            boya.drawEllipse(
                int(x_px - yaricap), int(y_px - yaricap),
                int(2 * yaricap), int(2 * yaricap),
            )
            # Etiket ALTTA ve ORTALANMIŞ: sağa yazılınca yatay komşunun
            # çemberine giriyordu.
            genislik = olculer.horizontalAdvance(delik.ad)
            boya.drawText(
                int(x_px - genislik / 2.0),
                int(
                    y_px
                    + yaricap * self._GOLGE_KATI
                    + self._ETIKET_BOSLUGU_PX
                    + olculer.ascent()
                ),
                delik.ad,
            )


class OgretmePenceresi(QWidget):
    """Beyan -> ölçüm -> onay -> kayıt. Üç sayfa, tek pencere.

    Tek başına pencere olarak da, operatör ekranına sayfa olarak da çalışır
    (`arayuz/ogretme_sayfasi.py`). Gömülünce dışarıya iki şey söyler:
    kol/kamera ile iş yapıyorum mu (`mesgul_degisti`) ve yeni bir tarif
    yazdım (`kaydedildi`). Kapanış temizliği `kapat()`tadır; pencere kapanınca
    da gömülü sayfa kapanınca da aynı yol koşar.
    """

    mesgul_degisti = Signal(bool)
    kaydedildi = Signal(object)  # yazılan tarifin yolu (Path)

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
        self._mesgul = False
        self.yazilan_yol: Optional[Path] = None
        # §2 madde 8'in kapanış ölçümü için: pencerenin açıldığı an.
        # Ölçülen şey operatörün EKRANDA geçirdiği süredir; kumpasla
        # ölçme süresi buna DAHİL DEĞİLDİR ve asıl darboğaz odur.
        self._acilis_s = time.monotonic()

        self.setWindowTitle("Parça öğretme")
        self.setMinimumSize(880, 620)
        self._renkler = ayarlar.al(hucre_cfg, "operator.ogretme.renkler")
        self._son_onizleme: Optional[Any] = None

        self._sayfalar = QStackedWidget()
        self._sayfalar.addWidget(self._beyan_sayfasi())
        self._sayfalar.addWidget(self._olcum_sayfasi())
        self._sayfalar.addWidget(self._onay_sayfasi())
        self._sayfalar.addWidget(self._onizleme_sayfasi())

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
        # ÜZERİNE YAZMA, KAYDETTEN ÖNCE SÖYLENİYOR. Yanlış seçimi ÖNLEME
        # yarısı bu: operatör ölçümü koşup onay ekranına geldikten sonra
        # "bu ad zaten var" demek, on dakikayı harcadıktan sonra ad
        # değiştirmek demektir. Hata DEĞİL bir not — ad meşru olarak
        # yeniden öğretiliyor olabilir.
        self._ad_notu = QLabel("")
        self._ad_notu.setObjectName("aciklama")
        self._ad_notu.setWordWrap(True)
        kimlik_duzen.addRow("", self._ad_notu)
        self._kutular[form.AD].textChanged.connect(self._ad_notunu_guncelle)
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

        dugmeler = QHBoxLayout()
        self.onizle_dugmesi = QPushButton("Önizle")
        self.onizle_dugmesi.clicked.connect(self.onizlemeyi_baslat)
        dugmeler.addWidget(self.onizle_dugmesi)
        self.olc_dugmesi = QPushButton("Ölç")
        self.olc_dugmesi.setObjectName("birincil")
        self.olc_dugmesi.clicked.connect(self.olcumu_baslat)
        dugmeler.addWidget(self.olc_dugmesi)
        duzen.addLayout(dugmeler)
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

        # TEK DÜĞME, İKİ KADEME (Faz 18 PR 5). Basıldığında önce YUMUŞAK
        # durdurma denenir: kol hareket yoklama döngüsünün içinde durur ve
        # bağlantı YAŞAR (yetenek/bekleme.py). Cevapsız kalırsa işçi süreci
        # zorla sonlandırır. Operatöre iki düğme vermek, ona kendi
        # bilemeyeceği bir soruyu sormak olurdu — kolun o anda kamera
        # render'ının mı hareketin mi ortasında olduğunu bilemez.
        self.durdur_dugmesi = QPushButton("Durdur")
        self.durdur_dugmesi.clicked.connect(self.olcumu_durdur)
        duzen.addWidget(self.durdur_dugmesi)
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
        self._cizim = PlakaCizimi(self._renkler)
        self._cizim.secildi.connect(self._cizimden_secildi)
        orta.addWidget(self._cizim, 0, 0)

        sag = QVBoxLayout()
        sag.addLayout(self._toplu_tip_satiri())

        self.tablo = QTableWidget(0, 6)
        self.tablo.setHorizontalHeaderLabels(
            ["Delik", "X (mm)", "Y (mm)", "Görülme", "Saçılma (mm)", "Tip"]
        )
        self.tablo.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.tablo.verticalHeader().setVisible(False)
        self.tablo.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.tablo.itemSelectionChanged.connect(self._secimi_cizime_yansit)
        sag.addWidget(self.tablo, 1)

        orta.addLayout(sag, 0, 1)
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
        # İKİNCİ DÜĞME, ANLAM DEĞİŞTİREN BİR DÜĞME DEĞİL. "Kaydet" iki kez
        # basılınca yazsaydı, üst üste tıklama üzerine yazmayı kazayla
        # onaylardı. Ayrı düğme belirmek zorunda kalıyor ve normalde gizli.
        #
        # QMessageBox kullanılmadı: depoda hiç modal diyalog yok ve sayfa
        # durumu olarak kurmak pencere açmadan sınanabiliyor.
        self.uzerine_yaz_dugmesi = QPushButton("Üzerine yaz")
        self.uzerine_yaz_dugmesi.setObjectName("uyari")
        self.uzerine_yaz_dugmesi.clicked.connect(self._uzerine_yaz)
        self.uzerine_yaz_dugmesi.setVisible(False)
        dugmeler.addWidget(self.uzerine_yaz_dugmesi)
        self.kaydet_dugmesi = QPushButton("Kaydet")
        self.kaydet_dugmesi.setObjectName("birincil")
        self.kaydet_dugmesi.clicked.connect(self.kaydet)
        dugmeler.addWidget(self.kaydet_dugmesi)
        duzen.addLayout(dugmeler)
        return sayfa

    def _toplu_tip_satiri(self) -> QHBoxLayout:
        """"Hepsine uygula" + "Seçili satırlara uygula".

        Altı delikte satır başına bir açılır liste yönetilebilir; yirmi
        delikte değil. Tek tek düzeltme DURUYOR — toplu atama onun yerine
        geçmiyor, önüne geçiyor.
        """
        satir = QHBoxLayout()
        satir.addWidget(QLabel("Tip:"))
        self._toplu_tip = QComboBox()
        self._toplu_tip.addItems(self._tip_sirasi)
        self._toplu_tip.setCurrentText(self._varsayilan)
        satir.addWidget(self._toplu_tip)

        self.hepsine_uygula_dugmesi = QPushButton("Hepsine uygula")
        self.hepsine_uygula_dugmesi.clicked.connect(self.hepsine_uygula)
        satir.addWidget(self.hepsine_uygula_dugmesi)

        self.secilene_uygula_dugmesi = QPushButton("Seçili satırlara uygula")
        self.secilene_uygula_dugmesi.clicked.connect(self.secilene_uygula)
        satir.addWidget(self.secilene_uygula_dugmesi)
        satir.addStretch(1)
        return satir

    def hepsine_uygula(self) -> None:
        self._tipi_uygula(self._tip_kutulari.keys())

    def secilene_uygula(self) -> None:
        """Seçim yoksa HİÇBİR ŞEY yapmaz.

        Boş seçimi "hepsi" saymak, operatörün bir deliği seçmeyi unuttuğu
        anda bütün tabloyu sessizce değiştirirdi ve bunu ancak kol yanlış
        deliğe gittiğinde fark ederdi.
        """
        self._tipi_uygula(self._secili_delikler())

    def _tipi_uygula(self, adlar) -> None:
        tip = self._toplu_tip.currentText()
        for ad in adlar:
            kutu = self._tip_kutulari.get(ad)
            if kutu is not None:
                kutu.setCurrentText(tip)

    def _secili_delikler(self) -> list[str]:
        adlar = []
        for satir in sorted({secim.row() for secim in self.tablo.selectedIndexes()}):
            hucre = self.tablo.item(satir, 0)
            if hucre is not None:
                adlar.append(hucre.text())
        return adlar

    def _secimi_cizime_yansit(self) -> None:
        self._cizim.secimi_bildir(self._secili_delikler())

    def _cizimden_secildi(self, ad: str) -> None:
        """Çizimdeki deliğe tıklandı: tablonun o satırı seçilir.

        Tek yönlü değil ÇİFT yönlü bağ: tablodan seçmek çizimi
        işaretliyor, çizimden seçmek tabloyu. Operatörün baktığı yer
        20 delikte örüntüdür ve "şu köşedeki pim" ancak orada gösterilir.
        """
        for satir in range(self.tablo.rowCount()):
            hucre = self.tablo.item(satir, 0)
            if hucre is not None and hucre.text() == ad:
                self.tablo.selectRow(satir)
                self.tablo.scrollToItem(hucre)
                return

    # --- sayfa 4: önizleme ------------------------------------------------

    def _onizleme_sayfasi(self) -> QWidget:
        """Kameranın gördüğü kare + tanı satırı. Hata kipi de burada.

        Başarısızlık AYRI bir sayfa değil, bu sayfanın bir kipi: operatörün
        sorduğu soru ikisinde de aynı — "sistem ne gördü". Ayrı sayfa,
        aynı görüntüyü iki yerde göstermek olurdu.
        """
        sayfa = QWidget()
        duzen = QVBoxLayout(sayfa)
        duzen.setContentsMargins(28, 24, 28, 24)
        duzen.setSpacing(12)

        baslik = QLabel("Kameranın gördüğü")
        baslik.setObjectName("baslik")
        duzen.addWidget(baslik)

        self._onizleme_durumu = QLabel("")
        self._onizleme_durumu.setWordWrap(True)
        # YERİ GARANTİ EDİLİYOR — tanı etiketiyle aynı sebep, aynı çözüm.
        # Sarmalı bir QLabel'in yüksekliği genişliğine bağlıdır ve düzen onu
        # esneyen kare alanının lehine sıkıştırıyor. PR 4'te tanı satırı
        # böyle kırpılmıştı; PR 5 çapraz kontrol cümlesini eklediğinde bu
        # etiket iki satıra çıktı ve AYNI KUSUR burada tekrarlandı — yine
        # üretilen ekran görüntüsüne BAKILARAK bulundu, kod okunarak değil.
        #
        # Dört satır: "Plaka BULUNAMADI — ... kontur 120x80 mm." bir satır,
        # ondalık kayması cümlesi bu genişlikte iki-üç satır sarıyor.
        # Sayı sabit değil, yazı tipinin satır aralığından türetiliyor
        # (docs/CODING_RULES.md piksel sabiti yasaklıyor ve haklı).
        self._onizleme_durumu.setMinimumHeight(
            QFontMetrics(self._onizleme_durumu.font()).lineSpacing() * 4
        )
        self._onizleme_durumu.setAlignment(Qt.AlignTop)
        duzen.addWidget(self._onizleme_durumu)

        self._kare_gorunumu = KareGorunumu(self._renkler)
        duzen.addWidget(self._kare_gorunumu, 1)

        self._tani_etiketi = QLabel("")
        self._tani_etiketi.setObjectName("aciklama")
        self._tani_etiketi.setWordWrap(True)
        # İKİ SATIRLIK YERİ GARANTİ EDİLİYOR. Sarmalı bir QLabel'in
        # yüksekliği genişliğine bağlıdır; düzen onu esneyen kare alanının
        # lehine sıkıştırıp ALT SATIRI KIRPIYORDU (üretilen ekran
        # görüntüsüne bakılarak bulundu). Sayı sabit değil, yazı tipinin
        # satır aralığından türetiliyor — docs/CODING_RULES.md piksel sabiti
        # yasaklıyor ve haklı: yazı tipi değişince kırpma geri gelirdi.
        _satir_araligi = QFontMetrics(self._tani_etiketi.font()).lineSpacing()
        self._tani_etiketi.setMinimumHeight(_satir_araligi * 3)
        duzen.addWidget(self._tani_etiketi)

        dugmeler = QHBoxLayout()
        self.onizleme_geri_dugmesi = QPushButton("Beyana dön")
        self.onizleme_geri_dugmesi.clicked.connect(
            lambda: self._sayfalar.setCurrentIndex(SAYFA_BEYAN)
        )
        dugmeler.addWidget(self.onizleme_geri_dugmesi)
        self.yeniden_onizle_dugmesi = QPushButton("Yeniden önizle")
        self.yeniden_onizle_dugmesi.clicked.connect(self.onizlemeyi_baslat)
        dugmeler.addWidget(self.yeniden_onizle_dugmesi)
        dugmeler.addStretch(1)
        self.onizlemeden_olc_dugmesi = QPushButton("Ölç")
        self.onizlemeden_olc_dugmesi.setObjectName("birincil")
        self.onizlemeden_olc_dugmesi.clicked.connect(self.olcumu_baslat)
        dugmeler.addWidget(self.onizlemeden_olc_dugmesi)
        duzen.addLayout(dugmeler)
        return sayfa

    # --- akış -------------------------------------------------------------

    def _ad_notunu_guncelle(self, ad: str) -> None:
        """Ad kutusu değiştikçe o adda bir tarif olup olmadığını söyler."""
        self._ad_notu.setText(self._ad_notu_metni(ad.strip()))

    @staticmethod
    def _ad_notu_metni(ad: str) -> str:
        """Karar çekirdekten (`tarif_durumu`), cümle burada.

        Elle yazılmış dosya AYRI söyleniyor çünkü kaybedilen şey farklı:
        `config/parts/plaka.yaml` senaryonun referansı ve içinde öğretmenin
        ÜRETMEDİĞİ bir `simulasyon` bölümü var.
        """
        if not ad:
            return ""
        try:
            yol = cekirdek.cikti_yolu(ad)
        except cekirdek.GecersizAdHatasi:
            # Operatör YAZARKEN çağrılıyor, yani ad yarım olabilir
            # ("plaka/" gibi). Çekirdek artık adı doğruluyor (Faz 18 PR 6e)
            # ve burada patlamak, geçerli bir uyarı yerine çöken bir pencere
            # üretirdi. Mesaj formunkiyle AYNI sabitten geliyor: aynı kural
            # iki farklı cümleyle anlatılmamalı.
            return f"'{ad}' dosya adı olamaz — {form.HATA_AD_BICIMI}."
        durum = cekirdek.tarif_durumu(yol)
        if durum == cekirdek.TARIF_OGRETILMIS:
            return (
                f"'{ad}' zaten öğretilmiş — kaydederken onay istenecek, "
                "eski hâli yedeklenecek."
            )
        if durum == cekirdek.TARIF_ELLE_YAZILMIS:
            return (
                f"DİKKAT: '{ad}' ELLE YAZILMIŞ bir tarif. Öğretmenin "
                "üretmediği bölümler (ör. 'simulasyon') içerebilir ve "
                "üzerine yazılırsa o bölümler kaybolur."
            )
        return ""

    def _beyani_oku(self) -> Optional[cekirdek.Beyan]:
        """Formu doğrular. Geçersizse hataları gösterir ve None döner.

        Doğrulamanın kolu hareket ettirmeden ÖNCE olması şart: kol yedi
        saniye gezip döndükten sonra "plaka boyu boş bırakılmış" demek,
        operatörün zamanını harcamanın yanında hatayı ölçüme bağlı
        sanmasına yol açar. Önizleme de aynı kapıdan geçiyor — o da kolu
        hareket ettiriyor.
        """
        beyan, hatalar = form.beyani_kur(
            {anahtar: kutu.text() for anahtar, kutu in self._kutular.items()},
            self._tipler,
            self._varsayilan_tip.currentText(),
            self._yaw_biliniyor.isChecked(),
        )
        self._hatalari_goster(hatalar)
        return beyan

    def mesgul_mu(self) -> bool:
        """Önizleme ya da ölçüm sürüyor: kol hareket ediyor, bağlantı bende."""
        return self._mesgul

    def _mesgul_ayarla(self, deger: bool) -> None:
        if deger != self._mesgul:
            self._mesgul = deger
            self.mesgul_degisti.emit(deger)

    def _isciyi_al(self) -> OlcumIscisi:
        """Koşan işçiyi verir, yoksa yenisini kurar.

        İşçi UZUN ÖMÜRLÜDÜR ve bu yüzden yeniden kullanılıyor: kurulum
        bedeli (kol bağlanması + URDF + kamera + sahne) bir kez ödenmeli.
        Operatör beyanı düzeltip tekrar tekrar önizleyecek; asıl kullanım
        kalıbı bu.

        İptalden sonra işçi ölmüş olur (süreç `terminate()` edildi) ve
        burada yenisi doğar. Bedeli açık: o istek kurulumu yeniden öder.
        """
        if self._isci is not None and self._isci.isRunning():
            return self._isci

        isci = OlcumIscisi(
            self._robot_cfg, self._hucre_cfg, self._vision_cfg, self
        )
        isci.ilerledi.connect(self._ilerlemeyi_goster)
        isci.tamamlandi.connect(self.sonucu_goster)
        isci.basarisiz.connect(self._hatayi_goster)
        isci.onizleme_hazir.connect(self.onizlemeyi_goster)
        isci.start()
        self._isci = isci
        return isci

    def onizlemeyi_baslat(self) -> bool:
        """Tek kare önizleme ister. Form geçersizse KOLU HAREKET ETTİRMEZ."""
        beyan = self._beyani_oku()
        if beyan is None:
            return False

        self._beyan = beyan
        self._onizleme_durumu.setText("Kare alınıyor — kol tarama pozuna gidiyor…")
        self._tani_etiketi.setText("")
        self._sayfalar.setCurrentIndex(SAYFA_ONIZLEME)
        self._mesgul_ayarla(True)
        self._isciyi_al().onizle(beyan)
        return True

    def olcumu_baslat(self) -> bool:
        """Formu doğrular ve ölçümü başlatır. Geçersizse HİÇ başlatmaz."""
        beyan = self._beyani_oku()
        if beyan is None:
            # Önizleme sayfasından basıldıysa operatör hatayı formda
            # görmeli; orada kalmak onu görünmez kılardı.
            self._sayfalar.setCurrentIndex(SAYFA_BEYAN)
            return False

        self._beyan = beyan
        self.durdur_dugmesi.setEnabled(True)
        self._ilerleme_etiketi.setText("Kol tarama pozuna gidiyor…")
        self._sayfalar.setCurrentIndex(SAYFA_OLCUM)
        self._mesgul_ayarla(True)
        self._isciyi_al().olc(beyan)
        return True

    def olcumu_durdur(self) -> None:
        """Operatörün "Durdur"u. Dosya YAZILMAZ, sayfa DEĞİŞMEZ.

        Sayfanın burada değişmemesi bilinçli: yumuşak durdurma kolun
        durmasını bekliyor ve cevap çocuktan `operator_durdurdu` sonucu
        olarak geliyor. Hemen Beyan sayfasına dönmek, kol hâlâ hareket
        ediyorken operatöre "bitti" demek olurdu — oysa asıl bilmek
        istediği şey kolun durup durmadığı.

        Düğme kapatılıyor ki ikinci basış bir şey yapmasın: kademeyi
        sistem yönetiyor (arayuz/isci.py), üst üste basmak onu hızlandırmaz.
        """
        if self._isci is None:
            return
        self._sonuc = None
        self.durdur_dugmesi.setEnabled(False)
        self._ilerleme_etiketi.setText("Durduruluyor — kol güvenli şekilde duruyor…")
        self._isci.durdur()

    # --- önizleme sunumu --------------------------------------------------

    def onizlemeyi_goster(self, onizleme: Any) -> None:
        """Gelen kareyi ve tanı satırını sayfaya yazar."""
        self._mesgul_ayarla(False)
        self._son_onizleme = onizleme
        self._kare_gorunumu.goster(onizleme.kare_cizilmis_bgr)
        self._onizleme_durumu.setText(self._onizleme_metni(onizleme))
        self._tani_etiketi.setText(self._tani_metni(onizleme))
        self._sayfalar.setCurrentIndex(SAYFA_ONIZLEME)

    @staticmethod
    def _onizleme_metni(onizleme: Any) -> str:
        """Plakanın bulunup bulunmadığı, ve bulunmadıysa NEDEN.

        Bu iki cümle PR 4'ün varlık sebebi. Bugüne kadar ekranda yalnız
        "plaka_yok" yazıyordu ve `arayuz/form.py:17-19`'un dediği gibi
        *"sebebi operatöre hiç anlatılmaz."*
        """
        if onizleme.plaka_bulundu:
            return (
                f"Plaka bulundu · {onizleme.delik_adayi} delik adayı "
                f"({onizleme.poz_adi})"
            )

        kenarlar = onizleme.en_buyuk_aday_kenarlari_m
        if kenarlar is None:
            return (
                "Plaka BULUNAMADI — kadrajda plakaya benzer bir kontur hiç yok. "
                "Parça görüş alanında mı, ışık yeterli mi?"
            )

        bulunan = (
            "Plaka BULUNAMADI — bulduğum en büyük kontur "
            f"{kenarlar[0] * 1000.0:.0f}x{kenarlar[1] * 1000.0:.0f} mm."
        )
        # ÇAPRAZ KONTROL KARARI ÇEKİRDEKTEN GELİYOR (Faz 18 PR 5); burası
        # yalnız cümleye çeviriyor. `arayuz/form.py:16-19` bu boşluğu
        # kendisi yazmıştı: 0.12 yerine 12 yazılırsa "sebebi operatöre hiç
        # anlatılmaz."
        uyari = onizleme.boyut_uyarisi
        if uyari is None:
            return f"{bulunan} Beyan ettiğiniz plaka boyu bununla uyuşuyor mu?"

        if uyari.durum == cekirdek.BOYUT_ONDALIK_KAYMASI:
            # `oran` = ölçülen / beyan. 10 ise operatör ondalığı SOLA
            # kaydırmış (120 yerine 12), 0.1 ise sağa (12 yerine 120).
            yon = "küçüğü" if uyari.oran >= 1.0 else "büyüğü"
            return (
                f"{bulunan}\nONDALIK KAYMASI — beyan ettiğiniz ölçü "
                f"{uyari.beyan_mm[0]:.0f}x{uyari.beyan_mm[1]:.0f} mm, "
                f"yani bulduğumun tam on katı {yon}. Ölçüleri MİLİMETRE "
                "girdiğinizden emin misiniz?"
            )

        if uyari.durum == cekirdek.BOYUT_UYUYOR:
            return (
                f"{bulunan}\nBeyan ettiğiniz ölçü bununla UYUŞUYOR — sorun "
                "ölçüde değil. Parça kadraja tam giriyor mu, ışık yeterli mi, "
                "plaka düz mü duruyor?"
            )

        return (
            f"{bulunan}\nBeyan ettiğiniz ölçü "
            f"{uyari.beyan_mm[0]:.0f}x{uyari.beyan_mm[1]:.0f} mm — uyuşmuyor. "
            "Masadaki parça beyan ettiğiniz parça mı?"
        )

    @staticmethod
    def _tani_metni(onizleme: Any) -> str:
        """Tanı satırı — EKRANDA MİLİMETRE VE YÜZDE (arayuz/form.py:9).

        EŞİK YOK, RENK DEĞİŞİMİ YOK, UYARI YOK. "Doygunluk çok yüksek"
        diyen bir eşik seçmek ölçülmemiş bir kalite yargısıdır ve
        dedektörün doygunlukta ne yapacağı ayrı bir işin konusudur
        (PR 3). PR 4 sayıyı nötr gösterir, yanına ne anlama geldiğini
        yazar.
        """
        if onizleme.yuzey_parlakligi is None:
            return "tanı yok: bu dedektör teşhis sayısı üretmiyor"

        return (
            f"yüzey parlaklığı {onizleme.yuzey_parlakligi:.0f}  ·  "
            f"doygunluk %{onizleme.doygunluk_orani * 100.0:.1f}  ·  "
            f"ölçek {onizleme.olcek_m * 1000.0:.3f} mm/piksel\n"
            "doygunluk: plakanın parlak kısmı kırpılıyorsa bu sayı büyür"
        )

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

    def _hatayi_goster(self, mesaj: str, onizleme: Any = None) -> None:
        """Süreçten gelen HATA mesajını gösterir (bir arıza ya da iptal)."""
        self._basarisizligi_goster(f"Ölçüm yapılamadı: {mesaj}", onizleme)

    def _basarisizligi_goster(self, baslik: str, onizleme: Any = None) -> None:
        """Başarısızlığı gösterir — ve varsa SON KAREYİ de.

        İKİ AYRI YOLUN TEK SUNUMU: süreçten gelen hata (`MESAJ_HATA`) ile
        çekirdekten gelen deliksiz ret (`plaka_yok`, `operator_durdurdu`)
        operatör açısından aynı şeydir — "olmadı, neden". İki ayrı ekran,
        aynı soruya iki farklı cevap vermek olurdu.

        Eskiden burada yalnız bir metin vardı ve Beyan sayfasına
        dönülüyordu: operatör "plaka_yok" okuyup kadraj mı ışık mı beyan mı
        yanlış bilemeden yedi saniyelik ölçümü yeniden koşuyordu. Kare
        varsa artık önizleme sayfasında duruyor.

        KARE YOKSA BEYANA DÖNÜLÜYOR: iptal ve "süreç öldü" yollarında
        ortada gösterilecek bir görüntü yok ve boş bir kare alanı
        "kamera bir şey görmüyor" diye okunurdu.
        """
        self._mesgul_ayarla(False)
        self._form_hatasi.setText(baslik)
        if onizleme is None:
            self._sayfalar.setCurrentIndex(SAYFA_BEYAN)
            return

        self._son_onizleme = onizleme
        self._kare_gorunumu.goster(onizleme.kare_cizilmis_bgr)
        self._onizleme_durumu.setText(
            f"{baslik}\n{self._onizleme_metni(onizleme)}"
        )
        self._tani_etiketi.setText(self._tani_metni(onizleme))
        self._sayfalar.setCurrentIndex(SAYFA_ONIZLEME)

    def sonucu_goster(
        self, sonuc: cekirdek.OlcumSonucu, onizleme: Any = None
    ) -> None:
        """Onay sayfasını doldurur ve Kaydet düğmesinin kaderini belirler.

        DELİKSİZ BİR RET ONAY SAYFASINA GİTMEZ. `plaka_yok`,
        `yaw_aralik_disi` ve `operator_durdurdu` ölçüm hiç delik üretmeden
        döner; onay sayfası o durumda BOŞ BİR TABLO ve BOŞ BİR ÇİZİM
        gösteriyordu — operatörün okuyabileceği tek şey kenardaki uyarı
        satırıydı ve ekranın geri kalanı bozuk görünüyordu. Bakılacak yer
        tabloda değil KAREDE; ölçümün son karesi orada duruyor.

        Delikleri OLAN bir ret (ör. `sacilma_buyuk`) onay sayfasında kalır:
        orada gerçekten bakılacak sayılar var.
        """
        self._mesgul_ayarla(False)
        if not sonuc.kabul and not sonuc.delikler:
            self._sonuc = None
            self._basarisizligi_goster(
                _SEBEP_METINLERI.get(sonuc.sebep, f"Ölçüm yapılamadı: {sonuc.sebep}"),
                onizleme,
            )
            return

        if onizleme is not None:
            # Ölçümün son karesi saklanıyor: onay ekranında bir şey tuhaf
            # görünürse operatörün bakacağı yer burası.
            self._son_onizleme = onizleme
            self._kare_gorunumu.goster(onizleme.kare_cizilmis_bgr)
            self._onizleme_durumu.setText(self._onizleme_metni(onizleme))
            self._tani_etiketi.setText(self._tani_metni(onizleme))

        self._sonuc = sonuc
        self._sayfalar.setCurrentIndex(SAYFA_ONAY)
        self._tabloyu_doldur(sonuc)
        if self._beyan is not None:
            self._cizim.goster(
                self._beyan, sonuc.delikler, sonuc.simetri_uyarisi
            )

        # Kabul edilmeyen ölçüm KAYDEDİLEMEZ. Kötü bir öğretme dosyaya
        # yazılırsa sonraki bütün koşuların referansı olur ve kimse ona
        # şüpheyle bakmaz (yetenek/ogretme.py).
        self.kaydet_dugmesi.setEnabled(sonuc.kabul)
        # Onay ekranı her yeni sonuçta temiz başlar: bir önceki ölçümde
        # beliren "Üzerine yaz" düğmesi burada kalsaydı operatör onu şu anki
        # sonucun onayı sanabilirdi.
        self.uzerine_yaz_dugmesi.setVisible(False)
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
        """Onaylanan tarifi `config/parts/<ad>.yaml` altına yazar.

        VAR OLAN DOSYAYI İLK TIKLAMADA YAZMAZ. Koruma çekirdekte
        (`yetenek/ogretme.yaz` izinsiz yazmıyor); burası o izni operatörden
        alan yer. Referans bir tarifi kaybetmek geri alınamaz, ve bu ekran
        2026-09-24'e kadar onu sessizce siliyordu.
        """
        if self._sonuc is None or self._beyan is None or not self._sonuc.kabul:
            return None

        durum = cekirdek.tarif_durumu(cekirdek.cikti_yolu(self._beyan.ad))
        if durum != cekirdek.TARIF_YOK:
            self.uyari_etiketi.setText(self._uzerine_yazma_metni(self._beyan.ad, durum))
            self.uzerine_yaz_dugmesi.setVisible(True)
            return None
        return self._yaz(uzerine_yaz=False)

    def _uzerine_yaz(self) -> Optional[Path]:
        """Operatör onayladı: eski hâl yedeklenir, üstüne yazılır."""
        return self._yaz(uzerine_yaz=True)

    @staticmethod
    def _uzerine_yazma_metni(ad: str, durum: str) -> str:
        yol = cekirdek.cikti_yolu(ad)
        if durum == cekirdek.TARIF_ELLE_YAZILMIS:
            return (
                f"DİKKAT — {yol} ELLE YAZILMIŞ bir tarif ve öğretmenin "
                "üretmediği bölümler (ör. 'simulasyon') içerebilir; üzerine "
                "yazılırsa o bölümler KAYBOLUR. Devam ederseniz eski hâli "
                f"{cekirdek.yedek_yolu(yol).name} olarak saklanacak."
            )
        return (
            f"{yol} zaten var ve üzerine yazılacak. Eski hâli "
            f"{cekirdek.yedek_yolu(yol).name} olarak saklanacak."
        )

    def _yaz(self, uzerine_yaz: bool) -> Optional[Path]:
        if self._sonuc is None or self._beyan is None or not self._sonuc.kabul:
            return None
        beyan = form.tipleri_ata(
            self._beyan,
            {ad: kutu.currentText() for ad, kutu in self._tip_kutulari.items()},
        )
        tarif = cekirdek.tarife_cevir(beyan, self._sonuc)
        try:
            yol = cekirdek.yaz(
                cekirdek.cikti_yolu(beyan.ad),
                tarif,
                self._sonuc.ogretme,
                uzerine_yaz=uzerine_yaz,
            )
        except (cekirdek.UzerineYazmaHatasi, OSError) as hata:
            # Dosya iki tıklama arasında belirmiş ya da disk yazılamıyor.
            # Sessiz kalınsaydı operatör kaydettiğini sanırdı.
            loglama.hata(
                _kayitci, "ogretme_arayuz_yazamadi",
                ad=beyan.ad, mesaj=f"{type(hata).__name__}: {hata}",
            )
            self.uyari_etiketi.setText(f"Kaydedilemedi: {hata}")
            return None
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
        yedek = cekirdek.yedek_yolu(yol)
        self.uyari_etiketi.setText(
            f"Kaydedildi: {yol}"
            + (f"\nEski hâli: {yedek}" if uzerine_yaz else "")
        )
        self.kaydet_dugmesi.setEnabled(False)
        self.uzerine_yaz_dugmesi.setVisible(False)
        self.kaydedildi.emit(yol)
        return yol

    def bastan_basla(self) -> None:
        self._sonuc = None
        self.yazilan_yol = None
        self.uzerine_yaz_dugmesi.setVisible(False)
        self._sayfalar.setCurrentIndex(SAYFA_BEYAN)

    def sayfa(self) -> int:
        return self._sayfalar.currentIndex()

    def closeEvent(self, olay) -> None:  # noqa: N802 — Qt adı
        self.kapat()
        super().closeEvent(olay)

    def kapat(self) -> None:
        """Ölçüm sürecini düzgün kapatır; pencere kapanırken ya da gömülü
        sayfa denetime yol verirken çağrılır.

        Pencere ölçüm sürerken kapatılırsa süreç arkada KALMAZ.

        Ölçüm süreci `daemon` olduğu için ana süreçle birlikte ölür, ama
        kolun bağlantısı düzgün kapansın diye açıkça kapatılır ve beklenir.
        Aksi hâlde kapanış anında yarım kalmış bir PyBullet bağlantısı ve
        çalışan bir QThread kalır (Qt bunu 'Destroyed while thread is still
        running' diye bildirir).

        ÖNCE `kapat()`, SONRA gerekirse `iptal_et()`. İkisi farklı şeyler:
        `kapat()` istek kuyruğuna KAPAN koyar, çocuk bağlam yöneticisinden
        çıkar ve kol/kamera bağlantısını KENDİ kapatır — gerçek hücrede
        kolun enerjili bırakılmaması demek budur. `terminate()` bunu
        yapmaz, süreci olduğu yerde keser. Zorla öldürme yalnız çocuk
        zamanında çıkmazsa devreye giriyor.
        """
        if self._isci is not None and self._isci.isRunning():
            self._isci.kapat()
            if not self._isci.wait(3000):
                self._isci.iptal_et()
                self._isci.wait(1000)
        self._isci = None
        self._mesgul_ayarla(False)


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
/* Geri alınamaz bir işlemin düğmesi birincil MAVİ olamaz: mavi bu ekranda
   "istenen yol" demek. Sarı çerçeve, uyarı etiketinin rengiyle aynı. */
QPushButton#uyari { border-color: #ffcc66; color: #ffcc66; }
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
