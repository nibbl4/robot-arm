"""Öğretme penceresi — operatörün terminale hiç dokunmadığı yer.

PROJE.md §2 madde 8: *"programcılık bilmeyen bir operatör 10 dakikada yeni
parçayı sisteme tanıtabilmeli."* Ölçülen ise §10'da yazılı:
*"12 bayraklı komut satırı yazmayı bilen biri tanıtır."* Bu dosya o farkı
kapatır.

Faz 17 kapsamının dört maddesi, ekranın sayfalarına birebir düşer:

    1. tarifin ekrandan girilmesi          -> Beyan sayfası
    2. ölçülen delik konumlarının onayı    -> Onay sayfası
    3. config/parts/ altına yazılması      -> Kaydet düğmesi
    4. panelden tek tuşla açılması         -> app/teach_ui.py (Adım 4)

Faz 18 PR 4 dördüncü sayfayı ekledi: **Önizleme.** Operatör ölçümü
başlatmadan kameranın ne gördüğünü görür, ve ölçüm düştüğünde son kare
orada kalır. Kapattığı boşluk `ui/form.py:17-19`'da yazılıydı: plaka
boyu 0.12 yerine 12 yazılırsa dedektör "plaka bulunamadı" der ve *"sebebi
operatöre hiç anlatılmaz."*

**Qt YALNIZ `ui/` ALTINDADIR.** `app/panel.py:15`'in cv2 için koyduğu
kuralın aynısı: yetenek katmanı sunum bilmez. Karar veren mantık
`ui/form.py`'de saf durur ve testleri pencere açmadan koşar.

**cv2 BURAYA GİRMEZ — VE KAMERA GÖRÜNTÜSÜ EKLENDİKTEN SONRA DA GİRMEDİ.**
Bu dosya 2026-09-09'dan beri "kamera görüntüsü ileride eklenirse yeri
burası değil, ayrı bir karardır" diyordu. Karar 2026-09-23'te verildi:

  - Görüntü AYRI SAYFADA duruyor. Onay sayfası hâlâ fotoğrafı değil
    ÖLÇÜLEN GEOMETRİYİ çiziyor, çünkü operatörün onayladığı şey fotoğraf
    değil tarife YAZILACAK sayılardır ve perspektif bozması araya
    girmemeli. İki sayfa iki farklı soruya bakıyor: önizleme "kamera ne
    görüyor", onay "tarife ne yazılacak".
  - Tespitler kareye ÇOCUK SÜREÇTE çiziliyor (ui/measurement_process.py),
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

from common import log, settings
from skills import teaching as core
from ui import form, placement
from ui.worker import MeasurementWorker
from vision import teaching as teaching_logic

_logger = logging.getLogger("ui.teaching")

PAGE_DECLARATION = 0
PAGE_MEASUREMENT = 1
PAGE_APPROVAL = 2
# Önizleme sayfası (Faz 18 PR 4). Beyan sayfasına gömülü bir panel DEĞİL:
# o sayfa zaten üç grup ve dokuz alanla dolu, 640x480'lik bir kare oraya
# ya incelenemeyecek kadar küçülerek sığar ya pencereyi büyütür. Asıl
# gerekçe ikinci: BAŞARISIZLIK KARESİ DE BU SAYFADA gösteriliyor ve
# düzenlenebilir alanların yanında duran bir görüntü, operatöre o karenin
# şu anki beyana mı bir öncekine mi ait olduğunu söyleyemezdi.
PAGE_PREVIEW = 3

# Ekranda görünen sebep metinleri. Sebep SABİTLERİ yetenek katmanının
# sözleşmesidir (vision/teaching.py SEBEP_*); cümleye çevirmek sunumun işidir
# — `skills/gate.py`'nin "soru metni burada üretilmez" kuralının aynısı.
_REASON_TEXTS = {
    "no_plate": "The plate was not seen. Put the part flat under the camera.",
    "no_holes": "No holes found. Check the lighting and the part.",
    "yaw_out_of_range": "The part lies outside the declared feed direction.",
    "too_few_rounds": "Not enough holes could be measured.",
    "spread_too_large": (
        "The measurements are inconsistent (large spread). The part may be vibrating or sliding."
    ),
    # Bir ARIZA değil, operatörün KARARI. Metin bunu söylemeli ve en önemli
    # kısmı son cümle: bağlantı yaşadığı için yeniden denemek ucuz.
    "stopped_by_operator": (
        "Measurement stopped. The arm is still and the connection stays open; you can correct "
        "the entries and measure again right away."
    ),
}


def make_pixmap(frame_bgr) -> QPixmap:
    """BGR ndarray -> QPixmap. cv2 KULLANMADAN, üç tuzağı da kapatarak.

    1. KANAL SIRASI ÇEVRİLMİYOR. `Kare.renk` BGR (driver/camera.py) ve
       Qt'nin `Format_BGR888`'i onu doğrudan okuyor. numpy ile ters dilim
       almak (`[:, :, ::-1]`) NEGATİF ADIMLI bir görünüm üretir ve Qt'ye
       bitişik olmayan tampon vermek çöp görüntü ya da çökme demektir;
       `ascontiguousarray` ile düzeltmek ise her karede 0.9 MB kopya.
       Doğru biçimi seçmek ikisini birden gereksiz kılıyor — ve `ui/`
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
    height, width = frame_bgr.shape[:2]
    image = QImage(
        frame_bgr.data, width, height, 3 * width, QImage.Format_BGR888
    )
    return QPixmap.fromImage(image)


class FrameView(QWidget):
    """Kameranın gördüğü kareyi oranını bozmadan gösterir.

    Kare ÜZERİNE ÇİZİLMİŞ gelir: plaka konturu ve delik adayları ölçüm
    sürecinde, cv2 ile işlenmiştir (ui/measurement_process.py). Burada yalnız
    ölçeklenip ortalanıyor — `ui/` cv2 tanımaz ve tanımamalı.
    """

    def __init__(self, colors: Mapping[str, str], parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self._background = QColor(str(settings.get(colors, "background")))
        self._pixmap: Optional[QPixmap] = None
        # Taban KÜÇÜK tutuluyor ve alan esneme payıyla büyüyor. Büyük bir
        # taban, altındaki tanı satırını aşağı itip kırpıyordu — üretilen
        # ekran görüntüsüne BAKILARAK bulundu, kodu okuyarak değil.
        self.setMinimumSize(320, 240)

    def display(self, frame_bgr) -> None:
        self._pixmap = None if frame_bgr is None else make_pixmap(frame_bgr)
        self.update()

    def has_frame(self) -> bool:
        return self._pixmap is not None

    def paintEvent(self, event) -> None:  # noqa: N802 — Qt adı
        fill_color = QPainter(self)
        fill_color.fillRect(self.rect(), self._background)
        if self._pixmap is None:
            return
        # Oran KORUNUR: gerilmiş bir kare, operatörün kadraj hakkında
        # vereceği kararı bozar — plaka çarpık görünür.
        scaled_image = self._pixmap.scaled(
            self.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation
        )
        fill_color.drawPixmap(
            (self.width() - scaled_image.width()) // 2,
            (self.height() - scaled_image.height()) // 2,
            scaled_image,
        )


class PlateDrawing(QWidget):
    """Ölçülen delik konumlarının ölçekli çizimi — onayın görsel yarısı.

    Tabloda sayılar var; burada onların birbirine göre YERİ var. Operatör
    "altı delik iki sıra üç sütun mu" sorusunu tablodan değil buradan
    cevaplar. Yanlış eşleşmiş ya da hayalet bir delik burada hemen göze
    batar, tabloda batmaz.

    SİMETRİ UYARISI ARTIK GÖRÜLÜYOR (Faz 18 PR 5). Uyarı 2026-09-09'dan beri
    yalnız metindi ve metin belirsizliği ANLATIYOR, GÖSTERMİYORDU. Örüntünün
    180° döndürülmüş hâli kesikli çizilince operatör iki kümenin üst üste
    oturduğunu BAKINCA görüyor — ve gölge, uyarıyı üreten kararın kullandığı
    sayıların ta kendisi (`vision/teaching.yansima_noktalari`).

    TIKLAMA İLE SEÇİM: 20 delikte operatörün baktığı yer tablo değil
    örüntüdür ve "şu iki köşedeki pim" ancak burada gösterilebilir.
    """

    # Tıklamanın bir deliğe sayılacağı azami uzaklık, delik yarıçapının
    # katı olarak. Sınırsız olsaydı boş bir köşeye tıklamak uzaktaki bir
    # deliği seçerdi; çok dar olsaydı küçük çaplı deliklerde operatör
    # birkaç kez denemek zorunda kalırdı.
    _HIT_FACTOR = 2.0
    _MIN_HIT_PX = 12.0
    _MARGIN_PX = 24.0

    # Simetri gölgesi HALE olarak çiziliyor: deliğin çemberinden BÜYÜK.
    #
    # Aynı yarıçapla çizilmişti ve GÖRÜNMÜYORDU (üretilen ekran görüntüsüne
    # bakılarak bulundu). Sebebi uyarının kendisi: örüntü tam simetrikse
    # yansımalar ölçülen deliklerin TAM ÜSTÜNE düşer ve düz çember kesikliyi
    # örter. Yani gösterilmek istenen şey — iki kümenin çakışması — tam da
    # onu görünmez kılıyordu. Hale, çakışmayı örtmek yerine GÖSTERİYOR.
    _SHADOW_FACTOR = 1.75
    # Etiket çemberin ALTINA, ortalanarak yazılıyor. Sağa yazılınca yatay
    # komşunun çemberine giriyordu (aynı ekran görüntüsünde görüldü);
    # satırlar arası mesafe sütunlar arasından büyük olduğu için alt taraf
    # boş kalıyor.
    _LABEL_GAP_PX = 4.0

    page_chosen = Signal(str)

    def __init__(
        self, colors: Mapping[str, str], parent: Optional[QWidget] = None
    ) -> None:
        super().__init__(parent)
        self._background = QColor(str(settings.get(colors, "background")))
        self._plate_edge = QColor(str(settings.get(colors, "plate_edge")))
        self._hole_color = QColor(str(settings.get(colors, "hole")))
        self._symmetry_color = QColor(str(settings.get(colors, "symmetry_shadow")))
        self._selection_color = QColor(str(settings.get(colors, "selection")))
        self._size_m: tuple[float, float] = (0.0, 0.0)
        self._holes: tuple[Any, ...] = ()
        self._reflections: tuple[tuple[float, float], ...] = ()
        self._selected_names: frozenset = frozenset()
        self._diameter_m = 0.0
        self.setMinimumSize(320, 240)

    def display(
        self, declaration: core.Declaration, holes, symmetry_warning: bool = False
    ) -> None:
        self._size_m = (declaration.size_m[0], declaration.size_m[1])
        self._diameter_m = declaration.diameter_m
        self._holes = tuple(holes)
        # Yansıma KARARIN kullandığı fonksiyondan geliyor; burada yeniden
        # hesaplansaydı uyarı ile çizim sessizce ayrışabilirdi.
        self._reflections = (
            teaching_logic.reflected_points(self._holes)
            if symmetry_warning
            else ()
        )
        self._selected_names = frozenset()
        self.update()

    def selection_changed(self, names) -> None:
        """Tablodan gelen seçimi çizime yansıtır."""
        self._selected_names = frozenset(names)
        self.update()

    def _placement(self):
        return placement.build_placement(
            self.width(), self.height(), self._size_m, self._MARGIN_PX
        )

    def _radius_px(self, setup_state) -> float:
        return max(3.0, self._diameter_m / 2.0 * setup_state.scale_px_per_m)

    def mousePressEvent(self, event) -> None:  # noqa: N802 — Qt adı
        setup_state = self._placement()
        if setup_state is None:
            return
        point = event.position()
        name = placement.nearest_hole(
            setup_state,
            self._holes,
            point.x(),
            point.y(),
            max(self._MIN_HIT_PX, self._radius_px(setup_state) * self._HIT_FACTOR),
        )
        if name is not None:
            self.page_chosen.emit(name)

    def paintEvent(self, event) -> None:  # noqa: N802 — Qt adı
        fill_color = QPainter(self)
        fill_color.setRenderHint(QPainter.Antialiasing)
        fill_color.fillRect(self.rect(), self._background)

        setup_state = self._placement()
        if setup_state is None:
            return

        fill_color.setPen(QPen(self._plate_edge, 2))
        fill_color.drawRect(
            int(setup_state.left_px), int(setup_state.top_px),
            int(setup_state.width_px), int(setup_state.height_px),
        )

        radius = self._radius_px(setup_state)

        # GÖLGE ÖNCE: ölçülen delikler onun üstüne çizilsin, altında kalmasın.
        if self._reflections:
            shadow_radius = radius * self._SHADOW_FACTOR
            fill_color.setPen(QPen(self._symmetry_color, 2, Qt.DashLine))
            for x_m, y_m in self._reflections:
                x_px, y_px = placement.point_to_screen(setup_state, x_m, y_m)
                fill_color.drawEllipse(
                    int(x_px - shadow_radius), int(y_px - shadow_radius),
                    int(2 * shadow_radius), int(2 * shadow_radius),
                )
            fill_color.setPen(QPen(self._symmetry_color, 1))
            # KIRPILMAK YERİNE KISALTILIYOR. Uzun metin widget'ın sağ
            # kenarından taşıp yarıda kesiliyordu (ekran görüntüsünde
            # görüldü) ve yarım bir açıklama hiç olmamasından kötüdür:
            # operatör eksik cümleyi tamamlamaya çalışır. Uyarının tam
            # metni zaten aşağıdaki `uyari_etiketi`'nde duruyor.
            fill_color.drawText(
                int(setup_state.left_px),
                int(setup_state.top_px + setup_state.height_px + 20),
                QFontMetrics(fill_color.font()).elidedText(
                    "dashed ring: pattern rotated 180°",
                    Qt.ElideRight,
                    int(self.width() - setup_state.left_px - 4),
                ),
            )

        dimensions = QFontMetrics(fill_color.font())
        for hole in self._holes:
            selected = hole.name in self._selected_names
            fill_color.setPen(
                QPen(self._selection_color, 3) if selected else QPen(self._hole_color, 2)
            )
            x_px, y_px = placement.point_to_screen(
                setup_state, hole.center_xy_in_part_m[0], hole.center_xy_in_part_m[1]
            )
            fill_color.drawEllipse(
                int(x_px - radius), int(y_px - radius),
                int(2 * radius), int(2 * radius),
            )
            # Etiket ALTTA ve ORTALANMIŞ: sağa yazılınca yatay komşunun
            # çemberine giriyordu.
            width = dimensions.horizontalAdvance(hole.name)
            fill_color.drawText(
                int(x_px - width / 2.0),
                int(
                    y_px
                    + radius * self._SHADOW_FACTOR
                    + self._LABEL_GAP_PX
                    + dimensions.ascent()
                ),
                hole.name,
            )


class TeachingWindow(QWidget):
    """Beyan -> ölçüm -> onay -> kayıt. Üç sayfa, tek pencere.

    Tek başına pencere olarak da, operatör ekranına sayfa olarak da çalışır
    (`ui/teaching_page.py`). Gömülünce dışarıya iki şey söyler:
    kol/kamera ile iş yapıyorum mu (`mesgul_degisti`) ve yeni bir tarif
    yazdım (`kaydedildi`). Kapanış temizliği `kapat()`tadır; pencere kapanınca
    da gömülü sayfa kapanınca da aynı yol koşar.
    """

    busy_changed = Signal(bool)
    recipe_saved = Signal(object)  # yazılan tarifin yolu (Path)

    def __init__(
        self,
        robot_cfg: Mapping[str, Any],
        cell_cfg: Mapping[str, Any],
        vision_cfg: Mapping[str, Any],
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self._robot_cfg = robot_cfg
        self._cell_cfg = cell_cfg
        self._vision_cfg = vision_cfg
        self._kinds = core.hole_kinds(vision_cfg)
        # SIRALAMA AYARIN KENDİ SIRASI, alfabetik DEĞİL — ve varsayılan
        # ayardan okunur. Alfabetik sıralanınca listenin başına 'gecis'
        # düşüyordu ve seçili tip o oluyordu: hedef=false, yani öğretilen
        # plakada kol HİÇBİR deliğe gitmezdi. Hiçbir yerde hata görünmez,
        # senaryo sessizce "0 dokunuş" derdi (2026-09-09'da uçtan uca
        # koşuda yakalandı).
        self._kind_order = list(self._kinds)
        self._default = str(
            settings.get(vision_cfg, "teaching.default_hole_kind")
        )

        self._declaration: Optional[core.Declaration] = None
        self._result: Optional[core.MeasurementResult] = None
        self._worker: Optional[MeasurementWorker] = None
        self._busy = False
        self.written_path: Optional[Path] = None
        # §2 madde 8'in kapanış ölçümü için: pencerenin açıldığı an.
        # Ölçülen şey operatörün EKRANDA geçirdiği süredir; kumpasla
        # ölçme süresi buna DAHİL DEĞİLDİR ve asıl darboğaz odur.
        self._opened_s = time.monotonic()

        self.setWindowTitle("Part teaching")
        self.setMinimumSize(880, 620)
        self._colors = settings.get(cell_cfg, "operator.teaching.colors")
        self._last_preview: Optional[Any] = None

        self._pages = QStackedWidget()
        self._pages.addWidget(self._declaration_page())
        self._pages.addWidget(self._measurement_page())
        self._pages.addWidget(self._approval_page())
        self._pages.addWidget(self._preview_page())

        layout_box = QVBoxLayout(self)
        layout_box.setContentsMargins(0, 0, 0, 0)
        layout_box.addWidget(self._pages)
        self.setStyleSheet(_STYLE_SHEET)

    # --- sayfa 1: beyan ---------------------------------------------------

    def _declaration_page(self) -> QWidget:
        page = QWidget()
        layout_box = QVBoxLayout(page)
        layout_box.setContentsMargins(28, 24, 28, 24)
        layout_box.setSpacing(16)

        title_text = QLabel("Teach a new part")
        title_text.setObjectName("title")
        layout_box.addWidget(title_text)

        description_text = QLabel(
            "Enter the values you measured with a caliper. The system measures the hole "
            "positions itself."
        )
        description_text.setObjectName("description")
        description_text.setWordWrap(True)
        layout_box.addWidget(description_text)

        self._boxes: dict[str, QLineEdit] = {}
        self._error_labels: dict[str, QLabel] = {}

        identity = QGroupBox("Part")
        identity_layout = QFormLayout(identity)
        identity_layout.addRow(*self._row(form.NAME, "Part name", ""))
        self._default_kind = QComboBox()
        self._default_kind.addItems(self._kind_order)
        self._default_kind.setCurrentText(self._default)
        identity_layout.addRow("Default hole type", self._default_kind)
        # ÜZERİNE YAZMA, KAYDETTEN ÖNCE SÖYLENİYOR. Yanlış seçimi ÖNLEME
        # yarısı bu: operatör ölçümü koşup onay ekranına geldikten sonra
        # "bu ad zaten var" demek, on dakikayı harcadıktan sonra ad
        # değiştirmek demektir. Hata DEĞİL bir not — ad meşru olarak
        # yeniden öğretiliyor olabilir.
        self._name_note = QLabel("")
        self._name_note.setObjectName("description")
        self._name_note.setWordWrap(True)
        identity_layout.addRow("", self._name_note)
        self._boxes[form.NAME].textChanged.connect(self._refresh_name_note)
        layout_box.addWidget(identity)

        dimensions = QGroupBox("Measured with a caliper")
        dimension_layout = QFormLayout(dimensions)
        for spec in form.DIMENSION_FIELDS:
            dimension_layout.addRow(*self._row(spec.key, spec.label, spec.unit))
        layout_box.addWidget(dimensions)

        direction = QGroupBox("Feed direction")
        direction_layout = QFormLayout(direction)
        self._yaw_known = QCheckBox(
            "The orientation of the part on the line is known (this resolves the ambiguity of a "
            "symmetric part)"
        )
        self._yaw_known.setChecked(True)
        self._yaw_known.toggled.connect(self._refresh_yaw_fields)
        direction_layout.addRow(self._yaw_known)
        for spec in form.YAW_FIELDS:
            direction_layout.addRow(*self._row(spec.key, spec.label, spec.unit))
        layout_box.addWidget(direction)

        layout_box.addStretch(1)
        self._form_error = QLabel("")
        self._form_error.setObjectName("error")
        self._form_error.setWordWrap(True)
        layout_box.addWidget(self._form_error)

        buttons = QHBoxLayout()
        self.preview_button = QPushButton("Preview")
        self.preview_button.clicked.connect(self.start_preview)
        buttons.addWidget(self.preview_button)
        self.measure_button = QPushButton("Measure")
        self.measure_button.setObjectName("primary")
        self.measure_button.clicked.connect(self.start_measurement)
        buttons.addWidget(self.measure_button)
        layout_box.addLayout(buttons)
        return page

    def _row(self, key: str, label: str, unit: str):
        box = QLineEdit()
        box.setPlaceholderText(unit)
        self._boxes[key] = box
        error = QLabel("")
        error.setObjectName("error")
        self._error_labels[key] = error
        wrapper = QWidget()
        horizontal = QHBoxLayout(wrapper)
        horizontal.setContentsMargins(0, 0, 0, 0)
        horizontal.addWidget(box, 2)
        horizontal.addWidget(QLabel(unit), 0)
        horizontal.addWidget(error, 3)
        return label, wrapper

    def _refresh_yaw_fields(self, enabled: bool) -> None:
        for spec in form.YAW_FIELDS:
            self._boxes[spec.key].setEnabled(enabled)

    # --- sayfa 2: ölçüm ---------------------------------------------------

    def _measurement_page(self) -> QWidget:
        page = QWidget()
        layout_box = QVBoxLayout(page)
        layout_box.setContentsMargins(28, 24, 28, 24)
        layout_box.addStretch(1)

        title_text = QLabel("Measuring")
        title_text.setObjectName("title")
        layout_box.addWidget(title_text)

        self._progress_label = QLabel("Arm is moving to the scan pose…")
        layout_box.addWidget(self._progress_label)

        self._progress = QProgressBar()
        self._progress.setRange(0, 0)
        layout_box.addWidget(self._progress)

        warning = QLabel(
            "The arm is moving. Stay out of the work area."
        )
        warning.setObjectName("warning")
        layout_box.addWidget(warning)

        # TEK DÜĞME, İKİ KADEME (Faz 18 PR 5). Basıldığında önce YUMUŞAK
        # durdurma denenir: kol hareket yoklama döngüsünün içinde durur ve
        # bağlantı YAŞAR (skills/waiting.py). Cevapsız kalırsa işçi süreci
        # zorla sonlandırır. Operatöre iki düğme vermek, ona kendi
        # bilemeyeceği bir soruyu sormak olurdu — kolun o anda kamera
        # render'ının mı hareketin mi ortasında olduğunu bilemez.
        self.stop_button = QPushButton("Stop")
        self.stop_button.clicked.connect(self.stop_measurement)
        layout_box.addWidget(self.stop_button)
        layout_box.addStretch(2)
        return page

    # --- sayfa 3: onay ----------------------------------------------------

    def _approval_page(self) -> QWidget:
        page = QWidget()
        layout_box = QVBoxLayout(page)
        layout_box.setContentsMargins(28, 24, 28, 24)
        layout_box.setSpacing(12)

        title_text = QLabel("Confirm the measured holes")
        title_text.setObjectName("title")
        layout_box.addWidget(title_text)

        middle = QGridLayout()
        self._drawing = PlateDrawing(self._colors)
        self._drawing.page_chosen.connect(self._selected_from_drawing)
        middle.addWidget(self._drawing, 0, 0)

        right_side = QVBoxLayout()
        right_side.addLayout(self._bulk_kind_row())

        self.table = QTableWidget(0, 6)
        self.table.setHorizontalHeaderLabels(
            ["Hole", "X (mm)", "Y (mm)", "Seen", "Spread (mm)", "Type"]
        )
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.verticalHeader().setVisible(False)
        self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.table.itemSelectionChanged.connect(self._reflect_selection)
        right_side.addWidget(self.table, 1)

        middle.addLayout(right_side, 0, 1)
        middle.setColumnStretch(0, 1)
        middle.setColumnStretch(1, 2)
        layout_box.addLayout(middle, 1)

        self.warning_label = QLabel("")
        self.warning_label.setObjectName("warning")
        self.warning_label.setWordWrap(True)
        layout_box.addWidget(self.warning_label)

        buttons = QHBoxLayout()
        self.restart_button = QPushButton("Start over")
        self.restart_button.clicked.connect(self.start_over)
        buttons.addWidget(self.restart_button)
        self.close_button = QPushButton("Close")
        self.close_button.clicked.connect(self.close)
        buttons.addWidget(self.close_button)
        buttons.addStretch(1)
        # İKİNCİ DÜĞME, ANLAM DEĞİŞTİREN BİR DÜĞME DEĞİL. "Kaydet" iki kez
        # basılınca yazsaydı, üst üste tıklama üzerine yazmayı kazayla
        # onaylardı. Ayrı düğme belirmek zorunda kalıyor ve normalde gizli.
        #
        # QMessageBox kullanılmadı: depoda hiç modal diyalog yok ve sayfa
        # durumu olarak kurmak pencere açmadan sınanabiliyor.
        self.overwrite_button = QPushButton("Overwrite")
        self.overwrite_button.setObjectName("warning")
        self.overwrite_button.clicked.connect(self._overwrite)
        self.overwrite_button.setVisible(False)
        buttons.addWidget(self.overwrite_button)
        self.save_button = QPushButton("Save")
        self.save_button.setObjectName("primary")
        self.save_button.clicked.connect(self.save)
        buttons.addWidget(self.save_button)
        layout_box.addLayout(buttons)
        return page

    def _bulk_kind_row(self) -> QHBoxLayout:
        """"Hepsine uygula" + "Seçili satırlara uygula".

        Altı delikte satır başına bir açılır liste yönetilebilir; yirmi
        delikte değil. Tek tek düzeltme DURUYOR — toplu atama onun yerine
        geçmiyor, önüne geçiyor.
        """
        row = QHBoxLayout()
        row.addWidget(QLabel("Type:"))
        self._bulk_kind = QComboBox()
        self._bulk_kind.addItems(self._kind_order)
        self._bulk_kind.setCurrentText(self._default)
        row.addWidget(self._bulk_kind)

        self.apply_all_button = QPushButton("Apply to all")
        self.apply_all_button.clicked.connect(self.apply_to_all)
        row.addWidget(self.apply_all_button)

        self.apply_selected_button = QPushButton("Apply to selected rows")
        self.apply_selected_button.clicked.connect(self.apply_to_selected)
        row.addWidget(self.apply_selected_button)
        row.addStretch(1)
        return row

    def apply_to_all(self) -> None:
        self._apply_kind(self._kind_boxes.keys())

    def apply_to_selected(self) -> None:
        """Seçim yoksa HİÇBİR ŞEY yapmaz.

        Boş seçimi "hepsi" saymak, operatörün bir deliği seçmeyi unuttuğu
        anda bütün tabloyu sessizce değiştirirdi ve bunu ancak kol yanlış
        deliğe gittiğinde fark ederdi.
        """
        self._apply_kind(self._selected_holes())

    def _apply_kind(self, names) -> None:
        kind = self._bulk_kind.currentText()
        for name in names:
            box = self._kind_boxes.get(name)
            if box is not None:
                box.setCurrentText(kind)

    def _selected_holes(self) -> list[str]:
        names = []
        for row in sorted({choice.row() for choice in self.table.selectedIndexes()}):
            cell = self.table.item(row, 0)
            if cell is not None:
                names.append(cell.text())
        return names

    def _reflect_selection(self) -> None:
        self._drawing.selection_changed(self._selected_holes())

    def _selected_from_drawing(self, name: str) -> None:
        """Çizimdeki deliğe tıklandı: tablonun o satırı seçilir.

        Tek yönlü değil ÇİFT yönlü bağ: tablodan seçmek çizimi
        işaretliyor, çizimden seçmek tabloyu. Operatörün baktığı yer
        20 delikte örüntüdür ve "şu köşedeki pim" ancak orada gösterilir.
        """
        for row in range(self.table.rowCount()):
            cell = self.table.item(row, 0)
            if cell is not None and cell.text() == name:
                self.table.selectRow(row)
                self.table.scrollToItem(cell)
                return

    # --- sayfa 4: önizleme ------------------------------------------------

    def _preview_page(self) -> QWidget:
        """Kameranın gördüğü kare + tanı satırı. Hata kipi de burada.

        Başarısızlık AYRI bir sayfa değil, bu sayfanın bir kipi: operatörün
        sorduğu soru ikisinde de aynı — "sistem ne gördü". Ayrı sayfa,
        aynı görüntüyü iki yerde göstermek olurdu.
        """
        page = QWidget()
        layout_box = QVBoxLayout(page)
        layout_box.setContentsMargins(28, 24, 28, 24)
        layout_box.setSpacing(12)

        title_text = QLabel("Camera view")
        title_text.setObjectName("title")
        layout_box.addWidget(title_text)

        self._preview_status = QLabel("")
        self._preview_status.setWordWrap(True)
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
        self._preview_status.setMinimumHeight(
            QFontMetrics(self._preview_status.font()).lineSpacing() * 4
        )
        self._preview_status.setAlignment(Qt.AlignTop)
        layout_box.addWidget(self._preview_status)

        self._frame_view_widget = FrameView(self._colors)
        layout_box.addWidget(self._frame_view_widget, 1)

        self._diagnostics_label = QLabel("")
        self._diagnostics_label.setObjectName("description")
        self._diagnostics_label.setWordWrap(True)
        # İKİ SATIRLIK YERİ GARANTİ EDİLİYOR. Sarmalı bir QLabel'in
        # yüksekliği genişliğine bağlıdır; düzen onu esneyen kare alanının
        # lehine sıkıştırıp ALT SATIRI KIRPIYORDU (üretilen ekran
        # görüntüsüne bakılarak bulundu). Sayı sabit değil, yazı tipinin
        # satır aralığından türetiliyor — docs/CODING_RULES.md piksel sabiti
        # yasaklıyor ve haklı: yazı tipi değişince kırpma geri gelirdi.
        _row_spacing = QFontMetrics(self._diagnostics_label.font()).lineSpacing()
        self._diagnostics_label.setMinimumHeight(_row_spacing * 3)
        layout_box.addWidget(self._diagnostics_label)

        buttons = QHBoxLayout()
        self.preview_back_button = QPushButton("Back to entries")
        self.preview_back_button.clicked.connect(
            lambda: self._pages.setCurrentIndex(PAGE_DECLARATION)
        )
        buttons.addWidget(self.preview_back_button)
        self.preview_again_button = QPushButton("Preview again")
        self.preview_again_button.clicked.connect(self.start_preview)
        buttons.addWidget(self.preview_again_button)
        buttons.addStretch(1)
        self.measure_from_preview_button = QPushButton("Measure")
        self.measure_from_preview_button.setObjectName("primary")
        self.measure_from_preview_button.clicked.connect(self.start_measurement)
        buttons.addWidget(self.measure_from_preview_button)
        layout_box.addLayout(buttons)
        return page

    # --- akış -------------------------------------------------------------

    def _refresh_name_note(self, name: str) -> None:
        """Ad kutusu değiştikçe o adda bir tarif olup olmadığını söyler."""
        self._name_note.setText(self._name_note_text(name.strip()))

    @staticmethod
    def _name_note_text(name: str) -> str:
        """Karar çekirdekten (`tarif_durumu`), cümle burada.

        Elle yazılmış dosya AYRI söyleniyor çünkü kaybedilen şey farklı:
        `config/parts/plate.yaml` senaryonun referansı ve içinde öğretmenin
        ÜRETMEDİĞİ bir `simulasyon` bölümü var.
        """
        if not name:
            return ""
        try:
            path = core.output_path(name)
        except core.InvalidNameError:
            # Operatör YAZARKEN çağrılıyor, yani ad yarım olabilir
            # ("plaka/" gibi). Çekirdek artık adı doğruluyor (Faz 18 PR 6e)
            # ve burada patlamak, geçerli bir uyarı yerine çöken bir pencere
            # üretirdi. Mesaj formunkiyle AYNI sabitten geliyor: aynı kural
            # iki farklı cümleyle anlatılmamalı.
            return f"'{name}' cannot be a file name: {form.ERROR_NAME_FORMAT}."
        state = core.recipe_status(path)
        if state == core.RECIPE_TAUGHT:
            return (
                f"'{name}' has already been taught; you will be asked to confirm when saving, and "
                "the old file is backed up."
            )
        if state == core.RECIPE_HAND_WRITTEN:
            return (
                f"Warning: '{name}' is a hand-written recipe. It may contain sections the teaching "
                "tool does not produce (such as 'simulation'), and they are lost if it is "
                "overwritten."
            )
        return ""

    def _read_declaration(self) -> Optional[core.Declaration]:
        """Formu doğrular. Geçersizse hataları gösterir ve None döner.

        Doğrulamanın kolu hareket ettirmeden ÖNCE olması şart: kol yedi
        saniye gezip döndükten sonra "plaka boyu boş bırakılmış" demek,
        operatörün zamanını harcamanın yanında hatayı ölçüme bağlı
        sanmasına yol açar. Önizleme de aynı kapıdan geçiyor — o da kolu
        hareket ettiriyor.
        """
        declaration, errors = form.build_declaration(
            {key: box.text() for key, box in self._boxes.items()},
            self._kinds,
            self._default_kind.currentText(),
            self._yaw_known.isChecked(),
        )
        self._show_errors(errors)
        return declaration

    def is_busy(self) -> bool:
        """Önizleme ya da ölçüm sürüyor: kol hareket ediyor, bağlantı bende."""
        return self._busy

    def _set_busy(self, value: bool) -> None:
        if value != self._busy:
            self._busy = value
            self.busy_changed.emit(value)

    def _get_worker(self) -> MeasurementWorker:
        """Koşan işçiyi verir, yoksa yenisini kurar.

        İşçi UZUN ÖMÜRLÜDÜR ve bu yüzden yeniden kullanılıyor: kurulum
        bedeli (kol bağlanması + URDF + kamera + sahne) bir kez ödenmeli.
        Operatör beyanı düzeltip tekrar tekrar önizleyecek; asıl kullanım
        kalıbı bu.

        İptalden sonra işçi ölmüş olur (süreç `terminate()` edildi) ve
        burada yenisi doğar. Bedeli açık: o istek kurulumu yeniden öder.
        """
        if self._worker is not None and self._worker.isRunning():
            return self._worker

        worker = MeasurementWorker(
            self._robot_cfg, self._cell_cfg, self._vision_cfg, self
        )
        worker.progressed.connect(self._show_progress)
        worker.completed.connect(self.show_result)
        worker.failed.connect(self._show_error)
        worker.preview_ready.connect(self.show_preview)
        worker.start()
        self._worker = worker
        return worker

    def start_preview(self) -> bool:
        """Tek kare önizleme ister. Form geçersizse KOLU HAREKET ETTİRMEZ."""
        declaration = self._read_declaration()
        if declaration is None:
            return False

        self._declaration = declaration
        self._preview_status.setText("Capturing a frame; the arm is moving to the scan pose…")
        self._diagnostics_label.setText("")
        self._pages.setCurrentIndex(PAGE_PREVIEW)
        self._set_busy(True)
        self._get_worker().preview_request(declaration)
        return True

    def start_measurement(self) -> bool:
        """Formu doğrular ve ölçümü başlatır. Geçersizse HİÇ başlatmaz."""
        declaration = self._read_declaration()
        if declaration is None:
            # Önizleme sayfasından basıldıysa operatör hatayı formda
            # görmeli; orada kalmak onu görünmez kılardı.
            self._pages.setCurrentIndex(PAGE_DECLARATION)
            return False

        self._declaration = declaration
        self.stop_button.setEnabled(True)
        self._progress_label.setText("Arm is moving to the scan pose…")
        self._pages.setCurrentIndex(PAGE_MEASUREMENT)
        self._set_busy(True)
        self._get_worker().measure(declaration)
        return True

    def stop_measurement(self) -> None:
        """Operatörün "Durdur"u. Dosya YAZILMAZ, sayfa DEĞİŞMEZ.

        Sayfanın burada değişmemesi bilinçli: yumuşak durdurma kolun
        durmasını bekliyor ve cevap çocuktan `stopped_by_operator` sonucu
        olarak geliyor. Hemen Beyan sayfasına dönmek, kol hâlâ hareket
        ediyorken operatöre "bitti" demek olurdu — oysa asıl bilmek
        istediği şey kolun durup durmadığı.

        Düğme kapatılıyor ki ikinci basış bir şey yapmasın: kademeyi
        sistem yönetiyor (ui/worker.py), üst üste basmak onu hızlandırmaz.
        """
        if self._worker is None:
            return
        self._result = None
        self.stop_button.setEnabled(False)
        self._progress_label.setText("Stopping; the arm is coming to a safe stop…")
        self._worker.halt()

    # --- önizleme sunumu --------------------------------------------------

    def show_preview(self, preview: Any) -> None:
        """Gelen kareyi ve tanı satırını sayfaya yazar."""
        self._set_busy(False)
        self._last_preview = preview
        self._frame_view_widget.display(preview.annotated_frame_bgr)
        self._preview_status.setText(self._preview_text(preview))
        self._diagnostics_label.setText(self._diagnostics_text(preview))
        self._pages.setCurrentIndex(PAGE_PREVIEW)

    @staticmethod
    def _preview_text(preview: Any) -> str:
        """Plakanın bulunup bulunmadığı, ve bulunmadıysa NEDEN.

        Bu iki cümle PR 4'ün varlık sebebi. Bugüne kadar ekranda yalnız
        "no_plate" yazıyordu ve `ui/form.py:17-19`'un dediği gibi
        *"sebebi operatöre hiç anlatılmaz."*
        """
        if preview.plate_found:
            return (
                f"Plate found · {preview.hole_candidates} hole candidates ({preview.pose_name})"
            )

        edges = preview.largest_candidate_edges_m
        if edges is None:
            return (
                "Plate not found: there is no plate-like contour in the frame. Is the part in "
                "view and is there enough light?"
            )

        found = (
            "Plate not found: the largest contour is "
            f"{edges[0] * 1000.0:.0f}x{edges[1] * 1000.0:.0f} mm."
        )
        # ÇAPRAZ KONTROL KARARI ÇEKİRDEKTEN GELİYOR (Faz 18 PR 5); burası
        # yalnız cümleye çeviriyor. `ui/form.py:16-19` bu boşluğu
        # kendisi yazmıştı: 0.12 yerine 12 yazılırsa "sebebi operatöre hiç
        # anlatılmaz."
        warning = preview.size_warning
        if warning is None:
            return f"{found} Does the plate size you entered match this?"

        if warning.state == core.SIZE_DECIMAL_SLIP:
            # `oran` = ölçülen / beyan. 10 ise operatör ondalığı SOLA
            # kaydırmış (120 yerine 12), 0.1 ise sağa (12 yerine 120).
            direction = "smaller" if warning.ratio >= 1.0 else "larger"
            return (
                f"{found}\nDecimal slip: you entered "
                f"{warning.declared_mm[0]:.0f}x{warning.declared_mm[1]:.0f} mm, which is ten "
                "times what was found "
                f"{direction}. Did you enter the dimensions in millimetres?"
            )

        if warning.state == core.SIZE_MATCHES:
            return (
                f"{found}\nThe size you entered matches this, so the problem is not the "
                "dimensions. Is "
                "the whole part in the frame, is there enough light, and is the plate lying flat?"
            )

        return (
            f"{found}\nYou entered {warning.declared_mm[0]:.0f}x{warning.declared_mm[1]:.0f} mm, "
            "which does not match. Is the part on the table the one "
            "you described?"
        )

    @staticmethod
    def _diagnostics_text(preview: Any) -> str:
        """Tanı satırı — EKRANDA MİLİMETRE VE YÜZDE (ui/form.py:9).

        EŞİK YOK, RENK DEĞİŞİMİ YOK, UYARI YOK. "Doygunluk çok yüksek"
        diyen bir eşik seçmek ölçülmemiş bir kalite yargısıdır ve
        dedektörün doygunlukta ne yapacağı ayrı bir işin konusudur
        (PR 3). PR 4 sayıyı nötr gösterir, yanına ne anlama geldiğini
        yazar.
        """
        if preview.surface_brightness is None:
            return "no diagnostics: this detector does not report them"

        return (
            f"surface brightness {preview.surface_brightness:.0f}  ·  saturation "
            f"{preview.saturation_ratio * 100.0:.1f}%  ·  scale {preview.scale_m * 1000.0:.3f} "
            "mm/px\nsaturation grows "
            "when the bright part of the plate is clipped"
        )

    def _show_errors(self, errors: Mapping[str, str]) -> None:
        for key, label in self._error_labels.items():
            label.setText(errors.get(key, ""))
        self._form_error.setText(
            "Some fields are missing or invalid." if errors else ""
        )

    def _show_progress(self, stage: str, order: int, total: int) -> None:
        if stage == core.STAGE_POSE:
            self._progress_label.setText(f"Scan pose {order}/{total}")
            self._progress.setRange(0, total)
            self._progress.setValue(order)
        else:
            self._progress_label.setText(
                f"{self._progress_label.text().split(' — ')[0]}: frame {order}/{total}"
            )

    def _show_error(self, message: str, preview: Any = None) -> None:
        """Süreçten gelen HATA mesajını gösterir (bir arıza ya da iptal)."""
        self._show_failure(f"Measurement failed: {message}", preview)

    def _show_failure(self, title_text: str, preview: Any = None) -> None:
        """Başarısızlığı gösterir — ve varsa SON KAREYİ de.

        İKİ AYRI YOLUN TEK SUNUMU: süreçten gelen hata (`MESAJ_HATA`) ile
        çekirdekten gelen deliksiz ret (`no_plate`, `stopped_by_operator`)
        operatör açısından aynı şeydir — "olmadı, neden". İki ayrı ekran,
        aynı soruya iki farklı cevap vermek olurdu.

        Eskiden burada yalnız bir metin vardı ve Beyan sayfasına
        dönülüyordu: operatör "no_plate" okuyup kadraj mı ışık mı beyan mı
        yanlış bilemeden yedi saniyelik ölçümü yeniden koşuyordu. Kare
        varsa artık önizleme sayfasında duruyor.

        KARE YOKSA BEYANA DÖNÜLÜYOR: iptal ve "süreç öldü" yollarında
        ortada gösterilecek bir görüntü yok ve boş bir kare alanı
        "kamera bir şey görmüyor" diye okunurdu.
        """
        self._set_busy(False)
        self._form_error.setText(title_text)
        if preview is None:
            self._pages.setCurrentIndex(PAGE_DECLARATION)
            return

        self._last_preview = preview
        self._frame_view_widget.display(preview.annotated_frame_bgr)
        self._preview_status.setText(
            f"{title_text}\n{self._preview_text(preview)}"
        )
        self._diagnostics_label.setText(self._diagnostics_text(preview))
        self._pages.setCurrentIndex(PAGE_PREVIEW)

    def show_result(
        self, result: core.MeasurementResult, preview: Any = None
    ) -> None:
        """Onay sayfasını doldurur ve Kaydet düğmesinin kaderini belirler.

        DELİKSİZ BİR RET ONAY SAYFASINA GİTMEZ. `no_plate`,
        `yaw_out_of_range` ve `stopped_by_operator` ölçüm hiç delik üretmeden
        döner; onay sayfası o durumda BOŞ BİR TABLO ve BOŞ BİR ÇİZİM
        gösteriyordu — operatörün okuyabileceği tek şey kenardaki uyarı
        satırıydı ve ekranın geri kalanı bozuk görünüyordu. Bakılacak yer
        tabloda değil KAREDE; ölçümün son karesi orada duruyor.

        Delikleri OLAN bir ret (ör. `spread_too_large`) onay sayfasında kalır:
        orada gerçekten bakılacak sayılar var.
        """
        self._set_busy(False)
        if not result.accepted and not result.holes:
            self._result = None
            self._show_failure(
                _REASON_TEXTS.get(result.reason, f"Measurement failed: {result.reason}"),
                preview,
            )
            return

        if preview is not None:
            # Ölçümün son karesi saklanıyor: onay ekranında bir şey tuhaf
            # görünürse operatörün bakacağı yer burası.
            self._last_preview = preview
            self._frame_view_widget.display(preview.annotated_frame_bgr)
            self._preview_status.setText(self._preview_text(preview))
            self._diagnostics_label.setText(self._diagnostics_text(preview))

        self._result = result
        self._pages.setCurrentIndex(PAGE_APPROVAL)
        self._populate_table(result)
        if self._declaration is not None:
            self._drawing.display(
                self._declaration, result.holes, result.symmetry_warning
            )

        # Kabul edilmeyen ölçüm KAYDEDİLEMEZ. Kötü bir öğretme dosyaya
        # yazılırsa sonraki bütün koşuların referansı olur ve kimse ona
        # şüpheyle bakmaz (skills/teaching.py).
        self.save_button.setEnabled(result.accepted)
        # Onay ekranı her yeni sonuçta temiz başlar: bir önceki ölçümde
        # beliren "Üzerine yaz" düğmesi burada kalsaydı operatör onu şu anki
        # sonucun onayı sanabilirdi.
        self.overwrite_button.setVisible(False)
        self.warning_label.setText(self._warning_text(result))

    def _populate_table(self, result: core.MeasurementResult) -> None:
        self.table.setRowCount(len(result.holes))
        self._kind_boxes: dict[str, QComboBox] = {}
        for row, hole in enumerate(result.holes):
            x_mm, y_mm = (value * 1000.0 for value in hole.center_xy_in_part_m)
            for col, text in enumerate(
                (
                    hole.name,
                    f"{x_mm:+.3f}",
                    f"{y_mm:+.3f}",
                    f"{hole.sightings}/{result.round_count}",
                    f"{hole.spread_m * 1000.0:.3f}",
                )
            ):
                self.table.setItem(row, col, QTableWidgetItem(text))

            # Tip ÖLÇÜLMEZ, BEYAN EDİLİR: kamera pim deliği ile vida deliğini
            # ayıramaz (sim/scene.py ikisini bilerek aynı çiziyor). Seçim
            # burada, delik adları belli olduktan SONRA yapılır — komut
            # satırında operatörün adları önceden tahmin etmesi gerekiyordu.
            box = QComboBox()
            box.addItems(self._kind_order)
            box.setCurrentText(
                self._declaration.default_kind
                if self._declaration is not None
                else self._default
            )
            self._kind_boxes[hole.name] = box
            self.table.setCellWidget(row, 5, box)

    def _warning_text(self, result: core.MeasurementResult) -> str:
        lines: list[str] = []
        if result.symmetry_warning:
            # Kaydetmeden ÖNCE görülmesi gereken uyarı budur: sonradan
            # düzeltmek yeniden öğretmek demek. Kol çalışırken de görünür
            # (panelde "!kimlik belirsiz") ama orada bedeli çoktan ödenmiş
            # olur — kol yanlış deliğe gitmiştir ve sapma ölçüsü bunu
            # göstermez.
            lines.append(
                "Symmetry warning: the hole pattern looks the same rotated by 180° and no feed "
                "direction was given. The camera cannot tell which end of the part faces "
                "forward, so the arm may go to the rotated pattern on any cycle. If you know the "
                "feed direction, enter it and measure again."
            )
        if not result.accepted:
            lines.append(
                "Rejected:"
                + _REASON_TEXTS.get(result.reason, result.reason)
            )
        for warning in result.diameter_warnings:
            lines.append(
                f"{warning.hole}: measured diameter {warning.measured_mm:.2f} mm, entered "
                f"{warning.declared_mm:.2f} mm (limit {warning.limit_mm:.2f} mm). Your value is "
                "written to the recipe; still, check the part on the table."
            )
        if result.teaching.rejected_clusters:
            lines.append(
                f"{result.teaching.rejected_clusters} blob(s) were dropped because they were not "
                "seen in most rounds (possibly a "
                "reflection or shadow)."
            )
        return "\n".join(lines)

    def save(self) -> Optional[Path]:
        """Onaylanan tarifi `config/parts/<ad>.yaml` altına yazar.

        VAR OLAN DOSYAYI İLK TIKLAMADA YAZMAZ. Koruma çekirdekte
        (`skills/teaching.yaz` izinsiz yazmıyor); burası o izni operatörden
        alan yer. Referans bir tarifi kaybetmek geri alınamaz, ve bu ekran
        2026-09-24'e kadar onu sessizce siliyordu.
        """
        if self._result is None or self._declaration is None or not self._result.accepted:
            return None

        state = core.recipe_status(core.output_path(self._declaration.name))
        if state != core.RECIPE_ABSENT:
            self.warning_label.setText(self._overwrite_text(self._declaration.name, state))
            self.overwrite_button.setVisible(True)
            return None
        return self._write(overwrite=False)

    def _overwrite(self) -> Optional[Path]:
        """Operatör onayladı: eski hâl yedeklenir, üstüne yazılır."""
        return self._write(overwrite=True)

    @staticmethod
    def _overwrite_text(name: str, state: str) -> str:
        path = core.output_path(name)
        if state == core.RECIPE_HAND_WRITTEN:
            return (
                f"Warning: {path} is a hand-written recipe and may contain sections the teaching "
                "tool does not produce (such as 'simulation'); they are lost if it is "
                "overwritten. If you continue, the old file is kept as "
                f"{core.backup_path(path).name}."
            )
        return (
            f"{path} already exists and will be overwritten. The old file is kept as "
            f"{core.backup_path(path).name}."
        )

    def _write(self, overwrite: bool) -> Optional[Path]:
        if self._result is None or self._declaration is None or not self._result.accepted:
            return None
        declaration = form.assign_kinds(
            self._declaration,
            {name: box.currentText() for name, box in self._kind_boxes.items()},
        )
        recipe = core.to_recipe(declaration, self._result)
        try:
            path = core.write(
                core.output_path(declaration.name),
                recipe,
                self._result.teaching,
                overwrite=overwrite,
            )
        except (core.OverwriteError, OSError) as error:
            # Dosya iki tıklama arasında belirmiş ya da disk yazılamıyor.
            # Sessiz kalınsaydı operatör kaydettiğini sanırdı.
            log.error(
                _logger, "teaching_ui_write_failed",
                name=declaration.name, message=f"{type(error).__name__}: {error}",
            )
            self.warning_label.setText(f"Could not save: {error}")
            return None
        self.written_path = path
        log.event(
            _logger,
            "teaching_ui_saved",
            name=declaration.name,
            hole=len(self._result.holes),
            # §2 madde 8: "operatör 10 dakikada tanıtır". Bu sayı o iddianın
            # ÖLÇÜLEBİLEN yarısıdır — ekranın açılmasından dosyanın
            # yazılmasına kadar. Kumpasla ölçme süresi DAHİL DEĞİL.
            ui_duration_s=round(time.monotonic() - self._opened_s, 1),
            output=str(path),
        )
        backup = core.backup_path(path)
        self.warning_label.setText(
            f"Saved: {path}"
            + (f"\nOld file: {backup}" if overwrite else "")
        )
        self.save_button.setEnabled(False)
        self.overwrite_button.setVisible(False)
        self.recipe_saved.emit(path)
        return path

    def start_over(self) -> None:
        self._result = None
        self.written_path = None
        self.overwrite_button.setVisible(False)
        self._pages.setCurrentIndex(PAGE_DECLARATION)

    def page(self) -> int:
        return self._pages.currentIndex()

    def closeEvent(self, event) -> None:  # noqa: N802 — Qt adı
        self.shut_down()
        super().closeEvent(event)

    def shut_down(self) -> None:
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
        if self._worker is not None and self._worker.isRunning():
            self._worker.shut_down()
            if not self._worker.wait(3000):
                self._worker.abort()
                self._worker.wait(1000)
        self._worker = None
        self._set_busy(False)


_STYLE_SHEET = """
QWidget { background: #14181d; color: #e6e9ee; font-size: 14px; }
QLabel#title { font-size: 24px; font-weight: 600; }
QLabel#description { color: #9aa4b2; }
QLabel#error { color: #ff8a7a; }
QLabel#warning { color: #ffcc66; }
QGroupBox { border: 1px solid #2b323b; border-radius: 6px; margin-top: 12px;
            padding: 12px; }
QGroupBox::title { subcontrol-origin: margin; left: 10px; color: #9aa4b2; }
QLineEdit, QComboBox { background: #1b2027; border: 1px solid #2b323b;
                       border-radius: 4px; padding: 7px; min-height: 20px; }
QLineEdit:focus { border-color: #4ea1ff; }
QPushButton { background: #232a33; border: 1px solid #2b323b;
              border-radius: 4px; padding: 11px 26px; }
QPushButton:hover { background: #2b333d; }
QPushButton#primary { background: #1f6feb; border-color: #1f6feb;
                       font-weight: 600; }
QPushButton#primary:disabled { background: #2b323b; color: #6b7280;
                                border-color: #2b323b; }
/* The button of an irreversible action cannot be primary blue: blue means
   "the expected path" here. The yellow border matches the warning label. */
QPushButton#warning { border-color: #ffcc66; color: #ffcc66; }
QTableWidget { background: #1b2027; gridline-color: #2b323b; }
QHeaderView::section { background: #232a33; border: 0; padding: 7px; }
QProgressBar { border: 1px solid #2b323b; border-radius: 4px; height: 22px;
               text-align: center; }
QProgressBar::chunk { background: #1f6feb; }
"""


# Açılan QApplication süreç boyunca yaşar: Qt'de ikinci bir QApplication
# yaratmak hatadır ve panel öğretmeyi birden çok kez açabilir.
_application = None


def run_window(robot_cfg, cell_cfg, vision_cfg) -> Optional[Path]:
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
    (GIL — ui/measurement_process.py).
    """
    global _application

    from PySide6.QtWidgets import QApplication

    _application = QApplication.instance() or QApplication([])
    window_obj = TeachingWindow(robot_cfg, cell_cfg, vision_cfg)
    window_obj.show()
    window_obj.raise_()
    window_obj.activateWindow()
    _application.exec()
    return window_obj.written_path
