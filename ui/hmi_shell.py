"""Operatör ekranının KABUĞU: üst bant, sayfa alanı, alt gezinti.

Pencere artık "tek parça" değil: kabuk sabit durur, içine SAYFALAR takılır.
Bugün iki sayfa var (Denetim, Olaylar); yeni sayfa eklemek kabuğa dokunmaz:
`Sayfa`dan bir sınıf yazılır, `operator.hmi.pages` listesine adı eklenir,
alt gezintide düğmesi kendiliğinden çıkar. Çalışmayan sayfa için düğme
KONMAZ (sahte ekran yok).

Bu dosya KARAR VERMEZ ve proses mantığı bilmez: metinleri, sayıları ve tonları
dışarıdan alır. Renk ve ölçü `operator.hmi` ayarından (`ui/formatting.py:
hmi_qss`); burada hiçbir sabit renk yok. cv2 görmez.
"""

from __future__ import annotations

from pathlib import Path
from typing import Any, Mapping, Optional, Sequence

from PySide6.QtCore import QSize, Qt, Signal
from PySide6.QtGui import QColor, QIcon, QPainter, QPixmap
from PySide6.QtSvg import QSvgRenderer
from PySide6.QtWidgets import (
    QAbstractButton,
    QButtonGroup,
    QFrame,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QStackedWidget,
    QToolButton,
    QVBoxLayout,
    QWidget,
)

from common import settings

#: İkon dosyalarının yeri (depo kökünden `assets/ikon`). Qt'nin göreli yol
#: tuzağına (ui/fonts.py) düşmemek için mutlak yola çevrilir.
ICON_DIRECTORY = Path(__file__).resolve().parent.parent / "assets" / "icons"


def icon_pixmap(name: str, color: str, px: int) -> QPixmap:
    """`assets/icons/<ad>.svg` dosyasını verilen renkle çizer.

    Çizgi ikonlar `currentColor` ile yazılı; rengi YÜKLERKEN yazıyoruz, böylece
    ikon rengi de temadan gelir ve koyu/açık temada ayrı dosya gerekmez.
    Dosya yoksa ya da bozuksa ses çıkmadan boş ikon yerine HATA verir:
    gezinti düğmesinin ikonsuz kalması sessiz bir bozulma olurdu.
    """
    path = ICON_DIRECTORY / f"{name}.svg"
    if not path.is_file():
        raise FileNotFoundError(f"icon not found: {path}")
    svg = path.read_text(encoding="utf-8").replace("currentColor", QColor(color).name())
    painter = QSvgRenderer(svg.encode("utf-8"))
    if not painter.isValid():
        raise ValueError(f"broken icon file: {path}")
    scale = 2  # yüksek çözünürlüklü ekranda keskin kalsın
    pixmap_out = QPixmap(px * scale, px * scale)
    pixmap_out.fill(Qt.transparent)
    fill_color = QPainter(pixmap_out)
    painter.render(fill_color)
    fill_color.end()
    pixmap_out.setDevicePixelRatio(scale)
    return pixmap_out


def set_tone(part: QWidget, tone: str) -> None:
    """`ton` özelliğini yazıp parçayı VE çocuklarını yeniden boyar.

    Yalnız kök parçayı `unpolish/polish` etmek yetmiyor: üst parçanın tonuna
    göre renklenen çocuk etiketler eski renkte kalıyordu (ölçüldü: "KALDI"
    kırmızı zeminde gri yazıyla çıktı).
    """
    part.setProperty("tone", tone)
    for w in (part, *part.findChildren(QWidget)):
        st = w.style()
        st.unpolish(w)
        st.polish(w)
        w.update()


class Indicator(QWidget):
    """Düz renkli küçük kare: kamera/bağlantı lambası."""

    def __init__(self, edge_px: int, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.setFixedSize(edge_px, edge_px)
        self._color = QColor("#808080")

    def set_color(self, color: str) -> None:
        self._color = QColor(color)
        self.update()

    def paintEvent(self, event) -> None:  # noqa: N802 — Qt adı
        fill_color = QPainter(self)
        fill_color.fillRect(self.rect(), self._color)


def make_panel(
    hmi_cfg: Mapping[str, Any], title_text: str, camera: bool = False
) -> tuple[QFrame, QVBoxLayout, QLabel]:
    """Başlık satırlı bir bölme: (çerçeve, gövde yerleşimi, meta etiketi).

    Üstte ince MAVİ çizgi (`dimensions.panel_line_px`), başlık normal harfle; gölge,
    gradyan ve büyük köşe yok. Gövdeye yerleşim üzerinden widget eklenir.
    """
    border = QFrame()
    border.setObjectName("cameraPanel" if camera else "panel")
    vertical = QVBoxLayout(border)
    vertical.setContentsMargins(0, 0, 0, 0)
    vertical.setSpacing(0)
    box = QFrame()
    box.setObjectName("cameraTitle" if camera else "panelTitle")
    box.setFixedHeight(int(settings.get(hmi_cfg, "dimensions.panel_header_px")))
    h = QHBoxLayout(box)
    h.setContentsMargins(12, 0, 12, 0)
    h.addWidget(QLabel(title_text))
    h.addStretch(1)
    meta = QLabel("")
    meta.setObjectName("panelMeta")
    meta.setProperty("mono", True)
    h.addWidget(meta)
    vertical.addWidget(box)
    return border, vertical, meta


class Page(QWidget):
    """Kabuğa takılan bir sayfa.

    `anahtar`: ayardaki ad ve gezinti kimliği. `baslik`: gezinti etiketi.
    `ikon`: `assets/icons/<ikon>.svg`. `eylemler`: sayfa açıkken alt çubuğun
    sağındaki eylem bölgesinde görünen düğmeler (yoksa bölge boş kalır).
    """

    def __init__(
        self,
        key: str,
        title_text: str,
        icon: str,
        actions_list: Sequence[QAbstractButton] = (),
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self.key = key
        self.title_text = title_text
        self.icon = icon
        self.actions_list = tuple(actions_list)

    def seen_flag(self) -> None:
        """Sayfa öne geldiğinde çağrılır (listeyi tazele gibi işler için)."""


class AlarmCounter(QPushButton):
    """Üst banttaki küçük sayaç: ikon + sayı. Tıklanınca `acildi` yayılır."""

    def __init__(self, icon_name: str, tone: str, label: str, parent: Optional[QWidget] = None):
        super().__init__(parent)
        self.setObjectName("alarmCounter")
        self.setProperty("tone", tone)
        self.setFlat(True)
        self.setCursor(Qt.PointingHandCursor)
        self.setFocusPolicy(Qt.NoFocus)
        self.setAccessibleName(label)
        self.setToolTip(f"{label}: open the event log")
        self.icon_name = icon_name
        self.setProperty("mono", True)
        self.set_value(0)

    def set_value(self, quantity: int) -> None:
        self.setText(str(quantity))
        self.setProperty("empty", quantity == 0)
        st = self.style()
        st.unpolish(self)
        st.polish(self)

    def paint_icon(self, color: str, px: int) -> None:
        self.setIcon(QIcon(icon_pixmap(self.icon_name, color, px)))
        self.setIconSize(QSize(px, px))


class TopBar(QFrame):
    """Üst bant: makine durumu karosu, hücre kimliği, mesaj alanı, kamera
    lambası, alarm sayaçları, saat. Karoyu `ton_ver(durum_alani, ton)` boyar."""

    alarm_requested = Signal()

    def __init__(
        self, hmi_cfg: Mapping[str, Any], cell_name: str, mode_name: str,
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self.setObjectName("bar")
        dimension = lambda name: int(settings.get(hmi_cfg, f"dimensions.{name}"))  # noqa: E731
        self.setFixedHeight(dimension("bar_px"))
        h = QHBoxLayout(self)
        h.setContentsMargins(0, 0, 16, 0)
        h.setSpacing(0)

        def label(text: str, obj: str, mono: bool = False) -> QLabel:
            e = QLabel(text)
            e.setObjectName(obj)
            if mono:
                e.setProperty("mono", True)
            return e

        # Makine durumu: bandın en sol, en belirgin yeri.
        self.status_area = QFrame()
        self.status_area.setObjectName("statusArea")
        self.status_area.setFixedWidth(dimension("status_area_px"))
        d = QVBoxLayout(self.status_area)
        d.setContentsMargins(18, 0, 12, 0)
        d.setSpacing(1)
        d.addStretch(1)
        self.machine_word = label("", "statusWord")
        self.machine_word.setAccessibleName("Machine status")
        self.machine_detail = label("", "statusSub")
        d.addWidget(self.machine_word)
        d.addWidget(self.machine_detail)
        d.addStretch(1)
        h.addWidget(self.status_area)

        identity = QVBoxLayout()
        identity.setSpacing(1)
        identity.addStretch(1)
        identity.addWidget(label(cell_name, "barTitle"))
        self.mode_label = label(mode_name, "barSecondary")
        identity.addWidget(self.mode_label)
        identity.addStretch(1)
        identity_box = QWidget()
        identity_box.setLayout(identity)
        h.addSpacing(18)
        h.addWidget(identity_box)
        h.addSpacing(18)

        # Mesaj alanı: üst bandın ortasında, beyaz alan (referanstaki "görev"
        # kutusu gibi). Ayrı bir şerit değil, bandın parçası.
        self.message_box = QFrame()
        self.message_box.setObjectName("message")
        self.message_box.setFixedHeight(dimension("bar_px") - 20)
        mode_layout = QHBoxLayout(self.message_box)
        mode_layout.setContentsMargins(14, 0, 14, 0)
        self.message_text = label("", "messageText")
        self.message_text.setAccessibleName("Status message")
        self.message_text.setWordWrap(True)
        mode_layout.addWidget(self.message_text, 1)
        h.addWidget(self.message_box, 1)
        h.addSpacing(18)

        self.camera_lamp = Indicator(dimension("lamp_px"))
        h.addWidget(self.camera_lamp)
        h.addSpacing(8)
        h.addWidget(label("Camera", "barValue"))
        h.addSpacing(16)
        h.addWidget(self._separator(dimension("bar_px")))
        h.addSpacing(10)

        # Alarm sayaçları: olay kaydındaki gerçek sayılar.
        self.alarm_bad = AlarmCounter("error", "bad", "Defects and errors")
        self.alarm_caution = AlarmCounter("warning", "caution", "To recheck")
        self.alarm_info = AlarmCounter("info", "info", "Info")
        for s in (self.alarm_bad, self.alarm_caution, self.alarm_info):
            s.clicked.connect(self.alarm_requested)
            h.addWidget(s)
        h.addSpacing(10)
        h.addWidget(self._separator(dimension("bar_px")))
        h.addSpacing(16)

        # Saat iki satır: saat ve tarih (tek satır bandı şişiriyordu).
        time_value = QVBoxLayout()
        time_value.setSpacing(1)
        time_value.addStretch(1)
        self.clock_label = label("", "barValue", mono=True)
        self.clock_label.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        self.date_label = label("", "barSecondary", mono=True)
        self.date_label.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        time_value.addWidget(self.clock_label)
        time_value.addWidget(self.date_label)
        time_value.addStretch(1)
        time_box = QWidget()
        time_box.setLayout(time_value)
        h.addWidget(time_box)

    @staticmethod
    def _separator(bar_px: int) -> QFrame:
        a = QFrame()
        a.setObjectName("barSeparator")
        a.setFixedSize(1, bar_px - 28)
        return a

    def show_alarm(self, bad: int, caution: int, info: int) -> None:
        self.alarm_bad.set_value(bad)
        self.alarm_caution.set_value(caution)
        self.alarm_info.set_value(info)


class BottomNav(QFrame):
    """Alt çubuk: solda sayfa düğmeleri (ikon + etiket), sağda eylem bölgesi.

    Seçili sayfanın düğmesi açık mavi zeminli ve mavi alt çizgili. Eylem
    bölgesine sayfaların kendi düğmeleri konur (`Sayfa.eylemler`); yalnız
    açık sayfanınkiler görünür.
    """

    page_chosen = Signal(str)

    def __init__(self, hmi_cfg: Mapping[str, Any], parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.setObjectName("nav")
        self.setFixedHeight(int(settings.get(hmi_cfg, "dimensions.nav_px")))
        self._h = QHBoxLayout(self)
        self._h.setContentsMargins(8, 0, 12, 0)
        self._h.setSpacing(2)
        self._group = QButtonGroup(self)
        self._group.setExclusive(True)
        self._buttons: dict[str, QToolButton] = {}
        self._actions: dict[str, tuple[QAbstractButton, ...]] = {}
        self._h.addStretch(1)

        self.action_area = QFrame()
        self.action_area.setObjectName("actionArea")
        eh = QHBoxLayout(self.action_area)
        eh.setContentsMargins(0, 0, 0, 0)
        eh.setSpacing(10)
        self._action_layout = eh
        self._h.addWidget(self.action_area)
        self._button_order = 0

    def add_page(self, page: Page, normal_color: str, selected_color: str, icon_px: int) -> None:
        button = QToolButton()
        button.setObjectName("navKey")
        button.setText(page.title_text)
        button.setCheckable(True)
        button.setToolButtonStyle(Qt.ToolButtonTextUnderIcon)
        button.setFocusPolicy(Qt.NoFocus)
        button.setAccessibleName(f"{page.title_text} page")
        icon = QIcon()
        icon.addPixmap(icon_pixmap(page.icon, normal_color, icon_px), QIcon.Normal, QIcon.Off)
        icon.addPixmap(icon_pixmap(page.icon, selected_color, icon_px), QIcon.Normal, QIcon.On)
        button.setIcon(icon)
        button.setIconSize(QSize(icon_px, icon_px))
        button.setMinimumWidth(104)
        button.setFixedHeight(self.height())
        button.clicked.connect(lambda _=False, a=page.key: self.page_chosen.emit(a))
        self._group.addButton(button)
        # Düğmeler eylem bölgesinden ÖNCE, soldan sağa sırayla: iki ucu
        # (germe + bölge) sonda bırakmak için araya eklenir.
        self._h.insertWidget(self._button_order, button)
        self._button_order += 1
        self._buttons[page.key] = button
        self._actions[page.key] = page.actions_list
        for e in page.actions_list:
            self._action_layout.addWidget(e)
            e.hide()

    def select(self, key: str) -> None:
        for name, button in self._buttons.items():
            button.setChecked(name == key)
        for name, actions_list in self._actions.items():
            for e in actions_list:
                e.setVisible(name == key)
        self.action_area.setVisible(bool(self._actions.get(key)))

    def keys_list(self) -> list[str]:
        return list(self._buttons)

    def button(self, key: str) -> QToolButton:
        return self._buttons[key]


class PageStack(QStackedWidget):
    """Sayfaları anahtarla tutar; gizli sayfa yeniden çizilmez (Qt yığını)."""

    def __init__(self, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self._pages: dict[str, Page] = {}

    def add(self, page: Page) -> None:
        if page.key in self._pages:
            raise ValueError(f"page added twice: {page.key}")
        self._pages[page.key] = page
        self.addWidget(page)

    def select(self, key: str) -> Page:
        page = self._pages[key]
        self.setCurrentWidget(page)
        page.seen_flag()
        return page

    def page(self, key: str) -> Page:
        return self._pages[key]

    def current_key(self) -> Optional[str]:
        w = self.currentWidget()
        return w.key if isinstance(w, Page) else None
