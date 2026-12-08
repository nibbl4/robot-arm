"""Shell of the operator screen: top bar, page area, bottom navigation.

The window is no longer one piece: the shell stays fixed and pages are plugged
into it. Adding a page does not touch the shell: write a class from `Page`, add
its name to the `operator.hmi.pages` list, and its button appears in the bottom
navigation by itself. No button is added for a page that does not work (no fake
screen).

This file makes no decision and knows no process logic: it takes texts, numbers
and tones from outside. Colours and sizes come from the `operator.hmi` settings
(`hmi_qss` in ui/formatting.py); there is no constant colour here. It does not
see cv2.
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

# : Location of the icon files (`assets/icons` from the repository root). Turned into
# : an absolute path to avoid the relative path trap of Qt (ui/fonts.py).
ICON_DIRECTORY = Path(__file__).resolve().parent.parent / "assets" / "icons"


def icon_pixmap(name: str, color: str, px: int) -> QPixmap:
    """Draws `assets/icons/<name>.svg` in the given colour.

    The line icons are written with `currentColor`; the colour is written in at load
    time, so the icon colour comes from the theme too and no separate file is needed
    for dark and light. If the file is missing or broken it raises an error instead of
    silently giving an empty icon: a navigation button left without an icon would be a
    silent breakage.
    """
    path = ICON_DIRECTORY / f"{name}.svg"
    if not path.is_file():
        raise FileNotFoundError(f"icon not found: {path}")
    svg = path.read_text(encoding="utf-8").replace("currentColor", QColor(color).name())
    painter = QSvgRenderer(svg.encode("utf-8"))
    if not painter.isValid():
        raise ValueError(f"broken icon file: {path}")
    scale = 2  # stay sharp on high resolution screens
    pixmap_out = QPixmap(px * scale, px * scale)
    pixmap_out.fill(Qt.transparent)
    fill_color = QPainter(pixmap_out)
    painter.render(fill_color)
    fill_color.end()
    pixmap_out.setDevicePixelRatio(scale)
    return pixmap_out


def set_tone(part: QWidget, tone: str) -> None:
    """Writes the `tone` property and repaints the part and its children.

    `unpolish/polish` on the root part alone is not enough: child labels coloured
    according to the parent's tone stayed in the old colour (measured: "FAIL" came out
    in grey text on a red background).
    """
    part.setProperty("tone", tone)
    for w in (part, *part.findChildren(QWidget)):
        st = w.style()
        st.unpolish(w)
        st.polish(w)
        w.update()


class Indicator(QWidget):
    """Small solid colour square: the camera/connection lamp."""

    def __init__(self, edge_px: int, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.setFixedSize(edge_px, edge_px)
        self._color = QColor("#808080")

    def set_color(self, color: str) -> None:
        self._color = QColor(color)
        self.update()

    def paintEvent(self, event) -> None:  # noqa: N802 — Qt name
        fill_color = QPainter(self)
        fill_color.fillRect(self.rect(), self._color)


def make_panel(
    hmi_cfg: Mapping[str, Any], title_text: str, camera: bool = False
) -> tuple[QFrame, QVBoxLayout, QLabel]:
    """A section with a title row: (frame, body layout, meta label).

    A thin blue line on top (`dimensions.panel_line_px`), the title in normal case; no
    shadow, gradient or large corner. Widgets are added to the body through the
    layout.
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
    """A page plugged into the shell.

    `key`: name in settings and navigation identity. `title`: navigation label.
    `icon`: `assets/icons/<icon>.svg`. `actions`: buttons shown in the action area at
    the right of the bottom bar while the page is open (otherwise the area stays
    empty).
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
        """Called when the page comes to the front (for things like refreshing a list)."""


class AlarmCounter(QPushButton):
    """Small counter in the top bar: icon + number. Emits when clicked."""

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
    """Top bar: machine state tile, cell identity, message area, camera lamp, alarm
    counters, clock. `set_tone(state_area, tone)` paints the tile.
    """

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

        # Machine state: the leftmost and most prominent place of the bar.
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

        # Message area: a white field in the middle of the top bar (like the "task"
        # box in the reference). Not a separate strip but part of the bar.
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

        # Alarm counters: the real numbers from the event log.
        self.alarm_bad = AlarmCounter("error", "bad", "Defects and errors")
        self.alarm_caution = AlarmCounter("warning", "caution", "To recheck")
        self.alarm_info = AlarmCounter("info", "info", "Info")
        for s in (self.alarm_bad, self.alarm_caution, self.alarm_info):
            s.clicked.connect(self.alarm_requested)
            h.addWidget(s)
        h.addSpacing(10)
        h.addWidget(self._separator(dimension("bar_px")))
        h.addSpacing(16)

        # The clock is two lines: time and date (one line made the bar swell).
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
    """Bottom bar: page buttons on the left (icon + label), action area on the right.

    The button of the selected page has a light blue background and a blue underline.
    Pages put their own buttons into the action area (`Page.actions`); only those of
    the open page show.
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
        # Buttons go before the action area, left to right: inserted in between so
        # that the two ends (stretch + area) stay last.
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
    """Holds the pages by key; a hidden page is not redrawn (Qt stack)."""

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
