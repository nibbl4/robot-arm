"""Denetim penceresi testleri — `QT_QPA_PLATFORM=offscreen`, süreç DOĞMADAN.

İşçi sahte: gerçek `DenetimIscisi` `run()` içinde PyBullet süreci doğurur ve
bu testlerin işi pencerenin davranışı, hattın kendisi değil (hat
`app/measure_quality.py` ve elle ekran görüntüsüyle sınandı).
"""

from __future__ import annotations

import importlib.util
import os

import numpy as np
import pytest

from common import settings
from skills import quality
from skills.inspection import FindingRow, InspectionPacket

_HAS_QT = importlib.util.find_spec("PySide6") is not None
requires_qt = pytest.mark.skipif(not _HAS_QT, reason="PySide6 is not installed")


@pytest.fixture(scope="module")
def qapp():
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PySide6.QtWidgets import QApplication

    return QApplication.instance() or QApplication([])


def _fake_worker():
    from PySide6.QtCore import QObject, Signal

    class Fake(QObject):
        ready = Signal(float, object)
        result = Signal(object)
        failed = Signal(str)
        recipe_changed = Signal(str, int)

        def __init__(self):
            super().__init__()
            self.requests = []
            self.recipe_requests = []
            self.was_closed = False

        def start(self):
            pass

        def isRunning(self):  # noqa: N802
            return True

        def wait(self, ms=0):
            return True

        def shut_down(self):
            self.was_closed = True

        def inspect(self, scenario=None):
            self.requests.append(scenario)

        def change_recipe(self, path):
            self.recipe_requests.append(path)

    return Fake()


def _window(qapp, theme="dark"):
    from ui.inspection_window import InspectionWindow

    cell_cfg = settings.load("cell.yaml")
    cell_cfg["operator"]["qt"]["theme"] = theme
    worker = _fake_worker()
    return InspectionWindow({}, cell_cfg, {}, worker=worker), worker


def _packet(verdict, findings=(), reason="ok"):
    frame = np.zeros((48, 64, 3), dtype=np.uint8)
    return InspectionPacket(frame, verdict, reason, "", tuple(findings), 0.0, 0.5)


@requires_qt
def test_inspect_button_disabled_before_connect(qapp):
    window_obj, worker = _window(qapp)
    assert not window_obj._inspect_button.isEnabled()
    window_obj._inspect_requested()  # kısayol / tıklama yine de bir şey göndermemeli
    assert worker.requests == []


@requires_qt
def test_ready_enables_button_and_request_goes(qapp):
    window_obj, worker = _window(qapp)
    worker.ready.emit(1.2, ["intact", "pin_missing"])
    assert window_obj._inspect_button.isEnabled()
    assert window_obj._scenario.count() == 2  # simülasyonda parça seçici görünür
    window_obj._scenario.setCurrentIndex(1)
    window_obj._inspect_requested()
    assert worker.requests == ["pin_missing"]
    # Denetim sürerken ikinci istek gönderilmez, düğme kilitli.
    assert not window_obj._inspect_button.isEnabled()
    window_obj._inspect_requested()
    assert worker.requests == ["pin_missing"]


@requires_qt
def test_real_cell_hides_part_picker(qapp):
    window_obj, worker = _window(qapp)
    worker.ready.emit(0.5, [])  # parca_sahnesi None -> senaryo listesi boş
    assert window_obj._scenario.count() == 0
    assert window_obj._scenario.isHidden()
    window_obj._inspect_requested()
    assert worker.requests == [None]


@requires_qt
@pytest.mark.parametrize("theme", ["dark", "light"])
def test_verdicts_shown_on_screen_in_both_themes(qapp, theme):
    window_obj, worker = _window(qapp, theme)
    worker.ready.emit(0.1, [])

    worker.result.emit(_packet(quality.VERDICT_PASS))
    assert window_obj._verdict.text() == "PASS"
    assert window_obj._verdict.property("tone") == "good"
    assert window_obj._status_area.property("tone") == "good"
    assert window_obj._defects.count() == 0

    defect = FindingRow("screw_1_1", "screw", quality.FINDING_NOT_DRILLED, None, None, "")
    worker.result.emit(_packet(quality.VERDICT_FAIL, [defect]))
    assert window_obj._verdict.text() == "FAIL"
    assert window_obj._verdict.property("tone") == "bad"
    assert window_obj._status_area.property("tone") == "bad"
    assert window_obj._defects.count() == 1
    assert "not drilled" in window_obj._defects.text(0)

    worker.result.emit(_packet(quality.VERDICT_RECHECK, reason=quality.REASON_SATURATION))
    assert window_obj._verdict.text() == "RECHECK"
    assert window_obj._verdict.property("tone") == "caution"
    assert "bright" in window_obj._description.text()
    # Önceki denetimin kusur listesi yeni hükümde KALMAZ.
    assert window_obj._defects.count() == 0

    assert "Parts inspected: 3" in window_obj._counter_label.text()
    window_obj._reset_counters()
    assert "Parts inspected: 0" in window_obj._counter_label.text()


@requires_qt
def test_hole_table_paints_defect_only_in_its_cell(qapp):
    """Renk durum anlatır: tablo nötr, yalnız kusurlu hücre ve sonuç boyanır."""
    window_obj, worker = _window(qapp)
    worker.ready.emit(0.1, [])
    healthy = FindingRow("pin_0", "pin", quality.FINDING_OK, 0.04, 12.0, "")
    shifted = FindingRow("screw_2", "screw", quality.FINDING_SHIFTED, 3.9, 12.1, "")
    worker.result.emit(_packet(quality.VERDICT_FAIL, [healthy, shifted]))

    t = window_obj._table
    assert t.rowCount() == 2
    assert [t.item(0, j).text() for j in range(6)] == ["1", "pin_0", "pin", "0.04", "12.0", "Good"]
    assert t.item(1, 3).text() == "3.90"
    assert t.item(1, 0).text() == "2"  # numara kadrajdaki rozetle aynı
    background = lambda s, j: t.item(s, j).background().color().name()  # noqa: E731
    bad_ground = window_obj._r["bad_ground"]
    # Kusurlu satırda yalnız sapma ve sonuç boyanır...
    assert background(1, 3) == bad_ground and background(1, 5) == bad_ground
    assert background(1, 1) != bad_ground and background(1, 4) != bad_ground
    # ...sağlam satır tamamen nötr.
    assert all(background(0, j) != bad_ground for j in range(6))


@requires_qt
def test_window_font_is_really_ibm_plex(qapp):
    """Qt istenen yazıyı bulamazsa SESSİZCE başka yazıya düşer; ölçülen budur."""
    from PySide6.QtGui import QFontInfo

    window_obj, _ = _window(qapp)
    window_obj.show()
    qapp.processEvents()
    main_font = QFontInfo(window_obj._description.font()).family()
    mono = QFontInfo(window_obj._clock_label.font()).family()
    verdict = window_obj._verdict
    verdict.ensurePolished()
    assert main_font == "IBM Plex Sans", main_font
    assert mono == "IBM Plex Mono", mono
    assert QFontInfo(verdict.font()).family() == "IBM Plex Sans"
    window_obj.close()


@requires_qt
def test_machine_status_stages_reach_banner(qapp):
    window_obj, worker = _window(qapp)
    assert window_obj._machine_word.text() == "CONNECTING"
    worker.ready.emit(0.1, [])
    assert window_obj._machine_word.text() == "READY"
    window_obj._inspect_requested()
    assert window_obj._machine_word.text() == "INSPECTING"
    assert window_obj._status_area.property("tone") == "running"
    worker.failed.emit("RuntimeError: no camera")
    assert window_obj._machine_word.text() == "ERROR"
    assert window_obj._status_area.property("tone") == "bad"


@requires_qt
def test_error_reenables_button(qapp):
    window_obj, worker = _window(qapp)
    worker.ready.emit(0.1, [])
    window_obj._inspect_requested()
    assert not window_obj._inspect_button.isEnabled()
    worker.failed.emit("RuntimeError: no camera")
    assert window_obj._inspect_button.isEnabled()
    assert "no camera" in window_obj._state.text()


@requires_qt
def test_closing_shuts_down_worker(qapp):
    window_obj, worker = _window(qapp)
    window_obj.close()
    assert worker.was_closed


@requires_qt
def test_accessible_names_complete(qapp):
    """Ekran okuyucu ve test için: her etkileşimli parçanın adı var."""
    window_obj, _ = _window(qapp)
    for part in (
        window_obj._frame_view,
        window_obj._verdict,
        window_obj._defects,
        window_obj._inspect_button,
        window_obj._reset_button,
        window_obj._scenario,
    ):
        assert part.accessibleName(), part


@requires_qt
def test_defect_list_shares_table_numbers_and_collapses_when_empty(qapp):
    window_obj, worker = _window(qapp)
    window_obj.show()
    worker.ready.emit(0.1, [])
    worker.result.emit(_packet(quality.VERDICT_PASS))
    assert window_obj._defects.isHidden(), "the list takes up space with no defect"

    healthy = FindingRow("pin_0", "pin", quality.FINDING_OK, 0.04, 12.0, "")
    shifted = FindingRow("screw_1_1", "screw", quality.FINDING_SHIFTED, 1.9, 12.0, "")
    worker.result.emit(_packet(quality.VERDICT_FAIL, [healthy, shifted]))
    assert not window_obj._defects.isHidden()
    assert window_obj._defects.count() == 1
    # Kusurlu delik tabloda 2. satır; kusur satırı da onu 2 diye gösteriyor.
    assert window_obj._table.item(1, 0).text() == "2"
    badge = window_obj._defects.findChildren(type(window_obj._verdict), "numberBadge")
    assert [r.text() for r in badge] == ["2"]
    window_obj.close()


@requires_qt
def test_quality_badge_small_and_status_large_once(qapp):
    """Aynı büyüklükte iki durum kutusu yok: büyük kelime yalnız bantta, kalite
    panelinde rozet (yükseklik bandın durum alanının çok altında)."""
    window_obj, worker = _window(qapp)
    window_obj.show()
    qapp.processEvents()
    worker.ready.emit(0.1, [])
    worker.result.emit(_packet(quality.VERDICT_PASS))
    qapp.processEvents()
    assert window_obj._verdict.height() < window_obj._status_area.height()
    assert window_obj._machine_word.text() == window_obj._verdict.text() == "PASS"
    window_obj.close()


@requires_qt
def test_defective_cell_background_painted_on_screen(qapp):
    """GÖRÜNTÜDEN ölçülür, modelden değil. Stil dosyasındaki `::item` kuralı
    Qt'nin hücre zemini çizimini sessizce kapatıyordu: model doğruydu
    (`item.background()`), ekrandaki piksel panel rengiydi. Bu test render
    edilmiş pikseli okur."""
    window_obj, worker = _window(qapp)
    window_obj.show()
    worker.ready.emit(0.1, [])
    healthy = FindingRow("pin_0", "pin", quality.FINDING_OK, 0.04, 12.0, "")
    shifted = FindingRow("screw_2", "screw", quality.FINDING_SHIFTED, 3.9, 12.1, "")
    worker.result.emit(_packet(quality.VERDICT_FAIL, [healthy, shifted]))
    qapp.processEvents()

    t = window_obj._table
    img_obj = t.viewport().grab().toImage()

    def pixel(row, col):
        box = t.visualItemRect(t.item(row, col))
        return img_obj.pixelColor(box.left() + 3, box.top() + 3).name()

    bad_ground = window_obj._r["bad_ground"].lower()
    panel = window_obj._r["panel"].lower()
    assert pixel(1, 3) == bad_ground, "the defective error cell was not painted"
    assert pixel(1, 5) == bad_ground, "the defective result cell was not painted"
    assert pixel(0, 3) == panel and pixel(0, 5) == panel, "a good row must be neutral"
    window_obj.close()


@requires_qt
def test_table_rows_fill_area_without_exceeding_cap(qapp):
    window_obj, worker = _window(qapp)
    window_obj.show()
    worker.ready.emit(0.1, [])
    findings = [
        FindingRow(f"screw_{i}", "screw", quality.FINDING_OK, 0.02, 12.0, "") for i in range(6)
    ]
    worker.result.emit(_packet(quality.VERDICT_PASS, findings))
    qapp.processEvents()
    hmi = settings.get(settings.load("cell.yaml"), "operator.hmi")
    base = int(settings.get(hmi, "dimensions.table_row_px"))
    ceiling = int(settings.get(hmi, "dimensions.max_table_row_px"))
    highs = {window_obj._table.rowHeight(i) for i in range(6)}
    assert len(highs) == 1 and base <= highs.pop() <= ceiling
    window_obj.close()


@requires_qt
def test_no_result_shows_explanation_instead_of_table(qapp):
    window_obj, worker = _window(qapp)
    window_obj.show()
    assert window_obj._table.isHidden() and not window_obj._table_empty.isHidden()
    worker.ready.emit(0.1, [])
    worker.result.emit(
        _packet(quality.VERDICT_PASS, [FindingRow("v", "screw", quality.FINDING_OK, 0.0, 12.0, "")])
    )
    assert not window_obj._table.isHidden() and window_obj._table_empty.isHidden()
    window_obj.close()


@requires_qt
def test_quality_panel_shrinks_when_defect_list_hidden(qapp):
    """Kusurlu parçadan sağlam parçaya geçince boşalan yükseklik tablo paneline
    gitmeli. Kök yerleşimi `activate()` etmek yetmiyordu: panel kusurlu
    parçadaki boyunda (129 px) donuyordu, olması gereken 84 px'ti."""
    window_obj, worker = _window(qapp)
    window_obj.resize(1280, 800)
    window_obj.show()
    qapp.processEvents()
    worker.ready.emit(0.1, [])
    good = [FindingRow(f"screw_{i}", "screw", quality.FINDING_OK, 0.02, 12.0, "") for i in range(6)]
    shifted = good[:5] + [FindingRow("screw_5", "screw", quality.FINDING_SHIFTED, 1.9, 12.0, "")]

    def panel_length():
        w = window_obj._verdict
        while w is not None and w.objectName() != "panel":
            w = w.parentWidget()
        qapp.processEvents()
        return w.height()

    worker.result.emit(_packet(quality.VERDICT_FAIL, shifted))
    defective = panel_length()
    worker.result.emit(_packet(quality.VERDICT_PASS, good))
    healthy = panel_length()
    assert healthy < defective - 20, (healthy, defective)
    # Sağlam parçada panelin boyu, ilk sağlam sonuçtakiyle aynı olmalı.
    window_obj.close()


# --- kabuk: sayfalar, gezinti, alarm sayaçları, olay kaydı -----------------


def _defective():
    return FindingRow("screw_1_1", "screw", quality.FINDING_NOT_DRILLED, None, None, "")


@requires_qt
def test_pages_come_from_config_and_have_nav_buttons(qapp):
    window_obj, _ = _window(qapp)
    from_config = [
        str(a) for a in settings.get(settings.load("cell.yaml"), "operator.hmi.pages")
    ]
    assert window_obj._nav.keys_list() == from_config
    assert from_config == ["inspection", "teaching", "events"]
    assert window_obj._stack.current_key() == "inspection"
    window_obj.close()


@requires_qt
def test_nav_button_changes_page_and_action_area(qapp):
    window_obj, _ = _window(qapp)
    # Offscreen pencere gösterilmemiş: `isVisible` yerine açıkça gizlenmedi mi.
    window_obj._nav.button("events").click()
    assert window_obj._stack.current_key() == "events"
    assert window_obj._nav.button("events").isChecked()
    assert window_obj._inspect_button.isHidden() and window_obj._reset_button.isHidden()
    assert window_obj._nav.action_area.isHidden()
    window_obj._nav.button("inspection").click()
    assert window_obj._stack.current_key() == "inspection"
    assert not window_obj._inspect_button.isHidden() and not window_obj._reset_button.isHidden()
    window_obj.close()


@requires_qt
def test_enter_on_other_page_does_not_inspect(qapp):
    window_obj, worker = _window(qapp)
    worker.ready.emit(0.1, [])
    window_obj._nav.button("events").click()
    window_obj._inspect_requested()  # Enter kısayolunun çağırdığı yer
    assert worker.requests == []
    window_obj._nav.button("inspection").click()
    window_obj._inspect_requested()
    assert worker.requests == [None]
    window_obj.close()


@requires_qt
def test_event_log_and_alarm_counters_agree(qapp):
    window_obj, worker = _window(qapp)
    worker.ready.emit(0.1, [])
    worker.result.emit(_packet(quality.VERDICT_PASS))
    worker.result.emit(_packet(quality.VERDICT_FAIL, [_defective()]))
    worker.result.emit(_packet(quality.VERDICT_RECHECK, reason=quality.REASON_SATURATION))
    worker.failed.emit("camera lost")

    events = window_obj._events
    assert [s.kind for s in events.lines()] == [
        "Info",
        "Verdict",
        "Verdict",
        "Verdict",
        "Error",
    ]
    # kırmızı: KALDI + hata, sarı: TEKRAR BAK, mavi: bağlantı bilgisi + GEÇTİ
    assert events.numbers() == (2, 1, 2)
    b = window_obj._top_bar
    assert (b.alarm_bad.text(), b.alarm_caution.text(), b.alarm_info.text()) == ("2", "1", "2")
    # En yeni en üstte.
    assert "camera lost" in events._table.item(0, 2).text()
    window_obj.close()


@requires_qt
def test_clicking_alarm_counter_opens_events(qapp):
    window_obj, _ = _window(qapp)
    window_obj._top_bar.alarm_bad.click()
    assert window_obj._stack.current_key() == "events"
    window_obj.close()


@requires_qt
def test_event_log_keeps_to_max_count(qapp):
    from ui import formatting
    from ui import inspection_view as g
    from ui.event_page import EventPage

    hmi = settings.get(settings.load("cell.yaml"), "operator.hmi")
    from ui import fonts

    fonts.load(hmi)
    page = EventPage(hmi, formatting.hmi_palette(hmi, "light"), 3)
    for i in range(5):
        page.add(g.error_event(f"event {i}"))
    assert len(page.lines()) == 3 == page._table.rowCount()
    assert page._table.item(0, 2).text() == "event 4"  # en yeni üstte
    assert page.lines()[0].text == "event 2"  # en eskiler silindi


@requires_qt
def test_large_metrics_filled_from_packet(qapp):
    window_obj, worker = _window(qapp)
    worker.ready.emit(0.1, [])
    assert [d.text() for d in window_obj._metric_values] == ["—", "—"]
    shifted = FindingRow("screw_1_1", "screw", quality.FINDING_SHIFTED, 1.97, 13.2, "")
    good = FindingRow("screw_0_1", "screw", quality.FINDING_OK, 0.03, 13.3, "")
    worker.result.emit(_packet(quality.VERDICT_FAIL, [good, shifted]))
    assert [d.text() for d in window_obj._metric_values] == ["1.97", "1"]
    window_obj.close()


@requires_qt
def test_unknown_or_missing_page_setting_blocks_window(qapp):
    from ui.inspection_window import InspectionWindow

    for items_list, part in (
        (["inspection", "no_such_page"], "unknown"),
        (["events"], "inspection"),
    ):
        cfg = settings.load("cell.yaml")
        cfg["operator"]["hmi"]["pages"] = items_list
        with pytest.raises(ValueError, match=part):
            InspectionWindow({}, cfg, {}, worker=_fake_worker())


@requires_qt
def test_icon_files_exist_and_load(qapp):
    from ui import hmi_shell

    for name in ("inspection", "events", "camera", "error", "warning", "info"):
        pixmap_out = hmi_shell.icon_pixmap(name, "#1f56a3", 24)
        assert not pixmap_out.isNull()
    with pytest.raises(FileNotFoundError):
        hmi_shell.icon_pixmap("no_such_icon", "#000000", 24)


@requires_qt
def test_icon_color_is_applied(qapp):
    """`currentColor` yerine verilen renk yazılmalı; yoksa ikon siyah çıkar ve
    koyu temada görünmez olurdu."""
    from ui import hmi_shell

    img = hmi_shell.icon_pixmap("error", "#ff0000", 24).toImage()
    red_pixels = sum(
        1 for x in range(img.width()) for y in range(img.height())
        if img.pixelColor(x, y).alpha() > 200 and img.pixelColor(x, y).red() > 200
        and img.pixelColor(x, y).green() < 60
    )
    assert red_pixels > 20, red_pixels


# --- tek pencere: sekmeler, bağlantı sahipliği, tarif seçimi ---------------


def _fake_teaching_content():
    from PySide6.QtCore import Signal
    from PySide6.QtWidgets import QWidget

    class FakeContent(QWidget):
        busy_changed = Signal(bool)
        recipe_saved = Signal(object)

        def __init__(self):
            super().__init__()
            self.busy = False
            self.was_closed = 0

        def is_busy(self):
            return self.busy

        def shut_down(self):
            self.was_closed += 1

    return FakeContent()


def _single_window(qapp):
    """(pencere, doğan denetim işçileri, sahte öğretme içi)."""
    from ui.inspection_window import InspectionWindow

    cell_cfg = settings.load("cell.yaml")
    workers = []
    paths = []

    def factory_fn(path):
        paths.append(path)
        worker = _fake_worker()
        workers.append(worker)
        return worker

    window_obj = InspectionWindow({}, cell_cfg, {}, worker_factory=factory_fn)
    fake_content = _fake_teaching_content()
    window_obj._teaching._factory = lambda: fake_content
    window_obj._paths = paths
    return window_obj, workers, fake_content


def _ready(window_obj, worker):
    worker.ready.emit(0.5, [])


@requires_qt
def test_tab_order_inspection_teaching_events(qapp):
    window_obj, _, _ = _single_window(qapp)
    assert window_obj._nav.keys_list() == ["inspection", "teaching", "events"]
    assert window_obj._stack.current_key() == "inspection"


@requires_qt
def test_teaching_tab_closes_inspection_and_return_reopens(qapp):
    window_obj, workers, fake_content = _single_window(qapp)
    _ready(window_obj, workers[0])

    window_obj._page_requested("teaching")
    assert workers[0].was_closed
    assert window_obj._stack.current_key() == "teaching"
    assert window_obj._worker is None  # hiçbir an iki bağlantı yok

    window_obj._page_requested("inspection")
    assert fake_content.was_closed == 1
    assert len(workers) == 2 and window_obj._worker is workers[1]
    assert window_obj._stack.current_key() == "inspection"
    assert not window_obj._inspect_button.isEnabled()  # yeni bağlantı kurulana kadar


@requires_qt
def test_late_signal_from_old_worker_ignored(qapp):
    window_obj, workers, _ = _single_window(qapp)
    _ready(window_obj, workers[0])
    window_obj._page_requested("teaching")
    workers[0].ready.emit(0.1, [])  # kopuk işçi: dinlenmemeli
    assert not window_obj._ready


@requires_qt
def test_teaching_tab_locked_while_inspecting(qapp):
    window_obj, workers, _ = _single_window(qapp)
    _ready(window_obj, workers[0])
    window_obj._inspect_requested()
    assert not window_obj._nav.button("teaching").isEnabled()
    assert window_obj._nav.button("events").isEnabled()  # olaylar hep açık
    window_obj._page_requested("teaching")  # tıklama gelse bile geçmez
    assert window_obj._stack.current_key() == "inspection" and not workers[0].was_closed
    workers[0].result.emit(_packet(quality.VERDICT_PASS))
    assert window_obj._nav.button("teaching").isEnabled()


@requires_qt
def test_inspection_tab_locked_while_measuring(qapp):
    window_obj, workers, fake_content = _single_window(qapp)
    _ready(window_obj, workers[0])
    window_obj._page_requested("teaching")
    assert window_obj._machine_word.text() == "PART TEACHING"
    fake_content.busy = True
    fake_content.busy_changed.emit(True)
    assert window_obj._machine_word.text() == "MEASURING"
    assert not window_obj._nav.button("inspection").isEnabled()
    window_obj._page_requested("inspection")
    assert window_obj._stack.current_key() == "teaching"
    fake_content.busy = False
    fake_content.busy_changed.emit(False)
    assert window_obj._nav.button("inspection").isEnabled()
    assert window_obj._machine_word.text() == "PART TEACHING"


@requires_qt
def test_enter_on_teaching_tab_does_not_inspect(qapp):
    window_obj, workers, _ = _single_window(qapp)
    _ready(window_obj, workers[0])
    window_obj._page_requested("teaching")
    window_obj._inspect_requested()
    assert workers[0].requests == []


@requires_qt
def test_events_tab_does_not_change_owner(qapp):
    window_obj, workers, _ = _single_window(qapp)
    _ready(window_obj, workers[0])
    window_obj._page_requested("events")
    window_obj._page_requested("inspection")
    assert len(workers) == 1 and not workers[0].was_closed


@requires_qt
def test_closing_shuts_both_sides(qapp):
    window_obj, workers, fake_content = _single_window(qapp)
    window_obj._page_requested("teaching")
    window_obj._page_requested("inspection")
    window_obj.close()
    assert fake_content.was_closed >= 2 and workers[-1].was_closed


@requires_qt
def test_saved_recipe_selected_and_new_worker_uses_it(qapp, tmp_path):
    window_obj, workers, fake_content = _single_window(qapp)
    _ready(window_obj, workers[0])
    window_obj._page_requested("teaching")
    path = tmp_path / "parts" / "new_plate.yaml"
    fake_content.recipe_saved.emit(path)
    assert window_obj._recipe_picker.currentData() == "parts/new_plate.yaml"
    assert window_obj._recipe_picker.currentText() == "new_plate"
    window_obj._page_requested("inspection")
    assert window_obj._paths[-1] == "parts/new_plate.yaml"
    assert any("New part saved: new_plate." in o.text for o in window_obj._events._rows)


@requires_qt
def test_recipe_choice_goes_to_worker_and_locks_until_reply(qapp):
    window_obj, workers, _ = _single_window(qapp)
    _ready(window_obj, workers[0])
    picker = window_obj._recipe_picker
    order = next(
        i for i in range(picker.count()) if picker.itemData(i) != window_obj._active_recipe
    )
    new = picker.itemData(order)
    picker.setCurrentIndex(order)
    window_obj._recipe_selected(order)
    assert workers[0].recipe_requests == [new]
    assert not window_obj._inspect_button.isEnabled()
    workers[0].recipe_changed.emit("x", 6)
    assert window_obj._inspect_button.isEnabled()
    assert window_obj._active_recipe == new


@requires_qt
def test_broken_recipe_choice_reverts(qapp):
    window_obj, workers, _ = _single_window(qapp)
    _ready(window_obj, workers[0])
    old = window_obj._active_recipe
    picker = window_obj._recipe_picker
    order = next(i for i in range(picker.count()) if picker.itemData(i) != old)
    picker.setCurrentIndex(order)
    window_obj._recipe_selected(order)
    workers[0].failed.emit("SettingsError: broken")
    assert picker.currentData() == old
    assert window_obj._active_recipe == old


@requires_qt
def test_recipe_list_skips_backups_and_sorts(tmp_path):
    from ui import inspection_view

    d = tmp_path / "parts"
    d.mkdir()
    for name in ("b.yaml", "a.yaml", "a.yaml.bak"):
        (d / name).write_text("x: 1\n")
    assert inspection_view.recipe_list(d) == [("a", "parts/a.yaml"), ("b", "parts/b.yaml")]
