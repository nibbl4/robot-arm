"""Öğretme arayüzünün testleri — PENCERE AÇMADAN.

`tests/test_panel.py`'nin kalıbı: *"sınanan şey çizim değil, KARAR
yollarıdır."* Dosyanın büyük kısmı `ui/form.py`'ye bakar ve PySide6
yüklü olmasa bile koşar; yalnız sondaki birkaç test Qt ister ve o da
`QT_QPA_PLATFORM=offscreen` altında, ekrana hiçbir şey çizmeden.

Neden pencereyi sınamıyoruz: pencerenin doğru çizip çizmediği ancak bakarak
anlaşılır ve otomatik test onu taklit ederse hem kırılgan hem yalancı olur.
Sınanabilir olan şudur — hangi girdi ölçümü BAŞLATIR, hangi sonuç kaydı
ENGELLER, seçilen tip tarife AYNEN düşer mi.
"""

from __future__ import annotations

import ast
import importlib.util
import math
import pickle
import re
from pathlib import Path

import pytest

from common import settings
from skills import teaching as core
from ui import form
from vision import teaching as teaching_logic


@pytest.fixture(scope="module")
def vision_cfg() -> dict:
    return settings.load("vision.yaml")


@pytest.fixture(scope="module")
def kinds(vision_cfg: dict) -> dict:
    return core.hole_kinds(vision_cfg)


def _texts(**changes) -> dict[str, str]:
    """Geçerli bir formun metinleri — MİLİMETRE ve DERECE cinsinden."""
    basis = {
        form.NAME: "new_plate",
        form.SIZE_X: "120",
        form.SIZE_Y: "80",
        form.SIZE_Z: "6",
        form.DIAMETER: "12",
        form.DEPTH: "4",
        form.FILLED_PROTRUSION: "2",
        form.YAW_MIN: "-28.65",
        form.YAW_MAX: "28.65",
    }
    basis.update({key: str(value) for key, value in changes.items()})
    return basis


# --- birim çevrimi: ekranda mm, çekirdekte m -----------------------------


def test_millimetres_converted_to_metres(kinds) -> None:
    """Operatör kumpasın gösterdiğini yazar; çekirdek metre görür.

    Çevrimin TEK yeri form modülüdür. İki yerde yapılsaydı biri unutulur ve
    plaka boyu 1000 kat yanlış giderdi — dedektör alan süzgecini geçemez ve
    hata operatöre "plaka bulunamadı" diye görünürdü, yani sebebi hiç
    söylenmezdi.
    """
    declaration, errors = form.build_declaration(_texts(), kinds, "screw", True)
    assert errors == {}
    assert declaration is not None
    assert declaration.size_m == pytest.approx((0.120, 0.080, 0.006))
    assert declaration.diameter_m == pytest.approx(0.012)
    assert declaration.depth_m == pytest.approx(0.004)
    assert declaration.filled_protrusion_m == pytest.approx(0.002)


def test_degrees_converted_to_radians(kinds) -> None:
    declaration, _ = form.build_declaration(_texts(), kinds, "screw", True)
    assert declaration is not None
    lower, upper = declaration.yaw_range_rad
    assert lower == pytest.approx(math.radians(-28.65), abs=1e-9)
    assert upper == pytest.approx(math.radians(28.65), abs=1e-9)


def test_decimal_comma_accepted(kinds) -> None:
    """Türkçe klavyede ondalık ayırıcı virgüldür; reddetmek suni bir engel."""
    declaration, errors = form.build_declaration(_texts(diameter="12,5"), kinds, "screw", True)
    assert errors == {}
    assert declaration is not None
    assert declaration.diameter_m == pytest.approx(0.0125)


# --- doğrulama: geçersiz girdi ölçümü BAŞLATMAZ --------------------------


def test_empty_field_builds_no_declaration(kinds) -> None:
    """Eksik alanla ölçüm başlamamalı.

    Başlasaydı kol yedi saniye gezip döner ve sonunda "boyut yanlış" derdi;
    operatör hatayı ölçüme bağlar, forma değil.
    """
    declaration, errors = form.build_declaration(_texts(diameter=""), kinds, "screw", True)
    assert declaration is None
    assert errors[form.DIAMETER] == form.ERROR_EMPTY


def test_non_numeric_field_caught(kinds) -> None:
    declaration, errors = form.build_declaration(_texts(size_x="twelve"), kinds, "screw", True)
    assert declaration is None
    assert errors[form.SIZE_X] == form.ERROR_NOT_NUMBER


def test_zero_and_negative_dimension_rejected(kinds) -> None:
    """Sıfır kalınlık ya da negatif çap fiziksel olarak yok."""
    for key in (form.SIZE_Z, form.DIAMETER):
        _, errors = form.build_declaration(_texts(**{key: "0"}), kinds, "screw", True)
        assert errors[key] == form.ERROR_NOT_POSITIVE
        _, errors = form.build_declaration(_texts(**{key: "-3"}), kinds, "screw", True)
        assert errors[key] == form.ERROR_NOT_POSITIVE


def test_errors_reported_per_field(kinds) -> None:
    """Tek bir 'geçersiz giriş' mesajı operatörü hangi kutuya bakacağını
    bilmeden bırakır; hata kutunun yanında durmalı."""
    _, errors = form.build_declaration(
        _texts(diameter="", depth="abc"), kinds, "screw", True
    )
    assert set(errors) == {form.DIAMETER, form.DEPTH}


def test_yaw_limits_cannot_be_reversed(kinds) -> None:
    _, errors = form.build_declaration(
        _texts(yaw_min="30", yaw_max="-30"), kinds, "screw", True
    )
    assert errors[form.YAW_MIN] == form.ERROR_YAW_ORDER


def test_unknown_yaw_skips_its_fields(kinds) -> None:
    """Besleme yönü bilinmiyorsa aralık NONE olur, boş liste değil.

    Eşleştirici None'da önceli yok sayar ve simetrik parçada belirsizliği
    RAPORLAR; boş bir aralık verilseydi hiçbir yönelimi kabul etmezdi.
    """
    declaration, errors = form.build_declaration(
        _texts(yaw_low="", yaw_high=""), kinds, "screw", False
    )
    assert errors == {}
    assert declaration is not None
    assert declaration.yaw_range_rad is None


# --- parça adı dosya yoluna giriyor --------------------------------------


@pytest.mark.parametrize("name", ["../cell", "a/b", "plate 2", "plate.yaml", ""])
def test_dangerous_part_name_rejected(kinds, name: str) -> None:
    """Ad doğrudan `config/parts/<ad>.yaml` yoluna giriyor.

    Komut satırında bu operatörün kendi sorumluluğuydu; serbest metin yazılan
    bir formda değil. "../cell" gibi bir ad hücre ayarının üstüne yazardı.
    """
    _, errors = form.build_declaration(_texts(name=name), kinds, "screw", True)
    assert form.NAME in errors


def test_valid_name_accepted(kinds) -> None:
    declaration, errors = form.build_declaration(
        _texts(name="plate-v2_small"), kinds, "screw", True
    )
    assert errors == {}
    assert declaration is not None
    assert core.output_path(declaration.name).name == "plate-v2_small.yaml"


# --- tip beyanı: seçim tarife AYNEN düşer --------------------------------


def _measurement_result(
    accepted: bool = True, spread_m: float = 0.00002, symmetry: bool = False
):
    holes = tuple(
        teaching_logic.MeasuredHole(
            name=f"hole_{order}",
            center_xy_in_part_m=(-0.035 + 0.035 * order, -0.020),
            sightings=12,
            spread_m=spread_m,
            worst_error_m=spread_m * 2,
            measured_diameter_m=0.0133,
        )
        for order in range(3)
    )
    raw = teaching_logic.TeachingResult(
        valid=True,
        reason=teaching_logic.REASON_OK,
        holes=holes,
        round_count=12,
        rejected_clusters=0,
        max_spread_m=spread_m,
    )
    return core.MeasurementResult(
        accepted=accepted,
        reason=teaching_logic.REASON_OK if accepted else teaching_logic.REASON_SPREAD_TOO_LARGE,
        teaching=raw,
        rejected_by_threshold=not accepted,
        symmetry_warning=symmetry,
    )


def test_selected_kind_goes_into_recipe(kinds) -> None:
    """Onay ekranındaki tip seçimi tarifin `tip` alanına aynen düşmeli.

    Tip ÖLÇÜLMEZ, beyan edilir: kamera pim deliği ile vida deliğini ayıramaz.
    Seçim kaybolursa kol gitmemesi gereken deliğe gider ve bu sapma
    ölçüsünde HİÇ görünmez.
    """
    declaration, _ = form.build_declaration(_texts(), kinds, "screw", True)
    assert declaration is not None
    with_selection = form.assign_kinds(declaration, {"hole_0": "pin", "hole_2": "through"})
    recipe = core.to_recipe(with_selection, _measurement_result())

    by_kind = {
        hole["name"]: hole["kind"]
        for hole in recipe["part"]["holes"]["extra_holes"]
    }
    assert by_kind == {"hole_0": "pin", "hole_1": "screw", "hole_2": "through"}


def test_undefined_kind_choice_ignored(kinds) -> None:
    """Katalogda olmayan tip beyana geçmez; varsayılan tip korunur."""
    declaration, _ = form.build_declaration(_texts(), kinds, "screw", True)
    assert declaration is not None
    with_selection = form.assign_kinds(declaration, {"hole_0": "made_up_type"})
    assert with_selection.kind_assignments == {}


def test_kind_catalog_comes_from_config(vision_cfg: dict, kinds: dict) -> None:
    """Katalog kodda sabit DURMAMALI (docs/CODING_RULES.md).

    Arayüzün açılır listesi ile komut satırının kabul ettiği tipler aynı
    kaynaktan gelmezse aynı ad bir yerde geçerli, bir yerde tanımsız olur.
    """
    assert set(kinds) == set(settings.get(vision_cfg, "teaching.hole_kinds"))
    assert any(fields.get("target") for fields in kinds.values())
    source = (_ROOT / "app" / "teach.py").read_text(encoding="utf-8")
    assert '"screw": {"target": True}' not in source


def test_default_kind_is_reachable_by_arm(vision_cfg: dict, kinds: dict) -> None:
    """Varsayılan delik tipinin `hedef` alanı TRUE olmak zorunda.

    2026-09-09'da uçtan uca koşuda yakalanan hatanın bekçisi. Arayüzün açılır
    listesi alfabetik sıralanıyordu ve listenin başına 'gecis' düşüyordu;
    seçili tip o oluyor, öğretilen plakadaki BÜTÜN delikler hedef=false
    tiple yazılıyordu. Sonuç: kol o parçada hiçbir deliğe gitmez
    (skills/targets.py) ve bu hiçbir yerde HATA olarak görünmez —
    senaryo sessizce "0 dokunuş" der, sapma ölçüsü bomboş çıkar.

    Sessiz kalan hatanın testi de sessiz olmamalı: eşik değil, mantık
    kontrolüdür.
    """
    default = str(settings.get(vision_cfg, "teaching.default_hole_kind"))
    assert default in kinds, "the default type is not in the catalogue"
    assert kinds[default].get("target") is True, (
        f"default type {default!r} is not a target; the arm would go to no hole on a taught part "
        "and "
        "nothing would show the error"
    )


# --- Qt: yalnız offscreen, yalnız karar yolları --------------------------

# DİKKAT: modül düzeyinde `importorskip` KULLANILMAZ — dosyanın tamamını
# atlatır ve PySide6 yokken saf karar testleri de sessizce koşmamış olur.
# Atlama yalnız Qt isteyen testlere takılır.
_HAS_QT = importlib.util.find_spec("PySide6") is not None
requires_qt = pytest.mark.skipif(not _HAS_QT, reason="PySide6 is not installed")

_ROOT = Path(__file__).resolve().parent.parent


def test_ui_dependency_must_be_installed() -> None:
    """requirements.txt Qt'yi sabitliyorsa kurulu OLMAK ZORUNDA.

    skipif'li bir takım tuzak taşır: bağımlılık ortamda yoksa bütün Qt
    testleri sessizce atlanır ve yeşil bir koşu hiçbir şey kanıtlamaz —
    CI'da libEGL eksik olsaydı tam olarak bu olurdu. Bu test o sessizliği
    gürültüye çevirir: atlama yalnız Qt'nin bağımlılık listesinde
    OLMADIĞI durumda meşrudur.
    """
    requirements = (_ROOT / "requirements.txt").read_text(encoding="utf-8")
    if "PySide6" not in requirements:
        pytest.skip("Qt is not in the dependency list")
    assert _HAS_QT, (
        "requirements.txt pins PySide6 but it cannot be imported; UI tests would be skipped "
        "silently"
    )


@pytest.fixture(scope="module")
def application():
    """Offscreen QApplication — ekrana hiçbir şey çizilmez."""
    import os

    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PySide6.QtWidgets import QApplication

    existing = QApplication.instance() or QApplication([])
    yield existing


@pytest.fixture
def window_obj(application, vision_cfg: dict):
    from ui.teaching_window import TeachingWindow

    return TeachingWindow(
        settings.load("robot.yaml"), settings.load("cell.yaml"), vision_cfg
    )


@requires_qt
def test_window_builds(window_obj) -> None:
    """Duman testi: Qt gerçekten yüklü ve pencere kurulabiliyor."""
    from ui.teaching_window import PAGE_DECLARATION

    assert window_obj.page() == PAGE_DECLARATION


@requires_qt
def test_invalid_form_does_not_start_measurement(window_obj) -> None:
    """Doğrulama başarısızsa `olc()` HİÇ çağrılmaz ve sayfa değişmez."""
    from ui.teaching_window import PAGE_DECLARATION

    assert window_obj.start_measurement() is False
    assert window_obj.page() == PAGE_DECLARATION


@requires_qt
def test_over_threshold_measurement_cannot_be_saved(window_obj) -> None:
    """Reddedilen ölçümde Kaydet KAPALI ve `kaydet()` dosya yazmaz.

    Kötü bir öğretme dosyaya yazılırsa sonraki bütün koşuların referansı
    olur ve kimse ona şüpheyle bakmaz (skills/teaching.py).
    """
    from ui.teaching_window import PAGE_APPROVAL

    window_obj.show_result(_measurement_result(accepted=False))
    assert window_obj.page() == PAGE_APPROVAL
    assert window_obj.save_button.isEnabled() is False
    assert window_obj.save() is None
    assert window_obj.written_path is None


@requires_qt
def test_accepted_measurement_enables_save(window_obj, kinds) -> None:
    window_obj.show_result(_measurement_result(accepted=True))
    assert window_obj.save_button.isEnabled() is True


@requires_qt
def test_approval_table_shows_measured_in_mm(window_obj) -> None:
    """Operatör metre okumaz; tabloda mm görünmeli."""
    window_obj.show_result(_measurement_result())
    assert window_obj.table.rowCount() == 3
    assert window_obj.table.item(0, 0).text() == "hole_0"
    assert window_obj.table.item(0, 1).text() == "-35.000"


@requires_qt
def test_window_takes_default_kind_from_config(window_obj, vision_cfg: dict) -> None:
    """Form ve onay tablosu aynı varsayılanı göstermeli — alfabetik ilk değil."""
    default = str(settings.get(vision_cfg, "teaching.default_hole_kind"))
    assert window_obj._default_kind.currentText() == default

    window_obj._declaration = None
    window_obj.show_result(_measurement_result())
    selected_items = {
        name: box.currentText() for name, box in window_obj._kind_boxes.items()
    }
    assert set(selected_items.values()) == {default}


@requires_qt
def test_stopping_writes_no_file_and_keeps_page(window_obj) -> None:
    """Durdurulan ölçüm dosya YAZMAZ — ve sayfa yerinde kalır.

    Sayfanın değişmemesi davranışın kendisi: yumuşak durdurma kolun
    durmasını BEKLİYOR ve cevap çocuktan `stopped_by_operator` sonucu olarak
    geliyor. Hemen Beyan sayfasına dönmek, kol hâlâ hareket ediyorken
    operatöre "bitti" demek olurdu.
    """
    from ui.teaching_window import PAGE_MEASUREMENT

    class _FakeWorker:
        def __init__(self) -> None:
            self.stopped = False
            self.cancelled = False

        def halt(self) -> None:
            self.stopped = True

        def abort(self) -> None:
            self.cancelled = True

    worker = _FakeWorker()
    window_obj._worker = worker
    window_obj._pages.setCurrentIndex(PAGE_MEASUREMENT)

    window_obj.stop_measurement()

    assert worker.stopped, "the soft stop was not called"
    assert not worker.cancelled, "the window terminated directly"
    assert window_obj.page() == PAGE_MEASUREMENT, "the page changed while the arm was stopping"
    assert not window_obj.stop_button.isEnabled(), "the second press was not blocked"
    assert window_obj.save() is None
    assert window_obj.written_path is None


@requires_qt
def test_symmetry_warning_shown_on_approval(window_obj) -> None:
    """Simetri uyarısı KAYDETMEDEN ÖNCE görünmeli.

    Sonradan düzeltmek yeniden öğretmek demek. Uyarı kol çalışırken de
    çıkar (panelde "!kimlik belirsiz") ama orada bedeli çoktan ödenmiştir:
    kol yanlış deliğe gitmiştir ve sapma ölçüsü bunu GÖSTERMEZ.
    """
    window_obj.show_result(_measurement_result(symmetry=True))
    text = window_obj.warning_label.text()
    assert "Symmetry" in text
    assert "feed direction" in text

    window_obj.show_result(_measurement_result(symmetry=False))
    assert "Symmetry" not in window_obj.warning_label.text()


@requires_qt
def test_symmetry_warning_does_not_block_save(window_obj) -> None:
    """Uyarıdır, ret değil: operatör besleme yönünü bilmiyor olabilir.

    Eşleştirici belirsizliği raporluyor ve `skills/targets.py` belirsiz
    oturtmada hedef üretmiyor — yani sistem zaten güvenli tarafa düşüyor.
    Kaydı engellemek, bilgisi olmayan operatörü hiç tanıtamaz hâle
    getirirdi.
    """
    window_obj.show_result(_measurement_result(accepted=True, symmetry=True))
    assert window_obj.save_button.isEnabled() is True


# --- önizleme (Faz 18 PR 4) ----------------------------------------------


# `test_arayuz_cv2_ice_aktarmiyor` BURADAN TAŞINDI → tests/test_architecture.py
#
# Sebebi bir ölçüm, üslup değil: buradaki hâli dolaylı cv2'yi `vision.drawing`
# adıyla arıyordu, ama `ui/measurement_process.py:74` `from vision import cizim`
# yazıyor ve AST'de modül adı yalnız `'vision'` görünüyor — yasak liste o
# satırı hiç görmüyordu. Ölçüldü (2026-10-20): `import ui.measurement_process`
# sonrası `'cv2' in sys.modules` **True**, yani kural TESADÜFEN geçiyordu.
#
# Yeni yerinde delik kapalı (`ice_aktarilanlar()` iki import biçimini tek ada
# indiriyor) ve istisna adı konmuş: pencere cv2 görmez (`_qt_tarafi()`),
# çocuk süreç Qt görmez (`_COCUK_SURECLERI`). Çocukta cv2 bilinçlidir —
# gerekçesi `ui/measurement_process.py:60-65`.


def test_measurement_process_does_not_import_qt() -> None:
    """Çocuk sürecin gövdesinde Qt OLMAMALI.

    `multiprocessing` "spawn" hedef fonksiyonun modülünü yeniden import
    eder; Qt buraya sızsaydı her ölçümde 318 MB'lık PySide6 hiç pencere
    açmayacak bir süreçte de yüklenirdi.
    """
    tree = ast.parse(
        (_ROOT / "ui" / "measurement_process.py").read_text(encoding="utf-8")
    )
    for node in ast.walk(tree):
        names = []
        if isinstance(node, ast.Import):
            names = [name.name for name in node.names]
        elif isinstance(node, ast.ImportFrom) and node.module:
            names = [node.module]
        for name in names:
            assert name.split(".")[0] != "PySide6", (
                f"measurement_process.py imports Qt: {name}"
            )


def test_no_hardcoded_colors_in_preview_window() -> None:
    """Çizim renkleri ayardan gelmeli (docs/CODING_RULES.md: kodda sabit sayı olmaz).

    Stil sayfası (`_STYLE_SHEET`) kapsam dışı ve bilinçli: o tek parça opak bir
    varlık, ayrı bir işin konusu. Sınanan şey QPainter'ın çizdiği
    GEOMETRİNİN rengi.
    """
    source = (_ROOT / "ui" / "teaching_window.py").read_text(encoding="utf-8")
    body = source.split("_STYLE_SHEET = ")[0]
    leaks = re.findall(r'QColor\("#[0-9a-fA-F]{3,8}"\)', body)
    assert not leaks, f"a hard-coded colour is left in the code: {leaks}"


def _fake_preview(**changes):
    """Süreç açmadan kurulan önizleme paketi."""
    from ui.measurement_process import Preview

    default = {
        "annotated_frame_bgr": None,
        "pose_name": "scan_center",
        "hole_candidates": 6,
        "surface_brightness": 174.0,
        "saturation_ratio": 0.004,
        "scale_m": 0.000542,
        "plate_found": True,
        "largest_candidate_edges_m": None,
        "size_warning": None,
    }
    default.update(changes)
    return Preview(**default)


def test_preview_packet_is_picklable() -> None:
    """Önizleme süreç sınırından geçecek; turşulanamayan alan SESSİZ ölüm.

    Çocuğa cv2 nesnesi, lambda ya da açık dosya sızarsa süreç kuyruğa
    hiçbir şey bırakmadan ölür ve pencere sonsuza kadar "ölçülüyor"
    der. Testte ise açık bir hata verir.
    """
    import numpy as np

    packet = _fake_preview(
        annotated_frame_bgr=np.zeros((4, 4, 3), dtype=np.uint8)
    )
    back_pose = pickle.loads(pickle.dumps(packet))

    assert back_pose.pose_name == packet.pose_name
    assert back_pose.hole_candidates == packet.hole_candidates
    assert back_pose.annotated_frame_bgr.shape == (4, 4, 3)


def test_preview_text_gives_rejected_candidate_size() -> None:
    """PR 4'ün varlık sebebi: "plaka yok" demek YETMEZ, sebebi söylenmeli.

    `ui/form.py:17-19`: plaka boyu 0.12 yerine 12 yazılırsa dedektör
    alan süzgecini geçemez ve *"sebebi operatöre hiç anlatılmaz."*
    """
    from ui.teaching_window import TeachingWindow

    text = TeachingWindow._preview_text(
        _fake_preview(
            plate_found=False, largest_candidate_edges_m=(0.120, 0.080)
        )
    )

    assert "not found" in text
    # EKRANDA MİLİMETRE (ui/form.py:9), metre değil.
    assert "120x80 mm" in text


def test_preview_text_differs_without_contours() -> None:
    """Aday bile yoksa ölçü karşılaştırması anlamsız; sebep başka."""
    from ui.teaching_window import TeachingWindow

    text = TeachingWindow._preview_text(
        _fake_preview(plate_found=False, largest_candidate_edges_m=None)
    )

    assert "not found" in text
    assert "mm" not in text


def test_diagnostics_line_uses_operator_units() -> None:
    """Ekranda MİLİMETRE ve YÜZDE; çekirdekte metre ve oran.

    Ve EŞİK YOK: "doygunluk çok yüksek" diyen bir sınır ölçülmemiş bir
    kalite yargısıdır ve PR 3'ün konusudur. PR 4 sayıyı nötr gösterir.
    """
    from ui.teaching_window import TeachingWindow

    text = TeachingWindow._diagnostics_text(
        _fake_preview(surface_brightness=174.0, saturation_ratio=0.004,
                        scale_m=0.000542)
    )

    assert "174" in text
    assert "0.4%" in text
    assert "0.542 mm/px" in text
    for forbidden in ("warning", "HIGH", "very high"):
        assert forbidden not in text, f"PR 4 must not judge quality: {forbidden}"


def test_detector_without_diagnostics_keeps_line() -> None:
    """Tanı isteğe bağlı bir yetenek; vermeyen dedektörde ekran yalan söylememeli."""
    from ui.teaching_window import TeachingWindow

    text = TeachingWindow._diagnostics_text(
        _fake_preview(surface_brightness=None, saturation_ratio=None, scale_m=None)
    )
    assert "no diagnostics" in text


@requires_qt
def test_bgr_qimage_channel_order_correct(application) -> None:
    """Saf MAVİ bir BGR kare ekranda MAVİ görünmeli.

    Kanal takası başka hiçbir testin yakalamadığı, insanın bakar bakmaz
    gördüğü hatadır: kırmızı ile mavi yer değiştirir ve her şey çalışıyor
    görünür.
    """
    import numpy as np

    from ui.teaching_window import make_pixmap

    # BGR düzeninde (255, 0, 0) = MAVİ (driver/camera.py:53).
    frame = np.zeros((2, 2, 3), dtype=np.uint8)
    frame[:, :, 0] = 255

    color = make_pixmap(frame).toImage().pixelColor(0, 0)

    assert (color.red(), color.green(), color.blue()) == (0, 0, 255)


@requires_qt
def test_invalid_form_does_not_start_preview(window_obj) -> None:
    """Önizleme de kolu hareket ettiriyor; doğrulama ondan ÖNCE olmalı."""
    from ui.teaching_window import PAGE_DECLARATION

    assert window_obj.start_preview() is False
    assert window_obj.page() == PAGE_DECLARATION
    assert window_obj._worker is None, "a measurement process was spawned for an invalid form"


@requires_qt
def test_preview_page_shows_frame_and_diagnostics(window_obj) -> None:
    """Slot doğrudan çağrılıyor: süreç yok, kamera yok, render yok."""
    import numpy as np

    from ui.teaching_window import PAGE_PREVIEW

    window_obj.show_preview(
        _fake_preview(annotated_frame_bgr=np.zeros((8, 8, 3), dtype=np.uint8))
    )

    assert window_obj.page() == PAGE_PREVIEW
    assert window_obj._frame_view_widget.has_frame()
    assert "174" in window_obj._diagnostics_label.text()


@requires_qt
def test_failure_shows_last_frame(window_obj) -> None:
    """Ölçüm düştüğünde operatör KAREYİ görmeli, yalnız sebep kodunu değil.

    Eskiden ekranda "Ölçüm yapılamadı: no_plate" yazıp Beyan sayfasına
    dönülüyordu; operatör kadraj mı ışık mı beyan mı yanlış bilemeden
    yedi saniyelik ölçümü yeniden koşuyordu.
    """
    import numpy as np

    from ui.teaching_window import PAGE_PREVIEW

    window_obj._show_error(
        "no_plate",
        _fake_preview(
            annotated_frame_bgr=np.zeros((8, 8, 3), dtype=np.uint8),
            plate_found=False,
            largest_candidate_edges_m=(0.120, 0.080),
        ),
    )

    assert window_obj.page() == PAGE_PREVIEW
    assert window_obj._frame_view_widget.has_frame()
    assert "120x80 mm" in window_obj._preview_status.text()


@requires_qt
def test_error_without_frame_returns_to_declaration(window_obj) -> None:
    """İptal ve "süreç öldü" yollarında gösterilecek kare YOK.

    Boş bir görüntü alanı "kamera bir şey görmüyor" diye okunurdu; oysa
    kamera hiç bakmamıştır.
    """
    from ui.teaching_window import PAGE_DECLARATION

    window_obj._show_error("measurement cancelled", None)

    assert window_obj.page() == PAGE_DECLARATION
    assert not window_obj._frame_view_widget.has_frame()


# --- işçi: kademeli durdurma (Faz 18 PR 5) -------------------------------
#
# İşçinin durdurma mantığı Qt sinyali göndermiyor, yalnız durum tutuyor —
# bu yüzden pencere açmadan sınanabiliyor. Sınanan şey iki karar: bayat bir
# durdurma sonraki isteği zehirliyor mu, ve yumuşak durdurma cevapsız
# kalınca zorlamaya yükseliyor mu.


def _worker(vision_cfg):
    """Qt'siz kurulabilen işçi — `run()` çağrılmadığı için süreç doğmaz."""
    from ui.worker import MeasurementWorker

    return MeasurementWorker({}, {}, vision_cfg)


def _release_worker(worker) -> None:
    """İşçinin istek kuyruğunu bırakır — `close()` TEK BAŞINA YETMİYOR.

    Ölçüldü (2026-10-22): bu testler kuyruğa istek YAZIYOR (`isci.olc(...)`)
    ama süreç hiç başlamadığı için okuyan yok. `close()` tamponu atmaz,
    arkada boşaltmaya çalışır; kuyruk çöp toplandığında besleyici iş
    parçacığı kapanmış bir boruya yazar ve pytest çıktısına sahipsiz bir
    `BrokenPipeError` izi basılır — üstelik o anda koşan BAŞKA bir testin
    satırının altına. On satırlık bir yeniden üretimle doğrulandı: yazılıp
    okunmayan ve `cancel_join_thread`siz kapatılan kuyruk bunu her seferinde
    yapıyor, çocuk süreç hiç olmasa bile.

    İz uzun süre görünmedi çünkü çöp toplamanın ZAMANI tesadüfe bağlıydı;
    Faz 19 Q1a'nın testleri eklenince her tam koşuda görünür oldu. Tamponun
    atılması burada doğru olan: süreç hiç başlamadı, isteğin gideceği yer yok.
    """
    worker._request_queue.cancel_join_thread()
    worker._request_queue.close()


@requires_qt
def test_sending_request_clears_stale_stop(vision_cfg) -> None:
    """Durdurulan bir ölçümden sonra "Ölç"e basılırsa yeniden ölçülmeli.

    Olay kurulu kalsaydı yeni ölçüm ilk hareket yoklamasında anında durur
    ve operatör düğmeye bastığı hâlde hiçbir şey olmadığını görürdü.
    """
    worker = _worker(vision_cfg)
    try:
        worker.halt()
        assert worker._stop_signal.is_set()

        worker.measure(declaration=None)

        assert not worker._stop_signal.is_set(), "a stale stop was carried over to the new request"
        assert worker._stop_started_s is None
    finally:
        _release_worker(worker)


@requires_qt
def test_stop_not_escalated_before_budget(vision_cfg) -> None:
    """Kol duruyor olabilir; bütçe dolmadan terminate etmek bağlantıyı
    gereksiz yere öldürürdü."""
    worker = _worker(vision_cfg)
    try:
        worker.halt()
        assert not worker._should_force_stop()
    finally:
        _release_worker(worker)


@requires_qt
def test_unanswered_stop_escalates_to_force(vision_cfg) -> None:
    """Kamera render'ının (565 ms) ortasında kapı yoklanamıyor; takılan bir
    sürücüde yumuşak durdurma hiç cevap vermeyebilir."""
    import time

    worker = _worker(vision_cfg)
    try:
        worker.halt()
        # Son tarih MONOTONİK saatten okunuyor, mesaj başına sayaçtan değil:
        # ilerleme üreten takılmış bir ölçüm bütçeyi uzatamamalı.
        worker._stop_started_s = time.monotonic() - (
            worker._max_stop_s + 1.0
        )
        assert worker._should_force_stop()
    finally:
        _release_worker(worker)


@requires_qt
def test_no_force_without_stop_request(vision_cfg) -> None:
    """Boşta bekleyen bir işçi kendi kendini sonlandırmamalı."""
    worker = _worker(vision_cfg)
    try:
        assert worker._stop_started_s is None
        assert not worker._should_force_stop()
    finally:
        _release_worker(worker)


@requires_qt
def test_reply_clears_stop_deadline(vision_cfg) -> None:
    """Çocuktan nihai cevap geldi: durdurma yerine oturdu ya da iş bitti."""
    worker = _worker(vision_cfg)
    try:
        worker.halt()
        worker._clear_pending()
        assert worker._stop_started_s is None
    finally:
        _release_worker(worker)


# --- işçi: zaman aşımı TOPLAM süredir (Faz 18 PR 6b) ---------------------
#
# 2026-09-25'e kadar sayaç her mesajda sıfırlanıyordu: ayar "ölçüm bu sürede
# bitmezse" diyordu ama kod "iki mesaj arasında bu kadar sessizlik olursa"
# yapıyordu. 12 ilerleme mesajıyla gerçek tavan ~720 saniyeydi.


@requires_qt
def test_request_sets_total_deadline(vision_cfg) -> None:
    """Son tarih İLK CEVAPTA değil, düğmeye basıldığında başlar.

    Kurulum bedeli (kol + URDF + kamera + sahne) de bu bütçenin içindedir;
    dışında bırakılsaydı kurulumda takılan bir ölçüm hiç zaman aşımına
    uğramazdı.
    """
    import time

    worker = _worker(vision_cfg)
    try:
        assert worker._deadline_s is None
        before = time.monotonic()
        worker.measure(declaration=None)

        assert worker._deadline_s is not None
        budget = worker._deadline_s - before
        assert budget == pytest.approx(worker._max_measurement_s, abs=0.5)
    finally:
        _release_worker(worker)


@requires_qt
def test_preview_budget_separate_from_measurement(vision_cfg) -> None:
    """Önizleme tek poz tek kare; 60 saniye beklemek takılmayı görünmez kılardı."""
    import time

    worker = _worker(vision_cfg)
    try:
        before = time.monotonic()
        worker.preview_request(declaration=None)

        budget = worker._deadline_s - before
        assert budget == pytest.approx(worker._max_preview_s, abs=0.5)
        assert worker._max_preview_s < worker._max_measurement_s
    finally:
        _release_worker(worker)


@requires_qt
def test_progress_messages_do_not_extend_total_time(vision_cfg, monkeypatch) -> None:
    """6b'nin asıl kusuru: ilerleme üreten takılmış ölçüm hiç durmuyordu.

    Kuyruk durmadan ilerleme mesajı veriyor — yani pompa BOŞ KUYRUK dalına
    hiç girmiyor. Sınır yalnız orada yoklansaydı bu ölçüm sonsuza kadar
    koşardı.
    """
    from ui import measurement_process
    from ui import worker as worker_module

    class _EndlessProgress:
        def get(self, timeout=None):
            return (measurement_process.MESSAGE_PROGRESS, "scan_center", 1, 3)

    worker = _worker(vision_cfg)
    errors = []
    worker.failed.connect(lambda message, _extra: errors.append(message))
    try:
        worker.measure(declaration=None)
        # Saat bütçenin ötesine alınıyor; kuyruk hâlâ ilerleme üretiyor.
        deadline_value = worker._deadline_s
        monkeypatch.setattr(
            worker_module.time, "monotonic", lambda: deadline_value + 1.0
        )

        worker._drain_queue(_EndlessProgress())

        assert errors, "a stuck measurement that reports progress never stopped"
        assert "total" in errors[0]
    finally:
        _release_worker(worker)


@requires_qt
def test_no_pending_no_timeout(vision_cfg) -> None:
    """Boşta bekleyen pencere 60 saniye sonra "ölçüm bitmedi" dememeli."""
    worker = _worker(vision_cfg)
    try:
        assert worker._deadline_s is None
        assert not worker._expired()
    finally:
        _release_worker(worker)


@requires_qt
def test_reply_clears_total_deadline(vision_cfg) -> None:
    """Nihai cevap geldi: bekleyen bir iş yok, sayılacak bir süre de yok."""
    worker = _worker(vision_cfg)
    try:
        worker.measure(declaration=None)
        worker._clear_pending()
        assert worker._deadline_s is None
    finally:
        _release_worker(worker)


# --- deliksiz ret: boş tabloya düşmüyor (Faz 18 PR 5) --------------------


def _rejection_without_holes(reason: str):
    """`no_plate`, `yaw_out_of_range`, `stopped_by_operator` böyle döner.

    `skills/teaching._red` hiç delik üretmeden bir `OlcumSonucu` kurar;
    onay sayfası o durumda boş bir tablo ve boş bir çizim gösteriyordu.
    """
    return core.MeasurementResult(
        accepted=False,
        reason=reason,
        teaching=teaching_logic.TeachingResult(valid=False, reason=reason),
    )


@requires_qt
def test_rejection_without_holes_shows_frame(window_obj) -> None:
    """Bakılacak yer tabloda değil karede: orada hiç sayı yok."""
    import numpy as np

    from ui.teaching_window import PAGE_PREVIEW

    window_obj.show_result(
        _rejection_without_holes("no_plate"),
        _fake_preview(
            annotated_frame_bgr=np.zeros((8, 8, 3), dtype=np.uint8),
            plate_found=False,
            largest_candidate_edges_m=(0.120, 0.080),
        ),
    )

    assert window_obj.page() == PAGE_PREVIEW
    assert window_obj._frame_view_widget.has_frame()
    assert window_obj.save() is None, "a rejected measurement stayed writable"


@requires_qt
def test_stopped_measurement_states_reason(window_obj) -> None:
    """Ekranda `stopped_by_operator` diye bir sebep kodu görünmemeli.

    Sebep SABİTLERİ yetenek katmanının sözleşmesi; cümleye çevirmek sunumun
    işi (skills/gate.py'nin kuralı).
    """
    import numpy as np

    window_obj.show_result(
        _rejection_without_holes("stopped_by_operator"),
        _fake_preview(annotated_frame_bgr=np.zeros((8, 8, 3), dtype=np.uint8)),
    )

    text = window_obj._preview_status.text()
    assert "stopped_by_operator" not in text, "a raw reason code leaked to the screen"
    assert "stopped" in text.lower()
    # En önemli kısım: bağlantı yaşadığı için yeniden denemek ucuz.
    assert "again" in text.lower()


@requires_qt
def test_rejection_without_holes_or_frame_returns_to_declaration(window_obj) -> None:
    """Gösterilecek kare yoksa boş bir görüntü alanı bırakılmaz."""
    from ui.teaching_window import PAGE_DECLARATION

    window_obj.show_result(_rejection_without_holes("no_plate"), None)

    assert window_obj.page() == PAGE_DECLARATION
    assert not window_obj._frame_view_widget.has_frame()


@requires_qt
def test_rejection_with_holes_stays_on_approval(window_obj) -> None:
    """Eşikte reddedilen ama ölçülmüş bir sonuçta bakılacak sayılar VAR.

    `spread_too_large` tam olarak bu: delikler ölçülmüş, saçılmaları tabloda
    duruyor ve operatörün görmesi gereken şey o sayılar.
    """
    from ui.teaching_window import PAGE_APPROVAL

    window_obj.show_result(_measurement_result(accepted=False, spread_m=0.002))

    assert window_obj.page() == PAGE_APPROVAL
    assert window_obj.table.rowCount() == 3
    assert not window_obj.save_button.isEnabled()


# --- plaka boyu çapraz kontrolü, ekranda (Faz 18 PR 5) -------------------


def _size_warning(state: str, declared_mm=(12.0, 8.0), measured_mm=(120.0, 80.0),
                   ratio: float = 10.0):
    return core.SizeWarning(
        state=state, declared_mm=declared_mm, measured_mm=measured_mm, ratio=ratio
    )


def _preview_with_edges(warning):
    return _fake_preview(
        plate_found=False,
        largest_candidate_edges_m=(0.120, 0.080),
        size_warning=warning,
    )


@requires_qt
def test_decimal_slip_named_on_screen(window_obj) -> None:
    """PR 5'in varlık sebebi bu cümle.

    `ui/form.py` 2026-09-09'dan beri şunu yazıyordu: 0.12 yerine 12
    yazılırsa *"sebebi operatöre hiç anlatılmaz."*
    """
    text = window_obj._preview_text(
        _preview_with_edges(_size_warning(core.SIZE_DECIMAL_SLIP))
    )

    assert "Decimal slip" in text
    assert "120x80 mm" in text, "the size of the found contour was lost"
    assert "12x8 mm" in text, "the declaration is not on screen"
    assert "smaller" in text, "the direction of the slip is not stated"
    assert "millimetres" in text


@requires_qt
def test_reverse_slip_says_larger(window_obj) -> None:
    text = window_obj._preview_text(
        _preview_with_edges(
            _size_warning(
                core.SIZE_DECIMAL_SLIP,
                declared_mm=(120.0, 80.0),
                measured_mm=(12.0, 8.0),
                ratio=0.1,
            )
        )
    )
    assert "larger" in text


@requires_qt
def test_matching_declaration_sends_operator_to_framing(window_obj) -> None:
    """Ölçüyü ELEMEK, yanlış olduğunu söylemek kadar değerli: operatör
    aksi hâlde doğru olan sayıyı tekrar tekrar düzeltmeye çalışır."""
    text = window_obj._preview_text(
        _preview_with_edges(_size_warning(core.SIZE_MATCHES, ratio=1.0))
    )

    assert "matches this" in text
    assert "problem is not the dimensions" in text
    assert "frame" in text.lower() or "light" in text.lower()


@requires_qt
def test_without_cross_check_old_text_kept(window_obj) -> None:
    """Tanı üretmeyen bir dedektörde uyarı None kalır; ekran susmamalı."""
    text = window_obj._preview_text(_preview_with_edges(None))

    assert "Plate not found" in text
    assert "120x80 mm" in text


@requires_qt
def test_size_warning_crosses_process_boundary() -> None:
    """`BoyutUyarisi` çocuk süreçte üretilip kuyruktan geçiyor.

    Turşulanamasaydı süreç kuyruğa hiçbir şey bırakmadan ölür ve pencere
    sonsuza kadar "ölçülüyor" ekranında kalırdı.
    """
    import pickle

    packet = _preview_with_edges(_size_warning(core.SIZE_DECIMAL_SLIP))
    back_pose = pickle.loads(pickle.dumps(packet))

    assert back_pose.size_warning.state == core.SIZE_DECIMAL_SLIP
    assert back_pose.size_warning.measured_mm == (120.0, 80.0)


# --- üzerine yazma, ekranda (Faz 18 PR 5) --------------------------------


def _declaration():
    """Onay ekranının ihtiyaç duyduğu geçerli beyan."""
    from common import settings

    kinds = core.hole_kinds(settings.load("vision.yaml"))
    declaration, errors = form.build_declaration(_texts(), kinds, "screw", True)
    assert not errors, errors
    return declaration



@requires_qt
def test_existing_recipe_not_written_on_first_click(window_obj, monkeypatch, tmp_path) -> None:
    """Referans bir tarifi kaybetmek geri alınamaz; bu ekran onu 2026-09-24'e
    kadar sessizce siliyordu."""
    path = tmp_path / "already_exists.yaml"
    path.write_text("hand written\n", encoding="utf-8")
    monkeypatch.setattr(core, "output_path", lambda name: path)

    window_obj._declaration = _declaration()
    window_obj.show_result(_measurement_result())

    assert window_obj.save() is None, "wrote on the first click"
    assert path.read_text(encoding="utf-8") == "hand written\n"
    assert window_obj.overwrite_button.isVisible() or window_obj.isHidden()
    assert window_obj.written_path is None


@requires_qt
def test_confirm_writes_and_gives_backup_path(
    window_obj, monkeypatch, tmp_path
) -> None:
    path = tmp_path / "already_exists.yaml"
    path.write_text("hand written\n", encoding="utf-8")
    monkeypatch.setattr(core, "output_path", lambda name: path)

    window_obj._declaration = _declaration()
    window_obj.show_result(_measurement_result())
    window_obj.save()

    written = window_obj._overwrite()

    assert written == path
    assert core.backup_path(path).read_text(encoding="utf-8") == "hand written\n"
    assert "Old file" in window_obj.warning_label.text()
    assert core.backup_path(path).name in window_obj.warning_label.text()


@requires_qt
def test_new_name_written_on_single_click(window_obj, monkeypatch, tmp_path) -> None:
    """Koruma, olmayan bir dosya için operatörü ikinci bir tıklamaya
    zorlamamalı — her kayıtta onay istemek onayı anlamsızlaştırır."""
    path = tmp_path / "new.yaml"
    monkeypatch.setattr(core, "output_path", lambda name: path)

    window_obj._declaration = _declaration()
    window_obj.show_result(_measurement_result())

    assert window_obj.save() == path
    assert path.exists()
    assert not core.backup_path(path).exists()


@requires_qt
def test_hand_written_recipe_warns_harder(window_obj) -> None:
    """Kaybedilen şey farklı: elle yazılmış tarif öğretmenin üretmediği
    bölümler içerebilir (`simulasyon`) ve senaryo bir daha koşmaz."""
    taught = window_obj._overwrite_text("x", core.RECIPE_TAUGHT)
    by_hand = window_obj._overwrite_text("x", core.RECIPE_HAND_WRITTEN)

    assert "Warning" not in taught
    assert "Warning" in by_hand
    assert "simulation" in by_hand
    for text in (taught, by_hand):
        assert ".bak" in text, "the backup path is not mentioned"


@requires_qt
def test_declaration_page_flags_existing_name_early(window_obj) -> None:
    """Yanlış seçimi ÖNLEME yarısı: ölçümü koşup onay ekranına geldikten
    sonra ad değiştirmek on dakikayı çöpe atmak demek."""
    assert window_obj._name_note_text("") == ""
    assert window_obj._name_note_text("no_such_part") == ""

    taught = window_obj._name_note_text("plate_taught")
    assert "already been taught" in taught
    assert "backed up" in taught

    by_hand = window_obj._name_note_text("plate")
    assert "hand-written" in by_hand
    assert "simulation" in by_hand


@requires_qt
def test_name_change_updates_note(window_obj) -> None:
    """Not doğrulamada değil YAZARKEN çıkmalı."""
    window_obj._boxes[form.NAME].setText("plate")
    assert "hand-written" in window_obj._name_note.text()

    window_obj._boxes[form.NAME].setText("no_such_part")
    assert window_obj._name_note.text() == ""


@requires_qt
def test_invalid_name_while_typing_does_not_crash(window_obj) -> None:
    """Not operatör YAZARKEN üretiliyor, yani ad yarım olabilir.

    Çekirdek Faz 18 PR 6e'den beri adı doğruluyor ve `cikti_yolu` geçersiz
    adda istisna atıyor. Burada yakalanmasaydı "plaka/" yazan operatör
    uyarı yerine ÇÖKEN bir pencere görürdü.
    """
    window_obj._boxes[form.NAME].setText("plate/sub")

    note_text = window_obj._name_note.text()
    assert form.ERROR_NAME_FORMAT in note_text


@requires_qt
def test_new_result_clears_overwrite_button(
    window_obj, monkeypatch, tmp_path
) -> None:
    """Bir önceki ölçümden kalan düğme, şu anki sonucun onayı sanılırdı."""
    path = tmp_path / "already_exists.yaml"
    path.write_text("x\n", encoding="utf-8")
    monkeypatch.setattr(core, "output_path", lambda name: path)

    window_obj._declaration = _declaration()
    window_obj.show_result(_measurement_result())
    window_obj.save()

    window_obj.show_result(_measurement_result())

    assert not window_obj.overwrite_button.isVisible()


# --- simetri gölgesi ve toplu tip ataması (Faz 18 PR 5) ------------------


@requires_qt
def test_symmetry_warning_draws_shadow(window_obj) -> None:
    """Uyarı 2026-09-09'dan beri yalnız metindi ve metin belirsizliği
    ANLATIYOR, GÖSTERMİYORDU."""
    window_obj._declaration = _declaration()

    window_obj.show_result(_measurement_result(symmetry=True))
    assert window_obj._drawing._reflections, "no reflection in the shadow drawing"

    window_obj.show_result(_measurement_result(symmetry=False))
    assert not window_obj._drawing._reflections, "a shadow was drawn without a warning"


@requires_qt
def test_shadow_uses_decision_numbers(window_obj) -> None:
    """Ayrı hesaplansaydı uyarı "simetrik" derken çizim örtüşmeyen iki küme
    gösterebilir ve operatör hangisine inanacağını bilemezdi."""
    result = _measurement_result(symmetry=True)
    window_obj._declaration = _declaration()
    window_obj.show_result(result)

    assert window_obj._drawing._reflections == teaching_logic.reflected_points(
        result.holes
    )


@requires_qt
def test_apply_all_changes_every_row(window_obj) -> None:
    window_obj._declaration = _declaration()
    window_obj.show_result(_measurement_result())

    window_obj._bulk_kind.setCurrentText("pin")
    window_obj.apply_to_all()

    selected_items = {name: k.currentText() for name, k in window_obj._kind_boxes.items()}
    assert set(selected_items.values()) == {"pin"}


@requires_qt
def test_apply_selected_changes_only_selected_row(window_obj) -> None:
    window_obj._declaration = _declaration()
    window_obj.show_result(_measurement_result())

    window_obj.table.selectRow(1)
    window_obj._bulk_kind.setCurrentText("through")
    window_obj.apply_to_selected()

    assert window_obj._kind_boxes["hole_1"].currentText() == "through"
    assert window_obj._kind_boxes["hole_0"].currentText() != "through"
    assert window_obj._kind_boxes["hole_2"].currentText() != "through"


@requires_qt
def test_apply_selected_without_selection_changes_nothing(window_obj) -> None:
    """Boş seçimi "hepsi" saymak, operatörün bir deliği seçmeyi unuttuğu
    anda bütün tabloyu sessizce değiştirirdi."""
    window_obj._declaration = _declaration()
    window_obj.show_result(_measurement_result())
    previous = {name: k.currentText() for name, k in window_obj._kind_boxes.items()}

    window_obj.table.clearSelection()
    window_obj._bulk_kind.setCurrentText("pin")
    window_obj.apply_to_selected()

    assert {name: k.currentText() for name, k in window_obj._kind_boxes.items()} == previous


@requires_qt
def test_selection_on_drawing_selects_table_row(window_obj) -> None:
    """20 delikte operatörün baktığı yer tablo değil örüntüdür."""
    window_obj._declaration = _declaration()
    window_obj.show_result(_measurement_result())

    window_obj._selected_from_drawing("hole_2")

    assert window_obj._selected_holes() == ["hole_2"]


@requires_qt
def test_table_selection_reflected_on_drawing(window_obj) -> None:
    """Bağ çift yönlü: seçili delik çizimde de işaretlenmeli."""
    window_obj._declaration = _declaration()
    window_obj.show_result(_measurement_result())

    window_obj.table.selectRow(0)

    assert window_obj._drawing._selected_names == frozenset({"hole_0"})


@requires_qt
def test_bulk_assignment_reaches_recipe(window_obj, monkeypatch, tmp_path) -> None:
    """Uçtan uca: toplu seçim `form.tipleri_ata` üzerinden dosyaya yazılmalı."""
    path = tmp_path / "bulk.yaml"
    monkeypatch.setattr(core, "output_path", lambda name: path)

    window_obj._declaration = _declaration()
    window_obj.show_result(_measurement_result())
    window_obj._bulk_kind.setCurrentText("pin")
    window_obj.apply_to_all()
    window_obj.save()

    import yaml

    recipe = yaml.safe_load(path.read_text(encoding="utf-8"))
    kinds = {
        hole["name"]: hole["kind"]
        for hole in recipe["part"]["holes"]["extra_holes"]
    }
    assert set(kinds.values()) == {"pin"}


@requires_qt
def test_shadow_drawn_larger_than_hole_circle(window_obj) -> None:
    """Gölge aynı yarıçapla çizilmişti ve GÖRÜNMÜYORDU.

    Sebebi uyarının kendisi: örüntü simetrikse yansımalar ölçülen
    deliklerin tam üstüne düşer ve düz çember kesikliyi örter — yani
    gösterilmek istenen şey (iki kümenin çakışması) tam da onu görünmez
    kılıyordu. Üretilen ekran görüntüsüne BAKILARAK bulundu.
    """
    assert window_obj._drawing._SHADOW_FACTOR > 1.0, (
        "the shadow is the same size as the hole circle: invisible on a symmetric pattern"
    )


@requires_qt
def test_symmetric_pattern_reflections_land_on_holes(window_obj) -> None:
    """Uyarının iddiası bu: her delik bir yansımanın üstünde.

    Çizim bunu gösteriyorsa sayılar da bunu söylemeli; ayrışırlarsa
    operatör hangisine inanacağını bilemez.
    """
    import math

    result = _measurement_result(symmetry=True)
    window_obj._declaration = _declaration()
    window_obj.show_result(result)

    for reflection in window_obj._drawing._reflections:
        nearest = min(
            math.dist(hole.center_xy_in_part_m, reflection)
            for hole in result.holes
        )
        assert nearest < 0.003, "the reflection sits on no hole"


# --- operatör ekranına gömülme: meşgul bilgisi, kapat(), kaydedildi --------


@requires_qt
def test_busy_signal_on_at_start_off_at_result(window_obj) -> None:
    events: list[bool] = []
    window_obj.busy_changed.connect(events.append)

    class _Worker:
        def isRunning(self) -> bool:  # noqa: N802 — Qt adı
            return True

        def measure(self, declaration) -> None:
            pass

    window_obj._worker = _Worker()
    window_obj._read_declaration = lambda: _declaration()  # form doğrulaması bu testin işi değil
    assert window_obj.start_measurement()
    assert window_obj.is_busy() and events == [True]

    window_obj.show_result(_measurement_result())
    assert not window_obj.is_busy() and events == [True, False]


@requires_qt
def test_busy_signal_off_on_error_and_stop(window_obj) -> None:
    events: list[bool] = []
    window_obj._set_busy(True)
    window_obj.busy_changed.connect(events.append)
    window_obj._show_error("no camera")
    assert events == [False]
    # Aynı değer tekrar yayılmaz.
    window_obj._show_error("no camera")
    assert events == [False]


@requires_qt
def test_close_shuts_worker_and_clears_busy(window_obj) -> None:
    class _Worker:
        def __init__(self) -> None:
            self.was_closed = False

        def isRunning(self) -> bool:  # noqa: N802 — Qt adı
            return True

        def shut_down(self) -> None:
            self.was_closed = True

        def wait(self, ms: int = 0) -> bool:
            return True

    worker = _Worker()
    window_obj._worker = worker
    window_obj._set_busy(True)
    window_obj.shut_down()
    assert worker.was_closed
    assert window_obj._worker is None
    assert not window_obj.is_busy()


@requires_qt
def test_saved_signal_carries_written_path(window_obj, monkeypatch, tmp_path) -> None:
    path = tmp_path / "new.yaml"
    monkeypatch.setattr(core, "output_path", lambda name: path)
    incoming: list = []
    window_obj.recipe_saved.connect(incoming.append)

    window_obj._declaration = _declaration()
    window_obj.show_result(_measurement_result())
    assert window_obj.save() == path
    assert incoming == [path]
