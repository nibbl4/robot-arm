"""Operatör ekranının testleri (PROJE.md §2 madde 7, Faz C).

Testler RENDER ETMEZ: skills/summary.py ve vision/drawing.py saf modüllerdir —
biri sonuç nesnesi tüketip sayı üretir, öteki dizi alıp dizi döndürür.
Simülatör yalnız `--save` uçtan uca testinde açılır.

Korunan şey bir sayı değil bir SINIR: ekran yalnız gerçek hücrede de elde
edilebilen sayıları gösterir. Toplam sapma (ucun GERÇEK delik merkezinden
uzaklığı) sim/scene.py'den gelir ve gerçek hücrede yoktur.
"""

from __future__ import annotations

import ast
import math
import pathlib
import re

import numpy as np
import pytest

from app import screen as screen_module
from common import settings
from driver.base import Pose
from skills import guard as guard_module
from skills import summary as summary_module
from skills.cycle import RoundResult, TourRecord
from skills.results import (
    REASON_IK_UNSOLVABLE,
    REASON_NO_DETECTION,
    REASON_OK,
    ScanResult,
    TouchResult,
    TourResult,
)
from skills.targets import REASON_FILLED, REASON_KIND_NOT_TARGET, Skipped, Target
from vision import drawing
from vision.detector import KIND_HOLE, STATE_EMPTY, Detection
from vision.matcher import Fit, MatchedHole

_REPO_ROOT = pathlib.Path(__file__).resolve().parent.parent


# --- sahte veri ----------------------------------------------------------


def _pose(x: float, y: float, z: float = 0.306) -> Pose:
    return Pose(position_m=(x, y, z), orientation_quat=(0.0, 0.0, 0.0, 1.0))


def _detection(x: float, y: float) -> Detection:
    return Detection(
        kind=KIND_HOLE,
        pose_in_world=_pose(x, y),
        confidence=0.9,
        attributes={"status": STATE_EMPTY, "diameter_m": 0.012},
    )


class _FakeHole:
    """DelikModeli yerine geçen en küçük nesne — EslesenDelik yalnız adı okur."""

    def __init__(self, name: str) -> None:
        self.name = name


def _fit(matched_count: int = 6, **changes) -> Fit:
    default = {
        "part_pose_in_world": _pose(0.55, 0.0),
        "matches": tuple(
            MatchedHole(_FakeHole(f"screw_{i}"), _detection(0.55 + i * 0.01, 0.0), 0.0001)
            for i in range(matched_count)
        ),
        "missing_model_holes": (),
        "unmatched_detections": (),
        "residual_rms_m": 0.000103,
        "ambiguous": False,
        "valid": True,
        "reason": REASON_OK,
    }
    default.update(changes)
    return Fit(**default)


def _scan(success: bool = True, **changes) -> ScanResult:
    default = {
        "success": success,
        "reason": REASON_OK if success else REASON_NO_DETECTION,
        "targets": (
            Target("screw_0", _pose(0.55, 0.0), 0.9),
            Target("screw_1", _pose(0.56, 0.0), 0.9),
        ),
        "skipped_items": (
            Skipped("screw_2", REASON_FILLED),
            Skipped("pin_0", REASON_KIND_NOT_TARGET),
        ),
        "used_scan_pose": "scan_center",
        "tried_pose_count": 1,
        "pose_fit": _fit(),
        "duration_s": 3.0,
    }
    default.update(changes)
    return ScanResult(**default)


def _touch_record(success: bool = True, error_m: float = 0.00008) -> TouchResult:
    return TouchResult(
        success=success,
        reason=REASON_OK if success else REASON_IK_UNSOLVABLE,
        model_name="screw_0",
        target_pose_in_world=_pose(0.55, 0.0),
        tip_pose_in_world=_pose(0.55, 0.0),
        error_m=error_m,
        duration_s=2.04,
    )


def _round(completed: bool = True, touches=None, scan=None) -> RoundResult:
    scan = scan or _scan()
    touches = touches if touches is not None else (_touch_record(), _touch_record())
    return RoundResult(
        completed=completed,
        round_duration_s=12.06,
        tours=(
            TourRecord(
                scan=scan,
                tour=TourResult(
                    success=True,
                    reason=REASON_OK,
                    touches=tuple(touches),
                    failed_count=sum(1 for d in touches if not d.success),
                    duration_s=6.15,
                ),
            ),
        ),
    )


# --- §2 madde 7'nin istedikleri ------------------------------------------


def test_summary_produces_section7_numbers() -> None:
    """Bulunan, işlenen, atlanan + sebebi, ortalama sapma, çevrim süresi."""
    summary = summary_module.summarize(_round())

    assert summary.found_holes == 6
    assert summary.processed == 2
    assert summary.skipped_count() == 2
    assert dict(summary.reasons) == {REASON_FILLED: 1, REASON_KIND_NOT_TARGET: 1}
    assert summary.mean_error_mm == pytest.approx(0.08, abs=1e-6)
    assert summary.round_duration_s == pytest.approx(12.06)
    assert summary.time_per_hole_s == pytest.approx(2.04)


def test_skip_reason_carried() -> None:
    """"Atlanan ve sebebi" — sebep kaybolursa madde 7 karşılanmamış olur."""
    summary = summary_module.summarize(_round())
    assert dict(summary.skipped_items) == {
        "screw_2": REASON_FILLED,
        "pin_0": REASON_KIND_NOT_TARGET,
    }


def test_failed_descent_counted_with_reason() -> None:
    """Başarısız iniş de bir sebeple sayılır; sessizce kaybolmaz."""
    summary = summary_module.summarize(
        _round(touches=(_touch_record(), _touch_record(success=False)))
    )

    assert summary.processed == 1
    assert summary.failed == 1
    assert summary.reasons[REASON_IK_UNSOLVABLE] == 1
    # Başarısız inişin sapması ortalamaya KARIŞMAMALI: varılamamış bir noktanın
    # sapması yoktur, ortalamaya katmak sayıyı iyi gösterir.
    assert summary.mean_error_mm == pytest.approx(0.08, abs=1e-6)


def test_summary_produced_when_scan_fails() -> None:
    """Boş ekran "sistem dondu mu" sorusunu doğurur; sebep söylenmeli.

    Masada parça olmaması olağan bir durumdur, arıza değil.
    """
    round_no = RoundResult(
        completed=False,
        round_duration_s=3.2,
        failed_scan=_scan(success=False, pose_fit=None, targets=(), skipped_items=()),
    )
    summary = summary_module.summarize(round_no)

    assert not summary.completed
    assert summary.reason == REASON_NO_DETECTION
    assert summary.found_holes == 0
    assert summary.mean_error_mm is None, "unmeasured and zero must not be confused"


def test_identity_ambiguity_shown() -> None:
    """Sapma ölçüsünde HİÇ görünmeyen, üretimde parçayı bozan hata.

    Kimlik belirsizse kol her turda komşu deliğe gidebilir ve tespit yine
    "yakın" çıkar. Operatör bunu görmezse fark etmesinin yolu yoktur.
    """
    summary = summary_module.summarize(_round(scan=_scan(pose_fit=_fit(ambiguous=True))))
    assert summary.identity_ambiguous


def test_missing_and_unmatched_reported() -> None:
    """Modelde olup bulunamayan delik ve modelde olmayan leke ayrı sayılır."""
    summary = summary_module.summarize(
        _round(
            scan=_scan(
                pose_fit=_fit(
                    missing_model_holes=("screw_5",),
                    unmatched_detections=(_detection(0.60, 0.05),),
                )
            )
        )
    )
    assert summary.missing_holes == ("screw_5",)
    assert summary.unmatched_detection_count == 1


# --- sınır: ekran gerçeğe-bağlı sayı göstermez ---------------------------


def test_summary_independent_of_true_position() -> None:
    """skills/summary.py sim/scene.py'yi ya da parça sahnesini TANIMAMALI.

    Toplam sapma (uç ↔ deliğin GERÇEK merkezi) yalnız simülasyonda bilinir.
    Ekran onu gösterirse gerçek hücrede yarısı boş kalır — orada
    `parca_sahnesi` None'dur (common/factory.py).

    Kaynak metni üzerinden bakılıyor çünkü kaçak bir bağımlılık simülasyonda
    hata VERMEZ: sahne mevcuttur, test yeşil kalır, gerçek hücrede çöker.
    """
    for path in (_REPO_ROOT / "skills" / "summary.py", _REPO_ROOT / "vision" / "drawing.py"):
        tree = ast.parse(path.read_text(encoding="utf-8"))
        imported = set()
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                imported.update(name.name for name in node.names)
            elif isinstance(node, ast.ImportFrom) and node.module:
                imported.add(node.module)

        leaks = {name for name in imported if name.split(".")[0] == "sim"}
        assert not leaks, f"{path.name} depends on the simulation: {sorted(leaks)}"


def test_summary_has_no_total_error_field() -> None:
    """Özet nesnesinde gerçeğe karşı ölçülen bir alan bulunmamalı."""
    fields = set(summary_module.OperatorSummary.__dataclass_fields__)
    assert not {name for name in fields if "total" in name or "actual" in name}


def test_drawing_layer_knows_no_skills() -> None:
    """vision/ katmanı skills/ katmanını içe aktarmamalı (PROJE.md §4).

    Katman yönü: yetenek → vision. Ters bağımlılık şemayı bozar ve dedektörü
    göreve bağımlı kılar.
    """
    tree = ast.parse((_REPO_ROOT / "vision" / "drawing.py").read_text(encoding="utf-8"))
    for node in ast.walk(tree):
        module_name = None
        if isinstance(node, ast.ImportFrom):
            module_name = node.module
        elif isinstance(node, ast.Import):
            module_name = node.names[0].name
        if module_name:
            assert module_name.split(".")[0] != "skill", (
                f"vision/drawing.py depends on skills: {module_name}"
            )


# --- çizim ---------------------------------------------------------------


@pytest.fixture(scope="module")
def drawing_cfg() -> dict:
    return settings.get(settings.load("cell.yaml"), "operator")


@pytest.fixture(scope="module")
def intrinsics_of():
    from driver.camera import Intrinsics

    return Intrinsics(
        fx=600.0, fy=600.0, cx=320.0, cy=240.0,
        width=640, height=480, distortion=(0.0, 0.0, 0.0, 0.0, 0.0),
    )


def _empty_frame() -> np.ndarray:
    return np.zeros((480, 640, 3), dtype=np.uint8)


def test_drawing_keeps_source_frame(drawing_cfg, intrinsics_of) -> None:
    """Aynı kare hem çizim hem ölçüm için kullanılabilmeli.

    Yerinde çizilseydi o kareyi sonradan işleyen bir dedektör kendi
    çizgilerimizi tespit ederdi.
    """
    frame = _empty_frame()
    duplicate = frame.copy()

    drawing.draw_marks(
        frame,
        intrinsics_of,
        _pose(0.55, 0.0, 0.9),
        [drawing.Mark((0.55, 0.0, 0.3), "screw_0", drawing.CLASS_TARGET)],
        drawing_cfg,
    )
    assert np.array_equal(frame, duplicate), "the source frame was modified"


def test_mark_is_drawn_on_frame(drawing_cfg, intrinsics_of) -> None:
    camera_pose = Pose.from_rpy([0.55, 0.0, 0.9], [3.14159265, 0.0, 0.0])
    drawn_image = drawing.draw_marks(
        _empty_frame(),
        intrinsics_of,
        camera_pose,
        [drawing.Mark((0.55, 0.0, 0.3), "screw_0", drawing.CLASS_TARGET)],
        drawing_cfg,
    )
    assert drawn_image.any(), "nothing was drawn"


def test_mark_outside_frame_does_not_crash(drawing_cfg, intrinsics_of) -> None:
    """Kol hareket hâlindeyken delik kadrajın dışında kalabilir — hata değil."""
    camera_pose = Pose.from_rpy([0.55, 0.0, 0.9], [3.14159265, 0.0, 0.0])
    drawn_image = drawing.draw_marks(
        _empty_frame(),
        intrinsics_of,
        camera_pose,
        [
            drawing.Mark((0.55, 0.0, 5.0), "behind_camera", drawing.CLASS_TARGET),
            drawing.Mark((0.55, 0.0, 0.3), "visible", drawing.CLASS_TARGET),
        ],
        drawing_cfg,
    )
    assert drawn_image.shape == (480, 640, 3)


def test_empty_mark_list_keeps_frame(drawing_cfg, intrinsics_of) -> None:
    frame = _empty_frame()
    drawn_image = drawing.draw_marks(frame, intrinsics_of, _pose(0.55, 0.0, 0.9), [], drawing_cfg)
    assert np.array_equal(drawn_image, frame)


def test_overlapping_labels_separate(drawing_cfg, intrinsics_of) -> None:
    """REGRESYON: komşu iki deliğin etiketi neredeyse tamamen üst üste biniyordu.

    Delik aralığı 70 mm, ekranda ~90 piksel; etiket ~80 piksel. İkisi de
    okunmuyordu. Etiketler artık çakışınca aşağı kaydırılıyor — okunmayan bir
    etiket, olmayan etikettir.

    Ölçüt: iki etiketin çizildiği satırlar farklı olmalı, yani çizilmiş
    piksellerin kapladığı dikey aralık tek etiketinkinden belirgin geniş.
    """
    camera_pose = Pose.from_rpy([0.55, 0.0, 0.9], [3.14159265, 0.0, 0.0])

    def vertical_scatter(marks) -> int:
        drawn_image = drawing.draw_marks(
            _empty_frame(), intrinsics_of, camera_pose, marks, drawing_cfg
        )
        lines = np.where(drawn_image.any(axis=(1, 2)))[0]
        return int(lines.max() - lines.min()) if lines.size else 0

    single = vertical_scatter([drawing.Mark((0.55, 0.0, 0.3), "screw_1_0", drawing.CLASS_TARGET)])
    pair = vertical_scatter(
        [
            drawing.Mark((0.55, 0.0, 0.3), "screw_1_0", drawing.CLASS_TARGET),
            drawing.Mark((0.5505, 0.0, 0.3), "screw_1_1", drawing.CLASS_TARGET),
        ]
    )
    assert pair > single, "overlapping labels were not separated"


def test_panel_lines_drawn(drawing_cfg) -> None:
    panel = drawing.draw_panel(
        480, [("holes found", "6"), ("", ""), ((
            "!ambiguous identity"
        ), (
            "present"
        ))], drawing_cfg, "plate"
    )
    assert panel.shape[0] == 480
    assert panel.shape[1] == int(settings.get(drawing_cfg, "panel_width_px"))
    assert panel.any()


def test_panel_overflow_does_not_crash(drawing_cfg) -> None:
    """Panel dolduğunda kalan satırlar sessizce düşer, çökmez."""
    panel = drawing.draw_panel(120, [(f"row_{i}", str(i)) for i in range(200)], drawing_cfg)
    assert panel.shape[0] == 120


# --- araç: uçtan uca (render eder, bir kez koşar) ------------------------


def test_panel_save_produces_working_screen(tmp_path) -> None:
    """`--save` başsız ortamda ekranı diske yazar.

    Aracın tek uçtan uca testi. Pahalıdır (render) ama gerekli: yetenek ve
    çizim katmanları ayrı ayrı test edilse de aralarındaki köprü — tarama
    sonucunun işaretlere çevrilmesi, kameranın iç parametreleri, kare ile
    pozun aynı ana ait olması — yalnız burada koşuyor.

    Faz 11'de `app/screen.py`'den `app/panel.py`'ye taşındı: ekran artık
    betik değil modül. `--unchecked` veriliyor çünkü seans başı kontrolü
    config/calib/ altındaki KALİBRASYON DOSYALARINA bağlıdır; o dosyalar
    makineye özeldir ve depoda yoktur (.gitignore). Varlıklarına bağlı bir
    test temiz bir klonda başka sonuç verirdi.

    Ayrıca içe aktarma zincirini sınar. `app/screen.py` bir zamanlar
    `app/operator.py` idi ve standart kütüphanenin `operator` modülünü
    gölgeleyip yorumlayıcıyı `argparse` yüklenirken çökertiyordu; böyle bir
    hata ancak aracı gerçekten çalıştıran bir test yakalar.
    """
    import cv2

    from app import panel as panel_tool

    path = tmp_path / "screen.png"
    exit_code = panel_tool.main(["--rounds", "1", "--unchecked", "--save", str(path)])
    assert exit_code == 0
    assert path.is_file(), "the screen file was not written"

    image = cv2.imread(str(path))
    assert image is not None, "the written file could not be read"

    cell_cfg = settings.load("cell.yaml")
    expected_width = (
        int(settings.get(cell_cfg, "camera.resolution.width"))
        + int(settings.get(cell_cfg, "operator.panel_width_px"))
    )
    assert image.shape[1] == expected_width, "image + panel width does not add up"
    # Panel satır sayısına göre BÜYÜYEBİLİR (vision/drawing.py); görüntü
    # yüksekliğinin altına ise asla inmez.
    assert image.shape[0] >= int(settings.get(cell_cfg, "camera.resolution.height"))


def test_screen_module_is_not_a_script() -> None:
    """app/screen.py saf çizim modülüdür; akış app/panel.py'de (Faz 11).

    Ayrım geri alınırsa iki kapı olur ve operatör hangisini açacağını
    bilemez — §10'un kapattığı boşluk tam olarak buydu.
    """
    from app import screen as screen_module

    assert not hasattr(screen_module, "main")
    source = (_REPO_ROOT / "app" / "screen.py").read_text(encoding="utf-8")
    assert "import cv2" not in source, "the drawing module must not open a window"
    assert "__main__" not in source


def test_panel_lines_public_in_screen_module() -> None:
    """Panelin kullandığı üç fonksiyon açık adla durmalı."""
    from app import screen as screen_module

    for name in ("draw_screen", "panel_lines", "marks"):
        assert hasattr(screen_module, name), name


# --- çokgen: plaka konturu (Faz 18 PR 4) ---------------------------------
#
# Plaka kadrajın ortasında, kameranın 0.6 m altındaki düzlemde duruyor —
# mevcut çizim testlerinin kullandığı geometrinin aynısı.

# `_poz` KİMLİK yönelimli, yani +Z'ye (yukarı) bakar ve aşağıdaki plaka
# kameranın arkasında kalır. Çizim testleri bu yüzden pozu açıkça kuruyor.
def _camera_down() -> Pose:
    return Pose.from_rpy([0.55, 0.0, 0.9], [3.14159265, 0.0, 0.0])


_PLATE_CORNERS = (
    (0.49, -0.04, 0.3), (0.61, -0.04, 0.3),
    (0.61, 0.04, 0.3), (0.49, 0.04, 0.3),
)


def test_polygon_drawn_on_frame(drawing_cfg, intrinsics_of) -> None:
    """Plaka konturu çizilmeli ve kaynak kareyi bozmamalı."""
    frame = _empty_frame()
    duplicate = frame.copy()
    polygon = drawing.Polygon(_PLATE_CORNERS, "plate", drawing.CLASS_PLATE)

    drawn_image = drawing.draw_marks(
        frame, intrinsics_of, _camera_down(), (), drawing_cfg,
        polygons=(polygon,),
    )

    assert drawn_image.any(), "the polygon was not drawn at all"
    assert np.array_equal(frame, duplicate), "the source frame was modified in place"


def test_polygon_skipped_if_any_corner_drops(drawing_cfg, intrinsics_of) -> None:
    """Bir köşesi kadraj dışına düşen çokgen TAMAMEN atlanmalı.

    İşaretlerde eksik nokta sessizce atlanır ve doğrudur: kaybolan işaret
    yalnız kendini kaybeder. Çokgende aynısı yanlış olurdu — üç köşeden
    kurulan bir dörtgen, plakanın gerçekte olmadığı bir biçimde durduğunu
    söyler. Eksik bilgiyi göstermemek, yanlış bilgi göstermekten iyidir.
    """
    frame = _empty_frame()
    # Son köşe kameranın ARKASINDA (kamera z = 0.9, bakış aşağı).
    missing = drawing.Polygon(
        _PLATE_CORNERS[:3] + ((0.49, 0.04, 5.0),),
        "plate",
        drawing.CLASS_PLATE,
    )

    drawn_image = drawing.draw_marks(
        frame, intrinsics_of, _camera_down(), (), drawing_cfg,
        polygons=(missing,),
    )

    assert not drawn_image.any(), "a polygon with a missing corner was drawn anyway"


def test_preview_class_colors_in_config(drawing_cfg) -> None:
    """Yeni sınıf eklenip rengi unutulursa çizim çalışma anında patlar.

    `_renk` sınıf adını doğrudan ayar anahtarı yapıyor; sözleşme örtük ve
    bu test onu açık hâle getiriyor.
    """
    for category in (drawing.CLASS_PLATE, drawing.CLASS_CANDIDATE):
        color = drawing._color(drawing_cfg, category)
        assert len(color) == 3
        assert all(0 <= component <= 255 for component in color)


# --- çarpışma koruması: operatör onu GÖRÜYOR mu --------------------------
#
# 2026-10-20'ye kadar operatör ekranında "koruma" kelimesi HİÇ geçmiyordu:
# `app/panel.py`, `app/screen.py`, `skills/summary.py`, `app/session.py`
# dördünde sıfır eşleşme. `carpisma:` bloğu silinmiş ya da adı yanlış
# yazılmış bir hücrede her hareket korumasız koşuyor ve panel BİREBİR aynı
# görünüyordu. Boşluk sunumda değil VERİ katmanındaydı: `OperatorOzeti`'nde
# koruma alanı yoktu.


class _FakeGuard:
    """`Koruma` yerine geçen en küçük nesne — `ozet()` yalnız dört sayacı okur.

    Gerçek `Koruma` kurmak URDF, çarpışma modeli ve mobilya ister; ölçülen
    şey ise sayaçların özete DOĞRU taşınması.
    """

    def __init__(
        self,
        checked: int = 40,
        rejected_count: int = 0,
        tightest_m: float = 0.0085,
        pair: str = "tip_vs_plate",
    ) -> None:
        self.checked_moves = checked
        self.rejected_moves = rejected_count
        self.observed_tightest_m = tightest_m
        self.observed_tightest_pair = pair


def _summary_guard(**changes) -> summary_module.OperatorSummary:
    return summary_module.summarize(_round(), guard_module.summary(_FakeGuard(**changes)))


def _labels(lines) -> list[str]:
    return [label for label, _ in lines]


def test_uninstalled_guard_shows_warning_line() -> None:
    """Korumasız hücre ekranda SESSİZ kalamaz.

    tests/test_guard.py:226 kuralı yazıyor: "korumanın sessizce devre dışı
    kalması, olmamasından kötüdür." O kural bugüne kadar yalnız LOG için
    tutuluyordu; ekran hiçbir şey söylemiyordu.
    """
    summary = summary_module.summarize(_round(), guard_module.summary(None))
    lines = screen_module.panel_lines(summary, _scan(), 1, 5)
    assert ("!collision guard", "NOT SET UP") in lines


def test_unreported_guard_shows_no_line() -> None:
    """`koruma=None` "bilmiyorum"dur, "kapalı" DEĞİL.

    Eski çağrı biçimi (`ozetle(tur)`) korumayı hiç bildirmiyor. Onu
    "KURULU DEGIL" diye basmak, ölçüm araçlarının ekranına yanlış alarm
    koymak olurdu.
    """
    summary = summary_module.summarize(_round())
    assert summary.guard is None
    labels = _labels(screen_module.panel_lines(summary, _scan(), 1, 5))
    assert not [name for name in labels if "guard" in name]


def test_installed_guard_shows_counter_and_tightest_clearance() -> None:
    """Kurulu korumada denetlenen hareket ve en dar boşluk görünür.

    Etiket "seans" diyor çünkü sayaçlar tur başına SIFIRLANMIYOR
    (skills/guard.py:126-129): pay seçilecek sayı seans boyunca görülen
    en dar boşluktur.
    """
    lines = screen_module.panel_lines(_summary_guard(), _scan(), 1, 5)
    assert ("guard (session)", "40 checked") in lines
    assert ("  closest clearance", "8.5 mm · tip_vs_plate") in lines


def test_guard_rejection_shows_warning_line() -> None:
    """Reddedilen hareket sıfırdan büyükse UYARI (başında '!')."""
    lines = screen_module.panel_lines(_summary_guard(rejected_count=3), _scan(), 1, 5)
    assert ("!guard rejected", "3") in lines


def test_no_rejection_no_line() -> None:
    """Sıfır redde satır ayırmak paneli gürültüye boğar."""
    labels = _labels(screen_module.panel_lines(_summary_guard(), _scan(), 1, 5))
    assert "!guard rejected" not in labels


def test_no_measurement_tightest_clearance_none() -> None:
    """Hiç hareket denetlenmediyse `math.inf` ekrana ÇIKMAZ.

    inf'i milimetreye çevirip basmak "sonsuz boşluk var" demek olurdu.
    """
    report = guard_module.summary(_FakeGuard(checked=0, tightest_m=math.inf, pair=""))
    assert report.observed_tightest_mm is None
    labels = _labels(
        screen_module.panel_lines(
            summary_module.summarize(_round(), report), _scan(), 1, 5
        )
    )
    assert "  closest clearance" not in labels


def test_guard_summary_fields_match_log_line() -> None:
    """`KorumaOzeti` ile `bosluk_raporu`nun logladığı alanlar aynı olmalı.

    Aynı sayı hem ekrana hem loga gidiyor. Ayrışırlarsa "dün gece neden
    reddetti" sorusunun iki ayrı cevabı olur ve hangisinin doğru olduğu
    bilinmez. `kurulu` hariç: o yalnız ekranın sorusu, log zaten
    `koruma is None` iken hiç satır basmıyor.
    """
    source = (_REPO_ROOT / "skills" / "guard.py").read_text(encoding="utf-8")
    body = source.split("def clearance_report")[1]
    log_fields = set(re.findall(r"(\w+)=report\.", body))
    summary_fields = set(guard_module.GuardSummary.__dataclass_fields__) - {"installed"}
    assert log_fields == summary_fields, (
        f"screen and log differ: only in log={sorted(log_fields - summary_fields)} only in "
        f"summary={sorted(summary_fields - log_fields)}"
    )


# --- sebep histogramı ve bulunamayan deliklerin ADLARI -------------------
#
# `OperatorOzeti.sebepler` 2026-10-20'ye kadar HİÇ gösterilmiyordu (yalnız
# app/panel.py:599'da loglanıyordu); `eksik_delikler` ise yalnız SAYI olarak
# basılıyordu, adları düşürülüyordu. İkisinin verisi de özette hazır duruyordu.


def _multi_reason_summary() -> summary_module.OperatorSummary:
    """Altı deliğin hepsi atlanmış/düşmüş en kötü durum."""
    scan = _scan(
        skipped_items=(
            Skipped("screw_0", REASON_FILLED),
            Skipped("screw_1", REASON_FILLED),
            Skipped("screw_2", REASON_FILLED),
            Skipped("pin_0", REASON_KIND_NOT_TARGET),
            Skipped("pin_1", REASON_KIND_NOT_TARGET),
        ),
        pose_fit=_fit(
            missing_model_holes=("screw_4", "screw_5"),
            unmatched_detections=(_detection(0.70, 0.10),),
        ),
    )
    return summary_module.summarize(
        _round(
            completed=False,
            scan=scan,
            touches=(_touch_record(success=False), _touch_record(success=False)),
        ),
        guard_module.summary(_FakeGuard(rejected_count=2)),
    )


def test_reason_histogram_on_screen() -> None:
    """Atlanan ve başarısız inişleri birlikte sayan tek alan ekrana çıkıyor."""
    lines = screen_module.panel_lines(_multi_reason_summary(), _scan(), 1, 5)
    assert ("reasons", "") in lines
    assert (f"  {REASON_FILLED}", "3") in lines
    assert (f"  {REASON_KIND_NOT_TARGET}", "2") in lines
    assert (f"  {REASON_IK_UNSOLVABLE}", "2") in lines


def test_reason_order_is_deterministic() -> None:
    """Çok olan üstte, eşitlikte ada göre — aynı sahne aynı ekranı vermeli.

    `Counter.most_common()` eşit sayıları EKLEME sırasında bırakır ve o
    sıra tarama sonucunun geliş sırasına bağlıdır; aynı sahne iki koşuda
    iki farklı ekran üretebilirdi ve `--save` görüntüleri sebepsiz
    oynardı.
    """
    from collections import Counter

    order = screen_module._reason_order(Counter({"bbb": 1, "aaa": 1, "zzz": 5}))
    assert order == [("zzz", 5), ("aaa", 1), ("bbb", 1)]
    # Ters eklenmiş aynı histogram AYNI sırayı vermeli.
    assert order == screen_module._reason_order(Counter({"zzz": 5, "aaa": 1, "bbb": 1}))


def test_names_of_missing_holes_printed() -> None:
    """Sayı tek başına "hangi delik" sorusunu cevaplamıyordu."""
    lines = screen_module.panel_lines(_multi_reason_summary(), _scan(), 1, 5)
    assert ("!hole not found", "2") in lines
    assert ("  screw_4", "") in lines
    assert ("  screw_5", "") in lines


def test_worst_case_hides_no_line(drawing_cfg, monkeypatch) -> None:
    """Satırlar arttı; panel `gereken_yukseklik` ile büyüdüğü sürece hiçbiri düşmemeli.

    `vision/drawing.py:277-290` panel dolunca "+N satir gizlendi" yazıyor ve
    gizlenecek İLK şey uyarılardır — onlar listenin sonunda duruyor. D2 ile
    satır sayısı arttığı için bu yol teste bağlanıyor.

    Ölçüm, çizilen metni OKUMADAN yapılıyor: `cv2.putText` çağrıları
    kaydediliyor ve içlerinde "gizlendi" geçmemesi sınanıyor.
    """
    lines = screen_module.panel_lines(_multi_reason_summary(), _scan(), 1, 5)
    written_items: list[str] = []
    original = drawing.cv2.putText

    def _recording(canvas, text, *args, **kwargs):
        written_items.append(text)
        return original(canvas, text, *args, **kwargs)

    monkeypatch.setattr(drawing.cv2, "putText", _recording)
    drawing.draw_panel(
        drawing.needed_height(lines, drawing_cfg), lines, drawing_cfg
    )
    assert not [m for m in written_items if "hidden" in m], (
        f"the panel hid rows: {[m for m in written_items if 'hidden' in m]}"
    )
    # Negatif kontrol: panel KASITLI olarak kısılırsa uyarı ÇIKMALI --
    # yoksa test, gizlemenin hiç olmadığı bir dünyada da yeşil kalırdı.
    written_items.clear()
    drawing.draw_panel(120, lines, drawing_cfg)
    assert [m for m in written_items if "hidden" in m], "the hidden-rows warning never fires"


# --- tanı: "kameranın gördüğü" çevrim ekranına geldi ---------------------
#
# PR 4 bu sayıları ÖĞRETME penceresine çıkarmıştı; çevrim ekranına hiç
# gelmiyorlardı çünkü skills/scan.py sade `bul()` çağırıyordu ve `Tani`
# özete hiç ulaşmıyordu. Eleme sayaçları ise yalnız loga gidiyordu.


class _FakeFiltering:
    def __init__(self, **counters) -> None:
        default = {
            "contour": 8,
            "out_of_area": 2,
            "clipped": 0,
            "no_center": 0,
            "projection_error": 0,
            "accepted": 6,
        }
        default.update(counters)
        for name, value in default.items():
            setattr(self, name, value)


class _FakeDiagnostics:
    """`Tani` yerine geçen en küçük nesne — özet alanları ÖRDEK TİPİYLE okuyor."""

    def __init__(self, **changes) -> None:
        default = {
            "surface_brightness": 174.0,
            "saturation_ratio": 0.012,
            "scale_m": 0.000542,
            "hole_filtering": _FakeFiltering(),
        }
        default.update(changes)
        for name, value in default.items():
            setattr(self, name, value)


def test_diagnostics_carried_into_summary() -> None:
    """Ölçek METREDEN milimetreye çevriliyor, ham hâliyle değil."""
    summary = summary_module.summarize(_round(scan=_scan(diagnostics=_FakeDiagnostics())))
    assert summary.surface_brightness == 174.0
    assert summary.saturation_ratio == 0.012
    assert summary.scale_mm == 0.542


def test_scan_without_diagnostics_keeps_summary() -> None:
    """Tanı İSTEĞE BAĞLI; yokluğu olağan ve alanlar None kalıyor."""
    summary = summary_module.summarize(_round())
    assert summary.surface_brightness is None
    assert summary.scale_mm is None
    assert summary.hole_filtering == ()


def test_diagnostics_lines_on_screen() -> None:
    lines = screen_module.panel_lines(
        summary_module.summarize(_round(scan=_scan(diagnostics=_FakeDiagnostics()))), _scan(), 1, 5
    )
    assert ("what the camera sees", "") in lines
    assert ("  surface brightness", "174") in lines
    assert ("  saturation", "1.2%") in lines
    assert ("  scale", "0.542 mm/px") in lines


def test_cv2_can_print_turkish() -> None:
    """Depodaki "cv2 Türkçe basamaz" gerekçesi YANLIŞ — ölçüm burada duruyor.

    `ui/measurement_process.py` etiketleri "cv2.FONT_HERSHEY_* Türkçe karakter
    basamaz" diyerek ASCII tutuyordu. `opencv-python==5.0.0.93` ile
    (requirements.txt:8) bu DOĞRU DEĞİL: Türkçe harfler ASCII
    karşılıklarından FARKLI ve doğru glifler olarak çiziliyor.

    Eski OpenCV'lerde Hershey tabloları yalnız ASCII'ydi; gerekçe o günden
    kalmış. Test, sürüm yükseltmesi gerekçeyi yeniden doğru yaparsa HABER
    VERSİN diye duruyor — o gün etiket kararı yeniden düşünülmeli.
    """
    import cv2
    import numpy as np

    def _pixel(text: str) -> int:
        canvas = np.zeros((40, 200, 3), np.uint8)
        cv2.putText(
            canvas, text, (5, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1
        )
        return int((canvas > 0).sum())

    # Noktasız ı, noktalı i'den DAHA AZ piksel: nokta gerçekten çizilmiyor.
    assert _pixel("ı") < _pixel("i")
    # Şapkalı/çengelli harfler ASCII karşılığından daha ÇOK piksel.
    for turkish, ascii_equivalent in (("ğ", "g"), ("ş", "s"), ("ö", "o"), ("ç", "c")):
        assert _pixel(turkish) > _pixel(ascii_equivalent), turkish


def test_screen_labels_use_characters_cv2_can_print() -> None:
    """Etiketler bugün ASCII + orta nokta; ikisi de ölçülerek basılabiliyor.

    Bu bir ASCII dayatması DEĞİL (yukarıdaki test cv2'nin Türkçe de
    basabildiğini gösteriyor); amacı, ekrana farkında olmadan basılamayan
    bir karakter girmesini engellemek. `·` ayraç olarak kasıtlı ve
    çiziliyor (boşlukla aynı tuvali vermiyor).
    """
    allowed_non_ascii = {"·"}
    # Mümkün olan EN KALABALIK ekran: her blok açık olsun ki hiçbir etiket
    # sınanmadan kalmasın.
    crowded = summary_module.summarize(
        _round(
            completed=False,
            scan=_scan(
                diagnostics=_FakeDiagnostics(),
                pose_fit=_fit(missing_model_holes=("screw_5",)),
            ),
            touches=(_touch_record(success=False),),
        ),
        guard_module.summary(_FakeGuard(rejected_count=2)),
    )
    for label, value in screen_module.panel_lines(crowded, _scan(), 1, 5):
        for text, where_found in ((label, "label"), (value, "value")):
            leaks = {k for k in text if not k.isascii()} - allowed_non_ascii
            assert not leaks, f"unexpected character ({where_found}): {sorted(leaks)}"


def test_filtering_funnel_order_fixed() -> None:
    """Eleme bir histogram değil HUNİ: sıra kaynak sırası, sayıya göre değil.

    Sayıya göre dizmek huniyi okunmaz kılardı — kontur girer, kapılardan
    geçer, kabul çıkar.
    """
    summary = summary_module.summarize(
        _round(scan=_scan(diagnostics=_FakeDiagnostics(hole_filtering=_FakeFiltering(clipped=3))))
    )
    assert summary.hole_filtering == (
        ("contour", 8), ("out_of_area", 2), ("clipped", 3), ("accepted", 6),
    )


def test_no_hole_search_no_filtering_line() -> None:
    """Plaka bulunamadıysa delik hiç aranmaz; sıfır basmak "arandı" derdi."""
    summary = summary_module.summarize(
        _round(scan=_scan(diagnostics=_FakeDiagnostics(hole_filtering=None)))
    )
    assert summary.hole_filtering == ()
    labels = _labels(screen_module.panel_lines(summary, _scan(), 1, 5))
    assert "hole filtering" not in labels


def test_summary_does_not_know_vision_layer() -> None:
    """Tanı ördek tipiyle okunuyor; `skills/summary.py` vision'ı import etmemeli.

    Katman yönü yetenek → vision (PROJE.md §4) ve tests/test_screen.py'nin
    `test_cizim_katmani_yetenek_tanimaz` testi ters yönü yasaklıyor. Tanı
    için `isinstance` kullanmak `vision/diagnostics.py`'yi buraya sokardı.
    """
    tree = ast.parse((_REPO_ROOT / "skills" / "summary.py").read_text(encoding="utf-8"))
    for node in ast.walk(tree):
        names = []
        if isinstance(node, ast.Import):
            names = [name.name for name in node.names]
        elif isinstance(node, ast.ImportFrom) and node.module:
            names = [node.module]
        for name in names:
            assert name.split(".")[0] != "vision", f"summary.py depends on vision: {name}"
