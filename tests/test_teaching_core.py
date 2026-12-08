"""Öğretme çekirdeğinin testleri — skills/teaching.py.

Buradaki testler RENDER ETMEZ ve SİMÜLATÖR KURMAZ: sınanan şey ölçüm değil,
KARAR yollarıdır — hangi sonuç kabul edilir, hangisi reddedilir, ret kim
tarafından loglanır, ölçüm dosya yazar mı. `tests/test_panel.py`'nin kalıbı
budur ve aynı sebeple: çekirdek sunumdan bağımsız olduğu için sahte bir
bağlam yazmak kolaydır, ve bunun kolay olması bağımsızlığın kanıtıdır.

Ölçümün kendisinin doğruluğu (delik konumları gerçeğe ne kadar yakın)
tests/test_teaching.py'nin işidir ve orada gerçek sahneyle koşulur.
"""

from __future__ import annotations

import copy

import pytest

from common import settings
from driver.base import DriverError
from driver.camera import Frame
from skills import scan as scan_skill
from skills import teaching as core
from skills.gate import AutoGate, FlagGate
from skills.results import REASON_DRIVER_ERROR, REASON_OK, REASON_OPERATOR_STOPPED
from vision import teaching as teaching_logic


def _always_ok(cell, scan_pose) -> str:
    """Kol her poza gidebiliyor. `tarama_pozuna_git` SEBEP döner, bool değil."""
    return REASON_OK


def _always_fail(cell, scan_pose) -> str:
    """Kol hiçbir poza gidemiyor — ARIZA (operatör durdurması değil)."""
    return REASON_DRIVER_ERROR


@pytest.fixture
def vision_cfg() -> dict:
    return copy.deepcopy(settings.load("vision.yaml"))


@pytest.fixture
def declaration() -> core.Declaration:
    return core.Declaration(
        name="plate_test",
        size_m=(0.12, 0.08, 0.006),
        diameter_m=0.012,
        depth_m=0.004,
        filled_protrusion_m=0.002,
        default_kind="screw",
        yaw_range_rad=(-0.5, 0.5),
        kind_assignments={"hole_0": "pin"},
        kinds={
            "screw": {"target": True},
            "pin": {"target": False},
            "through": {"target": False},
        },
    )


def _hole(
    name: str, diameter_m: float = 0.012, spread_m: float = 0.0
) -> teaching_logic.MeasuredHole:
    return teaching_logic.MeasuredHole(
        name=name,
        center_xy_in_part_m=(0.02, 0.02),
        sightings=12,
        spread_m=spread_m,
        worst_error_m=spread_m,
        measured_diameter_m=diameter_m,
    )


def _raw(holes, max_spread_m: float = 0.0) -> teaching_logic.TeachingResult:
    return teaching_logic.TeachingResult(
        valid=True,
        reason=teaching_logic.REASON_OK,
        holes=tuple(holes),
        round_count=12,
        rejected_clusters=0,
        max_spread_m=max_spread_m,
    )


class FakeCell:
    """`olc`'un ihtiyaç duyduğu tek şey ayar sözlükleridir.

    Kol/kamera/dedektör yalnız `turlari_topla` içinde kullanılır ve o
    fonksiyon testlerde yerine konuyor — böylece karar yolları render
    olmadan sınanabiliyor.
    """

    def __init__(self, vision_cfg: dict, gate=None) -> None:
        self.vision_cfg = vision_cfg
        self.cell_cfg = {"scan": {"poses": []}}
        self.arm = None
        self.camera = None
        self.detector = None
        # Gerçek `Hucre` kapı verilmezse `OtomatikKapi` takıyor
        # (skills/cell.py); sahtesi de takmalı, yoksa test gerçek
        # hücrenin varsayılanını sınamamış olur.
        self.gate = gate if gate is not None else AutoGate()


# --- beyan ---------------------------------------------------------------


def test_declaration_from_dict_matches_command_line(declaration) -> None:
    """Komut satırının sözlüğü ile tipli Beyan aynı şeyi anlatmalı.

    İki biçimin ayrışması sessiz bir arıza olurdu: arayüz bir şey, komut
    satırı başka bir şey öğretirdi.
    """
    mapping = {
        "size_m": [0.12, 0.08, 0.006],
        "diameter_m": 0.012,
        "depth_m": 0.004,
        "filled_protrusion_m": 0.002,
        "default_kind": "screw",
        "yaw_range_rad": [-0.5, 0.5],
        "kind_assignments": {"hole_0": "pin"},
        "kinds": declaration.kinds,
    }
    assert core.Declaration.from_dict(mapping, name="plate_test") == declaration


def test_unknown_feed_direction_leaves_yaw_none() -> None:
    """`--no-yaw-range` None üretir; boş listeye dönüşmemeli.

    None ile [] farklıdır: None "bilinmiyor", [] "hiçbir yönelim kabul
    edilmiyor" demektir ve ikincisi her plakayı reddederdi.
    """
    mapping = {
        "size_m": [0.1, 0.1, 0.006],
        "diameter_m": 0.01,
        "depth_m": 0.004,
        "filled_protrusion_m": 0.002,
        "default_kind": "screw",
        "yaw_range_rad": None,
    }
    assert core.Declaration.from_dict(mapping).yaw_range_rad is None


def test_temporary_recipe_has_empty_hole_list(declaration) -> None:
    """Öğretme sıfır delikle başlar — bulacağı şey odur."""
    recipe = core.temporary_recipe(declaration)
    assert recipe["part"]["holes"]["extra_holes"] == []
    assert recipe["part"]["holes"]["grid"] is None
    # Dedektörün okuduğu dört alan beyandan gelmeli.
    assert recipe["part"]["body"]["size_m"] == [0.12, 0.08, 0.006]
    assert recipe["part"]["holes"]["diameter_m"] == 0.012


# --- kabul kararı --------------------------------------------------------


def test_missing_plate_rejects_measurement(monkeypatch, vision_cfg, declaration) -> None:
    monkeypatch.setattr(
        core,
        "collect_rounds",
        lambda cell, progress=None, observer=None: ([], [], core.REASON_OK),
    )
    result = core.measure(FakeCell(vision_cfg), declaration)

    assert not result.accepted
    assert result.reason == teaching_logic.REASON_NO_PLATE
    # Eşiğe hiç gelmedi: reddi çağıran loglamalı, çekirdek değil.
    assert not result.rejected_by_threshold


def test_spread_over_threshold_blocks_recipe(monkeypatch, vision_cfg, declaration) -> None:
    """Kötü bir öğretmeyi dosyaya yazmak hatayı sonraki koşulara bulaştırır."""
    limit_mm = float(settings.get(vision_cfg, "teaching.thresholds.max_spread_mm"))
    excess_m = (limit_mm + 1.0) / 1000.0

    monkeypatch.setattr(
        core,
        "collect_rounds",
        lambda cell, progress=None, observer=None: (
            [()], [None], core.REASON_OK
        ),
    )
    monkeypatch.setattr(teaching_logic, "yaw_accepted", lambda pose, interval: True)
    monkeypatch.setattr(
        teaching_logic,
        "merge",
        lambda *a, **k: _raw([_hole("hole_0"), _hole("hole_1")], excess_m),
    )

    result = core.measure(FakeCell(vision_cfg), declaration)
    assert not result.accepted
    assert result.reason == teaching_logic.REASON_SPREAD_TOO_LARGE
    # Eşik reddini çekirdek logladı; çağıran ikinci kez loglamamalı.
    assert result.rejected_by_threshold


def test_below_min_holes_rejected(monkeypatch, vision_cfg, declaration) -> None:
    monkeypatch.setattr(
        core,
        "collect_rounds",
        lambda cell, progress=None, observer=None: (
            [()], [None], core.REASON_OK
        ),
    )
    monkeypatch.setattr(teaching_logic, "yaw_accepted", lambda pose, interval: True)
    monkeypatch.setattr(
        teaching_logic, "merge", lambda *a, **k: _raw([_hole("hole_0")])
    )

    result = core.measure(FakeCell(vision_cfg), declaration)
    assert not result.accepted
    assert result.reason == teaching_logic.REASON_NO_HOLES


def test_plate_outside_yaw_range_rejects(monkeypatch, vision_cfg, declaration) -> None:
    monkeypatch.setattr(
        core,
        "collect_rounds",
        lambda cell, progress=None, observer=None: (
            [()], [None], core.REASON_OK
        ),
    )
    monkeypatch.setattr(teaching_logic, "yaw_accepted", lambda pose, interval: False)

    result = core.measure(FakeCell(vision_cfg), declaration)
    assert not result.accepted
    assert result.reason == teaching_logic.REASON_YAW_OUT_OF_RANGE


def test_diameter_warning_does_not_block_acceptance(monkeypatch, vision_cfg, declaration) -> None:
    """Çap ölçümü alan tabanlıdır ve gölge onu şişirir — uyarır, reddetmez.

    Tarife yine operatörün kumpas değeri girer; ölçülen çap yalnız çapraz
    kontroldür (config/vision.yaml'da ölçülmüş sistematik %11 şişme).
    """
    limit_mm = float(settings.get(vision_cfg, "teaching.thresholds.max_diameter_difference_mm"))
    outlier_diameter_m = declaration.diameter_m + (limit_mm + 1.0) / 1000.0

    monkeypatch.setattr(
        core,
        "collect_rounds",
        lambda cell, progress=None, observer=None: (
            [()], [None], core.REASON_OK
        ),
    )
    monkeypatch.setattr(teaching_logic, "yaw_accepted", lambda pose, interval: True)
    monkeypatch.setattr(
        teaching_logic,
        "merge",
        lambda *a, **k: _raw([_hole("hole_0", outlier_diameter_m), _hole("hole_1")]),
    )

    result = core.measure(FakeCell(vision_cfg), declaration)
    assert result.accepted, "a diameter warning must not reject teaching"
    assert [warning.hole for warning in result.diameter_warnings] == ["hole_0"]
    assert result.max_diameter_difference_mm(declaration) > limit_mm


# --- ölçüm yazmaz --------------------------------------------------------


def test_measurement_writes_no_file(monkeypatch, vision_cfg, declaration, tmp_path) -> None:
    """`olc` ile `yaz` ayrı çağrılar: araya operatörün ONAYI girecek (Faz 17).

    Tek bir `ogret()` çağrısı olsaydı onaya yer kalmaz, ölçüm doğrudan
    referans hâline gelirdi.
    """
    monkeypatch.setattr(
        core,
        "collect_rounds",
        lambda cell, progress=None, observer=None: (
            [()], [None], core.REASON_OK
        ),
    )
    monkeypatch.setattr(teaching_logic, "yaw_accepted", lambda pose, interval: True)
    monkeypatch.setattr(
        teaching_logic,
        "merge",
        lambda *a, **k: _raw([_hole("hole_0"), _hole("hole_1")]),
    )
    monkeypatch.setattr(core.settings, "CONFIG_ROOT", tmp_path)

    result = core.measure(FakeCell(vision_cfg), declaration)
    assert result.accepted
    assert list(tmp_path.rglob("*.yaml")) == [], "measuring must not write anything"

    # Yazmak ayrı bir karar ve ayrı bir çağrı.
    path = core.write(
        core.output_path(declaration.name), core.to_recipe(declaration, result), result.teaching
    )
    assert path.exists()
    assert path == tmp_path / "parts" / "plate_test.yaml"


# --- ilerleme bildirimi --------------------------------------------------


def test_progress_reported_for_every_pose_and_frame(monkeypatch, vision_cfg) -> None:
    """Arayüz ölçüm sırasında donmamalı; tek kanca bu geri çağrıdır.

    Ölçüm üç poza gidip poz başına birkaç kare alıyor (~7 s). Geri çağrı saf
    Python'dur — çekirdek Qt tanımaz.
    """
    vision_cfg["teaching"]["frames_per_pose"] = 2

    class FakeCamera:
        def get_pose_in_world(self):
            return None

        def capture_frame(self):
            # `Gozlem` karenin RENK dizisini taşıyor (ölçüm düştüğünde
            # operatöre son kare gösterilebilsin diye), o yüzden sahte
            # kamera da kare biçiminde bir şey üretmeli.
            return Frame(color=object(), depth_m=None, timestamp_s=0.0)

        def intrinsics_of(self):
            return None

    class FakeDetector:
        def find(self, frame, intrinsics, pose):
            return []

    cell = FakeCell(vision_cfg)
    cell.camera = FakeCamera()
    cell.detector = FakeDetector()
    cell.cell_cfg = {
        "scan": {
            "poses": [
                {"name": "pose_a", "position_m": [0, 0, 0], "rpy_rad": [0, 0, 0]},
                {"name": "pose_b", "position_m": [0, 0, 0], "rpy_rad": [0, 0, 0]},
            ]
        }
    }

    monkeypatch.setattr(scan_skill, "go_to_scan_pose", _always_ok)
    monkeypatch.setattr(
        teaching_logic, "to_plate_frame", lambda detections: None
    )

    notifications: list[tuple[str, int, int]] = []
    core.collect_rounds(cell, progress=lambda *record: notifications.append(record))

    poses = [record for record in notifications if record[0] == core.STAGE_POSE]
    squared = [record for record in notifications if record[0] == core.STAGE_FRAME]
    assert poses == [(core.STAGE_POSE, 1, 2), (core.STAGE_POSE, 2, 2)]
    assert len(squared) == 4, "2 poses × 2 frames"


def test_measurement_runs_without_progress_callback(monkeypatch, vision_cfg) -> None:
    """Komut satırı geri çağrı vermez; None geçilmesi bir hata olmamalı."""
    cell = FakeCell(vision_cfg)
    cell.cell_cfg = {"scan": {"poses": []}}
    rounds, poses, _reason = core.collect_rounds(cell)
    assert rounds == [] and poses == []


# --- önizleme ve gözlemci (Faz 18 PR 4) ----------------------------------


def _fake_look_cell(
    vision_cfg: dict, pose_names=("pose_a", "pose_b"), gate=None
):
    """Kolu ve kamerayı taklit eden, render etmeyen hücre."""

    class FakeCamera:
        def get_pose_in_world(self):
            return None

        def capture_frame(self):
            return Frame(color=object(), depth_m=None, timestamp_s=0.0)

        def intrinsics_of(self):
            return None

    class FakeDetector:
        def find(self, frame, intrinsics, pose):
            return []

    cell = FakeCell(vision_cfg, gate=gate)
    cell.camera = FakeCamera()
    cell.detector = FakeDetector()
    cell.cell_cfg = {
        "scan": {
            "poses": [
                {"name": name, "position_m": [0, 0, 0], "rpy_rad": [0, 0, 0]}
                for name in pose_names
            ]
        }
    }
    return cell


def test_observer_sees_every_frame(monkeypatch, vision_cfg) -> None:
    """Ölçüm sırasında görülen HER kare gözlemciye düşmeli.

    Kanca, ölçüm düştüğünde operatöre son kareyi gösterebilmek için var:
    bugün ekranda yalnız "no_plate" yazıyor ve kadraj mı ışık mı beyan mı
    yanlış söylenmiyor.
    """
    vision_cfg["teaching"]["frames_per_pose"] = 3
    cell = _fake_look_cell(vision_cfg)

    monkeypatch.setattr(scan_skill, "go_to_scan_pose", _always_ok)
    monkeypatch.setattr(
        teaching_logic, "to_plate_frame", lambda detections: None
    )

    seen_items: list = []
    core.collect_rounds(cell, observer=seen_items.append)

    assert len(seen_items) == 2 * 3, "expected poses × frames observations"
    assert [g.pose_name for g in seen_items[:3]] == ["pose_a"] * 3
    assert [g.pose_name for g in seen_items[3:]] == ["pose_b"] * 3
    for observation in seen_items:
        assert observation.frame_bgr is not None


def test_measurement_without_observer_uses_same_path(monkeypatch, vision_cfg) -> None:
    """Gözlemci verilmediğinde davranış BİREBİR eskisi gibi olmalı.

    Komut satırı hiçbir şey geçmiyor (app/teach.py); kanca oraya
    sızsaydı aynı ölçüm iki yoldan farklı koşardı.
    """
    vision_cfg["teaching"]["frames_per_pose"] = 2
    cell = _fake_look_cell(vision_cfg)

    monkeypatch.setattr(scan_skill, "go_to_scan_pose", _always_ok)
    monkeypatch.setattr(
        teaching_logic, "to_plate_frame", lambda detections: None
    )

    rounds, poses, _reason = core.collect_rounds(cell)
    assert rounds == [] and poses == []


def test_preview_pose_selected_by_name(monkeypatch, vision_cfg) -> None:
    """Önizleme, ayarda ADI yazan poza gitmeli — listenin ilkine değil.

    Pozların sırası bir gün değişirse önizleme sessizce başka bir açıdan
    bakmaya başlar ve operatör ölçümün kullanacağı kadrajı gördüğünü sanır.
    """
    vision_cfg["teaching"]["preview_pose"] = "pose_b"
    cell = _fake_look_cell(vision_cfg)

    visited: list[str] = []

    def _go(cell, pose):
        visited.append(str(pose["name"]))
        return REASON_OK

    monkeypatch.setattr(scan_skill, "go_to_scan_pose", _go)

    observation = core.preview_frame(cell)

    assert visited == ["pose_b"], "went to the first in the list"
    assert observation.pose_name == "pose_b"


def test_undefined_preview_pose_raises_settings_error(monkeypatch, vision_cfg) -> None:
    """Ayarda olmayan poz adı sessizce ilk poza düşmemeli."""
    vision_cfg["teaching"]["preview_pose"] = "no_such_pose"
    cell = _fake_look_cell(vision_cfg)

    monkeypatch.setattr(scan_skill, "go_to_scan_pose", _always_ok)

    with pytest.raises(settings.SettingsError):
        core.preview_frame(cell)


def test_unreachable_preview_pose_is_not_silent(monkeypatch, vision_cfg) -> None:
    """Kol poza gidemediyse önizleme boş kare döndürmemeli, HATA vermeli.

    Boş bir önizleme "kamera bir şey görmüyor" diye okunur; oysa sorun
    kolun oraya hiç gitmemiş olmasıdır.
    """
    vision_cfg["teaching"]["preview_pose"] = "pose_a"
    cell = _fake_look_cell(vision_cfg)

    monkeypatch.setattr(scan_skill, "go_to_scan_pose", _always_fail)

    with pytest.raises(DriverError):
        core.preview_frame(cell)


def test_refresh_detector_uses_new_declaration(monkeypatch, vision_cfg, declaration) -> None:
    """Beyan değişince dedektör yeni ÖLÇÜLERLE kurulmalı.

    Uzun ömürlü ölçüm süreci bağlantıyı açık tutarken operatör ölçüleri
    düzeltip yeniden önizliyor. Dedektör yenilenmezse önizleme bir önceki
    beyanın aradığı şeyi gösterir ve operatör düzelttiğini sanır.
    """
    cell = FakeCell(vision_cfg)
    cell.cell_cfg = {}

    given: list = []

    def _fake_make(vision_cfg, part_cfg, cell_cfg):
        given.append(part_cfg)
        return object()

    from common import factory

    monkeypatch.setattr(factory, "make_detector", _fake_make)

    core.refresh_detector(cell, declaration)

    assert cell.detector is not None
    assert len(given) == 1
    assert (
        settings.get(given[0], "part.body.size_m")[0] == declaration.size_m[0]
    ), "the detector was not built with the declared dimensions"


# --- operatör durdurması (Faz 18 PR 5) -----------------------------------
#
# Öğretme hücresi bugüne kadar kapısız kuruluyordu (OtomatikKapi) ve 3 poz /
# 12 kare / ~7 s boyunca operatörün durdurma tuşu yoktu. Tek çıkış süreci
# terminate etmekti — PyBullet çağrısının ortasında SIGTERM ve ölen bağlantı.


def test_stop_does_not_go_to_next_pose(monkeypatch, vision_cfg) -> None:
    """Bu dosyadaki en kritik test: "Durdur" bütün poz döngüsünü kırmalı.

    Poza gidilememesi bir ARIZADIR ve sıradaki poz denenir; operatörün
    durdurması bir KARARDIR ve denenmez. İkisi aynı `False`'a indirgenseydi
    "Durdur"a basan operatör kolun bir sonraki poza gitmesini izlerdi —
    düğmenin yalan söylemesi.
    """
    cell = _fake_look_cell(vision_cfg, pose_names=("pose_a", "pose_b", "pose_c"))
    visited: list[str] = []

    def _stop_event(cell_, scan_pose) -> str:
        visited.append(str(scan_pose["name"]))
        return REASON_OPERATOR_STOPPED

    monkeypatch.setattr(scan_skill, "go_to_scan_pose", _stop_event)

    rounds, poses, reason = core.collect_rounds(cell)

    assert visited == ["pose_a"], f"it kept moving after the stop: {visited}"
    assert reason == REASON_OPERATOR_STOPPED
    assert rounds == [] and poses == []


def test_unreachable_pose_tries_next_one(monkeypatch, vision_cfg) -> None:
    """Arıza yolunun bugünkü davranışı KORUNUYOR — durdurmanın ikizi değil."""
    cell = _fake_look_cell(vision_cfg, pose_names=("pose_a", "pose_b", "pose_c"))
    visited: list[str] = []

    def _fault(cell_, scan_pose) -> str:
        visited.append(str(scan_pose["name"]))
        return REASON_DRIVER_ERROR

    monkeypatch.setattr(scan_skill, "go_to_scan_pose", _fault)

    _rounds, _poses, reason = core.collect_rounds(cell)

    assert visited == ["pose_a", "pose_b", "pose_c"], "a failure dropped the whole round"
    assert reason == REASON_OK, "a failure was confused with a stop"


def test_stopped_measurement_does_not_say_no_plate(monkeypatch, vision_cfg, declaration) -> None:
    """İlk pozda durdurulan ölçümde hiç plaka pozu toplanmamış olur.

    Sıra ters olsaydı operatöre kendi bastığı düğmenin sonucu "plaka
    görülemedi" diye gösterilir, o da parçayı yeniden yerleştirmeye
    çalışırdı.
    """
    cell = _fake_look_cell(vision_cfg)
    monkeypatch.setattr(
        core,
        "collect_rounds",
        lambda cell_, progress=None, observer=None: (
            [], [], REASON_OPERATOR_STOPPED
        ),
    )

    result = core.measure(cell, declaration)

    assert not result.accepted
    assert result.reason == REASON_OPERATOR_STOPPED
    assert result.holes == ()


def test_teaching_cell_without_gate_behaves_as_before(vision_cfg) -> None:
    """Kapı verilmeyen hücre `OtomatikKapi` takar ve HİÇ durdurmaz.

    §3'ün bütün rakamları bu yoldan koşuyor: komut satırı, senaryo ve
    testler kapı geçmiyor. Kapı eklenirken bu yolun kıpırdamaması şart.
    """
    from skills.cell import Cell
    from skills.gate import AutoGate

    cell = Cell(
        arm=None,
        camera=None,
        detector=None,
        model=None,
        robot_cfg={},
        cell_cfg={},
        vision_cfg=vision_cfg,
    )
    assert isinstance(cell.gate, AutoGate)
    assert cell.gate.poll().value == "resume"


# --- plaka boyu çapraz kontrolü (Faz 18 PR 5) ----------------------------
#
# Boşluğu `ui/form.py:16-19` kendisi yazmıştı: çap için çapraz kontrol
# var, plaka boyu için yoktu ve 0.12 yerine 12 yazılınca dedektör "plaka
# bulunamadı" deyip sebebini söyleyemiyordu.


def test_decimal_slip_caught(vision_cfg) -> None:
    """Operatör 120 yerine 12 mm yazdı: tek teşhis edilebilir hata sınıfı."""
    warning = core.cross_check_size(
        (0.012, 0.008, 0.006), (0.120, 0.080), vision_cfg
    )
    assert warning is not None
    assert warning.state == core.SIZE_DECIMAL_SLIP
    assert warning.ratio == pytest.approx(10.0)


def test_reverse_decimal_slip_caught(vision_cfg) -> None:
    """12 mm'lik parçayı 120 mm diye beyan etmek de aynı hata."""
    warning = core.cross_check_size(
        (0.120, 0.080, 0.006), (0.012, 0.008), vision_cfg
    )
    assert warning is not None
    assert warning.state == core.SIZE_DECIMAL_SLIP
    assert warning.ratio == pytest.approx(0.1)


def test_matching_declaration_rules_out_dimension(vision_cfg) -> None:
    """Bu dal en az diğeri kadar değerli: beyanı eleyip operatörü kadraja
    ve ışığa yolluyor."""
    warning = core.cross_check_size(
        (0.120, 0.080, 0.006), (0.123, 0.082), vision_cfg
    )
    assert warning is not None and warning.state == core.SIZE_MATCHES


def test_swapped_axis_order_not_an_error(vision_cfg) -> None:
    """`minAreaRect`'in (genişlik, yükseklik) sırası konturun dönüşüne göre
    değişir.

    Sırayı olduğu gibi karşılaştırmak, doğru ölçüyü ama eksenleri ters
    beyan eden operatöre VAR OLMAYAN bir hata gösterirdi. Parçanın hangi
    kenarının X olduğu ayrı bir sorudur ve cevabı besleme yönü beyanıdır.
    """
    flat = core.cross_check_size(
        (0.120, 0.080, 0.006), (0.120, 0.080), vision_cfg
    )
    swapped = core.cross_check_size(
        (0.120, 0.080, 0.006), (0.080, 0.120), vision_cfg
    )
    assert flat is not None and swapped is not None
    assert flat.state == swapped.state == core.SIZE_MATCHES
    assert flat.measured_mm == swapped.measured_mm


def test_unrelated_contour_says_mismatch(vision_cfg) -> None:
    """Ne ondalık hatası ne de uyum: masada başka bir parça olabilir."""
    warning = core.cross_check_size(
        (0.120, 0.080, 0.006), (0.300, 0.040), vision_cfg
    )
    assert warning is not None and warning.state == core.SIZE_MISMATCH


def test_single_edge_tenfold_not_a_decimal_slip(vision_cfg) -> None:
    """Ondalık hatası her iki kenarı birden kaydırır; tek kenarın on katı
    olması yanlış parça ya da yanlış ölçüm demektir."""
    warning = core.cross_check_size(
        (0.012, 0.080, 0.006), (0.120, 0.080), vision_cfg
    )
    assert warning is not None and warning.state != core.SIZE_DECIMAL_SLIP


def test_no_contour_no_warning(vision_cfg) -> None:
    """Plaka bulunduysa `en_buyuk_aday_kenarlari_m` None (vision/diagnostics.py) —
    karşılaştıracak bir uyuşmazlık da yok."""
    assert core.cross_check_size(
        (0.120, 0.080, 0.006), None, vision_cfg
    ) is None


def test_zero_declaration_does_not_crash(vision_cfg) -> None:
    """Form sıfır boyu zaten reddediyor ama çekirdek ona güvenmemeli."""
    assert core.cross_check_size(
        (0.0, 0.0, 0.0), (0.120, 0.080), vision_cfg
    ) is None
    assert core.cross_check_size(
        (0.120, 0.080, 0.006), (0.0, 0.0), vision_cfg
    ) is None


# --- üzerine yazma koruması (Faz 18 PR 5) --------------------------------
#
# `yaz()` 2026-09-24'e kadar var olan tarifin üstüne SESSİZCE yazıyordu ve
# ad olarak `plaka` yazan bir operatör senaryonun referans tarifini geri
# alınamaz biçimde siliyordu.


def _recipe_and_result():
    from vision import teaching as logic

    return {"part": {"name": "x"}}, logic.TeachingResult(
        valid=True, reason=logic.REASON_OK, holes=(), round_count=1
    )


def test_existing_recipe_not_overwritten_without_permission(tmp_path) -> None:
    path = tmp_path / "plate.yaml"
    path.write_text("hand written content\n", encoding="utf-8")
    recipe, result = _recipe_and_result()

    with pytest.raises(core.OverwriteError):
        core.write(path, recipe, result)

    assert path.read_text(encoding="utf-8") == "hand written content\n"


def test_permission_writes_and_takes_backup(tmp_path) -> None:
    """Yedek operatörün geri dönüş yolu: onay bir kez verilir, hata kalıcıdır."""
    path = tmp_path / "plate.yaml"
    old = "# Drilled plate\nsimulation:\n  teaching_never_produces_this: true\n"
    path.write_text(old, encoding="utf-8")
    recipe, result = _recipe_and_result()

    core.write(path, recipe, result, overwrite=True)

    assert core.backup_path(path).read_text(encoding="utf-8") == old
    assert path.read_text(encoding="utf-8").startswith(core.GENERATED_MARKER)


def test_new_file_takes_no_backup(tmp_path) -> None:
    """Yedeklenecek bir şey yok; boş bir .yedek dosyası kafa karıştırırdı."""
    path = tmp_path / "new.yaml"
    recipe, result = _recipe_and_result()

    core.write(path, recipe, result)

    assert path.exists()
    assert not core.backup_path(path).exists()


def test_recipe_status_distinguishes_hand_written() -> None:
    """Depodaki gerçek dosyalar üzerinde: ayrım işe yaramazsa uyarı da yanlış
    ağırlıkta çıkar."""
    from common import settings

    parts = settings.CONFIG_ROOT / "parts"
    assert core.recipe_status(parts / "plate.yaml") == core.RECIPE_HAND_WRITTEN
    assert (
        core.recipe_status(parts / "plate_taught.yaml")
        == core.RECIPE_TAUGHT
    )
    assert core.recipe_status(parts / "no_such_part.yaml") == core.RECIPE_ABSENT


def test_generated_marker_is_first_header_line(tmp_path) -> None:
    """Sabit ile başlık ayrışırsa `tarif_durumu` her dosyayı 'elle yazılmış'
    sayar ve üretilmiş tarifler gereksiz yere ağır uyarı alır."""
    path = tmp_path / "new.yaml"
    recipe, result = _recipe_and_result()

    core.write(path, recipe, result)

    first_line = path.read_text(encoding="utf-8").splitlines()[0]
    assert first_line.startswith(core.GENERATED_MARKER)
    assert core.recipe_status(path) == core.RECIPE_TAUGHT


def test_unreadable_file_treated_as_hand_written(tmp_path) -> None:
    """Şüphede ağır olan taraf seçilir: yanlış tarafa düşmek dosyayı siler."""
    path = tmp_path / "broken.yaml"
    path.write_bytes(b"\xff\xfe\x00bozuk")

    assert core.recipe_status(path) == core.RECIPE_HAND_WRITTEN


def test_can_stop_inside_frame_loop(monkeypatch, vision_cfg) -> None:
    """Kare almak HAREKET DEĞİLDİR ve `skills/waiting.py` orada yoklamaz.

    Poz başına dört kare ~2.4 saniye sürüyor; yoklama kare döngüsünde
    olmasaydı durdurma ancak bir sonraki poz geçişinde yakalanırdı.
    ÖLÇÜLDÜ (2026-09-24): yoklama eklenmeden önce 1.204 s, sonra
    0.052-0.498 s (gecikme o anki kare render'ının kalanı).
    """
    vision_cfg["teaching"]["frames_per_pose"] = 4
    stopped = {"yes": False}
    cell = _fake_look_cell(
        vision_cfg, gate=FlagGate(lambda: stopped["yes"])
    )
    monkeypatch.setattr(scan_skill, "go_to_scan_pose", _always_ok)

    received_frames = {"count": 0}
    original_look = core.look

    def _counting_look(cell_, pose_name=""):
        received_frames["count"] += 1
        # İkinci karede operatör "Durdur"a bastı.
        if received_frames["count"] == 2:
            stopped["yes"] = True
        return original_look(cell_, pose_name)

    monkeypatch.setattr(core, "look", _counting_look)

    _rounds, _poses, reason = core.collect_rounds(cell)

    assert reason == REASON_OPERATOR_STOPPED
    # Üçüncü kare HİÇ alınmamalı: iki poz x dört kare = 8 kare olacaktı.
    assert received_frames["count"] == 2, f"a frame was taken after the stop: {received_frames}"


def test_frame_loop_polls_without_gate_too(monkeypatch, vision_cfg) -> None:
    """`OtomatikKapi` daima DEVAM döner: yoklama satırı komut satırı
    yolunda ATIL ve §3'ün rakamları kıpırdamaz."""
    vision_cfg["teaching"]["frames_per_pose"] = 3
    cell = _fake_look_cell(vision_cfg)
    monkeypatch.setattr(scan_skill, "go_to_scan_pose", _always_ok)
    monkeypatch.setattr(
        teaching_logic, "to_plate_frame", lambda detections: None
    )

    seen_items: list = []
    _rounds, _poses, reason = core.collect_rounds(cell, observer=seen_items.append)

    assert reason == REASON_OK
    assert len(seen_items) == 2 * 3, "the frame count changed in a cell without a gate"


# --- ad doğrulaması: dosya yolu tek geçitten (Faz 18 PR 6e) --------------


@pytest.mark.parametrize(
    "name",
    [
        "../cell",          # config/parts/../cell.yaml = config/cell.yaml
        "../../etc/passwd",
        "/absolute/path",
        "plate/sub",
        "plate.yaml",       # nokta: uzantıyı çekirdek koyar
        "plate v2",         # boşluk
        "",
    ],
)
def test_output_path_rejects_dangerous_name(name) -> None:
    """Ad dosya yoluna doğrudan giriyor; kapı `cikti_yolu`'nda.

    `--name ../cell` komut satırında doğrulanmıyordu ve
    `config/parts/../cell.yaml`, yani hücre ayarının ta kendisini hedef
    gösteriyordu. PR 5'in üzerine yazma koruması bu deliği daralttı ama
    kapatmadı: `--overwrite` ile birlikte dosya gerçekten eziliyordu.
    """
    with pytest.raises(core.InvalidNameError):
        core.output_path(name)


def test_output_path_puts_valid_name_under_config_parts() -> None:
    path = core.output_path("plate-v2_small")

    assert path.parent == core.settings.CONFIG_ROOT / "parts"
    assert path.name == "plate-v2_small.yaml"


def test_name_pattern_defined_in_one_place() -> None:
    """Form ile çekirdek aynı kalıbı kullanmalı.

    İki kopya ayrışsaydı bir ad formda geçerli, komut satırında geçersiz
    olurdu — ya da tersi, ki tehlikeli olan o.
    """
    from ui import form

    assert form._NAME_PATTERN is core.NAME_PATTERN
