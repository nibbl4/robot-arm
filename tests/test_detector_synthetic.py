"""Dedektörün karar yolları — SENTETİK kare, render yok, simülatör yok.

tests/test_detector.py pahalıdır: PyBullet kurar ve kare başına ~0.65 s
render eder, o yüzden az sayıda yerleşim dener. Burada sınanan şey görüntü
kalitesi değil KARAR YOLLARI olduğu için kare elle çizilir; bütün dosya
saniyenin altında koşar ve her testte plakanın nerede durduğu tam olarak
bilinir.

Kare elle çizildiği için "gerçekten böyle mi görünüyor" sorusunu bu dosya
CEVAPLAMAZ; o soru render eden diğer dosyanın işidir. Buradaki testlerin
kapsadığı şey, render ile üretilmesi ya pahalı ya imkânsız olan durumlardır:
kadraj dışına taşan plaka, plakanın hiç bulunamaması ve sıfırdan farklı
mercek distorsiyonu (simülasyon ideal pinhole olduğu için orada katsayılar
her zaman sıfırdır).
"""

from __future__ import annotations

import copy
import math

import cv2
import numpy as np
import pytest

from common import factory, settings
from driver.base import Pose
from driver.camera import Frame, Intrinsics
from vision import projection
from vision.detector import KIND_HOLE, KIND_PART
from vision.diagnostics import DiagnosticsProvider

# Ölçülen gri değerler (config/vision.yaml, leke_esik_orani açıklaması):
# plaka yüzeyi 174, boş delik 17. Masa plakadan koyu.
_PLATE_GRAY = 174
_HOLE_GRAY = 17
_TABLE_GRAY = 60

# Gerçek kurulumun sayıları: 640x480, 55 derece dikey görüş açısı ve
# tarama_merkez'in 0.250 m bakış mesafesi (config/cell.yaml). Ölçek böylece
# gerçekteki 0.542 mm/piksel çıkar — eşiklerin anlamlı kalması için şart.
_WIDTH = 640
_HEIGHT = 480
_FOV_DEG = 55.0
_VIEW_DISTANCE_M = 0.250


@pytest.fixture(scope="module")
def cell_cfg() -> dict:
    return settings.load("cell.yaml")


@pytest.fixture(scope="module")
def part_cfg(cell_cfg: dict) -> dict:
    return settings.load(settings.get(cell_cfg, "cell.part.definition_file"))


@pytest.fixture(scope="module")
def vision_cfg() -> dict:
    return settings.load("vision.yaml")


@pytest.fixture(scope="module")
def plane_z(cell_cfg: dict, part_cfg: dict) -> float:
    """Plakanın üst yüzeyi — dedektörün ışını kestiği düzlem."""
    return float(settings.get(cell_cfg, "cell.work_surface_height_m")) + float(
        settings.get(part_cfg, "part.body.size_m")[2]
    )


def _intrinsics(distortion: tuple[float, ...] = (0.0,) * 5) -> Intrinsics:
    focal = (_HEIGHT / 2.0) / math.tan(math.radians(_FOV_DEG) / 2.0)
    return Intrinsics(
        fx=focal,
        fy=focal,
        cx=_WIDTH / 2.0,
        cy=_HEIGHT / 2.0,
        width=_WIDTH,
        height=_HEIGHT,
        distortion=distortion,
    )


def _camera_pose(plane_z: float) -> Pose:
    """Düzleme tam tepeden bakan kamera; +Z bakış yönü aşağı."""
    return Pose.from_rpy([0.0, 0.0, plane_z + _VIEW_DISTANCE_M], [math.pi, 0.0, 0.0])


def _hole_centers_m(part_cfg: dict, center_m, yaw_rad: float) -> list[tuple]:
    """Izgaradaki deliklerin dünya konumları — tarif dosyasından türetilir."""
    grid = settings.get(part_cfg, "part.holes.grid")
    row = int(settings.get(grid, "row"))
    col = int(settings.get(grid, "col"))
    row_spacing = float(settings.get(grid, "row_spacing_m"))
    col_spacing = float(settings.get(grid, "col_spacing_m"))

    centers = []
    for i in range(row):
        for j in range(col):
            x = (j - (col - 1) / 2.0) * col_spacing
            y = (i - (row - 1) / 2.0) * row_spacing
            centers.append(
                (
                    center_m[0] + x * math.cos(yaw_rad) - y * math.sin(yaw_rad),
                    center_m[1] + x * math.sin(yaw_rad) + y * math.cos(yaw_rad),
                )
            )
    return centers


def _draw_test_frame(
    intrinsics_of: Intrinsics,
    camera_pose: Pose,
    plane_z: float,
    part_cfg: dict,
    center_m,
    yaw_rad: float = 0.0,
    draw_plate: bool = True,
) -> tuple[Frame, list[tuple]]:
    """Plakayı ve deliklerini çizer; (kare, delik merkezleri dünyada) döner.

    Dünya noktaları piksele projeksiyon.piksele_dusur ile düşürülür, yani
    dedektörün kullandığı modelin TA KENDİSİ ile. Böylece testin beklediği
    konum ile karenin gösterdiği konum arasında yorum farkı kalmaz.
    """
    image = np.full((_HEIGHT, _WIDTH, 3), _TABLE_GRAY, dtype=np.uint8)
    size_m = settings.get(part_cfg, "part.body.size_m")
    diameter_m = float(settings.get(part_cfg, "part.holes.diameter_m"))

    def to_pixel(x: float, y: float) -> tuple[float, float]:
        return projection.project_to_pixel(
            intrinsics_of, camera_pose, (x, y, plane_z)
        )

    if draw_plate:
        half_x, half_y = float(size_m[0]) / 2.0, float(size_m[1]) / 2.0
        corners = []
        for mark_x, mark_y in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
            local_x, local_y = mark_x * half_x, mark_y * half_y
            corners.append(
                to_pixel(
                    center_m[0]
                    + local_x * math.cos(yaw_rad)
                    - local_y * math.sin(yaw_rad),
                    center_m[1]
                    + local_x * math.sin(yaw_rad)
                    + local_y * math.cos(yaw_rad),
                )
            )
        cv2.fillPoly(
            image,
            [np.round(np.array(corners)).astype(np.int32)],
            (_PLATE_GRAY,) * 3,
        )
    else:
        image[:] = _PLATE_GRAY

    centers = _hole_centers_m(part_cfg, center_m, yaw_rad)
    for x, y in centers:
        center_px = to_pixel(x, y)
        edge_px = to_pixel(x + diameter_m / 2.0, y)
        radius_px = math.dist(center_px, edge_px)
        cv2.circle(
            image,
            (int(round(center_px[0])), int(round(center_px[1]))),
            int(round(radius_px)),
            (_HOLE_GRAY,) * 3,
            thickness=cv2.FILLED,
            lineType=cv2.LINE_AA,
        )

    return Frame(color=image, depth_m=None, timestamp_s=0.0), centers


def _error_mm(detection, center_m) -> float:
    return math.dist(detection.pose_in_world.position_m[:2], center_m) * 1000.0


def _nearest_error_mm(detections, center_m) -> float:
    holes = [t for t in detections if t.kind == KIND_HOLE]
    return min((_error_mm(t, center_m) for t in holes), default=float("inf"))


# --- referans: sentetik kare gerçekten çalışıyor mu -----------------------


def test_synthetic_frame_all_holes_found(
    vision_cfg, part_cfg, cell_cfg, plane_z
) -> None:
    """Dosyanın geri kalanı buna dayanır: kare doğru çizilmiş ve tespit ediliyor."""
    intrinsics = _intrinsics()
    pose = _camera_pose(plane_z)
    frame, centers = _draw_test_frame(intrinsics, pose, plane_z, part_cfg, (0.0, 0.0))

    detector = factory.make_detector(vision_cfg, part_cfg, cell_cfg)
    detections = detector.find(frame, intrinsics, pose)

    assert sum(1 for t in detections if t.kind == KIND_PART) == 1
    assert sum(1 for t in detections if t.kind == KIND_HOLE) == len(centers)
    for center in centers:
        assert _nearest_error_mm(detections, center) < 0.5


# --- kırpılmış leke ------------------------------------------------------


def test_hole_outside_frame_not_reported(
    vision_cfg, part_cfg, cell_cfg, plane_z
) -> None:
    """Görüntü kenarında kesilen delik tespit olarak DÖNMEMELİ.

    Kırpılmış leke mevcut süzgeçlerin ikisini de geçiyordu: alan süzgeci
    (min_area_ratio 0.30) lekenin %63'ü kesilene kadar eleme yapmıyor,
    solidity ise hiç yapamıyor — daireyi düz bir kenarla kesince kalan parça
    yine dışbükeydir (ölçüldü: solidity %63 kırpmada bile 0.959).

    Bildirilseydi merkezi milimetrelerce kaymış olurdu; sinsi olan da bu:
    kayma eşleştiricinin max_residual_m sınırının (3 mm) altında kaldığı
    sürece tespit GEÇERLİ inlier sayılır, oturtmayı içeriden bozar ve sapma
    istatistiğinde hiç görünmez.
    """
    intrinsics = _intrinsics()
    pose = _camera_pose(plane_z)

    # Plakayı sola kaydır: sol sütundaki iki delik kadrajın dışına taşsın.
    # Kayma piksel değil METRE olarak verilir ve ölçekten türetilir.
    scale_m = projection.metres_per_pixel(intrinsics, pose, plane_z)
    half_width_m = (_WIDTH / 2.0) * scale_m
    col_spacing = float(
        settings.get(part_cfg, "part.holes.grid.col_spacing_m")
    )
    center = (-(half_width_m - col_spacing), 0.0)

    frame, centers = _draw_test_frame(intrinsics, pose, plane_z, part_cfg, center)
    detector = factory.make_detector(vision_cfg, part_cfg, cell_cfg)
    detections = detector.find(frame, intrinsics, pose)

    clipped = [m for m in centers if m[0] < center[0]]
    healthy = [m for m in centers if m[0] > center[0]]
    assert clipped and healthy, "the placement makes the test meaningless"

    for center_m in clipped:
        assert _nearest_error_mm(detections, center_m) > 3.0, (
            f"hole {center_m} outside the frame was reported"
        )
    for center_m in healthy:
        assert _nearest_error_mm(detections, center_m) < 0.5, (
            f"good hole {center_m} was lost; the filter is too wide"
        )


# --- plaka bulunamazsa ---------------------------------------------------


def _frame_without_plate(intrinsics, pose, plane_z, part_cfg):
    """Plaka konturunun bulunamadığı kare: yüzey tüm kadrajı dolduruyor.

    Konturun alanı beklenenin max_area_ratio katını (2.5) çok aşar, o
    yüzden plaka süzgeçten geçemez — gerçek hücrede plakanın kadrajı
    doldurması ya da kenardan taşmasıyla aynı durum.
    """
    return _draw_test_frame(intrinsics, pose, plane_z, part_cfg, (0.0, 0.0), draw_plate=False)


def test_missing_plate_searches_whole_image(
    vision_cfg, part_cfg, cell_cfg, plane_z
) -> None:
    """search_whole_image_if_missing: true iken delikler yine bulunmalı."""
    intrinsics = _intrinsics()
    pose = _camera_pose(plane_z)
    frame, centers = _frame_without_plate(intrinsics, pose, plane_z, part_cfg)

    detector = factory.make_detector(vision_cfg, part_cfg, cell_cfg)
    detections = detector.find(frame, intrinsics, pose)

    assert not [t for t in detections if t.kind == KIND_PART], "no plate should have been found"
    assert len([t for t in detections if t.kind == KIND_HOLE]) == len(centers)
    for center in centers:
        assert _nearest_error_mm(detections, center) < 0.5


def test_missing_plate_no_detection_when_disabled(
    vision_cfg, part_cfg, cell_cfg, plane_z
) -> None:
    """Ayar false iken dedektör erken döner — dalın diğer yarısı.

    Bu dal 2026-09-08'e kadar hiç koşulmamıştı. Satranç tahtasının 10 sahte
    leke ürettiği olay (PROJE.md §14) tam buradan gelmişti: plaka
    bulunamayınca tüm görüntü aranıyor ve masadaki her koyu şey aday oluyor.
    """
    closed = copy.deepcopy(vision_cfg)
    closed["detector"]["plate"]["search_whole_image_if_missing"] = False

    intrinsics = _intrinsics()
    pose = _camera_pose(plane_z)
    frame, _ = _frame_without_plate(intrinsics, pose, plane_z, part_cfg)

    detector = factory.make_detector(closed, part_cfg, cell_cfg)
    assert detector.find(frame, intrinsics, pose) == []


# --- mercek distorsiyonu -------------------------------------------------
#
# SİMÜLASYONDA BU YOL HİÇ KOŞULMUYOR: sim/pybullet_camera.py iç parametreleri
# render görüş açısından türetiyor ve distorsiyonu (0,0,0,0,0) veriyor. Yani
# vision/projection.py'nin undistortPoints çağrısı bugüne kadar yalnız
# katsayıların sıfır olduğu durumda sınandı. Gerçek kameraya geçişte
# (PROJE.md Faz 15) ilk kırılacak yer burasıdır; aşağıdaki iki test o yolu
# şimdiden koşturuyor.

_K1 = -0.10  # sıradan bir USB merceğin büyüklük mertebesi (projeksiyon.py)


def _frame_corner_m(intrinsics_of, camera_pose, plane_z, part_cfg):
    """Plakayı kadrajda tutan EN UÇ merkez konumu.

    Distorsiyon görüntü merkezinde neredeyse yoktur; yarıçapın karesiyle
    büyür. Plaka kadrajın ortasındayken k1 = -0.10 bile deliği yalnız 0.30 mm
    kaydırıyor (ölçüldü) — yani ortada yapılan bir sınama düzeltmenin çalışıp
    çalışmadığını AYIRT EDEMEZ. Bu yüzden plaka, tümüyle kadrajda kalacak
    şekilde köşeye kadar itilir. Sınır ölçekten türetilir, elle yazılmaz:
    kadrajın yarısı eksi plakanın yarısı eksi bir delik çapı pay.
    """
    scale_m = projection.metres_per_pixel(
        intrinsics_of, camera_pose, plane_z
    )
    size_m = settings.get(part_cfg, "part.body.size_m")
    diameter_m = float(settings.get(part_cfg, "part.holes.diameter_m"))
    return (
        (_WIDTH / 2.0) * scale_m - float(size_m[0]) / 2.0 - diameter_m,
        (_HEIGHT / 2.0) * scale_m - float(size_m[1]) / 2.0 - diameter_m,
    )


def test_distorted_camera_positions_correct(
    vision_cfg, part_cfg, cell_cfg, plane_z
) -> None:
    """Katsayılar sıfır olmadığında da delik konumu doğru çıkmalı."""
    intrinsics = _intrinsics((_K1, 0.0, 0.0, 0.0, 0.0))
    pose = _camera_pose(plane_z)
    center = _frame_corner_m(intrinsics, pose, plane_z, part_cfg)
    frame, centers = _draw_test_frame(intrinsics, pose, plane_z, part_cfg, center)

    detector = factory.make_detector(vision_cfg, part_cfg, cell_cfg)
    detections = detector.find(frame, intrinsics, pose)

    assert len([t for t in detections if t.kind == KIND_HOLE]) == len(centers)
    for center in centers:
        assert _nearest_error_mm(detections, center) < 0.5


def test_ignoring_distortion_exceeds_error_budget(
    vision_cfg, part_cfg, cell_cfg, plane_z
) -> None:
    """Kontrol testi: düzeltme uygulanmazsa sapma gerçekten büyümeli.

    Bu olmadan yukarıdaki test bir şey KANITLAMAZ — düzeltme sessizce
    kaldırılsa bile geçmeye devam edebilirdi. Burada aynı bozuk kare, ideal
    (distorsiyonsuz) iç parametrelerle çözülüyor ve sapmanın §3'ün 3.0 mm'lik
    hata bütçesini aştığı gösteriliyor.
    """
    distorted_intrinsics = _intrinsics((_K1, 0.0, 0.0, 0.0, 0.0))
    ideal_intrinsics = _intrinsics()
    pose = _camera_pose(plane_z)
    center = _frame_corner_m(distorted_intrinsics, pose, plane_z, part_cfg)
    frame, centers = _draw_test_frame(distorted_intrinsics, pose, plane_z, part_cfg, center)

    detector = factory.make_detector(vision_cfg, part_cfg, cell_cfg)
    detections = detector.find(frame, ideal_intrinsics, pose)

    worst = max(_nearest_error_mm(detections, m) for m in centers)
    assert worst > 3.0, (
        f"with distortion ignored the worst error is {worst:.2f} mm; the check test cannot tell "
        "them apart"
    )


# --- yüzey parlaklığı UZAMSAL bir alan (2026-09-22) ----------------------
#
# `_yuzey_parlakligi` maskenin tamamından TEK 75. persentil döndürüyordu ve
# hem eşiklemeyi hem boş/dolu sınıflandırmasını besliyordu. Gradyan altında
# — plakanın bir ucu diğerinden koyuyken — delik SAYISI doğru kalıyor ama
# konumlar kayıyordu; §3'te ölçülen 2.48 mm, hata bütçesinin %83'ü. Sinsi
# olan buydu: sayıya bakan operatör hiçbir şeyin bozulmadığını sanıyordu.
#
# Burada render yok: gradyan kareye elle uygulanıyor, testler saniyenin
# altında koşuyor.


def _apply_gradient(frame: Frame, severity: float) -> Frame:
    """Soldan sağa doğrusal kararma — `vision/degradation.brightness_gradient`
    ile aynı biçim, ama o modül ÜRETİM YOLUNDA KOŞMUYOR (AST testiyle
    zorlanıyor) ve testten de import edilemez; o yüzden burada kuruluyor.
    """
    image = frame.color.astype(np.float32)
    width = image.shape[1]
    factor = np.linspace(1.0, 1.0 - severity, width, dtype=np.float32)
    image *= factor[None, :, None]
    return Frame(
        color=np.clip(image, 0, 255).astype(np.uint8),
        depth_m=frame.depth_m,
        timestamp_s=frame.timestamp_s,
    )


def test_brightness_field_equals_global_in_flat_light(
    cell_cfg, part_cfg, vision_cfg, plane_z
) -> None:
    """DÜZ aydınlatmada yerel kestirim, global persentille aynı olmalı.

    Düzeltmenin doğru olduğunun asıl kanıtı budur: bozulmamış sahnede
    hiçbir şey değişmemeli. Bu tutmazsa yapılan şey düzeltme değil,
    eşiklerin sessizce kaydırılmasıdır.
    """
    intrinsics = _intrinsics()
    camera_pose = _camera_pose(plane_z)
    # Kamera (0,0)'a tepeden bakıyor (`_kamera_pozu`); plaka oraya konur.
    frame, _ = _draw_test_frame(intrinsics, camera_pose, plane_z, part_cfg, (0.0, 0.0))

    gray = cv2.cvtColor(frame.color, cv2.COLOR_BGR2GRAY)
    mask = np.zeros(gray.shape, dtype=np.uint8)
    mask[gray > (_TABLE_GRAY + _PLATE_GRAY) // 2] = 255

    detector = factory.make_detector(vision_cfg, part_cfg, cell_cfg)
    global_value = detector._surface_brightness(gray, mask)
    area = detector._surface_brightness_region(gray, mask, 40.0, global_value)

    inside_plate = area[mask > 0]
    assert np.allclose(inside_plate, global_value, atol=1.0), (
        "under flat light the field departed from the global value: "
        f"{inside_plate.min():.1f}..{inside_plate.max():.1f} vs {global_value:.1f}"
    )


def test_brightness_field_follows_gradient(
    cell_cfg, part_cfg, vision_cfg, plane_z
) -> None:
    """Gradyan altında alan UZAMSAL olarak değişmeli — tek sayı olamaz."""
    intrinsics = _intrinsics()
    camera_pose = _camera_pose(plane_z)
    frame, _ = _draw_test_frame(intrinsics, camera_pose, plane_z, part_cfg, (0.0, 0.0))
    frame = _apply_gradient(frame, 0.4)

    gray = cv2.cvtColor(frame.color, cv2.COLOR_BGR2GRAY)
    mask = np.zeros(gray.shape, dtype=np.uint8)
    mask[gray > _TABLE_GRAY + 10] = 255

    detector = factory.make_detector(vision_cfg, part_cfg, cell_cfg)
    global_value = detector._surface_brightness(gray, mask)
    area = detector._surface_brightness_region(gray, mask, 40.0, global_value)

    inside = area[mask > 0]
    scatter = float(inside.max() - inside.min())
    assert scatter > 10.0, (
        f"the field does not follow the gradient; spread is only {scatter:.1f} grey levels"
    )


# NOT — GRADYAN ALTINDA KONUM TESTİ BURADA DEĞİL, `tests/test_detector.py`'de.
#
# Önce burada denendi ve ÇALIŞMADI: elle çizilen karede eski kod da yeni kod
# da aynı sapmayı veriyor (0.2548 mm, gradyan 0.0 ile 0.8 arasında
# değişmiyor). Sebep, sentetik karenin kusuru değil doğası: plaka 174, delik
# 17 olarak DÜZ boyanıyor, yani aradaki geçiş bir pikselle bitiyor. Eşiğin
# nereye düştüğü o rampada bir şeyi kıpırdatmıyor. Render'lı karede geçiş
# gölgeyle birlikte birkaç piksele yayılıyor ve 2.48 mm'lik kayma tam orada
# doğuyor.
#
# Kareyi düşecek şekilde çizmek mümkündü ve yapılmadı: o, testin hatayı
# yakalaması değil, hatayı taklit eden bir kare uydurulması olurdu.



# --- tanı: ölçülür ve bildirilir, karara girmez --------------------------
#
# Faz 18 PR 4. Bu bölümdeki hiçbir sayı bir eşiği beslemiyor; testler de
# bunu ayrıca kanıtlıyor (aşağıdaki ilk test).


def test_find_with_diagnostics_gives_same_detections(
    vision_cfg, part_cfg, cell_cfg, plane_z
) -> None:
    """`bul()` ile `bul_ve_tani()[0]` TAM FLOAT EŞİTLİKTE aynı olmalı.

    Refactor'ün bekçisi: `bul()` artık `bul_ve_tani`'nin ince bir
    sarmalayıcısı ve yüzey parlaklığı `_delikleri_bul`dan yukarı taşındı.
    Yaklaşık karşılaştırma bu testi işe yaramaz kılardı — yakalaması
    gereken kayma zaten son basamaklarda doğar.
    """
    intrinsics = _intrinsics()
    pose = _camera_pose(plane_z)
    frame, _ = _draw_test_frame(intrinsics, pose, plane_z, part_cfg, (0.0, 0.0))

    detector = factory.make_detector(vision_cfg, part_cfg, cell_cfg)
    plain = detector.find(frame, intrinsics, pose)
    with_diagnostics, diagnostics = detector.find_with_diagnostics(frame, intrinsics, pose)

    assert len(plain) == len(with_diagnostics)
    for a, b in zip(plain, with_diagnostics):
        assert a.kind == b.kind
        assert a.pose_in_world.position_m == b.pose_in_world.position_m
        assert a.confidence == b.confidence
    assert diagnostics.plate_found is True


def test_diagnostics_provider_contract(vision_cfg, part_cfg, cell_cfg) -> None:
    """Dedektör isteğe bağlı tanı yeteneğini gerçekten ilan etmeli.

    Çağıran taraf `isinstance(..., TaniVerebilen)` ile soruyor; protokol
    ile uygulama ayrışırsa tanı sessizce hiç üretilmez.
    """
    detector = factory.make_detector(vision_cfg, part_cfg, cell_cfg)
    assert isinstance(detector, DiagnosticsProvider)


def test_saturation_ratio_measured(
    vision_cfg, part_cfg, cell_cfg, plane_z
) -> None:
    """Plakanın bilinen bir kesri doygunluğa itilir; oran onu bulmalı."""
    intrinsics = _intrinsics()
    pose = _camera_pose(plane_z)
    frame, _ = _draw_test_frame(intrinsics, pose, plane_z, part_cfg, (0.0, 0.0))

    detector = factory.make_detector(vision_cfg, part_cfg, cell_cfg)
    _, clean = detector.find_with_diagnostics(frame, intrinsics, pose)
    assert clean.saturation_ratio == pytest.approx(0.0, abs=1e-6)

    # Plakanın sol yarısını doyur. Plaka merkezi kadrajın ortasında, yani
    # sol yarı plakanın da sol yarısını kesiyor.
    bright = frame.color.copy()
    bright[:, : _WIDTH // 2] = np.where(
        bright[:, : _WIDTH // 2] == _PLATE_GRAY, 255, bright[:, : _WIDTH // 2]
    )
    _, saturated = detector.find_with_diagnostics(
        Frame(color=bright, depth_m=None, timestamp_s=0.0), intrinsics, pose
    )

    assert saturated.saturation_ratio > 0.3, (
        f"half the plate is at 255 but the ratio is only {saturated.saturation_ratio:.3f}"
    )
    assert saturated.saturation_ratio < 0.7


def test_saturation_measured_from_plate_not_search_region(
    vision_cfg, part_cfg, cell_cfg, plane_z
) -> None:
    """Oran GENİŞLETİLMEMİŞ plaka maskesinden ölçülmeli, arama bölgesinden değil.

    Arama maskesi kenardaki deliği kırpmamak için plakanın dışına bilerek
    taşıyor (`mask_margin_hole_diameters`). Oradaki pikseller PLAKADAKİ
    ışığın kırpılıp kırpılmadığı hakkında hiçbir şey söylemez. Aynı ayrım
    PR 2'de yüzey parlaklığı alanında ölçülmüştü ve gözden kaçtığında
    10 turda 13 yanlış tespit üretmişti.

    Sınama iki maskeyi DOĞRUDAN karşılaştırıyor (dosyadaki parlaklık alanı
    testiyle aynı kalıp): taşma bölgesi doyurulur, iki maskenin verdiği
    oran ayrışmalıdır. Kareyi baştan öyle çizmek mümkün değildi — plakanın
    çevresine 255'lik bir bant koymak Otsu'nun ayırdığı kümeyi değiştirir
    ve plakanın konturunu da büyütürdü.
    """
    intrinsics = _intrinsics()
    pose = _camera_pose(plane_z)
    frame, _ = _draw_test_frame(intrinsics, pose, plane_z, part_cfg, (0.0, 0.0))

    detector = factory.make_detector(vision_cfg, part_cfg, cell_cfg)
    gray = cv2.cvtColor(frame.color, cv2.COLOR_BGR2GRAY)
    scale_m = projection.metres_per_pixel(intrinsics, pose, plane_z)

    search_result = detector._find_plate(gray, scale_m)
    assert search_result.box is not None

    search_mask = detector._hole_search_mask(gray.shape, search_result.box, scale_m)
    reference_mask = detector._plate_mask(gray.shape, search_result.box)

    overflow = (search_mask > 0) & (reference_mask == 0)
    assert overflow.any(), "the search mask never extends beyond the plate"
    gray[overflow] = 255

    from_plate = detector._saturation_ratio(gray, reference_mask)
    from_search = detector._saturation_ratio(gray, search_mask)

    assert from_plate == pytest.approx(0.0, abs=1e-6), (
        f"the overflow region was counted as plate: {from_plate:.3f}"
    )
    assert from_search > 0.2, (
        "the test does not test itself: the overflow region is not in the search mask either"
    )


def test_scale_mm_per_pixel_reported(
    vision_cfg, part_cfg, cell_cfg, plane_z
) -> None:
    """Bildirilen ölçek, projeksiyonun bağımsız hesabıyla aynı olmalı."""
    intrinsics = _intrinsics()
    pose = _camera_pose(plane_z)
    frame, _ = _draw_test_frame(intrinsics, pose, plane_z, part_cfg, (0.0, 0.0))

    detector = factory.make_detector(vision_cfg, part_cfg, cell_cfg)
    _, diagnostics = detector.find_with_diagnostics(frame, intrinsics, pose)

    expected = projection.metres_per_pixel(intrinsics, pose, plane_z)
    assert diagnostics.scale_m == pytest.approx(expected, rel=1e-12)


def test_plate_corners_reported_in_world(
    vision_cfg, part_cfg, cell_cfg, plane_z
) -> None:
    """Dört köşe DÜNYA koordinatında gelmeli — piksel sızmamalı.

    Kanıt z'dedir: piksel olsaydı üçüncü bileşen olmazdı. Her köşenin z'si
    ışının kestiği düzlemdir, yani plakanın üst yüzeyi.
    """
    intrinsics = _intrinsics()
    pose = _camera_pose(plane_z)
    center_m = (0.0, 0.0)
    frame, _ = _draw_test_frame(intrinsics, pose, plane_z, part_cfg, center_m)

    detector = factory.make_detector(vision_cfg, part_cfg, cell_cfg)
    detections = detector.find(frame, intrinsics, pose)
    plate = next(t for t in detections if t.kind == KIND_PART)

    corners = plate.attributes["corners_in_world"]
    assert len(corners) == 4
    for corner in corners:
        assert len(corner) == 3
        assert corner[2] == pytest.approx(plane_z, abs=1e-9)

    size_m = settings.get(part_cfg, "part.body.size_m")
    half_x, half_y = float(size_m[0]) / 2.0, float(size_m[1]) / 2.0
    for corner in corners:
        assert abs(abs(corner[0] - center_m[0]) - half_x) < 0.002
        assert abs(abs(corner[1] - center_m[1]) - half_y) < 0.002


def test_diagnostics_produced_without_plate(
    vision_cfg, part_cfg, cell_cfg, plane_z
) -> None:
    """Plaka bulunamadığında tanı SUSMAMALI.

    Operatörün sayılara en çok ihtiyaç duyduğu an tam olarak budur: ekranda
    "plaka yok"tan başka bir şey yoksa kadraj mı, ışık mı, beyan mı yanlış
    söylenmemiş olur.
    """
    intrinsics = _intrinsics()
    pose = _camera_pose(plane_z)
    # Plaka hiç çizilmiyor: tüm kare düz plaka grisi, kontur yok.
    frame, _ = _draw_test_frame(intrinsics, pose, plane_z, part_cfg, (0.0, 0.0), draw_plate=False)

    detector = factory.make_detector(vision_cfg, part_cfg, cell_cfg)
    _, diagnostics = detector.find_with_diagnostics(frame, intrinsics, pose)

    assert diagnostics.plate_found is False
    assert diagnostics.scale_m > 0.0
    assert diagnostics.surface_brightness > 0.0
    assert 0.0 <= diagnostics.saturation_ratio <= 1.0


def test_rejected_candidate_edges_reported(
    vision_cfg, part_cfg, cell_cfg, plane_z
) -> None:
    """Beyan 10 kat büyükse plaka elenir — ve ELENEN ADAY bildirilmeli.

    `ui/form.py:17-19`'un işaret ettiği boşluk budur: plaka boyu için
    çapraz kontrol yok, 0.12 yerine 12 yazılırsa dedektör alan süzgecini
    geçemez ve "sebebi operatöre hiç anlatılmaz". Elenen adayın dünya
    ölçüsü o cümleyi kurabilen tek sayıdır.
    """
    intrinsics = _intrinsics()
    pose = _camera_pose(plane_z)
    frame, _ = _draw_test_frame(intrinsics, pose, plane_z, part_cfg, (0.0, 0.0))

    true_size_m = settings.get(part_cfg, "part.body.size_m")
    inflated = copy.deepcopy(part_cfg)
    inflated["part"]["body"]["size_m"] = [
        float(true_size_m[0]) * 10.0,
        float(true_size_m[1]) * 10.0,
        float(true_size_m[2]),
    ]

    detector = factory.make_detector(vision_cfg, inflated, cell_cfg)
    detections, diagnostics = detector.find_with_diagnostics(frame, intrinsics, pose)

    assert not [t for t in detections if t.kind == KIND_PART], (
        "with a 10x inflated declaration no plate should be found"
    )
    assert diagnostics.plate_found is False
    assert diagnostics.largest_candidate_edges_m is not None

    long_m, short_m = diagnostics.largest_candidate_edges_m
    assert long_m == pytest.approx(float(true_size_m[0]), abs=0.004)
    assert short_m == pytest.approx(float(true_size_m[1]), abs=0.004)


# --- eleme sayaçları (Faz 18 PR 6a) --------------------------------------
#
# Sayaçlar TEŞHİSTİR: hiçbiri bir eşiğe geri beslenmez. Testlerin sınadığı
# şey de bu -- sayı doğru mu, ve tespitler sayaç eklendikten sonra AYNI mı.


def test_filtering_counters_add_up_on_clean_scene(
    vision_cfg, part_cfg, cell_cfg, plane_z
) -> None:
    """Dört kapı + kabul edilenler, ham kontur sayısına EŞİT olmalı.

    Toplam tutmazsa bir eleme yolu sayılmıyor demektir ve 6a'nın çözdüğü
    sorun (sessizce düşen aday) geri gelmiş demektir.
    """
    intrinsics = _intrinsics()
    pose = _camera_pose(plane_z)
    frame, centers = _draw_test_frame(intrinsics, pose, plane_z, part_cfg, (0.0, 0.0))

    detector = factory.make_detector(vision_cfg, part_cfg, cell_cfg)
    _detections, diagnostics = detector.find_with_diagnostics(frame, intrinsics, pose)

    filtering = diagnostics.hole_filtering
    assert filtering is not None
    total = (
        filtering.out_of_area
        + filtering.clipped
        + filtering.no_center
        + filtering.projection_error
        + filtering.accepted
    )
    assert total == filtering.contour, f"filter totals do not add up: {filtering}"
    assert filtering.accepted == len(centers)


def test_no_plate_leaves_filtering_none(
    vision_cfg, part_cfg, cell_cfg, plane_z
) -> None:
    """"Hiç aranmadı" ile "arandı, hepsi elendi" ayrı şeyler.

    Sıfır göstermek ikincisini söylerdi ve operatör deliklerin arandığını
    ama bulunamadığını sanırdı; oysa plaka yoksa delik hiç aranmıyor.
    """
    cfg = copy.deepcopy(vision_cfg)
    cfg["detector"]["plate"]["search_whole_image_if_missing"] = False
    intrinsics = _intrinsics()
    pose = _camera_pose(plane_z)
    frame, _ = _frame_without_plate(intrinsics, pose, plane_z, part_cfg)

    detector = factory.make_detector(cfg, part_cfg, cell_cfg)
    _detections, diagnostics = detector.find_with_diagnostics(frame, intrinsics, pose)

    assert diagnostics.plate_found is False
    assert diagnostics.hole_filtering is None


def test_wrong_declared_diameter_shows_area_gate(
    vision_cfg, part_cfg, cell_cfg, plane_z
) -> None:
    """Sayaçların işe yaradığı asıl an: operatör çapı yanlış beyan etti.

    Gerçek hücrede görünen şey "delik bulunamadı" olurdu ve sebebi
    söylenemezdi. Çap dört katına çıkarıldığında beklenen alan 16 kat
    büyür, gerçek delikler alan süzgecine takılır ve sayaç bunu ADIYLA
    söyler.
    """
    intrinsics = _intrinsics()
    pose = _camera_pose(plane_z)
    frame, _ = _draw_test_frame(intrinsics, pose, plane_z, part_cfg, (0.0, 0.0))

    wrong_part = copy.deepcopy(part_cfg)
    true_diameter = float(settings.get(part_cfg, "part.holes.diameter_m"))
    wrong_part["part"]["holes"]["diameter_m"] = true_diameter * 4.0

    detector = factory.make_detector(vision_cfg, wrong_part, cell_cfg)
    _detections, diagnostics = detector.find_with_diagnostics(frame, intrinsics, pose)

    filtering = diagnostics.hole_filtering
    assert filtering is not None
    assert filtering.accepted == 0, "a hole of the wrong diameter should not have been accepted"
    assert filtering.out_of_area > 0, f"the rejection does not show at the area gate: {filtering}"


def test_filtering_summary_logged_once_per_frame(
    vision_cfg, part_cfg, cell_cfg, plane_z, caplog
) -> None:
    """Aday başına satır günlüğü kullanılamaz hâle getirirdi.

    Bozulmamış sahnede bile kare başına onlarca leke eleniyor; sınanan şey
    özetin TEK satır olduğu.
    """
    intrinsics = _intrinsics()
    pose = _camera_pose(plane_z)
    frame, _ = _draw_test_frame(intrinsics, pose, plane_z, part_cfg, (0.0, 0.0))
    detector = factory.make_detector(vision_cfg, part_cfg, cell_cfg)

    with caplog.at_level("INFO", logger="vision.plate_detector"):
        detector.find_with_diagnostics(frame, intrinsics, pose)

    lines = [k for k in caplog.records if "hole_filtering" in k.message]
    assert len(lines) == 1, f"expected one line per frame: {lines}"
    assert "accepted=" in lines[0].message and "projection_error=" in lines[0].message
