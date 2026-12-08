"""Hücre yerleşimi kendi tasarım kuralını hâlâ sağlıyor mu (Faz 10).

BU DOSYANIN KORUDUĞU KISIT ÖLÇÜLEREK BULUNDU ve bulunduğunda payı
**0.168 mm** idi — istenen payın %0.8'i:

    plaka yerleşim zarfının garantili en kötü boşluğu   20.168 mm
    tasarımın istediği pay (body_plate_clearance_m)      20.000 mm

Yani yerleşim kuralını sağlıyor ama tam sınırında. Kısıtı belirleyen dört
sayı ÜÇ AYRI DOSYADA duruyor ve bugüne kadar hiçbiri diğerini kontrol
etmiyordu:

    config/parts/*.yaml   simulation.placement.random.x/y_araligi_m
    config/parts/*.yaml   part.body.size_m
    config/parts/*.yaml   part.orientation_prior.yaw_range_rad
    config/arm_design.yaml  design.body.pedestal_radius_m
                              design.placement.body_plate_clearance_m

Bunlardan herhangi biri kıpırdadığında — plaka büyüse, besleme yönü aralığı
açılsa, zarf tabana yaklaştırılsa, kaide kalınlaşsa — plaka kaide sütununa
girer. HİÇBİR ŞEY PATLAMAZ: sim'de plaka sütunun içinden geçer (çarpışma
kontrolü yoktur), gerçek hücrede operatör plakayı oraya fiziksel olarak
koyamaz ve sistem sebebini söyleyemez.

NEDEN 100 TURLUK ÖLÇÜM YETMEZ ve bu test ayrıca gerekli: app/measure_collision.py
100 turda en dar boşluğu +22.124 mm ölçtü. O sayı bir TESADÜFTÜR — o turlarda
çekilen rastgele sayıların en kötüsü. Zarfın garantisi ayrı bir sorudur ve
buradaki gibi analitik olarak, çekilişten bağımsız cevaplanır.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from common import settings

# Zarf taraması sürekli bir uzayda yapılıyor; ızgara adım sayısı, aranan
# en küçüğün ızgaraya takılmaması için bol seçildi. Ölçüldü: 61x91x51 ile
# 121x181x101 arasındaki fark 0.001 mm'nin altında, yani sonuç ızgara
# sıklığına duyarlı değil.
_GRID_X = 61
_GRID_Y = 91
_GRID_YAW = 51

# Yüksekliklerin aynı sayı olması gerekiyor; tolerans yalnız YAML'daki
# ondalık yazımın kayan nokta gürültüsüne pay bırakır.
_HEIGHT_TOLERANCE_M = 1e-9


@pytest.fixture(scope="module")
def cell_cfg() -> dict:
    return settings.load("cell.yaml")


@pytest.fixture(scope="module")
def design_cfg() -> dict:
    return settings.load("arm_design.yaml")


@pytest.fixture(scope="module")
def part_cfg(cell_cfg: dict) -> dict:
    """Sahneye FİİLEN konan parça.

    Ad elle yazılmaz: hangi parçanın konduğunu hücre söyler (Faz 8'de
    öğrenilen ders — tarif çelişkisi 17 testi düşürmüştü).
    """
    return settings.load(str(settings.get(cell_cfg, "cell.part.definition_file")))


def _distance_to_box_m(
    center_xy_m: tuple[float, float],
    yaw_rad: float,
    half_size_m: np.ndarray,
) -> float:
    """Kaide ekseninin (orijin), verilen dikdörtgene yatay uzaklığı.

    Nokta kutunun kendi çerçevesine alınır, kutuya kırpılır, aradaki mesafe
    ölçülür — dönmüş dikdörtgene uzaklığın kapalı formu.
    """
    cosine, sinus = math.cos(yaw_rad), math.sin(yaw_rad)
    rotation_matrix = np.array([[cosine, -sinus], [sinus, cosine]])
    local = rotation_matrix.T @ (-np.asarray(center_xy_m, dtype=float))
    return float(np.linalg.norm(local - np.clip(local, -half_size_m, half_size_m)))


def _envelope_tightest_clearance_m(part_cfg: dict, design_cfg: dict) -> tuple[float, dict]:
    """Plakanın konabileceği HER yerleşimde kaide sütununa en dar boşluk."""
    x_range = settings.get(part_cfg, "simulation.placement.random.x_range_m")
    y_range = settings.get(part_cfg, "simulation.placement.random.y_range_m")
    yaw_range = settings.get(part_cfg, "part.orientation_prior.yaw_range_rad")
    size = settings.get(part_cfg, "part.body.size_m")
    half = np.array([float(size[0]) / 2.0, float(size[1]) / 2.0])
    pedestal_radius_m = float(settings.get(design_cfg, "design.body.pedestal_radius_m"))

    tightest_m = float("inf")
    worst: dict = {}
    for x_m in np.linspace(float(x_range[0]), float(x_range[1]), _GRID_X):
        for y_m in np.linspace(float(y_range[0]), float(y_range[1]), _GRID_Y):
            for yaw_rad in np.linspace(
                float(yaw_range[0]), float(yaw_range[1]), _GRID_YAW
            ):
                clearance_m = _distance_to_box_m((x_m, y_m), yaw_rad, half) - pedestal_radius_m
                if clearance_m < tightest_m:
                    tightest_m = clearance_m
                    worst = {"x_m": x_m, "y_m": y_m, "yaw_rad": yaw_rad}
    return tightest_m, worst


def test_plate_envelope_stays_off_pedestal_column(part_cfg: dict, design_cfg: dict) -> None:
    """Plakanın konabileceği hiçbir yerleşim kaide sütununu kesmemeli.

    Bu, payın sağlanıp sağlanmadığından ÖNCE gelen kaba kısıt: boşluk
    negatifse plaka fiziksel olarak oraya konamaz.
    """
    tightest_m, worst = _envelope_tightest_clearance_m(part_cfg, design_cfg)
    assert tightest_m > 0.0, (
        f"the plate placement envelope cuts the pedestal column: {tightest_m * 1000:.3f} mm, "
        f"worst placement {worst}"
    )


def test_plate_envelope_keeps_design_margin(
    part_cfg: dict, design_cfg: dict
) -> None:
    """Zarfın her noktasında boşluk >= body_plate_clearance_m olmalı.

    ÖLÇÜLEN (2026-09-05): 20.168 mm, istenen 20.000 mm, **pay 0.168 mm**.
    Eşik burada ölçüme uydurulmadı — tasarım dosyasındaki kuralın kendisi
    okunuyor. Kural değişirse test onunla birlikte değişir; zarf değişirse
    test düşer. İkisinin ayrışması tam olarak engellenmek istenen şey.
    """
    required_margin_m = float(
        settings.get(design_cfg, "design.placement.body_plate_clearance_m")
    )
    tightest_m, worst = _envelope_tightest_clearance_m(part_cfg, design_cfg)
    assert tightest_m >= required_margin_m, (
        "the plate envelope does not keep the margin the design asks for: "
        f"{tightest_m * 1000:.3f} mm < {required_margin_m * 1000:.3f} mm, worst "
        f"placement {worst}"
    )


def test_envelope_stays_on_table(part_cfg: dict, cell_cfg: dict) -> None:
    """Plaka hiçbir yerleşimde masadan taşmamalı.

    Taşarsa gerçek hücrede yere düşer; simülasyonda ise havada durur ve
    kimse fark etmez (masa yalnız görsel bir kutu olarak da iş görür).
    """
    x_range = settings.get(part_cfg, "simulation.placement.random.x_range_m")
    y_range = settings.get(part_cfg, "simulation.placement.random.y_range_m")
    size = settings.get(part_cfg, "part.body.size_m")
    # Yaw serbest olduğu için en geniş yayılım yarı köşegendir; bu, yaw'dan
    # bağımsız ve daima güvenli taraftaki sınırdır.
    half_diagonal_m = math.hypot(float(size[0]), float(size[1])) / 2.0

    table_surface = _table_box(cell_cfg)
    table_center = settings.get(settings.get(table_surface, "pose_in_world"), "position_m")
    table_size = settings.get(table_surface, "size_m")

    for axis, interval in ((0, x_range), (1, y_range)):
        part_farthest_m = max(
            abs(float(interval[0]) - float(table_center[axis])),
            abs(float(interval[1]) - float(table_center[axis])),
        ) + half_diagonal_m
        table_half_m = float(table_size[axis]) / 2.0
        assert part_farthest_m <= table_half_m, (
            f"the plate envelope overflows the table (axis {axis}): {part_farthest_m * 1000:.1f} "
            f"mm > {table_half_m * 1000:.1f} mm"
        )


def test_robot_base_at_work_surface_height(cell_cfg: dict) -> None:
    """Robot tabanı z'si, çalışma yüzeyi ve masanın üst yüzeyi AYNI sayı olmalı.

    Aynı yükseklik üç ayrı yerde duruyor:
        cell.work_surface_height_m       açık değer
        masa kutusu position_m[2] + size_m[2]/2   geometriden türeyen
        cell.robot_base_in_world.position_m[2]   robotun cıvatalandığı yer

    tests/test_detector.py ilk ikisini bağlıyordu; ÜÇÜNCÜSÜ SERBESTTİ.
    Ayrışırsa hiçbir şey patlamaz ve arıza sessizdir: robot masanın içine
    ya da havaya monte edilmiş olur, kol bütün hedeflere o kadar yakın ya
    da uzak durur, ve §3'ün bütün sapma ölçümleri kayar.

    Robotun çalışma yüzeyine monte olması Faz 8'in ölçülmüş kararıdır
    (cell.yaml: zeminde 0.988 m erişim isterken yüzeyde 0.376 m).
    """
    surface_m = float(settings.get(cell_cfg, "cell.work_surface_height_m"))
    base_m = float(
        settings.get(settings.get(cell_cfg, "cell.robot_base_in_world"), "position_m")[2]
    )
    table_surface = _table_box(cell_cfg)
    table_top_m = float(
        settings.get(settings.get(table_surface, "pose_in_world"), "position_m")[2]
    ) + float(settings.get(table_surface, "size_m")[2]) / 2.0

    assert abs(base_m - surface_m) <= _HEIGHT_TOLERANCE_M, (
        f"robot base is not on the work surface: {base_m} != {surface_m}"
    )
    assert abs(base_m - table_top_m) <= _HEIGHT_TOLERANCE_M, (
        f"robot base is not on the top face of the table: {base_m} != {table_top_m}"
    )


def _table_box(cell_cfg: dict) -> dict:
    tables = [
        box
        for box in settings.if_present(cell_cfg, "cell.boxes", [])
        if settings.get(box, "name") == "table"
    ]
    assert len(tables) == 1, "the cell is expected to have exactly one 'table' box"
    return tables[0]


# --- kamera braketi: aynı sayı üç dosyada (Faz 10, adım 1c) ---------------


def test_bracket_radius_matches_urdf_and_camera_offset(
    cell_cfg: dict, design_cfg: dict
) -> None:
    """Kameranın yanal ofseti ile braketin tasarım yarıçapı AYNI sayı olmalı.

    İki dosyada duruyorlar ve 2026-09-06'ya kadar hiçbiri diğerini kontrol
    etmiyordu:

        config/cell.yaml          camera.on_tip.offset_in_flange_frame.position_m
        config/arm_design.yaml  design.camera_bracket.lateral_radius_m

    Braket artık URDF'in bir uzvu (kinematics/generate_urdf.py) ve konumunu
    İKİNCİSİNDEN alıyor; kamera pozunu hesaplayan kod (sim/pybullet_camera.py)
    ise BİRİNCİSİNDEN. Ayrışırlarsa kamera modelde bir yerde, çarpışma
    gövdesi başka yerde olur ve HİÇBİR ŞEY PATLAMAZ: el-göz kalibrasyonu
    kendi içinde tutarlı ama gerçek montajla ilgisiz bir sayıyı doğrular,
    braket boşluk ölçümleri var olmayan bir geometriyi ölçer.

    y ve z bileşenleri de bağlanıyor: braket alet ekseninin YANINDADIR
    (yalnız +x) ve flanş YÜZÜNDEDİR (z=0). Üretici bu düzeni varsayarak
    eklem başlangıcını [yaricap, 0, 0] yazıyor.
    """
    offset = settings.get(cell_cfg, "camera.on_tip.offset_in_flange_frame")
    position = [float(v) for v in settings.get(offset, "position_m")]
    radius = float(settings.get(design_cfg, "design.camera_bracket.lateral_radius_m"))

    assert position[0] == pytest.approx(radius, abs=1e-12), (
        f"camera offset {position[0]} m, bracket design radius {radius} m: the bracket in the "
        "URDF and the "
        "camera position have diverged"
    )
    assert position[1:] == pytest.approx([0.0, 0.0], abs=1e-12)
    assert [float(v) for v in settings.get(offset, "rpy_rad")] == pytest.approx(
        [0.0, 0.0, 0.0], abs=1e-12
    )


def test_camera_setback_consistent_with_tool_length(
    cell_cfg: dict, design_cfg: dict
) -> None:
    """`axial_setback_m`, aletin TCP ofseti kadar olmalı.

    Kamera flanş yüzündedir (yukarıdaki test), alet ise flanştan
    `tip_offset.position_m[2]` kadar ileri uzanır — yani kamera TCP'nin tam o
    kadar gerisindedir. Tasarım türetmesi (app/derive_design.py, tcp_bulutu)
    tarama noktalarını bu sayıyla yerleştiriyor: ayrışırsa kol tarama pozunda
    plakaya yanlış mesafeden bakar ve ÖLÇEK kayar — §3'ün bütün mm/piksel
    sayıları sessizce yanlış olur.
    """
    tool_cfg = settings.load(str(settings.get(cell_cfg, "tool.definition_file")))
    tool_length = float(settings.get(tool_cfg, "tool.tip_offset.position_m")[2])
    back_pose = float(settings.get(design_cfg, "design.camera_bracket.axial_setback_m"))
    assert back_pose == pytest.approx(tool_length, abs=1e-12), (
        f"the design assumes the camera {back_pose} m behind the TCP but the tool is "
        f"{tool_length} m long; scan "
        "distance and scale would shift"
    )
