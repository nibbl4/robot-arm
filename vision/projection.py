"""Piksel ile dünya koordinatı arasındaki geçiş.

Dedektör piksel döndürmez, dünya koordinatı döndürür (PROJE.md §4). Bu modül
o çevrimi yapan tek yerdir; her dedektör kendi projeksiyonunu yazmaz.

Yöntem: **ışın-düzlem kesişimi.** Kameradan çıkan ışın, parçanın üst yüzeyini
temsil eden yatay düzlemle kesiştirilir. Derinlik tamponu bilerek
kullanılmaz — simülasyonda derinlik var ama gerçek ucuz USB kamerada
olmayacak. Simülasyonda çalışan yöntemin gerçekte de çalışması şarttır,
yoksa görüntü ekibi donanım gelince baştan yazmak zorunda kalır.

Kamera çerçevesi OpenCV düzenindedir: +X sağa, +Y aşağı, +Z bakış yönü.
"""

from __future__ import annotations

import math
from typing import Sequence

import cv2
import numpy as np

from driver.base import Pose
from driver.camera import Intrinsics
from kinematics import frames


class ProjectionError(Exception):
    """Işın düzlemi kesmiyor ya da nokta kameranın arkasında kalıyor."""


# Işın düzleme bu değerden daha paralelse kesişim sayısal olarak anlamsızdır:
# çok küçük bir açı hatası kesişimi metrelerce kaydırır.
_MIN_SLOPE = 1e-6


def pixel_ray(intrinsics_of: Intrinsics, pixel: Sequence[float]) -> np.ndarray:
    """Bir pikselden çıkan ışının kamera çerçevesindeki birim yön vektörü.

    piksel: (u, v) — u soldan sağa sütun, v yukarıdan aşağı satır.
    Piksel merkezleri tam sayıdır; alt piksel değerler kabul edilir.

    Gelen piksel **görüntüde ölçülen**, yani distorsiyonlu pikseldir; merceğin
    bozması burada geri alınır. Bu düzeltme atlanırsa hata simülasyonda
    görünmez (orada katsayılar sıfırdır) ama gerçek mercekte hata bütçesini
    tek başına yer: 640x480'de k1=-0.10 olan sıradan bir USB kamerada kare
    köşesindeki kayma 30 piksel, yani 0.38 mm/piksel ölçekte 11 mm'dir
    (bütçe 3.0 mm — PROJE.md §3).

    Katsayılar sıfırken cv2.undistortPoints ideal pinhole formülüyle bit
    düzeyinde aynı sonucu verir (ölçüldü), dolayısıyla simülasyon sayıları
    bu düzeltmeden etkilenmez.
    """
    distorted = np.array([[[float(pixel[0]), float(pixel[1])]]], dtype=np.float64)
    undistorted = cv2.undistortPoints(
        distorted, intrinsics_of.matrix(), intrinsics_of.distortion_array()
    ).reshape(2)

    direction = np.array([undistorted[0], undistorted[1], 1.0], dtype=np.float64)
    return direction / float(np.linalg.norm(direction))


def ray_in_world(
    intrinsics_of: Intrinsics,
    camera_pose_in_world: Pose,
    pixel: Sequence[float],
) -> tuple[np.ndarray, np.ndarray]:
    """Pikselin ışınını dünya çerçevesinde verir: (baslangic_m, birim_yon).

    Başlangıç kameranın optik merkezidir.
    """
    direction_in_camera = pixel_ray(intrinsics_of, pixel)
    direction_in_world = np.array(
        frames.transform_direction(camera_pose_in_world, direction_in_camera), dtype=np.float64
    )
    start = np.array(camera_pose_in_world.position_m, dtype=np.float64)
    return start, direction_in_world


def project_to_plane(
    intrinsics_of: Intrinsics,
    camera_pose_in_world: Pose,
    pixel: Sequence[float],
    plane_height_m: float,
) -> tuple[float, float, float]:
    """Pikseli, z = duzlem_yuksekligi_m yatay düzlemi üzerinde dünya noktasına çevirir.

    Düzlem yüksekliği ayardan gelir: masa üstü + parça kalınlığı. Parçanın
    kalınlığı ihmal edilirse hata doğrudan ölçüme yansır — kamera eğik
    baktığında 6 mm kalınlık santimetrelerce yanal kaymaya dönüşür.

    Işın düzleme paralelse ya da düzlem kameranın arkasında kalıyorsa
    ProjeksiyonHatasi yükseltilir; sessizce uçuk bir koordinat dönmez.
    """
    start, direction = ray_in_world(intrinsics_of, camera_pose_in_world, pixel)

    if abs(direction[2]) < _MIN_SLOPE:
        raise ProjectionError(
            "the ray is parallel to the plane; no point on the plane for this pixel"
        )

    distance = (plane_height_m - start[2]) / direction[2]
    if distance <= 0.0:
        raise ProjectionError(
            f"the plane (z={plane_height_m:.3f} m) is behind the camera"
        )

    point = start + distance * direction
    return (float(point[0]), float(point[1]), float(point[2]))


def project_to_pixel(
    intrinsics_of: Intrinsics,
    camera_pose_in_world: Pose,
    point_in_world: Sequence[float],
) -> tuple[float, float]:
    """Dünya noktasının görüntüdeki yerini verir — duzleme_dusur'un tersi.

    Ölçüm, doğrulama ve görüntü üzerine işaret çizmek için kullanılır.
    Nokta kameranın arkasındaysa ProjeksiyonHatasi yükseltilir.
    """
    point_in_camera = frames.transform_point(
        frames.inverse(camera_pose_in_world), point_in_world
    )
    depth = point_in_camera[2]
    if depth <= _MIN_SLOPE:
        raise ProjectionError("the point is behind the camera or exactly at the lens")

    # Normalize düzlem koordinatları, sonra merceğin bozması UYGULANIR:
    # bu fonksiyon "nokta görüntüde nerede görünür" sorusunu cevaplıyor ve
    # gerçek görüntüde nokta bozulmuş yerde görünür. piksel_isini'nin tersi
    # olduğu için ikisi aynı modeli kullanmak zorundadır.
    x = point_in_camera[0] / depth
    y = point_in_camera[1] / depth
    x_distorted, y_distorted = _apply_distortion(x, y, intrinsics_of.distortion_array())

    return (
        intrinsics_of.cx + intrinsics_of.fx * x_distorted,
        intrinsics_of.cy + intrinsics_of.fy * y_distorted,
    )


def _apply_distortion(
    x: float, y: float, coefficients: np.ndarray
) -> tuple[float, float]:
    """OpenCV'nin radyal + teğetsel distorsiyon modeli, ileri yönde.

    Kapalı formdur, iterasyon gerektirmez — ters yön (undistortPoints)
    iteratiftir. Katsayılar (k1, k2, p1, p2, k3) sırasındadır; eksik verilirse
    kalanı sıfır sayılır, hepsi sıfırsa nokta olduğu gibi döner.
    """
    array_values = np.zeros(5, dtype=np.float64)
    array_values[: len(coefficients)] = np.asarray(coefficients, dtype=np.float64).ravel()[:5]
    k1, k2, p1, p2, k3 = array_values

    r2 = x * x + y * y
    radial = 1.0 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2
    return (
        x * radial + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x),
        y * radial + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y,
    )


def metres_per_pixel(
    intrinsics_of: Intrinsics,
    camera_pose_in_world: Pose,
    plane_height_m: float,
) -> float:
    """Düzlem üzerinde bir pikselin kaç metreye karşılık geldiği (yaklaşık).

    Dedektörün "kaç piksellik daire arayayım" sorusunu ayar dosyasındaki
    milimetrik delik çapından cevaplaması için vardır: kodda piksel cinsinden
    eşik yazmak yerine gerçek ölçüden türetilir. Görüntünün merkezinde ve
    düzlemin kameraya dik olduğu varsayımıyla hesaplanır; eğik bakışta
    kenarlara doğru sapar.
    """
    height_difference = abs(camera_pose_in_world.position_m[2] - plane_height_m)
    _, _, view_direction = frames.axes(camera_pose_in_world)
    slope = abs(float(view_direction[2]))
    if slope < _MIN_SLOPE:
        raise ProjectionError("the camera looks parallel to the plane; scale undefined")

    distance = height_difference / slope
    return distance / intrinsics_of.fy


def angle_distance_rad(left_side: Sequence[float], right_side: Sequence[float]) -> float:
    """İki yön vektörü arasındaki açı — ışın karşılaştırmalarında kullanılır."""
    left_array = np.asarray(left_side, dtype=np.float64)
    right_array = np.asarray(right_side, dtype=np.float64)
    cross_sum = float(np.linalg.norm(np.cross(left_array, right_array)))
    point = float(np.dot(left_array, right_array))
    return math.atan2(cross_sum, point)
