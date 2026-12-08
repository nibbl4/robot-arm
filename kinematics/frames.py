"""Koordinat çerçeveleri arasındaki dönüşümler — tek merkezi yer.

PROJE.md §4: "Dönüşümler tek merkezi yerde tutulur." Bu modül o yerdir.
Sürücü, kamera ve dedektör aynı matematiği kendi içinde tekrar etmez.

Tanımlı çerçeveler: dunya, robot_tabani, uc, kamera, tepsi, parca.
Her poz hangi çerçevede olduğunu değişken adında taşır.

Modül saf NumPy'dır; PyBullet'e bağımlı **değildir**. Gerçek donanımda
simülatör kurulu olmayacak ama bu dönüşümler yine gerekecek.

Poz'un anlamı: bir çerçevenin, üst çerçevesi içindeki yeri. ``uc_pozu_dunyada``
hem "ucun dünyadaki pozu" hem de "uç çerçevesindeki bir noktayı dünyaya taşıyan
dönüşüm" demektir. İkisi aynı şeydir; bu modülün tamamı bu okumaya dayanır.
"""

from __future__ import annotations

import math
from typing import Sequence

import numpy as np

from driver.base import Pose

IDENTITY = Pose(position_m=(0.0, 0.0, 0.0), orientation_quat=(0.0, 0.0, 0.0, 1.0))


def compose(outer_pose: Pose, inner_pose: Pose) -> Pose:
    """İki dönüşümü zincirler.

    carp(uc_pozu_dunyada, kamera_pozu_ucta) -> camera_pose_in_world

    Yani ikinci argüman, birincinin çerçevesinde ifade edilmiştir; sonuç
    birincinin çerçevesinin üstündedir.
    """
    rotated_position = _rotate(outer_pose.orientation_quat, inner_pose.position_m)
    return Pose(
        position_m=tuple(float(d + i) for d, i in zip(outer_pose.position_m, rotated_position)),
        orientation_quat=_quat_multiply(outer_pose.orientation_quat, inner_pose.orientation_quat),
    )


def inverse(pose: Pose) -> Pose:
    """Dönüşümün tersini verir.

    ters(camera_pose_in_world) -> dünyayı kamera çerçevesine taşıyan dönüşüm.
    """
    inverse_quat = _quat_conjugate(pose.orientation_quat)
    rotated_position = _rotate(inverse_quat, pose.position_m)
    return Pose(
        position_m=tuple(float(-component) for component in rotated_position),
        orientation_quat=inverse_quat,
    )


def express_in_frame(pose_in_parent_frame: Pose, target_frame_pose_in_parent: Pose) -> Pose:
    """Bir pozu üst çerçeveden başka bir çerçeveye taşır.

    cerceveye_al(parca_pozu_dunyada, robot_tabani_pozu_dunyada)
        -> parca_pozu_robot_tabaninda
    """
    return compose(inverse(target_frame_pose_in_parent), pose_in_parent_frame)


def transform_point(pose: Pose, point_m: Sequence[float]) -> tuple[float, float, float]:
    """Tek bir noktayı dönüşümden geçirir (yönelimi olmayan koordinat için).

    nokta_donustur(camera_pose_in_world, nokta_kamerada) -> nokta_dunyada
    """
    rotated = _rotate(pose.orientation_quat, point_m)
    return tuple(float(k + d) for k, d in zip(pose.position_m, rotated))


def transform_direction(pose: Pose, direction: Sequence[float]) -> tuple[float, float, float]:
    """Bir yön vektörünü döndürür; öteleme uygulanmaz.

    Işın yönü, yüzey normali gibi büyüklükler için kullanılır.
    """
    return tuple(float(component) for component in _rotate(pose.orientation_quat, direction))


def rotation_from_quat(pose: Pose) -> np.ndarray:
    """Pozun 3x3 dönme matrisi. Sütunları çerçevenin x, y, z eksenleridir."""
    x, y, z, w = pose.orientation_quat
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def from_matrix(rotation_matrix: np.ndarray, position_m: Sequence[float]) -> Pose:
    """3x3 dönme matrisi ve konumdan Poz kurar — donme_matrisi'nin tersi.

    Kalibrasyon dünyasının çıktısı matristir (cv2.Rodrigues, cv2.solvePnP,
    cv2.calibrateHandEye hep matris ya da rotasyon vektörü döndürür); bu
    projenin dili ise Poz'dur. Çevrimi tek yerde yapmak, her kalibrasyon
    aracının kendi kuaterniyon matematiğini yazmasını önler.

    Shepperd yöntemi: dört köşegen adayından en büyüğü seçilir. Doğrudan
    formül, matrisin izi negatife yaklaştığında sıfıra bölünmeye gider.
    """
    matrix = np.asarray(rotation_matrix, dtype=np.float64).reshape(3, 3)
    trace_value = float(np.trace(matrix))

    if trace_value > 0.0:
        scale = math.sqrt(trace_value + 1.0) * 2.0
        w = 0.25 * scale
        x = (matrix[2, 1] - matrix[1, 2]) / scale
        y = (matrix[0, 2] - matrix[2, 0]) / scale
        z = (matrix[1, 0] - matrix[0, 1]) / scale
    elif matrix[0, 0] > matrix[1, 1] and matrix[0, 0] > matrix[2, 2]:
        scale = math.sqrt(1.0 + matrix[0, 0] - matrix[1, 1] - matrix[2, 2]) * 2.0
        w = (matrix[2, 1] - matrix[1, 2]) / scale
        x = 0.25 * scale
        y = (matrix[0, 1] + matrix[1, 0]) / scale
        z = (matrix[0, 2] + matrix[2, 0]) / scale
    elif matrix[1, 1] > matrix[2, 2]:
        scale = math.sqrt(1.0 + matrix[1, 1] - matrix[0, 0] - matrix[2, 2]) * 2.0
        w = (matrix[0, 2] - matrix[2, 0]) / scale
        x = (matrix[0, 1] + matrix[1, 0]) / scale
        y = 0.25 * scale
        z = (matrix[1, 2] + matrix[2, 1]) / scale
    else:
        scale = math.sqrt(1.0 + matrix[2, 2] - matrix[0, 0] - matrix[1, 1]) * 2.0
        w = (matrix[1, 0] - matrix[0, 1]) / scale
        x = (matrix[0, 2] + matrix[2, 0]) / scale
        y = (matrix[1, 2] + matrix[2, 1]) / scale
        z = 0.25 * scale

    norm = math.sqrt(x * x + y * y + z * z + w * w)
    return Pose(
        position_m=(float(position_m[0]), float(position_m[1]), float(position_m[2])),
        orientation_quat=(x / norm, y / norm, z / norm, w / norm),
    )


def axes(pose: Pose) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Çerçevenin x, y, z birim eksenlerini üst çerçevede verir.

    Kamera çerçevesi OpenCV düzenindedir (+X sağa, +Y aşağı, +Z bakış yönü);
    bakış yönü için z ekseni kullanılır.
    """
    matrix = rotation_from_quat(pose)
    return matrix[:, 0], matrix[:, 1], matrix[:, 2]


# --- kuaterniyon matematiği (x, y, z, w sırası — PyBullet ile aynı) --------


def _quat_multiply(
    left_side: Sequence[float],
    right_side: Sequence[float],
) -> tuple[float, float, float, float]:
    x1, y1, z1, w1 = left_side
    x2, y2, z2, w2 = right_side
    return (
        float(w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2),
        float(w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2),
        float(w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2),
        float(w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2),
    )


def _quat_conjugate(quat: Sequence[float]) -> tuple[float, float, float, float]:
    """Birim kuaterniyonun eşleniği — tersi ile aynıdır."""
    x, y, z, w = quat
    return (float(-x), float(-y), float(-z), float(w))


def _rotate(quat: Sequence[float], vector: Sequence[float]) -> tuple[float, float, float]:
    """Vektörü kuaterniyonla döndürür: v' = q v q*."""
    x, y, z, w = quat
    vx, vy, vz = (float(component) for component in vector)

    # v' = v + 2w(u x v) + 2(u x (u x v)),  u = (x, y, z)
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (
        vx + w * tx + (y * tz - z * ty),
        vy + w * ty + (z * tx - x * tz),
        vz + w * tz + (x * ty - y * tx),
    )
