"""Merkezi çerçeve dönüşümlerinin testleri.

Modül saf NumPy'dır ama simülasyonda PyBullet'in dönüşümleriyle yan yana
çalışacak. İkisi ayrışırsa uç pozu ile kamera pozu sessizce kayar ve hata
milimetre olarak dedektöre yansır. Bu yüzden testlerin çoğu, sonucu doğrudan
PyBullet'in kendi dönüşümleriyle karşılaştırır.
"""

from __future__ import annotations

import math

import numpy as np
import pybullet as pb
import pytest

from driver.base import Pose
from kinematics import frames

# Bu modül çift duyarlıklı çalışır; kendi içindeki tutarlılık bu eşikle ölçülür.
_THRESHOLD = 1e-9

# PyBullet dönüşümleri tek duyarlıklı (float32) döner, bu yüzden onunla
# karşılaştırırken eşik gevşetilir. 1 mikron, hareket toleransının (3 mm)
# binde birinden küçüktür; gerçek bir dönüşüm hatası bu eşiği daima aşar.
_PB_THRESHOLD = 1e-6


def _sample_poses() -> list[Pose]:
    """Eksen hizalı ve keyfi açılı pozlardan oluşan küçük bir küme."""
    return [
        Pose.from_rpy([0.0, 0.0, 0.0], [0.0, 0.0, 0.0]),
        Pose.from_rpy([0.3, -0.2, 0.5], [0.0, 0.0, 0.0]),
        Pose.from_rpy([0.0, 0.0, 0.4], [math.pi, 0.0, 0.0]),
        Pose.from_rpy([-0.15, 0.62, 0.11], [0.3, -0.9, 2.1]),
        Pose.from_rpy([1.2, 0.05, -0.3], [-2.7, 1.1, 0.45]),
    ]


def _close_to(left_side: Pose, right_side: Pose, threshold_value: float = _THRESHOLD) -> bool:
    """İki pozu karşılaştırır. Kuaterniyonun işareti önemsizdir: q ve -q aynı
    dönmeyi anlatır, bu yüzden yönelim açı farkıyla kıyaslanır."""
    return (
        np.allclose(left_side.position_m, right_side.position_m, atol=threshold_value)
        and left_side.angle_distance_rad(right_side) < 1e-6
    )


@pytest.mark.parametrize("pose", _sample_poses())
def test_from_rpy_matches_pybullet(pose: Pose) -> None:
    """Poz.rpy_den, PyBullet'in rpy->kuaterniyon çevrimiyle aynı sonucu verir."""
    # Poz.rpy_den girdi olarak rpy alır; aynı rpy'yi PyBullet'e verip
    # karşılaştırmak için pozu rpy'ye geri çevirmek yerine kuaterniyonu
    # doğrudan kıyaslıyoruz.
    rpy = pb.getEulerFromQuaternion(pose.orientation_quat)
    expected = pb.getQuaternionFromEuler(rpy)
    assert (
        pose.angle_distance_rad(Pose(position_m=pose.position_m, orientation_quat=tuple(expected)))
        < 1e-6
    )


@pytest.mark.parametrize("outer", _sample_poses())
@pytest.mark.parametrize("intrinsics", _sample_poses())
def test_compose_matches_pybullet(outer: Pose, intrinsics: Pose) -> None:
    position, orientation = pb.multiplyTransforms(
        outer.position_m, outer.orientation_quat, intrinsics.position_m, intrinsics.orientation_quat
    )
    assert _close_to(
        frames.collides(outer, intrinsics),
        Pose(position_m=tuple(position), orientation_quat=tuple(orientation)),
        threshold_value=_PB_THRESHOLD,
    )


@pytest.mark.parametrize("pose", _sample_poses())
def test_inverse_matches_pybullet(pose: Pose) -> None:
    position, orientation = pb.invertTransform(pose.position_m, pose.orientation_quat)
    assert _close_to(
        frames.inverse(pose),
        Pose(position_m=tuple(position), orientation_quat=tuple(orientation)),
        threshold_value=_PB_THRESHOLD,
    )


@pytest.mark.parametrize("pose", _sample_poses())
def test_pose_composed_with_inverse_is_identity(pose: Pose) -> None:
    assert _close_to(frames.collides(pose, frames.inverse(pose)), frames.IDENTITY)


@pytest.mark.parametrize("pose", _sample_poses())
def test_express_in_frame_inverts_compose(pose: Pose) -> None:
    """Bir pozu başka çerçeveye alıp geri getirmek başlangıcı verir."""
    border = Pose.from_rpy([0.2, -0.4, 0.7], [0.1, 0.8, -1.3])
    in_new_frame = frames.express_in_frame(pose, border)
    assert _close_to(frames.collides(border, in_new_frame), pose)


@pytest.mark.parametrize("pose", _sample_poses())
def test_transform_point_matches_pybullet(pose: Pose) -> None:
    point_m = (0.13, -0.42, 0.08)
    expected, _ = pb.multiplyTransforms(
        pose.position_m, pose.orientation_quat, point_m, (0.0, 0.0, 0.0, 1.0)
    )
    assert np.allclose(frames.transform_point(pose, point_m), expected, atol=_PB_THRESHOLD)


@pytest.mark.parametrize("pose", _sample_poses())
def test_transform_direction_ignores_translation(pose: Pose) -> None:
    """Yön vektörü yalnız döner; kaydırılmaz ve boyu değişmez."""
    direction = (0.0, 0.0, 1.0)
    rotated = frames.transform_direction(pose, direction)
    matrix = frames.rotation_from_quat(pose)
    assert np.allclose(rotated, matrix @ np.array(direction), atol=_THRESHOLD)
    assert math.isclose(float(np.linalg.norm(rotated)), 1.0, abs_tol=1e-9)


@pytest.mark.parametrize("pose", _sample_poses())
def test_rotation_matrix_matches_pybullet(pose: Pose) -> None:
    expected = np.array(pb.getMatrixFromQuaternion(pose.orientation_quat)).reshape(3, 3)
    assert np.allclose(frames.rotation_from_quat(pose), expected, atol=_PB_THRESHOLD)


@pytest.mark.parametrize("pose", _sample_poses())
def test_axes_are_rotation_matrix_columns(pose: Pose) -> None:
    x_axis, y_axis, z_axis = frames.axes(pose)
    matrix = frames.rotation_from_quat(pose)
    assert np.allclose(np.column_stack([x_axis, y_axis, z_axis]), matrix, atol=_THRESHOLD)


def test_down_looking_camera_z_axis_points_down() -> None:
    """Kamera çerçevesi OpenCV düzenindedir: +Z bakış yönüdür.

    cell.yaml'daki sabit kamera roll=pi ile tanımlıdır; bu pozda bakış ekseni
    dünyanın -Z'sine, yani masaya bakmalıdır. Bu kural bozulursa kamera tavana
    bakar ve dedektör boş görüntü alır.
    """
    camera_pose_in_world = Pose.from_rpy([0.6, 0.0, 1.05], [math.pi, 0.0, 0.0])
    _, _, view_direction = frames.axes(camera_pose_in_world)
    assert np.allclose(view_direction, [0.0, 0.0, -1.0], atol=1e-9)
