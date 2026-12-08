"""El-göz denkleminin çözümü: AX = XB (Tsai-Lenz).

Aranan X, **kameranın uç çerçevesindeki pozudur**. Doğrudan ölçülemez:
kimse kameranın merceğinin optik merkezini kumpasla bulamaz. Ama dolaylı
olarak çözülebilir — kol bilinen miktarlarda hareket ederken kamera sabit bir
hedefi izlerse, iki hareket zinciri arasındaki tutarsızlık X'i verir.

NEDEN KENDİMİZ YAZIYORUZ: OpenCV 5.0'da `cv2.calibrateHandEye` Python
bağlarından kaldırılmış (CALIB_HAND_EYE_* sabitleri duruyor ama fonksiyon
yok). Seçenekler sabitlenmiş bir bağımlılığı düşürmek ya da algoritmayı
yazmaktı; ikincisi seçildi çünkü doğru cevap simülasyonda **biliniyor** ve
uygulama sentetik veriyle tam olarak sınanabiliyor (PROJE.md §14).

Yöntem, Tsai & Lenz (1989): önce dönme, sonra öteleme. Dönme çözülmeden
öteleme çözülemez — öteleme denklemi dönmeyi girdi olarak alır.

SINIRI: çözüm, kolun **dönme** çeşitliliğine dayanır. Bütün kareler aynı
yönelimden alınırsa denklem tek türlü değildir ve sonuç gürültüye oturur.
Bu yüzden çağıran taraf pozları eğim bakımından çeşitlendirmek zorundadır.
"""

from __future__ import annotations

import math
from typing import Sequence

import numpy as np

from driver.base import DriverError, Pose
from kinematics import frames


class HandEyeError(DriverError):
    """El-göz denklemi çözülemedi: veri yetersiz ya da dönme çeşitliliği yok."""


# Bir poz çiftinin dönme farkı bu açının altındaysa denkleme katkısı
# gürültüden ibarettir ve çözümü bozar. Tsai-Lenz'in bilinen davranışı:
# neredeyse paralel dönme eksenleri katsayı matrisini tekilleştirir.
_MIN_ROTATION_RAD = math.radians(5.0)

# Üst sınır: 180 dereceye yakın dönmede Rodrigues gösterimi tekilleşir
# (antisimetrik kısım sıfıra gider). Böyle çiftler ELENİR, hata verilmez —
# çok pozlu bir taramada iyi çift boldur ve tek bir uç çift yüzünden bütün
# kalibrasyonu düşürmek yanlış olur.
_MAX_ROTATION_RAD = math.radians(175.0)


def solve(
    bracket_poses_in_base: Sequence[Pose],
    board_poses_in_camera: Sequence[Pose],
) -> Pose:
    """Kameranın uç çerçevesindeki pozunu çözer.

    braket_pozlari_tabanda: her karede ucun robot tabanındaki pozu (koldan)
    tahta_pozlari_kamerada: her karede tahtanın kameradaki pozu (solvePnP'den)

    İkisi aynı sırada ve aynı uzunlukta olmak zorundadır; i'inci poz ile
    i'inci tahta pozu AYNI kareye ait olmalıdır. Karışırlarsa çözüm sessizce
    anlamsız çıkar — bu yüzden uzunluk denetimi burada yapılır.
    """
    if len(bracket_poses_in_base) != len(board_poses_in_camera):
        raise HandEyeError(
            f"pose counts differ: {len(bracket_poses_in_base)} bracket, "
            f"{len(board_poses_in_camera)} board"
        )
    if len(bracket_poses_in_base) < 3:
        raise HandEyeError(f"at least 3 poses are needed, got {len(bracket_poses_in_base)}")

    bracket = [_matrix(pose) for pose in bracket_poses_in_base]
    board = [_matrix(pose) for pose in board_poses_in_camera]

    # Hareket çiftleri: A braket hareketi, B kamera hareketi.
    # Hedef tabanda sabit olduğu için  braket_i X tahta_i = braket_j X tahta_j,
    # yani (braket_j^-1 braket_i) X = X (tahta_j tahta_i^-1).
    motions: list[tuple[np.ndarray, np.ndarray]] = []
    for i in range(len(bracket)):
        for j in range(i + 1, len(bracket)):
            A = np.linalg.inv(bracket[j]) @ bracket[i]
            B = board[j] @ np.linalg.inv(board[i])
            angle = _rotation_angle(A[:3, :3])
            if not (_MIN_ROTATION_RAD <= angle <= _MAX_ROTATION_RAD):
                continue
            motions.append((A, B))

    if len(motions) < 2:
        raise HandEyeError(
            "not enough rotation variety: the poses are too similar"
        )

    rotation_matrix = _solve_rotation(motions)
    translation = _solve_translation(motions, rotation_matrix)
    return frames.from_matrix(rotation_matrix, translation)


# --- dönme ---------------------------------------------------------------


def _solve_rotation(motions: Sequence[tuple[np.ndarray, np.ndarray]]) -> np.ndarray:
    """Tsai-Lenz dönme adımı.

    Her hareket çifti için dönmeler "değiştirilmiş Rodrigues" vektörüne
    çevrilir (P = 2 sin(teta/2) * eksen) ve şu doğrusal denklem kurulur:

        skew(P_A + P_B) P' = P_B - P_A

    Bütün çiftler üst üste yığılıp en küçük karelerle çözülür; tek bir çift
    yeterli olmadığı için (üç bilinmeyen, çift başına üç denklemin rütbesi 2)
    en az iki bağımsız çift şarttır.
    """
    coefficients: list[np.ndarray] = []
    rhs: list[np.ndarray] = []
    for A, B in motions:
        pa = _rodrigues_vector(A[:3, :3])
        pb = _rodrigues_vector(B[:3, :3])
        coefficients.append(_skew(pa + pb))
        rhs.append(pb - pa)

    solution, *_ = np.linalg.lstsq(np.vstack(coefficients), np.hstack(rhs), rcond=None)

    # Ölçek geri alınır: P' -> P -> R
    scale = 2.0 * solution / math.sqrt(1.0 + float(np.dot(solution, solution)))
    frame = float(np.dot(scale, scale))
    if frame > 4.0:
        raise HandEyeError("the rotation solution is invalid; the data are inconsistent")

    return (
        (1.0 - frame / 2.0) * np.eye(3)
        + 0.5 * (np.outer(scale, scale) + math.sqrt(4.0 - frame) * _skew(scale))
    )


def _solve_translation(
    motions: Sequence[tuple[np.ndarray, np.ndarray]], rotation_matrix: np.ndarray
) -> np.ndarray:
    """Dönme bilindikten sonra öteleme doğrusaldır: (R_A - I) t = R_X t_B - t_A."""
    coefficients: list[np.ndarray] = []
    rhs: list[np.ndarray] = []
    for A, B in motions:
        coefficients.append(A[:3, :3] - np.eye(3))
        rhs.append(rotation_matrix @ B[:3, 3] - A[:3, 3])

    solution, *_ = np.linalg.lstsq(np.vstack(coefficients), np.hstack(rhs), rcond=None)
    return solution


# --- küçük yardımcılar ----------------------------------------------------


def _matrix(pose: Pose) -> np.ndarray:
    """Pozun 4x4 homojen dönüşüm matrisi."""
    matrix = np.eye(4)
    matrix[:3, :3] = frames.rotation_from_quat(pose)
    matrix[:3, 3] = np.asarray(pose.position_m, dtype=np.float64)
    return matrix


def _rotation_angle(rotation_matrix: np.ndarray) -> float:
    """Dönme matrisinin açısı. İz, sayısal taşmaya karşı kırpılır."""
    trace_value = float(np.trace(rotation_matrix))
    return math.acos(max(-1.0, min(1.0, (trace_value - 1.0) / 2.0)))


def _rodrigues_vector(rotation_matrix: np.ndarray) -> np.ndarray:
    """P = 2 sin(teta/2) * eksen — Tsai-Lenz'in kullandığı gösterim.

    Eksen, dönme matrisinin antisimetrik kısmından alınır. Açı pi'ye
    yaklaştığında bu kısım sıfıra gider; öyle çiftler coz() içinde
    _AZAMI_DONME_RAD ile elendiği için buraya hiç gelmez.
    """
    angle = _rotation_angle(rotation_matrix)
    if angle < 1e-12:
        return np.zeros(3)

    axis = np.array(
        [
            rotation_matrix[2, 1] - rotation_matrix[1, 2],
            rotation_matrix[0, 2] - rotation_matrix[2, 0],
            rotation_matrix[1, 0] - rotation_matrix[0, 1],
        ]
    ) / (2.0 * math.sin(angle))
    return 2.0 * math.sin(angle / 2.0) * axis


def _skew(vector: np.ndarray) -> np.ndarray:
    """Vektörün çapraz çarpım matrisi."""
    x, y, z = vector
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
