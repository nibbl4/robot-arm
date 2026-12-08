"""Kendi kolumuzun kapalı form kinematiği — FK ve IK.

NEDEN SAYISAL ÇÖZÜCÜ KULLANMIYORUZ. PyBullet'in `calculateInverseKinematics`i
sönümlü en küçük kareler çözücüsüdür ve 6 boyutlu bir hedefe bakar. 5 eklemli
bir kolda hedef genel bir yönelim taşıdığında artık sıfıra inmez; çözücü
"yaklaştım" der, sürücünün kabul kontrolü reddeder. PROJE.md §3'te ölçülen
**%47.5 çözümsüz** oranı (hedeflerin çözümü OLDUĞU bilinirken) bu sınıf
arızanın 7 eksende bile göründüğünün kanıtıdır.

Kapalı form bunu yapısal olarak ortadan kaldırır: ya çözüm vardır ve bulunur,
ya hedef gerçekten erişilemezdir. "Çözücü pes etti" diye üçüncü bir hâl yoktur.

Ayrıca gerçek kol için ZORUNLUDUR: `driver/` PyBullet'e bağımlı olamaz.

--- KİNEMATİK DÜZEN ---

    J1  z ekseni,  taban dönüşü          q1
    J2  y ekseni,  omuz                  q2   (sıfır = üst kol dik yukarı)
    J3  y ekseni,  dirsek                q3   (sıfır = ön kol üst kolla aynı doğrultuda)
    J4  y ekseni,  bilek eğimi           q4   (sıfır = aynı doğrultu)
    J5  alet ekseni, bilek dönüşü        q5
    tool0  sabit eklem, flanş yüzü

Uzuvlar arası mesafeler: kaide (taban→J2), üst kol (J2→J3), ön kol (J3→J4),
bilek (J4→tool0).

--- FLANŞTAKİ SABİT Rz(pi) ---

`flange_joint` çerçevesinde sabit bir Rz(pi) vardır ve keyfi DEĞİLDİR. Onsuz,
"alet yaw'ı kolun uzanma yönüyle hizalı" hâli (skills/motion.py'nin bütün
iniş hedefleri) q5 = -pi verir, yani eklemin limit ucu. Sabitle q5 = 0 olur,
yani aralığın tam ortası. Aynı fiziksel duruş, kullanılabilir eklem aralığı
iki katı.

--- 5 EKSENİN YAPISAL SINIRI ---

Alet ekseni DAİMA kol düzleminin içindedir (J1'in belirlediği düşey düzlem).
Dik aşağı bakan hedeflerde bu kısıt hiç bağlamaz: dik bir vektör her düşey
düzlemin içindedir. Kol düzleminden çıkan bir yönelim istenirse çözüm yoktur
ve bu bir arıza değil, kolun tanımıdır — 6. eksen tam olarak bunun için
eklenir (PROJE.md §8 adım 2 notları).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Sequence

import numpy as np

from common import settings
from driver.base import DriverError, Pose
from kinematics import frames

AXIS_COUNT = 5

# Bir dalın geçerli sayılması için ileri kinematiğinin hedefe bu kadar yakın
# olması gerekir. Kabul eşiği DEĞİLDİR — o sürücüde, config/robot.yaml'da
# durur. Bu yalnızca "kapalı form kendi içinde tutarlı mı" kontrolüdür ve
# çift duyarlıklı aritmetiğin gürültü tabanının birkaç katıdır.
# ÖLÇÜLDÜ, seçilmedi (20000 tur x 4 dal):
#   geçerli dalların gerçek artığı : 2.05e-13 m · 2.00e-15 rad
#   düzlem dışı hedefte artık      : 2.00e-01 m
# Arada 12 mertebe var. Eşik ikisinin ortasına, ama gürültüye YAKIN DEĞİL
# konur: hedef pozu ayar dosyasından geldiğinde pi gibi sayılar kırpılmış
# olabilir (ör. 3.14159265, gerçeğinden 3.6e-9 rad uzak) ve bu kırpma
# hesaba girer. Eşik 1e-9'dayken bu, geçerli tarama pozlarının SESSİZCE
# reddedilmesine yol açıyordu.
_CONSISTENCY_M = 1e-6
_CONSISTENCY_RAD = 1e-6


class GeometryError(DriverError):
    """Kol geometrisi tanımsız ya da tutarsız."""


@dataclass(frozen=True)
class ArmGeometry:
    """Kolun uzuv uzunlukları. Birim metre.

    Tek kaynağı config/arm_design.yaml'dır; URDF de oradan üretilir, yani
    aynı sayı iki yerde durmaz (PROJE.md §4).
    """

    pedestal_m: float
    upper_arm_m: float
    forearm_m: float
    wrist_m: float

    @classmethod
    def from_settings(cls, design_cfg: dict[str, Any]) -> "ArmGeometry":
        link = settings.get(design_cfg, "arm.links")
        return cls(
            pedestal_m=float(settings.get(link, "pedestal_m")),
            upper_arm_m=float(settings.get(link, "upper_arm_m")),
            forearm_m=float(settings.get(link, "forearm_m")),
            wrist_m=float(settings.get(link, "wrist_m")),
        )

    @property
    def reach_m(self) -> float:
        """Omuzdan tool0'a azami mesafe — kol tam açıkken."""
        return self.upper_arm_m + self.forearm_m + self.wrist_m

    def __post_init__(self) -> None:
        if min(self.upper_arm_m, self.forearm_m, self.wrist_m) <= 0.0:
            raise GeometryError("uzuv uzunluklari pozitif olmali")


def _rz(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _ry(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


# Flanştaki sabit dönme. Yukarıdaki modül açıklamasına bakınız.
_FLANGE_ROTATION = _rz(math.pi)


def forward(geom: ArmGeometry, joint_angles_rad: Sequence[float]) -> Pose:
    """tool0'ın robot tabanı çerçevesindeki pozu. Kolu hareket ettirmez.

    Uç eleman ofseti UYGULANMAZ: bu flanşın pozudur, TCP'nin değil. TCP'ye
    çeviren yer sürücüdür (driver/base.py, uc_ofseti_ayarla).
    """
    if len(joint_angles_rad) != AXIS_COUNT:
        raise GeometryError(
            f"eklem sayisi {AXIS_COUNT} olmali, {len(joint_angles_rad)} verildi"
        )
    q1, q2, q3, q4, q5 = (float(a) for a in joint_angles_rad)
    t4 = q2 + q3 + q4
    position = chain_points(geom, joint_angles_rad)[-1]
    rotation_matrix = _rz(q1) @ _ry(t4) @ _rz(q5) @ _FLANGE_ROTATION
    return frames.from_matrix(rotation_matrix, position)


def chain_points(
    geom: ArmGeometry, joint_angles_rad: Sequence[float]
) -> np.ndarray:
    """Zincirin eklem noktaları, robot tabanı çerçevesinde — (5, 3) dizi.

        [0] taban   (j1 ekseni, yüzey)
        [1] omuz    (j2 ekseni)
        [2] dirsek  (j3 ekseni)
        [3] bilek   (j4 ekseni)
        [4] flanş   (tool0 yüzü)

    NEDEN AYRI: çarpışma modeli (kinematics/collision.py) uzuvları bu noktalar
    arasındaki DOĞRU PARÇALARI olarak taşır. `ileri()` yalnız son noktayı
    döndürüyordu ve ara noktalar hiçbir yerde yoktu; model kendi zincirini
    yazsaydı aynı geometri iki yerde durur ve er geç ayrışırdı.

    `ileri()` de bu fonksiyonu kullanır — toplama sırası bilinçli olarak
    korunmuştur, yani sonuç bit düzeyinde eskisiyle aynıdır (tests/
    test_kinematik.py FK'yi PyBullet'e karşı 2.7e-8 m'de sınıyor).
    """
    if len(joint_angles_rad) != AXIS_COUNT:
        raise GeometryError(
            f"eklem sayisi {AXIS_COUNT} olmali, {len(joint_angles_rad)} verildi"
        )
    q1, q2, q3, q4, _ = (float(a) for a in joint_angles_rad)
    t2, t3, t4 = q2, q2 + q3, q2 + q3 + q4

    # Kol düzlemi içinde: r yatay, z düşey. Toplama soldan sağa birikir.
    r_elbow = geom.upper_arm_m * math.sin(t2)
    r_wrist = r_elbow + geom.forearm_m * math.sin(t3)
    r_flange = r_wrist + geom.wrist_m * math.sin(t4)
    z_elbow = geom.pedestal_m + geom.upper_arm_m * math.cos(t2)
    z_wrist = z_elbow + geom.forearm_m * math.cos(t3)
    z_flange = z_wrist + geom.wrist_m * math.cos(t4)

    in_plane = np.array(
        [
            [0.0, 0.0, 0.0],
            [0.0, 0.0, geom.pedestal_m],
            [r_elbow, 0.0, z_elbow],
            [r_wrist, 0.0, z_wrist],
            [r_flange, 0.0, z_flange],
        ]
    )
    return in_plane @ _rz(q1).T


def inverse(
    geom: ArmGeometry,
    target_pose_in_robot_base: Pose,
    limits_rad: Sequence[tuple[float, float]] | None = None,
    seed_angles_rad: Sequence[float] | None = None,
) -> list[tuple[float, ...]]:
    """Hedef tool0 pozu için bütün eklem çözümlerini döndürür.

    Dönen liste tohuma yakınlığa göre sıralıdır (tohum verilmezse sıfır duruşa).
    Boş liste "hedef erişilemez" demektir — çözücünün pes etmesi diye bir hâl
    yoktur.

    limits_rad verilirse limit dışı dallar elenir. Dönen açılar, döner
    eklemlerde 2*pi eşdeğerleri denenerek limite sokulur.

    5 eksenin yapısal sınırı burada görünür: alet ekseni kol düzleminden
    çıkıyorsa hiçbir dal tutarlılık kontrolünü geçemez ve liste boş döner.
    """
    target_rotation = frames.rotation_from_quat(target_pose_in_robot_base)
    px, py, pz = target_pose_in_robot_base.position_m
    tool_axis = target_rotation[:, 2]          # tool0'ın +z'si: yaklaşma yönü

    candidates: list[tuple[float, ...]] = []
    for q1 in _q1_candidates(px, py, tool_axis):
        plane = _rz(-q1)
        p_in_plane = plane @ np.array([px, py, pz])
        a_in_plane = plane @ tool_axis
        # Alet ekseninin düşeyden sapması. t4 = q2+q3+q4.
        t4 = math.atan2(a_in_plane[0], a_in_plane[2])
        # Bilek noktası: tool0'dan alet ekseni boyunca geriye.
        wr = p_in_plane[0] - geom.wrist_m * math.sin(t4)
        wz = p_in_plane[2] - geom.pedestal_m - geom.wrist_m * math.cos(t4)

        for q2, q3 in _two_link(geom.upper_arm_m, geom.forearm_m, wr, wz):
            q4 = t4 - q2 - q3
            # q5: kalan dönme. R = Rz(q1) Ry(t4) Rz(q5) F  ->  Rz(q5) = Ry(-t4) Rz(-q1) R F^T
            remaining = _ry(-t4) @ plane @ target_rotation @ _FLANGE_ROTATION.T
            q5 = math.atan2(remaining[1, 0], remaining[0, 0])
            candidates.append((q1, q2, q3, q4, q5))

    solutions: list[tuple[float, ...]] = []
    for candidate in candidates:
        wrapped = _wrap_into_limits(candidate, limits_rad, seed_angles_rad)
        if wrapped is None:
            continue
        if not _consistent(geom, wrapped, target_pose_in_robot_base):
            continue
        if any(_same_configuration(wrapped, exists) for exists in solutions):
            continue
        solutions.append(wrapped)

    seed = tuple(seed_angles_rad) if seed_angles_rad is not None else (0.0,) * AXIS_COUNT
    solutions.sort(key=lambda c: sum((a - t) ** 2 for a, t in zip(c, seed)))
    return solutions


def _q1_candidates(px: float, py: float, tool_axis: np.ndarray) -> list[float]:
    """Taban dönüşünün adayları.

    İki bağımsız kaynak var ve hangisinin belirleyici olduğu hedefe bağlıdır:

      - YÖNELİM: alet ekseninin yatay bileşeni varsa kol düzlemi onunla
        hizalanmak zorundadır.
      - KONUM: alet ekseni dik ise (bizim bütün iniş ve tarama hedeflerimiz)
        yönelim q1'i belirlemez; belirleyen TCP'nin azimutudur.

    İKİSİ DE DENENİR, ARALARINDA SEÇİM YAPILMAZ. Önceki sürüm "yatay bileşen
    1e-9'dan büyük mü" diye sorup birini seçiyordu ve bu ÖLÇÜLMÜŞ bir arızaya
    yol açtı: ayar dosyasındaki `3.14159265` gerçek pi'den 3.6e-9 rad uzak
    olduğu için dik aşağı bakan bir alet "eğik" sayılıyor, kol düzlemi
    gürültünün gösterdiği rastgele bir azimuta kilitleniyor ve geçerli tarama
    pozları çözümsüz görünüyordu. Fiziksel bir büyüklüğe kayan nokta
    gürültüsü mertebesinde eşik konmaz; hangi adayın doğru olduğuna zaten
    tutarlılık kontrolü karar veriyor.
    """
    candidates: list[float] = []
    if math.hypot(float(tool_axis[0]), float(tool_axis[1])) > 0.0:
        candidates.append(math.atan2(float(tool_axis[1]), float(tool_axis[0])))
    if math.hypot(px, py) > 0.0:
        candidates.append(math.atan2(py, px))
    if not candidates:
        # Hedef J1 ekseninin tam üstünde ve alet dik: omuz tekilliği.
        # q1 gerçekten serbesttir; sıfır seçilir. Çözüm doğrudur, yalnız
        # tek türlü değildir.
        candidates.append(0.0)
    return [angle + extra for angle in candidates for extra in (0.0, math.pi)]


def _two_link(a2: float, a3: float, r: float, z: float) -> list[tuple[float, float]]:
    """Düzlemde iki uzuvlu ters kinematik. Dirsek yukarı ve aşağı dalları.

    Açılar dikeyden ölçülür: q2 = 0 üst kol dik yukarı demektir.
    """
    distance_sq = r * r + z * z
    distance = math.sqrt(distance_sq)
    if distance > a2 + a3 or distance < abs(a2 - a3):
        return []                                    # erişilemez: gerçekten
    if distance < 1e-12:
        return []                                    # bilek omuzda: tanımsız

    cos_elbow = (distance_sq - a2 * a2 - a3 * a3) / (2.0 * a2 * a3)
    cos_shoulder = (distance_sq + a2 * a2 - a3 * a3) / (2.0 * a2 * distance)
    elbow = math.acos(max(-1.0, min(1.0, cos_elbow)))
    shoulder = math.acos(max(-1.0, min(1.0, cos_shoulder)))

    direction = math.atan2(r, z)                           # bilek noktasının dikeyden açısı
    return [(direction - shoulder, elbow), (direction + shoulder, -elbow)]


def _wrap_into_limits(
    candidate: Sequence[float],
    limits_rad: Sequence[tuple[float, float]] | None,
    seed_angles_rad: Sequence[float] | None,
) -> tuple[float, ...] | None:
    """Açıları limitlere sokar; sokulamıyorsa None döner.

    Döner eklemde açıya 2*pi eklemek aynı fiziksel duruştur. Eşdeğerler
    arasından TOHUMA EN YAKIN olan seçilir — aksi hâlde bilek aynı duruşa
    varmak için 360 derece döner ve kol savrulur (sim/pybullet_driver.py'deki
    aynı adlı metotla bilinçli olarak aynı kural).
    """
    seed = seed_angles_rad if seed_angles_rad is not None else (0.0,) * len(candidate)

    if limits_rad is None:
        # Limit yokken bile 2*pi eşdeğerleri arasından seçim YAPILIR.
        # Sebebi ölçülmüş bir arıza: alet tam dik aşağı bakarken alet
        # ekseninin yatay bileşeni ±1e-17 mertebesinde oynar ve atan2 açıyı
        # +pi ile -pi arasında zıplatır; q4 de 2*pi sıçrar. Aynı fiziksel
        # duruştur ama ölçülen eklem aralığını 172 dereceden 439 dereceye
        # çıkarır. Kanonik hâl: tohuma en yakın eşdeğer.
        return tuple(
            min((angle + k * 2.0 * math.pi for k in (-1, 0, 1)), key=lambda e: abs(e - target))
            for angle, target in zip(candidate, seed)
        )

    result: list[float] = []
    for angle, (lower, upper), target in zip(candidate, limits_rad, seed):
        equivalents = [angle + k * 2.0 * math.pi for k in (-1, 0, 1)]
        inside = [e for e in equivalents if lower <= e <= upper]
        if not inside:
            return None                              # bu dal fiilen erişilemez
        result.append(min(inside, key=lambda e: abs(e - target)))
    return tuple(result)


def _consistent(geom: ArmGeometry, angles: Sequence[float], target: Pose) -> bool:
    """Dalın ileri kinematiği hedefi tutuyor mu.

    Kapalı formun kendi tutarlılık kontrolüdür. Buradan geçemeyen bir dal
    yanlış dal demektir (ör. alet ekseni kol düzleminden çıkmış).
    """
    found = forward(geom, angles)
    return (
        found.position_distance_m(target) <= _CONSISTENCY_M
        and found.angle_distance_rad(target) <= _CONSISTENCY_RAD
    )


def _same_configuration(left_side: Sequence[float], right_side: Sequence[float]) -> bool:
    return all(abs(a - b) < 1e-9 for a, b in zip(left_side, right_side))
