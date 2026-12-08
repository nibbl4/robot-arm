"""Taşınabilir çarpışma modeli — PyBullet'siz (Faz 10, adım 2).

NEDEN PYBULLET'SİZ. Koruma `skills/` katmanında çalışacak ve o katman hangi
sürücünün bağlı olduğunu bilmez (docs/CODING_RULES.md: "sim/ ve driver/ aynı arayüzü
uygular"). Gerçek kolda PyBullet yoktur; model orada da aynı cevabı vermek
zorundadır. Bu yüzden burada yalnız NumPy ve kolun kendi geometrisi var.

--- MODEL KARAMSAR, VE BU BİLİNÇLİ ---

Her gövde bir KAPSÜL (doğru parçası + yarıçap), her engel bir YÖNLENMİŞ
KUTUDUR. Kolun kutu kesitli uzuvları (link_2, link_3) kesitin ÇEVREL
yarıçapıyla sarılır, yani modeldeki uzuv gerçeğinden kalındır:

    link_2  kesit 50x40 mm -> çevrel yarıçap 32.0 mm (gerçek yarı-en 25.0)
    link_3  kesit 44x36 mm -> çevrel yarıçap 28.4 mm (gerçek yarı-en 22.0)

Kabul ölçütü "YANLIŞ-TEMİZ SIFIR"dır: model, PyBullet'in çarpışma dediği
hiçbir duruşa temiz diyemez. Karamsar model bu yönde asla yanılmaz; bedeli
yanlış alarmdır ve o bedel ölçülüp raporlanır (app/measure_collision.py
--validate-model).

--- KAPSÜL-KUTU MESAFESİ: ÖRNEKLEME AMA TAHMİN DEĞİL ---

Doğru parçası ile kutu arasındaki mesafe kapalı formda çözülebilir ama
kod ağırlaşır. Bunun yerine parça Δ aralıklı noktalarla örneklenir, her nokta
için kapalı form nokta-kutu mesafesi alınır ve sonuçtan **Δ/2 düşülür**.

Bu bir yaklaşıklık değil, KANITLANMIŞ ALT SINIRDIR: mesafe fonksiyonu doğru
parçası boyunca 1-Lipschitz'tir (parametrede bir birim gidince mesafe en çok
bir birim değişir), dolayısıyla iki örnek arasında kalan gerçek en küçük
değer, örneklerin en küçüğünden en fazla Δ/2 aşağıda olabilir. Yani
örnekleme kirliyi temiz gösteremez — yalnız temizi kirli gösterebilir.

--- YAPISAL ÇİFTLER ZİNCİRDEN TÜRETİLİR ---

Uç noktasını paylaşan gövdeler (komşu uzuvlar, aynı eklem merkezindeki
link_4/link_5, flanşa oturan alet ve braket) hiçbir duruşta ayrılmaz; onlar
çarpışma değil, gövdelerin eklemde üst üste binmesidir. Liste elle yazılmaz,
zincirden çıkar — ve tests/test_collision.py bu kümenin app/measure_collision.py'nin
PyBullet'te ÖLÇEREK bulduğu kümeyle aynı olduğunu doğrular.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Optional, Sequence

import numpy as np

from common import settings
from driver.base import Pose
from kinematics import analytic, frames
from kinematics.analytic import ArmGeometry


class CollisionError(Exception):
    """Model kurulamadı ya da tutarsız."""


@dataclass(frozen=True)
class Capsule:
    """Doğru parçası + yarıçap. Kolun gövdeleri böyle taşınır.

    `duz_uc=True` ise gövde bir KAPSÜL DEĞİL, DÜZ UÇLU SİLİNDİRDİR ve kutulara
    olan mesafesi yüzey örneklemesiyle hesaplanır (kapsül formülü ucun
    altına yarıçap kadar küre ekler).

    NEDEN VAR — ölçüldü, tasarlanmadı: alet 16 mm çapında düz uçlu bir
    tornavida ucudur ve görevi plakanın yüzeyine DEĞMEKTİR. Kapsül olarak
    modellenince küresel ucu TCP'nin 8 mm altına sarkıyor; uç plakaya
    dokunduğunda model "alet masanın 1 mm içinde" diyor (plaka 6 mm kalın,
    yani gerçek uç masanın 6 mm üstünde). Koruma bu yüzden HER inişi
    reddediyordu. Sarkma gerçek değil, gövdenin yanlış modellenmesiydi.

    Kolun uzuvlarında bu sorun yok ve orada kapsül bilinçli olarak korunuyor:
    onlar hiçbir yüzeye yaklaşmıyor, kapsülün fazlası da güvenli yönde.
    """

    name: str
    end_a_m: np.ndarray
    end_b_m: np.ndarray
    radius_m: float
    flat_end: bool = False


@dataclass(frozen=True)
class Box:
    """Yönlenmiş kutu — masa ve plaka. Dönme matrisi satır düzeninde saklanır."""

    name: str
    center_m: np.ndarray
    half_size_m: np.ndarray
    rotation_matrix: np.ndarray

    @classmethod
    def from_pose(cls, name: str, pose: Pose, size_m: Sequence[float]) -> "Box":
        return cls(
            name=name,
            center_m=np.asarray(pose.position_m, dtype=float),
            half_size_m=np.asarray([float(o) / 2.0 for o in size_m], dtype=float),
            rotation_matrix=frames.rotation_from_quat(pose),
        )


# --- kapalı form mesafeler ------------------------------------------------


def _segment_segment_distance_m(
    p1: np.ndarray, q1: np.ndarray, p2: np.ndarray, q2: np.ndarray
) -> np.ndarray:
    """İki doğru PARÇASI arasındaki en kısa mesafe. Girdiler (..., 3), çıktı (...).

    Ericson, Real-Time Collision Detection §5.1.9'daki kapalı form. Paralel
    ve dejenere (sıfır boylu) durumlar ayrıca ele alınır: kolun bilek
    uzuvlarında sıfır boylu parça olabilir.
    """
    d1 = q1 - p1
    d2 = q2 - p2
    r = p1 - p2
    a = np.sum(d1 * d1, axis=-1)
    e = np.sum(d2 * d2, axis=-1)
    f = np.sum(d2 * r, axis=-1)
    c = np.sum(d1 * r, axis=-1)
    b = np.sum(d1 * d2, axis=-1)

    tiny = 1e-18
    denominator = a * e - b * b
    s = np.where(
        denominator > tiny, (b * f - c * e) / np.where(denominator > tiny, denominator, 1.0), 0.0
    )
    s = np.clip(s, 0.0, 1.0)
    t = (b * s + f) / np.where(e > tiny, e, 1.0)
    t = np.where(e > tiny, np.clip(t, 0.0, 1.0), 0.0)
    s = (b * t - c) / np.where(a > tiny, a, 1.0)
    s = np.where(a > tiny, np.clip(s, 0.0, 1.0), 0.0)

    near1 = p1 + d1 * s[..., None]
    near2 = p2 + d2 * t[..., None]
    return np.linalg.norm(near1 - near2, axis=-1)


def _point_box_distance_m(points: np.ndarray, box: Box) -> np.ndarray:
    """Noktaların yönlenmiş kutuya uzaklığı. İÇERİDE NEGATİF döner.

    Nokta kutunun kendi çerçevesine alınır. Dışarıda: eksen başına taşma
    miktarlarının normu. İçeride: en yakın yüzeye uzaklığın eksisi — böylece
    girme derinliği de ölçülür ve "biraz çakıştı" ile "içinden geçti" ayrılır.
    """
    # `@` DEĞİL `einsum` ve sebebi ölçüldü: macOS'un Accelerate BLAS'ı bu
    # boyuttaki matmul'de sahte kayan nokta uyarıları veriyor ("divide by
    # zero", "overflow", "invalid") — girdi tamamen sonluyken ve sonuç
    # einsum'unkiyle BİREBİR aynıyken. Uyarıyı susturmak yerine sebebi
    # kaldırıldı: gerçek olmayan bir uyarı, uyarıları görmezden gelmeyi
    # öğretir ve bir gün gerçek olanı da kaçırtır.
    local = np.einsum("...i,ij->...j", points - box.center_m, box.rotation_matrix)
    overflow = np.abs(local) - box.half_size_m
    outside = np.linalg.norm(np.maximum(overflow, 0.0), axis=-1)
    interior = np.minimum(np.max(overflow, axis=-1), 0.0)
    return outside + interior


def _cylinder_surface_points(cylinder: Capsule, step_m: float) -> np.ndarray:
    """Düz uçlu silindirin yüzeyini örnekleyen noktalar — (N, 3).

    Üç küme: iki uç DİSKİ (polar ızgara) ve YAN yüzey. Dışbükey bir kutuya en
    yakın nokta silindirin sınırındadır, sınır da bu üç kümedir. Örnekler
    arası en büyük boşluk `adim_m` ile sınırlı tutulur; çağıran onun yarısını
    pay olarak düşer (1-Lipschitz gerekçesi dosya başlığında).
    """
    axis = cylinder.end_b_m - cylinder.end_a_m
    length = float(np.linalg.norm(axis))
    unit = axis / length if length > 0.0 else np.array([0.0, 0.0, 1.0])
    # Eksene dik iki birim vektör.
    helper = np.array([1.0, 0.0, 0.0]) if abs(unit[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    e1 = np.cross(unit, helper)
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(unit, e1)

    r = cylinder.radius_m
    angle_count = max(4, int(math.ceil(2.0 * math.pi * r / step_m)))
    angles = np.linspace(0.0, 2.0 * math.pi, angle_count, endpoint=False)
    circle_points = np.outer(np.cos(angles), e1) + np.outer(np.sin(angles), e2)

    points = [cylinder.end_a_m[None, :], cylinder.end_b_m[None, :]]
    # Uç diskleri: merkezden kenara halkalar.
    for radius in np.linspace(0.0, r, max(2, int(math.ceil(r / step_m)) + 1))[1:]:
        for end in (cylinder.end_a_m, cylinder.end_b_m):
            points.append(end + circle_points * radius)
    # Yan yüzey: eksen boyunca halkalar.
    for ratio in np.linspace(0.0, 1.0, max(2, int(math.ceil(length / step_m)) + 1)):
        points.append(cylinder.end_a_m + axis * ratio + circle_points * r)
    return np.vstack(points)


def capsule_box_distance_m(capsule: Capsule, box: Box, step_m: float) -> float:
    """Kapsül ile kutu arasındaki boşluk — KANITLANMIŞ ALT SINIR.

    Örnekleme payı (adim_m / 2) sonuçtan düşülür; gerekçesi dosya başlığında.
    """
    if capsule.flat_end:
        # Düz uçlu silindir: yüzey örneklenir, yarıçap DÜŞÜLMEZ (noktalar
        # zaten yüzeydedir). Pay yalnız örnekleme aralığıdır.
        points = _cylinder_surface_points(capsule, step_m)
        return float(np.min(_point_box_distance_m(points, box))) - step_m / 2.0

    length = float(np.linalg.norm(capsule.end_b_m - capsule.end_a_m))
    sample = max(2, int(math.ceil(length / step_m)) + 1)
    ratio = np.linspace(0.0, 1.0, sample)[:, None]
    points = capsule.end_a_m + (capsule.end_b_m - capsule.end_a_m) * ratio
    nearest = float(np.min(_point_box_distance_m(points, box)))
    actual_step = length / (sample - 1) if sample > 1 else 0.0
    return nearest - capsule.radius_m - actual_step / 2.0


def capsule_capsule_distance_m(left_side: Capsule, right_side: Capsule) -> float:
    """İki kapsül arasındaki boşluk. Kapalı form, pay düşülmez."""
    distance = float(
        _segment_segment_distance_m(
            left_side.end_a_m, left_side.end_b_m, right_side.end_a_m, right_side.end_b_m
        )
    )
    return distance - left_side.radius_m - right_side.radius_m


# --- kol modeli -----------------------------------------------------------


def _circumradius_m(section_m: Sequence[float]) -> float:
    """Kutu kesitini saran dairenin yarıçapı — modelin karamsar olduğu yer."""
    return math.hypot(float(section_m[0]), float(section_m[1])) / 2.0


class ArmModel:
    """Kolun gövdeleri: ayardan kurulur, duruştan hesaplanır.

    Geometrinin tek kaynağı config/arm_design.yaml'dır — URDF de oradan
    üretilir (kinematics/generate_urdf.py), yani model ile simülasyon aynı
    sayılara bakar. Alet ise robotun tarifinde değildir ve ayrı gelir
    (config/tools/*.yaml), tıpkı URDF'te olduğu gibi.
    """

    def __init__(
        self,
        geom: ArmGeometry,
        pedestal_radius_m: float,
        upper_arm_radius_m: float,
        forearm_radius_m: float,
        wrist_radius_m: float,
        pitch_length_m: float,
        bracket_offset_in_flange: Optional[Pose],
        bracket_radius_m: float,
        bracket_half_length_m: float,
        tool_offset_in_flange: Optional[Pose],
        tool_radius_m: float,
    ) -> None:
        self._geom = geom
        self._pedestal_r = pedestal_radius_m
        self._upper_arm_r = upper_arm_radius_m
        self._forearm_r = forearm_radius_m
        self._wrist_r = wrist_radius_m
        self._pitch_length = pitch_length_m
        self._bracket_offset = bracket_offset_in_flange
        self._bracket_r = bracket_radius_m
        self._bracket_half_length = bracket_half_length_m
        self._tool_offset = tool_offset_in_flange
        self._tool_r = tool_radius_m

    @classmethod
    def from_settings(
        cls,
        design_cfg: dict[str, Any],
        tool_cfg: Optional[dict[str, Any]] = None,
    ) -> "ArmModel":
        design = settings.get(design_cfg, "design")
        body = settings.get(design, "body")
        geom = ArmGeometry.from_settings(design_cfg)

        bracket = settings.get(design, "camera_bracket")
        bracket_size = [float(o) for o in settings.get(bracket, "body_size_m")]
        # Kutuyu saran kapsül: eksen uzun kenar boyunca, yarıçap kesitin
        # çevrel yarıçapı. Kutunun sekiz köşesi de tam olarak bu kapsülün
        # yüzeyinde kalır (daha büyük değil, daha küçük de değil).
        bracket_offset = Pose.from_rpy(
            [float(settings.get(bracket, "lateral_radius_m")), 0.0, 0.0], [0.0, 0.0, 0.0]
        )

        tool_offset = None
        tool_r = 0.0
        if tool_cfg is not None:
            collision = settings.if_present(tool_cfg, "tool.collision")
            if collision is not None:
                tool_r = float(settings.get(collision, "radius_m"))
                tool_offset = Pose.from_rpy(
                    [0.0, 0.0, float(settings.get(collision, "length_m"))], [0.0, 0.0, 0.0]
                )

        return cls(
            geom=geom,
            pedestal_radius_m=float(settings.get(body, "pedestal_radius_m")),
            upper_arm_radius_m=_circumradius_m(settings.get(body, "upper_arm_section_m")),
            forearm_radius_m=_circumradius_m(settings.get(body, "forearm_section_m")),
            wrist_radius_m=float(settings.get(body, "wrist_radius_m")),
            # URDF üreticisiyle AYNI kural (urdf_uret.uret, egim_boyu).
            pitch_length_m=round(min(0.025, geom.wrist_m / 3.0), 6),
            bracket_offset_in_flange=bracket_offset,
            bracket_radius_m=_circumradius_m(bracket_size[:2]),
            bracket_half_length_m=bracket_size[2] / 2.0,
            tool_offset_in_flange=tool_offset,
            tool_radius_m=tool_r,
        )

    @property
    def tool_radius_m(self) -> float:
        """Aletin kaba gövde yarıçapı — koruma izin silindirini bundan daraltır."""
        return self._tool_r

    def bodies(self, joint_angles_rad: Sequence[float]) -> list[Capsule]:
        """Verilen duruşta bütün gövdeler, ROBOT TABANI çerçevesinde.

        Adlar URDF'teki uzuv adlarıyla birebir aynıdır; PyBullet'e karşı
        doğrulama çiftleri ada göre eşleştiriyor.
        """
        points = analytic.chain_points(self._geom, joint_angles_rad)
        base, shoulder, elbow, wrist, flange = (points[i] for i in range(5))
        flange_pose = analytic.forward(self._geom, joint_angles_rad)
        _, _, flange_z = frames.axes(flange_pose)

        bodies = [
            Capsule("link_1", base, shoulder, self._pedestal_r),
            Capsule("link_2", shoulder, elbow, self._upper_arm_r),
            Capsule("link_3", elbow, wrist, self._forearm_r),
            # link_4 bileğin kısa eğim gövdesi, link_5 ise flanşa uzanan tüp.
            Capsule("link_4", wrist, wrist + flange_z * self._pitch_length, self._wrist_r),
            Capsule("link_5", wrist, flange, self._wrist_r),
        ]

        if self._bracket_offset is not None:
            center = np.asarray(
                frames.collides(flange_pose, self._bracket_offset).position_m, dtype=float
            )
            bodies.append(
                Capsule(
                    "camera_bracket",
                    center - flange_z * self._bracket_half_length,
                    center + flange_z * self._bracket_half_length,
                    self._bracket_r,
                )
            )
        if self._tool_offset is not None:
            end = np.asarray(
                frames.collides(flange_pose, self._tool_offset).position_m, dtype=float
            )
            # Alet DÜZ UÇLUDUR (duz_uc=True) — Kapsul açıklamasındaki ölçüme
            # bakınız. Kapsül-kapsül karşılaştırmalarında yine kapsül gibi
            # davranır; orada fazlalık güvenli yöndedir ve o çiftler dar değil.
            bodies.append(Capsule("tool", flange, end, self._tool_r, flat_end=True))
        return bodies

    def structural_pairs(self, joint_angles_rad: Sequence[float]) -> set[str]:
        """Uç noktasını paylaşan — yani hiçbir duruşta ayrılmayan — çiftler.

        Elle yazılmaz: gövdelerin uçları karşılaştırılır. link_4 ile link_5
        aynı eklem merkezinden başlar, alet ve braket flanşa oturur; kural
        bunların hepsini kendiliğinden bulur (komşuluk indeksiyle bulunamazdı,
        PROJE.md §3'teki ölçüm bunu gösterdi).
        """
        bodies = self.bodies(joint_angles_rad)
        structural: set[str] = set()
        for order, left_side in enumerate(bodies):
            for right_side in bodies[order + 1:]:
                ends = (
                    np.allclose(left_side.end_a_m, right_side.end_a_m),
                    np.allclose(left_side.end_a_m, right_side.end_b_m),
                    np.allclose(left_side.end_b_m, right_side.end_a_m),
                    np.allclose(left_side.end_b_m, right_side.end_b_m),
                )
                if any(ends):
                    structural.add(pair_name(left_side.name, right_side.name))
        return structural


def pair_name(left_side: str, right_side: str) -> str:
    """Çift adı — app/measure_collision.py'nin raporladığı biçimin aynısı."""
    return f"{left_side} <-> {right_side}"


# --- boşluk hesabı --------------------------------------------------------


def clearances(
    model: ArmModel,
    joint_angles_rad: Sequence[float],
    obstacles: Sequence[Box],
    step_m: float,
    structural: Optional[set[str]] = None,
) -> dict[str, float]:
    """Verilen duruşta bütün çiftlerin boşluğu. Negatif = iç içe.

    Yapısal çiftler (uç noktasını paylaşanlar) atlanır; verilmezse duruştan
    hesaplanır. Gövde-gövde kapalı form, gövde-engel örneklemeli alt sınırdır
    (dosya başlığı).
    """
    bodies = model.bodies(joint_angles_rad)
    to_skip = structural if structural is not None else model.structural_pairs(joint_angles_rad)

    result: dict[str, float] = {}
    for order, left_side in enumerate(bodies):
        for right_side in bodies[order + 1:]:
            name = pair_name(left_side.name, right_side.name)
            if name in to_skip:
                continue
            result[name] = capsule_capsule_distance_m(left_side, right_side)
        for obstacle in obstacles:
            name = pair_name(left_side.name, obstacle.name)
            if name in to_skip:
                continue
            result[name] = capsule_box_distance_m(left_side, obstacle, step_m)
    return result


def tightest(
    model: ArmModel,
    configurations: Sequence[Sequence[float]],
    obstacles: Sequence[Box],
    step_m: float,
    structural: Optional[set[str]] = None,
) -> tuple[str, float]:
    """Bir yol boyunca en dar çift ve boşluğu.

    Korumanın sorduğu soru budur: "bu yolu izlersem en çok neye yaklaşırım".
    """
    tightest_name, tightest_m = "", math.inf
    for angles in configurations:
        for name, clearance in clearances(model, angles, obstacles, step_m, structural).items():
            if clearance < tightest_m:
                tightest_name, tightest_m = name, clearance
    return tightest_name, tightest_m


def bolted_pairs(
    model: ArmModel,
    start_joint_angles_rad: Sequence[float],
    mount_box: Box,
    step_m: float,
) -> set[str]:
    """Robotun cıvatalandığı mobilyaya değen gövdeler — temas çifti sayılmaz.

    Sürücüdeki kuralın aynısı (sim/pybullet_driver.py,
    `_civatali_temaslari_ele`): hangi uzuvların süzüleceği elle yazılmaz,
    başlangıç duruşunda montaj kutusuna değenler taranır. İki yerde aynı
    kuralın iki farklı listeyi vermesi, korumanın sürücünün görmediği bir
    "çarpışma" uydurması demek olurdu.

    Fiziksel gerekçe: cıvatalı bağlantıda sürtünen, çarpan, ayrılan bir yüzey
    yoktur. Bunu temas olarak modellemek fazladan gerçekçilik değil, yanlış
    modellemedir — ve bedeli ölçüldü (PROJE.md §3, Faz 10 adım 1c).
    """
    bolted: set[str] = set()
    for body in model.bodies(start_joint_angles_rad):
        if capsule_box_distance_m(body, mount_box, step_m) < 0.0:
            bolted.add(pair_name(body.name, mount_box.name))
    return bolted
