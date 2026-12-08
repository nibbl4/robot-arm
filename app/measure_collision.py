"""Çarpışma ölçümü — bugünkü yolun en dar boşluğu (Faz 10, adım 0).

Bu araç hiçbir şeyi DÜZELTMEZ, yalnız ölçer. Faz 10'un ilk adımının ölçüm
olması bilinçlidir: bugün 100 tur / 300 iniş sıfır hatayla koşuyor, ama kolun
masaya, plakaya ve kendine ne kadar yaklaştığı **hiç bakılmadığı için**
bilinmiyor. Koruma önce yazılsaydı neyi düzelttiği hiçbir zaman bilinemezdi.

--- ÖLÇÜM SAHNEYİ KIPIRDATMAZ ---

Boşluklar üretim sahnesinde değil, ayrı bir DIRECT istemcide ("ikiz") ölçülür.
İkiz aynı ayarlardan kurulur ve her örnekte üretim kolunun duruşuna getirilir;
hiç adımlanmaz.

Sebep: ölçüme giren gövdelerin bir kısmı üretim sahnesinde YOK ve onları
oraya eklemek ölçülen yörüngenin kendisini değiştirebilir — hayalet bir gövde
kolu itebilir. Ölçüm aracı ölçtüğü şeyi kıpırdatmaz (app/scenario.py'nin gerçek
delik konumlarını yalnız OKUMASI ile aynı ilke).

BU LİSTE 2026-09-06'DA (adım 1c) KISALDI: kamera braketi artık URDF'in bir
uzvudur (`camera_bracket`, tool0'a cıvatalı) ve her sahnede vardır, kütlesiyle
birlikte. İkize özel kalan tek gövde ALETTİR — alet geometrisi bilinçli olarak
robotun tarifinde değil config/tools/*.yaml'dadır ve onu üretim sahnesine
koymak §3'ün bütün sapma sayılarını değiştirirdi (PROJE.md §3).

İkizin üretimden ayrışmadığı her örnekte SINANIR: iki sahnedeki flanş pozu
birbirini tutmazsa ölçüm durur. Sessizce yanlış sahneyi ölçmek, hiç ölçmemekten
kötüdür.

--- getClosestPoints KENDİ KENDİNE ÇARPIŞMAYI BAYRAKSIZ DA GÖRÜYOR ---

ÖLÇÜLDÜ (2026-09-05), varsayılmadı: URDF_USE_SELF_COLLISION açıkken ve
kapalıyken aynı katlanmış duruşta aynı altı çift, aynı mesafelerle
raporlanıyor (en derini link_1 ↔ link_3, -66.6 mm). Bayrak çarpışmanın
FİZİĞİNİ açar; sorgu ondan bağımsızdır.

Bu ölçülmeseydi boş sonuç "çarpışma yok" sanılabilirdi — tam olarak sessiz
yanlış cevap sınıfı. İkizde bayrak yine de açık bırakıldı: ileride fizik
gerekirse aynı sahne kullanılabilsin.

--- URDF SİLİNDİRLERİ 1 mm MARJ TAŞIYOR ---

ÖLÇÜLDÜ (2026-09-05), bilinen ayrıklıklara karşı sınandı:

    şekil                              sapma
    kutu (URDF)                        0.000 mm
    silindir (URDF, varsayılan)       -1.000 mm   her mesafede birebir aynı
    silindir (URDF_USE_IMPLICIT_CYLINDER)  0.000 mm

PyBullet URDF silindirlerini varsayılan olarak 1 mm marjlı bir dışbükey
gövdeye çeviriyor. Kolumuzda link_1, link_4 ve link_5 silindirdir; link_2
ve link_3 kutudur. Yani bayrak konmazsa boşlukların bir kısmı 1 mm karamsar,
bir kısmı tam çıkar — ve fark, gerçek bir geometri farkı sanılır.

İki somut sonucu oldu:
  1. `link_1 <-> table` -1.000 mm çıkıyordu; girme DEĞİL, kaide masaya tam
     oturuyor (0.000). Marj olmasa yanlışlıkla "kol masanın içinde" denirdi.
  2. config/arm_design.yaml'daki braket boşluk tablosu (+26.5 mm dahil)
     bu marjla ölçülmüş, yani 1 mm karamsar. Engel link_5, bir silindir.

Bayrak bu yüzden AÇIK: ölçülen sayı geometrinin kendisi olsun. Faz 10'un
taşınabilir modeli (kinematics/collision.py) geometrik gerçeği hesaplayacak;
bayrak olmasaydı her silindir çiftinde 1 mm'lik hayalet bir fark çıkardı.

--- YAPISAL ÇİFTLER İNDEKSLE DEĞİL, ÖLÇÜLEREK ELENİR ---

"Komşu uzuvları atla" kuralı YETMİYOR, ölçülerek görüldü: link_4 ile link_5
AYNI eklem merkezini paylaşıyor (J5 alet ekseni dönüşüdür, ötelemesi yok) ve
`link_3 <-> link_5` her duruşta komşu çift `link_3 <-> link_4` ile birebir
aynı sayıyı veriyor. Yani komşu olmayan bir çift de yapısal olarak iç içe
olabilir.

Bu yüzden yapısal çiftler taranarak bulunur: rastgele geçerli duruşlarda bir
çiftin gördüğü EN GENİŞ boşluk hâlâ negatifse, o çift hiçbir duruşta
ayrılmıyor demektir — bu bir çarpışma değil, gövdelerin eklemde üst üste
binmesidir. Elenenler rapora yazılır ki neyin ölçülmediği görünsün.
"""

from __future__ import annotations

import argparse
import logging
import math
import random
import statistics
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Optional, Sequence

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import pybullet as pb  # noqa: E402
import pybullet_data  # noqa: E402
from pybullet_utils import bullet_client  # noqa: E402

from common import (  # noqa: E402
    factory,
    log,  # noqa: E402
    part_model,
    settings,
)
from driver.base import DriverError, Pose, RobotDriver, RobotState  # noqa: E402
from kinematics import collision, frames  # noqa: E402
from skills import cycle  # noqa: E402
from skills import guard as guard_module  # noqa: E402
from skills.cell import Cell  # noqa: E402

_logger = logging.getLogger("app.measure_collision")

# İkiz ile üretim sahnesinin ayrışmadığını sınayan eşik. Aynı sayılardan
# kurulan iki sahnede flanş pozu bit düzeyinde aynı çıkmalı; eşik yalnız
# kayan nokta gürültüsüne pay bırakır.
_TWIN_CONSISTENCY_M = 1e-9

# Yapısal tarama sırasında kullanılan sorgu mesafesi. Yapısal çift arayışında
# ölçülen şey "bu çift hiç ayrılıyor mu" olduğu için sorgunun sıfırın hemen
# üstünü görmesi yeter; büyütmek yalnız yavaşlatır.
_STRUCTURAL_SCAN_DISTANCE_M = 0.001

# Bir çiftin "hiç ayrılmadı" sayılması için en geniş boşluğunun altında
# kalması gereken değer. SIFIRA KARŞI KARŞILAŞTIRMA YETMİYOR ve bu ölçüldü:
# tam temas eden iki çift (kaide/masa ve alet/bilek) sırasıyla +1.6e-17 ve
# +3.2e-8 m veriyor — geometrik olarak sıfır, kayan noktada pozitif.
#
# EŞİK ÖLÇÜLEN ARALIĞA KONDU, seçilmedi (200 rastgele duruş):
#     yapısal çiftlerin en geniş boşluğu    <= 3.2e-8 m
#     ayrılan her çiftin en geniş boşluğu   >  1.0e-3 m (sorgu ufku)
# Arada beş mertebe var ve ortada duran hiçbir çift yok. 1e-6 gürültünün
# ~30 katı, ufkun binde biri. Aynı değer ve aynı gerekçe kinematics/
# analitik.py'deki _TUTARLILIK_M'de de var: fiziksel büyüklüğe kayan nokta
# gürültüsü mertebesinde eşik konmaz (PROJE.md §14, 2026-09-05).
_STRUCTURAL_THRESHOLD_M = 1e-6


@dataclass
class PairRecord:
    """Bir gövde çiftinin bütün koşu boyunca gördüğü en dar boşluk."""

    name: str
    tightest_m: float
    joint_angles_rad: tuple[float, ...]
    tip_pose_in_world: tuple[float, float, float]
    sample_no: int


@dataclass(frozen=True)
class Segment:
    """Tek bir hareketin (git/inis/kalkis) izlenen çifte olan profili.

    en_derin_m: hareket sırasında görülen en küçük boşluk — AŞMA.
    bitis_m: hareket bittiğinde görülen boşluk — OTURMUŞ değer.
    İkisinin farkı kolun dalıp geri çıktığı miktardır.
    """

    deepest_m: float
    end_value_m: float


class Twin:
    """Ölçüm sahnesi: aynı ayarlardan kurulmuş, adımlanmayan ikinci dünya.

    Üretim sahnesinde OLMAYAN tek şey buraya eklenir: tornavida ucunun kaba
    gövdesi. Geri kalan her şey (zemin, mobilya, parça, robot — braket dahil,
    o artık URDF'in uzvu) aynı ayar dosyalarından, aynı pozlarla kurulur.
    """

    def __init__(
        self,
        robot_cfg: dict[str, Any],
        cell_cfg: dict[str, Any],
        part_cfg: dict[str, Any],
    ) -> None:
        self._robot_cfg = robot_cfg
        self._cell_cfg = cell_cfg
        self._part_cfg = part_cfg

        self._client = bullet_client.BulletClient(pb.DIRECT)
        self._client.setAdditionalSearchPath(pybullet_data.getDataPath())

        self._base_in_world = _pose_from_settings(
            settings.get(cell_cfg, "cell.robot_base_in_world")
        )
        self._robot = self._load_robot()
        self._joint_indices = self._find_joints()
        self._link_names = self._read_link_names()
        self._flange_index = self._link_index(
            str(settings.get(robot_cfg, "robot.tip_link_name"))
        )

        self._obstacles = self._load_obstacles()
        self._tool, self._tool_offset_in_flange = self._load_tool()
        self._part: Optional[int] = None

        # Yapısal çiftler ölçülerek doldurulur (yapisal_ciftleri_bul).
        self._structural: set[str] = set()

    # --- kurulum ---------------------------------------------------------

    def _load_robot(self) -> int:
        return self._client.loadURDF(
            _urdf_path(
                settings.get(self._robot_cfg, "robot.urdf.source"),
                settings.get(self._robot_cfg, "robot.urdf.path"),
            ),
            basePosition=self._base_in_world.position_m,
            baseOrientation=self._base_in_world.orientation_quat,
            useFixedBase=bool(settings.get(self._robot_cfg, "robot.urdf.fixed_base")),
            # IMPLICIT_CYLINDER olmadan silindir uzuvlar 1 mm marj taşır
            # (dosya başındaki ölçüme bakınız). SELF_COLLISION fiziği açar;
            # sorgu ondan bağımsız çalışıyor ama ikiz ileride adımlanmak
            # istenirse hazır olsun.
            flags=pb.URDF_USE_SELF_COLLISION | pb.URDF_USE_IMPLICIT_CYLINDER,
        )

    def _find_joints(self) -> list[int]:
        indices = []
        for idx in range(self._client.getNumJoints(self._robot)):
            if self._client.getJointInfo(self._robot, idx)[2] in (
                pb.JOINT_REVOLUTE,
                pb.JOINT_PRISMATIC,
            ):
                indices.append(idx)
        return indices

    def _read_link_names(self) -> dict[int, str]:
        names = {-1: self._client.getBodyInfo(self._robot)[0].decode()}
        for idx in range(self._client.getNumJoints(self._robot)):
            names[idx] = self._client.getJointInfo(self._robot, idx)[12].decode()
        return names

    def _link_index(self, name: str) -> int:
        for idx, link_name in self._link_names.items():
            if link_name == name:
                return idx
        raise DriverError(f"link not found in the twin: {name}")

    def _load_obstacles(self) -> dict[str, int]:
        """Zemin ve mobilya — üretim sahnesindekiyle aynı ayarlardan."""
        obstacles = {
            "ground": self._client.loadURDF(
                _urdf_path(
                    settings.get(self._cell_cfg, "cell.ground.source"),
                    settings.get(self._cell_cfg, "cell.ground.path"),
                )
            )
        }
        for box in settings.if_present(self._cell_cfg, "cell.boxes", []):
            pose = _pose_from_settings(settings.get(box, "pose_in_world"))
            obstacles[str(settings.get(box, "name"))] = self._make_box(
                settings.get(box, "size_m"), pose
            )
        return obstacles

    def _load_tool(self) -> tuple[Optional[int], Optional[Pose]]:
        """Tornavida ucunun kaba gövdesi — bu da hiçbir sahnede YOK.

        config/tools/screwdriver_tip.yaml `carpisma:` bölümünü taşıyor ve
        yorumu "Faz 10 (çarpışma) okuyacak" diyor; bugüne kadar okunmadı.
        Sonucu şu: uç plakaya iner, deliğe girer ve ÇARPIŞACAK BİR GÖVDESİ
        OLMADIĞI için hiçbir temas hiçbir yerde görünmez. Ölçüm bu boşluğu
        kapatmadan "boşluk şu kadar" diyemez.

        Silindir, flanş yüzünden TCP'ye doğru uzanır; merkezi ikisinin
        ortasındadır.
        """
        tool_path = settings.if_present(self._cell_cfg, "tool.definition_file")
        if tool_path is None:
            return None, None
        tool_cfg = settings.load(str(tool_path))
        collision = settings.if_present(tool_cfg, "tool.collision")
        if collision is None:
            return None, None

        length_m = float(settings.get(collision, "length_m"))
        radius_m = float(settings.get(collision, "radius_m"))
        body = self._client.createMultiBody(
            baseMass=0.0,
            baseCollisionShapeIndex=self._client.createCollisionShape(
                pb.GEOM_CYLINDER, radius=radius_m, height=length_m
            ),
        )
        return body, Pose.from_rpy([0.0, 0.0, length_m / 2.0], [0.0, 0.0, 0.0])

    def _make_box(self, size_m: Sequence[float], pose_in_world: Pose) -> int:
        half = [float(dimension) / 2.0 for dimension in size_m]
        return self._client.createMultiBody(
            baseMass=0.0,
            baseCollisionShapeIndex=self._client.createCollisionShape(
                pb.GEOM_BOX, halfExtents=half
            ),
            basePosition=pose_in_world.position_m,
            baseOrientation=pose_in_world.orientation_quat,
        )

    # --- her turda ------------------------------------------------------

    def put_part(self, pose_in_world: Pose) -> None:
        """Parçayı ikizde de aynı poza koyar.

        Parça sim/scene.py'de TEK BİR ÇARPIŞMA KUTUSUDUR; delikler ve vida
        başları yalnız görsel çocuk şekillerdir (linkCollisionShapeIndices
        hepsi -1). Yani kutu birebir aynı geometridir, yaklaşıklık değil.
        """
        if self._part is None:
            self._part = self._make_box(
                settings.get(self._part_cfg, "part.body.size_m"), pose_in_world
            )
            self._obstacles["part"] = self._part
        else:
            self._client.resetBasePositionAndOrientation(
                self._part, pose_in_world.position_m, pose_in_world.orientation_quat
            )

    # --- her örnekte ----------------------------------------------------

    def set_configuration(self, joint_angles_rad: Sequence[float]) -> Pose:
        """İkizi verilen duruşa getirir ve flanşın ikizdeki pozunu döndürür."""
        for idx, angle in zip(self._joint_indices, joint_angles_rad):
            self._client.resetJointState(self._robot, idx, float(angle))

        state = self._client.getLinkState(self._robot, self._flange_index)
        flange_in_world = Pose(
            position_m=tuple(state[4]), orientation_quat=tuple(state[5])
        )
        # Braket taşınmaz: URDF'in uzvu olduğu için eklem açıları verilince
        # kendiliğinden doğru yere gider (adım 1c). Alet hâlâ ayrı gövdedir.
        if self._tool is not None:
            tool_in_world = frames.collides(flange_in_world, self._tool_offset_in_flange)
            self._client.resetBasePositionAndOrientation(
                self._tool, tool_in_world.position_m, tool_in_world.orientation_quat
            )
        return flange_in_world

    def _bodies(self) -> list[tuple[str, int, int]]:
        """Boşluğu ölçülecek her gövde: (ad, pybullet gövdesi, link indeksi).

        Kolun uzuvları — kamera braketi DAHİL — tek bir gövdenin linkleridir;
        yalnız alet ayrı bir gövdedir (URDF'te yoktur). Ayrım yalnız sorgunun
        biçimini değiştirir, ölçülen şeyi değil.

        Braket 2026-09-06'ya kadar burada elle eklenen bir kutuydu; adım 1c'de
        URDF'e girince bu liste onu `_link_adlari`'ndan kendiliğinden alıyor.
        Çift adı da o yüzden "braket" değil "camera_bracket" oldu.
        """
        bodies = [
            (name, self._robot, link) for link, name in sorted(self._link_names.items())
        ]
        if self._tool is not None:
            bodies.append(("tool", self._tool, -1))
        return bodies

    def pairs(self) -> list[tuple[str, tuple[int, int], tuple[int, int]]]:
        """Ölçülecek bütün çiftler: gövde-gövde ve gövde-engel."""
        bodies = self._bodies()
        output = []
        for order, (name_a, body_a, link_a) in enumerate(bodies):
            for name_b, body_b, link_b in bodies[order + 1:]:
                output.append(
                    (f"{name_a} <-> {name_b}", (body_a, link_a), (body_b, link_b))
                )
            for obstacle_name, obstacle in self._obstacles.items():
                output.append(
                    (f"{name_a} <-> {obstacle_name}", (body_a, link_a), (obstacle, -1))
                )
        return output

    def find_structural_pairs(
        self,
        limits: Sequence[tuple[float, float]],
        sample_count: int,
        seed: int,
    ) -> dict[str, float]:
        """Hiçbir duruşta ayrılmayan çiftleri ÖLÇEREK bulur.

        Bir çiftin rastgele geçerli duruşlarda gördüğü EN GENİŞ boşluk hâlâ
        negatifse, o çift gövdelerin eklemde üst üste binmesidir; çarpışma
        değildir ve ölçümden elenir.

        Neden indeks aritmetiğiyle değil: link_4 ile link_5 aynı eklem
        merkezini paylaşıyor, bu yüzden komşu OLMAYAN link_3 <-> link_5 de
        yapısal çıkıyor (dosya başındaki ölçüm). "Komşuları atla" kuralı
        bunu kaçırır ve korumaya kalıcı bir sahte alarm bırakırdı.

        Parça bilerek dışarıda: o her turda başka yere konur, yapısal
        olamaz. Tarama parça sahneye girmeden koşulur.
        """
        picker = random.Random(seed)
        widest: dict[str, float] = {}
        for _ in range(sample_count):
            configuration = [picker.uniform(lower, upper) for lower, upper in limits]
            self.set_configuration(configuration)
            for name, (body_a, link_a), (body_b, link_b) in self.pairs():
                clearance = self._nearest_m(body_a, body_b, link_a, link_b)
                if clearance is None:
                    widest[name] = float("inf")
                elif clearance > widest.get(name, float("-inf")):
                    widest[name] = clearance

        self._structural = {
            name for name, value in widest.items() if value < _STRUCTURAL_THRESHOLD_M
        }
        return {name: widest[name] for name in self._structural}

    @property
    def structural(self) -> set[str]:
        return self._structural

    def clearances(self, scan_distance_m: float) -> list[tuple[str, float]]:
        """Yapısal olmayan bütün çiftlerin boşlukları. Negatif = iç içe."""
        result: list[tuple[str, float]] = []
        for name, (body_a, link_a), (body_b, link_b) in self.pairs():
            if name in self._structural:
                continue
            clearance = self._nearest_m(
                body_a, body_b, link_a, link_b, scan_distance_m
            )
            if clearance is not None:
                result.append((name, clearance))
        return result

    def _nearest_m(
        self,
        body_a: int,
        body_b: int,
        link_a: int,
        link_b: int,
        distance_m: float = _STRUCTURAL_SCAN_DISTANCE_M,
    ) -> Optional[float]:
        points = self._client.getClosestPoints(
            body_a, body_b, distance_m, linkIndexA=link_a, linkIndexB=link_b
        )
        if not points:
            return None
        return min(float(point[8]) for point in points)

    def disconnect(self) -> None:
        self._client.disconnect()


class Measurement:
    """Koşu boyunca biriken en dar boşluklar."""

    def __init__(
        self, twin: Twin, scan_distance_m: float, sampling: int, watched_pair: str
    ) -> None:
        self._twin = twin
        self._scan_distance_m = scan_distance_m
        self._sampling = sampling
        self.sample = 0
        self.skipped_samples = 0
        self.pairs: dict[str, PairRecord] = {}

        # --- hareket segmenti profili (V1b) ---
        # AŞMA ile OTURMUŞ HATA farklı şeylerdir ve farklı çözümleri vardır:
        # aşma hareket sırasındaki en derin noktadır, oturmuş hata hareket
        # bittiğindeki değerdir. İkisini AYNI koşudan almak, iki ayrı koşuyu
        # karşılaştırma hatasını da ortadan kaldırır.
        self._watched_pair = watched_pair
        self._segment_deepest_m: Optional[float] = None
        self._segment_last_m: Optional[float] = None
        self.segments: list[Segment] = []

    def sample_once(
        self,
        joint_angles_rad: Sequence[float],
        flange_pose_in_world: Pose,
        tip_pose_in_world: Pose,
    ) -> None:
        self.sample += 1
        if self.sample % self._sampling != 0:
            self.skipped_samples += 1
            return

        twin_flange = self._twin.set_configuration(joint_angles_rad)
        error_m = twin_flange.position_distance_m(flange_pose_in_world)
        if error_m > _TWIN_CONSISTENCY_M:
            raise DriverError(
                f"the twin diverged from the generated scene: flange error {error_m:.3e} m (limit "
                f"{_TWIN_CONSISTENCY_M:.0e}). The "
                "measured scene is wrong."
            )

        for name, clearance_m in self._twin.clearances(self._scan_distance_m):
            if name == self._watched_pair:
                self._segment_last_m = clearance_m
                if (
                    self._segment_deepest_m is None
                    or clearance_m < self._segment_deepest_m
                ):
                    self._segment_deepest_m = clearance_m
            record = self.pairs.get(name)
            if record is None or clearance_m < record.tightest_m:
                self.pairs[name] = PairRecord(
                    name=name,
                    tightest_m=clearance_m,
                    joint_angles_rad=tuple(float(angle) for angle in joint_angles_rad),
                    tip_pose_in_world=tip_pose_in_world.position_m,
                    sample_no=self.sample,
                )

    def close_segment(self) -> None:
        """Bir hareket bitti: o hareketin en derin ve son değeri kaydedilir.

        Sarmalayıcı bunu `bitti_mi()` False'tan True'ya döndüğünde çağırır —
        yani tam olarak sürücünün "hareket bitti" dediği anda.
        """
        if self._segment_deepest_m is None or self._segment_last_m is None:
            return
        self.segments.append(
            Segment(
                deepest_m=self._segment_deepest_m,
                end_value_m=self._segment_last_m,
            )
        )
        self._segment_deepest_m = None
        self._segment_last_m = None

    def pressing_segments(self) -> list["Segment"]:
        """Komutlanan düzlemin ALTINDA BİTEN hareketler — temas inişleri.

        Ölçüt segmentin BİTİŞ değeridir, en derin noktası değil. Fark önemli
        ve ölçülerek bulundu: kalkış hareketi zaten bastırılmış noktadan
        BAŞLADIĞI için en derin noktası da negatiftir; "en derin < 0" ölçütü
        kalkışları da temas sanıyordu (5 turda 28 segment, oysa iniş 15).

        Bitiş ölçütü eşiksizdir ve kendiliğinden ayırır: iniş dipte biter
        (negatif), yaklaşma ve kalkış plakanın 60 mm üstünde biter (pozitif).
        Bir yükseklik eşiği uydurmak gerekmiyor.
        """
        return [segment for segment in self.segments if segment.end_value_m < 0.0]

    def dip_segment_count(self) -> int:
        """Düzlemin altına inip ÜSTÜNDE biten hareketler.

        Bugün bunlar kalkışlardır. Sayı beklenmedik biçimde büyürse iniş
        hedefini tutturamayan bir hareket var demektir; sessiz kalmasın.
        """
        return sum(
            1
            for segment in self.segments
            if segment.deepest_m < 0.0 <= segment.end_value_m
        )

    def vertical_report(self) -> dict[str, Any]:
        """Aşma ile oturmuş hatanın ayrıştırılmış hâli. Hepsi mm."""
        pressers = self.pressing_segments()
        if not pressers:
            return {"contact_descent": 0, "segment": len(self.segments)}
        deepest_values = [-segment.deepest_m * 1000.0 for segment in pressers]
        ends_values = [-segment.end_value_m * 1000.0 for segment in pressers]
        retractions = [
            (segment.end_value_m - segment.deepest_m) * 1000.0 for segment in pressers
        ]
        return {
            "segment": len(self.segments),
            "contact_descent": len(pressers),
            "dipped_ending_above": self.dip_segment_count(),
            # Hareket SIRASINDA ulaşılan en derin nokta — aşma.
            "overshoot_mean_mm": round(statistics.mean(deepest_values), 3),
            "overshoot_deepest_mm": round(max(deepest_values), 3),
            # Hareket BİTTİĞİNDEKİ değer — oturmuş hata.
            "settled_mean_mm": round(statistics.mean(ends_values), 3),
            "settled_deepest_mm": round(max(ends_values), 3),
            # İkisinin farkı: kol ne kadar dalıp geri çıkmış.
            "retreat_mean_mm": round(statistics.mean(retractions), 3),
            "retreat_max_mm": round(max(retractions), 3),
        }

    def report(self) -> dict[str, Any]:
        if not self.pairs:
            return {"status": "no pair came within the scan distance", "sample": self.sample}
        ordered = sorted(self.pairs.values(), key=lambda record: record.tightest_m)
        tightest = ordered[0]
        return {
            "sample": self.sample,
            "measured_samples": self.sample - self.skipped_samples,
            "pair_count": len(self.pairs),
            "min_clearance_mm": round(tightest.tightest_m * 1000.0, 3),
            "closest_pair": tightest.name,
            "overlapping_pair_count": sum(1 for record in ordered if record.tightest_m < 0.0),
        }

    def ordered_pairs(self) -> list[PairRecord]:
        return sorted(self.pairs.values(), key=lambda record: record.tightest_m)


class ProductionReader:
    """Üretim sahnesinden ADIM ATMADAN duruş okur.

    NEDEN GEREKLİ — bu ölçülerek bulundu ve aracın kendisindeki bir hataydı:
    sürücünün `durum_al()` metodu simülasyonu bir adım İLERLETİYOR
    (sim/pybullet_driver.py, `durum_al` içindeki `_ilerlet()`). Örnekleyici
    onu çağırdığında her yoklamada bir yerine iki adım atılıyor; hareket
    döngüsü `while not bitti_mi()` olduğu için varış kontrolü her adımda
    değil her İKİ adımda bir yapılıyor ve kol hedefini daha fazla aşıyor.

    Yani ölçüm, ölçtüğü yörüngeyi bozuyordu — bu aracın dosya başında
    reddettiği şeyin ta kendisi. Duruş bu yüzden üretim istemcisinden
    doğrudan okunur: getJointStates ve getLinkState simülasyonu ilerletmez.

    Robot gövdesi ADIYLA bulunur, sürücünün özel alanına uzanılmaz.
    """

    def __init__(self, client: Any, robot_name: str, tip_link_name: str) -> None:
        self._client = client
        self._body = self._find_body(robot_name)
        self._joint_indices = [
            idx
            for idx in range(client.getNumJoints(self._body))
            if client.getJointInfo(self._body, idx)[2]
            in (pb.JOINT_REVOLUTE, pb.JOINT_PRISMATIC)
        ]
        self._flange_index = self._link_index(tip_link_name)

    def _find_body(self, robot_name: str) -> int:
        for order in range(self._client.getNumBodies()):
            identity = self._client.getBodyUniqueId(order)
            if self._client.getBodyInfo(identity)[1].decode() == robot_name:
                return identity
        raise DriverError(f"robot body not found in the generated scene: {robot_name}")

    def _link_index(self, name: str) -> int:
        for idx in range(self._client.getNumJoints(self._body)):
            if self._client.getJointInfo(self._body, idx)[12].decode() == name:
                return idx
        raise DriverError(f"link not found in the generated scene: {name}")

    def configuration(self) -> tuple[tuple[float, ...], Pose]:
        """Eklem açıları ve flanşın DÜNYA pozu. Simülasyonu ilerletmez."""
        states = self._client.getJointStates(self._body, self._joint_indices)
        angles = tuple(float(state[0]) for state in states)
        link = self._client.getLinkState(
            self._body, self._flange_index, computeForwardKinematics=1
        )
        return angles, Pose(position_m=tuple(link[4]), orientation_quat=tuple(link[5]))


class SampledArm(RobotDriver):
    """Sürücüyü sarar ve her yoklamada bir örnek alır.

    Neden sarmalayıcı: `bitti_mi()` hareket döngüsünün içinde sıkı bir
    döngüde çağrılır ve simülasyonu bir adım ilerletir (gerçek zamansız
    koşuda). Yani her çağrı bir sim adımıdır ve örnekleme noktası tam
    olarak orasıdır. Üretim kodu değişmez.

    Örnek alınırken sürücünün HİÇBİR metodu çağrılmaz (bkz. UretimOkuyucu):
    `durum_al()` bile simülasyonu ilerletir ve yörüngeyi değiştirirdi.
    """

    def __init__(
        self,
        arm: RobotDriver,
        measurement: Measurement,
        reader: ProductionReader,
        tool_offset_in_flange: Pose,
    ) -> None:
        self._arm = arm
        self._measurement = measurement
        self._reader = reader
        self._tool_offset_in_flange = tool_offset_in_flange
        self._previous_done = True

    def is_done(self) -> bool:
        rounds_done = self._arm.is_done()
        angles, flange_in_world = self._reader.configuration()
        self._measurement.sample_once(
            angles,
            flange_in_world,
            frames.collides(flange_in_world, self._tool_offset_in_flange),
        )
        # False -> True geçişi bir hareketin bittiği andır. Örnek ÖNCE
        # alınır: hareketin son duruşu da segmente girsin.
        if rounds_done and not self._previous_done:
            self._measurement.close_segment()
        self._previous_done = rounds_done
        return rounds_done

    # --- geri kalanı olduğu gibi aktarılır -------------------------------

    def connect(self) -> None:
        self._arm.connect()

    def disconnect(self) -> None:
        self._arm.disconnect()

    def get_state(self) -> RobotState:
        return self._arm.get_state()

    def move_joints(self, target_joint_angles_rad, speed_scale=None) -> None:
        self._arm.move_joints(target_joint_angles_rad, speed_scale)

    def move_to_pose(self, target_pose_in_robot_base, speed_scale=None) -> None:
        self._arm.move_to_pose(target_pose_in_robot_base, speed_scale)

    def move_linear(self, target_pose_in_robot_base, speed_scale=None) -> None:
        self._arm.move_linear(target_pose_in_robot_base, speed_scale)

    def stop(self) -> None:
        self._arm.stop()

    def set_tip_offset(self, offset_pose_in_flange_frame) -> None:
        self._arm.set_tip_offset(offset_pose_in_flange_frame)

    def forward_kinematics(self, joint_angles_rad) -> Pose:
        return self._arm.forward_kinematics(joint_angles_rad)

    def inverse_kinematics(self, target_pose_in_robot_base, seed_angles_rad=None):
        return self._arm.inverse_kinematics(target_pose_in_robot_base, seed_angles_rad)

    def joint_limits_rad(self):
        return self._arm.joint_limits_rad()


def _obstacles_to_boxes(
    cell_cfg: dict[str, Any], part_cfg: dict[str, Any], part_pose_in_world: Pose
) -> list["collision.Box"]:
    """Mobilya ve parça — taşınabilir modelin beklediği ROBOT TABANI çerçevesinde.

    Model taban çerçevesinde çalışır (kinematics/analytic.py zinciri oradan
    başlar); ikiz ve sahne dünya çerçevesindedir. Dönüşüm burada bir kez
    yapılır ki iki çerçeve karışmasın (docs/CODING_RULES.md: her koordinat hangi
    çerçevede olduğunu adında taşır).
    """
    base = _pose_from_settings(settings.get(cell_cfg, "cell.robot_base_in_world"))
    obstacles = []
    for box in settings.if_present(cell_cfg, "cell.boxes", []):
        pose_in_world = _pose_from_settings(settings.get(box, "pose_in_world"))
        obstacles.append(
            collision.Box.from_pose(
                str(settings.get(box, "name")),
                frames.express_in_frame(pose_in_world, base),
                settings.get(box, "size_m"),
            )
        )
    obstacles.append(
        collision.Box.from_pose(
            "part",
            frames.express_in_frame(part_pose_in_world, base),
            settings.get(part_cfg, "part.body.size_m"),
        )
    )
    return obstacles


def _pair_key(name: str) -> frozenset:
    """Çift adını sıralamadan bağımsız hâle getirir.

    İkiz çiftleri link indeksine göre, model kendi gövde sırasına göre
    adlandırıyor; "a <-> b" ile "b <-> a" aynı çifttir.
    """
    return frozenset(part.strip() for part in name.split("<->"))


def validate_model(
    twin: Twin,
    model: "collision.ArmModel",
    obstacles: Sequence["collision.Box"],
    limits: Sequence[tuple[float, float]],
    start_angles: Sequence[float],
    options: argparse.Namespace,
) -> int:
    """Taşınabilir modeli PyBullet'e karşı sınar — Faz 10 adım 2'nin kabulü.

    ÖLÇÜT TEK YÖNLÜDÜR: model, PyBullet'in çarpışma dediği hiçbir duruşa
    temiz diyemez (YANLIŞ-TEMİZ SIFIR). Ters yön serbesttir ve ölçülür:
    model karamsardır (kutu kesitli uzuvlar çevrel yarıçapla sarılır,
    kapsül-kutu mesafesinden örnekleme payı düşülür), bu yüzden gerçek
    boşluktan küçük sayılar vermesi BEKLENİR. Beklenen şeyin ne kadar
    olduğu ise ölçülür, varsayılmaz.
    """
    picker = random.Random(options.seed)
    structural = model.structural_pairs(start_angles) | collision.bolted_pairs(
        model, start_angles, obstacles[0], options.model_step
    )
    twin.find_structural_pairs(limits, options.structural_samples, options.seed)

    # BÖLGEYE GÖRE AYRILIYOR ve bu ayrım ölçülerek gerekli oldu. Model,
    # İKİSİNİN DE ÇARPIŞMA DEDİĞİ derin girmelerde PyBullet'ten daha SIĞ bir
    # girme raporlayabiliyor (ölçüldü: 14.1 mm) — çünkü nokta-kutu ölçüsü
    # "en yakın yüze uzaklık", PyBullet'inki ise temas normali boyunca ayırma
    # mesafesidir. İkisi negatif bölgede farklı büyüklüklerdir.
    #
    # BU ZARARSIZDIR ama tek bir sayıya bakılsaydı model "iyimser" görünürdü.
    # Kararı belirleyen bölge sıfırın civarıdır: orada işaret dönerse koruma
    # kirliye temiz der. Ölçülen (500 duruş): karar bölgesinde en büyük
    # iyimserlik -0.021 mm, yani model orada HİÇBİR ZAMAN PyBullet'in
    # üstünde değil.
    _DECISION_BAND_M = 0.005
    false_clear: list[tuple[str, float, float]] = []
    most_optimistic_in_band = (-math.inf, "")
    most_optimistic_deep = (-math.inf, "")
    pessimism_values: list[float] = []
    band_samples = 0
    compared = 0

    for sample in range(options.model_sample):
        configuration = [picker.uniform(lower, upper) for lower, upper in limits]
        twin.set_configuration(configuration)
        actual = {
            _pair_key(name): clearance
            for name, clearance in twin.clearances(options.scan_distance)
        }
        estimate = collision.clearances(
            model, configuration, obstacles, options.model_step, structural
        )
        for name, model_m in estimate.items():
            key = _pair_key(name)
            if key not in actual:
                continue
            pybullet_m = actual[key]
            compared += 1
            difference = model_m - pybullet_m
            pessimism_values.append(-difference)
            if pybullet_m > -_DECISION_BAND_M:
                band_samples += 1
                if difference > most_optimistic_in_band[0]:
                    most_optimistic_in_band = (difference, name)
            elif difference > most_optimistic_deep[0]:
                most_optimistic_deep = (difference, name)
            if pybullet_m < 0.0 <= model_m:
                false_clear.append((name, pybullet_m, model_m))

    log.event(
        _logger, "model_validation",
        configuration=options.model_sample,
        compared_pairs=compared,
        false_clear=len(false_clear),
        band_samples=band_samples,
        most_optimistic_in_band_mm=round(most_optimistic_in_band[0] * 1000.0, 4),
        most_optimistic_in_band_pair=most_optimistic_in_band[1],
        most_optimistic_deep_mm=round(most_optimistic_deep[0] * 1000.0, 4)
        if most_optimistic_deep[0] > -math.inf else None,
        pessimism_mean_mm=round(statistics.mean(pessimism_values) * 1000.0, 3)
        if pessimism_values else None,
        pessimism_max_mm=round(max(pessimism_values) * 1000.0, 3)
        if pessimism_values else None,
        sampling_step_mm=options.model_step * 1000.0,
    )
    for name, pybullet_m, model_m in false_clear[:10]:
        log.error(
            _logger, "false_clear",
            pair=name,
            pybullet_mm=round(pybullet_m * 1000.0, 3),
            model_mm=round(model_m * 1000.0, 3),
        )
    return 1 if false_clear else 0


def main(argv: Optional[list[str]] = None) -> int:
    options = _read_options(argv)

    robot_cfg = settings.load("robot.yaml")
    cell_cfg = settings.load("cell.yaml")
    vision_cfg = settings.load("vision.yaml")
    scenario_cfg = settings.load(options.scenario)
    log.setup(settings.get(cell_cfg, "log"))

    # Ölçüm koşusu penceresizdir ve gerçek zamansızdır: her bitti_mi() tek
    # sim adımı atsın, örnekleme duvar saatinin hızına bağlı olmasın.
    cell_cfg["simulation"]["gui"] = False
    cell_cfg["simulation"]["real_time"] = False

    for assignment in options.setting:
        _override_setting(robot_cfg, assignment)
        log.event(_logger, "setting_overridden", assignment=assignment)

    arm = factory.make_robot_driver(robot_cfg, cell_cfg)
    arm.connect()
    camera = factory.make_camera(cell_cfg, arm)
    camera.connect()
    part_scene = factory.make_part_scene(cell_cfg, arm)
    if part_scene is None:
        log.error(_logger, "measurement_not_possible", reason="no_twin_on_a_real_cell")
        return 1

    part_cfg = settings.load(
        options.part or settings.get(scenario_cfg, "scenario.part")
    )

    twin = Twin(robot_cfg, cell_cfg, part_cfg)

    if options.validate_model:
        # Doğrulama çevrimi KOŞMAZ: karşılaştırılan şey yörünge değil,
        # geometri. Parça bir kez konur, duruşlar eklem limitleri içinden
        # rastgele çekilir — adım 0'ın %42.1'i çarpışan taramasıyla aynı
        # kaynak, aynı tohum.
        part_pose = part_scene.place()
        twin.put_part(part_pose)
        tool_path = settings.if_present(cell_cfg, "tool.definition_file")
        model = collision.ArmModel.from_settings(
            settings.load(str(settings.get(robot_cfg, "robot.design_file"))),
            settings.load(str(tool_path)) if tool_path else None,
        )
        obstacles = _obstacles_to_boxes(cell_cfg, part_cfg, part_pose)
        try:
            return validate_model(
                twin, model, obstacles, arm.joint_limits_rad(),
                settings.get(robot_cfg, "robot.start_joint_angles_rad"),
                options,
            )
        finally:
            camera.disconnect()
            arm.disconnect()
            twin.disconnect()

    measurement = Measurement(
        twin, options.scan_distance, options.sampling, options.watched_pair
    )
    reader = ProductionReader(
        arm.client(),
        str(settings.get(robot_cfg, "robot.name")),
        str(settings.get(robot_cfg, "robot.tip_link_name")),
    )

    cell = Cell(
        arm=SampledArm(arm, measurement, reader, factory.tool_offset(cell_cfg)),
        camera=camera,
        detector=factory.make_detector(vision_cfg, part_cfg, cell_cfg),
        model=part_model.load(part_cfg),
        robot_cfg=robot_cfg,
        cell_cfg=cell_cfg,
        vision_cfg=vision_cfg,
    )

    # YAPISAL ÇİFTLER ÖNCE ELENİR. Parça henüz sahnede değil: parça her turda
    # başka yere konur, yapısal olamaz.
    structural = twin.find_structural_pairs(
        arm.joint_limits_rad(), options.structural_samples, options.seed
    )
    log.event(
        _logger, "structural_pairs_removed",
        count=len(structural), sample=options.structural_samples, seed=options.seed,
    )
    for name, widest_m in sorted(structural.items(), key=lambda item: -item[1]):
        log.event(
            _logger, "structural_pair",
            pair=name, widest_clearance_mm=round(widest_m * 1000.0, 3),
        )

    log.event(
        _logger, "collision_measurement_started",
        round_no=options.rounds, sampling=options.sampling,
        scan_distance_mm=options.scan_distance * 1000.0,
        measured_pair=len(twin.pairs()) - len(structural),
    )

    try:
        for round_index in range(options.rounds):
            part_pose = part_scene.place()
            twin.put_part(part_pose)
            round_no = cycle.run_one_round(cell, scenario_cfg)
            if round_no.failed_scan is not None:
                log.warning(
                    _logger, "round_left_unfinished",
                    round_no=round_index + 1, reason=round_no.failed_scan.reason,
                )
    except DriverError as error_of:
        log.error(
            _logger, "measurement_interrupted",
            reason=type(error_of).__name__, message=str(error_of),
        )
        return 1
    finally:
        camera.disconnect()
        arm.disconnect()

    guard_module.clearance_report(cell.guard)
    report = measurement.report()
    log.event(_logger, "collision_measurement_done", **report)
    _write_pairs(measurement, options.pair_count)
    log.event(
        _logger, "vertical_profile", pair=options.watched_pair, **measurement.vertical_report()
    )
    return 0


def _write_pairs(measurement: Measurement, how_many: int) -> None:
    """En dar çiftleri tek tek yazar — hangi geometri hangi duruşta dar."""
    for record in measurement.ordered_pairs()[:how_many]:
        log.event(
            _logger, "closest_pair_report",
            pair=record.name,
            clearance_mm=round(record.tightest_m * 1000.0, 3),
            joint_rad=[round(angle, 4) for angle in record.joint_angles_rad],
            tip_in_base_m=[round(value, 4) for value in record.tip_pose_in_world],
        )


def _override_setting(source: dict[str, Any], assignment: str) -> None:
    """`a.b.c=value` biçiminde tek bir ayarı geçersiz kılar.

    NEDEN VAR — sebep süzgeci için (PROJE.md §3, dikey sapma): "aşma mı, yay
    sagittası mı, tork mu" sorusu ancak HER SEFERİNDE TEK DEĞİŞKEN
    değiştirilerek cevaplanır. Ayar dosyasını elle değiştirip geri almak
    yediye yakın koşuda hataya açık; üstelik değiştirilmiş dosyayla koşulan
    bir ölçüm sessizce yanlış etiketlenir.

    Yalnız ÖLÇÜM aracında var. Üretim kodu ayarını buradan almaz.
    """
    key, _, raw_value = assignment.partition("=")
    if not _:
        raise DriverError(f"a setting override must be written as 'a.b.c=value': {assignment!r}")

    pieces = key.split(".")
    node: Any = source
    for name in pieces[:-1]:
        if not isinstance(node, dict) or name not in node:
            raise DriverError(f"no setting key to override: {key}")
        node = node[name]
    if not isinstance(node, dict) or pieces[-1] not in node:
        raise DriverError(f"no setting key to override: {key}")

    # Tip mevcut değerden alınır: ayarın kendisi neyse o. Böylece "1" yazınca
    # int, "1.0" yazınca float olma sürprizi olmaz.
    existing = node[pieces[-1]]
    node[pieces[-1]] = type(existing)(raw_value) if existing is not None else raw_value


def _pose_from_settings(record: dict[str, Any]) -> Pose:
    return Pose.from_rpy(settings.get(record, "position_m"), settings.get(record, "rpy_rad"))


def _urdf_path(source: str, path: str) -> str:
    """URDF yolunu çözer — sim/pybullet_driver.py ile aynı kural."""
    if str(source) == "pybullet_data":
        return str(path)
    return str(Path(__file__).resolve().parent.parent / str(path))


def _read_options(argv: Optional[list[str]]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Collision clearance measurement (phase 10, step 0); fixes nothing"
    )
    parser.add_argument(
        "--rounds", type=int, default=5, help="number of rounds",
    )
    parser.add_argument(
        "--scenario", default="scenarios/hole_tour.yaml", help="scenario recipe file",
    )
    parser.add_argument("--part", help="take the part recipe from here")
    parser.add_argument(
        "--sampling", type=int, default=1,
        help="do a full scan every this many sim steps (1 = every step)",
    )
    parser.add_argument(
        "--scan-distance", type=float, default=0.05,
        help=(
            "pairs farther apart than this are not reported (m). This limits the measurement and "
            "is not a physical threshold; increasing it only slows the run"
        ),
    )
    parser.add_argument(
        "--pair-count", type=int, default=12,
        help="how many pairs to list individually in the report",
    )
    parser.add_argument(
        "--setting", action="append", default=[], metavar="a.b.c=value",
        help=(
            "override a single setting from robot.yaml (for the reason filter); may be given "
            "more than once"
        ),
    )
    parser.add_argument(
        "--watched-pair", default="tool <-> part",
        help=(
            "pair to take the vertical profile of; its clearance is the signed position of the "
            "tip relative to the commanded plane"
        ),
    )
    parser.add_argument(
        "--validate-model", action="store_true",
        help=(
            "test kinematics/collision.py against PyBullet (phase 10, step 2). No cycle is run; "
            "the acceptance criterion is zero false clears"
        ),
    )
    parser.add_argument(
        "--model-sample", type=int, default=500,
        help="number of random poses used for validation",
    )
    parser.add_argument(
        "--model-step", type=float, default=0.002,
        help=(
            "segment sampling step for the capsule-box distance (m). Half of it is subtracted "
            "from the result as margin; smaller sharpens the model, larger makes it more "
            "pessimistic"
        ),
    )
    parser.add_argument(
        "--structural-samples", type=int, default=200,
        help="number of random poses used to remove structural pairs",
    )
    parser.add_argument(
        "--seed", type=int,
        default=int(settings.get(settings.load("robot.yaml"), "ik.verification.random_seed")),
        help="random seed of the structural scan (default: the measurement seed in robot.yaml)",
    )
    return parser.parse_args(argv)


if __name__ == "__main__":
    sys.exit(main())
