"""J2 yerçekimi torku — §5'in "yük" satırının ölçüm aracı (Faz 10, adım 1c).

NEDEN VAR. §5'teki yük tablosu (0.00 / 0.09 / 0.20 kg) ölçülerek yazıldı ama
**ölçen araç depoya girmedi**. Kamera braketi URDF'e girince o tablonun
yeniden ölçülmesi gerekti ve elde tekrarlanabilir hiçbir şey yoktu. Ölçümün
kendisi kadar, ölçümü tekrarlayabilmek de sonucun parçasıdır.

--- BİLEŞİK YÜK: İKİ KÜTLE, İKİ AYRI MOMENT KOLU ---

Flanşta iki şey var ve **ağırlık merkezleri farklı yerlerde**:

  kamera braketi   URDF'in uzvu (2026-09-06'dan beri). Alet ekseninden 70 mm
                   RADYAL uzakta; moment kolu bilek açısıyla DÖNER.
  tornavida ucu    URDF'te YOK ve bilinçli olarak yok: alet geometrisi robotun
                   tarifinde bulunmaz (config/tools/*.yaml). Ağırlık merkezi
                   alet ekseni boyunca flanştan boy/2 kadar ileridedir.

Braketin katkısını PyBullet'in ters dinamiği kendiliğinden hesaplar. Aletinki
buraya AÇIK bir nokta kütle terimi olarak eklenir:

    tau_j2 = ((r_yuk - r_j2) x m*g) . j2_ekseni

**Bu terim uydurulmuş değil, SINANIYOR** (`--kendini-sina`): braketin torka
katkısı iki bağımsız yoldan hesaplanır — (a) URDF'te kütlesi varken ve
yokken alınan ters dinamik farkı, (b) yukarıdaki analitik formül braketin
kendi pozunda. İkisi tutmuyorsa aletin terimi de yanlıştır ve araç durur.

--- İKİ PYBULLET TUZAĞI (ikisi de ölçülerek bulundu) ---

1. `changeDynamics` ile kütle değiştirmek, YENİDEN YÜKLEME OLMADAN
   `calculateInverseDynamics`e yansımıyor. Bu yüzden her kütle için taze bir
   istemci ve taze bir URDF kurulur.
2. `setGravity` çağrılmazsa yerçekimi torku SIFIR çıkar — ve sıfır, "yük yok"
   diye okunabilecek kadar makul görünür.

--- DURUŞLAR NEREDEN GELİYOR ---

İki küme, ikisi de kolun fiilen gittiği yerler:

  tarama pozları    config/cell.yaml (her turda gidilir)
  iniş/yaklaşma     plakanın yerleşim zarfı taranır, her yerleşimde modelin
                    HEDEF delikleri alınır; uç yönelimi çevrimin kendi
                    kuralıyla hesaplanır (skills.motion.uc_yonelimi) —
                    ikinci bir kopya yazılsaydı ölçüm bir duruşu, çevrim
                    başkasını kullanırdı ve yaw braketin moment kolunu
                    doğrudan döndürdüğü için fark torka geçerdi.

Kuramsal en kötü duruş AYRICA aranır: görev zarfı kolun en zorlandığı yeri
kullanmak zorunda değildir, tahrik seçimi ise ona göre yapılır.

--- IZGARA SIKLIĞI YAKINSAMAYA GÖRE SEÇİLDİ (2026-09-07) ---

En kötü duruş bir IZGARA taramasıyla aranıyor, yani sonuç ızgaranın
sıklığına bağlı: seyrek ızgara en kötü duruşu ıskalayıp torku olduğundan
KÜÇÜK raporlar. Varsayılan 9'du ve yakınsamamıştı — §5'in kayıtlı sayısını
(2.252 Nm, marj 0.888) üretmiyordu:

    izgara  9 -> 2.2432 Nm   marj 0.892   <- eski varsayilan, YAKINSAMAMIS
    izgara 13 -> 2.2534 Nm   marj 0.888   <- secilen
    izgara 17 -> 2.2512 Nm   marj 0.888
    izgara 21 -> 2.2522 Nm   marj 0.888

13'ten sonra sayı 0.002 Nm'lik bir bantta duruyor (arama bir ızgara
MAKSİMUMU olduğu için tek yönlü yakınsamaz, farklı noktalar örneklenir).
Sonuç bir kalite iyileştirmesi değil: aracı, belgenin ondan üretildiğini
söylediği sayıyla yeniden buluşturuyor. Eski varsayılanla koşan biri
2.2432 görür ve §5'e bakıp "bir şey kaymış" derdi — oysa kayan yalnızca
aramanın çözünürlüğüydü.

Koşumu:
    .venv/bin/python app/measure_torque.py
    .venv/bin/python app/measure_torque.py --bracket-mass-kg 0.04 \\
        --bracket-mass-kg 0.08 --bracket-mass-kg 0.12
    .venv/bin/python app/measure_torque.py --motor-placement ayardan \\
        --motor-placement j3=j2 --motor-placement j3=j2,j4=j2

--- MOTORUN DURDUĞU YER (Faz 12 adım 0a) ---

`--motor-placement` motorları geriye alıp J2'nin ne kazandığını ölçer.
PROJE.md §5 "motorlar mümkün olduğunca tabana yakın, kayış redüksiyonla
sürülür" diyor; model 2026-09-07'ye kadar her motoru kendi ekleminin
merkezine koyuyordu, yani **şartnamenin yasakladığı montajı** ölçüyordu.
Yerleşim URDF'in kendi üreticisinden geçer (config/arm_design.yaml,
design.drive.motor_placement); burada ikinci bir kütle modeli yoktur.
"""

from __future__ import annotations

import argparse
import itertools
import logging
import math
import statistics
import sys
import tempfile
from pathlib import Path
from typing import Any, Optional, Sequence

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import numpy as np  # noqa: E402
import pybullet as pb  # noqa: E402
import pybullet_data  # noqa: E402
from pybullet_utils import bullet_client  # noqa: E402

from common import (  # noqa: E402
    log,  # noqa: E402
    part_model,
    settings,
)
from driver.base import Pose  # noqa: E402
from kinematics import analytic, frames, generate_urdf  # noqa: E402
from skills.motion import tip_orientation  # noqa: E402

_logger = logging.getLogger("app.measure_torque")

# Analitik alet terimi ile PyBullet'in ters dinamiği arasında kabul edilen
# fark. ÖLÇÜLEN büyüklük 1e-16 mertebesinde (aynı fizik, aynı çift duyarlık);
# eşik onun çok üstünde ama fiziksel olarak anlamsız kalacak kadar küçük —
# 1e-9 Nm, ölçülen torkların milyarda biri.
_SELF_TEST_NM = 1e-9


def _build_client(urdf_path: str, cell_cfg: dict[str, Any], robot_cfg: dict[str, Any]):
    """Taze DIRECT istemci + robot. Her kütle için yeniden çağrılır.

    `setGravity` burada, robot yüklendikten SONRA değil önce çağrılıyor;
    sırası önemsiz ama ÇAĞRILMASI şart (dosya başlığı, tuzak 2).
    """
    client = bullet_client.BulletClient(pb.DIRECT)
    client.setAdditionalSearchPath(pybullet_data.getDataPath())
    client.setGravity(*settings.get(cell_cfg, "simulation.gravity_m_s2"))
    base = settings.get(cell_cfg, "cell.robot_base_in_world")
    base_pose = Pose.from_rpy(settings.get(base, "position_m"), settings.get(base, "rpy_rad"))
    robot = client.loadURDF(
        urdf_path,
        basePosition=base_pose.position_m,
        baseOrientation=base_pose.orientation_quat,
        useFixedBase=bool(settings.get(robot_cfg, "robot.urdf.fixed_base")),
    )
    joints = [
        i
        for i in range(client.getNumJoints(robot))
        if client.getJointInfo(robot, i)[2] in (pb.JOINT_REVOLUTE, pb.JOINT_PRISMATIC)
    ]
    return client, robot, joints, base_pose


def _write_urdf(
    design_cfg: dict[str, Any],
    bracket_mass_kg: float,
    folder: Path,
    layout_math: Optional[dict[str, str]] = None,
    label: str = "from_settings",
) -> str:
    """Verilen braket kütlesi ve motor yerleşimiyle URDF üretir.

    Depodaki dosyaya DOKUNMAZ: ölçüm aracı ölçtüğü şeyi değiştirmez,
    `urdf/arm.urdf` yerinde kalır ve taramanın her adımı geçici bir dosyaya
    yazılır. Ayar diskten taze okunuyor, çünkü tarama adımları birbirinin
    sözlüğünü kirletmemeli.
    """
    cfg = settings.load("arm_design.yaml")
    cfg["design"]["camera_bracket"]["mass_kg"] = float(bracket_mass_kg)
    if layout_math:
        cfg["design"]["drive"]["motor_placement"].update(layout_math)
    path = folder / f"arm_bracket_{bracket_mass_kg:.3f}_{label}.urdf"
    path.write_text(generate_urdf.generate(cfg), encoding="utf-8")
    return str(path)


def _parse_placement(text: str) -> tuple[str, dict[str, str]]:
    """"j3=j2,j4=j2" -> (etiket, {"j3": "j2", "j4": "j2"}).

    Etiket dosya adında ve log satırında kullanılır; ham metnin kendisidir,
    çünkü raporu okuyan kişi hangi yerleşimin ölçüldüğünü tahmin etmemeli.
    Doğrulama BURADA YAPILMAZ: eklem adlarının geçerliliğini urdf_uret
    zaten sınıyor ve kural iki yerde durursa ayrışır.
    """
    if text.strip() in ("", "from_settings"):
        return ("from_settings", {})
    layout_math: dict[str, str] = {}
    for part in text.split(","):
        if "=" not in part:
            raise ValueError(f"motor placement must be written as 'driven=seated': {part!r}")
        driven, seated = (p.strip() for p in part.split("=", 1))
        layout_math[driven] = seated
    return (text.strip().replace(",", "_").replace("=", "-"), layout_math)


def _j2_torque_nm(client, robot, joints: Sequence[int], angles: Sequence[float]) -> float:
    """Duruşu tutmak için J2'nin vermesi gereken tork (yalnız yerçekimi).

    Hız ve ivme sıfır verilir: aranan şey statik yerçekimi torkudur, dinamik
    değil. §5'in tablosu da öyle ölçülmüştü.
    """
    zero = [0.0] * len(joints)
    torque = client.calculateInverseDynamics(robot, list(map(float, angles)), zero, zero)
    return float(torque[1])


def _point_mass_torque_nm(
    mass_kg: float,
    position_in_world: Sequence[float],
    j2_center_in_world: Sequence[float],
    j2_axis_in_world: Sequence[float],
    gravity_m_s2: Sequence[float],
) -> float:
    """Bir nokta kütlenin J2 eksenine uyguladığı yerçekimi torku.

    İşaret PyBullet'in ters dinamiğiyle AYNI yöndedir: ikisi de "bu duruşu
    tutmak için gereken eklem torku"dur, yükün uyguladığı tork değil — bu
    yüzden formülde eksi vardır.
    """
    arm = np.asarray(position_in_world, dtype=float) - np.asarray(j2_center_in_world, dtype=float)
    effort = float(mass_kg) * np.asarray(gravity_m_s2, dtype=float)
    return -float(np.dot(np.cross(arm, effort), np.asarray(j2_axis_in_world, dtype=float)))


def _j2_axis(
    geom: analytic.ArmGeometry, base_pose: Pose, q1: float
) -> tuple[np.ndarray, np.ndarray]:
    """J2 ekseninin dünya çerçevesindeki merkezi ve birim yönü.

    J2, kaide sütununun tepesindedir ve ekseni j1 ile döner (URDF: eksen
    [0, 1, 0], ebeveyn link_1).
    """
    center_in_base = np.array([0.0, 0.0, geom.pedestal_m])
    center = np.asarray(frames.transform_point(base_pose, center_in_base), dtype=float)
    axis_in_base = np.array([-math.sin(q1), math.cos(q1), 0.0])
    axis = np.asarray(frames.transform_direction(base_pose, axis_in_base), dtype=float)
    return center, axis


class TorqueMeter:
    """Tek bir braket kütlesi için kurulmuş ölçüm düzeneği."""

    def __init__(
        self,
        urdf_path: str,
        robot_cfg: dict[str, Any],
        cell_cfg: dict[str, Any],
        design_cfg: dict[str, Any],
        tool_mass_kg: float,
        tool_com_in_flange: Optional[Pose],
        extra_load_kg: float,
    ) -> None:
        self._client, self._robot, self._joints, self._base = _build_client(
            urdf_path, cell_cfg, robot_cfg
        )
        self._geom = analytic.ArmGeometry.from_settings(design_cfg)
        self._gravity = settings.get(cell_cfg, "simulation.gravity_m_s2")
        self._tool_mass_kg = tool_mass_kg
        self._tool_com = tool_com_in_flange
        self._extra_load_kg = extra_load_kg

    def force_ceiling_nm(self, joint_name: str) -> float:
        """URDF'in o eklem için yazdığı ham `effort` (ayar payı UYGULANMADAN).

        `getJointInfo[10]` URDF'teki değeri birebir döndürür; sürücünün
        `force_margin_ratio` ile daralttığı sayı çağıranın işidir.
        """
        for idx in self._joints:
            if self._client.getJointInfo(self._robot, idx)[1].decode() == joint_name:
                return float(self._client.getJointInfo(self._robot, idx)[10])
        raise KeyError(f"no revolute joint named {joint_name!r} in the URDF")

    def disconnect(self) -> None:
        self._client.disconnect()

    def torque_nm(self, angles: Sequence[float]) -> float:
        """Kolun + braketin (URDF'ten) + aletin (analitik) toplam J2 torku."""
        total = _j2_torque_nm(self._client, self._robot, self._joints, angles)
        load_height = self._tool_mass_kg + self._extra_load_kg
        if load_height <= 0.0 or self._tool_com is None:
            return total

        flange_in_base = analytic.forward(self._geom, angles)
        flange_in_world = frames.collides(self._base, flange_in_base)
        com = frames.collides(flange_in_world, self._tool_com)
        center, axis = self._j2_axis(angles[0])
        return total + _point_mass_torque_nm(
            load_height, com.position_m, center, axis, self._gravity
        )

    def _j2_axis(self, q1: float) -> tuple[np.ndarray, np.ndarray]:
        return _j2_axis(self._geom, self._base, q1)

    def bracket_contribution_nm(self, angles: Sequence[float]) -> float:
        """Yalnız URDF'ten gelen braket katkısı — kendini sınama için."""
        return _j2_torque_nm(self._client, self._robot, self._joints, angles)

    def bracket_pose_in_world(self, angles: Sequence[float], radius_m: float) -> Pose:
        flange_in_world = frames.collides(self._base, analytic.forward(self._geom, angles))
        return frames.collides(
            flange_in_world, Pose.from_rpy([radius_m, 0.0, 0.0], [0.0, 0.0, 0.0])
        )

    def analytic_point_torque_nm(
        self, angles: Sequence[float], mass_kg: float, pose: Pose
    ) -> float:
        center, axis = self._j2_axis(angles[0])
        return _point_mass_torque_nm(mass_kg, pose.position_m, center, axis, self._gravity)


# --- duruşlar -------------------------------------------------------------


def task_configurations(
    arm,
    cell_cfg: dict[str, Any],
    part_cfg: dict[str, Any],
    scenario_cfg: dict[str, Any],
    grid: int,
) -> list[tuple[str, tuple[float, ...]]]:
    """Kolun görevde fiilen aldığı duruşlar.

    İki küme: tarama pozları (her turda gidilir) ve iniş/yaklaşma pozları
    (plakanın yerleşim zarfı taranır, her yerleşimde modelin HEDEF delikleri).

    IK sürücüden istenir, elle çözülmez: sürücü eklem limitlerini
    `position_margin_ratio` ile daraltıyor ve TCP -> flanş dönüşümünü yapıyor.
    Burada ikinci bir çözücü kurmak, ölçümün çevrimin gitmediği duruşları
    ölçmesi demek olurdu.

    Çözülemeyen hedefler ATLANIR ve sayılır: zarfın köşeleri kolun erişiminin
    dışında olabilir ve bu bir hata değildir (PROJE.md §3, çözümsüz bölge).
    """
    configurations: list[tuple[str, tuple[float, ...]]] = []

    for pose_record in settings.get(cell_cfg, "scan.poses"):
        target = Pose.from_rpy(
            settings.get(pose_record, "position_m"), settings.get(pose_record, "rpy_rad")
        )
        try:
            configurations.append(
                (
                    f"scan:{settings.get(pose_record, 'name')}",
                    tuple(arm.inverse_kinematics(target)),
                )
            )
        except Exception:  # noqa: BLE001 - cozumsuz poz olcumu durdurmaz
            log.warning(_logger, "scan_pose_not_solved", pose=settings.get(pose_record, "name"))

    model = part_model.load(part_cfg)
    touch_cfg = _touch_setting(scenario_cfg)
    approach_m = float(settings.get(touch_cfg, "approach_height_m"))
    descent_m = float(settings.get(touch_cfg, "descent_depth_m"))
    surface_z = float(settings.get(cell_cfg, "cell.work_surface_height_m"))
    base_record = settings.get(cell_cfg, "cell.robot_base_in_world")
    base = Pose.from_rpy(
        settings.get(base_record, "position_m"), settings.get(base_record, "rpy_rad")
    )

    layout_math = settings.get(part_cfg, "simulation.placement.random")
    x_range = [float(v) for v in settings.get(layout_math, "x_range_m")]
    y_range = [float(v) for v in settings.get(layout_math, "y_range_m")]
    yaw_range = [float(v) for v in settings.get(part_cfg, "part.orientation_prior.yaw_range_rad")]

    unsolved = 0
    for x, y, yaw in itertools.product(
        np.linspace(x_range[0], x_range[1], grid),
        np.linspace(y_range[0], y_range[1], grid),
        np.linspace(yaw_range[0], yaw_range[1], grid),
    ):
        for hole in model.target_holes():
            dx, dy = hole.center_xy_in_part_m
            target_in_world = Pose.from_rpy(
                [
                    float(x) + dx * math.cos(yaw) - dy * math.sin(yaw),
                    float(y) + dx * math.sin(yaw) + dy * math.cos(yaw),
                    surface_z - descent_m,
                ],
                [math.pi, 0.0, 0.0],
            )
            aligned = tip_orientation(target_in_world, base, touch_cfg)
            for label, dz in (("descent", 0.0), ("approach", approach_m)):
                target = frames.express_in_frame(
                    Pose(
                        position_m=(
                            aligned.position_m[0],
                            aligned.position_m[1],
                            aligned.position_m[2] + dz,
                        ),
                        orientation_quat=aligned.orientation_quat,
                    ),
                    base,
                )
                try:
                    configurations.append((label, tuple(arm.inverse_kinematics(target))))
                except Exception:  # noqa: BLE001
                    unsolved += 1

    log.event(
        _logger, "task_poses_collected",
        configuration=len(configurations), unsolved=unsolved, grid=grid,
    )
    return configurations


def _touch_setting(scenario_cfg: dict[str, Any]) -> dict[str, Any]:
    """Senaryodaki `dokun` yeteneğinin ayarı — elle yazılmaz, tariften okunur."""
    for step in settings.get(scenario_cfg, "scenario.steps"):
        at_each_target = settings.if_present(step, "at_each_target")
        if at_each_target is not None and str(settings.get(at_each_target, "skill")) == "touch":
            return at_each_target
    raise SystemExit((
        "the scenario has no 'touch' step; the torque measurement cannot build the task poses"
    ))


def theoretical_worst(
    meter: TorqueMeter, limits: Sequence[tuple[float, float]], grid: int
) -> tuple[float, tuple[float, ...]]:
    """Eklem limitleri içinde J2'yi en çok zorlayan duruş — aranır, varsayılmaz.

    "Kol tam yatay" bir SEZGİDİR ve kamera braketiyle birlikte artık yetmez:
    braketin 70 mm'lik kolu bilek açısıyla döndüğü için en kötü duruş bileğin
    de nerede olduğuna bağlıdır. Bu yüzden bütün eklemler taranır.

    j1 taranmaz ve bu bir varsayım değil: yerçekimi z eksenindedir ve J2
    ekseni j1 ile birlikte döner, yani tork j1'den bağımsızdır. `main`
    bunu ölçerek doğrular (j1_etkisi_nm).
    """
    grids = [
        np.linspace(lower, upper, grid) for lower, upper in limits[1:]
    ]
    largest = -math.inf
    worst: tuple[float, ...] = ()
    for combination in itertools.product(*grids):
        angles = (0.0,) + tuple(float(a) for a in combination)
        torque = abs(meter.torque_nm(angles))
        if torque > largest:
            largest, worst = torque, angles
    return largest, worst


# --- koşum ----------------------------------------------------------------


def _self_test(
    design_cfg: dict[str, Any],
    robot_cfg: dict[str, Any],
    cell_cfg: dict[str, Any],
    folder: Path,
    configurations: Sequence[tuple[str, tuple[float, ...]]],
) -> None:
    """Analitik nokta kütle terimini PyBullet'e karşı sınar.

    Braketin katkısı iki bağımsız yoldan hesaplanır: (a) URDF'te kütlesi
    varken ve yokken alınan ters dinamik FARKI, (b) aletin torkunu hesaplayan
    formül, braketin kendi pozunda. Tutmuyorsa aletin terimi de yanlıştır —
    ve alet URDF'te olmadığı için o yanlışlık başka hiçbir yerde görünmezdi.
    """
    bracket = settings.get(design_cfg, "design.camera_bracket")
    mass = float(settings.get(bracket, "mass_kg"))
    radius = float(settings.get(bracket, "lateral_radius_m"))
    if mass <= 0.0:
        log.warning(_logger, "self_check_skipped", reason="bracket_mass_zero")
        return

    loaded_value = TorqueMeter(
        _write_urdf(design_cfg, mass, folder), robot_cfg, cell_cfg, design_cfg, 0.0, None, 0.0
    )
    empty = TorqueMeter(
        _write_urdf(design_cfg, 0.0, folder), robot_cfg, cell_cfg, design_cfg, 0.0, None, 0.0
    )
    try:
        max_difference = 0.0
        for _, angles in configurations[: min(len(configurations), 50)]:
            pybullet_difference = loaded_value.bracket_contribution_nm(
                angles
            ) - empty.bracket_contribution_nm(angles)
            analytic_term = loaded_value.analytic_point_torque_nm(
                angles, mass, loaded_value.bracket_pose_in_world(angles, radius)
            )
            max_difference = max(max_difference, abs(pybullet_difference - analytic_term))
        log.event(
            _logger, "self_check",
            max_difference_nm=f"{max_difference:.3e}", limit_nm=f"{_SELF_TEST_NM:.0e}",
            sample=min(len(configurations), 50),
        )
        if max_difference > _SELF_TEST_NM:
            raise SystemExit(
                f"the analytic point-mass term does not agree with PyBullet: {max_difference:.3e} "
                f"Nm > {_SELF_TEST_NM:.0e}. The "
                "torque contribution of the tool cannot be trusted; measurement stopped."
            )
    finally:
        loaded_value.disconnect()
        empty.disconnect()


def main(argv: Optional[list[str]] = None) -> int:
    options = _read_options(argv)

    robot_cfg = settings.load("robot.yaml")
    cell_cfg = settings.load("cell.yaml")
    design_cfg = settings.load(str(settings.get(robot_cfg, "robot.design_file")))
    scenario_cfg = settings.load(options.scenario)
    part_cfg = settings.load(str(settings.get(cell_cfg, "cell.part.definition_file")))
    log.setup(settings.get(cell_cfg, "log"))

    cell_cfg["simulation"]["gui"] = False
    cell_cfg["simulation"]["real_time"] = False

    from common import factory  # noqa: PLC0415 - PyBullet'i erken yuklememek icin

    arm = factory.make_robot_driver(robot_cfg, cell_cfg)
    arm.connect()
    try:
        configurations = task_configurations(arm, cell_cfg, part_cfg, scenario_cfg, options.grid)
        limits = arm.joint_limits_rad()
    finally:
        arm.disconnect()

    if not configurations:
        log.error(_logger, "measurement_not_possible", reason="no_task_pose_solved")
        return 1

    tool_mass, tool_com = _tool_load(cell_cfg)
    force_margin_ratio = float(settings.get(robot_cfg, "limits.force_margin_ratio"))

    with tempfile.TemporaryDirectory(prefix="torque_measurement_") as temporary:
        folder = Path(temporary)
        _self_test(design_cfg, robot_cfg, cell_cfg, folder, configurations)

        placements = [_parse_placement(y) for y in options.motor_placement]
        for bracket_kg, (label, layout_math) in itertools.product(
            options.bracket_mass_kg, placements
        ):
            urdf_path = _write_urdf(design_cfg, bracket_kg, folder, layout_math, label)
            meter = TorqueMeter(
                urdf_path, robot_cfg, cell_cfg, design_cfg,
                tool_mass, tool_com, options.extra_load_kg,
            )
            # TAVAN URDF'TEN OKUNUYOR, AYARDAN DEGIL (2026-09-07). Tahrik artik
            # eklem basina TURETILIYOR (kinematics/generate_urdf._tahrik_limitleri),
            # yani "tasarim.tahrik.azami_kuvvet_nm" diye tek bir sayi yok.
            # URDF'ten okumak ayrica dogru olani: olculen kol, URDF'ten kurulan
            # koldur — app/measure_dynamic_torque.py da tavani oradan turetiyor.
            # "j2" burada sabit cunku ARACIN TAMAMI J2'ye ozeldir
            # (_j2_torku_nm, _j2_ekseni); baska eklem secenegi vermek,
            # olcmedigi bir eklemin tavanini raporlamak olurdu.
            ceiling_nm = meter.force_ceiling_nm("j2") * force_margin_ratio
            try:
                torques = [abs(meter.torque_nm(angles)) for _, angles in configurations]
                worst_nm, worst_configuration = theoretical_worst(
                    meter, limits, options.worst_grid
                )
                j1_effect = _j1_effect_nm(meter, configurations[0][1])
                log.event(
                    _logger, "j2_torque",
                    bracket_kg=bracket_kg,
                    motor_placement=label,
                    tool_kg=tool_mass,
                    extra_load_kg=options.extra_load_kg,
                    task_max_nm=round(max(torques), 4),
                    task_mean_nm=round(statistics.mean(torques), 4),
                    theoretical_worst_nm=round(worst_nm, 4),
                    ceiling_nm=round(ceiling_nm, 4),
                    task_margin=round(ceiling_nm / max(torques), 3) if max(torques) else None,
                    theoretical_margin=round(ceiling_nm / worst_nm, 3) if worst_nm else None,
                    worst_configuration_rad=[round(a, 4) for a in worst_configuration],
                    j1_effect_nm=f"{j1_effect:.3e}",
                    configuration=len(configurations),
                )
            finally:
                meter.disconnect()
    return 0


def _tool_load(cell_cfg: dict[str, Any]) -> tuple[float, Optional[Pose]]:
    """Aletin kütlesi ve FLANŞ çerçevesindeki ağırlık merkezi.

    Ağırlık merkezi silindirin ortasıdır (flanştan `boy_m/2` ileride), TCP
    değil: TCP ucun UCUDUR ve oraya kütle koymak moment kolunu iki katına
    çıkarırdı. Bu ayrım §5'in eski sayısında kontrol edilmeli.
    """
    tool_path = settings.if_present(cell_cfg, "tool.definition_file")
    if tool_path is None:
        return 0.0, None
    tool_cfg = settings.load(str(tool_path))
    mass = float(settings.if_present(tool_cfg, "tool.mass_kg", 0.0) or 0.0)
    collision = settings.if_present(tool_cfg, "tool.collision")
    if mass <= 0.0 or collision is None:
        return mass, None
    length = float(settings.get(collision, "length_m"))
    return mass, Pose.from_rpy([0.0, 0.0, length / 2.0], [0.0, 0.0, 0.0])


def _j1_effect_nm(meter: TorqueMeter, angles: Sequence[float]) -> float:
    """j1 döndürülünce J2 torku değişiyor mu — ÖLÇÜLÜR, varsayılmaz.

    Kuramsal en kötü araması j1'i taramıyor; gerekçesi "yerçekimi z'de, J2
    ekseni j1 ile döner, tork j1'den bağımsız". Bu doğru ama kanıtı burada
    duruyor: aynı duruş üç farklı j1'de ölçülür, fark raporlanır.
    """
    values = []
    for q1 in (-1.0, 0.0, 1.0):
        values.append(meter.torque_nm((q1,) + tuple(angles[1:])))
    return max(values) - min(values)


def _read_options(argv: Optional[list[str]]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="J2 gravity torque; measures the load line of §5"
    )
    parser.add_argument(
        "--bracket-mass-kg", type=float, action="append",
        help=(
            "bracket masses to sweep; may be given more than once (default: the value in "
            "config/arm_design.yaml)"
        ),
    )
    parser.add_argument(
        "--extra-load-kg", type=float, default=0.0,
        help="extra load carried on the flange (on top of the tool)",
    )
    parser.add_argument(
        "--motor-placement", action="append",
        help=(
            "motor placements to sweep, as 'j3=j2,j4=j2'; may be given more than once. "
            "'from_settings' uses the configured value (default)"
        ),
    )
    parser.add_argument(
        "--scenario", default="scenarios/hole_tour.yaml",
        help="scenario recipe the task poses are derived from",
    )
    parser.add_argument(
        "--grid", type=int, default=3,
        help="number of steps the plate placement envelope is split into (same for x, y and yaw)",
    )
    parser.add_argument(
        "--worst-grid", type=int, default=13,
        help="steps per joint in the search for the theoretical worst pose",
    )
    options = parser.parse_args(argv)
    if not options.motor_placement:
        options.motor_placement = ["from_settings"]
    if not options.bracket_mass_kg:
        design = settings.load("arm_design.yaml")
        options.bracket_mass_kg = [
            float(settings.get(design, "design.camera_bracket.mass_kg"))
        ]
    return options


if __name__ == "__main__":
    sys.exit(main())
