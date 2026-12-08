"""RobotDriver arayüzünün PyBullet uygulaması.

Bu sınıfı üst katmanlar doğrudan tanımaz; common.factory üzerinden alınır.
Simülatöre özgü hiçbir kavram (adım sayısı, gövde kimliği) arayüze sızmaz.

Sim adımı, durum_al() ve bitti_mi() çağrıldığında sürücünün kendi içinde
ilerletilir. Böylece uygulama katmanı "simülasyonu bir adım ilerlet" gibi
yalnız simülasyonda anlamı olan bir metot çağırmak zorunda kalmaz.
"""

from __future__ import annotations

import logging
import math
import time
from typing import Any, Sequence

import pybullet as pb
import pybullet_data
from pybullet_utils import bullet_client

from common import log, settings
from driver import base as driver_base
from driver.base import (
    DriverError,
    IKUnsolvable,
    LimitViolation,
    Pose,
    RobotDriver,
    RobotState,
    StatusCode,
)
from kinematics import analytic, frames

_logger = logging.getLogger(__name__)

# URDF kaynak adları -> çözümleme biçimi. Ayar değeri değil, isim tablosudur.
_SOURCE_PYBULLET_DATA = "pybullet_data"
_SOURCE_REPO = "repo"


class PyBulletDriver(RobotDriver):
    """Kolun simülasyondaki uygulaması.

    Kurucu ayrıştırılmış ayar sözlüklerini alır (dosya yolu değil) — böylece
    testler ayarları bellekte değiştirip sürücüyü kurabilir.
    """

    def __init__(self, robot_cfg: dict[str, Any], cell_cfg: dict[str, Any]) -> None:
        self._robot_cfg = robot_cfg
        self._cell_cfg = cell_cfg

        self._client: bullet_client.BulletClient | None = None
        self._robot_id: int | None = None

        # Kinematik ikizi: yalnız FK/IK hesabı için tutulan, görüntülenmeyen
        # ikinci bir simülasyon. Hesap yapmak için kolu geçici olarak çözüm
        # duruşuna ışınlamak gerekiyor; bu canlı sahnede yapılırsa fizik
        # bozulur ve GUI'de kol titrer. İkiz sayesinde canlı sahneye hiç
        # dokunulmaz.
        self._kinematic_client: bullet_client.BulletClient | None = None
        self._kinematic_robot: int | None = None
        self._joint_indices: list[int] = []
        self._joint_names: list[str] = []
        self._joint_is_revolute: list[bool] = []
        self._tip_link_index: int = -1

        # Limitler bağlanırken URDF'ten okunup ayar dosyasıyla daraltılır.
        self._lower_limits_rad: list[float] = []
        self._upper_limits_rad: list[float] = []
        self._max_speeds_rad_s: list[float] = []
        self._max_forces: list[float] = []
        self._box_ids: dict[str, int] = {}

        self._state = StatusCode.OFF
        self._sim_time_s = 0.0
        self._sim_step_s = float(settings.get(cell_cfg, "simulation.sim_step_s"))
        self._real_time = bool(settings.get(cell_cfg, "simulation.real_time"))
        self._last_wall_clock_s: float | None = None

        # Aktif hareket komutunun durumu.
        self._target_joint_angles_rad: list[float] | None = None
        self._target_pose_in_robot_base: Pose | None = None

        # Kartezyen yol: dogrusal_git'in ürettiği ara noktalar ve yolun
        # zamana bağlı ilerleyişi. Yol, yoklama sıklığından bağımsız olarak
        # sim zamanına göre tüketilir; böylece kamera yavaş çizse de hareket
        # aynı sürede tamamlanır.
        self._path: list[Pose] = []
        self._path_index = 0
        self._path_start_s = 0.0
        self._path_speed_m_s = 0.0
        # Yolun son ara noktası için bulunan çözüm; bir sonrakinin tohumu.
        self._path_last_solution: list[float] | None = None
        self._command_start_s: float = 0.0
        self._is_moving = False
        self._speed_scale = float(settings.get(robot_cfg, "motion.default_speed_scale"))

        self._tip_offset = self._offset_from_settings()
        self._arm_geometry = self._geometry_from_settings(robot_cfg)

    # --- yaşam döngüsü ---------------------------------------------------

    def connect(self) -> None:
        if self._client is not None:
            return

        # Bağlantı KAYDEDİLİYOR (driver/base.py): gerçek hücrede tek kol var
        # ve simülasyon bunu gizliyor -- her BulletClient kendi evrenini
        # açtığı için iki sürücü de sorunsuz çalışıyor.
        #
        # Kayıt, istemci açılmadan ÖNCE: katı kipte yükselteceği için, hiç
        # açılmamış bir istemciyi kapatma sorunu doğmasın.
        driver_base.register_connection(
            self,
            "sim/pybullet",
            strict=bool(settings.if_present(self._cell_cfg, "cell.single_arm_connection", False)),
        )

        gui = bool(settings.get(self._cell_cfg, "simulation.gui"))
        self._client = bullet_client.BulletClient(pb.GUI if gui else pb.DIRECT)
        self._client.setAdditionalSearchPath(pybullet_data.getDataPath())
        self._client.setGravity(*settings.get(self._cell_cfg, "simulation.gravity_m_s2"))
        self._client.setTimeStep(self._sim_step_s)
        if gui:
            self._set_gui_view()

        self._build_scene()
        self._load_robot()
        self._filter_bolted_contacts()
        self._build_kinematic_twin()
        self._read_limits()
        self._go_to_start_configuration()

        self._sim_time_s = 0.0
        self._last_wall_clock_s = None
        self._state = StatusCode.READY
        log.event(
            _logger,
            "surucu_baglandi",
            application="pybullet",
            gui=gui,
            joint_count=len(self._joint_indices),
        )

    def disconnect(self) -> None:
        if self._client is None:
            # Kayıt yine de düşürülüyor: `baglan()` katı kipte istemci
            # açmadan yükselebilir ve o yolda kayıt hiç kurulmamış olur,
            # ama çağıranın `kes()` demesi sözleşme gereği hatasızdır.
            driver_base.release_connection(self)
            return
        self._client.disconnect()
        self._client = None
        self._robot_id = None
        if self._kinematic_client is not None:
            self._kinematic_client.disconnect()
            self._kinematic_client = None
            self._kinematic_robot = None
        self._is_moving = False
        self._state = StatusCode.OFF
        driver_base.release_connection(self)
        log.event(_logger, "surucu_kesildi", application="pybullet")

    # --- durum -----------------------------------------------------------

    def get_state(self) -> RobotState:
        self._advance()
        angles, speeds = self._joint_states()
        return RobotState(
            joint_angles_rad=angles,
            joint_velocities_rad_s=speeds,
            tip_pose_in_robot_base=self._tip_pose(),
            flange_pose_in_robot_base=self._flange_pose(),
            state=self._state,
            timestamp_s=self._sim_time_s,
        )

    # --- hareket ---------------------------------------------------------

    def move_joints(
        self,
        target_joint_angles_rad: Sequence[float],
        speed_scale: float | None = None,
    ) -> None:
        self._check_connection()
        target = [float(angle) for angle in target_joint_angles_rad]
        if len(target) != len(self._joint_indices):
            self._state = StatusCode.ERROR
            raise DriverError(
                f"eklem sayisi uyusmuyor: beklenen"
                f" {len(self._joint_indices)}, gelen {len(target)}"
            )
        self._check_limits(target)

        self._reset_path()
        self._target_pose_in_robot_base = None
        self._apply_joint_target(target, speed_scale)
        log.event(_logger, "eklem_git", target_rad=target)

    def move_to_pose(
        self,
        target_pose_in_robot_base: Pose,
        speed_scale: float | None = None,
    ) -> None:
        self._check_connection()
        target_joint = self._inverse_kinematics(target_pose_in_robot_base)

        self._reset_path()
        self._target_pose_in_robot_base = target_pose_in_robot_base
        self._apply_joint_target(target_joint, speed_scale)
        log.event(
            _logger,
            "poz_git",
            position_m=target_pose_in_robot_base.position_m,
        )

    def move_linear(
        self,
        target_pose_in_robot_base: Pose,
        speed_scale: float | None = None,
    ) -> None:
        self._check_connection()
        start = self._tip_pose()
        path = self._sample_along_line(start, target_pose_in_robot_base)

        # İlk ara nokta hemen komutlanır; kalanlar sim zamanı ilerledikçe
        # _yolu_ilerlet() tarafından sırayla verilir.
        first_target_joint = self._inverse_kinematics(path[0])
        self._path = path
        self._path_index = 0
        self._path_last_solution = first_target_joint
        self._path_start_s = self._sim_time_s
        self._path_speed_m_s = float(
            settings.get(self._robot_cfg, "motion.linear_speed_m_s")
        ) * self._resolve_speed_scale(speed_scale)
        self._target_pose_in_robot_base = target_pose_in_robot_base
        self._apply_joint_target(first_target_joint, speed_scale)
        log.event(
            _logger,
            "dogrusal_git",
            position_m=target_pose_in_robot_base.position_m,
            waypoint_count=len(path),
            path_speed_m_s=self._path_speed_m_s,
        )

    def stop(self) -> None:
        self._check_connection()
        angles, _ = self._joint_states()
        self._reset_path()
        self._target_pose_in_robot_base = None
        self._target_joint_angles_rad = list(angles)
        self._send_motor_target(list(angles), self._resolve_speed_scale(None))
        self._is_moving = False
        if self._state is StatusCode.RUNNING:
            self._state = StatusCode.READY
        log.event(_logger, "dur", joint_rad=list(angles))

    def is_done(self) -> bool:
        """Sözleşme için driver.base.RobotDriver.bitti_mi docstring'ine bakınız."""
        self._advance()
        if not self._is_moving:
            return True

        if self._timed_out():
            self._finish_motion(StatusCode.ERROR)
            log.error(
                _logger,
                "hareket_zaman_asimi",
                elapsed_s=self._sim_time_s - self._command_start_s,
            )
            return True

        # Kartezyen yol henüz tüketilmediyse hareket sürüyor demektir.
        if self._path and self._path_index < len(self._path) - 1:
            return False

        if not self._at_target():
            return False

        self._finish_motion(StatusCode.READY)
        return True

    # --- uç elemanı ------------------------------------------------------

    def set_tip_offset(self, offset_pose_in_flange_frame: Pose) -> None:
        self._tip_offset = offset_pose_in_flange_frame
        log.event(
            _logger,
            "uc_ofseti_ayarlandi",
            position_m=offset_pose_in_flange_frame.position_m,
        )

    # --- kinematik hesap -------------------------------------------------
    #
    # Hiçbiri kolu hareket ettirmez ve durum değiştirmez. Hesap kinematik
    # ikiz üzerinde yapılır; canlı sahnedeki kol yerinden oynamaz.

    def forward_kinematics(self, joint_angles_rad: Sequence[float]) -> Pose:
        self._check_connection()
        angles = [float(angle) for angle in joint_angles_rad]
        if len(angles) != len(self._joint_indices):
            raise DriverError(
                f"eklem sayisi uyusmuyor: beklenen {len(self._joint_indices)}, "
                f"gelen {len(angles)}"
            )
        assert self._kinematic_client is not None
        self._sync_twin(angles)
        state = self._kinematic_client.getLinkState(
            self._kinematic_robot, self._tip_link_index, computeForwardKinematics=True
        )
        flange_in_world = Pose(position_m=tuple(state[4]), orientation_quat=tuple(state[5]))
        return self._world_to_base(self._add_offset(flange_in_world))

    def inverse_kinematics(
        self,
        target_pose_in_robot_base: Pose,
        seed_angles_rad: Sequence[float] | None = None,
    ) -> tuple[float, ...]:
        self._check_connection()
        solution = self._inverse_kinematics(
            target_pose_in_robot_base,
            seed_angles=seed_angles_rad,
            motion_attempt=False,
        )
        return tuple(solution)

    def joint_limits_rad(self) -> tuple[tuple[float, float], ...]:
        self._check_connection()
        return tuple(zip(self._lower_limits_rad, self._upper_limits_rad))

    # --- simülasyona özgü, arayüz dışı -----------------------------------

    def client(self) -> bullet_client.BulletClient:
        """Aynı simülasyonu paylaşan diğer sim bileşenleri (kamera) içindir.

        Uygulama katmanı bu metodu çağırmaz; yalnızca sim/ içindeki sınıflar
        ve fabrika kullanır.
        """
        self._check_connection()
        assert self._client is not None
        return self._client

    # --- kurulum yardımcıları -------------------------------------------

    def _build_scene(self) -> None:
        assert self._client is not None
        self._client.loadURDF(
            self._resolve_urdf_path(
                settings.get(self._cell_cfg, "cell.ground.source"),
                settings.get(self._cell_cfg, "cell.ground.path"),
            )
        )

        for box in settings.if_present(self._cell_cfg, "cell.boxes", []):
            half_size = [dimension / 2.0 for dimension in settings.get(box, "size_m")]
            pose = self._pose_from_settings(settings.get(box, "pose_in_world"))
            collision = self._client.createCollisionShape(pb.GEOM_BOX, halfExtents=half_size)
            visual = self._client.createVisualShape(
                pb.GEOM_BOX,
                halfExtents=half_size,
                rgbaColor=settings.get(box, "color_rgba"),
            )
            self._box_ids[str(settings.get(box, "name"))] = self._client.createMultiBody(
                baseMass=0.0,  # sabit mobilya
                baseCollisionShapeIndex=collision,
                baseVisualShapeIndex=visual,
                basePosition=pose.position_m,
                baseOrientation=pose.orientation_quat,
            )

    def _filter_bolted_contacts(self) -> None:
        """Robotun CIVATALI olduğu mobilyayla arasındaki teması kapatır.

        NEDEN — ölçülerek bulundu (2026-09-06, Faz 10 adım 1c) ve bulunana
        kadar bambaşka bir şey sanıldı:

        Kaide sütunu (silindir) çalışma yüzeyine tam oturur, ama PyBullet
        URDF silindirlerine 1 mm marj koyuyor (PROJE.md §3, ölçüldü). Sonuç,
        robotun cıvatalandığı masaya SÜREKLİ 1 mm gömülü durmasıdır. Temasın
        kuvveti sıfır görünür, `getContactPoints` onu zararsız gösterir —
        ama kalıcı temas kısıtı, motor kısıtlarıyla aynı çözücüde çözülür ve
        çözücünün artığını büyütür. Artık, flanştaki YÜKLE ÖLÇEKLENİR.

        Ölçüm (aynı hedef, aynı kazanç, kamera braketi takılı):
            masa sahnede, süzgeç yok    -> j4 hedefin 71.87 mrad gerisinde,
                                           uçta 5.2-9.7 mm, varış hiç olmuyor
            table <-> link_1 süzüldü     -> 0.00 mrad, 0.000 mm
            masa sahnede değil          -> 0.000 mm
        Yani "kol kamerasını taşıyamıyor" görüntüsü tork ya da servo
        yetersizliği DEĞİLDİ: hiçbir eklem doymuyordu (en yüksek %52.5),
        kazancı ve süreyi artırmak da düzeltmiyordu.

        FİZİKSEL GEREKÇE: cıvatalı bağlantı bir temas çifti değildir. Gerçek
        hücrede kaide plakası masaya cıvatalanır; orada sürtünen, çarpan,
        ayrılan bir yüzey yoktur. Temas modellemek fazladan gerçekçilik değil,
        YANLIŞ modelleme.

        HANGİ UZUVLARIN SÜZÜLECEĞİ ELLE YAZILMAZ, ÖLÇÜLÜR: başlangıç
        duruşunda montaj kutusuna değen uzuvlar taranır. Kol tasarımı
        değişirse (başka kaide, başka yükseklik) liste kendiliğinden değişir
        ve loga yazılır — sessizce yanlış uzuv süzülmez.
        """
        assert self._client is not None
        box_name = settings.if_present(
            self._cell_cfg, "cell.robot_base_in_world.mounted_on_box"
        )
        if box_name is None:
            return
        box = self._box_ids.get(str(box_name))
        if box is None:
            raise DriverError(
                f"robotun monte edildigi kutu sahnede yok: {box_name}. "
                "cell.boxes icindeki bir ad olmali."
            )

        rejected: list[str] = []
        for idx in range(-1, self._client.getNumJoints(self._robot_id)):
            if not self._client.getClosestPoints(
                self._robot_id, box, 0.0, linkIndexA=idx
            ):
                continue
            self._client.setCollisionFilterPair(
                self._robot_id, box, idx, -1, 0
            )
            rejected.append(self._link_name(idx))

        log.event(
            _logger, "civatali_temas_elendi", box=str(box_name), link=rejected
        )

    def _link_name(self, idx: int) -> str:
        assert self._client is not None
        if idx < 0:
            return self._client.getBodyInfo(self._robot_id)[0].decode()
        return self._client.getJointInfo(self._robot_id, idx)[12].decode()

    def _load_robot(self) -> None:
        assert self._client is not None
        base = self._pose_from_settings(settings.get(self._cell_cfg, "cell.robot_base_in_world"))
        self._robot_id = self._client.loadURDF(
            self._resolve_urdf_path(
                settings.get(self._robot_cfg, "robot.urdf.source"),
                settings.get(self._robot_cfg, "robot.urdf.path"),
            ),
            basePosition=base.position_m,
            baseOrientation=base.orientation_quat,
            useFixedBase=bool(settings.get(self._robot_cfg, "robot.urdf.fixed_base")),
        )

        tip_link_name = str(settings.get(self._robot_cfg, "robot.tip_link_name"))
        self._joint_indices = []
        self._joint_names = []
        self._joint_is_revolute = []
        self._tip_link_index = -1
        for idx in range(self._client.getNumJoints(self._robot_id)):
            info = self._client.getJointInfo(self._robot_id, idx)
            if info[2] in (pb.JOINT_REVOLUTE, pb.JOINT_PRISMATIC):
                self._joint_indices.append(idx)
                self._joint_names.append(info[1].decode())
                self._joint_is_revolute.append(info[2] == pb.JOINT_REVOLUTE)
            if info[12].decode() == tip_link_name:
                self._tip_link_index = idx

        if self._tip_link_index < 0:
            raise DriverError(f"uc link URDF icinde bulunamadi: {tip_link_name}")

    def _build_kinematic_twin(self) -> None:
        """Aynı robotu görüntülenmeyen ayrı bir simülasyona yükler.

        Aynı URDF, aynı taban pozu; zemin, masa ve yerçekimi yok — bu ikiz
        yalnız kinematik hesap içindir, adımlanmaz.
        """
        base = self._pose_from_settings(settings.get(self._cell_cfg, "cell.robot_base_in_world"))
        self._kinematic_client = bullet_client.BulletClient(pb.DIRECT)
        self._kinematic_client.setAdditionalSearchPath(pybullet_data.getDataPath())
        self._kinematic_robot = self._kinematic_client.loadURDF(
            self._resolve_urdf_path(
                settings.get(self._robot_cfg, "robot.urdf.source"),
                settings.get(self._robot_cfg, "robot.urdf.path"),
            ),
            basePosition=base.position_m,
            baseOrientation=base.orientation_quat,
            useFixedBase=bool(settings.get(self._robot_cfg, "robot.urdf.fixed_base")),
        )

    def _sync_twin(self, joint_angles: Sequence[float]) -> None:
        """Kinematik ikizi verilen duruşa getirir."""
        assert self._kinematic_client is not None
        for idx, angle in zip(self._joint_indices, joint_angles):
            self._kinematic_client.resetJointState(self._kinematic_robot, idx, angle)

    def _read_limits(self) -> None:
        """Limitler URDF'ten okunur, ayar dosyasındaki paylarla daraltılır.

        Aynı sayı iki yerde durmasın diye limitler ayar dosyasına kopyalanmaz;
        ayar dosyası yalnızca güvenlik payını ve gerekiyorsa eklem başına
        daraltmayı söyler.
        """
        assert self._client is not None
        position_margin = float(settings.get(self._robot_cfg, "limits.position_margin_ratio"))
        speed_margin = float(settings.get(self._robot_cfg, "limits.speed_margin_ratio"))
        force_margin = float(settings.get(self._robot_cfg, "limits.force_margin_ratio"))
        custom = settings.if_present(self._robot_cfg, "limits.joint_override", {}) or {}

        self._lower_limits_rad = []
        self._upper_limits_rad = []
        self._max_speeds_rad_s = []
        self._max_forces = []

        for idx, name in zip(self._joint_indices, self._joint_names):
            info = self._client.getJointInfo(self._robot_id, idx)
            lower, upper, max_force, max_speed = info[8], info[9], info[10], info[11]

            lower *= position_margin
            upper *= position_margin
            joint_override = custom.get(name, {}) or {}
            lower = max(lower, float(joint_override.get("lower_limit_rad", lower)))
            upper = min(upper, float(joint_override.get("upper_limit_rad", upper)))

            self._lower_limits_rad.append(lower)
            self._upper_limits_rad.append(upper)
            self._max_speeds_rad_s.append(max_speed * speed_margin)
            self._max_forces.append(max_force * force_margin)

    def _go_to_start_configuration(self) -> None:
        assert self._client is not None
        start = [
            float(angle)
            for angle in settings.get(self._robot_cfg, "robot.start_joint_angles_rad")
        ]
        if len(start) != len(self._joint_indices):
            raise DriverError(
                "start_joint_angles_rad uzunlugu URDF eklem sayisiyla uyusmuyor: "
                f"{len(start)} != {len(self._joint_indices)}"
            )
        for idx, angle in zip(self._joint_indices, start):
            self._client.resetJointState(self._robot_id, idx, angle)
        self._target_joint_angles_rad = list(start)
        self._send_motor_target(start, self._resolve_speed_scale(None))

    def _set_gui_view(self) -> None:
        assert self._client is not None
        view = settings.get(self._cell_cfg, "simulation.view")
        self._client.resetDebugVisualizerCamera(
            cameraDistance=float(settings.get(view, "distance_m")),
            cameraYaw=math.degrees(float(settings.get(view, "yaw_rad"))),
            cameraPitch=math.degrees(float(settings.get(view, "pitch_rad"))),
            cameraTargetPosition=settings.get(view, "focus_m"),
        )

    # --- hareket yardımcıları -------------------------------------------

    def _apply_joint_target(
        self,
        target: list[float],
        speed_scale: float | None,
        reset_time: bool = True,
    ) -> None:
        self._target_joint_angles_rad = target
        self._speed_scale = self._resolve_speed_scale(speed_scale)
        self._send_motor_target(target, self._speed_scale)
        self._is_moving = True
        self._state = StatusCode.RUNNING
        if reset_time:
            self._command_start_s = self._sim_time_s

    def _send_motor_target(self, target: list[float], speed_scale: float) -> None:
        """Eklem hedeflerini motor kontrolcüsüne verir.

        Hız sınırı eklem başına uygulanır: PyBullet'in dizi hâlindeki çağrısı
        maxVelocity kabul etmediği için eklemler tek tek sürülür. Eklem sayısı
        küçük olduğundan maliyeti önemsizdir.

        Konum kazancı AÇIKÇA verilir. Bildirilmediğinde PyBullet'in varsayılanı
        düşük kalıyor ve servo hedefin 0.7 derece gerisinde dengeye oturuyordu;
        j4 ile TCP arasındaki 0.130 m kaldıraç bunu 2.5 mm'ye büyütüyordu —
        3.0 mm'lik hata bütçesinin %83'ü. Ölçüm günlüğü config/robot.yaml'da.
        """
        assert self._client is not None
        gain = float(settings.get(self._robot_cfg, "motion.position_gain"))
        for idx, angle, max_speed, max_force in zip(
            self._joint_indices, target, self._max_speeds_rad_s, self._max_forces
        ):
            self._client.setJointMotorControl2(
                bodyUniqueId=self._robot_id,
                jointIndex=idx,
                controlMode=pb.POSITION_CONTROL,
                targetPosition=angle,
                force=max_force,
                maxVelocity=max_speed * speed_scale,
                positionGain=gain,
            )

    def _resolve_speed_scale(self, speed_scale: float | None) -> float:
        if speed_scale is None:
            return float(settings.get(self._robot_cfg, "motion.default_speed_scale"))
        return float(speed_scale)

    def _sample_along_line(self, start: Pose, target: Pose) -> list[Pose]:
        """Düz çizgiyi ayar dosyasındaki adım aralığıyla ara noktalara böler."""
        step_m = float(settings.get(self._robot_cfg, "motion.linear_step_m"))
        distance_m = start.position_distance_m(target)
        quantity = max(1, int(math.ceil(distance_m / step_m)))

        points: list[Pose] = []
        for order in range(1, quantity + 1):
            ratio = order / quantity
            position = tuple(
                head + (last - head) * ratio
                for head, last in zip(start.position_m, target.position_m)
            )
            # Yönelim ara noktalarda hedefe eşitlenir; yaklaşma hareketlerinde
            # uç yönelimi zaten sabittir.
            points.append(Pose(position_m=position, orientation_quat=target.orientation_quat))
        return points

    def _inverse_kinematics(
        self,
        target_pose_in_robot_base: Pose,
        seed_angles: Sequence[float] | None = None,
        motion_attempt: bool = True,
    ) -> list[float]:
        """Hedef poz için eklem açılarını çözer.

        hareket_denemesi=False ise çağrı saf sorgudur: hedef erişilemez
        çıkarsa IKCozumsuz yine yükseltilir ama sürücü durumu bozulmaz.
        Kol yerinden oynamamıştır; "bu poz çözülemiyor" cevabı bir arıza
        değil, sorulan sorunun cevabıdır.

        tohum_acilar verilirse çözücü oradan başlatılır. Kartezyen yollarda
        her ara nokta bir öncekinin çözümünden tohumlanır; böylece yol boyunca
        tek bir duruş ailesinde kalınır. Ölçülen duruştan tohumlamak, yol
        ortasında çözümün başka bir dala atlamasına ve kolun savrulmasına
        yol açabilir.
        """
        assert self._client is not None
        flange_target = self._remove_offset(target_pose_in_robot_base)
        target_in_world = self._base_to_world(flange_target)

        if seed_angles is None:
            seed_angles, _ = self._joint_states()

        if self._arm_geometry is not None:
            target_joint = self._analytic_solution(flange_target, seed_angles)
        else:
            target_joint = self._numeric_solution(target_in_world, seed_angles)

        if target_joint is None:
            error_m = error_rad = float("inf")
        else:
            # KONTROL TCP ÜZERİNDEN YAPILIR, FLANŞ ÜZERİNDEN DEĞİL.
            # 2026-09-05'te (Faz 8) düzeltildi. Eskiden flanşa bakılıyordu ve
            # bu, uç ofseti uzadıkça büyüyen gizli bir tavan yaratıyordu:
            # flanştaki açı hatası ofset boyunca kaldıraçla ucun konumuna
            # yansıyor. Yapısal tavan kabul_mesafesi_m + |ofset| * kabul_acisi_rad
            # idi; 60 mm'lik tornavida ucunda 2.2 mm (3.0 mm bütçenin %73'ü),
            # 200 mm'lik bir tutkal memesinde 5.0 mm — bütçenin tamamından
            # büyük. Modülerlik (config/tools/) bu düzeltmeyi isteğe bağlı
            # olmaktan çıkardı: ofset artık ayar dosyasından değişiyor.
            error_m, error_rad = self._solution_error(
                target_joint, self._base_to_world(target_pose_in_robot_base)
            )

        accept_m = float(settings.get(self._robot_cfg, "ik.accept_distance_m"))
        accept_rad = float(settings.get(self._robot_cfg, "ik.accept_angle_rad"))
        if target_joint is None or error_m > accept_m or error_rad > accept_rad:
            # Durum bozulması ve HATA logu yalnız gerçek bir hareket
            # denemesine aittir. Saf sorguda kol yerinden oynamamıştır ve
            # çağıran taraf (ör. app/measure_kinematics.py) bu cevabı binlerce
            # kez alıp kendisi sayar; her birine hata satırı basmak gerçek
            # arızaları gürültüde boğar.
            if motion_attempt:
                self._state = StatusCode.ERROR
                log.error(
                    _logger,
                    "ik_cozumsuz",
                    position_m=target_pose_in_robot_base.position_m,
                    error_m=error_m,
                    error_rad=error_rad,
                    accept_m=accept_m,
                    accept_rad=accept_rad,
                )
            if target_joint is None:
                raise IKUnsolvable(
                    "hedef erisilemiyor: kapali form cozum uretmedi "
                    "(alet ekseni kol duzleminin disinda, erisim disinda "
                    "ya da butun dallar eklem limitlerinin disinda)"
                )
            raise IKUnsolvable(
                f"hedef erisilemiyor: konum sapmasi {error_m:.4f} m (sinir {accept_m:.4f}), "
                f"yonelim sapmasi {error_rad:.4f} rad (sinir {accept_rad:.4f})"
            )

        # Kırpma sonrası limit ihlali kalamaz; ayrıca kontrol edilmez.
        return target_joint

    def _analytic_solution(
        self, flange_target_in_base: Pose, seed_angles: Sequence[float]
    ) -> list[float] | None:
        """Kapalı form çözüm. Ya doğru cevabı verir ya hedefin erişilemez
        olduğunu söyler; "çözücü pes etti" diye üçüncü bir hâl yoktur.

        Dönen dallar tohuma yakınlığa göre sıralıdır; en yakını seçmek kolun
        ardışık hareketlerde aynı duruş ailesinde kalmasını sağlar.
        """
        assert self._arm_geometry is not None
        solutions = analytic.inverse(
            self._arm_geometry,
            flange_target_in_base,
            limits_rad=self.joint_limits_rad(),
            seed_angles_rad=seed_angles,
        )
        return list(solutions[0]) if solutions else None

    def _numeric_solution(
        self, target_in_world: Pose, seed_angles: Sequence[float]
    ) -> list[float]:
        """PyBullet'in sönümlü en küçük kareler çözücüsü — yedek yol.

        Kendi kolumuz için kullanılmaz (kapalı formu var). Duruyor ki hazır
        bir URDF ile (ör. eski KUKA iiwa) karşılaştırma koşusu yapılabilsin;
        PROJE.md §3'teki %47.5 çözümsüzlük ölçümü bu yolla alınmıştı.

        Limitler çözücüye kısıt olarak verilmez. Ölçüldü: PyBullet'in limit
        kısıtlı (null-space) IK'i ~1.8 mm'de tıkanıyor, kısıtsız çözüm
        ~0.09 mm'ye iniyor.
        """
        self._sync_twin(seed_angles)
        assert self._kinematic_client is not None
        solution = self._kinematic_client.calculateInverseKinematics(
            self._kinematic_robot,
            self._tip_link_index,
            targetPosition=target_in_world.position_m,
            targetOrientation=target_in_world.orientation_quat,
            maxNumIterations=int(settings.get(self._robot_cfg, "ik.max_iterations")),
            residualThreshold=float(settings.get(self._robot_cfg, "ik.residual_threshold_m")),
        )
        return self._wrap_into_limits(
            [float(angle) for angle in solution[: len(self._joint_indices)]], seed_angles
        )

    @staticmethod
    def _geometry_from_settings(robot_cfg: dict[str, Any]) -> "analytic.ArmGeometry | None":
        """Kapalı form çözücünün geometrisi — bildirilmemişse sayısala düşülür.

        Bildirim ayar dosyasında AÇIKÇA durur (robot.design_file). Sessiz
        bir varsayılan olsaydı, başka bir URDF yüklendiğinde çözücü yanlış bir
        geometriyle cevap üretir ve bu hiçbir yerde görünmezdi.
        """
        path = settings.if_present(robot_cfg, "robot.design_file")
        if path is None:
            return None
        return analytic.ArmGeometry.from_settings(settings.load(str(path)))

    def _wrap_into_limits(
        self, solution: list[float], seed_angles: Sequence[float]
    ) -> list[float]:
        """Çözümü eklem limitlerinin içine alır.

        Döner eklemlerde bir açıya 2*pi eklemek aynı fiziksel duruşu verir;
        limit dışı kalan açı böyle bir eşdeğerle limite sokulabilir. Eşdeğer
        seçilirken **tohuma en yakın** olan alınır: aksi hâlde bilek, aynı
        duruşa varmak için 360 derece dönmek zorunda kalır ve kol savrulur.

        Hiçbir eşdeğer limite girmiyorsa açı kırpılır; çözümün gerçekten işe
        yarayıp yaramadığına çağıran taraf ileri kinematikle karar verir.
        """
        wrapped: list[float] = []
        for angle, seed, lower, upper, revolute in zip(
            solution,
            seed_angles,
            self._lower_limits_rad,
            self._upper_limits_rad,
            self._joint_is_revolute,
        ):
            candidates = [angle]
            if revolute:
                candidates += [angle - 2.0 * math.pi, angle + 2.0 * math.pi]

            within_limits = [candidate for candidate in candidates if lower <= candidate <= upper]
            if within_limits:
                wrapped.append(min(within_limits, key=lambda a: abs(a - seed)))
            else:
                nearest = min(candidates, key=lambda a: abs(a - seed))
                wrapped.append(min(max(nearest, lower), upper))
        return wrapped

    def _solution_error(
        self, joint_angles: list[float], target_tcp_in_world: Pose
    ) -> tuple[float, float]:
        """IK çözümünün UCU ile hedef uç arasındaki konum ve açı farkı.

        KARŞILAŞTIRMA TCP ÜZERİNDENDİR. Flanş üzerinden yapıldığında ölçülen
        şey önemli olan şey değildi: flanştaki açı hatası uç ofseti boyunca
        kaldıraçla büyüyor ve asıl sapma ucun sapmasıdır.

        PyBullet'in IK'i çözüm bulamadığında da bir sonuç döndürür; erişilemez
        hedefi ancak bu kontrol yakalar.

        Hesap kinematik ikiz üzerinde yapılır: çözüm duruşuna orada gidilir,
        canlı sahnedeki kol yerinden oynamaz.
        """
        assert self._kinematic_client is not None
        self._sync_twin(joint_angles)
        solution_state = self._kinematic_client.getLinkState(
            self._kinematic_robot, self._tip_link_index, computeForwardKinematics=True
        )

        flange_pose = Pose(
            position_m=tuple(solution_state[4]), orientation_quat=tuple(solution_state[5])
        )
        tcp_pose = self._add_offset(flange_pose)
        return (
            tcp_pose.position_distance_m(target_tcp_in_world),
            tcp_pose.angle_distance_rad(target_tcp_in_world),
        )

    def _check_limits(self, target: list[float]) -> None:
        for name, angle, lower, upper in zip(
            self._joint_names, target, self._lower_limits_rad, self._upper_limits_rad
        ):
            if angle < lower or angle > upper:
                self._state = StatusCode.ERROR
                log.error(
                    _logger,
                    "limit_ihlali",
                    joint=name,
                    requested_rad=angle,
                    lower=lower,
                    upper=upper,
                )
                raise LimitViolation(
                    f"{name} limit disinda: {angle:.4f} rad, izin verilen [{lower:.4f}, {upper:.4f}]"
                )

    def _at_target(self) -> bool:
        """Aktif hedefe varıldı mı? Ölçüt hedefin cinsine göre değişir.

        Ara noktalarda sükûnet aranmaz: yol akıcı kalsın diye kol yaklaşınca
        bir sonrakine geçilir. Yalnızca son hedefte kolun durması beklenir.
        Kartezyen hareketlerde ölçüt ucun pozudur, ters kinematiğin ürettiği
        eklem açıları değil; ikisini birden aramak gereksiz sıkı olur.
        """
        angles, speeds = self._joint_states()
        settle_threshold = float(
            settings.get(self._robot_cfg, "motion.settle_speed_threshold_rad_s")
        )
        if any(abs(speed) > settle_threshold for speed in speeds):
            return False

        if self._target_pose_in_robot_base is not None:
            position_tolerance_m = float(
                settings.get(self._robot_cfg, "motion.position_tolerance_m")
            )
            angle_tolerance_rad = float(
                settings.get(self._robot_cfg, "motion.orientation_tolerance_rad")
            )
            end = self._tip_pose()
            if end.position_distance_m(self._target_pose_in_robot_base) > position_tolerance_m:
                return False
            return end.angle_distance_rad(self._target_pose_in_robot_base) <= angle_tolerance_rad

        if self._target_joint_angles_rad is not None:
            joint_tolerance = float(settings.get(self._robot_cfg, "motion.joint_tolerance_rad"))
            return all(
                abs(current - target) <= joint_tolerance
                for current, target in zip(angles, self._target_joint_angles_rad)
            )

        return True

    def _reset_path(self) -> None:
        """Varsa yürüyen kartezyen yolu iptal eder."""
        self._path = []
        self._path_index = 0
        self._path_last_solution = None

    def _timed_out(self) -> bool:
        limit_s = float(settings.get(self._robot_cfg, "motion.timeout_s"))
        return (self._sim_time_s - self._command_start_s) > limit_s

    def _finish_motion(self, state: StatusCode) -> None:
        """Aktif hareketi kapatır.

        Hata ile sonlanıyorsa kol olduğu yerde tutulur. Aksi hâlde motorlar
        son verilen (ve hatalı olduğu anlaşılan) hedefe sürmeye devam eder;
        hatayı fark edip kolu yürümeye bırakmak kabul edilemez.
        """
        self._is_moving = False
        self._reset_path()
        self._state = state
        if state is not StatusCode.READY:
            angles, _ = self._joint_states()
            self._target_joint_angles_rad = list(angles)
            self._target_pose_in_robot_base = None
            self._send_motor_target(list(angles), self._speed_scale)

    # --- simülasyon ilerletme -------------------------------------------

    def _advance(self) -> None:
        """Simülasyonu duvar saatiyle uyumlu biçimde ilerletir.

        real_time kapalıysa her çağrıda tek adım atılır — testler böylece
        hızlı ve belirlenimci koşar.
        """
        if self._client is None:
            return

        if not self._real_time:
            self._single_step()
            return

        now = time.monotonic()
        if self._last_wall_clock_s is None:
            self._last_wall_clock_s = now
            self._single_step()
            return

        elapsed_s = now - self._last_wall_clock_s
        self._last_wall_clock_s = now
        # Yakalama adımı sınırlanır. Sınırsız bırakılırsa yavaş bir yoklama
        # daha çok adım attırır, bu da bir sonraki yoklamayı daha da
        # yavaşlatır ve simülasyon kısır döngüye girer. Sınıra takılınca
        # sim zamanı duvar saatinin gerisinde kalır; doğru davranış budur.
        step_count = min(
            max(1, int(elapsed_s / self._sim_step_s)),
            int(settings.get(self._cell_cfg, "simulation.max_catchup_steps")),
        )
        for _ in range(step_count):
            self._single_step()

    def _single_step(self) -> None:
        assert self._client is not None
        self._client.stepSimulation()
        self._sim_time_s += self._sim_step_s
        self._advance_path()

    def _advance_path(self) -> None:
        """Kartezyen yolun sırası gelen ara noktasını komutlar.

        İlerleme sim zamanına bağlıdır, bitti_mi() ne sıklıkla çağrıldığına
        değil. Aksi hâlde kamera yavaş çizdiğinde hareket de yavaşlar ve
        zaman aşımına düşer.
        """
        if not self._path or not self._is_moving:
            return

        step_m = float(settings.get(self._robot_cfg, "motion.linear_step_m"))
        elapsed_s = self._sim_time_s - self._path_start_s
        requested_index = min(
            len(self._path) - 1, int(elapsed_s * self._path_speed_m_s / step_m)
        )
        if requested_index <= self._path_index:
            return

        # Kol komutlanan noktanın çok gerisinde kaldıysa yol takip edilemiyor
        # demektir; sessizce sürüklenmek yerine hata verilir.
        lag_m = self._tip_pose().position_distance_m(self._path[self._path_index])
        max_lag_m = float(
            settings.get(self._robot_cfg, "motion.linear_path_tolerance_m")
        )
        if lag_m > max_lag_m:
            log.error(
                _logger,
                "yol_takip_edilemedi",
                lag_m=lag_m,
                limit_m=max_lag_m,
            )
            self._finish_motion(StatusCode.ERROR)
            return

        self._path_index = requested_index
        try:
            solution = self._inverse_kinematics(
                self._path[self._path_index], seed_angles=self._path_last_solution
            )
        except IKUnsolvable:
            self._finish_motion(StatusCode.ERROR)
            return
        self._path_last_solution = solution
        self._apply_joint_target(solution, self._speed_scale, reset_time=False)

    # --- çerçeve dönüşümleri ---------------------------------------------

    def _tip_pose(self) -> Pose:
        """TCP pozu, robot tabanı çerçevesinde (uç ofseti uygulanmış)."""
        return self._world_to_base(self._add_offset(self._flange_in_world()))

    def _flange_pose(self) -> Pose:
        """tool0'ın pozu, robot tabanı çerçevesinde. Uç ofseti UYGULANMAZ.

        Alet değişse de bu poz değişmez; flanşa cıvatalanan kamera braketi
        bunu kullanır (driver/base.py, RobotDurumu açıklaması).
        """
        return self._world_to_base(self._flange_in_world())

    def _flange_in_world(self) -> Pose:
        assert self._client is not None
        state = self._client.getLinkState(
            self._robot_id, self._tip_link_index, computeForwardKinematics=True
        )
        return Pose(position_m=tuple(state[4]), orientation_quat=tuple(state[5]))

    def _add_offset(self, flange_pose: Pose) -> Pose:
        return frames.collides(flange_pose, self._tip_offset)

    def _remove_offset(self, tcp_pose: Pose) -> Pose:
        """TCP hedefinden flanş hedefini çıkarır (ofsetin tersi uygulanır)."""
        return frames.collides(tcp_pose, frames.inverse(self._tip_offset))

    def _base_to_world(self, pose_in_robot_base: Pose) -> Pose:
        return frames.collides(self._robot_base_in_world(), pose_in_robot_base)

    def _world_to_base(self, pose_in_world: Pose) -> Pose:
        return frames.express_in_frame(pose_in_world, self._robot_base_in_world())

    def _robot_base_in_world(self) -> Pose:
        return self._pose_from_settings(settings.get(self._cell_cfg, "cell.robot_base_in_world"))

    # --- küçük yardımcılar ------------------------------------------------

    def _joint_states(self) -> tuple[tuple[float, ...], tuple[float, ...]]:
        assert self._client is not None
        states = self._client.getJointStates(self._robot_id, self._joint_indices)
        return (
            tuple(float(state[0]) for state in states),
            tuple(float(state[1]) for state in states),
        )

    @staticmethod
    def _offset_from_settings() -> Pose:
        """Başlangıç uç ofseti: SIFIR, yani TCP flanşla çakışır.

        Ofset artık robotun tarifinden GELMEZ. Tornavida ucu robotun bir
        özelliği değildir — aynı kola yarın vantuz takılacaktır — bu yüzden
        config/tools/*.yaml'da durur ve common/factory.py yükler. Sürücü
        aleti tanımaz, yalnız kendisine söylenen ofseti uygular.
        """
        return Pose(position_m=(0.0, 0.0, 0.0), orientation_quat=(0.0, 0.0, 0.0, 1.0))

    @staticmethod
    def _pose_from_settings(pose_cfg: dict[str, Any]) -> Pose:
        return Pose.from_rpy(
            settings.get(pose_cfg, "position_m"), settings.get(pose_cfg, "rpy_rad")
        )

    @staticmethod
    def _resolve_urdf_path(source: str, path: str) -> str:
        if source == _SOURCE_PYBULLET_DATA:
            return path  # arama yoluna pybullet_data eklendi
        if source == _SOURCE_REPO:
            return str(settings.REPO_ROOT / path)
        raise DriverError(f"bilinmeyen urdf kaynagi: {source}")

    def _check_connection(self) -> None:
        if self._client is None:
            raise DriverError("surucu bagli degil; once baglan() cagirilmali")
