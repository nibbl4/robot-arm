"""Camera arayüzünün PyBullet uygulaması — sanal kamera.

Görüntü ekibi donanım gelmeden çalışabilsin diye vardır (PROJE.md §8, adım 5).

Kamera çerçevesi OpenCV düzenindedir: +Z bakış yönü, +X sağa, +Y aşağı.
Bu, dedektörün ilerde gerçek kamerada da aynı varsayımla çalışması içindir.
"""

from __future__ import annotations

import logging
import math
import time
from typing import Any

import numpy as np
import pybullet as pb
from pybullet_utils import bullet_client

from common import log, settings
from driver.base import DriverError, Pose, RobotDriver
from driver.camera import Camera, Frame, Intrinsics
from kinematics import frames

_logger = logging.getLogger(__name__)

_MODE_FIXED = "fixed"
_MODE_ON_TIP = "on_tip"
_RENDERER_TINY = "tiny"
_RENDERER_OPENGL = "opengl"


class PyBulletCamera(Camera):
    """Simülasyon içindeki sanal kamera.

    İki modda çalışır:
      - sabit: dünyada verilen pozda durur
      - ucta: her karede robotun uç pozunu takip eder

    'ucta' modunda kola somut sınıf üzerinden değil, RobotDriver arayüzü
    üzerinden erişilir; kamera altında hangi sürücünün olduğunu bilmez.
    """

    def __init__(
        self,
        cell_cfg: dict[str, Any],
        client: bullet_client.BulletClient,
        arm: RobotDriver | None = None,
    ) -> None:
        self._cell_cfg = cell_cfg
        self._client = client
        self._arm = arm
        self._is_open = False

        self._mode = str(settings.get(cell_cfg, "camera.mode"))
        if self._mode not in (_MODE_FIXED, _MODE_ON_TIP):
            raise DriverError(f"unknown camera mode: {self._mode}")
        if self._mode == _MODE_ON_TIP and arm is None:
            raise DriverError("a camera in on_tip mode needs a RobotDriver")

        self._width = int(settings.get(cell_cfg, "camera.resolution.width"))
        self._height = int(settings.get(cell_cfg, "camera.resolution.height"))
        self._fov_deg = float(
            settings.get(cell_cfg, "camera.vertical_fov_deg")
        )
        self._near_m = float(settings.get(cell_cfg, "camera.near_plane_m"))
        self._far_m = float(settings.get(cell_cfg, "camera.far_plane_m"))
        self._with_depth = bool(settings.get(cell_cfg, "camera.with_depth"))
        self._renderer = self._resolve_renderer(
            str(settings.get(cell_cfg, "camera.renderer"))
        )

    # --- yaşam döngüsü ---------------------------------------------------

    def connect(self) -> None:
        self._is_open = True
        log.event(
            _logger,
            "camera_connected",
            name=settings.get(self._cell_cfg, "camera.name"),
            mode=self._mode,
            width=self._width,
            height=self._height,
        )

    def disconnect(self) -> None:
        self._is_open = False
        log.event(_logger, "camera_disconnected", name=settings.get(self._cell_cfg, "camera.name"))

    # --- veri ------------------------------------------------------------

    def intrinsics_of(self) -> Intrinsics:
        """İç parametreler görüş açısı ve çözünürlükten türetilir.

        Render ile iç parametreler aynı ayarlardan üretildiği için ikisi
        tanım gereği tutarlıdır. Simülasyon ideal pinhole olduğundan
        distorsiyon sıfırdır.
        """
        focal_y = (self._height / 2.0) / math.tan(
            math.radians(self._fov_deg) / 2.0
        )
        # Asal nokta ideal merkezde değil: render'ın satır düzeninden gelen
        # ölçülmüş bir kayma var (cell.yaml'daki açıklamaya bakınız). Kayma
        # burada uygulanır çünkü oluşturucunun davranışını bilen katman
        # burasıdır; projeksiyon matematiği ve dedektör bundan habersiz kalır.
        offset_u, offset_v = settings.get(self._cell_cfg, "camera.principal_point_offset_px")
        return Intrinsics(
            fx=focal_y,  # kare piksel varsayımı
            fy=focal_y,
            cx=self._width / 2.0 + float(offset_u),
            cy=self._height / 2.0 + float(offset_v),
            width=self._width,
            height=self._height,
            distortion=(0.0, 0.0, 0.0, 0.0, 0.0),
        )

    def get_pose_in_world(self) -> Pose:
        """Kameranın dünya çerçevesindeki pozu.

        Simülasyonda tam olarak bilinir: sabit modda ayar dosyasından, uçta
        modunda kolun anlık durumundan hesaplanır. Gerçek kamerada aynı değer
        el-göz kalibrasyonundan gelecek; arayüz aynı kalır.
        """
        if self._mode == _MODE_FIXED:
            return self._pose_from_settings(
                settings.get(self._cell_cfg, "camera.fixed.pose_in_world")
            )

        # 'ucta': FLANŞ pozu robot tabanı çerçevesinde gelir, dünyaya taşınır,
        # sonra braket ofseti eklenir.
        #
        # OFSET FLANŞA GÖREDİR, TCP'YE GÖRE DEĞİL. Braket flanşa cıvatalanır;
        # uçtaki alet değiştiğinde kamera kıpırdamaz. Bu kod bir zamanlar
        # TCP'ye zincirleniyordu ve o hâliyle "tornavida ucunu 60 mm'den
        # 200 mm'ye çıkar" gibi bir ayar değişikliği kamerayı da 140 mm
        # oynatıyordu — gerçekte braket yerinde durduğu hâlde.
        assert self._arm is not None
        flange_pose_in_world = frames.compose(
            self._robot_base_in_world(),
            self._arm.get_state().flange_pose_in_robot_base,
        )
        offset_in_flange_frame = self._pose_from_settings(
            settings.get(self._cell_cfg, "camera.on_tip.offset_in_flange_frame")
        )
        return frames.compose(flange_pose_in_world, offset_in_flange_frame)

    def capture_frame(self) -> Frame:
        if not self._is_open:
            raise DriverError("camera is not connected; call connect() first")

        # Poz ve görüntü aynı anda alınır; kol hareket hâlindeyken ikisinin
        # arası açılırsa dünya koordinatları kayar.
        camera_pose_in_world = self.get_pose_in_world()
        view_matrix = self._view_matrix(camera_pose_in_world)
        projection_matrix = self._client.computeProjectionMatrixFOV(
            fov=self._fov_deg,
            aspect=self._width / self._height,
            nearVal=self._near_m,
            farVal=self._far_m,
        )

        _, _, color_rgba, depth_buffer, _ = self._client.getCameraImage(
            width=self._width,
            height=self._height,
            viewMatrix=view_matrix,
            projectionMatrix=projection_matrix,
            renderer=self._renderer,
        )

        color = np.reshape(
            np.asarray(color_rgba, dtype=np.uint8),
            (self._height, self._width, 4),
        )
        color_bgr = np.ascontiguousarray(color[:, :, [2, 1, 0]])  # RGBA -> BGR

        depth_m = None
        if self._with_depth:
            depth_m = self._depth_to_metres(depth_buffer)

        return Frame(
            color=color_bgr,
            depth_m=depth_m,
            timestamp_s=self._timestamp_s(),
        )

    # --- iç yardımcılar ---------------------------------------------------

    def _view_matrix(self, camera_pose_in_world: Pose) -> list[float]:
        """Kamera pozundan PyBullet görüş matrisini üretir.

        Kamera çerçevesi OpenCV düzenindedir (+Z bakış, +Y aşağı); PyBullet
        ise göz/hedef/yukarı vektörü ister. Dönüş matrisinin sütunları bu
        vektörleri verir.
        """
        _, down, forward = frames.axes(camera_pose_in_world)

        eye_position = camera_pose_in_world.position_m
        target = tuple(g + i for g, i in zip(eye_position, forward))
        up = tuple(-component for component in down)
        return self._client.computeViewMatrix(
            cameraEyePosition=eye_position,
            cameraTargetPosition=target,
            cameraUpVector=up,
        )

    def _depth_to_metres(self, depth_buffer: Any) -> np.ndarray:
        """OpenGL derinlik tamponunu metre cinsine açar."""
        buffer = np.reshape(
            np.asarray(depth_buffer, dtype=np.float32),
            (self._height, self._width),
        )
        near, far = self._near_m, self._far_m
        return (far * near) / (far - (far - near) * buffer)

    def _timestamp_s(self) -> float:
        """Kare zamanı.

        Kol verilmişse onun sim zamanı kullanılır; böylece görüntü ile robot
        durumu aynı zaman tabanında karşılaştırılabilir. Kol yoksa kameranın
        kendi monoton saati kullanılır.
        """
        if self._arm is not None:
            return self._arm.get_state().timestamp_s
        return time.monotonic()

    def _robot_base_in_world(self) -> Pose:
        return self._pose_from_settings(settings.get(self._cell_cfg, "cell.robot_base_in_world"))

    @staticmethod
    def _pose_from_settings(pose_cfg: dict[str, Any]) -> Pose:
        return Pose.from_rpy(
            settings.get(pose_cfg, "position_m"), settings.get(pose_cfg, "rpy_rad")
        )

    @staticmethod
    def _resolve_renderer(name: str) -> int:
        if name == _RENDERER_TINY:
            return pb.ER_TINY_RENDERER
        if name == _RENDERER_OPENGL:
            return pb.ER_BULLET_HARDWARE_OPENGL
        raise DriverError(f"unknown camera renderer: {name}")
