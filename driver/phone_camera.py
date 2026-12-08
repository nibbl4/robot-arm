"""Camera arayüzünün telefon uygulaması — USB'ye bağlı Android telefon.

Telefonda "IP Webcam" uygulaması MJPEG akışı verir, `adb forward` o akışı USB
kablosundan Mac'in localhost'una taşır. Bu sınıf akışı okur; üst katman
kameranın telefon olduğunu bilmez (yalnız `fabrika.kamera_yap` bilir).

NEDEN ARKA PLAN OKUYUCU: OpenCV akıştan kareleri TAMPONDA biriktirir.
Ölçüldü (2026-11-23, gerçek telefon, 30 fps): akış 2 s okunmadan bekletilince
sonraki 10 okuma 2-6 ms sürdü; taze kare gelseydi her okuma ~33 ms sürerdi.
Yani doğrudan `cap.read()` çağıran bir `kare_al`, yarım saniye önceki
görüntüyü "şimdiki" diye verirdi. Okuyucu iş parçacığı akışı sürekli boşaltır,
`kare_al` yalnız EN SON kareyi döndürür.

Zaman damgası, karenin Mac'e VARDIĞI andır (`time.monotonic`); telefonun
pozlama anı bilinmez. Tripoda sabit kamerada sorun değil (poz zamanla
değişmez); uçta kamerada olsaydı bu fark kritik olurdu.
"""

from __future__ import annotations

import logging
import threading
import time
from pathlib import Path
from typing import Any

import cv2

from common import calibration, log, settings
from driver.base import DriverError, Pose
from driver.camera import Camera, Frame, Intrinsics

_logger = logging.getLogger(__name__)

_VALID_ROTATIONS = {
    0: None,
    90: cv2.ROTATE_90_CLOCKWISE,
    180: cv2.ROTATE_180,
    270: cv2.ROTATE_90_COUNTERCLOCKWISE,
}


class PhoneCamera(Camera):
    """USB'ye bağlı telefonun kamerası (MJPEG akışı)."""

    def __init__(self, cell_cfg: dict[str, Any]) -> None:
        cfg = settings.get(cell_cfg, "kamera_surucusu.telefon")
        self._url = str(settings.get(cfg, "akis_url"))
        self._open_timeout_s = float(settings.get(cfg, "acilis_zaman_asimi_s"))
        self._frame_timeout_s = float(settings.get(cfg, "kare_zaman_asimi_s"))
        self._reconnect_s = float(settings.get(cfg, "yeniden_baglanma_araligi_s"))
        self._intrinsics_path = calibration.calib_root() / str(settings.get(cfg, "ic_dosyasi"))
        self._pose_path = calibration.calib_root() / str(settings.get(cfg, "poz_dosyasi"))

        rotation = int(settings.get(cfg, "dondurme_derece"))
        if rotation not in _VALID_ROTATIONS:
            raise DriverError(
                f"dondurme_derece 0/90/180/270 olmali, verilen: {rotation}"
            )
        self._rotation_code = _VALID_ROTATIONS[rotation]

        self._lock = threading.Lock()
        self._last_frame: Frame | None = None
        self._last_frame_monotonic_s = 0.0
        self._reader: threading.Thread | None = None
        self._stop_event = threading.Event()
        self._is_open = False

        # Sayaçlar (yalnız okuyucu iş parçacığı yazar, kilitle okunur).
        self._received_frames = 0
        self._drop_count = 0
        self._first_frame_time_s = 0.0

    # --- yaşam döngüsü ---------------------------------------------------

    def connect(self) -> None:
        if self._is_open:
            return
        self._stop_event.clear()
        self._last_frame = None
        self._received_frames = 0
        self._drop_count = 0
        self._reader = threading.Thread(
            target=self._read_loop, name="telefon-kamera-okuyucu", daemon=True
        )
        self._reader.start()
        self._is_open = True

        deadline = time.monotonic() + self._open_timeout_s
        while time.monotonic() < deadline:
            with self._lock:
                if self._last_frame is not None:
                    break
            time.sleep(0.01)
        else:
            self.disconnect()
            raise DriverError(
                f"telefon akisi {self._open_timeout_s} s icinde kare vermedi: "
                f"{self._url} (adb forward kurulu mu, IP Webcam 'Start server' acik mi?)"
            )
        log.event(_logger, "telefon_kamera_baglandi", url=self._url)

    def disconnect(self) -> None:
        self._stop_event.set()
        reader = self._reader
        if reader is not None:
            reader.join(timeout=self._reconnect_s + 2.0)
        self._reader = None
        self._is_open = False
        log.event(_logger, "telefon_kamera_kesildi", url=self._url)

    # --- veri ------------------------------------------------------------

    def capture_frame(self) -> Frame:
        if not self._is_open:
            raise DriverError("telefon kamerasi bagli degil")
        with self._lock:
            frame = self._last_frame
            age_s = time.monotonic() - self._last_frame_monotonic_s
        if frame is None or age_s > self._frame_timeout_s:
            raise DriverError(
                f"telefon akisi durdu: son kare {age_s:.1f} s once "
                f"(sinir {self._frame_timeout_s} s)"
            )
        return frame

    def intrinsics_of(self) -> Intrinsics:
        """Kalibrasyon dosyasından okunur; dosya yoksa HATA, tahmin yok.

        Çözünürlük akıştakiyle karşılaştırılır: kalibrasyon başka çözünürlükte
        yapıldıysa fx/fy/cx/cy sessizce yanlış olurdu.
        """
        intrinsics = calibration.read_intrinsics(self._intrinsics_path)
        if intrinsics is None:
            raise DriverError(
                f"telefon ic kalibrasyonu yok: {self._intrinsics_path} "
                "(app/calibrate_intrinsics.py ile uretilir)"
            )
        frame = self.capture_frame()
        height, width = frame.color.shape[:2]
        if (intrinsics.width, intrinsics.height) != (width, height):
            raise DriverError(
                f"kalibrasyon {intrinsics.width}x{intrinsics.height} icin, akis "
                f"{width}x{height}: kalibrasyonu bu cozunurlukte yenile"
            )
        return intrinsics

    def get_pose_in_world(self) -> Pose:
        pose = calibration.read_fixed_camera_pose(self._pose_path)
        if pose is None:
            raise DriverError(
                f"telefon poz kalibrasyonu yok: {self._pose_path} "
                "(app/kalibrasyon_tripod.py ile uretilir)"
            )
        return pose

    def statistics_of(self) -> dict[str, float]:
        """Önizleme ve tanı için: alınan kare, ortalama fps, kopma sayısı."""
        with self._lock:
            received = self._received_frames
            drops = self._drop_count
            first = self._first_frame_time_s
        duration = max(time.monotonic() - first, 1e-9) if received else 0.0
        return {
            "alinan_kare": received,
            "ortalama_fps": (received / duration) if received else 0.0,
            "kopma_sayisi": drops,
        }

    # --- arka plan okuyucu -----------------------------------------------

    def _read_loop(self) -> None:
        while not self._stop_event.is_set():
            capture = cv2.VideoCapture(self._url)
            try:
                if not capture.isOpened():
                    self._record_drop("acilamadi")
                else:
                    while not self._stop_event.is_set():
                        success, image = capture.read()
                        if not success:
                            self._record_drop("okuma_basarisiz")
                            break
                        self._store_frame(image)
            finally:
                capture.release()
            self._stop_event.wait(self._reconnect_s)

    def _store_frame(self, image) -> None:
        if self._rotation_code is not None:
            image = cv2.rotate(image, self._rotation_code)
        now = time.monotonic()
        frame = Frame(color=image, depth_m=None, timestamp_s=now)
        with self._lock:
            if self._received_frames == 0:
                self._first_frame_time_s = now
            self._received_frames += 1
            self._last_frame = frame
            self._last_frame_monotonic_s = now

    def _record_drop(self, cause: str) -> None:
        with self._lock:
            self._drop_count += 1
            count = self._drop_count
        log.warning(_logger, "telefon_akisi_koptu", cause=cause, drop_count=count)
