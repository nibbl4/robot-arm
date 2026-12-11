"""Camera implementation for an Android phone connected over USB.

The "IP Webcam" app on the phone serves an MJPEG stream and `adb forward`
carries it over the USB cable to localhost on the Mac. This class reads the
stream; the upper layers do not know the camera is a phone (only
`factory.make_camera` does).

Why there is a background reader: OpenCV buffers frames from a stream.
Measured (2026-11-23, real phone, 30 fps): after leaving the stream unread for
2 s, the next 10 reads took 2-6 ms, whereas a fresh frame would take about
33 ms per read. So a `capture_frame` that called `cap.read()` directly would
hand out an image half a second old as the current one. The reader thread
drains the stream continuously and `capture_frame` returns only the latest
frame.

The timestamp is the moment the frame arrived at the Mac (`time.monotonic`);
the exposure time on the phone is unknown. That is fine for a camera fixed on a
tripod (the pose does not change over time); on the arm tip the difference
would matter.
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
    """Camera of a phone connected over USB (MJPEG stream)."""

    def __init__(self, cell_cfg: dict[str, Any]) -> None:
        cfg = settings.get(cell_cfg, "camera_driver.phone")
        self._url = str(settings.get(cfg, "stream_url"))
        self._open_timeout_s = float(settings.get(cfg, "open_timeout_s"))
        self._frame_timeout_s = float(settings.get(cfg, "frame_timeout_s"))
        self._reconnect_s = float(settings.get(cfg, "reconnect_interval_s"))
        self._intrinsics_path = calibration.calib_root() / str(settings.get(cfg, "intrinsics_file"))
        self._pose_path = calibration.calib_root() / str(settings.get(cfg, "pose_file"))

        rotation = int(settings.get(cfg, "rotation_deg"))
        if rotation not in _VALID_ROTATIONS:
            raise DriverError(
                f"rotation_deg must be 0, 90, 180 or 270, got {rotation}"
            )
        self._rotation_code = _VALID_ROTATIONS[rotation]

        self._lock = threading.Lock()
        self._last_frame: Frame | None = None
        self._last_frame_monotonic_s = 0.0
        self._reader: threading.Thread | None = None
        self._stop_event = threading.Event()
        self._is_open = False

        # Counters (written only by the reader thread, read under the lock).
        self._received_frames = 0
        self._drop_count = 0
        self._first_frame_time_s = 0.0

    # --- life cycle ------------------------------------------------------

    def connect(self) -> None:
        if self._is_open:
            return
        self._stop_event.clear()
        self._last_frame = None
        self._received_frames = 0
        self._drop_count = 0
        self._reader = threading.Thread(
            target=self._read_loop, name="phone-camera-reader", daemon=True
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
                f"the phone stream gave no frame within {self._open_timeout_s} s: {self._url} (is "
                "adb forward set up and "
                "'Start server' on in IP Webcam?)"
            )
        log.event(_logger, "phone_camera_connected", url=self._url)

    def disconnect(self) -> None:
        self._stop_event.set()
        reader = self._reader
        if reader is not None:
            reader.join(timeout=self._reconnect_s + 2.0)
        self._reader = None
        self._is_open = False
        log.event(_logger, "phone_camera_disconnected", url=self._url)

    # --- data ------------------------------------------------------------

    def capture_frame(self) -> Frame:
        if not self._is_open:
            raise DriverError("phone camera is not connected")
        with self._lock:
            frame = self._last_frame
            age_s = time.monotonic() - self._last_frame_monotonic_s
        if frame is None or age_s > self._frame_timeout_s:
            raise DriverError(
                f"phone stream stopped: last frame {age_s:.1f} s ago (limit "
                f"{self._frame_timeout_s} s)"
            )
        return frame

    def intrinsics_of(self) -> Intrinsics:
        """Read from the calibration file; an error if there is none, no guessing.

        The resolution is compared with the one in the stream: if calibration was done
        at another resolution, fx/fy/cx/cy would be silently wrong.
        """
        intrinsics = calibration.read_intrinsics(self._intrinsics_path)
        if intrinsics is None:
            raise DriverError(
                f"no phone intrinsic calibration: {self._intrinsics_path} (generate it with "
                "app/calibrate_intrinsics.py)"
            )
        frame = self.capture_frame()
        height, width = frame.color.shape[:2]
        if (intrinsics.width, intrinsics.height) != (width, height):
            raise DriverError(
                f"calibration is for {intrinsics.width}x{intrinsics.height} but the stream is "
                f"{width}x{height}; redo the calibration at "
                "this resolution"
            )
        return intrinsics

    def get_pose_in_world(self) -> Pose:
        pose = calibration.read_fixed_camera_pose(self._pose_path)
        if pose is None:
            raise DriverError(
                f"no phone pose calibration: {self._pose_path} (generated by the tripod "
                "calibration, not "
                "written yet)"
            )
        return pose

    def statistics_of(self) -> dict[str, float]:
        """For preview and diagnostics: frames received, mean fps, number of drops."""
        with self._lock:
            received = self._received_frames
            drops = self._drop_count
            first = self._first_frame_time_s
        duration = max(time.monotonic() - first, 1e-9) if received else 0.0
        return {
            "received_frames": received,
            "mean_fps": (received / duration) if received else 0.0,
            "drop_count": drops,
        }

    # --- background reader -----------------------------------------------

    def _read_loop(self) -> None:
        while not self._stop_event.is_set():
            capture = cv2.VideoCapture(self._url)
            try:
                if not capture.isOpened():
                    self._record_drop("could_not_open")
                else:
                    while not self._stop_event.is_set():
                        success, image = capture.read()
                        if not success:
                            self._record_drop("read_failed")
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
        log.warning(_logger, "phone_stream_dropped", cause=cause, drop_count=count)
