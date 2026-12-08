"""Phone camera driver: with a fake MJPEG stream, no phone needed.

The fake server does what IP Webcam does: JPEG frames inside
`multipart/x-mixed-replace`. The colour of every frame changes with a counter, so
the tests read "is it the latest frame or an old one" from the image itself.
"""

from __future__ import annotations

import copy
import http.server
import threading
import time

import cv2
import numpy as np
import pytest

from common import calibration, factory, settings
from driver.base import DriverError
from driver.camera import Intrinsics
from driver.phone_camera import PhoneCamera

_WIDTH, _HEIGHT = 320, 240


class _FakePhone:
    """Local HTTP server producing frames; it can pause and cut the stream."""

    def __init__(self, fps: float = 30.0) -> None:
        self.fps = fps
        self.streaming = threading.Event()
        self.streaming.set()
        self.connection_count = 0
        self._disconnect = threading.Event()
        owner = self

        class RequestHandler(http.server.BaseHTTPRequestHandler):
            def log_message(self, *_):  # do not pollute the test output
                pass

            def do_GET(self):  # noqa: N802
                owner.connection_count += 1
                self.send_response(200)
                self.send_header(
                    "Content-Type", "multipart/x-mixed-replace; boundary=frame"
                )
                self.end_headers()
                counter = 0
                try:
                    while not owner._disconnect.is_set():
                        if owner.streaming.is_set():
                            counter += 1
                            image = np.full(
                                (_HEIGHT, _WIDTH, 3), counter % 250, np.uint8
                            )
                            # A mark in the top left corner: for the rotation test.
                            image[:20, :40] = (0, 0, 255)
                            _, jpeg = cv2.imencode(".jpg", image)
                            veri = jpeg.tobytes()
                            self.wfile.write(
                                b"--kare\r\nContent-Type: image/jpeg\r\n"
                                + f"Content-Length: {len(veri)}\r\n\r\n".encode()
                                + veri
                                + b"\r\n"
                            )
                            self.wfile.flush()
                        time.sleep(1.0 / owner.fps)
                except (BrokenPipeError, ConnectionResetError):
                    pass

        self._server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), RequestHandler)
        self._server.daemon_threads = True
        self.url = f"http://127.0.0.1:{self._server.server_address[1]}/video"
        threading.Thread(target=self._server.serve_forever, daemon=True).start()

    def shut_down(self) -> None:
        self._disconnect.set()
        self._server.shutdown()
        self._server.server_close()


@pytest.fixture
def phone():
    fake = _FakePhone()
    yield fake
    fake.shut_down()


def _cfg(url: str, tmp_path, **phone_setting) -> dict:
    cfg = copy.deepcopy(settings.load("cell.yaml"))
    cfg["camera_driver"]["kind"] = "phone"
    t = cfg["camera_driver"]["phone"]
    t["stream_url"] = url
    t["open_timeout_s"] = 5.0
    t["frame_timeout_s"] = 0.6
    t["reconnect_interval_s"] = 0.2
    t.update(phone_setting)
    return cfg


@pytest.fixture
def calib_directory(tmp_path, monkeypatch):
    """For putting a calibration file without touching the real config/calib."""
    monkeypatch.setattr(calibration, "calib_root", lambda: tmp_path)
    return tmp_path


def test_factory_builds_phone_kind(phone, tmp_path):
    camera = factory.make_camera(_cfg(phone.url, tmp_path))
    assert isinstance(camera, PhoneCamera)


def test_frame_captured_bgr_without_depth(phone, tmp_path):
    with PhoneCamera(_cfg(phone.url, tmp_path)) as camera:
        frame = camera.capture_frame()
    assert frame.color.shape == (_HEIGHT, _WIDTH, 3)
    assert frame.color.dtype == np.uint8
    assert frame.depth_m is None


def test_capture_frame_gives_latest_not_stale(phone, tmp_path):
    """The real test against the OpenCV buffer handing out old frames.

    Since the reader drains the stream continuously, a frame taken 1 s later must have
    advanced ~30 frames on the counter; a direct buffered read would advance a few.
    """
    with PhoneCamera(_cfg(phone.url, tmp_path)) as camera:
        first = int(camera.capture_frame().color[100, 200, 0])
        time.sleep(1.0)
        after = int(camera.capture_frame().color[100, 200, 0])
    progress = (after - first) % 250
    assert progress >= 15, f"the frame advanced only {progress}: a stale frame is being returned"


def test_stalled_stream_makes_capture_fail(phone, tmp_path):
    with PhoneCamera(_cfg(phone.url, tmp_path)) as camera:
        camera.capture_frame()
        phone.streaming.clear()
        time.sleep(1.0)  # kare_zaman_asimi_s = 0.6
        with pytest.raises(DriverError, match="stopped"):
            camera.capture_frame()
        phone.streaming.set()
        time.sleep(0.5)
        camera.capture_frame()  # recovers by itself when the stream returns


def test_dropped_connection_reconnects(tmp_path):
    fake = _FakePhone()
    try:
        with PhoneCamera(_cfg(fake.url, tmp_path)) as camera:
            camera.capture_frame()
            fake._disconnect.set()  # this stream ends, the server stays up
            time.sleep(0.5)
            fake._disconnect.clear()  # new connections flow again
            deadline = time.monotonic() + 5.0
            while time.monotonic() < deadline and fake.connection_count < 2:
                time.sleep(0.05)
            assert fake.connection_count >= 2
            assert camera.statistics_of()["drop_count"] >= 1
            time.sleep(0.5)
            camera.capture_frame()
    finally:
        fake.shut_down()


def test_no_server_connect_gives_clear_error(tmp_path):
    cfg = _cfg("http://127.0.0.1:1/video", tmp_path, open_timeout_s=0.8)
    camera = PhoneCamera(cfg)
    with pytest.raises(DriverError, match="adb forward"):
        camera.connect()


def test_capture_without_connection_raises(phone, tmp_path):
    with pytest.raises(DriverError, match="not connected"):
        PhoneCamera(_cfg(phone.url, tmp_path)).capture_frame()


@pytest.mark.parametrize(
    "degrees_value,expected_shape",
    [(0, (240, 320)), (90, (320, 240)), (180, (240, 320)), (270, (320, 240))],
)
def test_rotation(phone, tmp_path, degrees_value, expected_shape):
    with PhoneCamera(_cfg(phone.url, tmp_path, rotation_deg=degrees_value)) as k:
        image = k.capture_frame().color
    assert image.shape[:2] == expected_shape
    # The red mark was top left; rotation changes the corner.
    red_pixels = (image[:, :, 2] > 200) & (image[:, :, 0] < 60)
    row, col = np.nonzero(red_pixels)
    height, width = image.shape[:2]
    position = ("bottom" if row.mean() > height / 2 else "top",
             "right" if col.mean() > width / 2 else "left")
    assert position == {
        0: ("top", "left"),
        90: ("top", "right"),
        180: ("bottom", "right"),
        270: ("bottom", "left"),
    }[degrees_value]


def test_invalid_rotation_rejected(phone, tmp_path):
    with pytest.raises(DriverError, match="rotation_deg"):
        PhoneCamera(_cfg(phone.url, tmp_path, rotation_deg=45))


def test_no_calibration_intrinsics_and_pose_raise(phone, tmp_path, calib_directory):
    with PhoneCamera(_cfg(phone.url, tmp_path)) as camera:
        with pytest.raises(DriverError, match="no phone intrinsic calibration"):
            camera.intrinsics_of()
        with pytest.raises(DriverError, match="no phone pose calibration"):
            camera.get_pose_in_world()


def test_intrinsics_catch_resolution_mismatch(
    phone, tmp_path, calib_directory
):
    intrinsics = Intrinsics(
        fx=300.0, fy=300.0, cx=160.0, cy=120.0,
        width=1280, height=720, distortion=(0.0,) * 5,
    )
    calibration.write_intrinsics(intrinsics, 0.3, 20, calib_directory / "phone_intrinsics.yaml")
    with PhoneCamera(_cfg(phone.url, tmp_path)) as camera:
        with pytest.raises(DriverError, match="at this resolution"):
            camera.intrinsics_of()


def test_intrinsics_read_from_file(phone, tmp_path, calib_directory):
    intrinsics = Intrinsics(
        fx=300.0, fy=301.0, cx=160.0, cy=120.0,
        width=_WIDTH, height=_HEIGHT, distortion=(0.1, 0, 0, 0, 0),
    )
    calibration.write_intrinsics(intrinsics, 0.3, 20, calib_directory / "phone_intrinsics.yaml")
    with PhoneCamera(_cfg(phone.url, tmp_path)) as camera:
        read_values = camera.intrinsics_of()
    assert read_values.fx == pytest.approx(300.0)
    assert read_values.fy == pytest.approx(301.0)


def test_pose_read_from_file(phone, tmp_path, calib_directory):
    (calib_directory / "phone_pose.yaml").write_text(
        "camera_pose:\n  position_m: [0.1, 0.2, 0.5]\n  orientation_quat: [1.0, 0.0, 0.0, 0.0]\n",
        encoding="utf-8",
    )
    with PhoneCamera(_cfg(phone.url, tmp_path)) as camera:
        pose = camera.get_pose_in_world()
    assert pose.position_m == (0.1, 0.2, 0.5)
    assert pose.orientation_quat == (1.0, 0.0, 0.0, 0.0)
