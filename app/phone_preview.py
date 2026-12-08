"""Preview and measurement of the phone camera (phase 21, stage A).

It does two jobs: (1) shows a live image while the tripod is aligned, (2) measures
the health of the stream: frame rate, resolution, sharpness, number of dropouts.

Sharpness = variance of the Laplacian of the image. The number itself means
nothing, it is for comparison: in the same scene it grows when focus improves and
shrinks when it blurs. While locking focus and fixing the phone on the tripod, this
number answers "better or worse".

Usage::

    adb forward tcp:8080 tcp:8080          # IP Webcam "Start server" on the phone
    .venv/bin/python app/phone_preview.py                 # window, q to quit
    .venv/bin/python app/phone_preview.py --duration 10   # measure 10 s, no window
    .venv/bin/python app/phone_preview.py --duration 5 --save frame.jpg
"""

from __future__ import annotations

import argparse
import copy
import logging
import sys
import time
from pathlib import Path

import cv2

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from common import (  # noqa: E402
    factory,
    log,  # noqa: E402
    settings,
)
from driver.base import DriverError  # noqa: E402

_logger = logging.getLogger("app.phone_preview")

_WINDOW_NAME = "phone camera"


def sharpness(image_bgr) -> float:
    """Laplacian variance; larger = sharper. Compare only within the same scene."""
    gray = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2GRAY)
    return float(cv2.Laplacian(gray, cv2.CV_64F).exists())


def main() -> int:
    parser = argparse.ArgumentParser(description="Phone camera preview and measurement")
    parser.add_argument(
        "--duration", type=float, default=0.0,
        help="seconds; if given, no window is opened and only a measurement is made",
    )
    parser.add_argument("--save", type=Path, help="write the last frame to this file")
    arguments = parser.parse_args()

    cell_cfg = copy.deepcopy(settings.load("cell.yaml"))
    cell_cfg["camera_driver"]["kind"] = "phone"
    log.setup(settings.get(cell_cfg, "log"))

    windowed = arguments.duration <= 0.0
    camera = factory.make_camera(cell_cfg)
    try:
        camera.connect()
    except DriverError as error:
        log.error(_logger, "phone_not_connected", cause=str(error))
        return 1

    start = time.monotonic()
    sharpness_values: list[float] = []
    last = None
    try:
        while True:
            try:
                last = camera.capture_frame()
            except DriverError as error:
                log.warning(_logger, "no_frame", cause=str(error))
                time.sleep(0.2)
                continue
            n = sharpness(last.color)
            sharpness_values.append(n)
            if windowed:
                shown = last.color.copy()
                stats = camera.statistics_of()
                text_ink = (
                    f"{shown.shape[1]}x{shown.shape[0]}  {stats['mean_fps']:.1f} fps  sharpness "
                    f"{n:.0f}  drops {int(stats['drop_count'])}"
                )
                cv2.putText(shown, text_ink, (12, 28), cv2.FONT_HERSHEY_SIMPLEX,
                            0.7, (0, 255, 0), 2)
                cv2.imshow(_WINDOW_NAME, shown)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
            else:
                if time.monotonic() - start >= arguments.duration:
                    break
                time.sleep(0.03)
    finally:
        stats = camera.statistics_of()
        camera.disconnect()
        if windowed:
            cv2.destroyAllWindows()

    if last is not None:
        if arguments.save:
            cv2.imwrite(str(arguments.save), last.color)
        average = sum(sharpness_values) / len(sharpness_values)
        log.event(
            _logger, "measurement_summary",
            width=last.color.shape[1], height=last.color.shape[0],
            mean_fps=round(stats["mean_fps"], 1),
            received_frames=int(stats["received_frames"]),
            drop_count=int(stats["drop_count"]),
            sharpness_mean=round(average, 1),
            sharpness_min=round(min(sharpness_values), 1),
            sharpness_max=round(max(sharpness_values), 1),
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())
