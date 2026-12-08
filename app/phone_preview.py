"""Telefon kamerasının önizlemesi ve ölçümü (Faz 21, Aşama A).

İki iş yapar: (1) tripodu hizalarken canlı görüntü gösterir, (2) akışın
sağlığını ölçer — kare hızı, çözünürlük, netlik, kopma sayısı.

Netlik = görüntünün Laplacian varyansı. Sayının kendisi anlamsız, KIYAS
içindir: aynı sahnede odak düzelince büyür, bulanıklaşınca küçülür. Odağı
kilitlerken ve telefonu tripoda sabitlerken "daha mı iyi, daha mı kötü"
sorusunu bu sayı cevaplar.

Kullanım::

    adb forward tcp:8080 tcp:8080          # telefonda IP Webcam "Start server"
    .venv/bin/python app/phone_preview.py                 # pencere, q ile çık
    .venv/bin/python app/phone_preview.py --duration 10       # pencersiz 10 s ölç
    .venv/bin/python app/phone_preview.py --duration 5 --save kare.jpg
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

_WINDOW_NAME = "telefon kamerasi"


def sharpness(image_bgr) -> float:
    """Laplacian varyansı; büyük = keskin. Yalnız aynı sahnede kıyaslanır."""
    gray = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2GRAY)
    return float(cv2.Laplacian(gray, cv2.CV_64F).exists())


def main() -> int:
    parser = argparse.ArgumentParser(description="Telefon kamerası önizleme/ölçüm")
    parser.add_argument(
        "--duration", type=float, default=0.0,
        help="saniye; verilirse pencere açılmaz, yalnız ölçüm yapılır",
    )
    parser.add_argument("--save", type=Path, help="son kareyi bu dosyaya yaz")
    arguments = parser.parse_args()

    cell_cfg = copy.deepcopy(settings.load("cell.yaml"))
    cell_cfg["kamera_surucusu"]["tip"] = "telefon"
    log.setup(settings.get(cell_cfg, "log"))

    windowed = arguments.duration <= 0.0
    camera = factory.make_camera(cell_cfg)
    try:
        camera.connect()
    except DriverError as error:
        log.error(_logger, "telefon_baglanamadi", cause=str(error))
        return 1

    start = time.monotonic()
    sharpness_values: list[float] = []
    last = None
    try:
        while True:
            try:
                last = camera.capture_frame()
            except DriverError as error:
                log.warning(_logger, "kare_alinamadi", cause=str(error))
                time.sleep(0.2)
                continue
            n = sharpness(last.color)
            sharpness_values.append(n)
            if windowed:
                shown = last.color.copy()
                stats = camera.statistics_of()
                text_ink = (
                    f"{shown.shape[1]}x{shown.shape[0]}  "
                    f"{stats['ortalama_fps']:.1f} fps  netlik {n:.0f}  "
                    f"kopma {int(stats['kopma_sayisi'])}"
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
            _logger, "olcum_ozeti",
            width=last.color.shape[1], height=last.color.shape[0],
            mean_fps=round(stats["ortalama_fps"], 1),
            received_frames=int(stats["alinan_kare"]),
            drop_count=int(stats["kopma_sayisi"]),
            sharpness_mean=round(average, 1),
            sharpness_min=round(min(sharpness_values), 1),
            sharpness_max=round(max(sharpness_values), 1),
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())
