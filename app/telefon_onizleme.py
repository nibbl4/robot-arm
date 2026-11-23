"""Telefon kamerasının önizlemesi ve ölçümü (Faz 21, Aşama A).

İki iş yapar: (1) tripodu hizalarken canlı görüntü gösterir, (2) akışın
sağlığını ölçer — kare hızı, çözünürlük, netlik, kopma sayısı.

Netlik = görüntünün Laplacian varyansı. Sayının kendisi anlamsız, KIYAS
içindir: aynı sahnede odak düzelince büyür, bulanıklaşınca küçülür. Odağı
kilitlerken ve telefonu tripoda sabitlerken "daha mı iyi, daha mı kötü"
sorusunu bu sayı cevaplar.

Kullanım::

    adb forward tcp:8080 tcp:8080          # telefonda IP Webcam "Start server"
    .venv/bin/python app/telefon_onizleme.py                 # pencere, q ile çık
    .venv/bin/python app/telefon_onizleme.py --sure 10       # pencersiz 10 s ölç
    .venv/bin/python app/telefon_onizleme.py --sure 5 --kaydet kare.jpg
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

from common import ayarlar, fabrika  # noqa: E402
from common import log as loglama  # noqa: E402
from driver.base import SurucuHatasi  # noqa: E402

_kayitci = logging.getLogger("app.telefon_onizleme")

_PENCERE_ADI = "telefon kamerasi"


def netlik(goruntu_bgr) -> float:
    """Laplacian varyansı; büyük = keskin. Yalnız aynı sahnede kıyaslanır."""
    gri = cv2.cvtColor(goruntu_bgr, cv2.COLOR_BGR2GRAY)
    return float(cv2.Laplacian(gri, cv2.CV_64F).var())


def main() -> int:
    ayristirici = argparse.ArgumentParser(description="Telefon kamerası önizleme/ölçüm")
    ayristirici.add_argument(
        "--sure", type=float, default=0.0,
        help="saniye; verilirse pencere açılmaz, yalnız ölçüm yapılır",
    )
    ayristirici.add_argument("--kaydet", type=Path, help="son kareyi bu dosyaya yaz")
    argumanlar = ayristirici.parse_args()

    hucre_cfg = copy.deepcopy(ayarlar.yukle("cell.yaml"))
    hucre_cfg["kamera_surucusu"]["tip"] = "telefon"
    loglama.kur(ayarlar.al(hucre_cfg, "log"))

    pencereli = argumanlar.sure <= 0.0
    kamera = fabrika.kamera_yap(hucre_cfg)
    try:
        kamera.baglan()
    except SurucuHatasi as hata:
        loglama.hata(_kayitci, "telefon_baglanamadi", neden=str(hata))
        return 1

    baslangic = time.monotonic()
    netlikler: list[float] = []
    son = None
    try:
        while True:
            try:
                son = kamera.kare_al()
            except SurucuHatasi as hata:
                loglama.uyari(_kayitci, "kare_alinamadi", neden=str(hata))
                time.sleep(0.2)
                continue
            n = netlik(son.renk)
            netlikler.append(n)
            if pencereli:
                gosterilen = son.renk.copy()
                ist = kamera.istatistik()
                yazi = (
                    f"{gosterilen.shape[1]}x{gosterilen.shape[0]}  "
                    f"{ist['ortalama_fps']:.1f} fps  netlik {n:.0f}  "
                    f"kopma {int(ist['kopma_sayisi'])}"
                )
                cv2.putText(gosterilen, yazi, (12, 28), cv2.FONT_HERSHEY_SIMPLEX,
                            0.7, (0, 255, 0), 2)
                cv2.imshow(_PENCERE_ADI, gosterilen)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
            else:
                if time.monotonic() - baslangic >= argumanlar.sure:
                    break
                time.sleep(0.03)
    finally:
        ist = kamera.istatistik()
        kamera.kes()
        if pencereli:
            cv2.destroyAllWindows()

    if son is not None:
        if argumanlar.kaydet:
            cv2.imwrite(str(argumanlar.kaydet), son.renk)
        ort = sum(netlikler) / len(netlikler)
        loglama.olay(
            _kayitci, "olcum_ozeti",
            genislik=son.renk.shape[1], yukseklik=son.renk.shape[0],
            ortalama_fps=round(ist["ortalama_fps"], 1),
            alinan_kare=int(ist["alinan_kare"]),
            kopma_sayisi=int(ist["kopma_sayisi"]),
            netlik_ortalama=round(ort, 1),
            netlik_en_kucuk=round(min(netlikler), 1),
            netlik_en_buyuk=round(max(netlikler), 1),
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())
