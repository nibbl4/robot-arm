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

from common import ayarlar, kalibrasyon
from common import log as loglama
from driver.base import Poz, SurucuHatasi
from driver.camera import Camera, IcParametreler, Kare

_kayitci = logging.getLogger(__name__)

_GECERLI_DONDURMELER = {
    0: None,
    90: cv2.ROTATE_90_CLOCKWISE,
    180: cv2.ROTATE_180,
    270: cv2.ROTATE_90_COUNTERCLOCKWISE,
}


class TelefonKamera(Camera):
    """USB'ye bağlı telefonun kamerası (MJPEG akışı)."""

    def __init__(self, hucre_cfg: dict[str, Any]) -> None:
        cfg = ayarlar.al(hucre_cfg, "kamera_surucusu.telefon")
        self._url = str(ayarlar.al(cfg, "akis_url"))
        self._acilis_zaman_asimi_s = float(ayarlar.al(cfg, "acilis_zaman_asimi_s"))
        self._kare_zaman_asimi_s = float(ayarlar.al(cfg, "kare_zaman_asimi_s"))
        self._yeniden_baglanma_s = float(ayarlar.al(cfg, "yeniden_baglanma_araligi_s"))
        self._ic_yolu = kalibrasyon.calib_koku() / str(ayarlar.al(cfg, "ic_dosyasi"))
        self._poz_yolu = kalibrasyon.calib_koku() / str(ayarlar.al(cfg, "poz_dosyasi"))

        dondurme = int(ayarlar.al(cfg, "dondurme_derece"))
        if dondurme not in _GECERLI_DONDURMELER:
            raise SurucuHatasi(
                f"dondurme_derece 0/90/180/270 olmali, verilen: {dondurme}"
            )
        self._dondurme_kodu = _GECERLI_DONDURMELER[dondurme]

        self._kilit = threading.Lock()
        self._son_kare: Kare | None = None
        self._son_kare_monotonik_s = 0.0
        self._okuyucu: threading.Thread | None = None
        self._durdur = threading.Event()
        self._acik = False

        # Sayaçlar (yalnız okuyucu iş parçacığı yazar, kilitle okunur).
        self._alinan_kare = 0
        self._kopma_sayisi = 0
        self._ilk_kare_zamani_s = 0.0

    # --- yaşam döngüsü ---------------------------------------------------

    def baglan(self) -> None:
        if self._acik:
            return
        self._durdur.clear()
        self._son_kare = None
        self._alinan_kare = 0
        self._kopma_sayisi = 0
        self._okuyucu = threading.Thread(
            target=self._oku_dongusu, name="telefon-kamera-okuyucu", daemon=True
        )
        self._okuyucu.start()
        self._acik = True

        bitis = time.monotonic() + self._acilis_zaman_asimi_s
        while time.monotonic() < bitis:
            with self._kilit:
                if self._son_kare is not None:
                    break
            time.sleep(0.01)
        else:
            self.kes()
            raise SurucuHatasi(
                f"telefon akisi {self._acilis_zaman_asimi_s} s icinde kare vermedi: "
                f"{self._url} (adb forward kurulu mu, IP Webcam 'Start server' acik mi?)"
            )
        loglama.olay(_kayitci, "telefon_kamera_baglandi", url=self._url)

    def kes(self) -> None:
        self._durdur.set()
        okuyucu = self._okuyucu
        if okuyucu is not None:
            okuyucu.join(timeout=self._yeniden_baglanma_s + 2.0)
        self._okuyucu = None
        self._acik = False
        loglama.olay(_kayitci, "telefon_kamera_kesildi", url=self._url)

    # --- veri ------------------------------------------------------------

    def kare_al(self) -> Kare:
        if not self._acik:
            raise SurucuHatasi("telefon kamerasi bagli degil")
        with self._kilit:
            kare = self._son_kare
            yas_s = time.monotonic() - self._son_kare_monotonik_s
        if kare is None or yas_s > self._kare_zaman_asimi_s:
            raise SurucuHatasi(
                f"telefon akisi durdu: son kare {yas_s:.1f} s once "
                f"(sinir {self._kare_zaman_asimi_s} s)"
            )
        return kare

    def ic_parametreler(self) -> IcParametreler:
        """Kalibrasyon dosyasından okunur; dosya yoksa HATA, tahmin yok.

        Çözünürlük akıştakiyle karşılaştırılır: kalibrasyon başka çözünürlükte
        yapıldıysa fx/fy/cx/cy sessizce yanlış olurdu.
        """
        ic = kalibrasyon.ic_parametreler_oku(self._ic_yolu)
        if ic is None:
            raise SurucuHatasi(
                f"telefon ic kalibrasyonu yok: {self._ic_yolu} "
                "(app/kalibrasyon_ic.py ile uretilir)"
            )
        kare = self.kare_al()
        yukseklik, genislik = kare.renk.shape[:2]
        if (ic.genislik, ic.yukseklik) != (genislik, yukseklik):
            raise SurucuHatasi(
                f"kalibrasyon {ic.genislik}x{ic.yukseklik} icin, akis "
                f"{genislik}x{yukseklik}: kalibrasyonu bu cozunurlukte yenile"
            )
        return ic

    def poz_al_dunyada(self) -> Poz:
        poz = kalibrasyon.sabit_kamera_pozu_oku(self._poz_yolu)
        if poz is None:
            raise SurucuHatasi(
                f"telefon poz kalibrasyonu yok: {self._poz_yolu} "
                "(app/kalibrasyon_tripod.py ile uretilir)"
            )
        return poz

    def istatistik(self) -> dict[str, float]:
        """Önizleme ve tanı için: alınan kare, ortalama fps, kopma sayısı."""
        with self._kilit:
            alinan = self._alinan_kare
            kopma = self._kopma_sayisi
            ilk = self._ilk_kare_zamani_s
        sure = max(time.monotonic() - ilk, 1e-9) if alinan else 0.0
        return {
            "alinan_kare": alinan,
            "ortalama_fps": (alinan / sure) if alinan else 0.0,
            "kopma_sayisi": kopma,
        }

    # --- arka plan okuyucu -----------------------------------------------

    def _oku_dongusu(self) -> None:
        while not self._durdur.is_set():
            yakalayici = cv2.VideoCapture(self._url)
            try:
                if not yakalayici.isOpened():
                    self._kopma_kaydet("acilamadi")
                else:
                    while not self._durdur.is_set():
                        basarili, goruntu = yakalayici.read()
                        if not basarili:
                            self._kopma_kaydet("okuma_basarisiz")
                            break
                        self._kare_kaydet(goruntu)
            finally:
                yakalayici.release()
            self._durdur.wait(self._yeniden_baglanma_s)

    def _kare_kaydet(self, goruntu) -> None:
        if self._dondurme_kodu is not None:
            goruntu = cv2.rotate(goruntu, self._dondurme_kodu)
        simdi = time.monotonic()
        kare = Kare(renk=goruntu, derinlik_m=None, zaman_damgasi_s=simdi)
        with self._kilit:
            if self._alinan_kare == 0:
                self._ilk_kare_zamani_s = simdi
            self._alinan_kare += 1
            self._son_kare = kare
            self._son_kare_monotonik_s = simdi

    def _kopma_kaydet(self, neden: str) -> None:
        with self._kilit:
            self._kopma_sayisi += 1
            sayi = self._kopma_sayisi
        loglama.uyari(_kayitci, "telefon_akisi_koptu", neden=neden, kopma_sayisi=sayi)
