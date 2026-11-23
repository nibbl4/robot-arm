"""Telefon kamerası sürücüsü — sahte MJPEG akışıyla, telefon gerekmeden.

Sahte sunucu IP Webcam'in yaptığını yapar: `multipart/x-mixed-replace`
içinde JPEG kareleri. Her karenin rengi sayaçla değişir, böylece testler
"en son kare mi, eski mi" sorusunu görüntünün kendisinden okur.
"""

from __future__ import annotations

import copy
import http.server
import threading
import time

import cv2
import numpy as np
import pytest

from common import ayarlar, fabrika, kalibrasyon
from driver.base import SurucuHatasi
from driver.camera import IcParametreler
from driver.telefon_kamera import TelefonKamera

_GENISLIK, _YUKSEKLIK = 320, 240


class _SahteTelefon:
    """Kare üreten yerel HTTP sunucusu; akışı durdurabilir, kesebilir."""

    def __init__(self, fps: float = 30.0) -> None:
        self.fps = fps
        self.akiyor = threading.Event()
        self.akiyor.set()
        self.baglanti_sayisi = 0
        self._kes = threading.Event()
        sahip = self

        class Isleyici(http.server.BaseHTTPRequestHandler):
            def log_message(self, *_):  # test çıktısını kirletme
                pass

            def do_GET(self):  # noqa: N802
                sahip.baglanti_sayisi += 1
                self.send_response(200)
                self.send_header(
                    "Content-Type", "multipart/x-mixed-replace; boundary=kare"
                )
                self.end_headers()
                sayac = 0
                try:
                    while not sahip._kes.is_set():
                        if sahip.akiyor.is_set():
                            sayac += 1
                            goruntu = np.full(
                                (_YUKSEKLIK, _GENISLIK, 3), sayac % 250, np.uint8
                            )
                            # Sol üst köşeye işaret: dönme testi için.
                            goruntu[:20, :40] = (0, 0, 255)
                            _, jpeg = cv2.imencode(".jpg", goruntu)
                            veri = jpeg.tobytes()
                            self.wfile.write(
                                b"--kare\r\nContent-Type: image/jpeg\r\n"
                                + f"Content-Length: {len(veri)}\r\n\r\n".encode()
                                + veri
                                + b"\r\n"
                            )
                            self.wfile.flush()
                        time.sleep(1.0 / sahip.fps)
                except (BrokenPipeError, ConnectionResetError):
                    pass

        self._sunucu = http.server.ThreadingHTTPServer(("127.0.0.1", 0), Isleyici)
        self._sunucu.daemon_threads = True
        self.url = f"http://127.0.0.1:{self._sunucu.server_address[1]}/video"
        threading.Thread(target=self._sunucu.serve_forever, daemon=True).start()

    def kapat(self) -> None:
        self._kes.set()
        self._sunucu.shutdown()
        self._sunucu.server_close()


@pytest.fixture
def telefon():
    sahte = _SahteTelefon()
    yield sahte
    sahte.kapat()


def _cfg(url: str, tmp_path, **telefon_ayari) -> dict:
    cfg = copy.deepcopy(ayarlar.yukle("cell.yaml"))
    cfg["kamera_surucusu"]["tip"] = "telefon"
    t = cfg["kamera_surucusu"]["telefon"]
    t["akis_url"] = url
    t["acilis_zaman_asimi_s"] = 5.0
    t["kare_zaman_asimi_s"] = 0.6
    t["yeniden_baglanma_araligi_s"] = 0.2
    t.update(telefon_ayari)
    return cfg


@pytest.fixture
def calib_dizini(tmp_path, monkeypatch):
    """Gerçek config/calib'e dokunmadan kalibrasyon dosyası koymak için."""
    monkeypatch.setattr(kalibrasyon, "calib_koku", lambda: tmp_path)
    return tmp_path


def test_fabrika_telefon_tipini_kurar(telefon, tmp_path):
    kamera = fabrika.kamera_yap(_cfg(telefon.url, tmp_path))
    assert isinstance(kamera, TelefonKamera)


def test_kare_alinir_bgr_ve_derinliksiz(telefon, tmp_path):
    with TelefonKamera(_cfg(telefon.url, tmp_path)) as kamera:
        kare = kamera.kare_al()
    assert kare.renk.shape == (_YUKSEKLIK, _GENISLIK, 3)
    assert kare.renk.dtype == np.uint8
    assert kare.derinlik_m is None


def test_kare_al_en_son_kareyi_verir_eskiyi_degil(telefon, tmp_path):
    """OpenCV tamponunun eski kare vermesine karşı asıl test.

    Okuyucu akışı sürekli boşalttığı için, 1 s sonra alınan kare sayaçta
    ~30 kare ilerlemiş olmalı; tamponlu doğrudan okuma birkaç kare ilerlerdi.
    """
    with TelefonKamera(_cfg(telefon.url, tmp_path)) as kamera:
        ilk = int(kamera.kare_al().renk[100, 200, 0])
        time.sleep(1.0)
        sonra = int(kamera.kare_al().renk[100, 200, 0])
    ilerleme = (sonra - ilk) % 250
    assert ilerleme >= 15, f"kare yalniz {ilerleme} ilerledi: eski kare veriliyor"


def test_akis_durursa_kare_al_hata_verir(telefon, tmp_path):
    with TelefonKamera(_cfg(telefon.url, tmp_path)) as kamera:
        kamera.kare_al()
        telefon.akiyor.clear()
        time.sleep(1.0)  # kare_zaman_asimi_s = 0.6
        with pytest.raises(SurucuHatasi, match="durdu"):
            kamera.kare_al()
        telefon.akiyor.set()
        time.sleep(0.5)
        kamera.kare_al()  # akış dönünce kendiliğinden toparlar


def test_baglanti_kopunca_yeniden_baglanir(tmp_path):
    sahte = _SahteTelefon()
    try:
        with TelefonKamera(_cfg(sahte.url, tmp_path)) as kamera:
            kamera.kare_al()
            sahte._kes.set()  # bu akış biter, sunucu ayakta
            time.sleep(0.5)
            sahte._kes.clear()  # yeni bağlantılar tekrar akar
            bitis = time.monotonic() + 5.0
            while time.monotonic() < bitis and sahte.baglanti_sayisi < 2:
                time.sleep(0.05)
            assert sahte.baglanti_sayisi >= 2
            assert kamera.istatistik()["kopma_sayisi"] >= 1
            time.sleep(0.5)
            kamera.kare_al()
    finally:
        sahte.kapat()


def test_sunucu_yoksa_baglan_anlamli_hata_verir(tmp_path):
    cfg = _cfg("http://127.0.0.1:1/video", tmp_path, acilis_zaman_asimi_s=0.8)
    kamera = TelefonKamera(cfg)
    with pytest.raises(SurucuHatasi, match="adb forward"):
        kamera.baglan()


def test_bagli_degilken_kare_al_hata_verir(telefon, tmp_path):
    with pytest.raises(SurucuHatasi, match="bagli degil"):
        TelefonKamera(_cfg(telefon.url, tmp_path)).kare_al()


@pytest.mark.parametrize(
    "derece,beklenen_sekil",
    [(0, (240, 320)), (90, (320, 240)), (180, (240, 320)), (270, (320, 240))],
)
def test_dondurme(telefon, tmp_path, derece, beklenen_sekil):
    with TelefonKamera(_cfg(telefon.url, tmp_path, dondurme_derece=derece)) as k:
        goruntu = k.kare_al().renk
    assert goruntu.shape[:2] == beklenen_sekil
    # Kırmızı işaret sol üstteydi; döndürmeyle köşe değişir.
    kirmizi = (goruntu[:, :, 2] > 200) & (goruntu[:, :, 0] < 60)
    satir, sutun = np.nonzero(kirmizi)
    yuk, gen = goruntu.shape[:2]
    konum = ("alt" if satir.mean() > yuk / 2 else "ust",
             "sag" if sutun.mean() > gen / 2 else "sol")
    assert konum == {
        0: ("ust", "sol"),
        90: ("ust", "sag"),
        180: ("alt", "sag"),
        270: ("alt", "sol"),
    }[derece]


def test_gecersiz_dondurme_reddedilir(telefon, tmp_path):
    with pytest.raises(SurucuHatasi, match="dondurme_derece"):
        TelefonKamera(_cfg(telefon.url, tmp_path, dondurme_derece=45))


def test_kalibrasyon_yoksa_ic_ve_poz_hata_verir(telefon, tmp_path, calib_dizini):
    with TelefonKamera(_cfg(telefon.url, tmp_path)) as kamera:
        with pytest.raises(SurucuHatasi, match="ic kalibrasyonu yok"):
            kamera.ic_parametreler()
        with pytest.raises(SurucuHatasi, match="poz kalibrasyonu yok"):
            kamera.poz_al_dunyada()


def test_ic_parametreler_cozunurluk_uyusmazligini_yakalar(
    telefon, tmp_path, calib_dizini
):
    ic = IcParametreler(
        fx=300.0, fy=300.0, cx=160.0, cy=120.0,
        genislik=1280, yukseklik=720, distorsiyon=(0.0,) * 5,
    )
    kalibrasyon.ic_parametreler_yaz(ic, 0.3, 20, calib_dizini / "telefon_ic.yaml")
    with TelefonKamera(_cfg(telefon.url, tmp_path)) as kamera:
        with pytest.raises(SurucuHatasi, match="cozunurlukte yenile"):
            kamera.ic_parametreler()


def test_ic_parametreler_dosyadan_okunur(telefon, tmp_path, calib_dizini):
    ic = IcParametreler(
        fx=300.0, fy=301.0, cx=160.0, cy=120.0,
        genislik=_GENISLIK, yukseklik=_YUKSEKLIK, distorsiyon=(0.1, 0, 0, 0, 0),
    )
    kalibrasyon.ic_parametreler_yaz(ic, 0.3, 20, calib_dizini / "telefon_ic.yaml")
    with TelefonKamera(_cfg(telefon.url, tmp_path)) as kamera:
        okunan = kamera.ic_parametreler()
    assert okunan.fx == pytest.approx(300.0)
    assert okunan.fy == pytest.approx(301.0)


def test_poz_dosyadan_okunur(telefon, tmp_path, calib_dizini):
    (calib_dizini / "telefon_poz.yaml").write_text(
        "kamera_poz:\n  konum_m: [0.1, 0.2, 0.5]\n  yonelim_quat: [1.0, 0.0, 0.0, 0.0]\n",
        encoding="utf-8",
    )
    with TelefonKamera(_cfg(telefon.url, tmp_path)) as kamera:
        poz = kamera.poz_al_dunyada()
    assert poz.konum_m == (0.1, 0.2, 0.5)
    assert poz.yonelim_quat == (1.0, 0.0, 0.0, 0.0)
