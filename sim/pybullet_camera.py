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

from common import ayarlar
from common import log as loglama
from driver.base import Poz, RobotDriver, SurucuHatasi
from driver.camera import Camera, IcParametreler, Kare
from kinematics import cerceveler

_kayitci = logging.getLogger(__name__)

_MOD_SABIT = "sabit"
_MOD_UCTA = "ucta"
_OLUSTURUCU_TINY = "tiny"
_OLUSTURUCU_OPENGL = "opengl"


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
        hucre_cfg: dict[str, Any],
        istemci: bullet_client.BulletClient,
        kol: RobotDriver | None = None,
    ) -> None:
        self._hucre_cfg = hucre_cfg
        self._istemci = istemci
        self._kol = kol
        self._acik = False

        self._mod = str(ayarlar.al(hucre_cfg, "kamera.mod"))
        if self._mod not in (_MOD_SABIT, _MOD_UCTA):
            raise SurucuHatasi(f"bilinmeyen kamera modu: {self._mod}")
        if self._mod == _MOD_UCTA and kol is None:
            raise SurucuHatasi("ucta modundaki kamera bir RobotDriver ister")

        self._genislik = int(ayarlar.al(hucre_cfg, "kamera.cozunurluk.genislik"))
        self._yukseklik = int(ayarlar.al(hucre_cfg, "kamera.cozunurluk.yukseklik"))
        self._gorus_acisi_derece = float(
            ayarlar.al(hucre_cfg, "kamera.gorus_acisi_dikey_derece")
        )
        self._yakin_m = float(ayarlar.al(hucre_cfg, "kamera.yakin_duzlem_m"))
        self._uzak_m = float(ayarlar.al(hucre_cfg, "kamera.uzak_duzlem_m"))
        self._derinlik_ver = bool(ayarlar.al(hucre_cfg, "kamera.derinlik_ver"))
        self._olusturucu = self._olusturucuyu_coz(
            str(ayarlar.al(hucre_cfg, "kamera.olusturucu"))
        )

    # --- yaşam döngüsü ---------------------------------------------------

    def baglan(self) -> None:
        self._acik = True
        loglama.olay(
            _kayitci,
            "kamera_baglandi",
            ad=ayarlar.al(self._hucre_cfg, "kamera.ad"),
            mod=self._mod,
            genislik=self._genislik,
            yukseklik=self._yukseklik,
        )

    def kes(self) -> None:
        self._acik = False
        loglama.olay(_kayitci, "kamera_kesildi", ad=ayarlar.al(self._hucre_cfg, "kamera.ad"))

    # --- veri ------------------------------------------------------------

    def ic_parametreler(self) -> IcParametreler:
        """İç parametreler görüş açısı ve çözünürlükten türetilir.

        Render ile iç parametreler aynı ayarlardan üretildiği için ikisi
        tanım gereği tutarlıdır. Simülasyon ideal pinhole olduğundan
        distorsiyon sıfırdır.
        """
        odak_y = (self._yukseklik / 2.0) / math.tan(
            math.radians(self._gorus_acisi_derece) / 2.0
        )
        # Asal nokta ideal merkezde değil: render'ın satır düzeninden gelen
        # ölçülmüş bir kayma var (cell.yaml'daki açıklamaya bakınız). Kayma
        # burada uygulanır çünkü oluşturucunun davranışını bilen katman
        # burasıdır; projeksiyon matematiği ve dedektör bundan habersiz kalır.
        kayma_u, kayma_v = ayarlar.al(self._hucre_cfg, "kamera.asal_nokta_kaymasi_piksel")
        return IcParametreler(
            fx=odak_y,  # kare piksel varsayımı
            fy=odak_y,
            cx=self._genislik / 2.0 + float(kayma_u),
            cy=self._yukseklik / 2.0 + float(kayma_v),
            genislik=self._genislik,
            yukseklik=self._yukseklik,
            distorsiyon=(0.0, 0.0, 0.0, 0.0, 0.0),
        )

    def poz_al_dunyada(self) -> Poz:
        """Kameranın dünya çerçevesindeki pozu.

        Simülasyonda tam olarak bilinir: sabit modda ayar dosyasından, uçta
        modunda kolun anlık durumundan hesaplanır. Gerçek kamerada aynı değer
        el-göz kalibrasyonundan gelecek; arayüz aynı kalır.
        """
        if self._mod == _MOD_SABIT:
            return self._poz_ayardan(ayarlar.al(self._hucre_cfg, "kamera.sabit.poz_dunyada"))

        # 'ucta': FLANŞ pozu robot tabanı çerçevesinde gelir, dünyaya taşınır,
        # sonra braket ofseti eklenir.
        #
        # OFSET FLANŞA GÖREDİR, TCP'YE GÖRE DEĞİL. Braket flanşa cıvatalanır;
        # uçtaki alet değiştiğinde kamera kıpırdamaz. Bu kod bir zamanlar
        # TCP'ye zincirleniyordu ve o hâliyle "tornavida ucunu 60 mm'den
        # 200 mm'ye çıkar" gibi bir ayar değişikliği kamerayı da 140 mm
        # oynatıyordu — gerçekte braket yerinde durduğu hâlde.
        assert self._kol is not None
        flans_pozu_dunyada = cerceveler.carp(
            self._robot_tabani_dunyada(),
            self._kol.durum_al().flans_pozu_robot_tabaninda,
        )
        ofset_flans_cercevesinde = self._poz_ayardan(
            ayarlar.al(self._hucre_cfg, "kamera.ucta.ofset_flans_cercevesinde")
        )
        return cerceveler.carp(flans_pozu_dunyada, ofset_flans_cercevesinde)

    def kare_al(self) -> Kare:
        if not self._acik:
            raise SurucuHatasi("kamera bagli degil; once baglan() cagirilmali")

        # Poz ve görüntü aynı anda alınır; kol hareket hâlindeyken ikisinin
        # arası açılırsa dünya koordinatları kayar.
        kamera_pozu_dunyada = self.poz_al_dunyada()
        gorus_matrisi = self._gorus_matrisi(kamera_pozu_dunyada)
        izdusum_matrisi = self._istemci.computeProjectionMatrixFOV(
            fov=self._gorus_acisi_derece,
            aspect=self._genislik / self._yukseklik,
            nearVal=self._yakin_m,
            farVal=self._uzak_m,
        )

        _, _, renk_rgba, derinlik_tamponu, _ = self._istemci.getCameraImage(
            width=self._genislik,
            height=self._yukseklik,
            viewMatrix=gorus_matrisi,
            projectionMatrix=izdusum_matrisi,
            renderer=self._olusturucu,
        )

        renk = np.reshape(
            np.asarray(renk_rgba, dtype=np.uint8),
            (self._yukseklik, self._genislik, 4),
        )
        renk_bgr = np.ascontiguousarray(renk[:, :, [2, 1, 0]])  # RGBA -> BGR

        derinlik_m = None
        if self._derinlik_ver:
            derinlik_m = self._derinligi_metreye_cevir(derinlik_tamponu)

        return Kare(
            renk=renk_bgr,
            derinlik_m=derinlik_m,
            zaman_damgasi_s=self._zaman_damgasi_s(),
        )

    # --- iç yardımcılar ---------------------------------------------------

    def _gorus_matrisi(self, kamera_pozu_dunyada: Poz) -> list[float]:
        """Kamera pozundan PyBullet görüş matrisini üretir.

        Kamera çerçevesi OpenCV düzenindedir (+Z bakış, +Y aşağı); PyBullet
        ise göz/hedef/yukarı vektörü ister. Dönüş matrisinin sütunları bu
        vektörleri verir.
        """
        _, asagi, ileri = cerceveler.eksenler(kamera_pozu_dunyada)

        goz = kamera_pozu_dunyada.konum_m
        hedef = tuple(g + i for g, i in zip(goz, ileri))
        yukari = tuple(-bilesen for bilesen in asagi)
        return self._istemci.computeViewMatrix(
            cameraEyePosition=goz,
            cameraTargetPosition=hedef,
            cameraUpVector=yukari,
        )

    def _derinligi_metreye_cevir(self, derinlik_tamponu: Any) -> np.ndarray:
        """OpenGL derinlik tamponunu metre cinsine açar."""
        tampon = np.reshape(
            np.asarray(derinlik_tamponu, dtype=np.float32),
            (self._yukseklik, self._genislik),
        )
        yakin, uzak = self._yakin_m, self._uzak_m
        return (uzak * yakin) / (uzak - (uzak - yakin) * tampon)

    def _zaman_damgasi_s(self) -> float:
        """Kare zamanı.

        Kol verilmişse onun sim zamanı kullanılır; böylece görüntü ile robot
        durumu aynı zaman tabanında karşılaştırılabilir. Kol yoksa kameranın
        kendi monoton saati kullanılır.
        """
        if self._kol is not None:
            return self._kol.durum_al().zaman_damgasi_s
        return time.monotonic()

    def _robot_tabani_dunyada(self) -> Poz:
        return self._poz_ayardan(ayarlar.al(self._hucre_cfg, "hucre.robot_tabani_dunyada"))

    @staticmethod
    def _poz_ayardan(poz_cfg: dict[str, Any]) -> Poz:
        return Poz.rpy_den(ayarlar.al(poz_cfg, "konum_m"), ayarlar.al(poz_cfg, "rpy_rad"))

    @staticmethod
    def _olusturucuyu_coz(ad: str) -> int:
        if ad == _OLUSTURUCU_TINY:
            return pb.ER_TINY_RENDERER
        if ad == _OLUSTURUCU_OPENGL:
            return pb.ER_BULLET_HARDWARE_OPENGL
        raise SurucuHatasi(f"bilinmeyen kamera olusturucusu: {ad}")
