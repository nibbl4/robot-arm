"""Kamera arayüzü — sanal, USB ve endüstriyel kameralar aynı sözleşmeyi uygular.

Görüntü işleme katmanı hangi kameranın bağlı olduğunu bilmez; simülasyonda
yazılan dedektör gerçek kamerada değişiklik olmadan çalışır.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass

import numpy as np

from driver.base import Poz


@dataclass(frozen=True)
class IcParametreler:
    """Kameranın iç parametreleri (pinhole modeli).

    Odak uzaklıkları ve ana nokta piksel cinsindendir. Distorsiyon katsayıları
    OpenCV sırasıyla (k1, k2, p1, p2, k3) verilir; ideal kamerada hepsi sıfırdır.
    """

    fx: float
    fy: float
    cx: float
    cy: float
    genislik: int
    yukseklik: int
    distorsiyon: tuple[float, ...]

    def matris(self) -> np.ndarray:
        """OpenCV'nin beklediği 3x3 kamera matrisi K."""
        return np.array(
            [
                [self.fx, 0.0, self.cx],
                [0.0, self.fy, self.cy],
                [0.0, 0.0, 1.0],
            ],
            dtype=np.float64,
        )

    def distorsiyon_dizisi(self) -> np.ndarray:
        """OpenCV'nin beklediği distorsiyon katsayı dizisi."""
        return np.array(self.distorsiyon, dtype=np.float64)


@dataclass(frozen=True)
class Kare:
    """Bir kare görüntü.

    renk: (yukseklik, genislik, 3) uint8, **BGR** kanal sırası — OpenCV düzeni.
          cv2.imshow ve cv2.imwrite doğrudan kullanılabilir.
    derinlik_m: (yukseklik, genislik) float32, **metre** cinsinden. Derinlik
          veremeyen kamerada None'dur; üst katman None gelebileceğini varsayar.
    zaman_damgasi_s: karenin alındığı an, kameranın kendi zaman tabanında saniye.
    """

    renk: np.ndarray
    derinlik_m: np.ndarray | None
    zaman_damgasi_s: float


class Camera(ABC):
    """Kamera sürücüsü arayüzü.

    Tipik kullanım::

        with kamera:
            kare = kamera.kare_al()
            K = kamera.ic_parametreler().matris()
    """

    @abstractmethod
    def baglan(self) -> None:
        """Kamerayı açar. Zaten açıksa hata değildir."""

    @abstractmethod
    def kes(self) -> None:
        """Kamerayı kapatır ve kaynakları bırakır."""

    def __enter__(self) -> "Camera":
        self.baglan()
        return self

    def __exit__(self, *_) -> None:
        self.kes()

    @abstractmethod
    def kare_al(self) -> Kare:
        """Tek bir kare döndürür.

        Kamera bağlı değilse SurucuHatasi türevi bir hata yükseltir.
        """

    @abstractmethod
    def ic_parametreler(self) -> IcParametreler:
        """Kameranın iç parametrelerini döndürür.

        Değerler kalibrasyondan (gerçek kamera) ya da ayar dosyasındaki görüş
        açısı ve çözünürlükten (sanal kamera) gelir; kodda sabit değildir.
        """

    @abstractmethod
    def poz_al_dunyada(self) -> Poz:
        """Kameranın dış parametreleri: dünya çerçevesindeki pozu.

        Dedektör piksel değil dünya koordinatı döndürmek zorunda olduğu için
        (PROJE.md §4) bu bilgi arayüzün ayrılmaz parçasıdır. İç parametreler
        ışının kamera çerçevesindeki yönünü verir, bu poz onu dünyaya taşır.

        Kamera çerçevesi OpenCV düzenindedir: +X sağa, +Y aşağı, +Z bakış yönü.

        Değerin kaynağı uygulamaya göre değişir, sözleşme değişmez:
          - sanal kamera: simülasyondan tam olarak bilinir
          - gerçek sabit kamera: el-göz kalibrasyon dosyasından okunur
          - gerçek uçtaki kamera: kalibrasyonla bulunan montaj ofseti, anlık
            robot durumuyla birleştirilerek hesaplanır

        Uçtaki kamerada dönen değer koldan bağımsız değildir: çağrıldığı andaki
        robot durumunu yansıtır. Bir kareyi dünyaya taşırken o kareyle **aynı
        anda** alınmış poz kullanılmalıdır; kol hareket hâlindeyken sonradan
        sorulan poz görüntüyle uyuşmaz.
        """
