"""Dedektör arayüzü — görüntüden nesne listesi üretir.

İki kural bu arayüzü şekillendirir (PROJE.md §4):

  1. **Dedektör piksel değil dünya koordinatı döndürür.** Tespit'te piksel
     alanı yoktur. Üst katman görüntüyü hiç görmez, koordinatla iş yapar.
  2. **Görüntü kodu robotu tanımaz.** Tespit'te "sonra kol şuraya gitsin"
     bilgisi yoktur; sıralama ve hareket kararı yetenek katmanına aittir.

bul() kamera nesnesi değil, kare + parametreler alır. Böylece dedektör
kaydedilmiş görüntülerle, simülatör hiç açılmadan test edilebilir ve aynı
dedektör sanal kamerada da gerçek kamerada da çalışır.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import Any, Mapping, Sequence

from driver.base import Pose
from driver.camera import Frame, Intrinsics

# Tespit tipleri. Yeni parça ailesi yeni tip getirebilir; mevcut olanlar
# değişmez.
KIND_PART = "part"
KIND_HOLE = "hole"

# Delik durumları (PROJE.md §2, adım 3).
STATE_EMPTY = "empty"
STATE_FILLED = "filled"
STATE_FAULTY = "faulty"


class DetectorError(Exception):
    """Görüntü işlenemedi ya da tespit için gereken bilgi eksik."""


@dataclass(frozen=True)
class Detection:
    """Görüntüde bulunan tek bir nesne.

    pose_in_world: nesnenin dünya çerçevesindeki pozu. Delikler için delik
        ağzının merkezi, plaka için plakanın merkezi ve açısıdır.
    guven: 0..1. Eşiğin altındaki tespitler üst katmanda elenir; eşik ayar
        dosyasındadır, burada değil.
    nitelikler: tipe özgü ek bilgi — delikte 'durum' (bos|dolu|hatali) ve
        'diameter_m', plakada 'delik_sayisi' gibi. Sözlük olması bilinçlidir:
        yeni parça tipi yeni alan getirdiğinde arayüz değişmez.
    """

    kind: str
    pose_in_world: Pose
    confidence: float
    attributes: Mapping[str, Any] = field(default_factory=dict)

    def state(self) -> str:
        """Delik tespitinin durumu. Belirtilmemişse 'hatali' sayılır.

        Sınıflandıramadığı deliği 'boş' sayan bir dedektör, kolu dolu deliğe
        gönderir. Bilinmeyen durum güvenli tarafa yuvarlanır.
        """
        return str(self.attributes.get("status", STATE_FAULTY))


class Detector(ABC):
    """Görüntüden nesne listesi üreten bileşen.

    Uygulamaları: klasik OpenCV, şablon eşleme, öğrenme tabanlı. Üst katman
    hangisinin bağlı olduğunu bilmez; ayar dosyası seçer.
    """

    @abstractmethod
    def find(
        self,
        frame: Frame,
        intrinsics_of: Intrinsics,
        camera_pose_in_world: Pose,
    ) -> Sequence[Detection]:
        """Karedeki nesneleri bulur ve dünya koordinatlarıyla döndürür.

        camera_pose_in_world, **bu kareyle aynı anda** alınmış poz olmalıdır;
        uçtaki kamerada kol hareket hâlindeyken sonradan sorulan poz görüntüyle
        uyuşmaz ve tespitler kayar.

        Nesne bulunamazsa boş liste döner — bu hata değildir, olağan bir
        sonuçtur (masa boş olabilir). Görüntü işlenemiyorsa DedektorHatasi
        yükseltilir.

        Dönen liste sıralı değildir; sıralama yetenek katmanının işidir.
        """
