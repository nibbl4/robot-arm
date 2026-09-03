"""Piksel ile dünya koordinatı arasındaki geçiş.

Dedektör piksel döndürmez, dünya koordinatı döndürür (PROJE.md §4). Bu modül
o çevrimi yapan tek yerdir; her dedektör kendi projeksiyonunu yazmaz.

Yöntem: **ışın-düzlem kesişimi.** Kameradan çıkan ışın, parçanın üst yüzeyini
temsil eden yatay düzlemle kesiştirilir. Derinlik tamponu bilerek
kullanılmaz — simülasyonda derinlik var ama gerçek ucuz USB kamerada
olmayacak. Simülasyonda çalışan yöntemin gerçekte de çalışması şarttır,
yoksa görüntü ekibi donanım gelince baştan yazmak zorunda kalır.

Kamera çerçevesi OpenCV düzenindedir: +X sağa, +Y aşağı, +Z bakış yönü.
"""

from __future__ import annotations

import math
from typing import Sequence

import cv2
import numpy as np

from driver.base import Poz
from driver.camera import IcParametreler
from kinematics import cerceveler


class ProjeksiyonHatasi(Exception):
    """Işın düzlemi kesmiyor ya da nokta kameranın arkasında kalıyor."""


# Işın düzleme bu değerden daha paralelse kesişim sayısal olarak anlamsızdır:
# çok küçük bir açı hatası kesişimi metrelerce kaydırır.
_ASGARI_EGIM = 1e-6


def piksel_isini(ic_parametreler: IcParametreler, piksel: Sequence[float]) -> np.ndarray:
    """Bir pikselden çıkan ışının kamera çerçevesindeki birim yön vektörü.

    piksel: (u, v) — u soldan sağa sütun, v yukarıdan aşağı satır.
    Piksel merkezleri tam sayıdır; alt piksel değerler kabul edilir.

    Gelen piksel **görüntüde ölçülen**, yani distorsiyonlu pikseldir; merceğin
    bozması burada geri alınır. Bu düzeltme atlanırsa hata simülasyonda
    görünmez (orada katsayılar sıfırdır) ama gerçek mercekte hata bütçesini
    tek başına yer: 640x480'de k1=-0.10 olan sıradan bir USB kamerada kare
    köşesindeki kayma 30 piksel, yani 0.38 mm/piksel ölçekte 11 mm'dir
    (bütçe 3.0 mm — PROJE.md §3).

    Katsayılar sıfırken cv2.undistortPoints ideal pinhole formülüyle bit
    düzeyinde aynı sonucu verir (ölçüldü), dolayısıyla simülasyon sayıları
    bu düzeltmeden etkilenmez.
    """
    bozuk = np.array([[[float(piksel[0]), float(piksel[1])]]], dtype=np.float64)
    duzeltilmis = cv2.undistortPoints(
        bozuk, ic_parametreler.matris(), ic_parametreler.distorsiyon_dizisi()
    ).reshape(2)

    yon = np.array([duzeltilmis[0], duzeltilmis[1], 1.0], dtype=np.float64)
    return yon / float(np.linalg.norm(yon))


def isin_dunyada(
    ic_parametreler: IcParametreler,
    kamera_pozu_dunyada: Poz,
    piksel: Sequence[float],
) -> tuple[np.ndarray, np.ndarray]:
    """Pikselin ışınını dünya çerçevesinde verir: (baslangic_m, birim_yon).

    Başlangıç kameranın optik merkezidir.
    """
    yon_kamerada = piksel_isini(ic_parametreler, piksel)
    yon_dunyada = np.array(
        cerceveler.yon_donustur(kamera_pozu_dunyada, yon_kamerada), dtype=np.float64
    )
    baslangic = np.array(kamera_pozu_dunyada.konum_m, dtype=np.float64)
    return baslangic, yon_dunyada


def duzleme_dusur(
    ic_parametreler: IcParametreler,
    kamera_pozu_dunyada: Poz,
    piksel: Sequence[float],
    duzlem_yuksekligi_m: float,
) -> tuple[float, float, float]:
    """Pikseli, z = duzlem_yuksekligi_m yatay düzlemi üzerinde dünya noktasına çevirir.

    Düzlem yüksekliği ayardan gelir: masa üstü + parça kalınlığı. Parçanın
    kalınlığı ihmal edilirse hata doğrudan ölçüme yansır — kamera eğik
    baktığında 6 mm kalınlık santimetrelerce yanal kaymaya dönüşür.

    Işın düzleme paralelse ya da düzlem kameranın arkasında kalıyorsa
    ProjeksiyonHatasi yükseltilir; sessizce uçuk bir koordinat dönmez.
    """
    baslangic, yon = isin_dunyada(ic_parametreler, kamera_pozu_dunyada, piksel)

    if abs(yon[2]) < _ASGARI_EGIM:
        raise ProjeksiyonHatasi(
            "isin duzleme paralel; bu pikselden duzlem uzerinde nokta bulunamaz"
        )

    mesafe = (duzlem_yuksekligi_m - baslangic[2]) / yon[2]
    if mesafe <= 0.0:
        raise ProjeksiyonHatasi(
            f"duzlem (z={duzlem_yuksekligi_m:.3f} m) kameranin arkasinda kaliyor"
        )

    nokta = baslangic + mesafe * yon
    return (float(nokta[0]), float(nokta[1]), float(nokta[2]))


def piksele_dusur(
    ic_parametreler: IcParametreler,
    kamera_pozu_dunyada: Poz,
    nokta_dunyada: Sequence[float],
) -> tuple[float, float]:
    """Dünya noktasının görüntüdeki yerini verir — duzleme_dusur'un tersi.

    Ölçüm, doğrulama ve görüntü üzerine işaret çizmek için kullanılır.
    Nokta kameranın arkasındaysa ProjeksiyonHatasi yükseltilir.
    """
    nokta_kamerada = cerceveler.nokta_donustur(
        cerceveler.ters(kamera_pozu_dunyada), nokta_dunyada
    )
    derinlik = nokta_kamerada[2]
    if derinlik <= _ASGARI_EGIM:
        raise ProjeksiyonHatasi("nokta kameranin arkasinda ya da tam merceginde")

    # Normalize düzlem koordinatları, sonra merceğin bozması UYGULANIR:
    # bu fonksiyon "nokta görüntüde nerede görünür" sorusunu cevaplıyor ve
    # gerçek görüntüde nokta bozulmuş yerde görünür. piksel_isini'nin tersi
    # olduğu için ikisi aynı modeli kullanmak zorundadır.
    x = nokta_kamerada[0] / derinlik
    y = nokta_kamerada[1] / derinlik
    x_bozuk, y_bozuk = _distorsiyonu_uygula(x, y, ic_parametreler.distorsiyon_dizisi())

    return (
        ic_parametreler.cx + ic_parametreler.fx * x_bozuk,
        ic_parametreler.cy + ic_parametreler.fy * y_bozuk,
    )


def _distorsiyonu_uygula(
    x: float, y: float, katsayilar: np.ndarray
) -> tuple[float, float]:
    """OpenCV'nin radyal + teğetsel distorsiyon modeli, ileri yönde.

    Kapalı formdur, iterasyon gerektirmez — ters yön (undistortPoints)
    iteratiftir. Katsayılar (k1, k2, p1, p2, k3) sırasındadır; eksik verilirse
    kalanı sıfır sayılır, hepsi sıfırsa nokta olduğu gibi döner.
    """
    dizi = np.zeros(5, dtype=np.float64)
    dizi[: len(katsayilar)] = np.asarray(katsayilar, dtype=np.float64).ravel()[:5]
    k1, k2, p1, p2, k3 = dizi

    r2 = x * x + y * y
    radyal = 1.0 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2
    return (
        x * radyal + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x),
        y * radyal + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y,
    )


def piksel_basina_metre(
    ic_parametreler: IcParametreler,
    kamera_pozu_dunyada: Poz,
    duzlem_yuksekligi_m: float,
) -> float:
    """Düzlem üzerinde bir pikselin kaç metreye karşılık geldiği (yaklaşık).

    Dedektörün "kaç piksellik daire arayayım" sorusunu ayar dosyasındaki
    milimetrik delik çapından cevaplaması için vardır: kodda piksel cinsinden
    eşik yazmak yerine gerçek ölçüden türetilir. Görüntünün merkezinde ve
    düzlemin kameraya dik olduğu varsayımıyla hesaplanır; eğik bakışta
    kenarlara doğru sapar.
    """
    yukseklik_farki = abs(kamera_pozu_dunyada.konum_m[2] - duzlem_yuksekligi_m)
    _, _, bakis = cerceveler.eksenler(kamera_pozu_dunyada)
    egim = abs(float(bakis[2]))
    if egim < _ASGARI_EGIM:
        raise ProjeksiyonHatasi("kamera duzleme paralel bakiyor; olcek tanimsiz")

    mesafe = yukseklik_farki / egim
    return mesafe / ic_parametreler.fy


def aci_farki_rad(sol: Sequence[float], sag: Sequence[float]) -> float:
    """İki yön vektörü arasındaki açı — ışın karşılaştırmalarında kullanılır."""
    sol_dizi = np.asarray(sol, dtype=np.float64)
    sag_dizi = np.asarray(sag, dtype=np.float64)
    capraz = float(np.linalg.norm(np.cross(sol_dizi, sag_dizi)))
    nokta = float(np.dot(sol_dizi, sag_dizi))
    return math.atan2(capraz, nokta)
