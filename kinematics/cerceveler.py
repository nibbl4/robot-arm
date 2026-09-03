"""Koordinat çerçeveleri arasındaki dönüşümler — tek merkezi yer.

PROJE.md §4: "Dönüşümler tek merkezi yerde tutulur." Bu modül o yerdir.
Sürücü, kamera ve dedektör aynı matematiği kendi içinde tekrar etmez.

Tanımlı çerçeveler: dunya, robot_tabani, uc, kamera, tepsi, parca.
Her poz hangi çerçevede olduğunu değişken adında taşır.

Modül saf NumPy'dır; PyBullet'e bağımlı **değildir**. Gerçek donanımda
simülatör kurulu olmayacak ama bu dönüşümler yine gerekecek.

Poz'un anlamı: bir çerçevenin, üst çerçevesi içindeki yeri. ``uc_pozu_dunyada``
hem "ucun dünyadaki pozu" hem de "uç çerçevesindeki bir noktayı dünyaya taşıyan
dönüşüm" demektir. İkisi aynı şeydir; bu modülün tamamı bu okumaya dayanır.
"""

from __future__ import annotations

from typing import Sequence

import numpy as np

from driver.base import Poz

BIRIM = Poz(konum_m=(0.0, 0.0, 0.0), yonelim_quat=(0.0, 0.0, 0.0, 1.0))


def carp(dis_poz: Poz, ic_poz: Poz) -> Poz:
    """İki dönüşümü zincirler.

    carp(uc_pozu_dunyada, kamera_pozu_ucta) -> kamera_pozu_dunyada

    Yani ikinci argüman, birincinin çerçevesinde ifade edilmiştir; sonuç
    birincinin çerçevesinin üstündedir.
    """
    donmus_konum = _dondur(dis_poz.yonelim_quat, ic_poz.konum_m)
    return Poz(
        konum_m=tuple(float(d + i) for d, i in zip(dis_poz.konum_m, donmus_konum)),
        yonelim_quat=_quat_carp(dis_poz.yonelim_quat, ic_poz.yonelim_quat),
    )


def ters(poz: Poz) -> Poz:
    """Dönüşümün tersini verir.

    ters(kamera_pozu_dunyada) -> dünyayı kamera çerçevesine taşıyan dönüşüm.
    """
    ters_quat = _quat_es(poz.yonelim_quat)
    donmus_konum = _dondur(ters_quat, poz.konum_m)
    return Poz(
        konum_m=tuple(float(-bilesen) for bilesen in donmus_konum),
        yonelim_quat=ters_quat,
    )


def cerceveye_al(poz_ust_cercevede: Poz, hedef_cerceve_pozu_ustte: Poz) -> Poz:
    """Bir pozu üst çerçeveden başka bir çerçeveye taşır.

    cerceveye_al(parca_pozu_dunyada, robot_tabani_pozu_dunyada)
        -> parca_pozu_robot_tabaninda
    """
    return carp(ters(hedef_cerceve_pozu_ustte), poz_ust_cercevede)


def nokta_donustur(poz: Poz, nokta_m: Sequence[float]) -> tuple[float, float, float]:
    """Tek bir noktayı dönüşümden geçirir (yönelimi olmayan koordinat için).

    nokta_donustur(kamera_pozu_dunyada, nokta_kamerada) -> nokta_dunyada
    """
    donmus = _dondur(poz.yonelim_quat, nokta_m)
    return tuple(float(k + d) for k, d in zip(poz.konum_m, donmus))


def yon_donustur(poz: Poz, yon: Sequence[float]) -> tuple[float, float, float]:
    """Bir yön vektörünü döndürür; öteleme uygulanmaz.

    Işın yönü, yüzey normali gibi büyüklükler için kullanılır.
    """
    return tuple(float(bilesen) for bilesen in _dondur(poz.yonelim_quat, yon))


def donme_matrisi(poz: Poz) -> np.ndarray:
    """Pozun 3x3 dönme matrisi. Sütunları çerçevenin x, y, z eksenleridir."""
    x, y, z, w = poz.yonelim_quat
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def eksenler(poz: Poz) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Çerçevenin x, y, z birim eksenlerini üst çerçevede verir.

    Kamera çerçevesi OpenCV düzenindedir (+X sağa, +Y aşağı, +Z bakış yönü);
    bakış yönü için z ekseni kullanılır.
    """
    matris = donme_matrisi(poz)
    return matris[:, 0], matris[:, 1], matris[:, 2]


# --- kuaterniyon matematiği (x, y, z, w sırası — PyBullet ile aynı) --------


def _quat_carp(
    sol: Sequence[float],
    sag: Sequence[float],
) -> tuple[float, float, float, float]:
    x1, y1, z1, w1 = sol
    x2, y2, z2, w2 = sag
    return (
        float(w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2),
        float(w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2),
        float(w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2),
        float(w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2),
    )


def _quat_es(quat: Sequence[float]) -> tuple[float, float, float, float]:
    """Birim kuaterniyonun eşleniği — tersi ile aynıdır."""
    x, y, z, w = quat
    return (float(-x), float(-y), float(-z), float(w))


def _dondur(quat: Sequence[float], vektor: Sequence[float]) -> tuple[float, float, float]:
    """Vektörü kuaterniyonla döndürür: v' = q v q*."""
    x, y, z, w = quat
    vx, vy, vz = (float(bilesen) for bilesen in vektor)

    # v' = v + 2w(u x v) + 2(u x (u x v)),  u = (x, y, z)
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (
        vx + w * tx + (y * tz - z * ty),
        vy + w * ty + (z * tx - x * tz),
        vz + w * tz + (x * ty - y * tx),
    )
