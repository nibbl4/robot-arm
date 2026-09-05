"""El-göz denkleminin çözümü: AX = XB (Tsai-Lenz).

Aranan X, **kameranın uç çerçevesindeki pozudur**. Doğrudan ölçülemez:
kimse kameranın merceğinin optik merkezini kumpasla bulamaz. Ama dolaylı
olarak çözülebilir — kol bilinen miktarlarda hareket ederken kamera sabit bir
hedefi izlerse, iki hareket zinciri arasındaki tutarsızlık X'i verir.

NEDEN KENDİMİZ YAZIYORUZ: OpenCV 5.0'da `cv2.calibrateHandEye` Python
bağlarından kaldırılmış (CALIB_HAND_EYE_* sabitleri duruyor ama fonksiyon
yok). Seçenekler sabitlenmiş bir bağımlılığı düşürmek ya da algoritmayı
yazmaktı; ikincisi seçildi çünkü doğru cevap simülasyonda **biliniyor** ve
uygulama sentetik veriyle tam olarak sınanabiliyor (PROJE.md §14).

Yöntem, Tsai & Lenz (1989): önce dönme, sonra öteleme. Dönme çözülmeden
öteleme çözülemez — öteleme denklemi dönmeyi girdi olarak alır.

SINIRI: çözüm, kolun **dönme** çeşitliliğine dayanır. Bütün kareler aynı
yönelimden alınırsa denklem tek türlü değildir ve sonuç gürültüye oturur.
Bu yüzden çağıran taraf pozları eğim bakımından çeşitlendirmek zorundadır.
"""

from __future__ import annotations

import math
from typing import Sequence

import numpy as np

from driver.base import Poz, SurucuHatasi
from kinematics import cerceveler


class ElGozHatasi(SurucuHatasi):
    """El-göz denklemi çözülemedi: veri yetersiz ya da dönme çeşitliliği yok."""


# Bir poz çiftinin dönme farkı bu açının altındaysa denkleme katkısı
# gürültüden ibarettir ve çözümü bozar. Tsai-Lenz'in bilinen davranışı:
# neredeyse paralel dönme eksenleri katsayı matrisini tekilleştirir.
_ASGARI_DONME_RAD = math.radians(5.0)

# Üst sınır: 180 dereceye yakın dönmede Rodrigues gösterimi tekilleşir
# (antisimetrik kısım sıfıra gider). Böyle çiftler ELENİR, hata verilmez —
# çok pozlu bir taramada iyi çift boldur ve tek bir uç çift yüzünden bütün
# kalibrasyonu düşürmek yanlış olur.
_AZAMI_DONME_RAD = math.radians(175.0)


def coz(
    braket_pozlari_tabanda: Sequence[Poz],
    tahta_pozlari_kamerada: Sequence[Poz],
) -> Poz:
    """Kameranın uç çerçevesindeki pozunu çözer.

    braket_pozlari_tabanda: her karede ucun robot tabanındaki pozu (koldan)
    tahta_pozlari_kamerada: her karede tahtanın kameradaki pozu (solvePnP'den)

    İkisi aynı sırada ve aynı uzunlukta olmak zorundadır; i'inci poz ile
    i'inci tahta pozu AYNI kareye ait olmalıdır. Karışırlarsa çözüm sessizce
    anlamsız çıkar — bu yüzden uzunluk denetimi burada yapılır.
    """
    if len(braket_pozlari_tabanda) != len(tahta_pozlari_kamerada):
        raise ElGozHatasi(
            f"poz sayilari uyusmuyor: {len(braket_pozlari_tabanda)} braket, "
            f"{len(tahta_pozlari_kamerada)} tahta"
        )
    if len(braket_pozlari_tabanda) < 3:
        raise ElGozHatasi(f"en az 3 poz gerekir, {len(braket_pozlari_tabanda)} verildi")

    braket = [_matris(poz) for poz in braket_pozlari_tabanda]
    tahta = [_matris(poz) for poz in tahta_pozlari_kamerada]

    # Hareket çiftleri: A braket hareketi, B kamera hareketi.
    # Hedef tabanda sabit olduğu için  braket_i X tahta_i = braket_j X tahta_j,
    # yani (braket_j^-1 braket_i) X = X (tahta_j tahta_i^-1).
    hareketler: list[tuple[np.ndarray, np.ndarray]] = []
    for i in range(len(braket)):
        for j in range(i + 1, len(braket)):
            A = np.linalg.inv(braket[j]) @ braket[i]
            B = tahta[j] @ np.linalg.inv(tahta[i])
            aci = _donme_acisi(A[:3, :3])
            if not (_ASGARI_DONME_RAD <= aci <= _AZAMI_DONME_RAD):
                continue
            hareketler.append((A, B))

    if len(hareketler) < 2:
        raise ElGozHatasi(
            "yeterli donme cesitliligi yok: pozlar birbirine fazla benziyor"
        )

    donme = _donmeyi_coz(hareketler)
    oteleme = _otelemeyi_coz(hareketler, donme)
    return cerceveler.matristen(donme, oteleme)


# --- dönme ---------------------------------------------------------------


def _donmeyi_coz(hareketler: Sequence[tuple[np.ndarray, np.ndarray]]) -> np.ndarray:
    """Tsai-Lenz dönme adımı.

    Her hareket çifti için dönmeler "değiştirilmiş Rodrigues" vektörüne
    çevrilir (P = 2 sin(teta/2) * eksen) ve şu doğrusal denklem kurulur:

        skew(P_A + P_B) P' = P_B - P_A

    Bütün çiftler üst üste yığılıp en küçük karelerle çözülür; tek bir çift
    yeterli olmadığı için (üç bilinmeyen, çift başına üç denklemin rütbesi 2)
    en az iki bağımsız çift şarttır.
    """
    katsayilar: list[np.ndarray] = []
    sagtaraf: list[np.ndarray] = []
    for A, B in hareketler:
        pa = _rodrigues_vektoru(A[:3, :3])
        pb = _rodrigues_vektoru(B[:3, :3])
        katsayilar.append(_capraz(pa + pb))
        sagtaraf.append(pb - pa)

    cozum, *_ = np.linalg.lstsq(np.vstack(katsayilar), np.hstack(sagtaraf), rcond=None)

    # Ölçek geri alınır: P' -> P -> R
    olcek = 2.0 * cozum / math.sqrt(1.0 + float(np.dot(cozum, cozum)))
    kare = float(np.dot(olcek, olcek))
    if kare > 4.0:
        raise ElGozHatasi("donme cozumu gecersiz; veri tutarsiz")

    return (
        (1.0 - kare / 2.0) * np.eye(3)
        + 0.5 * (np.outer(olcek, olcek) + math.sqrt(4.0 - kare) * _capraz(olcek))
    )


def _otelemeyi_coz(
    hareketler: Sequence[tuple[np.ndarray, np.ndarray]], donme: np.ndarray
) -> np.ndarray:
    """Dönme bilindikten sonra öteleme doğrusaldır: (R_A - I) t = R_X t_B - t_A."""
    katsayilar: list[np.ndarray] = []
    sagtaraf: list[np.ndarray] = []
    for A, B in hareketler:
        katsayilar.append(A[:3, :3] - np.eye(3))
        sagtaraf.append(donme @ B[:3, 3] - A[:3, 3])

    cozum, *_ = np.linalg.lstsq(np.vstack(katsayilar), np.hstack(sagtaraf), rcond=None)
    return cozum


# --- küçük yardımcılar ----------------------------------------------------


def _matris(poz: Poz) -> np.ndarray:
    """Pozun 4x4 homojen dönüşüm matrisi."""
    matris = np.eye(4)
    matris[:3, :3] = cerceveler.donme_matrisi(poz)
    matris[:3, 3] = np.asarray(poz.konum_m, dtype=np.float64)
    return matris


def _donme_acisi(donme: np.ndarray) -> float:
    """Dönme matrisinin açısı. İz, sayısal taşmaya karşı kırpılır."""
    iz = float(np.trace(donme))
    return math.acos(max(-1.0, min(1.0, (iz - 1.0) / 2.0)))


def _rodrigues_vektoru(donme: np.ndarray) -> np.ndarray:
    """P = 2 sin(teta/2) * eksen — Tsai-Lenz'in kullandığı gösterim.

    Eksen, dönme matrisinin antisimetrik kısmından alınır. Açı pi'ye
    yaklaştığında bu kısım sıfıra gider; öyle çiftler coz() içinde
    _AZAMI_DONME_RAD ile elendiği için buraya hiç gelmez.
    """
    aci = _donme_acisi(donme)
    if aci < 1e-12:
        return np.zeros(3)

    eksen = np.array(
        [
            donme[2, 1] - donme[1, 2],
            donme[0, 2] - donme[2, 0],
            donme[1, 0] - donme[0, 1],
        ]
    ) / (2.0 * math.sin(aci))
    return 2.0 * math.sin(aci / 2.0) * eksen


def _capraz(vektor: np.ndarray) -> np.ndarray:
    """Vektörün çapraz çarpım matrisi."""
    x, y, z = vektor
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
