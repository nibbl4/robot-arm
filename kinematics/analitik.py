"""Kendi kolumuzun kapalı form kinematiği — FK ve IK.

NEDEN SAYISAL ÇÖZÜCÜ KULLANMIYORUZ. PyBullet'in `calculateInverseKinematics`i
sönümlü en küçük kareler çözücüsüdür ve 6 boyutlu bir hedefe bakar. 5 eklemli
bir kolda hedef genel bir yönelim taşıdığında artık sıfıra inmez; çözücü
"yaklaştım" der, sürücünün kabul kontrolü reddeder. PROJE.md §3'te ölçülen
**%47.5 çözümsüz** oranı (hedeflerin çözümü OLDUĞU bilinirken) bu sınıf
arızanın 7 eksende bile göründüğünün kanıtıdır.

Kapalı form bunu yapısal olarak ortadan kaldırır: ya çözüm vardır ve bulunur,
ya hedef gerçekten erişilemezdir. "Çözücü pes etti" diye üçüncü bir hâl yoktur.

Ayrıca gerçek kol için ZORUNLUDUR: `driver/` PyBullet'e bağımlı olamaz.

--- KİNEMATİK DÜZEN ---

    J1  z ekseni,  taban dönüşü          q1
    J2  y ekseni,  omuz                  q2   (sıfır = üst kol dik yukarı)
    J3  y ekseni,  dirsek                q3   (sıfır = ön kol üst kolla aynı doğrultuda)
    J4  y ekseni,  bilek eğimi           q4   (sıfır = aynı doğrultu)
    J5  alet ekseni, bilek dönüşü        q5
    tool0  sabit eklem, flanş yüzü

Uzuvlar arası mesafeler: kaide (taban→J2), üst kol (J2→J3), ön kol (J3→J4),
bilek (J4→tool0).

--- FLANŞTAKİ SABİT Rz(pi) ---

`flans_eklemi` çerçevesinde sabit bir Rz(pi) vardır ve keyfi DEĞİLDİR. Onsuz,
"alet yaw'ı kolun uzanma yönüyle hizalı" hâli (yetenek/hareket.py'nin bütün
iniş hedefleri) q5 = -pi verir, yani eklemin limit ucu. Sabitle q5 = 0 olur,
yani aralığın tam ortası. Aynı fiziksel duruş, kullanılabilir eklem aralığı
iki katı.

--- 5 EKSENİN YAPISAL SINIRI ---

Alet ekseni DAİMA kol düzleminin içindedir (J1'in belirlediği düşey düzlem).
Dik aşağı bakan hedeflerde bu kısıt hiç bağlamaz: dik bir vektör her düşey
düzlemin içindedir. Kol düzleminden çıkan bir yönelim istenirse çözüm yoktur
ve bu bir arıza değil, kolun tanımıdır — 6. eksen tam olarak bunun için
eklenir (PROJE.md §8 adım 2 notları).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Sequence

import numpy as np

from common import ayarlar
from driver.base import Poz, SurucuHatasi
from kinematics import cerceveler

EKSEN_SAYISI = 5

# Bir dalın geçerli sayılması için ileri kinematiğinin hedefe bu kadar yakın
# olması gerekir. Kabul eşiği DEĞİLDİR — o sürücüde, config/robot.yaml'da
# durur. Bu yalnızca "kapalı form kendi içinde tutarlı mı" kontrolüdür ve
# çift duyarlıklı aritmetiğin gürültü tabanının birkaç katıdır.
# ÖLÇÜLDÜ, seçilmedi (20000 tur x 4 dal):
#   geçerli dalların gerçek artığı : 2.05e-13 m · 2.00e-15 rad
#   düzlem dışı hedefte artık      : 2.00e-01 m
# Arada 12 mertebe var. Eşik ikisinin ortasına, ama gürültüye YAKIN DEĞİL
# konur: hedef pozu ayar dosyasından geldiğinde pi gibi sayılar kırpılmış
# olabilir (ör. 3.14159265, gerçeğinden 3.6e-9 rad uzak) ve bu kırpma
# hesaba girer. Eşik 1e-9'dayken bu, geçerli tarama pozlarının SESSİZCE
# reddedilmesine yol açıyordu.
_TUTARLILIK_M = 1e-6
_TUTARLILIK_RAD = 1e-6


class GeometriHatasi(SurucuHatasi):
    """Kol geometrisi tanımsız ya da tutarsız."""


@dataclass(frozen=True)
class KolGeometrisi:
    """Kolun uzuv uzunlukları. Birim metre.

    Tek kaynağı config/kol_tasarimi.yaml'dır; URDF de oradan üretilir, yani
    aynı sayı iki yerde durmaz (PROJE.md §4).
    """

    kaide_m: float
    ust_kol_m: float
    on_kol_m: float
    bilek_m: float

    @classmethod
    def ayardan(cls, tasarim_cfg: dict[str, Any]) -> "KolGeometrisi":
        uzuv = ayarlar.al(tasarim_cfg, "kol.uzuvlar")
        return cls(
            kaide_m=float(ayarlar.al(uzuv, "kaide_m")),
            ust_kol_m=float(ayarlar.al(uzuv, "ust_kol_m")),
            on_kol_m=float(ayarlar.al(uzuv, "on_kol_m")),
            bilek_m=float(ayarlar.al(uzuv, "bilek_m")),
        )

    @property
    def erisim_m(self) -> float:
        """Omuzdan tool0'a azami mesafe — kol tam açıkken."""
        return self.ust_kol_m + self.on_kol_m + self.bilek_m

    def __post_init__(self) -> None:
        if min(self.ust_kol_m, self.on_kol_m, self.bilek_m) <= 0.0:
            raise GeometriHatasi("uzuv uzunluklari pozitif olmali")


def _rz(aci: float) -> np.ndarray:
    c, s = math.cos(aci), math.sin(aci)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _ry(aci: float) -> np.ndarray:
    c, s = math.cos(aci), math.sin(aci)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


# Flanştaki sabit dönme. Yukarıdaki modül açıklamasına bakınız.
_FLANS_DONMESI = _rz(math.pi)


def ileri(geom: KolGeometrisi, eklem_acilari_rad: Sequence[float]) -> Poz:
    """tool0'ın robot tabanı çerçevesindeki pozu. Kolu hareket ettirmez.

    Uç eleman ofseti UYGULANMAZ: bu flanşın pozudur, TCP'nin değil. TCP'ye
    çeviren yer sürücüdür (driver/base.py, uc_ofseti_ayarla).
    """
    if len(eklem_acilari_rad) != EKSEN_SAYISI:
        raise GeometriHatasi(
            f"eklem sayisi {EKSEN_SAYISI} olmali, {len(eklem_acilari_rad)} verildi"
        )
    q1, q2, q3, q4, q5 = (float(a) for a in eklem_acilari_rad)
    t4 = q2 + q3 + q4
    konum = zincir_noktalari(geom, eklem_acilari_rad)[-1]
    donme = _rz(q1) @ _ry(t4) @ _rz(q5) @ _FLANS_DONMESI
    return cerceveler.matristen(donme, konum)


def zincir_noktalari(
    geom: KolGeometrisi, eklem_acilari_rad: Sequence[float]
) -> np.ndarray:
    """Zincirin eklem noktaları, robot tabanı çerçevesinde — (5, 3) dizi.

        [0] taban   (j1 ekseni, yüzey)
        [1] omuz    (j2 ekseni)
        [2] dirsek  (j3 ekseni)
        [3] bilek   (j4 ekseni)
        [4] flanş   (tool0 yüzü)

    NEDEN AYRI: çarpışma modeli (kinematics/carpisma.py) uzuvları bu noktalar
    arasındaki DOĞRU PARÇALARI olarak taşır. `ileri()` yalnız son noktayı
    döndürüyordu ve ara noktalar hiçbir yerde yoktu; model kendi zincirini
    yazsaydı aynı geometri iki yerde durur ve er geç ayrışırdı.

    `ileri()` de bu fonksiyonu kullanır — toplama sırası bilinçli olarak
    korunmuştur, yani sonuç bit düzeyinde eskisiyle aynıdır (tests/
    test_kinematik.py FK'yi PyBullet'e karşı 2.7e-8 m'de sınıyor).
    """
    if len(eklem_acilari_rad) != EKSEN_SAYISI:
        raise GeometriHatasi(
            f"eklem sayisi {EKSEN_SAYISI} olmali, {len(eklem_acilari_rad)} verildi"
        )
    q1, q2, q3, q4, _ = (float(a) for a in eklem_acilari_rad)
    t2, t3, t4 = q2, q2 + q3, q2 + q3 + q4

    # Kol düzlemi içinde: r yatay, z düşey. Toplama soldan sağa birikir.
    r_dirsek = geom.ust_kol_m * math.sin(t2)
    r_bilek = r_dirsek + geom.on_kol_m * math.sin(t3)
    r_flans = r_bilek + geom.bilek_m * math.sin(t4)
    z_dirsek = geom.kaide_m + geom.ust_kol_m * math.cos(t2)
    z_bilek = z_dirsek + geom.on_kol_m * math.cos(t3)
    z_flans = z_bilek + geom.bilek_m * math.cos(t4)

    duzlemde = np.array(
        [
            [0.0, 0.0, 0.0],
            [0.0, 0.0, geom.kaide_m],
            [r_dirsek, 0.0, z_dirsek],
            [r_bilek, 0.0, z_bilek],
            [r_flans, 0.0, z_flans],
        ]
    )
    return duzlemde @ _rz(q1).T


def ters(
    geom: KolGeometrisi,
    hedef_poz_robot_tabaninda: Poz,
    limitler_rad: Sequence[tuple[float, float]] | None = None,
    tohum_acilar_rad: Sequence[float] | None = None,
) -> list[tuple[float, ...]]:
    """Hedef tool0 pozu için bütün eklem çözümlerini döndürür.

    Dönen liste tohuma yakınlığa göre sıralıdır (tohum verilmezse sıfır duruşa).
    Boş liste "hedef erişilemez" demektir — çözücünün pes etmesi diye bir hâl
    yoktur.

    limitler_rad verilirse limit dışı dallar elenir. Dönen açılar, döner
    eklemlerde 2*pi eşdeğerleri denenerek limite sokulur.

    5 eksenin yapısal sınırı burada görünür: alet ekseni kol düzleminden
    çıkıyorsa hiçbir dal tutarlılık kontrolünü geçemez ve liste boş döner.
    """
    hedef_donme = cerceveler.donme_matrisi(hedef_poz_robot_tabaninda)
    px, py, pz = hedef_poz_robot_tabaninda.konum_m
    alet_ekseni = hedef_donme[:, 2]          # tool0'ın +z'si: yaklaşma yönü

    adaylar: list[tuple[float, ...]] = []
    for q1 in _q1_adaylari(px, py, alet_ekseni):
        duzlem = _rz(-q1)
        p_duzlemde = duzlem @ np.array([px, py, pz])
        a_duzlemde = duzlem @ alet_ekseni
        # Alet ekseninin düşeyden sapması. t4 = q2+q3+q4.
        t4 = math.atan2(a_duzlemde[0], a_duzlemde[2])
        # Bilek noktası: tool0'dan alet ekseni boyunca geriye.
        wr = p_duzlemde[0] - geom.bilek_m * math.sin(t4)
        wz = p_duzlemde[2] - geom.kaide_m - geom.bilek_m * math.cos(t4)

        for q2, q3 in _iki_uzuv(geom.ust_kol_m, geom.on_kol_m, wr, wz):
            q4 = t4 - q2 - q3
            # q5: kalan dönme. R = Rz(q1) Ry(t4) Rz(q5) F  ->  Rz(q5) = Ry(-t4) Rz(-q1) R F^T
            kalan = _ry(-t4) @ duzlem @ hedef_donme @ _FLANS_DONMESI.T
            q5 = math.atan2(kalan[1, 0], kalan[0, 0])
            adaylar.append((q1, q2, q3, q4, q5))

    cozumler: list[tuple[float, ...]] = []
    for aday in adaylar:
        oturtulmus = _limitlere_oturt(aday, limitler_rad, tohum_acilar_rad)
        if oturtulmus is None:
            continue
        if not _tutarli(geom, oturtulmus, hedef_poz_robot_tabaninda):
            continue
        if any(_ayni_durus(oturtulmus, var) for var in cozumler):
            continue
        cozumler.append(oturtulmus)

    tohum = tuple(tohum_acilar_rad) if tohum_acilar_rad is not None else (0.0,) * EKSEN_SAYISI
    cozumler.sort(key=lambda c: sum((a - t) ** 2 for a, t in zip(c, tohum)))
    return cozumler


def _q1_adaylari(px: float, py: float, alet_ekseni: np.ndarray) -> list[float]:
    """Taban dönüşünün adayları.

    İki bağımsız kaynak var ve hangisinin belirleyici olduğu hedefe bağlıdır:

      - YÖNELİM: alet ekseninin yatay bileşeni varsa kol düzlemi onunla
        hizalanmak zorundadır.
      - KONUM: alet ekseni dik ise (bizim bütün iniş ve tarama hedeflerimiz)
        yönelim q1'i belirlemez; belirleyen TCP'nin azimutudur.

    İKİSİ DE DENENİR, ARALARINDA SEÇİM YAPILMAZ. Önceki sürüm "yatay bileşen
    1e-9'dan büyük mü" diye sorup birini seçiyordu ve bu ÖLÇÜLMÜŞ bir arızaya
    yol açtı: ayar dosyasındaki `3.14159265` gerçek pi'den 3.6e-9 rad uzak
    olduğu için dik aşağı bakan bir alet "eğik" sayılıyor, kol düzlemi
    gürültünün gösterdiği rastgele bir azimuta kilitleniyor ve geçerli tarama
    pozları çözümsüz görünüyordu. Fiziksel bir büyüklüğe kayan nokta
    gürültüsü mertebesinde eşik konmaz; hangi adayın doğru olduğuna zaten
    tutarlılık kontrolü karar veriyor.
    """
    adaylar: list[float] = []
    if math.hypot(float(alet_ekseni[0]), float(alet_ekseni[1])) > 0.0:
        adaylar.append(math.atan2(float(alet_ekseni[1]), float(alet_ekseni[0])))
    if math.hypot(px, py) > 0.0:
        adaylar.append(math.atan2(py, px))
    if not adaylar:
        # Hedef J1 ekseninin tam üstünde ve alet dik: omuz tekilliği.
        # q1 gerçekten serbesttir; sıfır seçilir. Çözüm doğrudur, yalnız
        # tek türlü değildir.
        adaylar.append(0.0)
    return [aci + ek for aci in adaylar for ek in (0.0, math.pi)]


def _iki_uzuv(a2: float, a3: float, r: float, z: float) -> list[tuple[float, float]]:
    """Düzlemde iki uzuvlu ters kinematik. Dirsek yukarı ve aşağı dalları.

    Açılar dikeyden ölçülür: q2 = 0 üst kol dik yukarı demektir.
    """
    mesafe_kare = r * r + z * z
    mesafe = math.sqrt(mesafe_kare)
    if mesafe > a2 + a3 or mesafe < abs(a2 - a3):
        return []                                    # erişilemez: gerçekten
    if mesafe < 1e-12:
        return []                                    # bilek omuzda: tanımsız

    kosinus_dirsek = (mesafe_kare - a2 * a2 - a3 * a3) / (2.0 * a2 * a3)
    kosinus_omuz = (mesafe_kare + a2 * a2 - a3 * a3) / (2.0 * a2 * mesafe)
    dirsek = math.acos(max(-1.0, min(1.0, kosinus_dirsek)))
    omuz = math.acos(max(-1.0, min(1.0, kosinus_omuz)))

    yon = math.atan2(r, z)                           # bilek noktasının dikeyden açısı
    return [(yon - omuz, dirsek), (yon + omuz, -dirsek)]


def _limitlere_oturt(
    aday: Sequence[float],
    limitler_rad: Sequence[tuple[float, float]] | None,
    tohum_acilar_rad: Sequence[float] | None,
) -> tuple[float, ...] | None:
    """Açıları limitlere sokar; sokulamıyorsa None döner.

    Döner eklemde açıya 2*pi eklemek aynı fiziksel duruştur. Eşdeğerler
    arasından TOHUMA EN YAKIN olan seçilir — aksi hâlde bilek aynı duruşa
    varmak için 360 derece döner ve kol savrulur (sim/pybullet_driver.py'deki
    aynı adlı metotla bilinçli olarak aynı kural).
    """
    tohum = tohum_acilar_rad if tohum_acilar_rad is not None else (0.0,) * len(aday)

    if limitler_rad is None:
        # Limit yokken bile 2*pi eşdeğerleri arasından seçim YAPILIR.
        # Sebebi ölçülmüş bir arıza: alet tam dik aşağı bakarken alet
        # ekseninin yatay bileşeni ±1e-17 mertebesinde oynar ve atan2 açıyı
        # +pi ile -pi arasında zıplatır; q4 de 2*pi sıçrar. Aynı fiziksel
        # duruştur ama ölçülen eklem aralığını 172 dereceden 439 dereceye
        # çıkarır. Kanonik hâl: tohuma en yakın eşdeğer.
        return tuple(
            min((aci + k * 2.0 * math.pi for k in (-1, 0, 1)), key=lambda e: abs(e - hedef))
            for aci, hedef in zip(aday, tohum)
        )

    sonuc: list[float] = []
    for aci, (alt, ust), hedef in zip(aday, limitler_rad, tohum):
        esdegerler = [aci + k * 2.0 * math.pi for k in (-1, 0, 1)]
        icerde = [e for e in esdegerler if alt <= e <= ust]
        if not icerde:
            return None                              # bu dal fiilen erişilemez
        sonuc.append(min(icerde, key=lambda e: abs(e - hedef)))
    return tuple(sonuc)


def _tutarli(geom: KolGeometrisi, acilar: Sequence[float], hedef: Poz) -> bool:
    """Dalın ileri kinematiği hedefi tutuyor mu.

    Kapalı formun kendi tutarlılık kontrolüdür. Buradan geçemeyen bir dal
    yanlış dal demektir (ör. alet ekseni kol düzleminden çıkmış).
    """
    bulunan = ileri(geom, acilar)
    return (
        bulunan.konum_farki_m(hedef) <= _TUTARLILIK_M
        and bulunan.aci_farki_rad(hedef) <= _TUTARLILIK_RAD
    )


def _ayni_durus(sol: Sequence[float], sag: Sequence[float]) -> bool:
    return all(abs(a - b) < 1e-9 for a, b in zip(sol, sag))
