"""Taşınabilir çarpışma modeli — PyBullet'siz (Faz 10, adım 2).

NEDEN PYBULLET'SİZ. Koruma `yetenek/` katmanında çalışacak ve o katman hangi
sürücünün bağlı olduğunu bilmez (docs/CODING_RULES.md: "sim/ ve driver/ aynı arayüzü
uygular"). Gerçek kolda PyBullet yoktur; model orada da aynı cevabı vermek
zorundadır. Bu yüzden burada yalnız NumPy ve kolun kendi geometrisi var.

--- MODEL KARAMSAR, VE BU BİLİNÇLİ ---

Her gövde bir KAPSÜL (doğru parçası + yarıçap), her engel bir YÖNLENMİŞ
KUTUDUR. Kolun kutu kesitli uzuvları (link_2, link_3) kesitin ÇEVREL
yarıçapıyla sarılır, yani modeldeki uzuv gerçeğinden kalındır:

    link_2  kesit 50x40 mm -> çevrel yarıçap 32.0 mm (gerçek yarı-en 25.0)
    link_3  kesit 44x36 mm -> çevrel yarıçap 28.4 mm (gerçek yarı-en 22.0)

Kabul ölçütü "YANLIŞ-TEMİZ SIFIR"dır: model, PyBullet'in çarpışma dediği
hiçbir duruşa temiz diyemez. Karamsar model bu yönde asla yanılmaz; bedeli
yanlış alarmdır ve o bedel ölçülüp raporlanır (app/carpisma_olcum.py
--modeli-dogrula).

--- KAPSÜL-KUTU MESAFESİ: ÖRNEKLEME AMA TAHMİN DEĞİL ---

Doğru parçası ile kutu arasındaki mesafe kapalı formda çözülebilir ama
kod ağırlaşır. Bunun yerine parça Δ aralıklı noktalarla örneklenir, her nokta
için kapalı form nokta-kutu mesafesi alınır ve sonuçtan **Δ/2 düşülür**.

Bu bir yaklaşıklık değil, KANITLANMIŞ ALT SINIRDIR: mesafe fonksiyonu doğru
parçası boyunca 1-Lipschitz'tir (parametrede bir birim gidince mesafe en çok
bir birim değişir), dolayısıyla iki örnek arasında kalan gerçek en küçük
değer, örneklerin en küçüğünden en fazla Δ/2 aşağıda olabilir. Yani
örnekleme kirliyi temiz gösteremez — yalnız temizi kirli gösterebilir.

--- YAPISAL ÇİFTLER ZİNCİRDEN TÜRETİLİR ---

Uç noktasını paylaşan gövdeler (komşu uzuvlar, aynı eklem merkezindeki
link_4/link_5, flanşa oturan alet ve braket) hiçbir duruşta ayrılmaz; onlar
çarpışma değil, gövdelerin eklemde üst üste binmesidir. Liste elle yazılmaz,
zincirden çıkar — ve tests/test_carpisma.py bu kümenin app/carpisma_olcum.py'nin
PyBullet'te ÖLÇEREK bulduğu kümeyle aynı olduğunu doğrular.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Optional, Sequence

import numpy as np

from common import ayarlar
from driver.base import Poz
from kinematics import analitik, cerceveler
from kinematics.analitik import KolGeometrisi


class CarpismaHatasi(Exception):
    """Model kurulamadı ya da tutarsız."""


@dataclass(frozen=True)
class Kapsul:
    """Doğru parçası + yarıçap. Kolun gövdeleri böyle taşınır.

    `duz_uc=True` ise gövde bir KAPSÜL DEĞİL, DÜZ UÇLU SİLİNDİRDİR ve kutulara
    olan mesafesi yüzey örneklemesiyle hesaplanır (kapsül formülü ucun
    altına yarıçap kadar küre ekler).

    NEDEN VAR — ölçüldü, tasarlanmadı: alet 16 mm çapında düz uçlu bir
    tornavida ucudur ve görevi plakanın yüzeyine DEĞMEKTİR. Kapsül olarak
    modellenince küresel ucu TCP'nin 8 mm altına sarkıyor; uç plakaya
    dokunduğunda model "alet masanın 1 mm içinde" diyor (plaka 6 mm kalın,
    yani gerçek uç masanın 6 mm üstünde). Koruma bu yüzden HER inişi
    reddediyordu. Sarkma gerçek değil, gövdenin yanlış modellenmesiydi.

    Kolun uzuvlarında bu sorun yok ve orada kapsül bilinçli olarak korunuyor:
    onlar hiçbir yüzeye yaklaşmıyor, kapsülün fazlası da güvenli yönde.
    """

    ad: str
    uc_a_m: np.ndarray
    uc_b_m: np.ndarray
    yaricap_m: float
    duz_uc: bool = False


@dataclass(frozen=True)
class Kutu:
    """Yönlenmiş kutu — masa ve plaka. Dönme matrisi satır düzeninde saklanır."""

    ad: str
    merkez_m: np.ndarray
    yari_boyut_m: np.ndarray
    donme: np.ndarray

    @classmethod
    def pozdan(cls, ad: str, poz: Poz, boyut_m: Sequence[float]) -> "Kutu":
        return cls(
            ad=ad,
            merkez_m=np.asarray(poz.konum_m, dtype=float),
            yari_boyut_m=np.asarray([float(o) / 2.0 for o in boyut_m], dtype=float),
            donme=cerceveler.donme_matrisi(poz),
        )


# --- kapalı form mesafeler ------------------------------------------------


def _dogru_dogru_uzakligi_m(
    p1: np.ndarray, q1: np.ndarray, p2: np.ndarray, q2: np.ndarray
) -> np.ndarray:
    """İki doğru PARÇASI arasındaki en kısa mesafe. Girdiler (..., 3), çıktı (...).

    Ericson, Real-Time Collision Detection §5.1.9'daki kapalı form. Paralel
    ve dejenere (sıfır boylu) durumlar ayrıca ele alınır: kolun bilek
    uzuvlarında sıfır boylu parça olabilir.
    """
    d1 = q1 - p1
    d2 = q2 - p2
    r = p1 - p2
    a = np.sum(d1 * d1, axis=-1)
    e = np.sum(d2 * d2, axis=-1)
    f = np.sum(d2 * r, axis=-1)
    c = np.sum(d1 * r, axis=-1)
    b = np.sum(d1 * d2, axis=-1)

    kucuk = 1e-18
    payda = a * e - b * b
    s = np.where(payda > kucuk, (b * f - c * e) / np.where(payda > kucuk, payda, 1.0), 0.0)
    s = np.clip(s, 0.0, 1.0)
    t = (b * s + f) / np.where(e > kucuk, e, 1.0)
    t = np.where(e > kucuk, np.clip(t, 0.0, 1.0), 0.0)
    s = (b * t - c) / np.where(a > kucuk, a, 1.0)
    s = np.where(a > kucuk, np.clip(s, 0.0, 1.0), 0.0)

    yakin1 = p1 + d1 * s[..., None]
    yakin2 = p2 + d2 * t[..., None]
    return np.linalg.norm(yakin1 - yakin2, axis=-1)


def _nokta_kutu_uzakligi_m(noktalar: np.ndarray, kutu: Kutu) -> np.ndarray:
    """Noktaların yönlenmiş kutuya uzaklığı. İÇERİDE NEGATİF döner.

    Nokta kutunun kendi çerçevesine alınır. Dışarıda: eksen başına taşma
    miktarlarının normu. İçeride: en yakın yüzeye uzaklığın eksisi — böylece
    girme derinliği de ölçülür ve "biraz çakıştı" ile "içinden geçti" ayrılır.
    """
    # `@` DEĞİL `einsum` ve sebebi ölçüldü: macOS'un Accelerate BLAS'ı bu
    # boyuttaki matmul'de sahte kayan nokta uyarıları veriyor ("divide by
    # zero", "overflow", "invalid") — girdi tamamen sonluyken ve sonuç
    # einsum'unkiyle BİREBİR aynıyken. Uyarıyı susturmak yerine sebebi
    # kaldırıldı: gerçek olmayan bir uyarı, uyarıları görmezden gelmeyi
    # öğretir ve bir gün gerçek olanı da kaçırtır.
    yerel = np.einsum("...i,ij->...j", noktalar - kutu.merkez_m, kutu.donme)
    tasma = np.abs(yerel) - kutu.yari_boyut_m
    disarida = np.linalg.norm(np.maximum(tasma, 0.0), axis=-1)
    iceride = np.minimum(np.max(tasma, axis=-1), 0.0)
    return disarida + iceride


def _silindir_yuzey_noktalari(silindir: Kapsul, adim_m: float) -> np.ndarray:
    """Düz uçlu silindirin yüzeyini örnekleyen noktalar — (N, 3).

    Üç küme: iki uç DİSKİ (polar ızgara) ve YAN yüzey. Dışbükey bir kutuya en
    yakın nokta silindirin sınırındadır, sınır da bu üç kümedir. Örnekler
    arası en büyük boşluk `adim_m` ile sınırlı tutulur; çağıran onun yarısını
    pay olarak düşer (1-Lipschitz gerekçesi dosya başlığında).
    """
    eksen = silindir.uc_b_m - silindir.uc_a_m
    boy = float(np.linalg.norm(eksen))
    birim = eksen / boy if boy > 0.0 else np.array([0.0, 0.0, 1.0])
    # Eksene dik iki birim vektör.
    yardim = np.array([1.0, 0.0, 0.0]) if abs(birim[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    e1 = np.cross(birim, yardim)
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(birim, e1)

    r = silindir.yaricap_m
    aci_sayisi = max(4, int(math.ceil(2.0 * math.pi * r / adim_m)))
    acilar = np.linspace(0.0, 2.0 * math.pi, aci_sayisi, endpoint=False)
    cember = np.outer(np.cos(acilar), e1) + np.outer(np.sin(acilar), e2)

    noktalar = [silindir.uc_a_m[None, :], silindir.uc_b_m[None, :]]
    # Uç diskleri: merkezden kenara halkalar.
    for yaricap in np.linspace(0.0, r, max(2, int(math.ceil(r / adim_m)) + 1))[1:]:
        for uc in (silindir.uc_a_m, silindir.uc_b_m):
            noktalar.append(uc + cember * yaricap)
    # Yan yüzey: eksen boyunca halkalar.
    for oran in np.linspace(0.0, 1.0, max(2, int(math.ceil(boy / adim_m)) + 1)):
        noktalar.append(silindir.uc_a_m + eksen * oran + cember * r)
    return np.vstack(noktalar)


def kapsul_kutu_uzakligi_m(kapsul: Kapsul, kutu: Kutu, adim_m: float) -> float:
    """Kapsül ile kutu arasındaki boşluk — KANITLANMIŞ ALT SINIR.

    Örnekleme payı (adim_m / 2) sonuçtan düşülür; gerekçesi dosya başlığında.
    """
    if kapsul.duz_uc:
        # Düz uçlu silindir: yüzey örneklenir, yarıçap DÜŞÜLMEZ (noktalar
        # zaten yüzeydedir). Pay yalnız örnekleme aralığıdır.
        noktalar = _silindir_yuzey_noktalari(kapsul, adim_m)
        return float(np.min(_nokta_kutu_uzakligi_m(noktalar, kutu))) - adim_m / 2.0

    boy = float(np.linalg.norm(kapsul.uc_b_m - kapsul.uc_a_m))
    ornek = max(2, int(math.ceil(boy / adim_m)) + 1)
    oran = np.linspace(0.0, 1.0, ornek)[:, None]
    noktalar = kapsul.uc_a_m + (kapsul.uc_b_m - kapsul.uc_a_m) * oran
    en_yakin = float(np.min(_nokta_kutu_uzakligi_m(noktalar, kutu)))
    gercek_adim = boy / (ornek - 1) if ornek > 1 else 0.0
    return en_yakin - kapsul.yaricap_m - gercek_adim / 2.0


def kapsul_kapsul_uzakligi_m(sol: Kapsul, sag: Kapsul) -> float:
    """İki kapsül arasındaki boşluk. Kapalı form, pay düşülmez."""
    mesafe = float(
        _dogru_dogru_uzakligi_m(sol.uc_a_m, sol.uc_b_m, sag.uc_a_m, sag.uc_b_m)
    )
    return mesafe - sol.yaricap_m - sag.yaricap_m


# --- kol modeli -----------------------------------------------------------


def _cevrel_yaricap_m(kesit_m: Sequence[float]) -> float:
    """Kutu kesitini saran dairenin yarıçapı — modelin karamsar olduğu yer."""
    return math.hypot(float(kesit_m[0]), float(kesit_m[1])) / 2.0


class KolModeli:
    """Kolun gövdeleri: ayardan kurulur, duruştan hesaplanır.

    Geometrinin tek kaynağı config/kol_tasarimi.yaml'dır — URDF de oradan
    üretilir (kinematics/urdf_uret.py), yani model ile simülasyon aynı
    sayılara bakar. Alet ise robotun tarifinde değildir ve ayrı gelir
    (config/tools/*.yaml), tıpkı URDF'te olduğu gibi.
    """

    def __init__(
        self,
        geom: KolGeometrisi,
        kaide_yaricapi_m: float,
        ust_kol_yaricapi_m: float,
        on_kol_yaricapi_m: float,
        bilek_yaricapi_m: float,
        egim_boyu_m: float,
        braket_ofseti_flansta: Optional[Poz],
        braket_yaricapi_m: float,
        braket_yari_boyu_m: float,
        alet_ofseti_flansta: Optional[Poz],
        alet_yaricapi_m: float,
    ) -> None:
        self._geom = geom
        self._kaide_r = kaide_yaricapi_m
        self._ust_kol_r = ust_kol_yaricapi_m
        self._on_kol_r = on_kol_yaricapi_m
        self._bilek_r = bilek_yaricapi_m
        self._egim_boyu = egim_boyu_m
        self._braket_ofseti = braket_ofseti_flansta
        self._braket_r = braket_yaricapi_m
        self._braket_yari_boy = braket_yari_boyu_m
        self._alet_ofseti = alet_ofseti_flansta
        self._alet_r = alet_yaricapi_m

    @classmethod
    def ayardan(
        cls,
        tasarim_cfg: dict[str, Any],
        alet_cfg: Optional[dict[str, Any]] = None,
    ) -> "KolModeli":
        tasarim = ayarlar.al(tasarim_cfg, "tasarim")
        govde = ayarlar.al(tasarim, "govde")
        geom = KolGeometrisi.ayardan(tasarim_cfg)

        braket = ayarlar.al(tasarim, "kamera_braketi")
        braket_boyut = [float(o) for o in ayarlar.al(braket, "govde_boyut_m")]
        # Kutuyu saran kapsül: eksen uzun kenar boyunca, yarıçap kesitin
        # çevrel yarıçapı. Kutunun sekiz köşesi de tam olarak bu kapsülün
        # yüzeyinde kalır (daha büyük değil, daha küçük de değil).
        braket_ofseti = Poz.rpy_den(
            [float(ayarlar.al(braket, "yanal_yaricap_m")), 0.0, 0.0], [0.0, 0.0, 0.0]
        )

        alet_ofseti = None
        alet_r = 0.0
        if alet_cfg is not None:
            carpisma = ayarlar.varsa(alet_cfg, "alet.carpisma")
            if carpisma is not None:
                alet_r = float(ayarlar.al(carpisma, "yaricap_m"))
                alet_ofseti = Poz.rpy_den(
                    [0.0, 0.0, float(ayarlar.al(carpisma, "boy_m"))], [0.0, 0.0, 0.0]
                )

        return cls(
            geom=geom,
            kaide_yaricapi_m=float(ayarlar.al(govde, "kaide_yaricapi_m")),
            ust_kol_yaricapi_m=_cevrel_yaricap_m(ayarlar.al(govde, "ust_kol_kesiti_m")),
            on_kol_yaricapi_m=_cevrel_yaricap_m(ayarlar.al(govde, "on_kol_kesiti_m")),
            bilek_yaricapi_m=float(ayarlar.al(govde, "bilek_yaricapi_m")),
            # URDF üreticisiyle AYNI kural (urdf_uret.uret, egim_boyu).
            egim_boyu_m=round(min(0.025, geom.bilek_m / 3.0), 6),
            braket_ofseti_flansta=braket_ofseti,
            braket_yaricapi_m=_cevrel_yaricap_m(braket_boyut[:2]),
            braket_yari_boyu_m=braket_boyut[2] / 2.0,
            alet_ofseti_flansta=alet_ofseti,
            alet_yaricapi_m=alet_r,
        )

    @property
    def alet_yaricapi_m(self) -> float:
        """Aletin kaba gövde yarıçapı — koruma izin silindirini bundan daraltır."""
        return self._alet_r

    def govdeler(self, eklem_acilari_rad: Sequence[float]) -> list[Kapsul]:
        """Verilen duruşta bütün gövdeler, ROBOT TABANI çerçevesinde.

        Adlar URDF'teki uzuv adlarıyla birebir aynıdır; PyBullet'e karşı
        doğrulama çiftleri ada göre eşleştiriyor.
        """
        noktalar = analitik.zincir_noktalari(self._geom, eklem_acilari_rad)
        taban, omuz, dirsek, bilek, flans = (noktalar[i] for i in range(5))
        flans_pozu = analitik.ileri(self._geom, eklem_acilari_rad)
        _, _, flans_z = cerceveler.eksenler(flans_pozu)

        govdeler = [
            Kapsul("link_1", taban, omuz, self._kaide_r),
            Kapsul("link_2", omuz, dirsek, self._ust_kol_r),
            Kapsul("link_3", dirsek, bilek, self._on_kol_r),
            # link_4 bileğin kısa eğim gövdesi, link_5 ise flanşa uzanan tüp.
            Kapsul("link_4", bilek, bilek + flans_z * self._egim_boyu, self._bilek_r),
            Kapsul("link_5", bilek, flans, self._bilek_r),
        ]

        if self._braket_ofseti is not None:
            merkez = np.asarray(
                cerceveler.carp(flans_pozu, self._braket_ofseti).konum_m, dtype=float
            )
            govdeler.append(
                Kapsul(
                    "kamera_braketi",
                    merkez - flans_z * self._braket_yari_boy,
                    merkez + flans_z * self._braket_yari_boy,
                    self._braket_r,
                )
            )
        if self._alet_ofseti is not None:
            uc = np.asarray(
                cerceveler.carp(flans_pozu, self._alet_ofseti).konum_m, dtype=float
            )
            # Alet DÜZ UÇLUDUR (duz_uc=True) — Kapsul açıklamasındaki ölçüme
            # bakınız. Kapsül-kapsül karşılaştırmalarında yine kapsül gibi
            # davranır; orada fazlalık güvenli yöndedir ve o çiftler dar değil.
            govdeler.append(Kapsul("alet", flans, uc, self._alet_r, duz_uc=True))
        return govdeler

    def yapisal_ciftler(self, eklem_acilari_rad: Sequence[float]) -> set[str]:
        """Uç noktasını paylaşan — yani hiçbir duruşta ayrılmayan — çiftler.

        Elle yazılmaz: gövdelerin uçları karşılaştırılır. link_4 ile link_5
        aynı eklem merkezinden başlar, alet ve braket flanşa oturur; kural
        bunların hepsini kendiliğinden bulur (komşuluk indeksiyle bulunamazdı,
        PROJE.md §3'teki ölçüm bunu gösterdi).
        """
        govdeler = self.govdeler(eklem_acilari_rad)
        yapisal: set[str] = set()
        for sira, sol in enumerate(govdeler):
            for sag in govdeler[sira + 1:]:
                uclar = (
                    np.allclose(sol.uc_a_m, sag.uc_a_m),
                    np.allclose(sol.uc_a_m, sag.uc_b_m),
                    np.allclose(sol.uc_b_m, sag.uc_a_m),
                    np.allclose(sol.uc_b_m, sag.uc_b_m),
                )
                if any(uclar):
                    yapisal.add(cift_adi(sol.ad, sag.ad))
        return yapisal


def cift_adi(sol: str, sag: str) -> str:
    """Çift adı — app/carpisma_olcum.py'nin raporladığı biçimin aynısı."""
    return f"{sol} <-> {sag}"


# --- boşluk hesabı --------------------------------------------------------


def bosluklar(
    model: KolModeli,
    eklem_acilari_rad: Sequence[float],
    engeller: Sequence[Kutu],
    adim_m: float,
    yapisal: Optional[set[str]] = None,
) -> dict[str, float]:
    """Verilen duruşta bütün çiftlerin boşluğu. Negatif = iç içe.

    Yapısal çiftler (uç noktasını paylaşanlar) atlanır; verilmezse duruştan
    hesaplanır. Gövde-gövde kapalı form, gövde-engel örneklemeli alt sınırdır
    (dosya başlığı).
    """
    govdeler = model.govdeler(eklem_acilari_rad)
    atlanacak = yapisal if yapisal is not None else model.yapisal_ciftler(eklem_acilari_rad)

    sonuc: dict[str, float] = {}
    for sira, sol in enumerate(govdeler):
        for sag in govdeler[sira + 1:]:
            ad = cift_adi(sol.ad, sag.ad)
            if ad in atlanacak:
                continue
            sonuc[ad] = kapsul_kapsul_uzakligi_m(sol, sag)
        for engel in engeller:
            ad = cift_adi(sol.ad, engel.ad)
            if ad in atlanacak:
                continue
            sonuc[ad] = kapsul_kutu_uzakligi_m(sol, engel, adim_m)
    return sonuc


def en_dar(
    model: KolModeli,
    duruslar: Sequence[Sequence[float]],
    engeller: Sequence[Kutu],
    adim_m: float,
    yapisal: Optional[set[str]] = None,
) -> tuple[str, float]:
    """Bir yol boyunca en dar çift ve boşluğu.

    Korumanın sorduğu soru budur: "bu yolu izlersem en çok neye yaklaşırım".
    """
    en_dar_ad, en_dar_m = "", math.inf
    for acilar in duruslar:
        for ad, bosluk in bosluklar(model, acilar, engeller, adim_m, yapisal).items():
            if bosluk < en_dar_m:
                en_dar_ad, en_dar_m = ad, bosluk
    return en_dar_ad, en_dar_m


def civatali_ciftler(
    model: KolModeli,
    baslangic_eklem_acilari_rad: Sequence[float],
    montaj_kutusu: Kutu,
    adim_m: float,
) -> set[str]:
    """Robotun cıvatalandığı mobilyaya değen gövdeler — temas çifti sayılmaz.

    Sürücüdeki kuralın aynısı (sim/pybullet_driver.py,
    `_civatali_temaslari_ele`): hangi uzuvların süzüleceği elle yazılmaz,
    başlangıç duruşunda montaj kutusuna değenler taranır. İki yerde aynı
    kuralın iki farklı listeyi vermesi, korumanın sürücünün görmediği bir
    "çarpışma" uydurması demek olurdu.

    Fiziksel gerekçe: cıvatalı bağlantıda sürtünen, çarpan, ayrılan bir yüzey
    yoktur. Bunu temas olarak modellemek fazladan gerçekçilik değil, yanlış
    modellemedir — ve bedeli ölçüldü (PROJE.md §3, Faz 10 adım 1c).
    """
    civatali: set[str] = set()
    for govde in model.govdeler(baslangic_eklem_acilari_rad):
        if kapsul_kutu_uzakligi_m(govde, montaj_kutusu, adim_m) < 0.0:
            civatali.add(cift_adi(govde.ad, montaj_kutusu.ad))
    return civatali
