"""Çarpışma ölçümü — bugünkü yolun en dar boşluğu (Faz 10, adım 0).

Bu araç hiçbir şeyi DÜZELTMEZ, yalnız ölçer. Faz 10'un ilk adımının ölçüm
olması bilinçlidir: bugün 100 tur / 300 iniş sıfır hatayla koşuyor, ama kolun
masaya, plakaya ve kendine ne kadar yaklaştığı **hiç bakılmadığı için**
bilinmiyor. Koruma önce yazılsaydı neyi düzelttiği hiçbir zaman bilinemezdi.

--- ÖLÇÜM SAHNEYİ KIPIRDATMAZ ---

Boşluklar üretim sahnesinde değil, ayrı bir DIRECT istemcide ("ikiz") ölçülür.
İkiz aynı ayarlardan kurulur ve her örnekte üretim kolunun duruşuna getirilir;
hiç adımlanmaz.

Sebep: ölçüme giren gövdelerin bir kısmı üretim sahnesinde YOK ve onları
oraya eklemek ölçülen yörüngenin kendisini değiştirebilir — hayalet bir gövde
kolu itebilir. Ölçüm aracı ölçtüğü şeyi kıpırdatmaz (app/senaryo.py'nin gerçek
delik konumlarını yalnız OKUMASI ile aynı ilke).

BU LİSTE 2026-09-06'DA (adım 1c) KISALDI: kamera braketi artık URDF'in bir
uzvudur (`kamera_braketi`, tool0'a cıvatalı) ve her sahnede vardır, kütlesiyle
birlikte. İkize özel kalan tek gövde ALETTİR — alet geometrisi bilinçli olarak
robotun tarifinde değil config/tools/*.yaml'dadır ve onu üretim sahnesine
koymak §3'ün bütün sapma sayılarını değiştirirdi (PROJE.md §3).

İkizin üretimden ayrışmadığı her örnekte SINANIR: iki sahnedeki flanş pozu
birbirini tutmazsa ölçüm durur. Sessizce yanlış sahneyi ölçmek, hiç ölçmemekten
kötüdür.

--- getClosestPoints KENDİ KENDİNE ÇARPIŞMAYI BAYRAKSIZ DA GÖRÜYOR ---

ÖLÇÜLDÜ (2026-09-05), varsayılmadı: URDF_USE_SELF_COLLISION açıkken ve
kapalıyken aynı katlanmış duruşta aynı altı çift, aynı mesafelerle
raporlanıyor (en derini link_1 ↔ link_3, -66.6 mm). Bayrak çarpışmanın
FİZİĞİNİ açar; sorgu ondan bağımsızdır.

Bu ölçülmeseydi boş sonuç "çarpışma yok" sanılabilirdi — tam olarak sessiz
yanlış cevap sınıfı. İkizde bayrak yine de açık bırakıldı: ileride fizik
gerekirse aynı sahne kullanılabilsin.

--- URDF SİLİNDİRLERİ 1 mm MARJ TAŞIYOR ---

ÖLÇÜLDÜ (2026-09-05), bilinen ayrıklıklara karşı sınandı:

    şekil                              sapma
    kutu (URDF)                        0.000 mm
    silindir (URDF, varsayılan)       -1.000 mm   her mesafede birebir aynı
    silindir (URDF_USE_IMPLICIT_CYLINDER)  0.000 mm

PyBullet URDF silindirlerini varsayılan olarak 1 mm marjlı bir dışbükey
gövdeye çeviriyor. Kolumuzda link_1, link_4 ve link_5 silindirdir; link_2
ve link_3 kutudur. Yani bayrak konmazsa boşlukların bir kısmı 1 mm karamsar,
bir kısmı tam çıkar — ve fark, gerçek bir geometri farkı sanılır.

İki somut sonucu oldu:
  1. `link_1 <-> masa` -1.000 mm çıkıyordu; girme DEĞİL, kaide masaya tam
     oturuyor (0.000). Marj olmasa yanlışlıkla "kol masanın içinde" denirdi.
  2. config/kol_tasarimi.yaml'daki braket boşluk tablosu (+26.5 mm dahil)
     bu marjla ölçülmüş, yani 1 mm karamsar. Engel link_5, bir silindir.

Bayrak bu yüzden AÇIK: ölçülen sayı geometrinin kendisi olsun. Faz 10'un
taşınabilir modeli (kinematics/carpisma.py) geometrik gerçeği hesaplayacak;
bayrak olmasaydı her silindir çiftinde 1 mm'lik hayalet bir fark çıkardı.

--- YAPISAL ÇİFTLER İNDEKSLE DEĞİL, ÖLÇÜLEREK ELENİR ---

"Komşu uzuvları atla" kuralı YETMİYOR, ölçülerek görüldü: link_4 ile link_5
AYNI eklem merkezini paylaşıyor (J5 alet ekseni dönüşüdür, ötelemesi yok) ve
`link_3 <-> link_5` her duruşta komşu çift `link_3 <-> link_4` ile birebir
aynı sayıyı veriyor. Yani komşu olmayan bir çift de yapısal olarak iç içe
olabilir.

Bu yüzden yapısal çiftler taranarak bulunur: rastgele geçerli duruşlarda bir
çiftin gördüğü EN GENİŞ boşluk hâlâ negatifse, o çift hiçbir duruşta
ayrılmıyor demektir — bu bir çarpışma değil, gövdelerin eklemde üst üste
binmesidir. Elenenler rapora yazılır ki neyin ölçülmediği görünsün.
"""

from __future__ import annotations

import argparse
import logging
import math
import random
import statistics
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Optional, Sequence

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import pybullet as pb  # noqa: E402
import pybullet_data  # noqa: E402
from pybullet_utils import bullet_client  # noqa: E402

from common import ayarlar, fabrika, parca_modeli  # noqa: E402
from common import log as loglama  # noqa: E402
from driver.base import Poz, RobotDriver, RobotDurumu, SurucuHatasi  # noqa: E402
from kinematics import carpisma, cerceveler  # noqa: E402
from kinematics.analitik import KolGeometrisi  # noqa: E402
from yetenek import cevrim  # noqa: E402
from yetenek import koruma as koruma_modulu  # noqa: E402
from yetenek.hucre import Hucre  # noqa: E402

_kayitci = logging.getLogger("app.carpisma_olcum")

# İkiz ile üretim sahnesinin ayrışmadığını sınayan eşik. Aynı sayılardan
# kurulan iki sahnede flanş pozu bit düzeyinde aynı çıkmalı; eşik yalnız
# kayan nokta gürültüsüne pay bırakır.
_IKIZ_TUTARLILIK_M = 1e-9

# Yapısal tarama sırasında kullanılan sorgu mesafesi. Yapısal çift arayışında
# ölçülen şey "bu çift hiç ayrılıyor mu" olduğu için sorgunun sıfırın hemen
# üstünü görmesi yeter; büyütmek yalnız yavaşlatır.
_YAPISAL_TARAMA_MESAFESI_M = 0.001

# Bir çiftin "hiç ayrılmadı" sayılması için en geniş boşluğunun altında
# kalması gereken değer. SIFIRA KARŞI KARŞILAŞTIRMA YETMİYOR ve bu ölçüldü:
# tam temas eden iki çift (kaide/masa ve alet/bilek) sırasıyla +1.6e-17 ve
# +3.2e-8 m veriyor — geometrik olarak sıfır, kayan noktada pozitif.
#
# EŞİK ÖLÇÜLEN ARALIĞA KONDU, seçilmedi (200 rastgele duruş):
#     yapısal çiftlerin en geniş boşluğu    <= 3.2e-8 m
#     ayrılan her çiftin en geniş boşluğu   >  1.0e-3 m (sorgu ufku)
# Arada beş mertebe var ve ortada duran hiçbir çift yok. 1e-6 gürültünün
# ~30 katı, ufkun binde biri. Aynı değer ve aynı gerekçe kinematics/
# analitik.py'deki _TUTARLILIK_M'de de var: fiziksel büyüklüğe kayan nokta
# gürültüsü mertebesinde eşik konmaz (PROJE.md §14, 2026-09-05).
_YAPISAL_ESIK_M = 1e-6


@dataclass
class CiftKaydi:
    """Bir gövde çiftinin bütün koşu boyunca gördüğü en dar boşluk."""

    ad: str
    en_dar_m: float
    eklem_acilari_rad: tuple[float, ...]
    uc_pozu_dunyada: tuple[float, float, float]
    ornek_no: int


@dataclass(frozen=True)
class Segment:
    """Tek bir hareketin (git/inis/kalkis) izlenen çifte olan profili.

    en_derin_m: hareket sırasında görülen en küçük boşluk — AŞMA.
    bitis_m: hareket bittiğinde görülen boşluk — OTURMUŞ değer.
    İkisinin farkı kolun dalıp geri çıktığı miktardır.
    """

    en_derin_m: float
    bitis_m: float


class Ikiz:
    """Ölçüm sahnesi: aynı ayarlardan kurulmuş, adımlanmayan ikinci dünya.

    Üretim sahnesinde OLMAYAN tek şey buraya eklenir: tornavida ucunun kaba
    gövdesi. Geri kalan her şey (zemin, mobilya, parça, robot — braket dahil,
    o artık URDF'in uzvu) aynı ayar dosyalarından, aynı pozlarla kurulur.
    """

    def __init__(
        self,
        robot_cfg: dict[str, Any],
        hucre_cfg: dict[str, Any],
        parca_cfg: dict[str, Any],
    ) -> None:
        self._robot_cfg = robot_cfg
        self._hucre_cfg = hucre_cfg
        self._parca_cfg = parca_cfg

        self._istemci = bullet_client.BulletClient(pb.DIRECT)
        self._istemci.setAdditionalSearchPath(pybullet_data.getDataPath())

        self._taban_dunyada = _poz_ayardan(
            ayarlar.al(hucre_cfg, "hucre.robot_tabani_dunyada")
        )
        self._robot = self._robotu_yukle()
        self._eklem_indeksleri = self._eklemleri_bul()
        self._link_adlari = self._link_adlarini_oku()
        self._flans_indeksi = self._link_indeksi(
            str(ayarlar.al(robot_cfg, "robot.uc_link_adi"))
        )

        self._engeller = self._engelleri_yukle()
        self._alet, self._alet_ofseti_flansta = self._aleti_yukle()
        self._parca: Optional[int] = None

        # Yapısal çiftler ölçülerek doldurulur (yapisal_ciftleri_bul).
        self._yapisal: set[str] = set()

    # --- kurulum ---------------------------------------------------------

    def _robotu_yukle(self) -> int:
        return self._istemci.loadURDF(
            _urdf_yolu(
                ayarlar.al(self._robot_cfg, "robot.urdf.kaynak"),
                ayarlar.al(self._robot_cfg, "robot.urdf.yol"),
            ),
            basePosition=self._taban_dunyada.konum_m,
            baseOrientation=self._taban_dunyada.yonelim_quat,
            useFixedBase=bool(ayarlar.al(self._robot_cfg, "robot.urdf.taban_sabit")),
            # IMPLICIT_CYLINDER olmadan silindir uzuvlar 1 mm marj taşır
            # (dosya başındaki ölçüme bakınız). SELF_COLLISION fiziği açar;
            # sorgu ondan bağımsız çalışıyor ama ikiz ileride adımlanmak
            # istenirse hazır olsun.
            flags=pb.URDF_USE_SELF_COLLISION | pb.URDF_USE_IMPLICIT_CYLINDER,
        )

    def _eklemleri_bul(self) -> list[int]:
        indeksler = []
        for indeks in range(self._istemci.getNumJoints(self._robot)):
            if self._istemci.getJointInfo(self._robot, indeks)[2] in (
                pb.JOINT_REVOLUTE,
                pb.JOINT_PRISMATIC,
            ):
                indeksler.append(indeks)
        return indeksler

    def _link_adlarini_oku(self) -> dict[int, str]:
        adlar = {-1: self._istemci.getBodyInfo(self._robot)[0].decode()}
        for indeks in range(self._istemci.getNumJoints(self._robot)):
            adlar[indeks] = self._istemci.getJointInfo(self._robot, indeks)[12].decode()
        return adlar

    def _link_indeksi(self, ad: str) -> int:
        for indeks, link_adi in self._link_adlari.items():
            if link_adi == ad:
                return indeks
        raise SurucuHatasi(f"link ikizde bulunamadi: {ad}")

    def _engelleri_yukle(self) -> dict[str, int]:
        """Zemin ve mobilya — üretim sahnesindekiyle aynı ayarlardan."""
        engeller = {
            "zemin": self._istemci.loadURDF(
                _urdf_yolu(
                    ayarlar.al(self._hucre_cfg, "hucre.zemin.kaynak"),
                    ayarlar.al(self._hucre_cfg, "hucre.zemin.yol"),
                )
            )
        }
        for kutu in ayarlar.varsa(self._hucre_cfg, "hucre.kutular", []):
            poz = _poz_ayardan(ayarlar.al(kutu, "poz_dunyada"))
            engeller[str(ayarlar.al(kutu, "ad"))] = self._kutu_yap(
                ayarlar.al(kutu, "boyut_m"), poz
            )
        return engeller

    def _aleti_yukle(self) -> tuple[Optional[int], Optional[Poz]]:
        """Tornavida ucunun kaba gövdesi — bu da hiçbir sahnede YOK.

        config/tools/vidalama_ucu.yaml `carpisma:` bölümünü taşıyor ve
        yorumu "Faz 10 (çarpışma) okuyacak" diyor; bugüne kadar okunmadı.
        Sonucu şu: uç plakaya iner, deliğe girer ve ÇARPIŞACAK BİR GÖVDESİ
        OLMADIĞI için hiçbir temas hiçbir yerde görünmez. Ölçüm bu boşluğu
        kapatmadan "boşluk şu kadar" diyemez.

        Silindir, flanş yüzünden TCP'ye doğru uzanır; merkezi ikisinin
        ortasındadır.
        """
        alet_yolu = ayarlar.varsa(self._hucre_cfg, "alet.tanim_dosyasi")
        if alet_yolu is None:
            return None, None
        alet_cfg = ayarlar.yukle(str(alet_yolu))
        carpisma = ayarlar.varsa(alet_cfg, "alet.carpisma")
        if carpisma is None:
            return None, None

        boy_m = float(ayarlar.al(carpisma, "boy_m"))
        yaricap_m = float(ayarlar.al(carpisma, "yaricap_m"))
        govde = self._istemci.createMultiBody(
            baseMass=0.0,
            baseCollisionShapeIndex=self._istemci.createCollisionShape(
                pb.GEOM_CYLINDER, radius=yaricap_m, height=boy_m
            ),
        )
        return govde, Poz.rpy_den([0.0, 0.0, boy_m / 2.0], [0.0, 0.0, 0.0])

    def _kutu_yap(self, boyut_m: Sequence[float], poz_dunyada: Poz) -> int:
        yari = [float(olcu) / 2.0 for olcu in boyut_m]
        return self._istemci.createMultiBody(
            baseMass=0.0,
            baseCollisionShapeIndex=self._istemci.createCollisionShape(
                pb.GEOM_BOX, halfExtents=yari
            ),
            basePosition=poz_dunyada.konum_m,
            baseOrientation=poz_dunyada.yonelim_quat,
        )

    # --- her turda ------------------------------------------------------

    def parcayi_koy(self, poz_dunyada: Poz) -> None:
        """Parçayı ikizde de aynı poza koyar.

        Parça sim/sahne.py'de TEK BİR ÇARPIŞMA KUTUSUDUR; delikler ve vida
        başları yalnız görsel çocuk şekillerdir (linkCollisionShapeIndices
        hepsi -1). Yani kutu birebir aynı geometridir, yaklaşıklık değil.
        """
        if self._parca is None:
            self._parca = self._kutu_yap(
                ayarlar.al(self._parca_cfg, "parca.govde.boyut_m"), poz_dunyada
            )
            self._engeller["parca"] = self._parca
        else:
            self._istemci.resetBasePositionAndOrientation(
                self._parca, poz_dunyada.konum_m, poz_dunyada.yonelim_quat
            )

    # --- her örnekte ----------------------------------------------------

    def durusa_getir(self, eklem_acilari_rad: Sequence[float]) -> Poz:
        """İkizi verilen duruşa getirir ve flanşın ikizdeki pozunu döndürür."""
        for indeks, aci in zip(self._eklem_indeksleri, eklem_acilari_rad):
            self._istemci.resetJointState(self._robot, indeks, float(aci))

        durum = self._istemci.getLinkState(self._robot, self._flans_indeksi)
        flans_dunyada = Poz(
            konum_m=tuple(durum[4]), yonelim_quat=tuple(durum[5])
        )
        # Braket taşınmaz: URDF'in uzvu olduğu için eklem açıları verilince
        # kendiliğinden doğru yere gider (adım 1c). Alet hâlâ ayrı gövdedir.
        if self._alet is not None:
            alet_dunyada = cerceveler.carp(flans_dunyada, self._alet_ofseti_flansta)
            self._istemci.resetBasePositionAndOrientation(
                self._alet, alet_dunyada.konum_m, alet_dunyada.yonelim_quat
            )
        return flans_dunyada

    def _govdeler(self) -> list[tuple[str, int, int]]:
        """Boşluğu ölçülecek her gövde: (ad, pybullet gövdesi, link indeksi).

        Kolun uzuvları — kamera braketi DAHİL — tek bir gövdenin linkleridir;
        yalnız alet ayrı bir gövdedir (URDF'te yoktur). Ayrım yalnız sorgunun
        biçimini değiştirir, ölçülen şeyi değil.

        Braket 2026-09-06'ya kadar burada elle eklenen bir kutuydu; adım 1c'de
        URDF'e girince bu liste onu `_link_adlari`'ndan kendiliğinden alıyor.
        Çift adı da o yüzden "braket" değil "kamera_braketi" oldu.
        """
        govdeler = [
            (ad, self._robot, link) for link, ad in sorted(self._link_adlari.items())
        ]
        if self._alet is not None:
            govdeler.append(("alet", self._alet, -1))
        return govdeler

    def ciftler(self) -> list[tuple[str, tuple[int, int], tuple[int, int]]]:
        """Ölçülecek bütün çiftler: gövde-gövde ve gövde-engel."""
        govdeler = self._govdeler()
        cikti = []
        for sira, (ad_a, govde_a, link_a) in enumerate(govdeler):
            for ad_b, govde_b, link_b in govdeler[sira + 1:]:
                cikti.append(
                    (f"{ad_a} <-> {ad_b}", (govde_a, link_a), (govde_b, link_b))
                )
            for engel_adi, engel in self._engeller.items():
                cikti.append(
                    (f"{ad_a} <-> {engel_adi}", (govde_a, link_a), (engel, -1))
                )
        return cikti

    def yapisal_ciftleri_bul(
        self,
        limitler: Sequence[tuple[float, float]],
        ornek_sayisi: int,
        tohum: int,
    ) -> dict[str, float]:
        """Hiçbir duruşta ayrılmayan çiftleri ÖLÇEREK bulur.

        Bir çiftin rastgele geçerli duruşlarda gördüğü EN GENİŞ boşluk hâlâ
        negatifse, o çift gövdelerin eklemde üst üste binmesidir; çarpışma
        değildir ve ölçümden elenir.

        Neden indeks aritmetiğiyle değil: link_4 ile link_5 aynı eklem
        merkezini paylaşıyor, bu yüzden komşu OLMAYAN link_3 <-> link_5 de
        yapısal çıkıyor (dosya başındaki ölçüm). "Komşuları atla" kuralı
        bunu kaçırır ve korumaya kalıcı bir sahte alarm bırakırdı.

        Parça bilerek dışarıda: o her turda başka yere konur, yapısal
        olamaz. Tarama parça sahneye girmeden koşulur.
        """
        secici = random.Random(tohum)
        en_genis: dict[str, float] = {}
        for _ in range(ornek_sayisi):
            durus = [secici.uniform(alt, ust) for alt, ust in limitler]
            self.durusa_getir(durus)
            for ad, (govde_a, link_a), (govde_b, link_b) in self.ciftler():
                bosluk = self._en_yakin_m(govde_a, govde_b, link_a, link_b)
                if bosluk is None:
                    en_genis[ad] = float("inf")
                elif bosluk > en_genis.get(ad, float("-inf")):
                    en_genis[ad] = bosluk

        self._yapisal = {
            ad for ad, deger in en_genis.items() if deger < _YAPISAL_ESIK_M
        }
        return {ad: en_genis[ad] for ad in self._yapisal}

    @property
    def yapisal(self) -> set[str]:
        return self._yapisal

    def bosluklar(self, tarama_mesafesi_m: float) -> list[tuple[str, float]]:
        """Yapısal olmayan bütün çiftlerin boşlukları. Negatif = iç içe."""
        sonuc: list[tuple[str, float]] = []
        for ad, (govde_a, link_a), (govde_b, link_b) in self.ciftler():
            if ad in self._yapisal:
                continue
            bosluk = self._en_yakin_m(
                govde_a, govde_b, link_a, link_b, tarama_mesafesi_m
            )
            if bosluk is not None:
                sonuc.append((ad, bosluk))
        return sonuc

    def _en_yakin_m(
        self,
        govde_a: int,
        govde_b: int,
        link_a: int,
        link_b: int,
        mesafe_m: float = _YAPISAL_TARAMA_MESAFESI_M,
    ) -> Optional[float]:
        noktalar = self._istemci.getClosestPoints(
            govde_a, govde_b, mesafe_m, linkIndexA=link_a, linkIndexB=link_b
        )
        if not noktalar:
            return None
        return min(float(nokta[8]) for nokta in noktalar)

    def kes(self) -> None:
        self._istemci.disconnect()


class Olcum:
    """Koşu boyunca biriken en dar boşluklar."""

    def __init__(
        self, ikiz: Ikiz, tarama_mesafesi_m: float, orneklem: int, izlenen_cift: str
    ) -> None:
        self._ikiz = ikiz
        self._tarama_mesafesi_m = tarama_mesafesi_m
        self._orneklem = orneklem
        self.ornek = 0
        self.atlanan_ornek = 0
        self.ciftler: dict[str, CiftKaydi] = {}

        # --- hareket segmenti profili (V1b) ---
        # AŞMA ile OTURMUŞ HATA farklı şeylerdir ve farklı çözümleri vardır:
        # aşma hareket sırasındaki en derin noktadır, oturmuş hata hareket
        # bittiğindeki değerdir. İkisini AYNI koşudan almak, iki ayrı koşuyu
        # karşılaştırma hatasını da ortadan kaldırır.
        self._izlenen_cift = izlenen_cift
        self._segment_en_derin_m: Optional[float] = None
        self._segment_son_m: Optional[float] = None
        self.segmentler: list[Segment] = []

    def ornekle(
        self,
        eklem_acilari_rad: Sequence[float],
        flans_pozu_dunyada: Poz,
        uc_pozu_dunyada: Poz,
    ) -> None:
        self.ornek += 1
        if self.ornek % self._orneklem != 0:
            self.atlanan_ornek += 1
            return

        ikiz_flansi = self._ikiz.durusa_getir(eklem_acilari_rad)
        sapma_m = ikiz_flansi.konum_farki_m(flans_pozu_dunyada)
        if sapma_m > _IKIZ_TUTARLILIK_M:
            raise SurucuHatasi(
                f"ikiz uretim sahnesinden ayristi: flans sapmasi {sapma_m:.3e} m "
                f"(sinir {_IKIZ_TUTARLILIK_M:.0e}). Olculen sahne yanlis."
            )

        for ad, bosluk_m in self._ikiz.bosluklar(self._tarama_mesafesi_m):
            if ad == self._izlenen_cift:
                self._segment_son_m = bosluk_m
                if (
                    self._segment_en_derin_m is None
                    or bosluk_m < self._segment_en_derin_m
                ):
                    self._segment_en_derin_m = bosluk_m
            kayit = self.ciftler.get(ad)
            if kayit is None or bosluk_m < kayit.en_dar_m:
                self.ciftler[ad] = CiftKaydi(
                    ad=ad,
                    en_dar_m=bosluk_m,
                    eklem_acilari_rad=tuple(float(aci) for aci in eklem_acilari_rad),
                    uc_pozu_dunyada=uc_pozu_dunyada.konum_m,
                    ornek_no=self.ornek,
                )

    def segmenti_kapat(self) -> None:
        """Bir hareket bitti: o hareketin en derin ve son değeri kaydedilir.

        Sarmalayıcı bunu `bitti_mi()` False'tan True'ya döndüğünde çağırır —
        yani tam olarak sürücünün "hareket bitti" dediği anda.
        """
        if self._segment_en_derin_m is None or self._segment_son_m is None:
            return
        self.segmentler.append(
            Segment(
                en_derin_m=self._segment_en_derin_m,
                bitis_m=self._segment_son_m,
            )
        )
        self._segment_en_derin_m = None
        self._segment_son_m = None

    def bastiran_segmentler(self) -> list["Segment"]:
        """Komutlanan düzlemin ALTINDA BİTEN hareketler — temas inişleri.

        Ölçüt segmentin BİTİŞ değeridir, en derin noktası değil. Fark önemli
        ve ölçülerek bulundu: kalkış hareketi zaten bastırılmış noktadan
        BAŞLADIĞI için en derin noktası da negatiftir; "en derin < 0" ölçütü
        kalkışları da temas sanıyordu (5 turda 28 segment, oysa iniş 15).

        Bitiş ölçütü eşiksizdir ve kendiliğinden ayırır: iniş dipte biter
        (negatif), yaklaşma ve kalkış plakanın 60 mm üstünde biter (pozitif).
        Bir yükseklik eşiği uydurmak gerekmiyor.
        """
        return [segment for segment in self.segmentler if segment.bitis_m < 0.0]

    def dalip_cikan_segment_sayisi(self) -> int:
        """Düzlemin altına inip ÜSTÜNDE biten hareketler.

        Bugün bunlar kalkışlardır. Sayı beklenmedik biçimde büyürse iniş
        hedefini tutturamayan bir hareket var demektir; sessiz kalmasın.
        """
        return sum(
            1
            for segment in self.segmentler
            if segment.en_derin_m < 0.0 <= segment.bitis_m
        )

    def dikey_raporu(self) -> dict[str, Any]:
        """Aşma ile oturmuş hatanın ayrıştırılmış hâli. Hepsi mm."""
        bastiranlar = self.bastiran_segmentler()
        if not bastiranlar:
            return {"temas_inisi": 0, "segment": len(self.segmentler)}
        en_derinler = [-segment.en_derin_m * 1000.0 for segment in bastiranlar]
        bitisler = [-segment.bitis_m * 1000.0 for segment in bastiranlar]
        geri_cikislar = [
            (segment.bitis_m - segment.en_derin_m) * 1000.0 for segment in bastiranlar
        ]
        return {
            "segment": len(self.segmentler),
            "temas_inisi": len(bastiranlar),
            "dalip_ustunde_biten": self.dalip_cikan_segment_sayisi(),
            # Hareket SIRASINDA ulaşılan en derin nokta — aşma.
            "asma_ortalama_mm": round(statistics.mean(en_derinler), 3),
            "asma_en_derin_mm": round(max(en_derinler), 3),
            # Hareket BİTTİĞİNDEKİ değer — oturmuş hata.
            "oturmus_ortalama_mm": round(statistics.mean(bitisler), 3),
            "oturmus_en_derin_mm": round(max(bitisler), 3),
            # İkisinin farkı: kol ne kadar dalıp geri çıkmış.
            "geri_cikis_ortalama_mm": round(statistics.mean(geri_cikislar), 3),
            "geri_cikis_en_buyuk_mm": round(max(geri_cikislar), 3),
        }

    def rapor(self) -> dict[str, Any]:
        if not self.ciftler:
            return {"durum": "hicbir cift tarama mesafesine girmedi", "ornek": self.ornek}
        sirali = sorted(self.ciftler.values(), key=lambda kayit: kayit.en_dar_m)
        en_dar = sirali[0]
        return {
            "ornek": self.ornek,
            "olculen_ornek": self.ornek - self.atlanan_ornek,
            "cift_sayisi": len(self.ciftler),
            "en_dar_bosluk_mm": round(en_dar.en_dar_m * 1000.0, 3),
            "en_dar_cift": en_dar.ad,
            "cakisan_cift_sayisi": sum(1 for kayit in sirali if kayit.en_dar_m < 0.0),
        }

    def sirali_ciftler(self) -> list[CiftKaydi]:
        return sorted(self.ciftler.values(), key=lambda kayit: kayit.en_dar_m)


class UretimOkuyucu:
    """Üretim sahnesinden ADIM ATMADAN duruş okur.

    NEDEN GEREKLİ — bu ölçülerek bulundu ve aracın kendisindeki bir hataydı:
    sürücünün `durum_al()` metodu simülasyonu bir adım İLERLETİYOR
    (sim/pybullet_driver.py, `durum_al` içindeki `_ilerlet()`). Örnekleyici
    onu çağırdığında her yoklamada bir yerine iki adım atılıyor; hareket
    döngüsü `while not bitti_mi()` olduğu için varış kontrolü her adımda
    değil her İKİ adımda bir yapılıyor ve kol hedefini daha fazla aşıyor.

    Yani ölçüm, ölçtüğü yörüngeyi bozuyordu — bu aracın dosya başında
    reddettiği şeyin ta kendisi. Duruş bu yüzden üretim istemcisinden
    doğrudan okunur: getJointStates ve getLinkState simülasyonu ilerletmez.

    Robot gövdesi ADIYLA bulunur, sürücünün özel alanına uzanılmaz.
    """

    def __init__(self, istemci: Any, robot_adi: str, uc_link_adi: str) -> None:
        self._istemci = istemci
        self._govde = self._govdeyi_bul(robot_adi)
        self._eklem_indeksleri = [
            indeks
            for indeks in range(istemci.getNumJoints(self._govde))
            if istemci.getJointInfo(self._govde, indeks)[2]
            in (pb.JOINT_REVOLUTE, pb.JOINT_PRISMATIC)
        ]
        self._flans_indeksi = self._link_indeksi(uc_link_adi)

    def _govdeyi_bul(self, robot_adi: str) -> int:
        for sira in range(self._istemci.getNumBodies()):
            kimlik = self._istemci.getBodyUniqueId(sira)
            if self._istemci.getBodyInfo(kimlik)[1].decode() == robot_adi:
                return kimlik
        raise SurucuHatasi(f"robot govdesi uretim sahnesinde bulunamadi: {robot_adi}")

    def _link_indeksi(self, ad: str) -> int:
        for indeks in range(self._istemci.getNumJoints(self._govde)):
            if self._istemci.getJointInfo(self._govde, indeks)[12].decode() == ad:
                return indeks
        raise SurucuHatasi(f"link uretim sahnesinde bulunamadi: {ad}")

    def durus(self) -> tuple[tuple[float, ...], Poz]:
        """Eklem açıları ve flanşın DÜNYA pozu. Simülasyonu ilerletmez."""
        durumlar = self._istemci.getJointStates(self._govde, self._eklem_indeksleri)
        acilar = tuple(float(durum[0]) for durum in durumlar)
        link = self._istemci.getLinkState(
            self._govde, self._flans_indeksi, computeForwardKinematics=1
        )
        return acilar, Poz(konum_m=tuple(link[4]), yonelim_quat=tuple(link[5]))


class OrneklenenKol(RobotDriver):
    """Sürücüyü sarar ve her yoklamada bir örnek alır.

    Neden sarmalayıcı: `bitti_mi()` hareket döngüsünün içinde sıkı bir
    döngüde çağrılır ve simülasyonu bir adım ilerletir (gerçek zamansız
    koşuda). Yani her çağrı bir sim adımıdır ve örnekleme noktası tam
    olarak orasıdır. Üretim kodu değişmez.

    Örnek alınırken sürücünün HİÇBİR metodu çağrılmaz (bkz. UretimOkuyucu):
    `durum_al()` bile simülasyonu ilerletir ve yörüngeyi değiştirirdi.
    """

    def __init__(
        self,
        kol: RobotDriver,
        olcum: Olcum,
        okuyucu: UretimOkuyucu,
        alet_ofseti_flansta: Poz,
    ) -> None:
        self._kol = kol
        self._olcum = olcum
        self._okuyucu = okuyucu
        self._alet_ofseti_flansta = alet_ofseti_flansta
        self._onceki_bitti = True

    def bitti_mi(self) -> bool:
        bitti = self._kol.bitti_mi()
        acilar, flans_dunyada = self._okuyucu.durus()
        self._olcum.ornekle(
            acilar,
            flans_dunyada,
            cerceveler.carp(flans_dunyada, self._alet_ofseti_flansta),
        )
        # False -> True geçişi bir hareketin bittiği andır. Örnek ÖNCE
        # alınır: hareketin son duruşu da segmente girsin.
        if bitti and not self._onceki_bitti:
            self._olcum.segmenti_kapat()
        self._onceki_bitti = bitti
        return bitti

    # --- geri kalanı olduğu gibi aktarılır -------------------------------

    def baglan(self) -> None:
        self._kol.baglan()

    def kes(self) -> None:
        self._kol.kes()

    def durum_al(self) -> RobotDurumu:
        return self._kol.durum_al()

    def eklem_git(self, hedef_eklem_acilari_rad, hiz_olcegi=None) -> None:
        self._kol.eklem_git(hedef_eklem_acilari_rad, hiz_olcegi)

    def poz_git(self, hedef_poz_robot_tabaninda, hiz_olcegi=None) -> None:
        self._kol.poz_git(hedef_poz_robot_tabaninda, hiz_olcegi)

    def dogrusal_git(self, hedef_poz_robot_tabaninda, hiz_olcegi=None) -> None:
        self._kol.dogrusal_git(hedef_poz_robot_tabaninda, hiz_olcegi)

    def dur(self) -> None:
        self._kol.dur()

    def uc_ofseti_ayarla(self, ofset_poz_flans_cercevesinde) -> None:
        self._kol.uc_ofseti_ayarla(ofset_poz_flans_cercevesinde)

    def ileri_kinematik(self, eklem_acilari_rad) -> Poz:
        return self._kol.ileri_kinematik(eklem_acilari_rad)

    def ters_kinematik(self, hedef_poz_robot_tabaninda, tohum_acilar_rad=None):
        return self._kol.ters_kinematik(hedef_poz_robot_tabaninda, tohum_acilar_rad)

    def eklem_limitleri_rad(self):
        return self._kol.eklem_limitleri_rad()


def _engelleri_kutuya_cevir(
    hucre_cfg: dict[str, Any], parca_cfg: dict[str, Any], parca_pozu_dunyada: Poz
) -> list["carpisma.Kutu"]:
    """Mobilya ve parça — taşınabilir modelin beklediği ROBOT TABANI çerçevesinde.

    Model taban çerçevesinde çalışır (kinematics/analitik.py zinciri oradan
    başlar); ikiz ve sahne dünya çerçevesindedir. Dönüşüm burada bir kez
    yapılır ki iki çerçeve karışmasın (docs/CODING_RULES.md: her koordinat hangi
    çerçevede olduğunu adında taşır).
    """
    taban = _poz_ayardan(ayarlar.al(hucre_cfg, "hucre.robot_tabani_dunyada"))
    engeller = []
    for kutu in ayarlar.varsa(hucre_cfg, "hucre.kutular", []):
        poz_dunyada = _poz_ayardan(ayarlar.al(kutu, "poz_dunyada"))
        engeller.append(
            carpisma.Kutu.pozdan(
                str(ayarlar.al(kutu, "ad")),
                cerceveler.cerceveye_al(poz_dunyada, taban),
                ayarlar.al(kutu, "boyut_m"),
            )
        )
    engeller.append(
        carpisma.Kutu.pozdan(
            "parca",
            cerceveler.cerceveye_al(parca_pozu_dunyada, taban),
            ayarlar.al(parca_cfg, "parca.govde.boyut_m"),
        )
    )
    return engeller


def _cift_anahtari(ad: str) -> frozenset:
    """Çift adını sıralamadan bağımsız hâle getirir.

    İkiz çiftleri link indeksine göre, model kendi gövde sırasına göre
    adlandırıyor; "a <-> b" ile "b <-> a" aynı çifttir.
    """
    return frozenset(parca.strip() for parca in ad.split("<->"))


def modeli_dogrula(
    ikiz: Ikiz,
    model: "carpisma.KolModeli",
    engeller: Sequence["carpisma.Kutu"],
    limitler: Sequence[tuple[float, float]],
    baslangic_acilari: Sequence[float],
    secenekler: argparse.Namespace,
) -> int:
    """Taşınabilir modeli PyBullet'e karşı sınar — Faz 10 adım 2'nin kabulü.

    ÖLÇÜT TEK YÖNLÜDÜR: model, PyBullet'in çarpışma dediği hiçbir duruşa
    temiz diyemez (YANLIŞ-TEMİZ SIFIR). Ters yön serbesttir ve ölçülür:
    model karamsardır (kutu kesitli uzuvlar çevrel yarıçapla sarılır,
    kapsül-kutu mesafesinden örnekleme payı düşülür), bu yüzden gerçek
    boşluktan küçük sayılar vermesi BEKLENİR. Beklenen şeyin ne kadar
    olduğu ise ölçülür, varsayılmaz.
    """
    secici = random.Random(secenekler.tohum)
    yapisal = model.yapisal_ciftler(baslangic_acilari) | carpisma.civatali_ciftler(
        model, baslangic_acilari, engeller[0], secenekler.model_adimi
    )
    ikiz.yapisal_ciftleri_bul(limitler, secenekler.yapisal_ornek, secenekler.tohum)

    # BÖLGEYE GÖRE AYRILIYOR ve bu ayrım ölçülerek gerekli oldu. Model,
    # İKİSİNİN DE ÇARPIŞMA DEDİĞİ derin girmelerde PyBullet'ten daha SIĞ bir
    # girme raporlayabiliyor (ölçüldü: 14.1 mm) — çünkü nokta-kutu ölçüsü
    # "en yakın yüze uzaklık", PyBullet'inki ise temas normali boyunca ayırma
    # mesafesidir. İkisi negatif bölgede farklı büyüklüklerdir.
    #
    # BU ZARARSIZDIR ama tek bir sayıya bakılsaydı model "iyimser" görünürdü.
    # Kararı belirleyen bölge sıfırın civarıdır: orada işaret dönerse koruma
    # kirliye temiz der. Ölçülen (500 duruş): karar bölgesinde en büyük
    # iyimserlik -0.021 mm, yani model orada HİÇBİR ZAMAN PyBullet'in
    # üstünde değil.
    _KARAR_BANDI_M = 0.005
    yanlis_temiz: list[tuple[str, float, float]] = []
    en_iyimser_karar_bandi = (-math.inf, "")
    en_iyimser_derin = (-math.inf, "")
    karamsarliklar: list[float] = []
    karar_bandi_ornegi = 0
    karsilastirilan = 0

    for ornek in range(secenekler.model_ornek):
        durus = [secici.uniform(alt, ust) for alt, ust in limitler]
        ikiz.durusa_getir(durus)
        gercek = {
            _cift_anahtari(ad): bosluk
            for ad, bosluk in ikiz.bosluklar(secenekler.tarama_mesafesi)
        }
        tahmin = carpisma.bosluklar(
            model, durus, engeller, secenekler.model_adimi, yapisal
        )
        for ad, model_m in tahmin.items():
            anahtar = _cift_anahtari(ad)
            if anahtar not in gercek:
                continue
            pybullet_m = gercek[anahtar]
            karsilastirilan += 1
            fark = model_m - pybullet_m
            karamsarliklar.append(-fark)
            if pybullet_m > -_KARAR_BANDI_M:
                karar_bandi_ornegi += 1
                if fark > en_iyimser_karar_bandi[0]:
                    en_iyimser_karar_bandi = (fark, ad)
            elif fark > en_iyimser_derin[0]:
                en_iyimser_derin = (fark, ad)
            if pybullet_m < 0.0 <= model_m:
                yanlis_temiz.append((ad, pybullet_m, model_m))

    loglama.olay(
        _kayitci, "model_dogrulamasi",
        durus=secenekler.model_ornek,
        karsilastirilan_cift=karsilastirilan,
        yanlis_temiz=len(yanlis_temiz),
        karar_bandi_ornegi=karar_bandi_ornegi,
        karar_bandinda_en_iyimser_mm=round(en_iyimser_karar_bandi[0] * 1000.0, 4),
        karar_bandinda_en_iyimser_cift=en_iyimser_karar_bandi[1],
        derin_girmede_en_iyimser_mm=round(en_iyimser_derin[0] * 1000.0, 4)
        if en_iyimser_derin[0] > -math.inf else None,
        karamsarlik_ortalama_mm=round(statistics.mean(karamsarliklar) * 1000.0, 3)
        if karamsarliklar else None,
        karamsarlik_en_buyuk_mm=round(max(karamsarliklar) * 1000.0, 3)
        if karamsarliklar else None,
        ornekleme_adimi_mm=secenekler.model_adimi * 1000.0,
    )
    for ad, pybullet_m, model_m in yanlis_temiz[:10]:
        loglama.hata(
            _kayitci, "yanlis_temiz",
            cift=ad,
            pybullet_mm=round(pybullet_m * 1000.0, 3),
            model_mm=round(model_m * 1000.0, 3),
        )
    return 1 if yanlis_temiz else 0


def main(argv: Optional[list[str]] = None) -> int:
    secenekler = _secenekleri_oku(argv)

    robot_cfg = ayarlar.yukle("robot.yaml")
    hucre_cfg = ayarlar.yukle("cell.yaml")
    vision_cfg = ayarlar.yukle("vision.yaml")
    senaryo_cfg = ayarlar.yukle(secenekler.senaryo)
    loglama.kur(ayarlar.al(hucre_cfg, "log"))

    # Ölçüm koşusu penceresizdir ve gerçek zamansızdır: her bitti_mi() tek
    # sim adımı atsın, örnekleme duvar saatinin hızına bağlı olmasın.
    hucre_cfg["simulasyon"]["gui"] = False
    hucre_cfg["simulasyon"]["gercek_zamanli"] = False

    for atama in secenekler.ayar:
        _ayari_ez(robot_cfg, atama)
        loglama.olay(_kayitci, "ayar_ezildi", atama=atama)

    kol = fabrika.robot_surucusu_yap(robot_cfg, hucre_cfg)
    kol.baglan()
    kamera = fabrika.kamera_yap(hucre_cfg, kol)
    kamera.baglan()
    parca_sahnesi = fabrika.parca_sahnesi_yap(hucre_cfg, kol)
    if parca_sahnesi is None:
        loglama.hata(_kayitci, "olcum_yapilamaz", sebep="gercek_hucrede_ikiz_kurulamaz")
        return 1

    parca_cfg = ayarlar.yukle(
        secenekler.parca or ayarlar.al(senaryo_cfg, "senaryo.parca")
    )

    ikiz = Ikiz(robot_cfg, hucre_cfg, parca_cfg)

    if secenekler.modeli_dogrula:
        # Doğrulama çevrimi KOŞMAZ: karşılaştırılan şey yörünge değil,
        # geometri. Parça bir kez konur, duruşlar eklem limitleri içinden
        # rastgele çekilir — adım 0'ın %42.1'i çarpışan taramasıyla aynı
        # kaynak, aynı tohum.
        parca_pozu = parca_sahnesi.yerlestir()
        ikiz.parcayi_koy(parca_pozu)
        alet_yolu = ayarlar.varsa(hucre_cfg, "alet.tanim_dosyasi")
        model = carpisma.KolModeli.ayardan(
            ayarlar.yukle(str(ayarlar.al(robot_cfg, "robot.tasarim_dosyasi"))),
            ayarlar.yukle(str(alet_yolu)) if alet_yolu else None,
        )
        engeller = _engelleri_kutuya_cevir(hucre_cfg, parca_cfg, parca_pozu)
        try:
            return modeli_dogrula(
                ikiz, model, engeller, kol.eklem_limitleri_rad(),
                ayarlar.al(robot_cfg, "robot.baslangic_eklem_acilari_rad"),
                secenekler,
            )
        finally:
            kamera.kes()
            kol.kes()
            ikiz.kes()

    olcum = Olcum(
        ikiz, secenekler.tarama_mesafesi, secenekler.orneklem, secenekler.izlenen_cift
    )
    okuyucu = UretimOkuyucu(
        kol.istemci(),
        str(ayarlar.al(robot_cfg, "robot.ad")),
        str(ayarlar.al(robot_cfg, "robot.uc_link_adi")),
    )

    hucre = Hucre(
        kol=OrneklenenKol(kol, olcum, okuyucu, fabrika.alet_ofseti(hucre_cfg)),
        kamera=kamera,
        dedektor=fabrika.dedektor_yap(vision_cfg, parca_cfg, hucre_cfg),
        model=parca_modeli.yukle(parca_cfg),
        robot_cfg=robot_cfg,
        hucre_cfg=hucre_cfg,
        vision_cfg=vision_cfg,
    )

    # YAPISAL ÇİFTLER ÖNCE ELENİR. Parça henüz sahnede değil: parça her turda
    # başka yere konur, yapısal olamaz.
    yapisal = ikiz.yapisal_ciftleri_bul(
        kol.eklem_limitleri_rad(), secenekler.yapisal_ornek, secenekler.tohum
    )
    loglama.olay(
        _kayitci, "yapisal_ciftler_elendi",
        sayi=len(yapisal), ornek=secenekler.yapisal_ornek, tohum=secenekler.tohum,
    )
    for ad, en_genis_m in sorted(yapisal.items(), key=lambda oge: -oge[1]):
        loglama.olay(
            _kayitci, "yapisal_cift",
            cift=ad, en_genis_bosluk_mm=round(en_genis_m * 1000.0, 3),
        )

    loglama.olay(
        _kayitci, "carpisma_olcumu_basladi",
        tur=secenekler.tur, orneklem=secenekler.orneklem,
        tarama_mesafesi_mm=secenekler.tarama_mesafesi * 1000.0,
        olculen_cift=len(ikiz.ciftler()) - len(yapisal),
    )

    try:
        for tur_no in range(secenekler.tur):
            parca_pozu = parca_sahnesi.yerlestir()
            ikiz.parcayi_koy(parca_pozu)
            tur = cevrim.bir_tur_kos(hucre, senaryo_cfg)
            if tur.basarisiz_tarama is not None:
                loglama.uyari(
                    _kayitci, "tur_yarida_kaldi",
                    tur=tur_no + 1, sebep=tur.basarisiz_tarama.sebep,
                )
    except SurucuHatasi as hatasi:
        loglama.hata(
            _kayitci, "olcum_kesildi",
            sebep=type(hatasi).__name__, mesaj=str(hatasi),
        )
        return 1
    finally:
        kamera.kes()
        kol.kes()

    koruma_modulu.bosluk_raporu(hucre.koruma)
    rapor = olcum.rapor()
    loglama.olay(_kayitci, "carpisma_olcumu_bitti", **rapor)
    _ciftleri_yaz(olcum, secenekler.cift_sayisi)
    loglama.olay(
        _kayitci, "dikey_profil", cift=secenekler.izlenen_cift, **olcum.dikey_raporu()
    )
    return 0


def _ciftleri_yaz(olcum: Olcum, kac: int) -> None:
    """En dar çiftleri tek tek yazar — hangi geometri hangi duruşta dar."""
    for kayit in olcum.sirali_ciftler()[:kac]:
        loglama.olay(
            _kayitci, "en_dar_cift",
            cift=kayit.ad,
            bosluk_mm=round(kayit.en_dar_m * 1000.0, 3),
            eklem_rad=[round(aci, 4) for aci in kayit.eklem_acilari_rad],
            uc_tabanda_m=[round(deger, 4) for deger in kayit.uc_pozu_dunyada],
        )


def _ayari_ez(kaynak: dict[str, Any], atama: str) -> None:
    """`a.b.c=deger` biçiminde tek bir ayarı geçersiz kılar.

    NEDEN VAR — sebep süzgeci için (PROJE.md §3, dikey sapma): "aşma mı, yay
    sagittası mı, tork mu" sorusu ancak HER SEFERİNDE TEK DEĞİŞKEN
    değiştirilerek cevaplanır. Ayar dosyasını elle değiştirip geri almak
    yediye yakın koşuda hataya açık; üstelik değiştirilmiş dosyayla koşulan
    bir ölçüm sessizce yanlış etiketlenir.

    Yalnız ÖLÇÜM aracında var. Üretim kodu ayarını buradan almaz.
    """
    anahtar, _, ham_deger = atama.partition("=")
    if not _:
        raise SurucuHatasi(f"ayar ezmesi 'a.b.c=deger' bicimde olmali: {atama!r}")

    parcalar = anahtar.split(".")
    dugum: Any = kaynak
    for ad in parcalar[:-1]:
        if not isinstance(dugum, dict) or ad not in dugum:
            raise SurucuHatasi(f"ezilecek ayar anahtari yok: {anahtar}")
        dugum = dugum[ad]
    if not isinstance(dugum, dict) or parcalar[-1] not in dugum:
        raise SurucuHatasi(f"ezilecek ayar anahtari yok: {anahtar}")

    # Tip mevcut değerden alınır: ayarın kendisi neyse o. Böylece "1" yazınca
    # int, "1.0" yazınca float olma sürprizi olmaz.
    mevcut = dugum[parcalar[-1]]
    dugum[parcalar[-1]] = type(mevcut)(ham_deger) if mevcut is not None else ham_deger


def _poz_ayardan(kayit: dict[str, Any]) -> Poz:
    return Poz.rpy_den(ayarlar.al(kayit, "konum_m"), ayarlar.al(kayit, "rpy_rad"))


def _urdf_yolu(kaynak: str, yol: str) -> str:
    """URDF yolunu çözer — sim/pybullet_driver.py ile aynı kural."""
    if str(kaynak) == "pybullet_data":
        return str(yol)
    return str(Path(__file__).resolve().parent.parent / str(yol))


def _secenekleri_oku(argv: Optional[list[str]]) -> argparse.Namespace:
    ayristirici = argparse.ArgumentParser(
        description="Çarpışma boşluğu ölçümü (Faz 10 adım 0) — hiçbir şeyi düzeltmez"
    )
    ayristirici.add_argument(
        "--tur", type=int, default=5, help="kaç tur koşulacak",
    )
    ayristirici.add_argument(
        "--senaryo", default="senaryo/delik_dolasma.yaml", help="senaryo tarif dosyası",
    )
    ayristirici.add_argument("--parca", help="parça tarifini buradan al")
    ayristirici.add_argument(
        "--orneklem", type=int, default=1,
        help="kaç sim adımında bir tam tarama yapılsın (1 = her adım)",
    )
    ayristirici.add_argument(
        "--tarama-mesafesi", type=float, default=0.05,
        help="bu mesafeden uzak çiftler hiç raporlanmaz (m). Ölçümün sınırıdır, "
             "fiziksel bir eşik DEĞİLDİR: büyütmek yalnız yavaşlatır",
    )
    ayristirici.add_argument(
        "--cift-sayisi", type=int, default=12,
        help="raporda kaç çift tek tek yazılsın",
    )
    ayristirici.add_argument(
        "--ayar", action="append", default=[], metavar="a.b.c=deger",
        help="robot.yaml'daki tek bir ayari ezer (sebep suzgeci icin). "
             "Birden cok kez verilebilir",
    )
    ayristirici.add_argument(
        "--izlenen-cift", default="alet <-> parca",
        help="dikey profili cikarilacak cift; bu ciftin boslugu, ucun "
             "komutlanan duzleme gore isaretli konumudur",
    )
    ayristirici.add_argument(
        "--modeli-dogrula", action="store_true",
        help="kinematics/carpisma.py'yi PyBullet'e karsi sinar (Faz 10 adim 2). "
             "Cevrim kosmaz; kabul olcutu YANLIS-TEMIZ SIFIR",
    )
    ayristirici.add_argument(
        "--model-ornek", type=int, default=500,
        help="dogrulamada kac rastgele durus taransin",
    )
    ayristirici.add_argument(
        "--model-adimi", type=float, default=0.002,
        help="kapsul-kutu mesafesinde dogru parcasi ornekleme araligi (m). "
             "Yarisi sonuctan pay olarak DUSULUR; kucultmek modeli "
             "keskinlestirir, buyutmek karamsarlastirir",
    )
    ayristirici.add_argument(
        "--yapisal-ornek", type=int, default=200,
        help="yapısal çiftleri elemek için kaç rastgele duruş taransın",
    )
    ayristirici.add_argument(
        "--tohum", type=int,
        default=int(ayarlar.al(ayarlar.yukle("robot.yaml"), "ik.dogrulama.rastgele_tohumu")),
        help="yapısal tarama rastgele tohumu (varsayılan robot.yaml'daki ölçüm tohumu)",
    )
    return ayristirici.parse_args(argv)


if __name__ == "__main__":
    sys.exit(main())
