"""Kalite hükmü — "bu parça sağlam mı?" sorusunun cevabı.

Dedektör leke ölçer, eşleştirici o lekelere delik kimliği verir. Bu modül
ikisinin çıktısını tarifle karşılaştırır ve parça için tek bir hüküm üretir:

  GECTI      her delik açılmış, yerinde, doğru çapta, içi beklenen gibi.
  KALDI      en az bir delikte kesin kusur var.
  TEKRAR_BAK görüntü hüküm vermeye yetmiyor.

**TEKRAR_BAK bilinçli bir üçüncü cevap.** Bozuk görüntüde "geçti" demek
kusurlu parçayı hatta salmaktır; "kaldı" demek sağlam parçayı atmaktır.
İkisi de yanlış, ama birincisi pahalıdır. Emin olamayan sistem bunu
söylemelidir.

Modül saftır: cv2 tanımaz, kamera bilmez. Yalnız `Oturtma` ve tarifle çalışır.
Her delik için dört soru sorulur: açılmış mı, yerinde mi, çapı doğru mu, içi
beklenen gibi mi.
"""

from __future__ import annotations

import math
import statistics
from dataclasses import dataclass
from typing import Any, Optional

from common import ayarlar
from common.parca_modeli import DelikModeli, ParcaModeli
from vision.detector import DURUM_HATALI
from vision.eslestirici import Oturtma

HUKUM_GECTI = "gecti"
HUKUM_KALDI = "kaldi"
HUKUM_TEKRAR_BAK = "tekrar_bak"

# Bir deliğin bulgusu. TAMAM dışındakiler kusur ya da belirsizliktir.
BULGU_TAMAM = "tamam"
BULGU_ACILMAMIS = "acilmamis"  # görüntüde hiç delik yok
BULGU_KAYMIS = "kaymis"  # delik var ama tarifteki yerinde değil
BULGU_CAP_HATALI = "cap_hatali"
BULGU_ICI_YANLIS = "ici_yanlis"  # pim eksik / vida deliği dolu
BULGU_BELIRSIZ = "belirsiz"  # tespit var ama güvenilmez

_KUSURLAR = (BULGU_ACILMAMIS, BULGU_KAYMIS, BULGU_CAP_HATALI, BULGU_ICI_YANLIS)

SEBEP_OTURTMA_GECERSIZ = "oturtma_gecersiz"
SEBEP_KIMLIK_BELIRSIZ = "kimlik_belirsiz"
SEBEP_DOYGUNLUK = "doygunluk"
SEBEP_GENEL_SAPMA = "genel_sapma"
SEBEP_TAMAM = "tamam"


@dataclass(frozen=True)
class DelikBulgusu:
    """Tek bir model deliğinin kalite sonucu.

    sapma_mm / cap_mm: ölçülen değerler (kayıp deliklerde None). Küçük sapma
    iyidir; cap_mm beyan edilen çapa ne kadar yakınsa o kadar iyidir.
    """

    ad: str
    tip: str
    bulgu: str
    sapma_mm: Optional[float] = None
    cap_mm: Optional[float] = None
    aciklama: str = ""


@dataclass(frozen=True)
class KaliteHukmu:
    hukum: str
    bulgular: tuple[DelikBulgusu, ...]
    sebep: str = SEBEP_TAMAM

    def kusurlar(self) -> tuple[DelikBulgusu, ...]:
        return tuple(b for b in self.bulgular if b.bulgu in _KUSURLAR)

    def ozet(self) -> str:
        """Operatör için tek satır: 'KALDI: vida_1_2 acilmamis, pim_0_0 ici_yanlis'."""
        if self.hukum == HUKUM_GECTI:
            return "GECTI"
        if self.hukum == HUKUM_TEKRAR_BAK:
            return f"TEKRAR BAK ({self.sebep})"
        parcalar = ", ".join(f"{b.ad} {b.bulgu}" for b in self.kusurlar())
        return f"KALDI: {parcalar}"


def degerlendir(
    oturtma: Oturtma,
    model: ParcaModeli,
    vision_cfg: dict[str, Any],
    doygunluk_orani: Optional[float] = None,
) -> KaliteHukmu:
    """Oturtmayı tarifle karşılaştırıp parçanın hükmünü verir.

    doygunluk_orani: dedektörün tanısından (`Tani.doygunluk_orani`), plakanın
        ne kadarının beyaza dayandığı. Verilirse ve eşiği aşarsa hüküm
        TEKRAR_BAK olur: parlayan yüzeyde boş bir delik pimli görünebilir
        (simülasyonda pimi eksik parçaların %20'sine "geçti" denmişti).
    """
    if doygunluk_orani is not None and doygunluk_orani > float(
        ayarlar.al(vision_cfg, "kalite.azami_doygunluk_orani")
    ):
        return KaliteHukmu(HUKUM_TEKRAR_BAK, (), SEBEP_DOYGUNLUK)
    if not oturtma.gecerli:
        # Parça bu model değil ya da yeterince görünmüyor. Bu bir DELİK
        # kusuru değil, o yüzden tek tek bulgu üretilmez.
        return KaliteHukmu(HUKUM_TEKRAR_BAK, (), SEBEP_OTURTMA_GECERSIZ)

    azami_kayma_m = float(ayarlar.al(vision_cfg, "kalite.azami_kayma_m"))
    azami_cap_orani = float(ayarlar.al(vision_cfg, "kalite.azami_cap_sapmasi_orani"))
    cap_katsayisi = float(ayarlar.al(vision_cfg, "kalite.cap_olcum_katsayisi"))
    mutlak_cap_orani = float(ayarlar.al(vision_cfg, "kalite.azami_mutlak_cap_sapmasi_orani"))
    asgari_es_sayisi = int(ayarlar.al(vision_cfg, "kalite.cap_es_asgari_sayisi"))
    es_capi_mm = _es_capi_mm(oturtma, asgari_es_sayisi)
    beklenen_durum = ayarlar.al(vision_cfg, "kalite.beklenen_durum")
    arama_m = float(ayarlar.al(vision_cfg, "kalite.kayip_arama_yaricapi_m"))
    asgari_guven = float(ayarlar.al(vision_cfg, "dedektor.delik.asgari_guven"))

    # Konum, deliğin KENDİSİ dışarıda bırakılarak ölçülür: kaymış tek bir
    # delik en küçük kareler çözümünü kendine doğru çeker ve komşularına da
    # sahte artık bulaştırır; bulaşan artık sağlam delikleri de "kaymış"
    # gösterir (sentetik testte 1 kaymış delik 6 kusur olarak çıktı).
    kayma_m = _birini_disarida_kayma(oturtma.eslesenler, azami_kayma_m)

    bulgular: list[DelikBulgusu] = []
    for delik in model.delikler:
        eslesen = oturtma.delik(delik.ad)
        if eslesen is None:
            bulgular.append(_kayip_delik(delik, oturtma, arama_m))
            continue

        tespit = eslesen.tespit
        cap_mm = float(tespit.nitelikler.get("cap_m", 0.0)) * 1000.0
        sapma_mm = kayma_m[delik.ad] * 1000.0

        if tespit.durum() == DURUM_HATALI or tespit.guven < asgari_guven:
            bulgular.append(
                DelikBulgusu(delik.ad, delik.tip, BULGU_BELIRSIZ, sapma_mm, cap_mm,
                             "tespit guvenilir degil")
            )
            continue

        beklenen = str(beklenen_durum[delik.tip])
        if tespit.durum() != beklenen:
            bulgular.append(
                DelikBulgusu(delik.ad, delik.tip, BULGU_ICI_YANLIS, sapma_mm, cap_mm,
                             f"beklenen {beklenen}, gorulen {tespit.durum()}")
            )
            continue

        # Çap İKİ yoldan sınanır. (1) Aynı çaptaki komşu deliklerin ortancasına
        # göre: bulanıklık gibi her deliği aynı oranda şişiren bozulma sağlam
        # parçayı kusurlu göstermesin (sabit katsayıyla sınanınca bulanıklıkta
        # 5/5 sağlam parça reddedildi). (2) Katsayılı mutlak çapa göre, GEVŞEK:
        # bütün delikler birden yanlış delinmişse komşu karşılaştırması bunu
        # göremez.
        mutlak_sapma = abs(cap_mm / (delik.cap_m * 1000.0 * cap_katsayisi) - 1.0)
        es_anahtari = (delik.cap_m, tespit.durum())
        if es_anahtari in es_capi_mm:
            cap_orani = abs(cap_mm / es_capi_mm[es_anahtari] - 1.0)
            cap_kusurlu = cap_orani > azami_cap_orani or mutlak_sapma > mutlak_cap_orani
        else:
            # Tek başına kalan delik (ör. grubunda yalnız o pimli): karşılaştıracak
            # komşu yok, yalnız gevşek mutlak sınır. Sıkı sınır bulanıklıkta
            # sağlam pimli deliği reddediyordu (13.6 mm, +%5.4).
            cap_orani = mutlak_sapma
            cap_kusurlu = cap_orani > mutlak_cap_orani
        if cap_kusurlu:
            bulgular.append(
                DelikBulgusu(delik.ad, delik.tip, BULGU_CAP_HATALI, sapma_mm, cap_mm,
                             f"cap sapmasi {cap_orani:.0%}")
            )
            continue

        if kayma_m[delik.ad] > azami_kayma_m:
            bulgular.append(
                DelikBulgusu(delik.ad, delik.tip, BULGU_KAYMIS, sapma_mm, cap_mm,
                             f"kayma {sapma_mm:.2f} mm")
            )
            continue

        bulgular.append(DelikBulgusu(delik.ad, delik.tip, BULGU_TAMAM, sapma_mm, cap_mm))

    return _hukme_bagla(
        tuple(bulgular), oturtma,
        float(ayarlar.al(vision_cfg, "kalite.genel_sapma_orani")),
    )


def _kayip_delik(
    delik: DelikModeli, oturtma: Oturtma, arama_m: float
) -> DelikBulgusu:
    """Eşleşmeyen model deliği: yakında artık bir leke varsa kaymıştır.

    Eşleştirici 3 mm'den uzak lekeyi eşleştirmez; uzakta duran bir delik
    "yok" görünür. Yakında eşleşmemiş leke aranır, bulunursa delik açılmamış
    değil kaymış sayılır.
    """
    if oturtma.parca_pozu_dunyada is not None:
        from yetenek.hedefler import delik_pozu

        yer = delik_pozu(oturtma.parca_pozu_dunyada, delik, 0.0).konum_m
        for tespit in oturtma.eslesmeyen_tespitler:
            uzaklik = math.hypot(
                tespit.poz_dunyada.konum_m[0] - yer[0],
                tespit.poz_dunyada.konum_m[1] - yer[1],
            )
            if uzaklik <= arama_m:
                return DelikBulgusu(
                    delik.ad, delik.tip, BULGU_KAYMIS, uzaklik * 1000.0, None,
                    f"tarifteki yerinden {uzaklik * 1000.0:.2f} mm uzakta",
                )
    return DelikBulgusu(delik.ad, delik.tip, BULGU_ACILMAMIS, None, None,
                        "tarifteki yerde delik yok")


def _es_capi_mm(oturtma: Oturtma, asgari_sayi: int) -> dict[tuple[float, str], float]:
    """(beyan çapı, içi durumu) çiftine göre deliklerin ölçülen çap ortancası (mm).

    DURUMA GÖRE de ayrılır: dolu (pimli) delik parlak bir leke, boş delik
    koyu bir leke olarak ölçülüyor ve bulanıklık ikisini farklı şişiriyor
    (bulanıklık 1.5'te pimli delik 13.6 mm, boşlar ~12.9 mm çıktı). Karışık
    grupta sağlam pimli delik "çapı yanlış" görünüyordu.

    Ortanca ortalamadan seçildi: tek büyük delinmiş delik ortalamayı çeker,
    ortancayı çekmez. Grupta `asgari_sayi`dan az delik varsa gruba karşılaştırma
    yapılmaz (iki delikte ortanca bir kusurlu deliği kendine referans alırdı).
    """
    gruplar: dict[tuple[float, str], list[float]] = {}
    for eslesen in oturtma.eslesenler:
        cap = float(eslesen.tespit.nitelikler.get("cap_m", 0.0)) * 1000.0
        if cap > 0.0:
            anahtar = (eslesen.model.cap_m, eslesen.tespit.durum())
            gruplar.setdefault(anahtar, []).append(cap)
    return {
        beyan: statistics.median(olculenler)
        for beyan, olculenler in gruplar.items()
        if len(olculenler) >= asgari_sayi
    }


def _hukme_bagla(
    bulgular: tuple[DelikBulgusu, ...], oturtma: Oturtma, genel_sapma_orani: float
) -> KaliteHukmu:
    # Deliklerin çoğu BİRDEN kayma/çap kusuru gösteriyorsa sebep büyük ihtimalle
    # parça değil ölçümdür (kalibrasyonsuz mercek, kamera oynamış). Altı delik
    # birden kayıp diye parçayı çöpe atmak yerine "tekrar bak" denir.
    # Açılmamış delik delik BAŞINA gerçek kusurdur; sayıma girmez.
    # İçi yanlış da buraya girer: bulanıklık 3 pikselde dedektör BÜTÜN boş
    # delikleri dolu okudu (ölçüldü) ve 5 vida deliği birden "ici_yanlis" çıktı.
    # Delik başına 1-2 yanlış içerik gerçek kusurdur, yarısı birden ölçümdür.
    olcum_kusuru = sum(
        1 for b in bulgular
        if b.bulgu in (BULGU_KAYMIS, BULGU_CAP_HATALI, BULGU_ICI_YANLIS)
    )
    if bulgular and olcum_kusuru / len(bulgular) >= genel_sapma_orani:
        return KaliteHukmu(HUKUM_TEKRAR_BAK, bulgular, SEBEP_GENEL_SAPMA)
    # Kesin kusur, belirsizlikten ağırdır: bir deliği açılmamış gören hüküm
    # diğerinin belirsizliği yüzünden "tekrar bak"a dönmemeli.
    if any(b.bulgu in _KUSURLAR for b in bulgular):
        return KaliteHukmu(HUKUM_KALDI, bulgular)
    if oturtma.belirsiz:
        return KaliteHukmu(HUKUM_TEKRAR_BAK, bulgular, SEBEP_KIMLIK_BELIRSIZ)
    if any(b.bulgu == BULGU_BELIRSIZ for b in bulgular):
        return KaliteHukmu(HUKUM_TEKRAR_BAK, bulgular, BULGU_BELIRSIZ)
    return KaliteHukmu(HUKUM_GECTI, bulgular)


def _birini_disarida_kayma(eslesenler, esik_m: float) -> dict[str, float]:
    """Her delik için: pozdan beklenen yer ile görülen arası (m).

    İki aşamalı, çünkü tek geçiş yetmedi (sentetik testte 2 mm kaymış TEK delik
    5 sağlam komşuyu da 0.3-0.7 mm "kaymış" gösterdi: onların pozu kaymış
    deliği de içeriyordu):
      1. Her delik kendisi dışarıda bırakılarak ölçülür. Eşiği en çok aşan
         delik şüpheli ilan edilir ve havuzdan çıkarılır.
      2. Kalanlar şüpheli çıkarılmış havuza göre yeniden ölçülür; şüpheliler
         de aynı sağlam havuza göre ölçülür. Eşiği aşan şüpheli kalmayana
         kadar tekrar.
    Havuzda en az üç delik kalmalıdır; kalmazsa eşleştirici artığına düşülür.
    """
    sonuc = {e.model.ad: e.artik_m for e in eslesenler}
    supheli: set[str] = set()
    while True:
        havuz = [e for e in eslesenler if e.model.ad not in supheli]
        if len(havuz) < 4:  # 3 delik havuzda kalıp biri ölçülecek
            return sonuc
        kayma = {}
        for hedef in eslesenler:
            pool = [e for e in havuz if e is not hedef]
            kayma[hedef.model.ad] = _pozdan_kayma(hedef, pool)
        # Yalnız şüpheli olmayanlar arasında en kötüsüne bak.
        aday = max(
            (e for e in havuz), key=lambda e: kayma[e.model.ad]
        )
        sonuc = kayma
        if kayma[aday.model.ad] <= esik_m:
            return sonuc
        supheli.add(aday.model.ad)


def _pozdan_kayma(hedef, havuz) -> float:
    """`havuz`daki deliklerden kurulan pozla `hedef`in beklenen yeri ile görüleni arası."""
    model_xy = [e.model.merkez_xy_parcada_m for e in havuz]
    gorulen_xy = [
        (e.tespit.poz_dunyada.konum_m[0], e.tespit.poz_dunyada.konum_m[1]) for e in havuz
    ]
    model_merkez = (
        sum(p[0] for p in model_xy) / len(model_xy),
        sum(p[1] for p in model_xy) / len(model_xy),
    )
    gorulen_merkez = (
        sum(p[0] for p in gorulen_xy) / len(gorulen_xy),
        sum(p[1] for p in gorulen_xy) / len(gorulen_xy),
    )
    capraz = nokta = 0.0
    for (mx, my), (gx, gy) in zip(model_xy, gorulen_xy):
        mx, my = mx - model_merkez[0], my - model_merkez[1]
        gx, gy = gx - gorulen_merkez[0], gy - gorulen_merkez[1]
        capraz += mx * gy - my * gx
        nokta += mx * gx + my * gy
    yaw = math.atan2(capraz, nokta)
    kos, sin = math.cos(yaw), math.sin(yaw)
    mx = hedef.model.merkez_xy_parcada_m[0] - model_merkez[0]
    my = hedef.model.merkez_xy_parcada_m[1] - model_merkez[1]
    beklenen = (
        gorulen_merkez[0] + kos * mx - sin * my,
        gorulen_merkez[1] + sin * mx + kos * my,
    )
    gorulen = hedef.tespit.poz_dunyada.konum_m
    return math.hypot(gorulen[0] - beklenen[0], gorulen[1] - beklenen[1])
