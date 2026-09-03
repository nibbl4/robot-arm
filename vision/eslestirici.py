"""Ölçümü parça modeline oturtan katman — deliklere kimlik veren yer.

Dedektör "şurada koyu bir leke var" der; model "bu parçada şu delikler var"
der. Aradaki köprü burasıdır: hangi lekenin hangi delik olduğunu ve dolayısıyla
parçanın nerede durduğunu söyler.

Bunun olmadığı bir hatta hangi deliğe vida gideceği söylenemez: dedektörün
döndürdüğü n tane leke isimsizdir. Vidalama sırası, atlanacak pim delikleri,
eksik delik uyarısı — hepsi kimlik ister.

**Dedektör arayüzü bu modül için değişmez** (PROJE.md §12). Eşleştirici
dedektörün çıktısını tüketir; dedektör eşleştiriciyi tanımaz.

Çözülen dönüşüm 2 boyutlu ve KATIDIR: x, y, yaw. Ölçek serbest bırakılmaz,
çünkü ölçek biliniyor (1.0) ve serbest bırakılırsa çözücü parçayı büyütüp
küçülterek artığı yapay olarak düşürür — 144 mm yarı köşegende %1'lik bir
ölçek sapması 1.44 mm konum hatası gizler. Ölçeğin 1.0'dan sapması bizim için
bir hata sinyalidir (yanlış parça, yanlış yüzey yüksekliği); onu serbest
bırakmak sinyali yok etmek olurdu.
"""

from __future__ import annotations

import itertools
import logging
import math
from dataclasses import dataclass
from typing import Any, Optional, Sequence

from common import ayarlar
from common import log as loglama
from common.parca_modeli import DelikModeli, ParcaModeli
from driver.base import Poz
from vision.detector import TIP_DELIK, Tespit

_kayitci = logging.getLogger(__name__)

# Oturtma neden geçersiz — operatöre gösterilecek sebepler.
SEBEP_TAMAM = "tamam"
SEBEP_YETERSIZ_TESPIT = "yetersiz_tespit"
SEBEP_HIPOTEZ_YOK = "hipotez_yok"
SEBEP_ARTIK_BUYUK = "artik_buyuk"
SEBEP_INLIER_AZ = "inlier_az"


@dataclass(frozen=True)
class EslesenDelik:
    """Bir model deliği ile onu gösteren tespitin eşleşmesi."""

    model: DelikModeli
    tespit: Tespit
    artik_m: float


@dataclass(frozen=True)
class Oturtma:
    """Modelin görüntüye oturtulmuş hâli.

    parca_pozu_dunyada: n delikten en küçük karelerle çözülmüş poz. Tek bir
        delikten ya da konturdan değil, bütün eşleşen deliklerden geldiği için
        rastgele hata ~sqrt(n) azalır.
    eksik_model_delikleri: modelde var, görüntüde yok. Delik açılmamış ya da
        tıkanmış olabilir — bu bilgi modelsiz bir hatta HİÇ elde edilemez.
    eslesmeyen_tespitler: görüntüde var, modelde yok. Işık yansıması, çapak,
        yabancı cisim.
    belirsiz: aynı tespitleri BAŞKA deliklere atayan, neredeyse aynı iyilikte
        bir çözüm daha var. Simetrik parçada olur; kimlik güvenilmez demektir.
    gecerli: False ise bu parça bu model değildir — hat durdurulmalıdır.
    """

    parca_pozu_dunyada: Optional[Poz]
    eslesenler: tuple[EslesenDelik, ...]
    eksik_model_delikleri: tuple[str, ...]
    eslesmeyen_tespitler: tuple[Tespit, ...]
    artik_rms_m: float
    belirsiz: bool
    gecerli: bool
    sebep: str

    def delik(self, model_adi: str) -> Optional[EslesenDelik]:
        for eslesen in self.eslesenler:
            if eslesen.model.ad == model_adi:
                return eslesen
        return None


def oturt(
    tespitler: Sequence[Tespit],
    model: ParcaModeli,
    vision_cfg: dict[str, Any],
) -> Oturtma:
    """Delik tespitlerini modele oturtur ve kimlikleri atar.

    Yöntem: tam numaralandırmalı inlier oylaması. Her (tespit çifti, model
    çifti) bir dönüşüm hipotezi verir; hipotezler oy sayısına (eşiği tutan
    eşleşme sayısı) göre yarışır; kazananın inlier'larıyla nihai çözüm
    en küçük karelerle hesaplanır.

    Skor olarak artık RMS'i KULLANILMAZ. RMS bütün noktaları eşit dinler:
    tek bir sahte leke (yansıma, çapak) çözümü kendine çeker ve açıyı bozar.
    Oy sayısı bu etkiye kapalıdır — aykırı değer oy veremez, sadece oy
    veremeyenler arasında kalır. Bu, RANSAC'ın çekirdek fikridir; burada
    rastgele örnekleme yerine TAM numaralandırmayla uygulanır, çünkü delik
    sayısı küçüktür (7 nokta -> 21 çift): bütün hipotezler zaten sayılabiliyorken
    rastgele örneklemenin garantili aramaya üstünlüğü yoktur, üstelik
    belirlenimcilik kazanırız — aynı görüntü her koşuda aynı sonucu verir.
    """
    cfg = ayarlar.al(vision_cfg, "eslestirici")
    azami_artik_m = float(ayarlar.al(cfg, "azami_artik_m"))
    asgari_tespit = int(ayarlar.al(cfg, "asgari_tespit_sayisi"))
    asgari_inlier_orani = float(ayarlar.al(cfg, "asgari_inlier_orani"))
    mesafe_payi_kati = float(ayarlar.al(cfg, "hipotez_mesafe_payi_kati"))

    delik_tespitleri = [t for t in tespitler if t.tip == TIP_DELIK]
    model_delikleri = model.delikler

    if len(delik_tespitleri) < asgari_tespit or len(model_delikleri) < 2:
        return _gecersiz(SEBEP_YETERSIZ_TESPIT, delik_tespitleri, model)

    tespit_xy = [(t.poz_dunyada.konum_m[0], t.poz_dunyada.konum_m[1]) for t in delik_tespitleri]
    model_xy = [d.merkez_xy_parcada_m for d in model_delikleri]

    # Hipotez ön elemesi: iki nokta arasındaki MESAFE dönmeyle değişmez.
    # Mesafeleri uyuşmayan çiftler hiç denenmez — hipotez sayısını düşürür.
    mesafe_payi = azami_artik_m * mesafe_payi_kati

    en_iyi: Optional[_Aday] = None
    farkli_en_iyi: Optional[_Aday] = None

    for adet in _hipotezler(tespit_xy, model_xy, mesafe_payi, model.yaw_araligi_rad):
        aday = _adayi_degerlendir(adet, tespit_xy, model_xy, azami_artik_m)
        if aday is None:
            continue
        if en_iyi is None or aday.daha_iyi_mi(en_iyi):
            # Eski en iyi, yeni en iyiden FARKLI bir atama yapıyorsa
            # belirsizlik adayı olarak saklanır.
            if en_iyi is not None and en_iyi.atama != aday.atama:
                if farkli_en_iyi is None or en_iyi.daha_iyi_mi(farkli_en_iyi):
                    farkli_en_iyi = en_iyi
            en_iyi = aday
        elif aday.atama != en_iyi.atama:
            if farkli_en_iyi is None or aday.daha_iyi_mi(farkli_en_iyi):
                farkli_en_iyi = aday

    if en_iyi is None:
        return _gecersiz(SEBEP_HIPOTEZ_YOK, delik_tespitleri, model)

    return _sonucu_kur(
        en_iyi=en_iyi,
        farkli_en_iyi=farkli_en_iyi,
        tespitler=delik_tespitleri,
        tespit_xy=tespit_xy,
        model=model,
        model_xy=model_xy,
        azami_artik_m=azami_artik_m,
        asgari_inlier_orani=asgari_inlier_orani,
        belirsizlik_orani=float(ayarlar.al(cfg, "belirsizlik_orani")),
    )


# --- iç yapılar -----------------------------------------------------------


@dataclass(frozen=True)
class _Aday:
    """Bir dönüşüm hipotezi ve onun oyu.

    atama: (tespit indeksi -> model indeksi) eşleşmeleri, sıralı demet.
        Belirsizlik bu kümeye bakılarak anlaşılır: iki çözüm aynı tespitleri
        FARKLI deliklere atıyorsa gerçekten rakiptirler. Aynı atamayı veren
        yüzlerce hipotez (aynı çözüme götüren farklı nokta çiftleri) birbirinin
        rakibi değildir; onları rakip saymak her oturtmayı "belirsiz"
        göstermek olurdu.
    """

    yaw_rad: float
    oteleme_m: tuple[float, float]
    atama: tuple[tuple[int, int], ...]
    artik_rms_m: float

    def daha_iyi_mi(self, oteki: "_Aday") -> bool:
        """Önce oy sayısı, eşitlikte artık. Artık ASLA tek başına karar vermez."""
        if len(self.atama) != len(oteki.atama):
            return len(self.atama) > len(oteki.atama)
        return self.artik_rms_m < oteki.artik_rms_m


def _hipotezler(
    tespit_xy: list[tuple[float, float]],
    model_xy: list[tuple[float, float]],
    mesafe_payi: float,
    yaw_araligi: Optional[tuple[float, float]],
):
    """(yaw, öteleme) hipotezlerini üretir.

    İki nokta bir katı dönüşümü tam belirler: yaw kenarın yön farkından,
    öteleme ise ağırlık merkezlerinden çıkar.
    """
    for i, j in itertools.combinations(range(len(tespit_xy)), 2):
        t_bas, t_son = tespit_xy[i], tespit_xy[j]
        t_mesafe = math.dist(t_bas, t_son)

        for a, b in itertools.combinations(range(len(model_xy)), 2):
            m_bas, m_son = model_xy[a], model_xy[b]
            if abs(math.dist(m_bas, m_son) - t_mesafe) > mesafe_payi:
                continue

            # İki yönlendirme: (i->a, j->b) ve (i->b, j->a).
            for model_bas, model_son in ((m_bas, m_son), (m_son, m_bas)):
                yaw = math.atan2(t_son[1] - t_bas[1], t_son[0] - t_bas[0]) - math.atan2(
                    model_son[1] - model_bas[1], model_son[0] - model_bas[0]
                )
                yaw = (yaw + math.pi) % (2.0 * math.pi) - math.pi
                if not _yaw_kabul(yaw, yaw_araligi):
                    continue
                yield yaw, _oteleme(yaw, (m_bas, m_son), (t_bas, t_son))


def _yaw_kabul(yaw: float, aralik: Optional[tuple[float, float]]) -> bool:
    """Yönelim önceli — 180° simetri belirsizliğini kıran adım.

    Bu plakanın hem delik ızgarası hem dikdörtgen konturu 180° dönme altında
    kendisiyle örtüşür; görüntüde ayırt edici hiçbir şey yoktur. Parça fiziksel
    olarak simetrikse kamera da simetrik görür — bunun görüntüden çözümü
    yoktur. Çözüm bilgiden gelir: bantta besleme yönü bellidir.

    Aralık None ise eleme yapılmaz; belirsizlik raporlanır, uydurulmaz.
    """
    if aralik is None:
        return True
    alt, ust = aralik
    merkez = (alt + ust) / 2.0
    yari_genislik = (ust - alt) / 2.0
    fark = (yaw - merkez + math.pi) % (2.0 * math.pi) - math.pi
    return abs(fark) <= yari_genislik


def _oteleme(
    yaw: float,
    model_ciftl: tuple[tuple[float, float], tuple[float, float]],
    tespit_ciftl: tuple[tuple[float, float], tuple[float, float]],
) -> tuple[float, float]:
    kosinus, sinus = math.cos(yaw), math.sin(yaw)
    model_merkez = _merkez(model_ciftl)
    tespit_merkez = _merkez(tespit_ciftl)
    return (
        tespit_merkez[0] - (kosinus * model_merkez[0] - sinus * model_merkez[1]),
        tespit_merkez[1] - (sinus * model_merkez[0] + kosinus * model_merkez[1]),
    )


def _merkez(noktalar) -> tuple[float, float]:
    return (
        sum(nokta[0] for nokta in noktalar) / len(noktalar),
        sum(nokta[1] for nokta in noktalar) / len(noktalar),
    )


def _uygula(yaw: float, oteleme: tuple[float, float], nokta: tuple[float, float]):
    kosinus, sinus = math.cos(yaw), math.sin(yaw)
    return (
        kosinus * nokta[0] - sinus * nokta[1] + oteleme[0],
        sinus * nokta[0] + kosinus * nokta[1] + oteleme[1],
    )


def _adayi_degerlendir(
    hipotez: tuple[float, tuple[float, float]],
    tespit_xy: list[tuple[float, float]],
    model_xy: list[tuple[float, float]],
    azami_artik_m: float,
) -> Optional[_Aday]:
    yaw, oteleme = hipotez
    atama = _bire_bir_esleme(yaw, oteleme, tespit_xy, model_xy, azami_artik_m)
    if len(atama) < 2:
        return None

    kareler = 0.0
    for tespit_indeksi, model_indeksi in atama:
        tasinan = _uygula(yaw, oteleme, model_xy[model_indeksi])
        kareler += (
            (tasinan[0] - tespit_xy[tespit_indeksi][0]) ** 2
            + (tasinan[1] - tespit_xy[tespit_indeksi][1]) ** 2
        )
    return _Aday(
        yaw_rad=yaw,
        oteleme_m=oteleme,
        atama=atama,
        artik_rms_m=math.sqrt(kareler / len(atama)),
    )


def _bire_bir_esleme(
    yaw: float,
    oteleme: tuple[float, float],
    tespit_xy: list[tuple[float, float]],
    model_xy: list[tuple[float, float]],
    azami_artik_m: float,
) -> tuple[tuple[int, int], ...]:
    """Eşiği tutan eşleşmeleri bire bir kurar — inlier'lar.

    Bire birlik şart: iki ayrı leke aynı deliğe eşlenirse delik sayısı
    doğru görünür ama kimlikler yanlıştır. En yakın çift önce alınır.
    """
    adaylar = []
    for tespit_indeksi, tespit_noktasi in enumerate(tespit_xy):
        for model_indeksi, model_noktasi in enumerate(model_xy):
            uzaklik = math.dist(_uygula(yaw, oteleme, model_noktasi), tespit_noktasi)
            if uzaklik <= azami_artik_m:
                adaylar.append((uzaklik, tespit_indeksi, model_indeksi))

    adaylar.sort()
    kullanilan_tespit: set[int] = set()
    kullanilan_model: set[int] = set()
    atama: list[tuple[int, int]] = []
    for _, tespit_indeksi, model_indeksi in adaylar:
        if tespit_indeksi in kullanilan_tespit or model_indeksi in kullanilan_model:
            continue
        kullanilan_tespit.add(tespit_indeksi)
        kullanilan_model.add(model_indeksi)
        atama.append((tespit_indeksi, model_indeksi))
    return tuple(sorted(atama))


def _en_kucuk_kareler(
    atama: tuple[tuple[int, int], ...],
    tespit_xy: list[tuple[float, float]],
    model_xy: list[tuple[float, float]],
) -> tuple[float, tuple[float, float]]:
    """Katı 2B dönüşümün kapalı form çözümü (x, y, yaw; ölçek sabit 1.0).

    Ağırlık merkezleri üst üste getirilir, kalan dönme tek bir atan2 ile
    çıkar. Yalnız inlier'larla çağrılır.
    """
    tespit_noktalari = [tespit_xy[i] for i, _ in atama]
    model_noktalari = [model_xy[j] for _, j in atama]
    tespit_merkez = _merkez(tespit_noktalari)
    model_merkez = _merkez(model_noktalari)

    capraz = 0.0
    nokta_carpim = 0.0
    for model_noktasi, tespit_noktasi in zip(model_noktalari, tespit_noktalari):
        model_x = model_noktasi[0] - model_merkez[0]
        model_y = model_noktasi[1] - model_merkez[1]
        tespit_x = tespit_noktasi[0] - tespit_merkez[0]
        tespit_y = tespit_noktasi[1] - tespit_merkez[1]
        capraz += model_x * tespit_y - model_y * tespit_x
        nokta_carpim += model_x * tespit_x + model_y * tespit_y

    yaw = math.atan2(capraz, nokta_carpim)
    kosinus, sinus = math.cos(yaw), math.sin(yaw)
    return yaw, (
        tespit_merkez[0] - (kosinus * model_merkez[0] - sinus * model_merkez[1]),
        tespit_merkez[1] - (sinus * model_merkez[0] + kosinus * model_merkez[1]),
    )


def _sonucu_kur(
    en_iyi: _Aday,
    farkli_en_iyi: Optional[_Aday],
    tespitler: list[Tespit],
    tespit_xy: list[tuple[float, float]],
    model: ParcaModeli,
    model_xy: list[tuple[float, float]],
    azami_artik_m: float,
    asgari_inlier_orani: float,
    belirsizlik_orani: float,
) -> Oturtma:
    """Kazanan hipotezi en küçük karelerle rafine eder ve raporu kurar."""
    # İki noktadan çıkan hipotez kaba bir başlangıçtır; nihai çözüm bütün
    # inlier'lardan gelir. Rastgele hata burada ~sqrt(n) azalır.
    yaw, oteleme = _en_kucuk_kareler(en_iyi.atama, tespit_xy, model_xy)
    atama = _bire_bir_esleme(yaw, oteleme, tespit_xy, model_xy, azami_artik_m)
    if len(atama) >= 2:
        # Rafine çözüm daha çok delik yakalamış olabilir; bir kez daha çöz.
        yaw, oteleme = _en_kucuk_kareler(atama, tespit_xy, model_xy)
    else:
        atama = en_iyi.atama

    eslesenler = []
    kareler = 0.0
    for tespit_indeksi, model_indeksi in atama:
        tasinan = _uygula(yaw, oteleme, model_xy[model_indeksi])
        artik = math.dist(tasinan, tespit_xy[tespit_indeksi])
        kareler += artik * artik
        eslesenler.append(
            EslesenDelik(
                model=model.delikler[model_indeksi],
                tespit=tespitler[tespit_indeksi],
                artik_m=artik,
            )
        )
    artik_rms = math.sqrt(kareler / len(atama)) if atama else float("inf")

    eslesen_tespit_indeksleri = {i for i, _ in atama}
    eslesen_model_indeksleri = {j for _, j in atama}

    # Belirsizlik: aynı tespitleri BAŞKA deliklere atayan, neredeyse aynı
    # iyilikte bir çözüm daha varsa kimlik güvenilmezdir. Simetrik parçada
    # yönelim önceli yoksa tam olarak bu olur.
    belirsiz = bool(
        farkli_en_iyi is not None
        and len(en_iyi.atama) > 0
        and len(farkli_en_iyi.atama) >= belirsizlik_orani * len(en_iyi.atama)
    )

    inlier_orani = len(atama) / len(model.delikler)
    if artik_rms > azami_artik_m:
        gecerli, sebep = False, SEBEP_ARTIK_BUYUK
    elif inlier_orani < asgari_inlier_orani:
        gecerli, sebep = False, SEBEP_INLIER_AZ
    else:
        gecerli, sebep = True, SEBEP_TAMAM

    if not gecerli or belirsiz:
        loglama.uyari(
            _kayitci,
            "oturtma_supheli",
            parca=model.ad,
            sebep=sebep,
            belirsiz=belirsiz,
            inlier=len(atama),
            model_delik=len(model.delikler),
            artik_mm=round(artik_rms * 1000.0, 4),
        )

    return Oturtma(
        parca_pozu_dunyada=_parca_pozu(yaw, oteleme, tespitler, model),
        eslesenler=tuple(eslesenler),
        eksik_model_delikleri=tuple(
            delik.ad
            for indeks, delik in enumerate(model.delikler)
            if indeks not in eslesen_model_indeksleri
        ),
        eslesmeyen_tespitler=tuple(
            tespit
            for indeks, tespit in enumerate(tespitler)
            if indeks not in eslesen_tespit_indeksleri
        ),
        artik_rms_m=artik_rms,
        belirsiz=belirsiz,
        gecerli=gecerli,
        sebep=sebep,
    )


def _parca_pozu(
    yaw: float,
    oteleme: tuple[float, float],
    tespitler: list[Tespit],
    model: ParcaModeli,
) -> Poz:
    """Parça merkezinin dünya pozu.

    x-y çözümden gelir. z ölçülen bir büyüklük değildir: delik ağızları
    plakanın ÜST yüzeyindedir, parça merkezi ise yarım kalınlık altındadır.
    Bu çıkarma yapılmazsa poz sistematik olarak yarım kalınlık kadar yüksek
    çıkar ve gerçek pozla karşılaştırıldığında tam o kadar "sapma" ölçülür —
    ölçülen şey dedektörün hatası değil, iki farklı noktanın karşılaştırılması
    olur.
    """
    ust_yuzey_z = sum(t.poz_dunyada.konum_m[2] for t in tespitler) / len(tespitler)
    merkez_z = ust_yuzey_z - model.govde_boyut_m[2] / 2.0
    return Poz.rpy_den([oteleme[0], oteleme[1], merkez_z], [0.0, 0.0, yaw])


def _gecersiz(sebep: str, tespitler: list[Tespit], model: ParcaModeli) -> Oturtma:
    loglama.uyari(
        _kayitci,
        "oturtma_yapilamadi",
        parca=model.ad,
        sebep=sebep,
        tespit=len(tespitler),
    )
    return Oturtma(
        parca_pozu_dunyada=None,
        eslesenler=(),
        eksik_model_delikleri=tuple(delik.ad for delik in model.delikler),
        eslesmeyen_tespitler=tuple(tespitler),
        artik_rms_m=float("inf"),
        belirsiz=False,
        gecerli=False,
        sebep=sebep,
    )
