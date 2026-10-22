"""Hareket öncesi çarpışma koruması (Faz 10, adım 3).

NEDEN VAR — ölçülmüş bir sayı: sürücünün hareket öncesinde yaptığı tek kontrol
eklem limitidir ve **limitlerin İÇİNDE 5000 duruşun %42.1'i çarpışıyor**, en
derin girme −157.7 mm (PROJE.md §3, Faz 10 adım 0). Görev yolunun bugüne kadar
temiz kalmasını sağlayan hiçbir mekanizma yoktu; yalnız hedeflerin nereye
düştüğünün tesadüfüydü.

--- KOMUT VERİLMEDEN ÖNCE ---

Koruma yolu ÖNCEDEN tarar ve riskliyse kol hiç kıpırdamaz; hareket sırasında
gözcülük yapmaz. Gerekçe: hareket başladıktan sonra durdurmak, gerçek kolda
frenleme mesafesi kadar geç kalır ve o mesafe modellenmemiştir. Hiç
başlamamak, ölçülebilen tek garantidir.

--- İKİ SINIF ÇİFT, ÇÜNKÜ TEMAS GÖREVİN KENDİSİ ---

`inis_derinligi_m: 0.0` — uç plaka yüzeyine DOKUNUR (§2, vida sıkılmıyor).
Yani tek bir "boşluk ≥ pay" kuralı yazılamaz:

  1. HİÇ DEĞMEMELİ — uzuv↔mobilya, uzuv↔uzuv, braket↔her şey, alet↔masa.
  2. DEĞMESİ GÖREV — alet↔parça. Ama çift taramadan ÇIKARILMAZ: plaka
     **delikli** modellenir ve muafiyet yalnız KOMUTLANAN HEDEF DELİĞİN
     silindiridir.

İkinci maddenin gerekçesi bir kör noktadır: çift tamamen muaf tutulsaydı,
oturtma kaydığında ya da hedef dolu yüzeye düştüğünde koruma "bu çift zaten
muaf" derdi ve alet plakanın çeperine dalardı. Delikli modelde o durum
hareket ÖNCESİNDE yakalanır.

--- NEYİ KAPSAMADIĞI (yazılımda taklit edilmez) ---

Masadaki yabancı cisim, plakanın kayması ve motor stall'ı bu koruma tarafından
ÖNLENMEZ: hareket öncesi kontrol yalnız modellediği dünyayı bilir. Bunların
sigortası akım/kuvvet ölçümüdür ve §5'in elektroniğine aittir (Faz 13/14).
"""

from __future__ import annotations

import logging
import math
from dataclasses import dataclass
from typing import Any, Optional, Sequence

import numpy as np

from common import ayarlar
from common import log as loglama
from common.parca_modeli import ParcaModeli
from driver.base import Poz, RobotDriver, SurucuHatasi
from kinematics import carpisma, cerceveler

_kayitci = logging.getLogger(__name__)


@dataclass(frozen=True)
class IzinliDelik:
    """Aletin plakaya DEĞMESİNE izin verilen tek yer: komutlanan hedef delik.

    "Girmesine" değil "değmesine" — ve bu ayrım ÖLÇÜLEREK öğrenildi. İlk
    tasarım aleti deliğin içinden geçiriyor sanıyordu ve izin yarıçapını
    `delik/2 - alet/2` diye hesaplıyordu. Gerçek sayılar:

        delik çapı 12 mm  -> yarıçap 6.0 mm
        alet çapı  16 mm  -> yarıçap 8.0 mm

    Yani UÇ DELİĞE SIĞMIYOR ve sığmaması doğru: §2 vida sıkmıyor, uç delik
    AĞZINDA duruyor (`inis_derinligi_m: 0.0`). Formül negatif yarıçap verip
    muafiyeti tamamen kapatıyordu ve koruma her inişi reddediyordu.

    Doğru ölçüt ucun NEREDE değdiğidir: alet ekseni deliğin ağzının içinde
    kaldığı sürece temas görevin kendisidir. Plakanın başka bir yerine
    değiyorsa — oturtma kaymış, hedef dolu yüzeye düşmüş, öğretilen poz
    yanlış — o temas görev değildir ve hareket reddedilir.

    Derinlik bu sınıfın işi DEĞİLDİR: onu bastırma bütçesi ölçer
    (yetenek/hareket.py), çünkü bastırma hareket sırasında oluşur ve yol
    taramasıyla önceden görülemez.
    """

    merkez_tabanda: np.ndarray
    yaricap_m: float


@dataclass(frozen=True)
class KorumaSonucu:
    """Bir yol taramasının sonucu."""

    guvenli: bool
    cift: str
    bosluk_m: float
    ara_nokta: int


class Koruma:
    """Yolu taşınabilir modelle tarar. PyBullet bilmez, sürücü tipini bilmez."""

    def __init__(
        self,
        model: carpisma.KolModeli,
        mobilya: Sequence[carpisma.Kutu],
        pay_m: float,
        ornekleme_adimi_m: float,
        eklem_adimi_rad: float,
        montaj_kutusu_adi: Optional[str],
        baslangic_acilari: Sequence[float],
    ) -> None:
        self._model = model
        self._mobilya = list(mobilya)
        self._pay_m = pay_m
        self._ornekleme_adimi_m = ornekleme_adimi_m
        self._eklem_adimi_rad = eklem_adimi_rad
        self._parca: Optional[carpisma.Kutu] = None
        self._parca_pozu_tabanda: Optional[Poz] = None
        self._parca_modeli: Optional[ParcaModeli] = None

        self._atlanan = model.yapisal_ciftler(baslangic_acilari)
        montaj = next(
            (k for k in self._mobilya if k.ad == montaj_kutusu_adi), None
        )
        if montaj is not None:
            self._atlanan |= carpisma.civatali_ciftler(
                model, baslangic_acilari, montaj, ornekleme_adimi_m
            )

        # Görev yolunda fiilen görülen en dar boşluk — payın ölçülerek
        # seçilebilmesi için biriktirilir (varsayımla değil).
        self.gozlenen_en_dar_m = math.inf
        self.gozlenen_en_dar_cift = ""
        self.denetlenen_hareket = 0
        self.reddedilen_hareket = 0

    @classmethod
    def ayardan(
        cls,
        robot_cfg: dict[str, Any],
        hucre_cfg: dict[str, Any],
    ) -> Optional["Koruma"]:
        """Ayardan kurar; `carpisma.etkin` kapalıysa None döner.

        None dönmesi "koruma yok" demektir ve çağıran bunu bilerek karşılar:
        korumanın sessizce devre dışı kalması, olmamasından kötüdür.
        """
        carpisma_cfg = ayarlar.varsa(robot_cfg, "carpisma")
        if carpisma_cfg is None:
            # AYAR BÖLÜMÜ HİÇ YOK. `varsa()` sessizce None döndüğü için bu,
            # bölüm silindiğinde de ADI YANLIŞ YAZILDIĞINDA da aynı sonucu
            # verir ve 2026-09-21'e kadar TEK SATIR LOG BİLE düşmüyordu:
            # koruma kapanıyor, her hareket korumasız koşuyor, hiçbir yerde
            # görünmüyordu. Bu docstring'in kendi cümlesine aykırıydı —
            # "korumanın sessizce devre dışı kalması, olmamasından kötüdür".
            loglama.uyari(
                _kayitci,
                "koruma_kurulamadi",
                sebep="carpisma_bolumu_yok",
                etki="hareketler korumasiz kosacak",
            )
            return None
        if not bool(ayarlar.varsa(carpisma_cfg, "etkin", True)):
            # Bilinçli kapatma. Yine de loglanır: hangi ölçümün korumasız
            # alındığı sonradan sorulacak bir sorudur.
            loglama.uyari(
                _kayitci,
                "koruma_kapali",
                sebep="carpisma.etkin=false",
                etki="hareketler korumasiz kosacak",
            )
            return None

        alet_yolu = ayarlar.varsa(hucre_cfg, "alet.tanim_dosyasi")
        model = carpisma.KolModeli.ayardan(
            ayarlar.yukle(str(ayarlar.al(robot_cfg, "robot.tasarim_dosyasi"))),
            ayarlar.yukle(str(alet_yolu)) if alet_yolu else None,
        )

        taban = _poz_ayardan(ayarlar.al(hucre_cfg, "hucre.robot_tabani_dunyada"))
        mobilya = [
            carpisma.Kutu.pozdan(
                str(ayarlar.al(kutu, "ad")),
                cerceveler.cerceveye_al(_poz_ayardan(ayarlar.al(kutu, "poz_dunyada")), taban),
                ayarlar.al(kutu, "boyut_m"),
            )
            for kutu in ayarlar.varsa(hucre_cfg, "hucre.kutular", [])
        ]

        return cls(
            model=model,
            mobilya=mobilya,
            pay_m=float(ayarlar.al(carpisma_cfg, "koruma_payi_m")),
            ornekleme_adimi_m=float(ayarlar.al(carpisma_cfg, "model_ornekleme_adimi_m")),
            eklem_adimi_rad=float(ayarlar.al(carpisma_cfg, "eklem_ara_nokta_araligi_rad")),
            montaj_kutusu_adi=ayarlar.varsa(
                hucre_cfg, "hucre.robot_tabani_dunyada.monte_edildigi_kutu"
            ),
            baslangic_acilari=ayarlar.al(robot_cfg, "robot.baslangic_eklem_acilari_rad"),
        )

    @property
    def alet_yaricapi_m(self) -> float:
        return self._model.alet_yaricapi_m

    # --- sahne bilgisi ---------------------------------------------------

    def parcayi_bildir(
        self,
        parca_pozu_tabanda: Optional[Poz],
        boyut_m: Optional[Sequence[float]],
        model: Optional[ParcaModeli] = None,
    ) -> None:
        """Parçanın yerini OTURTMADAN alır — simülasyonun bildiği gerçekten değil.

        Ekranın kuralıyla aynı ilke (PROJE.md §4): koruma yalnız gerçek
        hücrede de elde edilebilen bir sayıya dayanır. Oturtma yoksa parça
        engel listesinde de yoktur ve bu bilinçlidir — uydurulmuş bir parça
        pozu, olmayan bir engeli korumaktan kötüdür.
        """
        self._parca_pozu_tabanda = parca_pozu_tabanda
        self._parca_modeli = model
        if parca_pozu_tabanda is None or boyut_m is None:
            self._parca = None
            return
        self._parca = carpisma.Kutu.pozdan("parca", parca_pozu_tabanda, boyut_m)

    def _engeller(self) -> list[carpisma.Kutu]:
        return self._mobilya + ([self._parca] if self._parca is not None else [])

    # --- yol taraması ----------------------------------------------------

    def eklem_yolu(
        self, baslangic_acilari: Sequence[float], hedef_acilar: Sequence[float]
    ) -> list[tuple[float, ...]]:
        """Serbest hareketin ara noktaları — eklem uzayında düz.

        Sürücü bütün eklemleri aynı anda hedefe sürüyor (POSITION_CONTROL),
        yani izlenen yol eklem uzayında düze yakındır. Ara nokta sayısı en çok
        oynayan eklemden çıkar: hiçbir eklem iki ara nokta arasında
        `eklem_ara_nokta_araligi_rad`'dan fazla dönmez.
        """
        if hedef_acilar is None:
            raise SurucuHatasi("koruma cozumsuz bir hedefe yol kuramaz")
        baslangic = np.asarray(baslangic_acilari, dtype=float)
        hedef = np.asarray(hedef_acilar, dtype=float)
        en_buyuk = float(np.max(np.abs(hedef - baslangic))) if hedef.size else 0.0
        adim = max(2, int(math.ceil(en_buyuk / self._eklem_adimi_rad)) + 1)
        return [
            tuple(baslangic + (hedef - baslangic) * oran)
            for oran in np.linspace(0.0, 1.0, adim)
        ]

    def denetle(
        self,
        duruslar: Sequence[Sequence[float]],
        izinli_delik: Optional[IzinliDelik] = None,
    ) -> KorumaSonucu:
        """Duruş dizisini tarar. İlk riskli ara noktada durur ve onu bildirir.

        Erken çıkış bilinçli: karar zaten verilmiştir (hareket edilmeyecek) ve
        raporlanacak şey ilk ihlaldir — kol oraya kadar bile gitmeyecektir.
        """
        self.denetlenen_hareket += 1
        engeller = self._engeller()
        for sira, acilar in enumerate(duruslar):
            govdeler = {g.ad: g for g in self._model.govdeler(acilar)}
            bosluklar = carpisma.bosluklar(
                self._model, acilar, engeller, self._ornekleme_adimi_m, self._atlanan
            )
            for cift, bosluk_m in bosluklar.items():
                if bosluk_m < self.gozlenen_en_dar_m and not self._gorev_temasi(
                    cift, govdeler, izinli_delik
                ):
                    self.gozlenen_en_dar_m = bosluk_m
                    self.gozlenen_en_dar_cift = cift
                if bosluk_m >= self._pay_m:
                    continue
                if self._gorev_temasi(cift, govdeler, izinli_delik):
                    continue
                self.reddedilen_hareket += 1
                return KorumaSonucu(False, cift, bosluk_m, sira)
        return KorumaSonucu(True, "", math.inf, 0)

    def _gorev_temasi(
        self,
        cift: str,
        govdeler: dict[str, carpisma.Kapsul],
        izinli_delik: Optional[IzinliDelik],
    ) -> bool:
        """Bu yaklaşma görevin kendisi mi — yani alet, İZİNLİ DELİĞİN içinde mi.

        Yalnız `alet <-> parca` çifti için geçerlidir ve yalnız aletin ucu
        deliğin silindirinde kalıyorsa. Alet plakanın başka bir yerine
        yaklaşıyorsa (oturtma kaymış, hedef dolu yüzeye düşmüş) bu False
        döner ve hareket reddedilir — korumanın kör noktası tam burasıydı.
        """
        if izinli_delik is None:
            return False
        if {"alet", "parca"} != {parca.strip() for parca in cift.split("<->")}:
            return False
        alet = govdeler.get("alet")
        if alet is None:
            return False
        # Ucun (segmentin plakaya bakan ucu) delik eksenine yatay uzaklığı.
        uc = alet.uc_b_m if alet.uc_b_m[2] <= alet.uc_a_m[2] else alet.uc_a_m
        yatay = float(np.linalg.norm(uc[:2] - izinli_delik.merkez_tabanda[:2]))
        return yatay <= izinli_delik.yaricap_m

    def izinli_delik(self, model_adi: str, oturtma_payi_m: float) -> Optional[IzinliDelik]:
        """Muafiyet silindirini OTURTULMUŞ deliğin üstüne kurar.

        MERKEZ KOMUTLANAN HEDEFTEN ALINMAZ ve bu kritik: hedefe göre kurulsaydı
        silindir hedefle birlikte kayardı ve kontrol hiçbir şey yakalayamazdı —
        nereye komut verirsen orası "delik" sayılırdı. Merkez, oturtmanın
        bulduğu parça pozu ile modelin delik örüntüsünden hesaplanır; yani
        muafiyet, kolun gitmesi SÖYLENEN yere değil, deliğin GERÇEKTEN
        bulunduğu yere aittir.

        Bu ayrım şu üç durumu yakalar: öğretilen poz yanlış, hedef listesi
        kaymış, oturtma başka bir deliğe oturmuş. Üçünde de alet plakanın
        dolu yüzeyine inerdi.

        Delik modelde yoksa ya da parça hiç oturtulmadıysa None döner —
        muafiyet YOK demektir, yani plaka delisiz bir kutu sayılır ve alet ona
        hiç değemez. Bilinmeyen bir hedefe muafiyet tanımaktansa hareketi
        reddetmek doğrudur.

        Yarıçap deliğin AĞZIDIR, oturtma payı kadar daraltılmış; alet yarıçapı
        düşülmez (IzinliDelik açıklaması). Pay ÇIKARILIR, eklenmez — muafiyeti
        genişletmek güvensiz yöndür.
        """
        if self._parca_modeli is None or self._parca_pozu_tabanda is None:
            return None
        try:
            delik = self._parca_modeli.delik(model_adi)
        except Exception:  # noqa: BLE001 - model adı bilinmiyorsa muafiyet yok
            return None
        yaricap = delik.cap_m / 2.0 - oturtma_payi_m
        if yaricap <= 0.0:
            return None
        merkez_parcada = (
            float(delik.merkez_xy_parcada_m[0]),
            float(delik.merkez_xy_parcada_m[1]),
            0.0,
        )
        return IzinliDelik(
            merkez_tabanda=np.asarray(
                cerceveler.nokta_donustur(self._parca_pozu_tabanda, merkez_parcada),
                dtype=float,
            ),
            yaricap_m=yaricap,
        )


def hedef_durusu(
    kol: RobotDriver, hedef_poz_tabanda: Poz, tohum: Sequence[float]
) -> Optional[tuple[float, ...]]:
    """Hedefin eklem karşılığı — sürücünün kendi çözücüsünden.

    Koruma kendi IK'ini yazmaz: sürücü hangi çözümü seçecekse yol o çözüme
    göre taranmalıdır. İkinci bir çözücü, kolun gitmeyeceği bir yolu
    denetlemek olurdu.
    """
    try:
        return tuple(kol.ters_kinematik(hedef_poz_tabanda, tohum))
    except SurucuHatasi:
        return None


def _poz_ayardan(kayit: dict[str, Any]) -> Poz:
    return Poz.rpy_den(ayarlar.al(kayit, "konum_m"), ayarlar.al(kayit, "rpy_rad"))


@dataclass(frozen=True)
class KorumaOzeti:
    """Korumanın operatöre gösterilebilir hâli — ALANLARI `bosluk_raporu` ile AYNI.

    İkisinin aynı alanları taşıması tesadüf değil, kural: aynı sayı hem loga
    hem ekrana gidiyor ve ayrışırlarsa "dün gece neden reddetti" sorusunun
    iki ayrı cevabı olur. `bosluk_raporu` bu nesneyi loglar.

    `kurulu` NEDEN AYRI BİR ALAN: `Hucre.koruma` `carpisma:` bloğu yoksa ya
    da adı yanlış yazıldıysa sessizce None kalıyor (yetenek/hucre.py:41-44)
    ve o hücrede her hareket KORUMASIZ. Sayaçların sıfır olması ile
    korumanın hiç kurulmamış olması EKRANDA aynı görünemez; tests/
    test_koruma.py:226 bunu "korumanın sessizce devre dışı kalması,
    olmamasından kötüdür" diye yazıyor.

    Sayaçlar SEANS BOYU birikir, tur başına sıfırlanmaz: pay seçilecek sayı
    bir turda değil seans boyunca görülen en dar boşluktur (Koruma:126-129).
    """

    kurulu: bool
    denetlenen_hareket: int = 0
    reddedilen_hareket: int = 0
    # Hiç ölçüm olmadıysa None: math.inf'i milimetreye çevirip göstermek
    # "sonsuz boşluk var" demek olurdu.
    gozlenen_en_dar_mm: Optional[float] = None
    gozlenen_en_dar_cift: str = ""


def ozet(koruma: Optional[Koruma]) -> KorumaOzeti:
    """Korumanın sayaçlarını sunumdan bağımsız bir özete çevirir.

    `koruma is None` → `kurulu=False`. Bu yolun sessiz olmaması ekranın
    işi; burada yalnız gerçek bildirilir.
    """
    if koruma is None:
        return KorumaOzeti(kurulu=False)
    return KorumaOzeti(
        kurulu=True,
        denetlenen_hareket=koruma.denetlenen_hareket,
        reddedilen_hareket=koruma.reddedilen_hareket,
        gozlenen_en_dar_mm=round(koruma.gozlenen_en_dar_m * 1000.0, 3)
        if koruma.gozlenen_en_dar_m < math.inf else None,
        gozlenen_en_dar_cift=koruma.gozlenen_en_dar_cift,
    )


def bosluk_raporu(koruma: Optional[Koruma]) -> None:
    """Görev yolunda gözlenen en dar boşluk — payın ölçülerek seçilmesi için.

    İmzası ve LOG SATIRI DEĞİŞMEDİ (app/senaryo.py:191,
    app/carpisma_olcum.py:962 çağırıyor); sayıları artık `ozet()` üretiyor,
    yani ekrana giden sayı ile loga giden sayı tek yerden çıkıyor.
    """
    if koruma is None:
        return
    rapor = ozet(koruma)
    loglama.olay(
        _kayitci,
        "koruma_ozeti",
        denetlenen_hareket=rapor.denetlenen_hareket,
        reddedilen_hareket=rapor.reddedilen_hareket,
        gozlenen_en_dar_mm=rapor.gozlenen_en_dar_mm,
        gozlenen_en_dar_cift=rapor.gozlenen_en_dar_cift,
    )
