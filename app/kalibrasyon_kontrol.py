"""Seans başı kalibrasyon kontrolü — PROJE.md §9.

    "Ayrıca her seans başında 60 saniyelik kalibrasyon kontrol rutini
     çalıştırılır: sabit işaretlere git, sapmayı ekrana yaz. Sapma
     büyümüşse mekanik oynamıştır — yazılımda hata aranmaz."

Bu cümle 2026-08-17'den beri belgede duruyordu ve karşılığı yazılmamıştı
(§10, Faz 11'in dört boşluğundan biri).

**NE ÖLÇÜLÜYOR.** Kalibrasyon gününde kaydedilmiş pozlara gidilir, her pozda
sabit işaret (satranç tahtası) görülür ve zincirden işaretin DÜNYA pozu
hesaplanır:

    işaret_dünyada = taban_dünyada · flanş_tabanda · kamera_flansta · işaret_kamerada
                       (ayar)        (koldan)       (el_goz.yaml)     (solvePnP)

Bugünkü sonuç, referanstaki aynı poza ait sonuçla karşılaştırılır. Fark
büyümüşse zincirin bir halkası oynamıştır — braket, kamera vidası ya da kolun
kendisi. **Yazılım oynamamıştır**: aynı kod, aynı ayar, aynı çözücü.

**NEDEN KOL TEKRARLANABİLİRLİĞİ DEĞİL.** "Poza git, komutlananla varılanı
karşılaştır" çok daha ucuzdur ve kamera bile gerektirmez; ama braketin
oynamasını GÖREMEZ — kol hedefine gitmeye devam eder, yalnız kamera başka
yere bakar. §9'un yakalamak istediği arıza tam olarak budur.

**NEDEN yetenek/ ALTINDA DEĞİL.** Satranç tahtası tespiti cv2 işidir ve
yetenek katmanı cv2 bilmez (PROJE.md §4). Kontrol, diğer iki kalibrasyon
aracıyla aynı katmanda ve aynı kalıpta durur.

**EŞİK UYDURULMAZ.** Kalibrasyonun kendi ölçülmüş saçılmasının katıdır
(config/cell.yaml → kalibrasyon.kontrol.esik_kati). Kontrol "iyi mi" demez,
"DEĞİŞTİ Mİ" der; eşiğin dayanağı da o yüzden bir kalite hedefi değil,
ölçümün kendi gürültüsüdür.

**REFERANS YOKSA KONTROL GEÇMEZ.** `config/calib/kontrol_referansi.yaml`
bulunamazsa sonuç `referans_yok`'tur ve seans HAZIR'a geçmez. Sessizce
"tamam" demek, kalibre edilmemiş bir hücreyi kalibre sanmaktır
(common/kalibrasyon.py'nin doktrini).
"""

from __future__ import annotations

import argparse
import logging
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Optional

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from app import kalibrasyon_elgoz, kalibrasyon_ic  # noqa: E402
from common import ayarlar, fabrika, kalibrasyon  # noqa: E402
from common import log as loglama  # noqa: E402
from driver.base import Poz, RobotDriver, SurucuHatasi  # noqa: E402
from driver.camera import Camera  # noqa: E402
from kinematics import cerceveler  # noqa: E402
from yetenek.kapi import Karar  # noqa: E402

_kayitci = logging.getLogger("app.kalibrasyon_kontrol")

DURUM_GECTI = "gecti"
DURUM_SAPMA_BUYUDU = "sapma_buyudu"
DURUM_REFERANS_YOK = "referans_yok"
DURUM_ISARET_GORULMEDI = "isaret_gorulmedi"


@dataclass(frozen=True)
class KontrolSonucu:
    """Bir kontrol koşusunun sonucu.

    `gecti` tek başına bakılacak alandır; geri kalanı operatöre NİÇİN
    sorusunun cevabını verir. Sapmalar mm cinsindendir (§3'ün bütün
    tablolarıyla aynı birim).
    """

    durum: str
    poz_sayisi: int = 0
    olculen_poz: int = 0
    sapmalar_mm: tuple[float, ...] = field(default_factory=tuple)
    ortalama_mm: Optional[float] = None
    en_kotu_mm: Optional[float] = None
    esik_mm: Optional[float] = None
    sure_s: float = 0.0
    butce_s: float = 0.0

    @property
    def gecti(self) -> bool:
        return self.durum == DURUM_GECTI

    def satirlar(self) -> list[tuple[str, str]]:
        """Operatör paneline çıkacak satırlar (app/ekran.py biçimi)."""
        onek = "" if self.gecti else "!"
        satirlar = [
            (f"{onek}kalibrasyon kontrolu", self.durum),
            ("  gorulen poz", f"{self.olculen_poz} / {self.poz_sayisi}"),
        ]
        if self.ortalama_mm is not None:
            satirlar.append(("  ortalama kayma", f"{self.ortalama_mm:.3f} mm"))
            satirlar.append(("  en kotu kayma", f"{self.en_kotu_mm:.3f} mm"))
            satirlar.append(("  esik", f"{self.esik_mm:.3f} mm"))
        satirlar.append(("  sure", f"{self.sure_s:.1f} / {self.butce_s:.0f} s"))
        return satirlar


def kontrol_et(
    kol: RobotDriver,
    kamera: Camera,
    hucre_cfg: dict[str, Any],
    referans: Optional[dict] = None,
    kapi: Optional[Any] = None,
) -> KontrolSonucu:
    """Referans pozlara gidip işaretin kaymasını ölçer.

    `referans` verilmezse diskten okunur. Testler açıkça verir: kalibrasyon
    dosyaları makineye özeldir (.gitignore) ve varlığına bağlı bir test temiz
    bir klonda başka sonuç verir.

    `kapi` OPERATÖRÜN DURDURMA YOLUDUR ve 2026-09-21'de eklendi. Bu kontrol
    seans başında, panel penceresi AÇIKKEN koşuyor ve kol altı poza gidiyor;
    o süre boyunca durdurma tuşu ÇALIŞMIYORDU çünkü bekleme
    `while not bitti_mi(): pass` biçimindeydi — `yetenek/bekleme.py` tam bu
    kalıbı kaldırmak için yazılmıştı ama bu kopya gözden kaçmıştı.

    Kapı verilmezse davranış eskisiyle BİREBİR aynıdır: ölçüm araçları ve
    testler kapısız çağırmaya devam eder.
    """
    kontrol_cfg = ayarlar.al(hucre_cfg, "kalibrasyon.kontrol")
    butce_s = float(ayarlar.al(kontrol_cfg, "butce_s"))

    referans = referans if referans is not None else kalibrasyon.kontrol_referansi_oku()
    if referans is None:
        loglama.hata(
            _kayitci, "kontrol_referansi_yok",
            sebep="once app/kalibrasyon_elgoz.py --yaz kosulmali",
        )
        return KontrolSonucu(DURUM_REFERANS_YOK, butce_s=butce_s)

    kamera_flansta = kalibrasyon.el_goz_oku()
    if kamera_flansta is None:
        # El-göz ölçümü yoksa zincirin ortası eksiktir. Tasarım değerine
        # düşmek, ölçülmemiş bir montajı ölçülmüş gibi göstermek olurdu.
        loglama.hata(_kayitci, "el_goz_dosyasi_yok", sebep="zincirin ortasi eksik")
        return KontrolSonucu(DURUM_REFERANS_YOK, butce_s=butce_s)

    baglam = _Baglam.kur(kol, kamera, hucre_cfg, kamera_flansta, kapi)

    baslangic_s = kol.durum_al().zaman_damgasi_s
    sapmalar_mm: list[float] = []

    try:
        for kayit in referans["pozlar"]:
            olculen = baglam.olc(kayit["kamera_pozu_dunyada"])
            if olculen is None:
                continue
            sapmalar_mm.append(
                1000.0 * olculen.konum_farki_m(kayit["isaret_pozu_dunyada"])
            )
    finally:
        # Kontrol düşse de tahta masada bırakılmaz.
        baglam.isareti_kaldir()

    sure_s = kol.durum_al().zaman_damgasi_s - baslangic_s
    poz_sayisi = len(referans["pozlar"])
    asgari = int(ayarlar.al(kontrol_cfg, "asgari_poz"))

    if len(sapmalar_mm) < asgari:
        loglama.hata(
            _kayitci, "kontrol_isareti_gorulemedi",
            gorulen=len(sapmalar_mm), asgari=asgari, istenen=poz_sayisi,
        )
        return KontrolSonucu(
            DURUM_ISARET_GORULMEDI, poz_sayisi=poz_sayisi,
            olculen_poz=len(sapmalar_mm), sure_s=sure_s, butce_s=butce_s,
        )

    esik_mm = (
        1000.0 * float(referans["el_goz_artik_m"])
        * float(ayarlar.al(kontrol_cfg, "esik_kati"))
    )
    en_kotu = max(sapmalar_mm)
    sonuc = KontrolSonucu(
        durum=DURUM_GECTI if en_kotu <= esik_mm else DURUM_SAPMA_BUYUDU,
        poz_sayisi=poz_sayisi,
        olculen_poz=len(sapmalar_mm),
        sapmalar_mm=tuple(round(deger, 4) for deger in sapmalar_mm),
        ortalama_mm=round(sum(sapmalar_mm) / len(sapmalar_mm), 4),
        en_kotu_mm=round(en_kotu, 4),
        esik_mm=round(esik_mm, 4),
        sure_s=round(sure_s, 2),
        butce_s=butce_s,
    )
    loglama.olay(
        _kayitci, "kalibrasyon_kontrolu",
        durum=sonuc.durum, gorulen=sonuc.olculen_poz, istenen=poz_sayisi,
        ortalama_mm=sonuc.ortalama_mm, en_kotu_mm=sonuc.en_kotu_mm,
        esik_mm=sonuc.esik_mm, sure_s=sonuc.sure_s, butce_s=butce_s,
    )
    if sonuc.sure_s > butce_s:
        # Bütçe bir ŞARTTIR (§9: "60 saniyelik rutin"). Aşılırsa kontrol
        # yine de geçerlidir ama şart tutmamıştır ve operatör bunu görmeli.
        loglama.uyari(
            _kayitci, "kontrol_butcesi_asildi", sure_s=sonuc.sure_s, butce_s=butce_s
        )
    return sonuc


# --- ölçüm bağlamı --------------------------------------------------------


class _Baglam:
    """Bir poza gidip işaretin DÜNYA pozunu ölçen zincir.

    Sınıf olmasının sebebi kapsülleme değil, **referans ile kontrolün aynı
    kodu koşmasını yapısal olarak garanti etmek.** İkisi ayrı yazılsaydı
    aralarındaki en küçük fark (başka bir iç parametre kaynağı, başka bir
    alt piksel penceresi) ilk seansta sahte bir kayma olarak raporlanırdı ve
    operatör olmayan bir arızayı arardı.
    """

    def __init__(self, kol, kamera, hucre_cfg, ic, ic_kose, nesne_sablonu,
                 kamera_flansta, taban_dunyada, hedef=None, kapi=None) -> None:
        self._kol = kol
        self._kapi = kapi
        self._kamera = kamera
        self._hucre_cfg = hucre_cfg
        self._ic = ic
        self._ic_kose = ic_kose
        self._nesne_sablonu = nesne_sablonu
        self._kamera_flansta = kamera_flansta
        self._taban_dunyada = taban_dunyada
        self._hedef = hedef

    @classmethod
    def kur(cls, kol, kamera, hucre_cfg, kamera_flansta, kapi=None) -> "_Baglam":
        ic, _ = kalibrasyon_elgoz.ic_parametreleri_sec(kamera)
        hedef = fabrika.kalibrasyon_hedefi_yap(hucre_cfg, kol)
        if hedef is not None:
            # Simülasyonda tahtayı sahne koyar; gerçek hücrede operatör koymuştur.
            hedef.yerlestir(
                _poz_ayardan(ayarlar.al(hucre_cfg, "kalibrasyon.ic.poz_dunyada"))
            )
        kalib_cfg = ayarlar.al(hucre_cfg, "kalibrasyon.ic")
        return cls(
            kol, kamera, hucre_cfg, ic,
            tuple(ayarlar.al(kalib_cfg, "ic_kose")),
            kalibrasyon.nesne_noktalari(kalib_cfg),
            kamera_flansta,
            _poz_ayardan(ayarlar.al(hucre_cfg, "hucre.robot_tabani_dunyada")),
            hedef,
            kapi,
        )

    def isareti_kaldir(self) -> None:
        """Tahtayı masadan alır.

        GERÇEK HÜCREDE BUNU OPERATÖR YAPAR ve kontrol bittiğinde yapması
        gerekir; simülasyonda kaldıran olmayınca tahta masada kalıyordu ve
        dedektör onu SAHTE LEKE olarak görüyordu (ölçüldü: operatör ekranında
        "modelde olmayan leke 10"). Simülasyonun gerçeği taklit etmesi
        gereken yer tam olarak burası — tahta orada bırakılırsa gerçek
        hücrede olmayan bir bozulma ölçülür.
        """
        if self._hedef is not None:
            self._hedef.kaldir()

    def _bekle(self) -> bool:
        """Hareket bitene kadar bekler; operatör durdurursa False döner.

        `yetenek/bekleme.hareket_bitene_kadar`ın kalıbı. O fonksiyon `Hucre`
        ister, burada `Hucre` yok — bu bir kalibrasyon aracı, yetenek katmanı
        değil — o yüzden aynı karar burada kuruluyor.

        KOL BURADA DURDURULUR, çağıranda değil: tuşa basma ile kolun durması
        arasına başka bir iş girmemeli.
        """
        while not self._kol.bitti_mi():
            if self._kapi is None:
                continue
            if self._kapi.yokla() is not Karar.DEVAM:
                self._kol.dur()
                return False
        return True

    def olc(self, kamera_pozu_dunyada: Poz) -> Optional[Poz]:
        """Bir pozdan işaretin dünya pozunu ölçer; görülemezse None."""
        try:
            self._kol.poz_git(
                kalibrasyon_ic._uc_pozu_tabanda(kamera_pozu_dunyada, self._hucre_cfg)
            )
        except SurucuHatasi:
            return None
        # MEŞGUL DÖNGÜ DEĞİL: `yetenek/bekleme.py` tam bu kalıbı ortadan
        # kaldırmak için yazılmıştı ama bu kopya gözden kaçmıştı. Buradaki
        # önemli: kontrol SEANS BAŞINDA, panel penceresi açıkken koşuyor
        # (app/panel.py) ve kol altı poza giderken operatörün durdurma tuşu
        # ÇALIŞMIYORDU. Kapı yoksa davranış eskisiyle birebir aynı kalır.
        if not self._bekle():
            return None

        # Poz ve görüntü AYNI ANDAN alınır; arası açılırsa zincir kayar.
        flans_tabanda = self._kol.durum_al().flans_pozu_robot_tabaninda
        gri = cv2.cvtColor(self._kamera.kare_al().renk, cv2.COLOR_BGR2GRAY)
        bulundu, koseler = cv2.findChessboardCorners(gri, self._ic_kose, None)
        if not bulundu:
            return None

        koseler = cv2.cornerSubPix(
            gri, koseler, kalibrasyon_ic._ALT_PIKSEL_PENCERE, (-1, -1),
            kalibrasyon_ic._ALT_PIKSEL_OLCUT,
        )
        cozum = kalibrasyon_elgoz.tahta_pozu_kamerada(
            self._nesne_sablonu, koseler, self._ic
        )
        if cozum is None:
            return None

        # ZİNCİR: taban(ayar) · flanş(kol) · kamera(el_goz.yaml) · işaret(solvePnP)
        isaret_kamerada = cerceveler.matristen(cozum[0], np.asarray(cozum[1]).ravel())
        flans_dunyada = cerceveler.carp(self._taban_dunyada, flans_tabanda)
        kamera_dunyada = cerceveler.carp(flans_dunyada, self._kamera_flansta)
        return cerceveler.carp(kamera_dunyada, isaret_kamerada)


# --- referansın üretilmesi ------------------------------------------------


def kontrol_pozlari(hucre_cfg: dict[str, Any]) -> list[Poz]:
    """Kontrolün kullanacağı kamera pozları — kalibrasyon pozlarının alt kümesi.

    Kalibrasyon listesinden EŞİT ARALIKLA seçilir: baştan N tane alınsaydı
    hepsi aynı azimut/mesafe bölgesinden gelirdi ve kontrol, kolun yalnız bir
    köşesindeki kaymayı görürdü.

    Poz sayısı 60 saniyelik bütçeden gelir (config/cell.yaml
    kalibrasyon.kontrol.poz_sayisi) ve o sayı ÖLÇÜLEREK belirlenmiştir.
    """
    kalib_cfg = ayarlar.al(hucre_cfg, "kalibrasyon.ic")
    tahta_pozu = _poz_ayardan(ayarlar.al(kalib_cfg, "poz_dunyada"))
    hepsi = kalibrasyon_ic.kamera_pozlari(kalib_cfg, tahta_pozu, hucre_cfg)
    istenen = int(ayarlar.al(hucre_cfg, "kalibrasyon.kontrol.poz_sayisi"))
    if istenen >= len(hepsi):
        return hepsi
    adim = len(hepsi) / istenen
    return [hepsi[int(sira * adim)] for sira in range(istenen)]


def referans_uret(
    kol: RobotDriver,
    kamera: Camera,
    hucre_cfg: dict[str, Any],
    kamera_flansta: Poz,
) -> list[dict]:
    """Kontrolün karşılaştıracağı referansı ölçer — kalibrasyon gününde.

    Kontrolün KENDİ ölçüm zinciriyle (`_Baglam`) üretilir. Bu bir kolaylık
    değil şart: referans başka bir yolla hesaplansaydı, iki yol arasındaki
    fark ilk seansta "kayma" diye raporlanırdı.

    İşaretin görülemediği poz referansa GİRMEZ. Girseydi kontrol her seans
    o pozu deneyip göremeyecek ve "işaret görülmedi" sayısını şişirecekti.
    """
    baglam = _Baglam.kur(kol, kamera, hucre_cfg, kamera_flansta)
    kayitlar: list[dict] = []
    try:
        for kamera_pozu in kontrol_pozlari(hucre_cfg):
            olculen = baglam.olc(kamera_pozu)
            if olculen is None:
                continue
            kayitlar.append(
                {"kamera_pozu_dunyada": kamera_pozu, "isaret_pozu_dunyada": olculen}
            )
    finally:
        baglam.isareti_kaldir()
    loglama.olay(
        _kayitci, "kontrol_referansi_olculdu",
        istenen=int(ayarlar.al(hucre_cfg, "kalibrasyon.kontrol.poz_sayisi")),
        kaydedilen=len(kayitlar),
    )
    return kayitlar


def _poz_ayardan(bolum: dict[str, Any]) -> Poz:
    return Poz.rpy_den(ayarlar.al(bolum, "konum_m"), ayarlar.al(bolum, "rpy_rad"))


# --- betik ----------------------------------------------------------------


def main(argv: Optional[list[str]] = None) -> int:
    ayristirici = argparse.ArgumentParser(
        description="Seans başı kalibrasyon kontrolü (§9)"
    )
    ayristirici.add_argument("--gui", action="store_true", help="pencere aç")
    secenekler = ayristirici.parse_args(argv)

    robot_cfg = ayarlar.yukle("robot.yaml")
    hucre_cfg = ayarlar.yukle("cell.yaml")
    loglama.kur(ayarlar.al(hucre_cfg, "log"))
    hucre_cfg["simulasyon"]["gui"] = secenekler.gui
    hucre_cfg["simulasyon"]["gercek_zamanli"] = secenekler.gui

    kol = fabrika.robot_surucusu_yap(robot_cfg, hucre_cfg)
    kol.baglan()
    kamera = fabrika.kamera_yap(hucre_cfg, kol)
    kamera.baglan()
    try:
        sonuc = kontrol_et(kol, kamera, hucre_cfg)
    finally:
        kamera.kes()
        kol.kes()

    return 0 if sonuc.gecti else 1


if __name__ == "__main__":
    raise SystemExit(main())
