"""Öğretme yeteneği — beyan girer, ölçülmüş delik konumları çıkar.

PROJE.md §2 madde 8'in ölçüm tarafı. `yetenek/tarama.py`'nin yanında durur
çünkü yaptığı iş aynı cinstendir: hücreyi kullanarak kareler toplamak ve
onlardan bir sonuç üretmek.

**Bu modül SUNUM TANIMAZ.** Ne argparse, ne cv2, ne Qt. Sebebi Faz 17:
öğretme bugün 12 bayraklı bir komut satırıdır ve ekrandan yapılacaktır
(PROJE.md §10, "Faz 17 neden ayrı bir faz"). Mantık aracın içinde durduğu
sürece ikinci bir sunum yazmak mantığı kopyalamak demektir. Ayrım
`yetenek/ozet.py`'nin operatör ekranı için baştan yaptığı şeyin aynısıdır.

**Üç adım AYRI çağrılardır ve bu kasıtlıdır:**

    gecici_tarif(beyan)      dedektörün çalışabilmesi için en küçük tarif
    olc(hucre, beyan)        kolu gezdirir, delikleri ölçer, eşikleri uygular
    yaz(yol, tarif, sonuc)   tarifi diske yazar

Komut satırı üçünü peş peşe koşar. Arayüz araya operatörün ONAY ekranını
koyar — Faz 17 kapsamının "ölçülen delik konumlarının onaylanması" maddesi
budur. Tek bir `ogret()` çağrısı olsaydı onay yeri kalmazdı.

**Ölçüm, sonucu YAZMAZ.** Kötü bir öğretmeyi dosyaya yazmak hatayı sonraki
bütün koşulara bulaştırmak demektir: tarif bir kez yazıldıktan sonra referans
olur ve kimse ona şüpheyle bakmaz.
"""

from __future__ import annotations

import contextlib
import logging
import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable, Mapping, Optional, Sequence

import yaml

from common import ayarlar
from common import log as loglama
from driver.base import Poz, SurucuHatasi
from vision import ogretme as ogretme_mantigi
from yetenek import tarama as tarama_yetenegi
from yetenek.hareket import git
from yetenek.hucre import Hucre
from vision.tani import TaniVerebilen
from yetenek.kapi import Karar, OperatorKapisi
from yetenek.sonuclar import SEBEP_OPERATOR_DURDURDU, SEBEP_TAMAM

_kayitci = logging.getLogger("yetenek.ogretme")

# Ölçüm sırasında hangi aşamada olunduğunu bildiren adlar. Arayüz bunları
# ilerleme çubuğunda gösterir; metin koda gömülmesin diye sabit.
ASAMA_POZ = "poz"
ASAMA_KARE = "kare"

# ilerleme(asama, tamamlanan, toplam) — saf Python, Qt tanımaz. Ölçüm üç poza
# gidip 12 kare alıyor (~7 s) ve arayüz bu sürede donmamalı; gereken tek
# kanca budur.
Ilerleme = Callable[[str, int, int], None]


@dataclass(frozen=True)
class Gozlem:
    """Tek bir bakış: kare, o anki poz, bulunanlar ve karenin tanısı.

    `yetenek/sonuclar.py`'deki `TaramaSonucu`'nun kare/kamera_pozu ikilisiyle
    AYNI gerekçe: bunlar sunum verisi değil, kararın GİRDİSİDİR — "sistem
    neye bakarak böyle dedi" sorusunun cevabı.

    `Kare` bütünüyle taşınmıyor, yalnız `renk`: `derinlik_m` sim kamerada
    (480,640) float32, yani 1.2 MB, ve süreç sınırından geçip arayüze
    gidecek bu nesnenin hiçbir işine yaramıyor.

    tani None olabilir: dedektör tanı vermek zorunda değil (vision/tani.py).
    """

    poz_adi: str
    kare_bgr: Any
    ic_parametreler: Any
    kamera_pozu_dunyada: Poz
    tespitler: tuple
    tani: Optional[Any] = None


# gozlemci(gozlem) — ilerleme kancasının ikizi, aynı gerekçeyle saf Python.
# Ölçüm sırasında görülen kareleri dışarı sızdırır ki ölçüm DÜŞTÜĞÜNDE
# operatöre son kare gösterilebilsin: bugün ekranda yalnız "plaka_yok"
# yazıyor ve kadraj mı ışık mı beyan mı yanlış söylenmiyor.
Gozlemci = Callable[["Gozlem"], None]


@dataclass(frozen=True)
class Beyan:
    """Operatörün beyan ettiği her şey.

    Ölçülen ile beyan edilenin ayrımı `vision/ogretme.py`'de anlatılıyor:
    kamera plaka boyunu ve delik çapını söyleyemez (onlar tespitin ÖN
    KOŞULUDUR), delik tipini de göremez (pim deliği ile vida deliği optik
    olarak aynıdır). Bu sınıfın içindeki her alan operatörün elinden gelir.

    yaw_araligi_rad None ise besleme yönü bilinmiyor demektir; eşleştirici o
    zaman simetri belirsizliğini raporlar, tahmin etmez (§14, 2026-09-04).
    """

    ad: str
    boyut_m: tuple[float, float, float]
    cap_m: float
    derinlik_m: float
    dolu_cikinti_m: float
    varsayilan_tip: str
    yaw_araligi_rad: Optional[tuple[float, float]]
    tip_atamalari: Mapping[str, str] = field(default_factory=dict)
    tipler: Mapping[str, Mapping[str, Any]] = field(default_factory=dict)

    @classmethod
    def sozlukten(cls, sozluk: Mapping[str, Any], ad: str = "") -> "Beyan":
        """Komut satırının ürettiği düz sözlükten kurar.

        `app/ogretme.py` bayrakları önce sözlüğe topluyor ve testler o sözlük
        biçimini kullanıyor. Dönüşüm tek yerde dursun diye burada.
        """
        aralik = sozluk.get("yaw_araligi_rad")
        return cls(
            ad=ad,
            boyut_m=tuple(float(sayi) for sayi in sozluk["boyut_m"]),
            cap_m=float(sozluk["cap_m"]),
            derinlik_m=float(sozluk["derinlik_m"]),
            dolu_cikinti_m=float(sozluk["dolu_cikinti_m"]),
            varsayilan_tip=str(sozluk["varsayilan_tip"]),
            yaw_araligi_rad=None if aralik is None else tuple(float(s) for s in aralik),
            tip_atamalari=dict(sozluk.get("tip_atamalari") or {}),
            tipler=dict(sozluk.get("tipler") or {}),
        )


@dataclass(frozen=True)
class CapUyarisi:
    """Ölçülen çap operatörün kumpas değerini tutmuyor.

    REDDETMEZ, uyarır: çap ölçümü alan tabanlıdır ve delik kenarındaki gölge
    onu şişirir (config/vision.yaml'da ölçülmüş: sistematik %11). Tarife yine
    operatörün değeri girer. Ama ikisi çok ayrılıyorsa ya masada yanlış parça
    vardır ya ölçek yanlıştır — operatör bunu görmeli.
    """

    delik: str
    olculen_mm: float
    beyan_mm: float
    sinir_mm: float


@dataclass(frozen=True)
class OlcumSonucu:
    """Bir öğretme ölçümünün, yazmadan önceki tam hâli.

    kabul: tarif yazılabilir mi. False ise `sebep` niye olmadığını söyler.
    ogretme: `vision/ogretme.py`'nin ham sonucu — delikler, saçılma, elenen
        küme. Arayüz onay tablosunu bundan çizer.
    cap_uyarilari: kabulü ETKİLEMEZ, yalnız gösterilir (bkz. CapUyarisi).
    plaka_pozlari: yaw kontrolünün dayandığı pozlar; testler de bunu okuyor.
    """

    kabul: bool
    sebep: str
    ogretme: ogretme_mantigi.OgretmeSonucu
    plaka_pozlari: tuple[Poz, ...] = ()
    cap_uyarilari: tuple[CapUyarisi, ...] = ()

    # Örüntü 180° dönme altında kendisiyle örtüşüyor ve operatör besleme
    # yönü BEYAN ETMEDİ. Kabulü etkilemez, uyarır — görüntüden çözümü
    # olmayan bir belirsizlik bu (vision/ogretme.py, simetrik_mi).
    simetri_uyarisi: bool = False

    # Reddi bu modül mü LOGLADI. Olay adları operatörün gördüğü sözleşmedir
    # (PROJE.md §4) ve aynı ret iki kez farklı adla düşmemeli: eşik reddini
    # `ogretme_reddedildi` diye burası yazar, daha erken düşen redleri
    # `ogretme_basarisiz` diye çağıran yazar. Bayrak o sınırı taşır.
    esikte_reddedildi: bool = False

    @property
    def delikler(self) -> tuple[ogretme_mantigi.OlculenDelik, ...]:
        return self.ogretme.delikler

    @property
    def tur_sayisi(self) -> int:
        return self.ogretme.tur_sayisi

    @property
    def azami_sacilma_mm(self) -> float:
        return self.ogretme.azami_sacilma_m * 1000.0

    def azami_cap_farki_mm(self, beyan: Beyan) -> float:
        """Kumpas beyanı ile ölçülen çapın en büyük farkı — çapraz kontrol."""
        if not self.delikler:
            return 0.0
        return max(
            abs(delik.olculen_cap_m - beyan.cap_m) * 1000.0 for delik in self.delikler
        )



# --- plaka boyu çapraz kontrolü (Faz 18 PR 5) ----------------------------
#
# `CapUyarisi`'nin ikizi ve aynı kuralla çalışır: REDDETMEZ, UYARIR. Boşluğu
# `arayuz/form.py` kendisi yazmıştı — çap için çapraz kontrol var, PLAKA BOYU
# için yoktu ve 0.12 yerine 12 yazılınca dedektör "plaka bulunamadı" deyip
# sebebini söyleyemiyordu.

BOYUT_UYUYOR = "uyuyor"
BOYUT_ONDALIK_KAYMASI = "ondalik_kaymasi"
BOYUT_UYUSMUYOR = "uyusmuyor"


@dataclass(frozen=True)
class BoyutUyarisi:
    """Beyan edilen plaka boyu ile karede bulunan konturun karşılaştırması.

    durum: üç sabitten biri. `ondalik_kaymasi` operatöre ne yaptığını
        söyleyebilen tek teşhistir; `uyuyor` ise beyanı ELEYİP onu doğru
        yere (kadraj, ışık, parçanın düzlüğü) yollar ve en az diğeri kadar
        değerlidir.
    beyan_mm / olculen_mm: (UZUN, KISA) sırasıyla — eksen sırası DEĞİL.
        Gerekçesi `boyut_capraz_kontrol` docstring'inde.
    oran: uzun kenarların oranı (ölçülen / beyan).
    """

    durum: str
    beyan_mm: tuple[float, float]
    olculen_mm: tuple[float, float]
    oran: float


def boyut_capraz_kontrol(
    beyan_boyut_m: Sequence[float],
    olculen_kenarlar_m: Optional[Sequence[float]],
    vision_cfg: Mapping[str, Any],
) -> Optional[BoyutUyarisi]:
    """Beyan edilen plaka boyunu karede bulunan konturla karşılaştırır.

    Girdi `Tani.en_buyuk_aday_kenarlari_m`'dir ve o alan YALNIZ plaka
    bulunamadığında dolar (vision/tani.py) — zaten doğru an budur: plaka
    bulunduysa dedektör beyandan kurulmuş alan süzgecini geçmiş demektir ve
    karşılaştıracak bir uyuşmazlık kalmamıştır.

    KENARLAR SIRALANARAK KARŞILAŞTIRILIR. `cv2.minAreaRect`'in verdiği
    (genişlik, yükseklik) sırası konturun dönüşüne göre değişir; sırayı
    olduğu gibi karşılaştırmak, 120x80'lik bir plakayı doğru ölçüyle ama
    eksenleri ters beyan eden operatöre VAR OLMAYAN bir hata gösterirdi.
    Parçanın hangi kenarının X olduğu ayrı bir sorudur ve onun cevabı
    besleme yönü beyanıdır, bu kontrol değil.

    Ölçek bağımsızlığı bilinçli: oran bakılıyor, fark değil. 10 kat sapma
    ondalık hatasıdır ve 120 mm'lik bir plakada da 12 mm'lik bir plakada da
    aynı ondalık hatasıdır.
    """
    beyan = sorted((float(beyan_boyut_m[0]), float(beyan_boyut_m[1])), reverse=True)
    if olculen_kenarlar_m is None or beyan[0] <= 0.0 or beyan[1] <= 0.0:
        return None

    olculen = sorted(
        (float(olculen_kenarlar_m[0]), float(olculen_kenarlar_m[1])), reverse=True
    )
    if olculen[0] <= 0.0 or olculen[1] <= 0.0:
        return None

    oranlar = (olculen[0] / beyan[0], olculen[1] / beyan[1])
    orani_tolerans = float(
        ayarlar.al(vision_cfg, "ogretme.esikler.boyut_orani_toleransi")
    )
    uyum_tolerans = float(
        ayarlar.al(vision_cfg, "ogretme.esikler.boyut_uyum_toleransi")
    )

    def _yakin(oran: float, hedef: float, tolerans: float) -> bool:
        return abs(oran - hedef) <= hedef * tolerans

    # HER İKİ KENAR DA kaymış olmalı. Tek kenarın 10 katı olması ondalık
    # hatası değil, yanlış parça ya da yanlış ölçüm demektir.
    if all(_yakin(oran, 10.0, orani_tolerans) for oran in oranlar) or all(
        _yakin(oran, 0.1, orani_tolerans) for oran in oranlar
    ):
        durum = BOYUT_ONDALIK_KAYMASI
    elif all(_yakin(oran, 1.0, uyum_tolerans) for oran in oranlar):
        durum = BOYUT_UYUYOR
    else:
        durum = BOYUT_UYUSMUYOR

    uyari = BoyutUyarisi(
        durum=durum,
        beyan_mm=(round(beyan[0] * 1000.0, 3), round(beyan[1] * 1000.0, 3)),
        olculen_mm=(round(olculen[0] * 1000.0, 3), round(olculen[1] * 1000.0, 3)),
        oran=round(oranlar[0], 4),
    )
    loglama.uyari(
        _kayitci,
        "plaka_boyu_capraz_kontrol",
        durum=uyari.durum,
        beyan_mm=list(uyari.beyan_mm),
        olculen_mm=list(uyari.olculen_mm),
        oran=uyari.oran,
    )
    return uyari


def dedektoru_yenile(hucre: Hucre, beyan: "Beyan") -> None:
    """Hücrenin dedektörünü beyandan yeniden kurar.

    Uzun ömürlü bir ölçüm süreci (arayuz/olcum_sureci.py) kol ve kamera
    bağlantısını AÇIK tutarken beyan değişebilir: operatör ölçüleri düzeltip
    yeniden önizler. Dedektör `gecici_tarif(beyan)`'dan kurulduğu için o
    durumda yenilenmesi ŞART — yenilenmezse önizleme bir önceki beyanın
    aradığı şeyi gösterir ve operatör düzelttiğini sanır.

    Bağlantıyı yeniden kurmak GEREKMİYOR: dedektör yapmak yalnız nesne
    kurmaktır (common/fabrika.py), kola bağlanmak ise saniyeler alır.
    """
    from common import fabrika

    hucre.dedektor = fabrika.dedektor_yap(
        hucre.vision_cfg, gecici_tarif(beyan), hucre.hucre_cfg
    )


@contextlib.contextmanager
def baglanti_kur(
    robot_cfg: Mapping[str, Any],
    hucre_cfg: Mapping[str, Any],
    vision_cfg: Mapping[str, Any],
    kapi: Optional[OperatorKapisi] = None,
):
    """Kol, kamera ve parça sahnesini kurar — DEDEKTÖRSÜZ.

    `hucre_kur`'un tabanı. Ayrı durmasının tek sebebi var: uzun ömürlü
    ölçüm süreci beyanı açılışta BİLMEZ (operatör henüz yazmamıştır) ve
    dedektör beyandan kurulur. Bağlantı bir kez kurulur, dedektör istek
    başına `dedektoru_yenile` ile tazelenir.

    EKSİKSİZ KURULUM HÂLÂ TEK ÇAĞRIDIR (`hucre_kur`) ve çağıranların
    tamamı onu kullanır. Bu taban ondan TÜREMİŞTİR, yerine geçmez —
    aksi hâlde `hucre_kur`'un aşağıdaki uyarısı boşa düşerdi.

    `kapi` OPERATÖRÜN DURDURMA YOLUDUR ve İSTEĞE BAĞLIDIR (Faz 18 PR 5).
    Verilmezse `Hucre` `OtomatikKapi` takar (yetenek/hucre.py) ve davranış
    kapı eklenmeden önceki hâliyle BİREBİR aynı kalır: komut satırı,
    senaryo ve testler bu yoldan koşar, §3'ün rakamları kıpırdamaz.
    Verilirse kolu durduran kod YENİDEN YAZILMAZ — yetenek/bekleme.py
    zaten her hareket yoklama döngüsünün içinde `yokla()` çağırıyor.
    """
    from common import fabrika

    kol = fabrika.robot_surucusu_yap(robot_cfg, hucre_cfg)
    kol.baglan()
    try:
        kamera = fabrika.kamera_yap(hucre_cfg, kol)
        kamera.baglan()
        try:
            # Simülasyonda parçayı sahne koyar; gerçek hücrede operatör
            # koymuştur ve bu None döner. Aynı kod iki ortamda da koşar.
            parca_sahnesi = fabrika.parca_sahnesi_yap(hucre_cfg, kol)
            if parca_sahnesi is not None:
                # YALNIZ BİR KEZ. `yerlestir()` her çağrıda rastgele
                # diziyi ilerletip parçayı BAŞKA yere koyuyor
                # (sim/sahne.py); uzun ömürlü süreçte istek başına
                # çağrılsaydı önizleme ile ölçüm iki ayrı yerleşime
                # bakardı ve §3 rakamları kayardı.
                parca_sahnesi.yerlestir()

            yield (
                Hucre(
                    kol=kol,
                    kamera=kamera,
                    dedektor=None,
                    model=None,
                    robot_cfg=dict(robot_cfg),
                    hucre_cfg=dict(hucre_cfg),
                    vision_cfg=dict(vision_cfg),
                    kapi=kapi,
                ),
                parca_sahnesi,
            )
        finally:
            kamera.kes()
    finally:
        kol.kes()


@contextlib.contextmanager
def hucre_kur(
    beyan: "Beyan",
    robot_cfg: Mapping[str, Any],
    hucre_cfg: Mapping[str, Any],
    vision_cfg: Mapping[str, Any],
    kapi: Optional[OperatorKapisi] = None,
):
    """Öğretme için kol, kamera ve dedektörü kurar; çıkışta kapatır.

    `olc()` bağlantı sahibi DEĞİLDİR ve öyle kalıyor (docstring'ine bakınız):
    komut satırı ile arayüzün ömür yönetimi farklı — arayüzde bütün kurulum
    bir iş parçacığında koşar, çünkü PyBullet'a bağlanmak da saniyeler alır
    ve o sürede pencere donmamalı.

    Kurulumun kendisi ise İKİSİNDE DE AYNI. Ayrı ayrı yazılsaydı arayüz
    dedektöre geçici tarifi vermeyi unutabilir ya da parçayı sahneye koymayı
    atlayabilirdi; ikisi de sessizce "plaka bulunamadı" olarak görünürdü.
    Bu yüzden kurulum tek yerde durur ve çağıran onu AÇIKÇA kullanır.

    Parça sahnesi de verilir: simülasyonda gerçek konumları bilen odur
    (`--olc`), gerçek hücrede None döner ve çağıran bunu varsayar.
    """
    with baglanti_kur(robot_cfg, hucre_cfg, vision_cfg, kapi) as (
        hucre,
        parca_sahnesi,
    ):
        dedektoru_yenile(hucre, beyan)
        yield (hucre, parca_sahnesi)


def delik_tipleri(vision_cfg: Mapping[str, Any]) -> dict[str, dict[str, Any]]:
    """Yeni parçaya konacak delik tipi kataloğu — ayardan, koddan değil.

    2026-09-09'a kadar `app/ogretme.py` içinde sabit bir sözlüktü. Arayüzün
    açılır listesi de aynı katalogu göstereceği için ikinci bir kopya
    çıkacaktı; ayrışsalardı aynı tip adı bir yerde geçerli, bir yerde
    tanımsız olurdu.

    'hedef' alanı kolun o deliğe gidip gitmeyeceğini söyler ve bir TARİF
    kararıdır, dedektörün değil: pim deliği ile vida deliği optik olarak
    aynıdır (sim/sahne.py ikisini bilerek aynı çiziyor).
    """
    katalog = ayarlar.al(vision_cfg, "ogretme.delik_tipleri")
    return {str(ad): dict(alanlar) for ad, alanlar in katalog.items()}


def gecici_tarif(beyan: Beyan) -> dict[str, Any]:
    """Dedektörün çalışabilmesi için gereken en küçük tarif.

    Delik listesi BOŞTUR ve bu bilinçlidir: öğretmenin bulacağı şey odur.
    common/parca_modeli.yukle çağrılmaz — o en az iki delik şart koşar ve
    öğretme başlarken elimizde sıfır delik vardır.

    Dedektörün gerçekten okuduğu dört alan burada: plaka boyu (kontur alan
    filtresi), delik çapı (leke alan filtresi ve maske payı), delik derinliği
    ve vida başı çıkıntısı (ışının kesileceği düzlem). Dördü de operatörün
    kumpasla ölçtüğü sayılardır — öğretmenin ön koşulu budur.
    """
    return {
        "parca": {
            "ad": "ogretme_gecici",
            "govde": {"boyut_m": list(beyan.boyut_m)},
            "delikler": {
                "cap_m": beyan.cap_m,
                "derinlik_m": beyan.derinlik_m,
                "dolu_cikinti_m": beyan.dolu_cikinti_m,
                "izgara": None,
                "varsayilan_tip": beyan.varsayilan_tip,
                "tipler": dict(beyan.tipler),
                "ozel_tipler": [],
                "ek_delikler": [],
            },
            "yonelim_onceli": {
                "yaw_araligi_rad": (
                    None
                    if beyan.yaw_araligi_rad is None
                    else list(beyan.yaw_araligi_rad)
                )
            },
        }
    }


def bak(hucre: Hucre, poz_adi: str = "") -> Gozlem:
    """Tek kare alır, tespitleri ve tanıyı üretir. KOLU HAREKET ETTİRMEZ.

    Poz ve kare AYNI ANDA alınır; arası açılırsa koordinatlar kayar
    (driver/camera.py'nin `poz_al_dunyada` sözleşmesi). Kural üç ayrı yerde
    tekrarlanıyordu; öğretme yolunda artık tek yerde duruyor.

    Tanı isteğe bağlı bir yetenektir: dedektör veremiyorsa None kalır ve
    çağıran bunu varsayar (vision/tani.py).
    """
    kamera_pozu_dunyada = hucre.kamera.poz_al_dunyada()
    kare = hucre.kamera.kare_al()
    ic_parametreler = hucre.kamera.ic_parametreler()

    if isinstance(hucre.dedektor, TaniVerebilen):
        tespitler, tani = hucre.dedektor.bul_ve_tani(
            kare, ic_parametreler, kamera_pozu_dunyada
        )
    else:
        tespitler = hucre.dedektor.bul(kare, ic_parametreler, kamera_pozu_dunyada)
        tani = None

    return Gozlem(
        poz_adi=poz_adi,
        kare_bgr=kare.renk,
        ic_parametreler=ic_parametreler,
        kamera_pozu_dunyada=kamera_pozu_dunyada,
        tespitler=tuple(tespitler),
        tani=tani,
    )


def onizleme_karesi(hucre: Hucre) -> Gozlem:
    """Kolu BİR tarama pozuna götürüp tek kare alır — ölçümden ÖNCE.

    Ölçüm üç poza gidip 12 kare alıyor ve ~7.2 s sürüyor. Önizleme tek poz,
    tek kare: operatör kadrajı ve ışığı ölçümü başlatmadan görür.

    CANLI GÖRÜNTÜ DEĞİL, İSTEK ÜZERİNE TEK KARE. Simülasyonda 640x480 bir
    kare 565 ms sürüyor (PROJE.md §8, ölçüldü); akış yapmak iş kamerasının
    çözünürlüğünü düşürmeyi gerektirirdi ve o, dedektörün girdisini
    değiştirip §3'ün bütün tablolarını yeniden koşturmak demekti.

    Poz ADIYLA seçilir, "listenin ilki" diye değil: tarama pozlarının
    sırası bir gün değişirse önizleme sessizce başka bir açıdan bakmaya
    başlardı.
    """
    poz_adi = str(ayarlar.al(hucre.vision_cfg, "ogretme.onizleme_pozu"))
    tarama_pozlari = list(ayarlar.al(hucre.hucre_cfg, "tarama.pozlar"))
    secilen = next(
        (p for p in tarama_pozlari if str(ayarlar.al(p, "ad")) == poz_adi), None
    )
    if secilen is None:
        # Ayar hatası, çalışma anı durumu değil: tarama pozları yeniden
        # adlandırılmış ve önizleme ayarı güncellenmemiş demektir.
        raise ayarlar.AyarHatasi(
            f"ogretme.onizleme_pozu '{poz_adi}' tarama.pozlar icinde yok"
        )

    sebep = tarama_yetenegi.tarama_pozuna_git(hucre, secilen)
    if sebep != SEBEP_TAMAM:
        loglama.uyari(
            _kayitci, "onizleme_pozuna_gidilemedi", poz=poz_adi, sebep=sebep
        )
        raise SurucuHatasi(
            f"onizleme tarama pozuna gidilemedi: {poz_adi} ({sebep})"
        )

    gozlem = bak(hucre, poz_adi)
    loglama.olay(
        _kayitci, "onizleme_karesi_alindi",
        poz=poz_adi, tespit=len(gozlem.tespitler),
    )
    return gozlem


def turlari_topla(
    hucre: Hucre,
    ilerleme: Optional[Ilerleme] = None,
    gozlemci: Optional[Gozlemci] = None,
) -> tuple[list[tuple], list[Poz], str]:
    """Her tarama pozundan birkaç kare alır, delikleri plaka çerçevesine indirir.

    Birden çok tarama pozu kullanılmasının sebebi tarama yeteneğindekiyle
    aynı: tek bir bakış geometrisine körleşmemek. Öğretmede bu daha da
    önemlidir, çünkü buradan çıkan sayı tarife YAZILIR ve sonraki bütün
    koşuların referansı olur; tek açının sistematik yanlılığı kalıcı olur.

    ÜÇÜNCÜ DÖNÜŞ DEĞERİ SEBEPTİR (Faz 18 PR 5): `tamam` ya da
    `operator_durdurdu`. Operatör durdurduğunda **bütün poz döngüsü kırılır**
    ve bu bir poza gidilememesinden AYRI tutulur: gidilememek bir arızadır ve
    bir sonraki poz denenir, durdurma ise bir karardır — "Durdur"a basan
    operatörün kolun bir sonraki poza gitmesini izlemesi, düğmenin yalan
    söylemesi olurdu.
    """
    kare_sayisi = int(ayarlar.al(hucre.vision_cfg, "ogretme.poz_basina_kare"))
    tarama_pozlari = list(ayarlar.al(hucre.hucre_cfg, "tarama.pozlar"))

    turlar: list[tuple] = []
    plaka_pozlari: list[Poz] = []

    for poz_sirasi, tarama_pozu in enumerate(tarama_pozlari, start=1):
        ad = str(ayarlar.al(tarama_pozu, "ad"))
        _bildir(ilerleme, ASAMA_POZ, poz_sirasi, len(tarama_pozlari))

        sebep = tarama_yetenegi.tarama_pozuna_git(hucre, tarama_pozu)
        if sebep == SEBEP_OPERATOR_DURDURDU:
            loglama.olay(_kayitci, "ogretme_durduruldu", poz=ad, tur=len(turlar))
            return turlar, plaka_pozlari, SEBEP_OPERATOR_DURDURDU
        if sebep != SEBEP_TAMAM:
            loglama.uyari(_kayitci, "tarama_pozuna_gidilemedi", poz=ad, sebep=sebep)
            continue

        for kare_sirasi in range(1, kare_sayisi + 1):
            # KAPI KARE DÖNGÜSÜNDE DE YOKLANIYOR. `yetenek/bekleme.py` yalnız
            # HAREKET beklemelerinin içinde yokluyor; kare almak hareket
            # değildir ve poz başına dört kare ~2.4 saniye sürüyor. Yoklama
            # burada olmasaydı durdurma ancak bir sonraki poz geçişinde
            # yakalanırdı — ölçüldü: 1.204 s (2026-09-24). Kamera çağrısının
            # ORTASINDA kesilemiyor, o yüzden sınır bir kare (~0.6 s).
            #
            # Kapısız hücrede `OtomatikKapi` daima DEVAM döner: bu satır
            # komut satırı yolunda atıldır ve §3'ün rakamları kıpırdamaz.
            if hucre.kapi.yokla() is not Karar.DEVAM:
                loglama.olay(
                    _kayitci, "ogretme_durduruldu",
                    poz=ad, kare=kare_sirasi, tur=len(turlar),
                )
                return turlar, plaka_pozlari, SEBEP_OPERATOR_DURDURDU

            _bildir(ilerleme, ASAMA_KARE, kare_sirasi, kare_sayisi)

            gozlem = bak(hucre, ad)
            if gozlemci is not None:
                gozlemci(gozlem)
            tespitler = gozlem.tespitler

            indirilen = ogretme_mantigi.plaka_cercevesine_indir(tespitler)
            if indirilen is None:
                loglama.uyari(_kayitci, "plaka_bulunamadi", poz=ad)
                continue
            plaka_pozu_dunyada, noktalar = indirilen
            plaka_pozlari.append(plaka_pozu_dunyada)
            turlar.append(noktalar)

        loglama.olay(_kayitci, "ogretme_pozu_tamam", poz=ad, tur=len(turlar))

    return turlar, plaka_pozlari, SEBEP_TAMAM


def olc(
    hucre: Hucre,
    beyan: Beyan,
    ilerleme: Optional[Ilerleme] = None,
    gozlemci: Optional[Gozlemci] = None,
) -> OlcumSonucu:
    """Kolu gezdirir, delikleri ölçer, kabul eşiklerini uygular. YAZMAZ.

    Kol ve kameranın bağlanması/kesilmesi ÇAĞIRANIN işidir: komut satırı ile
    arayüzün ömür yönetimi farklıdır (arayüzde ölçüm bir iş parçacığında
    koşar). Bu modül bağlantı sahibi olsaydı ikisinden biri yanlış olurdu.
    """
    turlar, plaka_pozlari, sebep = turlari_topla(hucre, ilerleme, gozlemci)

    # DURDURMA, PLAKA YOKLUĞUNDAN ÖNCE KARŞILANIR. İlk pozda durdurulan bir
    # ölçümde hiç plaka pozu toplanmamış olur; sıra ters olsaydı operatöre
    # kendi bastığı düğmenin sonucu "plaka görülemedi" diye gösterilirdi.
    if sebep == SEBEP_OPERATOR_DURDURDU:
        return _red(SEBEP_OPERATOR_DURDURDU, plaka_pozlari=tuple(plaka_pozlari))

    if not plaka_pozlari:
        return _red(ogretme_mantigi.SEBEP_PLAKA_YOK)

    # Yaw kontrolü: plaka beyan edilen besleme yönünde mi durmuş.
    aralik = beyan.yaw_araligi_rad
    if not all(ogretme_mantigi.yaw_kabul(poz, aralik) for poz in plaka_pozlari):
        return _red(
            ogretme_mantigi.SEBEP_YAW_ARALIK_DISI, plaka_pozlari=tuple(plaka_pozlari)
        )

    ham = ogretme_mantigi.birlestir(
        turlar,
        azami_artik_m=float(ayarlar.al(hucre.vision_cfg, "eslestirici.azami_artik_m")),
        asgari_gorulme_orani=float(
            ayarlar.al(hucre.vision_cfg, "ogretme.asgari_gorulme_orani")
        ),
    )
    if not ham.gecerli:
        return _red(ham.sebep, ham=ham, plaka_pozlari=tuple(plaka_pozlari))

    kabul, sebep = _esikleri_uygula(ham, hucre.vision_cfg)

    # Simetri uyarısı YALNIZ öncel yokken anlamlıdır: besleme yönü
    # beyan edildiyse belirsizlik zaten kırılmıştır.
    simetri = beyan.yaw_araligi_rad is None and ogretme_mantigi.simetrik_mi(
        ham.delikler,
        float(ayarlar.al(hucre.vision_cfg, "eslestirici.azami_artik_m")),
    )
    if simetri:
        loglama.olay(
            _kayitci, "ogretme_simetri_uyarisi",
            ad=beyan.ad, delik=len(ham.delikler),
        )

    return OlcumSonucu(
        kabul=kabul,
        sebep=sebep,
        ogretme=ham,
        plaka_pozlari=tuple(plaka_pozlari),
        cap_uyarilari=_cap_uyarilari(ham, beyan, hucre.vision_cfg),
        esikte_reddedildi=not kabul,
        simetri_uyarisi=simetri,
    )


# Üretilen tarifin başlığının İLK SATIRI. Hem yazılırken kullanılıyor hem de
# bir dosyanın öğretmeden mi çıktığını anlamak için okunuyor — iki kopya,
# elle yazılmış bir dosyayı "öğretilmiş" sanan bir tanıma demekti.
URETILDI_IMI = "# ÖĞRETİLMİŞ PARÇA TARİFİ"

TARIF_YOK = "yok"
TARIF_OGRETILMIS = "ogretilmis"
TARIF_ELLE_YAZILMIS = "elle_yazilmis"


class UzerineYazmaHatasi(Exception):
    """Var olan bir tarifin üstüne AÇIK izin olmadan yazılmak istendi."""


class GecersizAdHatasi(Exception):
    """Parça adı dosya yoluna güvenle konamaz."""


# Parça adı doğrudan dosya yoluna giriyor (`cikti_yolu`). Nokta ve eğik
# çizgi dışarıda: `--ad ../cell` `config/parts/../cell.yaml` üretir, yani
# config/cell.yaml'ın ta kendisi.
#
# KALIP BURADA, SUNUMDA DEĞİL (Faz 18 PR 6e). Formda bir kopyası vardı ve
# yalnız formu koruyordu; komut satırı (`app/ogretme.py --ad`) korumasızdı.
# `yaz()`'ın üzerine yazma koruması bu deliği daralttı ama kapatmadı:
# `--uzerine-yaz` ile birlikte hedef dosya gerçekten eziliyordu. Yazan üç
# taraf var (komut satırı, arayüz ve yarın yazılacak üçüncüsü) ve kapı
# hepsinin geçtiği yerde durmalı.
AD_KALIBI = re.compile(r"^[A-Za-z0-9_-]+$")


def tarif_durumu(yol: Path) -> str:
    """Bu yolda ne var: hiçbir şey, öğretilmiş bir tarif, ya da elle yazılmış.

    Ayrım operatöre gösterilecek uyarının ağırlığını belirler, davranışı
    DEĞİL (yedek her iki durumda da alınır). Elle yazılmış bir dosyanın
    ağır olmasının sebebi somut: `config/parts/plaka.yaml` senaryonun
    referansı ve içinde öğretmenin ÜRETMEDİĞİ bir `simulasyon` bölümü var
    (`yaz`'ın başlığı bunu kendisi yazıyor). Üzerine öğretilmiş bir tarif
    yazmak o bölümü sessizce siler ve `app/senaryo.py` bir daha koşmaz.

    Okunamayan dosya ELLE YAZILMIŞ sayılır: şüphede ağır olan taraf seçilir.
    """
    yol = Path(yol)
    if not yol.exists():
        return TARIF_YOK
    try:
        ilk_satir = yol.read_text(encoding="utf-8").lstrip().splitlines()[0]
    except (OSError, UnicodeDecodeError, IndexError):
        return TARIF_ELLE_YAZILMIS
    return TARIF_OGRETILMIS if ilk_satir.startswith(URETILDI_IMI) else TARIF_ELLE_YAZILMIS


def yedek_yolu(yol: Path) -> Path:
    """Üzerine yazmadan önce eski hâlin konacağı yer: `<ad>.yaml.yedek`."""
    yol = Path(yol)
    return yol.with_name(yol.name + ".yedek")


def tarife_cevir(beyan: Beyan, sonuc: OlcumSonucu) -> dict[str, Any]:
    """Ölçüm sonucunu parça tarifine çevirir — `vision/ogretme.py`'ye devreder."""
    return ogretme_mantigi.tarife_cevir(
        beyan.ad, sonuc.ogretme, _mantik_beyani(beyan), dict(beyan.tipler)
    )


def yaz(
    yol: Path,
    tarif: dict,
    sonuc: ogretme_mantigi.OgretmeSonucu,
    uzerine_yaz: bool = False,
) -> Path:
    """Tarifi diske yazar — hangi sayının nereden geldiği başlıkta durur.

    Altı ay sonra bu dosyaya bakan biri hangi sayıya ne kadar güveneceğini
    bilmelidir. Ölçülen konumların yanında saçılması da yazılır; kumpasla
    girilen değerlerin ise ölçüsü yoktur, operatörün elidir.

    **VAR OLAN DOSYANIN ÜSTÜNE İZİNSİZ YAZILMAZ** (Faz 18 PR 5). Bu fonksiyon
    2026-09-24'e kadar sessizce üzerine yazıyordu ve ad olarak `plaka` yazan
    bir operatör senaryonun referans tarifini geri alınamaz biçimde
    siliyordu. Koruma SUNUMDA değil BURADA: sunuma konsaydı yalnız o yolu
    korurdu, oysa yazan üç taraf var (komut satırı, arayüz ve yarın
    yazılacak üçüncüsü).

    İzin verildiğinde ÖNCE YEDEK alınır (`yedek_yolu`). Öğretilmiş/elle
    yazılmış ayrımı yalnız operatöre gösterilecek uyarının ağırlığını
    değiştirir, buradaki davranışı değil — iki ayrı davranış, ikisinden
    birinin sınanmadan kalması demekti.
    """
    yol = Path(yol)
    if yol.exists():
        if not uzerine_yaz:
            raise UzerineYazmaHatasi(
                f"tarif zaten var: {yol} (durum: {tarif_durumu(yol)})"
            )
        yedek = yedek_yolu(yol)
        yedek.write_bytes(yol.read_bytes())
        loglama.uyari(
            _kayitci,
            "tarif_uzerine_yazildi",
            yol=str(yol),
            durum=tarif_durumu(yol),
            yedek=str(yedek),
        )
    yol.parent.mkdir(parents=True, exist_ok=True)

    govde = yaml.safe_dump(
        tarif, allow_unicode=True, sort_keys=False, default_flow_style=False
    )

    sacilma_satirlari = "\n".join(
        f"#   {delik.ad:<16} sacilma {delik.sacilma_m * 1000.0:6.3f} mm · "
        f"en kotu {delik.en_kotu_sapma_m * 1000.0:6.3f} mm · "
        f"{delik.gorulme}/{sonuc.tur_sayisi} turda goruldu"
        for delik in sonuc.delikler
    )

    baslik = f"""{URETILDI_IMI} — app/ogretme.py üretti, elle yazılmadı.
#
# HANGİ SAYI NEREDEN GELDİ (PROJE.md §2 madde 8):
#
#   ÖLÇÜLDÜ   delikler.ek_delikler[].merkez_parcada_m
#             {sonuc.tur_sayisi} kare, {len(sonuc.delikler)} delik. Her konum turların
#             ortalamasıdır; tek kareden okumak gürültülüdür.
#
#   BEYAN     govde.boyut_m · delikler.cap_m · derinlik_m · dolu_cikinti_m
#             delikler.ek_delikler[].tip · yonelim_onceli
#             Operatör kumpasla ölçtü ya da ürün bilgisinden bildirdi.
#             Kamera bunları söyleyemez: plaka boyu ve delik çapı tespitin
#             ÖN KOŞULUDUR, delik tipi ise optik olarak görünmez (pim deliği
#             ile vida deliği aynıdır).
#
# ÖLÇÜM KALİTESİ — ortalamanın gizlediği şey budur, bakılmadan güvenilmez:
{sacilma_satirlari}
#
#   Elenen küme: {sonuc.elenen_kume} (turların çoğunda görülmeyen leke; yansıma
#   ya da gölge olabilir, delik değil).
#
# 'izgara' null: konumlar ÖLÇÜLDÜ, ızgaradan türetilmedi. Gerçek plakada
# delikler ızgarada olmak zorunda değildir.
#
# 'simulasyon' bölümü YOK: öğretme gerçek bir parçayı ölçer, sahne süslemesi
# üretmez. Bu tarifle simülasyon koşulacaksa o bölüm elle eklenir.

"""
    yol.write_text(baslik + govde, encoding="utf-8")
    return yol


def cikti_yolu(ad: str) -> Path:
    """Tarifin varsayılan yeri: config/parts/<ad>.yaml.

    ADI BURADA DOĞRULUYOR — geçit tek olsun diye. Ad dosya yoluna doğrudan
    giriyor ve doğrulanmadığında `../` ile config/ altındaki herhangi bir
    dosyayı hedef gösterebiliyordu.
    """
    if not AD_KALIBI.match(str(ad)):
        raise GecersizAdHatasi(
            f"parca adi harf, rakam, alt cizgi ve tire olabilir: {ad!r}"
        )
    return ayarlar.CONFIG_KOKU / "parts" / f"{ad}.yaml"


# --- iç yardımcılar ------------------------------------------------------


def _red(
    sebep: str,
    ham: Optional[ogretme_mantigi.OgretmeSonucu] = None,
    plaka_pozlari: tuple[Poz, ...] = (),
) -> OlcumSonucu:
    return OlcumSonucu(
        kabul=False,
        sebep=sebep,
        ogretme=ham
        if ham is not None
        else ogretme_mantigi.OgretmeSonucu(gecerli=False, sebep=sebep),
        plaka_pozlari=plaka_pozlari,
    )


def _esikleri_uygula(
    ham: ogretme_mantigi.OgretmeSonucu, vision_cfg: dict
) -> tuple[bool, str]:
    """Öğretmenin kabul kontrolleri — geçmezse tarif YAZILMAZ."""
    esikler = ayarlar.al(vision_cfg, "ogretme.esikler")

    asgari_delik = int(ayarlar.al(esikler, "asgari_delik"))
    if len(ham.delikler) < asgari_delik:
        loglama.hata(
            _kayitci,
            "ogretme_reddedildi",
            sebep=ogretme_mantigi.SEBEP_DELIK_YOK,
            bulunan=len(ham.delikler),
            asgari=asgari_delik,
        )
        return False, ogretme_mantigi.SEBEP_DELIK_YOK

    azami_sacilma_mm = float(ayarlar.al(esikler, "azami_sacilma_mm"))
    olculen_sacilma_mm = ham.azami_sacilma_m * 1000.0
    if olculen_sacilma_mm > azami_sacilma_mm:
        loglama.hata(
            _kayitci,
            "ogretme_reddedildi",
            sebep=ogretme_mantigi.SEBEP_SACILMA_BUYUK,
            olculen_mm=round(olculen_sacilma_mm, 4),
            sinir_mm=azami_sacilma_mm,
        )
        return False, ogretme_mantigi.SEBEP_SACILMA_BUYUK

    return True, SEBEP_TAMAM


def _cap_uyarilari(
    ham: ogretme_mantigi.OgretmeSonucu, beyan: Beyan, vision_cfg: dict
) -> tuple[CapUyarisi, ...]:
    """Çapraz kontrol: ölçülen çap operatörün kumpas değerini tutuyor mu."""
    sinir_mm = float(
        ayarlar.al(vision_cfg, "ogretme.esikler.azami_cap_farki_mm")
    )
    uyarilar: list[CapUyarisi] = []
    for delik in ham.delikler:
        fark_mm = abs(delik.olculen_cap_m - beyan.cap_m) * 1000.0
        if fark_mm > sinir_mm:
            uyari = CapUyarisi(
                delik=delik.ad,
                olculen_mm=round(delik.olculen_cap_m * 1000.0, 3),
                beyan_mm=round(beyan.cap_m * 1000.0, 3),
                sinir_mm=sinir_mm,
            )
            loglama.uyari(
                _kayitci,
                "cap_beyanla_uyusmuyor",
                delik=uyari.delik,
                olculen_mm=uyari.olculen_mm,
                beyan_mm=uyari.beyan_mm,
                sinir_mm=uyari.sinir_mm,
            )
            uyarilar.append(uyari)
    return tuple(uyarilar)


def _mantik_beyani(beyan: Beyan) -> dict[str, Any]:
    """`vision/ogretme.py`'nin beklediği sözlük biçimi."""
    return {
        "boyut_m": list(beyan.boyut_m),
        "cap_m": beyan.cap_m,
        "derinlik_m": beyan.derinlik_m,
        "dolu_cikinti_m": beyan.dolu_cikinti_m,
        "varsayilan_tip": beyan.varsayilan_tip,
        "yaw_araligi_rad": (
            None if beyan.yaw_araligi_rad is None else list(beyan.yaw_araligi_rad)
        ),
        "tip_atamalari": dict(beyan.tip_atamalari),
        "tipler": dict(beyan.tipler),
    }


def _bildir(
    ilerleme: Optional[Ilerleme], asama: str, tamamlanan: int, toplam: int
) -> None:
    if ilerleme is not None:
        ilerleme(asama, tamamlanan, toplam)
