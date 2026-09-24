"""Öğretilen parça tarifi — ölçülen tespitlerden model üretir.

Eşleştiricinin TERS yönüdür ve aynı katmanda durur:

    eslestirici → model + tespit  →  kimlik   ("bu leke vida_1_0")
    ogretme     → tespit          →  model    ("bu parçada 6 delik var, şurada")

Bu modülün varlık sebebi PROJE.md §2 madde 8: *"Operatör yeni bir plaka
tipini 10 dakika içinde tanıtabilir."* Bugüne kadar yeni parça tanıtmak
config/parts/*.yaml dosyasını elle düzenlemekti ve delik konumları bir ızgara
üreticisinden geliyordu — gerçek bir plakada delikler ızgarada olmayabilir,
operatörün elinde de o sayılar yoktur.

**Kılavuz ilke: ölçülen ile beyan edilen.**

    ÖLÇÜLEN   delik konumları. Kamera deliğin nerede olduğunu görür.
    BEYAN     plaka boyu, delik çapı, delik tipi. Kamera bunları söyleyemez:
              plaka boyu tespitin ön koşuludur (dedektör alan filtresini
              ondan türetir) ve pim deliği ile vida deliği optik olarak
              AYNIDIR. Operatör kumpasla ölçer ve ürün bilgisinden beyan eder.

Ayrımın karıştığı yerde sistem uydurmaya başlar: ölçemediği bir şeye sayı
verir, o sayı tarife girer, altı ay sonra kimse nereden geldiğini bilemez.

Modül **saf**tır: kol, kamera ve simülatör tanımaz, yalnız tespit listesi
tüketir. Aracın kendisi app/ogretme.py'dir. Ayrım sayesinde öğretme mantığı
render etmeden, saniyenin altında test edilebilir.
"""

from __future__ import annotations

import math
import statistics
from dataclasses import dataclass
from typing import Any, Optional, Sequence

from driver.base import Poz
from kinematics import cerceveler
from vision.detector import TIP_DELIK, TIP_PARCA, Tespit

# Öğretme neden başarısız — operatör ekranına aynen çıkar.
SEBEP_TAMAM = "tamam"
SEBEP_PLAKA_YOK = "plaka_yok"
SEBEP_DELIK_YOK = "delik_yok"
SEBEP_YAW_ARALIK_DISI = "yaw_aralik_disi"
SEBEP_TUR_YETERSIZ = "tur_yetersiz"
SEBEP_SACILMA_BUYUK = "sacilma_buyuk"


@dataclass
class _Kume:
    """Aynı deliği gösterdiği düşünülen ölçümler ve kümenin çapası."""

    capa: tuple[float, float]
    uyeler: list[tuple[float, float, float]]


@dataclass(frozen=True)
class OlculenDelik:
    """Bir deliğin öğretme turlarından çıkan ölçüsü.

    merkez_xy_parcada_m: turların ORTALAMASI. Tek kareden okumak gürültülüdür
        (ölçüldü: ham tespit 0.078 mm ort / 0.297 mm en kötü); ortalama bunu
        √n ile düşürür.
    sacilma_m: turların ortalamadan RMS uzaklığı. Tarifin kendisine girmez —
        operatöre "bu öğretme güvenilir mi" sorusunu cevaplar. Saçılma büyükse
        sebep genelde titreşim, kötü aydınlatma ya da kayan parçadır ve
        ortalama almak onu GİZLER; bildirilmezse kimse fark etmez.
    olculen_cap_m: tespit alanından çıkan çap. Tarife GİRMEZ — oraya
        operatörün kumpas değeri yazılır. Çapraz kontroldür: ikisi
        uyuşmuyorsa ya yanlış parça masadadır ya ölçek yanlıştır.
    ad: eşleştirme kimliği. `delik_0`, `delik_1`, ... biçimindedir ve TİPİ
        TAŞIMAZ — elle yazılmış tariflerdeki `vida_0_0` / `pim_0_0` kalıbının
        aksine. Sebebi: ad bir kimliktir, tip ise sonradan beyan edilen ve
        değişebilen bir bilgidir. Ad tipi taşısaydı operatör bir deliği pim
        diye işaretlediğinde adı da değişir, yani kimlik kırılırdı; üstelik
        tipin beyan edildiği bayrak (--tip <ad>=<tip>) o adı kullanıyor.
    """

    ad: str
    merkez_xy_parcada_m: tuple[float, float]
    gorulme: int
    sacilma_m: float
    en_kotu_sapma_m: float
    olculen_cap_m: float


@dataclass(frozen=True)
class OgretmeSonucu:
    """Bir öğretme koşusunun sonucu.

    Yetenek katmanının kalıbı (yetenek/sonuclar.py): istisna fırlatılmaz,
    sebep döndürülür. Öğretmenin başarısız olması olağan bir olaydır —
    plaka yamuk konmuştur, ışık kötüdür; operatör düzeltir ve tekrarlar.
    """

    gecerli: bool
    sebep: str
    delikler: tuple[OlculenDelik, ...] = ()
    tur_sayisi: int = 0
    elenen_kume: int = 0
    azami_sacilma_m: float = 0.0


def plaka_cercevesine_indir(
    tespitler: Sequence[Tespit],
) -> Optional[tuple[Poz, tuple[tuple[float, float, float], ...]]]:
    """Bir karedeki delikleri plaka çerçevesine indirir.

    Delik konumları dünya çerçevesinde gelir ve parça masada nerede duruyorsa
    ona göre değişir. Tarife girecek olan ise parçaya SABİT bağlı konumdur:
    parça nereye konursa konsun aynı kalan sayı. Dönüşüm plaka tespitinin
    pozuyla yapılır.

    Plaka bulunamazsa None döner — çapa noktası olmadan delik konumları
    hiçbir şey ifade etmez.

    Dönen çapa pozu z'siyle birlikte kullanılmaz; delikler zaten plakanın üst
    yüzeyindedir ve tarif iki boyutludur (x, y). Üçüncü boyut plaka
    kalınlığından türetilir, ölçülmez.
    """
    plakalar = [tespit for tespit in tespitler if tespit.tip == TIP_PARCA]
    if not plakalar:
        return None
    plaka_pozu_dunyada = plakalar[0].poz_dunyada

    noktalar: list[tuple[float, float, float]] = []
    for tespit in tespitler:
        if tespit.tip != TIP_DELIK:
            continue
        yerel = cerceveler.cerceveye_al(tespit.poz_dunyada, plaka_pozu_dunyada)
        noktalar.append(
            (
                yerel.konum_m[0],
                yerel.konum_m[1],
                float(tespit.nitelikler.get("cap_m", 0.0)),
            )
        )
    return plaka_pozu_dunyada, tuple(noktalar)


def yaw_kabul(plaka_pozu_dunyada: Poz, yaw_araligi_rad: Optional[Sequence[float]]) -> bool:
    """Plakanın yönelimi beyan edilen aralıkta mı.

    Öğretme sırasında bu kontrol ŞARTTIR ve eşleştiricidekinden farklı bir iş
    yapar. Dikdörtgen plaka 180° dönme altında kendisiyle örtüşür; dedektör
    yaw'ı yarım tura indirger (vision/plaka_dedektoru.py). Öğretme anında
    plaka ters dururken ölçülen delik listesi kendi içinde tutarlı olur ama
    parçanın gerçeğine göre 180° dönüktür — ve bu HİÇBİR YERDE hataya yol
    açmaz, yalnızca her koşuda kimlikler ters atanır.

    Aralık null ise (besleme yönü bilinmiyorsa) kontrol yapılmaz; o durumda
    eşleştirici zaten belirsizliği raporlayacaktır.
    """
    if yaw_araligi_rad is None:
        return True
    _, _, yaw = _rpy(plaka_pozu_dunyada)
    return float(yaw_araligi_rad[0]) <= yaw <= float(yaw_araligi_rad[1])


def simetrik_mi(
    delikler: Sequence[OlculenDelik], tolerans_m: float
) -> bool:
    """Delik örüntüsü 180° dönme altında kendisiyle örtüşüyor mu.

    NEDEN SORULUYOR: örtüşüyorsa görüntüde parçanın hangi ucunun ileri
    baktığını söyleyen HİÇBİR ŞEY yoktur. Eşleştirici bunu uydurmaz,
    belirsiz diye raporlar (`vision/eslestirici.py`, `_yaw_kabul`) — ama
    operatör o raporu ancak kol çalışırken görür. Öğretme anında sormak
    bedavadır ve düzeltmesi de bedavadır: besleme yönü yazılır, biter.

    Sorulmasaydı simetrik bir parça öncelsiz öğretilir, kol her turda
    örüntünün 180° dönmüş hâline gidebilir ve **sapma ölçüsünde bu hiç
    görünmez**: her delik bir deliğe oturur, yalnız YANLIŞ olanına.

    Tolerans eşleştiricinin `azami_artik_m`'si ile aynı olmalı (3 mm):
    orada "aynı delik" sayılan mesafe budur ve simetri testi daha sıkı
    olsaydı, eşleştiricinin belirsiz bulacağı bir parçayı biz simetrik
    saymazdık.

    Tek delikli ya da boş örüntü simetrik SAYILMAZ: orada zaten yönelim
    çözülemez ve öğretme `asgari_delik` eşiğinde reddedilir.

    İKİ DELİKLİ ÖRÜNTÜ HER ZAMAN SİMETRİKTİR ve bu matematiksel bir
    gerçektir, kusur değil: iki nokta kendi orta noktasına göre daima
    örtüşür. `eslestirici.asgari_tespit_sayisi` 2 olduğu için iki delikli
    bir parça öncelsiz öğretilirse uyarı DAİMA çıkar — doğrusu da budur,
    iki delikten yönelim çözülemez.
    """
    if len(delikler) < 2:
        return False

    for yansima in yansima_noktalari(delikler):
        en_yakin = min(
            math.dist(oteki.merkez_xy_parcada_m, yansima) for oteki in delikler
        )
        if en_yakin > tolerans_m:
            return False
    return True


def yansima_noktalari(
    delikler: Sequence[OlculenDelik],
) -> tuple[tuple[float, float], ...]:
    """Örüntünün ağırlık merkezine göre 180° döndürülmüş hâli.

    `simetrik_mi` kararını tam olarak bu noktalar üzerinden veriyor ve
    öğretme arayüzü simetri uyarısını ÇİZERKEN de bunları kullanıyor
    (Faz 18 PR 5). Public olmasının tek sebebi bu: ayrı hesaplansaydı
    uyarı "simetrik" derken çizim örtüşmeyen iki küme gösterebilir ve
    operatör hangisine inanacağını bilemezdi.

    Sıra girdiyle AYNI: i'inci yansıma i'inci deliğin karşılığıdır.
    """
    if not delikler:
        return ()

    merkez_x = sum(delik.merkez_xy_parcada_m[0] for delik in delikler) / len(delikler)
    merkez_y = sum(delik.merkez_xy_parcada_m[1] for delik in delikler) / len(delikler)
    return tuple(
        (
            2.0 * merkez_x - delik.merkez_xy_parcada_m[0],
            2.0 * merkez_y - delik.merkez_xy_parcada_m[1],
        )
        for delik in delikler
    )


def birlestir(
    turlar: Sequence[Sequence[tuple[float, float, float]]],
    azami_artik_m: float,
    asgari_gorulme_orani: float,
) -> OgretmeSonucu:
    """Turların delik ölçümlerini kümeleyip tek bir tarif listesine indirger.

    Turlar arası eşleme en yakın komşuyladır ve eşik `azami_artik_m`'dir —
    eşleştiricinin kullandığı sayının aynısı (3 mm). Delik yarıçapından (6 mm)
    küçük olduğu için gürültüye rahat, komşu deliğe kapalıdır.

    SINIR: bu tek geçişli bir kümelemedir ve saçılma eşiğin yarısını aşarsa
    sonuç ölçümlerin geliş sırasına bağlı olur — iki ölçüm birbirinden
    eşikten uzaksa hiçbir sıralama onları aynı deliğe koyamaz. Kusur değil,
    yöntemin matematiksel sınırı. Bu yüzden config/vision.yaml'daki
    `ogretme.esikler.azami_sacilma_mm`, `eslestirici.azami_artik_m`'nin
    yarısından küçük tutulur. Ölçülen saçılma 0.084 mm, yani o bölgeye hiç
    girilmiyor (marj ~18 kat).

    `asgari_gorulme_orani` altında kalan kümeler ATILIR. Sebebi: tek bir
    karede beliren bir yansıma ya da gölge de küme kurar. Gerçek bir delik
    her turda görünür; bir kez görünen şey delik değildir. Bu eleme olmadan
    öğretilen tarife hayalet delik girer ve kol boşluğa iner.

    Delikler plaka çerçevesinde satır satır (önce y, sonra x) dizilir. Sıra
    belirlenimci OLMAK ZORUNDA: ad eşleştirme kimliğidir ve aynı plaka iki
    kez öğretildiğinde aynı adlar çıkmalıdır.

    Ham (y, x) sıralaması bunu SAĞLAMAZ ve ölçüldü: aynı satırdaki altı
    deliğin y'leri gürültü yüzünden birbirine eşit çıkmıyor (-0.040024 /
    -0.039998 / -0.039968 m), dolayısıyla karşılaştırma daha ilk alanda
    biter ve x hiç devreye girmez — sıra deliklerin gerçek dizilişini değil
    gürültünün sırasını yansıtır. y bu yüzden `azami_artik_m` genişliğinde
    bir banda yuvarlanır: o eşikten yakın iki delik zaten aynı delik sayılır,
    yani banttan dar bir satır ayrımı hiçbir durumda anlamlı olamaz.
    """
    if not turlar:
        return OgretmeSonucu(False, SEBEP_TUR_YETERSIZ)

    kumeler: list[_Kume] = []
    for tur in turlar:
        for nokta in tur:
            hedef = _en_yakin_kume(kumeler, nokta, azami_artik_m)
            if hedef is None:
                kumeler.append(_Kume(capa=(nokta[0], nokta[1]), uyeler=[nokta]))
            else:
                hedef.uyeler.append(nokta)

    asgari_gorulme = max(1, math.ceil(len(turlar) * asgari_gorulme_orani))
    kalanlar = [kume for kume in kumeler if len(kume.uyeler) >= asgari_gorulme]
    elenen = len(kumeler) - len(kalanlar)

    if not kalanlar:
        return OgretmeSonucu(
            False, SEBEP_DELIK_YOK, tur_sayisi=len(turlar), elenen_kume=elenen
        )

    def _siralama_anahtari(kume: "_Kume"):
        x, y = _merkez(kume.uyeler)
        return (round(y / azami_artik_m), x)

    kalanlar.sort(key=_siralama_anahtari)

    delikler: list[OlculenDelik] = []
    azami_sacilma = 0.0
    for indeks, kume in enumerate(kalanlar):
        merkez = _merkez(kume.uyeler)
        sapmalar = [math.dist(merkez, (nokta[0], nokta[1])) for nokta in kume.uyeler]
        sacilma = math.sqrt(sum(sapma**2 for sapma in sapmalar) / len(sapmalar))
        azami_sacilma = max(azami_sacilma, sacilma)
        delikler.append(
            OlculenDelik(
                ad=f"delik_{indeks}",
                merkez_xy_parcada_m=merkez,
                gorulme=len(kume.uyeler),
                sacilma_m=sacilma,
                en_kotu_sapma_m=max(sapmalar),
                olculen_cap_m=statistics.mean(nokta[2] for nokta in kume.uyeler),
            )
        )

    return OgretmeSonucu(
        gecerli=True,
        sebep=SEBEP_TAMAM,
        delikler=tuple(delikler),
        tur_sayisi=len(turlar),
        elenen_kume=elenen,
        azami_sacilma_m=azami_sacilma,
    )


def tarife_cevir(
    ad: str,
    sonuc: OgretmeSonucu,
    beyan: dict[str, Any],
    tipler: dict[str, Any],
) -> dict[str, Any]:
    """Ölçüm sonucunu config/parts/*.yaml biçimine çevirir.

    Delikler `ek_delikler` listesinde AÇIKÇA durur ve `izgara` null'dır:
    gerçek plakada delikler ızgarada olmak zorunda değildir. Bu biçim mevcut
    hatta değişiklik gerektirmeden geçer — common/parca_modeli.py ızgara
    yoksa boş liste döndürür ve eşleştirici satır/sütun bilgisine hiç bakmaz.

    Üretilen tarifte `simulasyon` bölümü YOKTUR: öğretme gerçek bir parçayı
    ölçer, sahne süslemesi üretmez. Bu tarifle simülasyon koşulacaksa o bölüm
    elle eklenir — ve eklenmesi gerektiği gerçeği tam da parca.* / simulasyon.*
    ayrımının işe yaradığının kanıtıdır.
    """
    return {
        "parca": {
            "ad": ad,
            "govde": {"boyut_m": list(beyan["boyut_m"])},
            "delikler": {
                "cap_m": beyan["cap_m"],
                "derinlik_m": beyan["derinlik_m"],
                "dolu_cikinti_m": beyan["dolu_cikinti_m"],
                # Izgara YOK: konumlar ölçüldü, türetilmedi.
                "izgara": None,
                "varsayilan_tip": beyan["varsayilan_tip"],
                "tipler": tipler,
                "ozel_tipler": [],
                "ek_delikler": [
                    {
                        "ad": delik.ad,
                        "merkez_parcada_m": [
                            round(delik.merkez_xy_parcada_m[0], 6),
                            round(delik.merkez_xy_parcada_m[1], 6),
                        ],
                        "tip": beyan["tip_atamalari"].get(
                            delik.ad, beyan["varsayilan_tip"]
                        ),
                    }
                    for delik in sonuc.delikler
                ],
            },
            "yonelim_onceli": {
                "yaw_araligi_rad": (
                    list(beyan["yaw_araligi_rad"])
                    if beyan["yaw_araligi_rad"] is not None
                    else None
                )
            },
        }
    }


# --- küçük yardımcılar ---------------------------------------------------


def _en_yakin_kume(
    kumeler: list["_Kume"],
    nokta: tuple[float, float, float],
    azami_artik_m: float,
) -> Optional["_Kume"]:
    """Noktanın katılacağı küme — eşik kümenin ÇAPASINA göre uygulanır.

    Çapa kümenin ilk noktasıdır ve sabittir. Kayan ortalamaya göre ölçmek
    caziptir (merkez gerçeğe yakınsar) ama kümenin kabul yarıçapını üyeler
    katıldıkça kaydırır: aynı üç ölçüm farklı sırayla geldiğinde farklı
    kümelenir. Ölçüldü — 0.070 / 0.072 / 0.068 dizisinde ilk ikisi birleşip
    merkezi 0.071'e taşıyor, üçüncüsü tam eşiğe düşüp float yuvarlamasıyla
    dışarıda kalıyor ve tek delik üç kümeye bölünüyor.

    Çapa gürültülü bir ilk ölçümdür, ama pratikte önemsiz: gerçek saçılma
    0.08 mm mertebesinde ölçüldü, eşik ise 3 mm — arada 37 kat marj var.
    Önemli olan davranışın sıradan bağımsız ve açıklanabilir olması.
    """
    en_iyi, en_iyi_uzaklik = None, azami_artik_m
    for kume in kumeler:
        uzaklik = math.dist(kume.capa, (nokta[0], nokta[1]))
        if uzaklik <= en_iyi_uzaklik:
            en_iyi, en_iyi_uzaklik = kume, uzaklik
    return en_iyi


def _merkez(kume: Sequence[tuple[float, float, float]]) -> tuple[float, float]:
    return (
        statistics.mean(nokta[0] for nokta in kume),
        statistics.mean(nokta[1] for nokta in kume),
    )


def _rpy(poz: Poz) -> tuple[float, float, float]:
    """Kuaterniyondan roll-pitch-yaw. Yalnız yaw kullanılıyor."""
    x, y, z, w = poz.yonelim_quat
    return (
        math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y)),
        math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x)))),
        math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)),
    )
