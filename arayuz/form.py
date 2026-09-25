"""Öğretme formunun SAF hâli: metin kutularından `Beyan`a — Qt tanımaz.

`yetenek/ozet.py` ile `app/ekran.py` arasındaki ayrımın aynısı. Sınanan şey
pencerenin çizimi değil KARARIDIR: hangi alan eksik, hangi sayı geçersiz,
beyan kurulabildi mi. Bu dosya import edildiğinde PySide6 yüklü olmak zorunda
değildir, dolayısıyla testleri pencere açmadan koşar
(`tests/test_panel.py`'nin kalıbı).

BİRİM: EKRANDA MİLİMETRE VE DERECE, ÇEKİRDEKTE METRE VE RADYAN.

docs/CODING_RULES.md "birimler metre ve radyan" der ve bu KOD ile AYAR için geçerlidir;
burası sunum katmanıdır ve çevirinin yapılacağı tek yer burasıdır. Sebebi
uygulamaya dair: operatör kumpasa bakıyor ve kumpas **12.0 mm** yazıyor.
Ondan "0.012" yazmasını istemek, §2 madde 8'in "programcılık bilmeyen
operatör" şartına konan gereksiz bir engeldir — ve ondalık kayması 10 kat
hatadır.

Çap için çapraz kontrol (`azami_cap_farki_mm`) bunu baştan beri yakalıyordu;
PLAKA BOYU için bir kontrol YOKTU ve bu dosya 2026-09-09'dan beri şunu
yazıyordu: *"0.12 yerine 12 yazılırsa dedektör alan süzgecini geçemez ve
öğretme 'plaka bulunamadı' der; sebebi operatöre hiç anlatılmaz."*

O boşluk Faz 18 PR 5'te kapandı: `yetenek/ogretme.boyut_capraz_kontrol`
beyanı karede bulunan en büyük konturla karşılaştırıyor ve önizleme ekranı
ondalık kaymasını ADIYLA söylüyor. Kontrol burada DEĞİL çekirdekte, çünkü
karşılaştırılan şey formun metni değil ölçülen bir kontur; bu dosya hâlâ
yalnız "metin sayıya çevrilebiliyor mu" sorusuna bakar.

VARSAYILAN DEĞER YOK — bilerek. Komut satırında `--dolu-cikinti` 0.002 ile
geliyor. Ölçülmesi gereken bir sayıyı hazır yazmak, operatörün ona bakmadan
geçmesini davet eder ve yanlış çıkıntı dolu deliklerin konumunu SESSİZCE
kaydırır (ışın vida başının üst düzlemiyle kesilir —
vision/plaka_dedektoru.py). Boş alan hata verir, hazır sayı vermez.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Mapping, Optional

from yetenek import ogretme as cekirdek

# Alan anahtarları — ekran, hata sözlüğü ve testler aynı sabiti kullanır.
AD = "ad"
BOY_X = "boy_x"
BOY_Y = "boy_y"
BOY_Z = "boy_z"
CAP = "cap"
DERINLIK = "derinlik"
DOLU_CIKINTI = "dolu_cikinti"
YAW_ALT = "yaw_alt"
YAW_UST = "yaw_ust"

# Parça adı doğrudan dosya yoluna giriyor (`yetenek/ogretme.cikti_yolu`).
# Nokta ve eğik çizgi dışarıda: "../../cell" diye bir ad hücre ayarının
# üstüne yazardı.
#
# KALIP ÇEKİRDEKTEN GELİYOR, burada KOPYASI TUTULMUYOR (Faz 18 PR 6e).
# İki kopya ayrışsaydı bir ad formda geçerli, komut satırında geçersiz
# olurdu. Buradaki kontrol yine de duruyor: form hatayı ALANIN YANINDA
# göstermek zorunda, istisna yakalamak o mesajı üretmez.
_AD_KALIBI = cekirdek.AD_KALIBI


@dataclass(frozen=True)
class Alan:
    """Formdaki bir giriş kutusu.

    birim: ekranda görünen ve girilen birim.
    carpan: girilen sayı bununla çarpılınca çekirdeğin birimine döner.
    """

    anahtar: str
    etiket: str
    birim: str
    carpan: float
    pozitif: bool = True


# Sıra ekranda görünen sıradır: önce plakanın kendisi, sonra delik, sonra
# besleme yönü.
OLCU_ALANLARI: tuple[Alan, ...] = (
    Alan(BOY_X, "Plaka boyu X", "mm", 0.001),
    Alan(BOY_Y, "Plaka boyu Y", "mm", 0.001),
    Alan(BOY_Z, "Plaka kalınlığı", "mm", 0.001),
    Alan(CAP, "Delik çapı", "mm", 0.001),
    Alan(DERINLIK, "Delik derinliği", "mm", 0.001),
    Alan(DOLU_CIKINTI, "Vida başı çıkıntısı", "mm", 0.001),
)

YAW_ALANLARI: tuple[Alan, ...] = (
    Alan(YAW_ALT, "Besleme yönü alt", "derece", math.pi / 180.0, pozitif=False),
    Alan(YAW_UST, "Besleme yönü üst", "derece", math.pi / 180.0, pozitif=False),
)

HATA_BOS = "boş bırakılamaz"
HATA_SAYI_DEGIL = "sayı değil"
HATA_POZITIF = "sıfırdan büyük olmalı"
HATA_AD_BICIMI = "yalnız harf, rakam, _ ve - kullanılabilir"
HATA_YAW_SIRASI = "alt sınır üst sınırdan küçük olmalı"


def beyani_kur(
    metinler: Mapping[str, str],
    tipler: Mapping[str, Mapping[str, Any]],
    varsayilan_tip: str,
    yaw_biliniyor: bool,
) -> tuple[Optional[cekirdek.Beyan], dict[str, str]]:
    """Form metinlerini `Beyan`a çevirir; olmuyorsa alan başına hata döner.

    Hatalar alan anahtarıyla eşlenir ki pencere KUTUYU işaretleyebilsin —
    tek satırlık genel bir "geçersiz giriş" mesajı, altı alanlı bir formda
    operatörü hangi kutuya bakacağını bilmeden bırakır.

    Beyan kurulamadıysa `None` döner ve ölçüm HİÇ başlamaz: kol yedi saniye
    boyunca gezip sonunda "boyut yanlış" demez.
    """
    hatalar: dict[str, str] = {}

    ad = str(metinler.get(AD, "")).strip()
    if not ad:
        hatalar[AD] = HATA_BOS
    elif not _AD_KALIBI.match(ad):
        hatalar[AD] = HATA_AD_BICIMI

    degerler: dict[str, float] = {}
    alanlar = list(OLCU_ALANLARI) + (list(YAW_ALANLARI) if yaw_biliniyor else [])
    for alan in alanlar:
        deger, hata = _sayi_oku(metinler.get(alan.anahtar, ""), alan)
        if hata:
            hatalar[alan.anahtar] = hata
        else:
            degerler[alan.anahtar] = deger

    if yaw_biliniyor and YAW_ALT in degerler and YAW_UST in degerler:
        if degerler[YAW_ALT] >= degerler[YAW_UST]:
            hatalar[YAW_ALT] = HATA_YAW_SIRASI

    if hatalar:
        return None, hatalar

    yaw = (
        (degerler[YAW_ALT], degerler[YAW_UST])
        if yaw_biliniyor
        else None
    )
    beyan = cekirdek.Beyan(
        ad=ad,
        boyut_m=(degerler[BOY_X], degerler[BOY_Y], degerler[BOY_Z]),
        cap_m=degerler[CAP],
        derinlik_m=degerler[DERINLIK],
        dolu_cikinti_m=degerler[DOLU_CIKINTI],
        varsayilan_tip=varsayilan_tip,
        yaw_araligi_rad=yaw,
        tip_atamalari={},
        tipler={ad_: dict(alanlar_) for ad_, alanlar_ in tipler.items()},
    )
    return beyan, {}


def tipleri_ata(
    beyan: cekirdek.Beyan, secimler: Mapping[str, str]
) -> cekirdek.Beyan:
    """Onay ekranında seçilen delik tiplerini beyana işler.

    Tip ÖLÇÜLMEZ, BEYAN EDİLİR: kamera pim deliği ile vida deliğini
    ayıramaz. Bu yüzden seçim ölçümden SONRA, delik adları belli olunca
    yapılır — komut satırında `--tip delik_0=pim` ile önceden bilinmesi
    gerekiyordu, yani operatörün delik adlarını tahmin etmesi.
    """
    import dataclasses

    gecerli = {ad: tip for ad, tip in secimler.items() if tip in beyan.tipler}
    return dataclasses.replace(beyan, tip_atamalari=gecerli)


def _sayi_oku(metin: str, alan: Alan) -> tuple[float, str]:
    ham = str(metin).strip().replace(",", ".")
    if not ham:
        return 0.0, HATA_BOS
    try:
        deger = float(ham)
    except ValueError:
        return 0.0, HATA_SAYI_DEGIL
    if not math.isfinite(deger):
        return 0.0, HATA_SAYI_DEGIL
    if alan.pozitif and deger <= 0.0:
        return 0.0, HATA_POZITIF
    return deger * alan.carpan, ""
