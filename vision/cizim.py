"""Kare üzerine tespit çizimi — operatör "sistem ne görüyor" sorusunu sorar.

Modül **saf**tır: dizi alır, çizilmiş yeni dizi döndürür. `cv2.imshow`
çağırmaz, pencere açmaz, tuş beklemez. Böylece simülatör açılmadan test
edilebilir ve aynı çizim hem canlı pencerede hem PNG'ye kaydederken kullanılır.

`vision/` altında durmasının sebebi girdisinin bu katmanın veri tipleri
olması: kare, `IcParametreler`, kamera pozu ve dünya koordinatları.
Dünya→piksel dönüşümü `projeksiyon.piksele_dusur` ile yapılır — o
fonksiyonun docstring'i zaten bu kullanımı öngörüyor.

**Katman yönü:** burası yetenek katmanını TANIMAZ. Çizilecek şeyler sade
`Isaret` nesneleri olarak gelir, panel satırları da (etiket, değer) çiftleri
olarak. Çeviriyi uygulama katmanı yapar. Ters yönde bir bağımlılık
(vision → yetenek) katman şemasını bozardı (PROJE.md §4).
"""

from __future__ import annotations

import logging
from dataclasses import dataclass
from typing import Any, Optional, Sequence

import cv2
import numpy as np

from common import ayarlar
from driver.base import Poz
from driver.camera import IcParametreler
from vision import projeksiyon

_kayitci = logging.getLogger(__name__)

# İşaret sınıfları. Renkleri ayar dosyasından gelir; burada yalnız ad vardır.
SINIF_HEDEF = "hedef"
SINIF_ATLANAN = "atlanan"
SINIF_EKSIK = "eksik"
SINIF_ESLESMEYEN = "eslesmeyen"
# Kalite denetimi sınıfları (Faz 20). Üç renk üç cevaptır: sağlam, kusurlu,
# emin değilim. "Yok" (açılmamış delik) çarpıyla çizilir: oraya baktık ve
# delik GÖRMEDİK.
SINIF_KALITE_TAMAM = "kalite_tamam"
SINIF_KALITE_KUSUR = "kalite_kusur"
SINIF_KALITE_BELIRSIZ = "kalite_belirsiz"
SINIF_KALITE_YOK = "kalite_yok"
# Önizleme sınıfları (Faz 18 PR 4): operatör ölçümden ÖNCE kameranın ne
# gördüğüne bakar. Çevrim ekranındaki sınıflar orada anlamsızdır — daha
# ortada bir model, bir hedef ya da bir atlama sebebi yoktur.
SINIF_PLAKA = "plaka"
SINIF_ADAY = "aday"


@dataclass(frozen=True)
class Isaret:
    """Kare üzerine çizilecek tek bir işaret.

    konum_dunyada: dünya çerçevesinde 3B nokta. Piksele burada çevrilir —
        çağıran taraf piksel hesabı yapmaz (PROJE.md §4: üst katman görüntüyü
        hiç görmez, koordinatla iş yapar).
    etiket: deliğin kimliği; atlananlarda sebebi de içerir.
    sinif: hangi renkle çizileceğini belirler.
    no: verilirse işaret YAZILI ETİKET yerine deliğin yanında küçük NUMARALI
        bir rozetle çizilir (kalite denetimi ekranı). Sebep ölçülü: komşu
        deliklerin etiketleri (~80 px) delik aralığından (~96 px) uzundu,
        sıralı çizim bile birbirinin üstüne biniyordu. Rozet 20 px; numara
        ekrandaki delik tablosunda aynı satırı gösterir, yani ad tabloda
        okunur, kadrajda yalnız işaret ve numara durur. `None` (varsayılan)
        eski davranıştır — diğer ekranlar etkilenmez.
    """

    konum_dunyada: tuple[float, float, float]
    etiket: str
    sinif: str
    no: Optional[int] = None


@dataclass(frozen=True)
class Cokgen:
    """Kare üzerine çizilecek kapalı çokgen — plaka konturu gibi.

    `Isaret` tek bir noktadır ve bir şeyin NEREDE olduğunu söyler; çokgen
    bir şeyin NE BİÇİMDE durduğunu söyler. Plaka için ayrım önemli: dört
    köşe ayrı ayrı dünyaya düşürüldüğü için çizilen dörtgen perspektifi de
    taşır, yani operatör plakanın çarpık durduğunu ya da bir köşesinin
    kadrajdan taştığını GÖREBİLİR. Merkez ve açıdan yeniden kurulan
    kusursuz bir dikdörtgen bu bilgiyi kaybederdi.
    """

    noktalar_dunyada: tuple[tuple[float, float, float], ...]
    etiket: str
    sinif: str


def isaretleri_ciz(
    kare_renk: np.ndarray,
    ic_parametreler: IcParametreler,
    kamera_pozu_dunyada: Poz,
    isaretler: Sequence[Isaret],
    cizim_cfg: dict[str, Any],
    cokgenler: Sequence[Cokgen] = (),
) -> np.ndarray:
    """İşaretleri karenin bir KOPYASI üzerine çizer.

    Kaynak kare değiştirilmez: aynı kare hem çizim hem ölçüm için
    kullanılabilsin diye. Yerinde çizmek, sonradan o kareyi işleyen bir
    dedektörün kendi çizgilerini tespit etmesine yol açardı.

    Kameranın arkasına düşen nokta çizilemez ve bu HATA DEĞİLDİR: kol
    hareket hâlindeyken bir delik kadrajın dışında kalabilir. O işaret
    atlanır, ekran çizilmeye devam eder.
    """
    tuval = kare_renk.copy()
    yaricap = int(ayarlar.al(cizim_cfg, "isaret.yaricap_px"))
    kalinlik = int(ayarlar.al(cizim_cfg, "isaret.kalinlik"))
    kayma = ayarlar.al(cizim_cfg, "isaret.etiket_kaymasi_px")
    # Yerleşmiş etiket kutuları; yenisi çakışırsa aşağı kaydırılır.
    yerlesmis: list[tuple[int, int, int, int]] = []

    # Çokgenler ÖNCE çizilir: plaka konturu bir çerçevedir, işaretler onun
    # içinde durur. Sonra çizilseydi kontur çizgisi delik dairelerinin
    # üstünden geçerdi.
    for cokgen in cokgenler:
        _cokgen_ciz(
            tuval, ic_parametreler, kamera_pozu_dunyada, cokgen,
            _renk(cizim_cfg, cokgen.sinif), kalinlik, cizim_cfg, yerlesmis, kayma,
        )

    for isaret in isaretler:
        try:
            piksel = projeksiyon.piksele_dusur(
                ic_parametreler, kamera_pozu_dunyada, isaret.konum_dunyada
            )
        except projeksiyon.ProjeksiyonHatasi:
            _kayitci.debug("isaret kadraj disinda: %s", isaret.etiket)
            continue

        merkez = (int(round(piksel[0])), int(round(piksel[1])))
        renk = _renk(cizim_cfg, isaret.sinif)

        if isaret.sinif in (SINIF_EKSIK, SINIF_KALITE_YOK):
            # Modelde var, görüntüde yok: dolu daire yanıltıcı olurdu —
            # oraya bakıp bir şey GÖRMEDİĞİMİZİ göstermek gerekiyor.
            _carpi_ciz(tuval, merkez, yaricap, renk, kalinlik)
        else:
            cv2.circle(tuval, merkez, yaricap, renk, kalinlik, lineType=cv2.LINE_AA)

        if isaret.no is not None:
            _numara_ciz(tuval, merkez, isaret.no, renk, yaricap, cizim_cfg)
            continue
        _etiket_ciz(
            tuval,
            isaret.etiket,
            (merkez[0] + int(kayma[0]), merkez[1] + int(kayma[1])),
            renk,
            cizim_cfg,
            yerlesmis,
        )

    return tuval


def _numara_ciz(
    tuval: np.ndarray,
    merkez: tuple[int, int],
    no: int,
    renk: tuple[int, int, int],
    halka_yaricapi: int,
    cizim_cfg: dict[str, Any],
) -> None:
    """Halkanın sağ üstüne, işaretin renginde dolu, numaralı küçük bir rozet.

    Rozetin yazı rengi zemine göre seçilir: sarı gibi açık bir zeminde beyaz
    rakam okunmaz (sarı/beyaz ~1.6:1), koyu rakam okunur. Karar zeminin
    parlaklığından (BT.601) verilir, renk adından değil; ayardaki renk
    değişirse rakam kendiliğinden uyar.
    """
    r = int(ayarlar.al(cizim_cfg, "isaret.numara_yaricap_px"))
    kayma = ayarlar.al(cizim_cfg, "isaret.numara_kaymasi_px")
    olcek = float(ayarlar.al(cizim_cfg, "isaret.numara_yazi_olcegi"))
    kalinlik = int(ayarlar.al(cizim_cfg, "isaret.numara_yazi_kalinligi"))
    ortada = (merkez[0] + int(kayma[0]), merkez[1] + int(kayma[1]))

    cv2.circle(tuval, ortada, r, renk, -1, lineType=cv2.LINE_AA)
    cv2.circle(tuval, ortada, r, _renk(cizim_cfg, "numara_cerceve"), 1, lineType=cv2.LINE_AA)

    parlaklik = 0.114 * renk[0] + 0.587 * renk[1] + 0.299 * renk[2]
    yazi_rengi = _renk(cizim_cfg, "numara_koyu" if parlaklik > 150 else "numara_acik")
    metin = str(int(no))
    (genislik, yukseklik), taban = cv2.getTextSize(
        metin, cv2.FONT_HERSHEY_SIMPLEX, olcek, kalinlik
    )
    cv2.putText(
        tuval, metin,
        (ortada[0] - genislik // 2, ortada[1] + yukseklik // 2),
        cv2.FONT_HERSHEY_SIMPLEX, olcek, yazi_rengi, kalinlik, cv2.LINE_AA,
    )


def _etiket_ciz(
    tuval: np.ndarray,
    metin: str,
    baslangic: tuple[int, int],
    renk: tuple[int, int, int],
    cizim_cfg: dict[str, Any],
    yerlesmis: list[tuple[int, int, int, int]],
) -> None:
    """Etiketi okunur biçimde yazar: kontrast şeridi üstüne, çakışmadan.

    İki sorun da gerçek koşuda ölçüldü. Delik aralığı 70 mm, ekranda ~90
    piksel; etiket ise ~80 piksel — komşu iki deliğin etiketi neredeyse
    tamamen üst üste biniyor ve ikisi de okunmuyordu. Metnin doğrudan
    görüntünün üstüne yazılması ayrı bir sorundu: plaka açık gri, delikler
    koyu, ikisinin sınırında hiçbir renk okunmuyor.

    Çözüm: metnin arkasına koyu bir şerit, ve yerleşmiş etiketlerle çakışan
    yeni etiketi satır satır aşağı kaydırmak. Operatör ekranında okunmayan
    bir etiket, olmayan etikettir.
    """
    olcek = float(ayarlar.al(cizim_cfg, "yazi.olcek"))
    kalinlik = int(ayarlar.al(cizim_cfg, "yazi.kalinlik"))
    satir_h = int(ayarlar.al(cizim_cfg, "yazi.satir_yuksekligi_px"))
    dolgu = int(ayarlar.al(cizim_cfg, "isaret.etiket_dolgusu_px"))

    (genislik, yukseklik), taban = cv2.getTextSize(
        metin, cv2.FONT_HERSHEY_SIMPLEX, olcek, kalinlik
    )
    x, y = baslangic

    # Çakışan etiketi aşağı kaydır. Sınırlı deneme: hepsi çakışıyorsa
    # sonuncusu olduğu yere çizilir — etiketi hiç çizmemektense üst üste
    # binmesi yeğdir, operatör en azından bir şey olduğunu görür.
    for _ in range(len(yerlesmis) + 1):
        kutu = (x - dolgu, y - yukseklik - dolgu, x + genislik + dolgu, y + taban + dolgu)
        if not any(_cakisiyor(kutu, oteki) for oteki in yerlesmis):
            break
        y += satir_h

    kutu = (x - dolgu, y - yukseklik - dolgu, x + genislik + dolgu, y + taban + dolgu)
    yerlesmis.append(kutu)

    _seritli_yaz(tuval, metin, (x, y), kutu, renk, cizim_cfg, olcek, kalinlik)


def _seritli_yaz(
    tuval: np.ndarray,
    metin: str,
    baslangic: tuple[int, int],
    kutu: tuple[int, int, int, int],
    renk: tuple[int, int, int],
    cizim_cfg: dict[str, Any],
    olcek: float,
    kalinlik: int,
) -> None:
    """Metni koyu bir şeridin üstüne yazar; şerit kadraj dışına taşmaz."""
    y_boy, x_boy = tuval.shape[:2]
    x1, y1 = max(0, kutu[0]), max(0, kutu[1])
    x2, y2 = min(x_boy, kutu[2]), min(y_boy, kutu[3])
    if x2 <= x1 or y2 <= y1:
        return

    saydamlik = float(ayarlar.al(cizim_cfg, "isaret.etiket_serit_saydamligi"))
    serit = np.full_like(
        tuval[y1:y2, x1:x2],
        np.array(_renk(cizim_cfg, "arka_plan"), dtype=np.uint8),
    )
    tuval[y1:y2, x1:x2] = cv2.addWeighted(
        tuval[y1:y2, x1:x2], 1.0 - saydamlik, serit, saydamlik, 0.0
    )
    cv2.putText(
        tuval, metin, baslangic, cv2.FONT_HERSHEY_SIMPLEX,
        olcek, renk, kalinlik, lineType=cv2.LINE_AA,
    )


def _cakisiyor(a: tuple[int, int, int, int], b: tuple[int, int, int, int]) -> bool:
    return not (a[2] <= b[0] or b[2] <= a[0] or a[3] <= b[1] or b[3] <= a[1])


def gereken_yukseklik(
    satirlar: Sequence[tuple[str, str]], cizim_cfg: dict[str, Any], baslik: str = ""
) -> int:
    """Bütün satırların sığacağı panel yüksekliği.

    panel_ciz() ile AYNI yerleşimi sayar; ikisi ayrışırsa panel ya boşuna
    büyür ya satır gizler. Çağıran bunu görüntü yüksekliğiyle birlikte
    max()'a sokar (app/panel.py).
    """
    bosluk = int(ayarlar.al(cizim_cfg, "yazi.kenar_boslugu_px"))
    satir_h = int(ayarlar.al(cizim_cfg, "yazi.satir_yuksekligi_px"))
    y = bosluk + satir_h
    if baslik:
        y += int(satir_h * 1.6)
    for etiket, deger in satirlar:
        y += satir_h // 2 if (not etiket and not deger) else satir_h
    return y + bosluk


def panel_ciz(
    yukseklik_px: int,
    satirlar: Sequence[tuple[str, str]],
    cizim_cfg: dict[str, Any],
    baslik: str = "",
) -> np.ndarray:
    """Sayı panelini ayrı bir tuval olarak çizer.

    Satırlar (etiket, değer) çiftidir; hangi sayının ne anlama geldiğini
    uygulama katmanı bilir. Boş değerli satır ayırıcı olarak kullanılır.

    Değeri boş bırakılan ve etiketi ile başlayan satır uyarı sayılır ve
    uyarı renginde çizilir — operatörün gözünün ilk gideceği yer orası olsun.
    """
    genislik_px = int(ayarlar.al(cizim_cfg, "panel_genisligi_px"))
    bosluk = int(ayarlar.al(cizim_cfg, "yazi.kenar_boslugu_px"))
    satir_h = int(ayarlar.al(cizim_cfg, "yazi.satir_yuksekligi_px"))
    olcek = float(ayarlar.al(cizim_cfg, "yazi.olcek"))
    kalinlik = int(ayarlar.al(cizim_cfg, "yazi.kalinlik"))

    tuval = np.full(
        (yukseklik_px, genislik_px, 3),
        np.array(_renk(cizim_cfg, "arka_plan"), dtype=np.uint8),
        dtype=np.uint8,
    )

    y = bosluk + satir_h
    if baslik:
        cv2.putText(
            tuval, baslik, (bosluk, y), cv2.FONT_HERSHEY_SIMPLEX,
            olcek * 1.15, _renk(cizim_cfg, "baslik"), kalinlik + 1, lineType=cv2.LINE_AA,
        )
        y += int(satir_h * 1.6)

    for sira, (etiket, deger) in enumerate(satirlar):
        if y > yukseklik_px - bosluk:
            # PANEL DOLDU. Eskiden kalan satırlar SESSİZCE düşerdi ve bu,
            # gizlenecek ilk şeyin uyarılar olması demekti: uyarılar
            # listenin SONUNDA duruyor (app/ekran.py panel_satirlari).
            # Operatörün görmesi en gerekli satır, görünmeyen ilk satırdı.
            # Çağıran taraf gereken_yukseklik() ile paneli büyütebilir;
            # büyütemiyorsa kaybın kendisi yazılır.
            cv2.putText(
                tuval, f"+{len(satirlar) - sira} satir gizlendi",
                (bosluk, yukseklik_px - bosluk), cv2.FONT_HERSHEY_SIMPLEX,
                olcek, _renk(cizim_cfg, "uyari"), kalinlik, lineType=cv2.LINE_AA,
            )
            break
        if not etiket and not deger:
            y += satir_h // 2
            continue

        uyari = etiket.startswith("!")
        renk = _renk(cizim_cfg, "uyari" if uyari else "yazi")
        cv2.putText(
            tuval, etiket.lstrip("!"), (bosluk, y), cv2.FONT_HERSHEY_SIMPLEX,
            olcek, renk, kalinlik, lineType=cv2.LINE_AA,
        )
        if deger:
            (metin_g, _), _ = cv2.getTextSize(
                deger, cv2.FONT_HERSHEY_SIMPLEX, olcek, kalinlik
            )
            cv2.putText(
                tuval, deger, (genislik_px - bosluk - metin_g, y),
                cv2.FONT_HERSHEY_SIMPLEX, olcek, renk, kalinlik, lineType=cv2.LINE_AA,
            )
        y += satir_h

    return tuval


def yan_yana(sol: np.ndarray, sag: np.ndarray) -> np.ndarray:
    """İki tuvali birleştirir; yükseklikleri farklıysa kısa olan altta doldurulur."""
    yukseklik = max(sol.shape[0], sag.shape[0])
    return np.hstack([_yukseklige_getir(sol, yukseklik), _yukseklige_getir(sag, yukseklik)])


def _yukseklige_getir(tuval: np.ndarray, yukseklik: int) -> np.ndarray:
    if tuval.shape[0] == yukseklik:
        return tuval
    dolgu = np.zeros((yukseklik - tuval.shape[0], tuval.shape[1], 3), dtype=tuval.dtype)
    return np.vstack([tuval, dolgu])


def _cokgen_ciz(
    tuval: np.ndarray,
    ic_parametreler: IcParametreler,
    kamera_pozu_dunyada: Poz,
    cokgen: Cokgen,
    renk,
    kalinlik: int,
    cizim_cfg: dict[str, Any],
    yerlesmis: list,
    kayma,
) -> None:
    """Çokgeni kapalı olarak çizer; bir köşesi bile düşerse HİÇ çizmez.

    İşaretlerde kadraj dışına düşen nokta sessizce atlanır ve bu doğrudur:
    eksik bir işaret yalnız kendini kaybeder. Çokgende aynı şeyi yapmak
    YANLIŞ olurdu — üç köşeden kurulan bir dörtgen, plakanın gerçekte
    olmadığı bir biçimde durduğunu söyler. Eksik bilgiyi göstermemek,
    yanlış bilgi göstermekten iyidir.
    """
    noktalar = []
    for nokta in cokgen.noktalar_dunyada:
        try:
            piksel = projeksiyon.piksele_dusur(
                ic_parametreler, kamera_pozu_dunyada, nokta
            )
        except projeksiyon.ProjeksiyonHatasi:
            _kayitci.debug("cokgen kadraj disinda: %s", cokgen.etiket)
            return
        noktalar.append((int(round(piksel[0])), int(round(piksel[1]))))

    if len(noktalar) < 2:
        return

    cv2.polylines(
        tuval, [np.array(noktalar, dtype=np.int32)], True, renk, kalinlik,
        lineType=cv2.LINE_AA,
    )
    if cokgen.etiket:
        # Etiket en ÜST köşeye yazılır: plaka konturunun içi deliklerle
        # dolu, dışarı taşan bir etiket okunaklı kalır.
        koseye = min(noktalar, key=lambda n: n[1])
        _etiket_ciz(
            tuval, cokgen.etiket,
            (koseye[0] + int(kayma[0]), koseye[1] - int(kayma[1])),
            renk, cizim_cfg, yerlesmis,
        )


def _carpi_ciz(
    tuval: np.ndarray, merkez: tuple[int, int], yaricap: int, renk, kalinlik: int
) -> None:
    x, y = merkez
    cv2.line(tuval, (x - yaricap, y - yaricap), (x + yaricap, y + yaricap), renk,
             kalinlik, lineType=cv2.LINE_AA)
    cv2.line(tuval, (x - yaricap, y + yaricap), (x + yaricap, y - yaricap), renk,
             kalinlik, lineType=cv2.LINE_AA)


def _renk(cizim_cfg: dict[str, Any], ad: str) -> tuple[int, int, int]:
    """Ayardaki BGR üçlüsü. Renkler koda gömülmez (PROJE.md §4)."""
    deger = ayarlar.al(cizim_cfg, f"renkler.{ad}")
    return (int(deger[0]), int(deger[1]), int(deger[2]))
