"""Parça tarifinin okunmuş hâli — deliklerin kimliği, yeri, tipi.

Bu modül **üretimde bilinen** bilgiyi taşır: parçada hangi delikler vardır,
hangisi ne işe yarar, hangisine gidilir. Bilmediği şey deliğin o anki
durumudur (boş / dolu / hatalı) — onu görüntü söyler.

Bu ayrım projenin belkemiği (PROJE.md §4):

    model   → "burada 12 mm'lik bir vida deliği var, hedeftir"
    dedektör→ "şurada koyu bir leke var, çapı 11.8 mm"
    eşleştirici → "o leke bu delik"

Üç ayrı katman üç ayrı soruyu cevaplar; hiçbiri diğerinin işini yapmaz.

Modül common/ altındadır çünkü üç ayrı yerden okunur: simülasyon sahneyi
kurarken, eşleştirici modeli oturturken, görev katmanı hedefleri seçerken.
Tarif üretimi bu üç yerde ayrı ayrı yazılsaydı biri değişip diğerleri
unutulduğunda ölçüm sessizce anlamsızlaşırdı.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Optional

from common import ayarlar


class ParcaModeliHatasi(Exception):
    """Parça tarifi okunamadı ya da tutarsız."""


@dataclass(frozen=True)
class DelikModeli:
    """Modeldeki tek bir delik — parça çerçevesinde, parça nereye konursa aynı.

    ad: eşleştirme kimliği. Benzersizdir; log ve raporlarda bu ad geçer.
    tip: vida | pim | gecis — parça tarifinden gelir.
    hedef: kol bu deliğe gider mi. tipler[tip].hedef'ten çözülür, burada
        hazır durur ki karar tek yerde verilmiş olsun.
    satir/sutun: ızgaradan gelen delikler için doludur, ek delikler için None.

    Burada DURUM (bos/dolu) YOKTUR ve olmamalıdır: hangi deliğin dolu
    olduğu üretimde önceden bilinmez, görüntüden gelir.
    """

    ad: str
    satir: Optional[int]
    sutun: Optional[int]
    merkez_xy_parcada_m: tuple[float, float]
    cap_m: float
    tip: str
    hedef: bool


@dataclass(frozen=True)
class ParcaModeli:
    """Bir parça tipinin tam tarifi.

    yaw_araligi_rad: parçanın hattaki beklenen yönelim aralığı. Eşleştirici
        180° simetri belirsizliğini bununla kırar. None ise besleme yönü
        bilinmiyor demektir; eşleştirici o zaman belirsizliği raporlar.
    """

    ad: str
    delikler: tuple[DelikModeli, ...]
    govde_boyut_m: tuple[float, float, float]
    yaw_araligi_rad: Optional[tuple[float, float]]

    def delik(self, ad: str) -> DelikModeli:
        for delik in self.delikler:
            if delik.ad == ad:
                return delik
        raise ParcaModeliHatasi(f"modelde boyle bir delik yok: {ad}")

    def hedef_delikler(self) -> tuple[DelikModeli, ...]:
        """Kolun gitmesi ÖNGÖRÜLEN delikler — durum henüz hesaba katılmamıştır.

        Nihai hedef listesi bunun görüntüden gelen durumla kesişimidir
        (dolu delik hedef olsa da atlanır). O kesişim görev katmanının işi.
        """
        return tuple(delik for delik in self.delikler if delik.hedef)


def yukle(parca_cfg: dict[str, Any]) -> ParcaModeli:
    """Parça tarifi sözlüğünden modeli kurar ve tutarlılığını sınar."""
    varsayilan_tip = str(ayarlar.al(parca_cfg, "parca.delikler.varsayilan_tip"))
    tipler = ayarlar.al(parca_cfg, "parca.delikler.tipler")
    cap = float(ayarlar.al(parca_cfg, "parca.delikler.cap_m"))

    ozel_tipler = {
        (int(kayit["satir_sutun"][0]), int(kayit["satir_sutun"][1])): str(kayit["tip"])
        for kayit in ayarlar.varsa(parca_cfg, "parca.delikler.ozel_tipler", []) or []
    }

    delikler = [
        _delik_kur(
            ad=f"{ozel_tipler.get((satir, sutun), varsayilan_tip)}_{satir}_{sutun}",
            satir=satir,
            sutun=sutun,
            merkez=merkez,
            cap_m=cap,
            tip=ozel_tipler.get((satir, sutun), varsayilan_tip),
            tipler=tipler,
        )
        for satir, sutun, merkez in _izgara_merkezleri(parca_cfg)
    ]

    for kayit in ayarlar.varsa(parca_cfg, "parca.delikler.ek_delikler", []) or []:
        merkez = ayarlar.al(kayit, "merkez_parcada_m")
        delikler.append(
            _delik_kur(
                ad=str(ayarlar.al(kayit, "ad")),
                satir=None,
                sutun=None,
                merkez=(float(merkez[0]), float(merkez[1])),
                cap_m=float(ayarlar.varsa(kayit, "cap_m", cap)),
                tip=str(ayarlar.varsa(kayit, "tip", varsayilan_tip)),
                tipler=tipler,
            )
        )

    boyut = ayarlar.al(parca_cfg, "parca.govde.boyut_m")
    model = ParcaModeli(
        ad=str(ayarlar.al(parca_cfg, "parca.ad")),
        delikler=tuple(delikler),
        govde_boyut_m=(float(boyut[0]), float(boyut[1]), float(boyut[2])),
        yaw_araligi_rad=_yaw_araligi(parca_cfg),
    )
    _dogrula(model)
    return model


def _delik_kur(
    ad: str,
    satir: Optional[int],
    sutun: Optional[int],
    merkez: tuple[float, float],
    cap_m: float,
    tip: str,
    tipler: dict[str, Any],
) -> DelikModeli:
    if tip not in tipler:
        raise ParcaModeliHatasi(
            f"{ad}: tanimsiz delik tipi {tip!r}; "
            f"parca.delikler.tipler icinde yok ({sorted(tipler)})"
        )
    return DelikModeli(
        ad=ad,
        satir=satir,
        sutun=sutun,
        merkez_xy_parcada_m=(float(merkez[0]), float(merkez[1])),
        cap_m=cap_m,
        tip=tip,
        hedef=bool(ayarlar.al(tipler[tip], "hedef")),
    )


def _izgara_merkezleri(parca_cfg: dict[str, Any]) -> list[tuple[int, int, tuple[float, float]]]:
    """Izgaradaki delik merkezleri, plakanın ortasına göre simetrik.

    Izgara bir ÜRETİCİDİR, tek yol değil: çıktısı kimlikli açık bir listedir.
    Operatörün parça tanıttığı öğretme modu ileride doğrudan açık liste
    üretecek; o gün ızgara bloğu olmayan bir tarif de aynı yoldan geçmeli.
    """
    if ayarlar.varsa(parca_cfg, "parca.delikler.izgara") is None:
        return []

    satir_sayisi = int(ayarlar.al(parca_cfg, "parca.delikler.izgara.satir"))
    sutun_sayisi = int(ayarlar.al(parca_cfg, "parca.delikler.izgara.sutun"))
    satir_araligi = float(ayarlar.al(parca_cfg, "parca.delikler.izgara.satir_araligi_m"))
    sutun_araligi = float(ayarlar.al(parca_cfg, "parca.delikler.izgara.sutun_araligi_m"))

    # Izgara x yönünde sütunlara, y yönünde satırlara açılır.
    x_baslangic = -(sutun_sayisi - 1) * sutun_araligi / 2.0
    y_baslangic = -(satir_sayisi - 1) * satir_araligi / 2.0

    return [
        (
            satir,
            sutun,
            (x_baslangic + sutun * sutun_araligi, y_baslangic + satir * satir_araligi),
        )
        for satir in range(satir_sayisi)
        for sutun in range(sutun_sayisi)
    ]


def _yaw_araligi(parca_cfg: dict[str, Any]) -> Optional[tuple[float, float]]:
    aralik = ayarlar.varsa(parca_cfg, "parca.yonelim_onceli.yaw_araligi_rad")
    if aralik is None:
        return None
    alt, ust = float(aralik[0]), float(aralik[1])
    if alt > ust:
        raise ParcaModeliHatasi(
            f"yonelim onceli ters: alt {alt} > ust {ust}"
        )
    return (alt, ust)


def _dogrula(model: ParcaModeli) -> None:
    """Tarif hataları erken ve okunur biçimde söylenir.

    Üçü de sessiz saatler kaybettirdiği için burada:

      1. **Delik plakaya sığıyor mu** — taşan delik simülasyonda havada duran
         bir silindir olur, dedektör onu bulmaya çalışırken vakit gider.
      2. **Ad benzersiz mi** — ad eşleştirme kimliğidir; iki delik aynı adı
         taşırsa kimlik ataması sessizce yanlış olur.
      3. **En az iki delik var mı** — tek delikten yönelim çözülemez;
         eşleştirici çalışamaz. Erken söylenir.
    """
    if not model.delikler:
        raise ParcaModeliHatasi(f"{model.ad}: modelde hic delik yok")

    yari_x = model.govde_boyut_m[0] / 2.0
    yari_y = model.govde_boyut_m[1] / 2.0

    gorulen: set[str] = set()
    for delik in model.delikler:
        x, y = delik.merkez_xy_parcada_m
        yaricap = delik.cap_m / 2.0
        if abs(x) + yaricap > yari_x or abs(y) + yaricap > yari_y:
            raise ParcaModeliHatasi(
                f"delik plakaya sigmiyor: {delik.ad} merkez ({x:.3f}, {y:.3f}) m, "
                f"yaricap {yaricap:.3f} m, plaka "
                f"{model.govde_boyut_m[0]:.3f}x{model.govde_boyut_m[1]:.3f} m"
            )
        if delik.ad in gorulen:
            raise ParcaModeliHatasi(f"delik adi iki kez kullanilmis: {delik.ad}")
        gorulen.add(delik.ad)
