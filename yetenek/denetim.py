"""Denetim: kameradan bir kare alıp parçanın kalite hükmünü üretir.

Kol bu yolda HAREKET ETTİRİLMEZ. Kamera kolun ucundaysa kol oturumun başında
bir kez tarama pozuna götürülür (çağıran yapar) ve denetim boyunca orada
durur; parçalar kameranın önüne gelir. Gerçek hücrede kamera sabitse bu yol
aynen kalır. Böylece "denetim modu" için ayrı bir kamera kodu yazılmıyor.

`DenetimPaketi` TURŞULANABİLİRDİR ve öyle kalmak zorundadır: ekran süreci bunu
çocuk süreçten kuyrukla alır (arayuz/olcum_sureci.py'deki gerekçe). Alanlar
yalnız ndarray, str, float, int ve bunların demetleridir.
"""

from __future__ import annotations

import logging
import time
from dataclasses import dataclass
from typing import Any, Mapping, Optional

from common import log as loglama
from common.parca_modeli import ParcaModeli
from vision import eslestirici
from vision.detector import TIP_DELIK, Detector
from yetenek import kalite
from yetenek.hedefler import delik_pozu

_kayitci = logging.getLogger(__name__)

@dataclass(frozen=True)
class BulguSatiri:
    """Bir deliğin ekranda gösterilecek bulgusu — yalnız sade türler."""

    ad: str
    tip: str
    bulgu: str
    sapma_mm: Optional[float]
    cap_mm: Optional[float]
    aciklama: str


@dataclass(frozen=True)
class DenetimPaketi:
    """Bir parçanın denetim sonucu.

    kare_cizilmis_bgr: delikleri renkli işaretlenmiş kare (H, W, 3) uint8 BGR.
    hukum: kalite.HUKUM_* değerlerinden biri.
    sebep: hüküm TEKRAR_BAK ise nedeni (kalite.SEBEP_*), yoksa "tamam".
    doygunluk_orani: plakanın ne kadarı beyaza dayanmış (0..1).
    sure_s: kareyi alıp hükmü vermenin toplam süresi, saniye. Küçük iyi.
    """

    kare_cizilmis_bgr: Any
    hukum: str
    sebep: str
    ozet: str
    bulgular: tuple[BulguSatiri, ...]
    doygunluk_orani: float
    sure_s: float


@dataclass(frozen=True)
class IsaretVerisi:
    """Bir deliğin kare üzerine işaretlenmesi için gereken bilgi (dünya çerçevesinde).

    Çizimi YAPMAZ: `yetenek/` cv2 görmez (tests/test_mimari.py). Çizimi
    çağıran yapar (arayuz/denetim_sureci.py).
    """

    konum_dunyada: tuple[float, float, float]
    etiket: str
    bulgu: str


@dataclass(frozen=True)
class DenetimSonucu:
    """`denetle()`nin çıktısı: paket + çizime yetecek ham girdiler."""

    paket: DenetimPaketi
    kare_renk: Any
    ic_parametreler: Any
    kamera_pozu_dunyada: Any
    isaretler: tuple[IsaretVerisi, ...]


class Denetci:
    """Bir hücrenin kamerasıyla parça denetler. Durumu yalnız dedektör ve modeldir."""

    def __init__(
        self,
        kamera,
        dedektor: Detector,
        model: ParcaModeli,
        vision_cfg: Mapping[str, Any],
        hucre_cfg: Mapping[str, Any],
    ) -> None:
        self._kamera = kamera
        self._dedektor = dedektor
        self._model = model
        self._vision_cfg = dict(vision_cfg)
        self._hucre_cfg = dict(hucre_cfg)

    def denetle(self) -> DenetimSonucu:
        baslangic = time.monotonic()
        kare = self._kamera.kare_al()
        ic = self._kamera.ic_parametreler()
        kamera_pozu = self._kamera.poz_al_dunyada()

        tespitler, tani = self._dedektor.bul_ve_tani(kare, ic, kamera_pozu)
        delikler = [t for t in tespitler if t.tip == TIP_DELIK]
        oturtma = eslestirici.oturt(delikler, self._model, self._vision_cfg)
        hukum = kalite.degerlendir(
            oturtma, self._model, self._vision_cfg,
            doygunluk_orani=tani.doygunluk_orani,
        )

        isaretler = self._isaretler(oturtma, hukum)

        sure_s = time.monotonic() - baslangic
        paket = DenetimPaketi(
            kare_cizilmis_bgr=None,  # çağıran çizip doldurur
            hukum=hukum.hukum,
            sebep=hukum.sebep,
            ozet=hukum.ozet(),
            bulgular=tuple(
                BulguSatiri(b.ad, b.tip, b.bulgu, b.sapma_mm, b.cap_mm, b.aciklama)
                for b in hukum.bulgular
            ),
            doygunluk_orani=float(tani.doygunluk_orani),
            sure_s=round(sure_s, 3),
        )
        loglama.olay(
            _kayitci, "denetim_bitti", hukum=paket.hukum, sebep=paket.sebep,
            kusur=len(hukum.kusurlar()), sure_s=paket.sure_s,
        )
        return DenetimSonucu(paket, kare.renk, ic, kamera_pozu, tuple(isaretler))

    def _isaretler(self, oturtma, hukum) -> list[IsaretVerisi]:
        """Her model deliği için bir işaret. Bulgusu olmayan delik çizilmez."""
        if oturtma.parca_pozu_dunyada is None:
            return []
        z = self._ust_yuzey_z(oturtma)
        isaretler: list[IsaretVerisi] = []
        for bulgu in hukum.bulgular:
            delik = self._model.delik(bulgu.ad)
            konum = delik_pozu(oturtma.parca_pozu_dunyada, delik, 0.0).konum_m
            etiket = bulgu.ad if bulgu.bulgu == kalite.BULGU_TAMAM else (
                f"{bulgu.ad} {bulgu.bulgu}"
            )
            isaretler.append(IsaretVerisi((konum[0], konum[1], z), etiket, bulgu.bulgu))
        return isaretler

    @staticmethod
    def _ust_yuzey_z(oturtma) -> float:
        """Delik ağzının dünya yüksekliği: eşleşen herhangi bir tespitinki."""
        if oturtma.eslesenler:
            return float(oturtma.eslesenler[0].tespit.poz_dunyada.konum_m[2])
        return float(oturtma.parca_pozu_dunyada.konum_m[2])
