"""Denetim ekranının ÇOCUK SÜRECİ: kamera, dedektör ve kalite hükmü burada koşar.

`arayuz/olcum_sureci.py`'nin kardeşi ve aynı sebeplerle ayrı süreç: PyBullet
kare render'ı 565 ms sürüyor (PROJE.md §8) ve Qt'nin olay döngüsü ile aynı
süreçte olsa pencere donardı. Çizim de burada yapılır; kuyruktan HAM kare
değil ÇİZİLMİŞ kare geçer.

Kol denetim boyunca HAREKET ETMEZ: oturumun başında bir kez tarama pozuna
gider (kamera kolun ucunda olduğu için), sonra parçalar önüne gelir.
Simülasyonda "parça gelmesi" `ParcaSahnesi.yerlestir()`; gerçek hücrede
operatör parçayı koyar ve o çağrı yoktur (`parca_sahnesi` None).

İSTEK BAŞINA İSTİSNA YAKALANIR, süreç ölmez: bir denetimin patlaması
operatörün bir sonrakini denemesini engellememeli. Kurulum istisnası
ölümcüldür.
"""

from __future__ import annotations

import dataclasses
import time
from typing import Any, Mapping

import numpy as np

from common import ayarlar
from common import log as loglama
from common import parca_modeli as parca_modeli_modulu
from vision import cizim
from yetenek import kalite
from yetenek import ogretme as cekirdek
from yetenek import tarama as tarama_yetenegi
from yetenek.denetim import Denetci
from yetenek.kapi import BayrakKapisi

ISTEK_DENETLE = "denetle"
ISTEK_KAPAN = "kapan"

MESAJ_HAZIR = "hazir"
MESAJ_SONUC = "sonuc"
MESAJ_HATA = "hata"

_SINIF = {
    kalite.BULGU_TAMAM: cizim.SINIF_KALITE_TAMAM,
    kalite.BULGU_BELIRSIZ: cizim.SINIF_KALITE_BELIRSIZ,
    kalite.BULGU_ACILMAMIS: cizim.SINIF_KALITE_YOK,
    kalite.BULGU_KAYMIS: cizim.SINIF_KALITE_KUSUR,
    kalite.BULGU_CAP_HATALI: cizim.SINIF_KALITE_KUSUR,
    kalite.BULGU_ICI_YANLIS: cizim.SINIF_KALITE_KUSUR,
}


def cizilmis_paket(sonuc, hucre_cfg: Mapping[str, Any]):
    """Denetim sonucunun paketini, işaretleri çizilmiş kareyle doldurur."""
    # NUMARA = deliğin delik tablosundaki sırası (1'den). İşaretler ve tablo
    # satırları aynı döngüden, aynı sırayla çıkar (`yetenek/denetim.py:
    # Denetci._isaretler` ve `denetle`, ikisi de `hukum.bulgular`'ı geziyor),
    # yani i. işaret i. bulgudur. Kadrajda yazı yok; ad tabloda okunur.
    isaretler = [
        cizim.Isaret(i.konum_dunyada, i.etiket, _SINIF[i.bulgu], no=sira)
        for sira, i in enumerate(sonuc.isaretler, start=1)
    ]
    cizili = cizim.isaretleri_ciz(
        sonuc.kare_renk, sonuc.ic_parametreler, sonuc.kamera_pozu_dunyada,
        isaretler, ayarlar.al(hucre_cfg, "operator"),
    )
    # `Kare.renk` zaten BGR (driver/camera.py), çizim de BGR: çevirme yok.
    return dataclasses.replace(
        sonuc.paket, kare_cizilmis_bgr=np.ascontiguousarray(cizili)
    )


def kos(
    istek_kuyrugu,
    cevap_kuyrugu,
    dur_olayi,
    robot_cfg: Mapping[str, Any],
    hucre_cfg: Mapping[str, Any],
    vision_cfg: Mapping[str, Any],
) -> None:
    """Çocuk süreç: bir kez bağlanır, istekleri sırayla karşılar."""
    # Pencere AÇILMAZ (olcum_sureci.kos'taki gerekçe): operatörün baktığı
    # tek yüzey Qt penceresi.
    hucre_cfg.setdefault("simulasyon", {})["gui"] = False
    hucre_cfg["simulasyon"]["gercek_zamanli"] = False
    loglama.kur(ayarlar.al(hucre_cfg, "log"))

    baslangic = time.monotonic()
    try:
        kapi = BayrakKapisi(dur_olayi.is_set)
        with cekirdek.baglanti_kur(robot_cfg, hucre_cfg, vision_cfg, kapi) as (
            hucre,
            parca_sahnesi,
        ):
            _tarama_pozuna_git(hucre)
            parca_cfg = ayarlar.yukle(ayarlar.al(hucre_cfg, "hucre.parca.tanim_dosyasi"))
            from common import fabrika

            dedektor = fabrika.dedektor_yap(vision_cfg, parca_cfg, hucre_cfg)
            model = parca_modeli_modulu.yukle(parca_cfg)
            denetci = Denetci(hucre.kamera, dedektor, model, vision_cfg, hucre_cfg)

            senaryolar: list[str] = []
            if parca_sahnesi is not None:
                from sim import kusur_senaryolari

                senaryolar = [s[0] for s in kusur_senaryolari.SENARYOLAR]
            cevap_kuyrugu.put(
                (MESAJ_HAZIR, round(time.monotonic() - baslangic, 3), senaryolar)
            )
            _istekleri_karsila(
                istek_kuyrugu, cevap_kuyrugu, denetci, parca_sahnesi, hucre_cfg
            )
    except BaseException as hata:  # noqa: BLE001 — gerekçe olcum_sureci.kos
        cevap_kuyrugu.put((MESAJ_HATA, f"{type(hata).__name__}: {hata}"))


def _tarama_pozuna_git(hucre) -> None:
    poz = ayarlar.al(hucre.hucre_cfg, "tarama.pozlar")[0]
    sebep = tarama_yetenegi.tarama_pozuna_git(hucre, poz)
    if sebep != tarama_yetenegi.SEBEP_TAMAM:
        raise RuntimeError(f"tarama pozuna gidilemedi: {sebep}")


def _istekleri_karsila(istek_kuyrugu, cevap_kuyrugu, denetci, parca_sahnesi, hucre_cfg):
    while True:
        istek = istek_kuyrugu.get()
        if istek[0] == ISTEK_KAPAN:
            return
        try:
            if istek[0] != ISTEK_DENETLE:
                cevap_kuyrugu.put((MESAJ_HATA, f"bilinmeyen istek: {istek[0]}"))
                continue
            _simulasyon_parcasi_getir(parca_sahnesi, istek[1])
            cevap_kuyrugu.put((MESAJ_SONUC, cizilmis_paket(denetci.denetle(), hucre_cfg)))
        except BaseException as hata:  # noqa: BLE001
            cevap_kuyrugu.put((MESAJ_HATA, f"{type(hata).__name__}: {hata}"))


def _simulasyon_parcasi_getir(parca_sahnesi, senaryo_adi) -> None:
    """Simülasyonda parçayı kameranın önüne koyar. Gerçek hücrede çağrılmaz."""
    if parca_sahnesi is None:
        return
    from sim import kusur_senaryolari

    _, dolu, kusurlar, _ = kusur_senaryolari.bul(senaryo_adi or "saglam")
    parca_sahnesi.kusur_ayarla([tuple(d) for d in dolu], kusurlar)
    parca_sahnesi.yerlestir()
