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
from typing import Any, Mapping, Optional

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
# Bağlantıyı koparmadan denetlenen parça tarifini değiştirir (istek[1]: tarif
# yolu, config/ köküne göre, ör. "parts/plaka_kucuk.yaml").
ISTEK_TARIF = "tarif"

MESAJ_HAZIR = "hazir"
MESAJ_SONUC = "sonuc"
MESAJ_HATA = "hata"
MESAJ_TARIF = "tarif"  # (ad, delik adedi)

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
    tarif_yolu: Optional[str] = None,
) -> None:
    """Çocuk süreç: bir kez bağlanır, istekleri sırayla karşılar.

    `tarif_yolu` None ise denetlenen tarif ayardaki `hucre.parca.tanim_dosyasi`dır.
    Sahnedeki (masadaki) plaka HER ZAMAN o ayardan gelir: simülasyonda "fiziksel
    parça" ile "denetlenecek tarif" iki ayrı şeydir.
    """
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
            yol = tarif_yolu or ayarlar.al(hucre_cfg, "hucre.parca.tanim_dosyasi")
            denetci, _ad, _adet = _denetci_kur(hucre.kamera, yol, vision_cfg, hucre_cfg)

            senaryolar: list[str] = []
            if parca_sahnesi is not None:
                from sim import kusur_senaryolari

                senaryolar = [s[0] for s in kusur_senaryolari.SENARYOLAR]
            cevap_kuyrugu.put(
                (MESAJ_HAZIR, round(time.monotonic() - baslangic, 3), senaryolar)
            )
            _istekleri_karsila(
                istek_kuyrugu, cevap_kuyrugu, denetci, parca_sahnesi, hucre_cfg,
                hucre.kamera, vision_cfg,
            )
    except BaseException as hata:  # noqa: BLE001 — gerekçe olcum_sureci.kos
        cevap_kuyrugu.put((MESAJ_HATA, f"{type(hata).__name__}: {hata}"))


def _tarama_pozuna_git(hucre) -> None:
    poz = ayarlar.al(hucre.hucre_cfg, "tarama.pozlar")[0]
    sebep = tarama_yetenegi.tarama_pozuna_git(hucre, poz)
    if sebep != tarama_yetenegi.SEBEP_TAMAM:
        raise RuntimeError(f"tarama pozuna gidilemedi: {sebep}")


def _denetci_kur(kamera, tarif_yolu, vision_cfg, hucre_cfg):
    """Tariften dedektör, model ve denetçiyi kurar. (denetçi, ad, delik adedi)."""
    from common import fabrika

    parca_cfg = ayarlar.yukle(str(tarif_yolu))
    dedektor = fabrika.dedektor_yap(vision_cfg, parca_cfg, hucre_cfg)
    model = parca_modeli_modulu.yukle(parca_cfg)
    return (
        Denetci(kamera, dedektor, model, vision_cfg, hucre_cfg),
        model.ad,
        len(model.delikler),
    )


def _istekleri_karsila(
    istek_kuyrugu, cevap_kuyrugu, denetci, parca_sahnesi, hucre_cfg, kamera, vision_cfg
):
    while True:
        istek = istek_kuyrugu.get()
        if istek[0] == ISTEK_KAPAN:
            return
        try:
            if istek[0] == ISTEK_TARIF:
                # Önce yenisini kur, tutarsa değiştir: bozuk tarif eskisini
                # bozmaz (istisna aşağıda MESAJ_HATA olur, denetçi yerinde kalır).
                yeni, ad, adet = _denetci_kur(kamera, istek[1], vision_cfg, hucre_cfg)
                denetci = yeni
                cevap_kuyrugu.put((MESAJ_TARIF, ad, adet))
                continue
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
