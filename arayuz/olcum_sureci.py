"""Ölçümün AYRI SÜREÇTE koşan yarısı — bu dosyada Qt YOKTUR ve olmamalı.

`multiprocessing` "spawn" ile çocuk süreci başlatırken hedef fonksiyonun
modülünü yeniden import eder. Hedef, Qt import eden bir modülde dursaydı her
ölçümde çocuk süreçte de PySide6 yüklenirdi — 318 MB'lık bir kütüphane,
hiç pencere açmayacak bir süreçte.

NEDEN İŞ PARÇACIĞI DEĞİL SÜREÇ — ölçüldü (2026-09-09):

Ölçüm önce `QThread` içinde koşuyordu ve arayüz yine dondu. Sebep GIL:
PyBullet'ın yazılım oluşturucusu (TinyRenderer) `getCameraImage` boyunca
GIL'i BIRAKMIYOR, dolayısıyla ana iş parçacığı render süresince hiç
çalışamıyor. Olay döngüsünün kalp atışı ölçüldü (hedef 10 ms):

    12 kare x ~545 ms bloklama = 7.2 saniyelik ölçümün 6.56 saniyesi
    en uzun bloklar: 567 · 565 · 550 · 549 · 548 · 547 ... ms

Yani iş parçacığı, yazılma sebebini çözmüyordu. Ayrı süreçte GIL paylaşılmaz.

İKİNCİ KAZANÇ, en az birincisi kadar önemli: ölçüm İPTAL EDİLEBİLİR hâle
geldi. Koşan bir `QThread`'i güvenle öldürmenin yolu yoktur — PyBullet
çağrısının ortasında kesilen bir iş parçacığı süreci bozar. Süreç ise
sonlandırılabilir; operatörün "İptal" düğmesi ancak böyle gerçek olur.
"""

from __future__ import annotations

from typing import Any, Mapping

from yetenek import ogretme as cekirdek

MESAJ_ILERLEME = "ilerleme"
MESAJ_SONUC = "sonuc"
MESAJ_HATA = "hata"


def olc(
    kuyruk,
    beyan: cekirdek.Beyan,
    robot_cfg: Mapping[str, Any],
    hucre_cfg: Mapping[str, Any],
    vision_cfg: Mapping[str, Any],
) -> None:
    """Çocuk süreçte koşar; her şeyi kuyruğa yazar, hiçbir şey döndürmez.

    İSTİSNA DIŞARI SIZMAZ: sızsaydı çocuk süreç sessizce ölür, ana taraf
    kuyruktan hiçbir şey alamaz ve pencere "ölçülüyor" ekranında kalırdı.
    Hata da bir sonuçtur ve kuyruktan geçer.
    """
    try:
        with cekirdek.hucre_kur(beyan, robot_cfg, hucre_cfg, vision_cfg) as (
            hucre,
            _parca_sahnesi,
        ):
            sonuc = cekirdek.olc(
                hucre,
                beyan,
                lambda asama, sira, toplam: kuyruk.put(
                    (MESAJ_ILERLEME, asama, sira, toplam)
                ),
            )
    except BaseException as hata:  # noqa: BLE001 — gerekçe docstring'de
        kuyruk.put((MESAJ_HATA, f"{type(hata).__name__}: {hata}"))
        return
    kuyruk.put((MESAJ_SONUC, sonuc))
