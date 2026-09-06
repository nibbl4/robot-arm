"""Hedef listesinin tamamını dolaşan bileşik yetenek.

Döngü neden burada, senaryo tarifinde değil: tarif düz kalmalı. Tarife
döngü, koşul ve değişken girdiği an YAML bir programlama diline dönüşür ve
"senaryo kod değil, tariftir" (PROJE.md §4) iddiası çöker. Tarif "hedefleri
dolaş" der; kaç hedef olduğu, hangi sırayla gidileceği, biri düşerse ne
olacağı buranın bilgisidir.
"""

from __future__ import annotations

import logging
from typing import Any, Sequence

from common import log as loglama
from yetenek.hareket import dokun
from yetenek.hucre import Hucre
from yetenek.sonuclar import (
    SEBEP_HEDEF_YOK,
    SEBEP_OPERATOR_DURDURDU,
    SEBEP_TAMAM,
    DokunSonucu,
    DolasmaSonucu,
)

_kayitci = logging.getLogger(__name__)

# Bir delik düşerse ne olacak.
HATA_ATLA_DEVAM = "atla_devam_et"
HATA_DURDUR = "durdur"


def hedefleri_dolas(
    hucre: Hucre,
    hedefler: Sequence[Any],
    dokun_cfg: dict[str, Any],
    hata_davranisi: str = HATA_ATLA_DEVAM,
) -> DolasmaSonucu:
    """Her hedefe sırayla dokunur.

    Varsayılan davranış **atla ve devam et**: sanayide bir deliğin
    tutmaması olağandır, bütün çevrimi düşürmesi değil. Atlanan delik
    sayılır ve sebebiyle raporlanır (PROJE.md §2 madde 7). `durdur`
    seçeneği, hatanın parçayı bozabileceği işlemler için durur.
    """
    if not hedefler:
        return DolasmaSonucu(False, SEBEP_HEDEF_YOK)

    baslangic_s = hucre.kol.durum_al().zaman_damgasi_s
    dokunuslar: list[DokunSonucu] = []
    basarisiz = 0

    for hedef in hedefler:
        sonuc = dokun(hucre, hedef.model_adi, hedef.poz_dunyada, dokun_cfg)
        dokunuslar.append(sonuc)
        if sonuc.basarili:
            continue

        basarisiz += 1
        loglama.uyari(
            _kayitci, "hedef_atlandi", delik=sonuc.model_adi, sebep=sonuc.sebep
        )
        # OPERATÖR DURDURMASI hata davranışını DİNLEMEZ (Faz 11). Varsayılan
        # `atla_devam_et` burada da uygulansaydı kol durdurulduktan hemen sonra
        # bir sonraki deliğe gider ve tuşun anlamı kalmazdı.
        if sonuc.sebep == SEBEP_OPERATOR_DURDURDU or hata_davranisi == HATA_DURDUR:
            break

    sure_s = hucre.kol.durum_al().zaman_damgasi_s - baslangic_s
    loglama.olay(
        _kayitci,
        "dolasma_bitti",
        hedef=len(hedefler),
        basarili=len(dokunuslar) - basarisiz,
        basarisiz=basarisiz,
        sure_s=round(sure_s, 3),
    )
    return DolasmaSonucu(
        basarili=basarisiz == 0,
        sebep=SEBEP_TAMAM if basarisiz == 0 else dokunuslar[-1].sebep,
        dokunuslar=tuple(dokunuslar),
        basarisiz_sayisi=basarisiz,
        sure_s=sure_s,
    )
