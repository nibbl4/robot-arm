"""Hedef listesinin tamamını dolaşan bileşik yetenek.

Döngü neden burada, senaryo tarifinde değil: tarif düz kalmalı. Tarife
döngü, koşul ve değişken girdiği an YAML bir programlama diline dönüşür ve
"senaryo kod değil, tariftir" (PROJE.md §4) iddiası çöker. Tarif "hedefleri
dolaş" der; kaç hedef olduğu, hangi sırayla gidileceği, biri düşerse ne
olacağı buranın bilgisidir.
"""

from __future__ import annotations

import logging
from typing import Any, Optional, Sequence

from common import log as loglama
from yetenek.hareket import dokun
from yetenek.hatalar import (
    SINIF_MUDAHALE,
    SINIF_OLUMCUL,
    HataSiniflari,
)
from yetenek.hucre import Hucre
from yetenek.kapi import (
    CEVAP_ATLA,
    CEVAP_DURDUR,
    CEVAP_TURU_BITIR,
    CEVAP_YENIDEN_DENE,
    Soru,
)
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
    siniflar: Optional[HataSiniflari] = None,
) -> DolasmaSonucu:
    """Her hedefe sırayla dokunur.

    Varsayılan davranış **atla ve devam et**: sanayide bir deliğin
    tutmaması olağandır, bütün çevrimi düşürmesi değil. Atlanan delik
    sayılır ve sebebiyle raporlanır (PROJE.md §2 madde 7). `durdur`
    seçeneği, hatanın parçayı bozabileceği işlemler için durur.

    `siniflar` verilirse §4'ün üç hata sınıfı uygulanır (Faz 11):
    müdahale gerektiren bir sebepte OPERATÖRE SORULUR, ölümcül sebepte
    dolaşma durur. Verilmezse her sebep kurtarılabilir sayılır — yani
    Faz 11 öncesinin davranışı.
    """
    if not hedefler:
        return DolasmaSonucu(False, SEBEP_HEDEF_YOK)

    siniflar = siniflar or HataSiniflari({})
    baslangic_s = hucre.kol.durum_al().zaman_damgasi_s
    dokunuslar: list[DokunSonucu] = []
    basarisiz = 0

    for hedef in hedefler:
        sonuc, kesildi = _tek_hedefi_dene(hucre, hedef, dokun_cfg, siniflar)
        dokunuslar.append(sonuc)
        if sonuc.basarili:
            continue

        basarisiz += 1
        loglama.uyari(
            _kayitci, "hedef_atlandi", delik=sonuc.model_adi, sebep=sonuc.sebep
        )
        # OPERATÖR DURDURMASI hata davranışını DİNLEMEZ (Faz 11). Varsayılan
        # `atla_devam_et` burada da uygulansaydı kol durdurulduktan hemen sonra
        # bir sonraki deliğe gider ve tuşun anlamı kalmazdı. Operatörün
        # "turu bitir" cevabı ve ölümcül sınıf da aynı sebeple dinlenmez.
        if kesildi or hata_davranisi == HATA_DURDUR:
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


def _tek_hedefi_dene(
    hucre: Hucre,
    hedef: Any,
    dokun_cfg: dict[str, Any],
    siniflar: HataSiniflari,
) -> tuple[DokunSonucu, bool]:
    """Bir hedefe dokunur; müdahale sınıfı hatada operatöre sorar.

    İkinci dönüş değeri DOLAŞMANIN KESİLİP kesilmeyeceğidir. Ayrı taşınmak
    zorunda: "bu delik düştü" ile "bu turda başka deliğe gidilmeyecek" iki
    ayrı karardır ve ikincisi sebebe değil, sınıfa ve operatörün cevabına
    bağlıdır.

    Yeniden deneme sayısı tarifle sınırlıdır (`azami_yeniden_deneme`).
    Sınırsız bırakılsaydı `otomatik_cevap: yeniden_dene` yazan bir tarif,
    operatörsüz koşuda çevrimi sonsuz döngüye sokardı.

    KURTARILABİLİR sınıf da artık tekrar dener (`azami_otomatik_deneme`) ve
    bu 2026-09-09'a kadar EKSİKTİ: kod o sınıfta doğrudan atlıyordu, yani
    §4'ün "tekrar dene, atla" dediği yerde yalnız "atla" vardı. İki sayaç
    AYRI tutulur — operatörün "yeniden dene"si ile otomatik deneme aynı
    bütçeyi paylaşsaydı, bir hatada otomatik denemeler tükenir ve operatör
    sonradan "dene" dediğinde hakkı kalmamış olurdu.
    """
    deneme = 0
    otomatik_deneme = 0
    while True:
        sonuc = dokun(hucre, hedef.model_adi, hedef.poz_dunyada, dokun_cfg)
        if sonuc.basarili:
            return sonuc, False
        if sonuc.sebep == SEBEP_OPERATOR_DURDURDU:
            return sonuc, True

        sinif = siniflar.sinif(sonuc.sebep)
        if sinif == SINIF_OLUMCUL:
            loglama.hata(
                _kayitci, "olumcul_hata", delik=sonuc.model_adi, sebep=sonuc.sebep
            )
            return sonuc, True
        if sinif != SINIF_MUDAHALE:
            # Kurtarılabilir: operatöre SORULMADAN tekrar denenir, sonra
            # atlanır. Ölümcül sınıf yukarıda döndü, buraya düşmez.
            if otomatik_deneme < siniflar.azami_otomatik_deneme:
                otomatik_deneme += 1
                loglama.olay(
                    _kayitci, "otomatik_yeniden_deneme",
                    delik=sonuc.model_adi, sebep=sonuc.sebep,
                    deneme=otomatik_deneme,
                )
                continue
            return sonuc, False

        cevap = hucre.kapi.sor(Soru(sebep=sonuc.sebep, model_adi=sonuc.model_adi))
        loglama.olay(
            _kayitci, "operatore_soruldu",
            delik=sonuc.model_adi, sebep=sonuc.sebep, cevap=cevap.secim,
        )
        if cevap.secim == CEVAP_DURDUR or cevap.secim == CEVAP_TURU_BITIR:
            return sonuc, True
        if cevap.secim == CEVAP_ATLA:
            return sonuc, False
        if cevap.secim == CEVAP_YENIDEN_DENE and deneme < siniflar.azami_yeniden_deneme:
            deneme += 1
            continue
        # Yeniden deneme hakkı bitti: atlanır. Sonsuza kadar denemek, bir
        # deliğin bütün çevrimi tutmasıdır.
        return sonuc, False
