"""Oturtulmuş modelden sıralı hedef listesi — "kol nereye gidecek" kararı.

Katman ayrımı burada netleşir (PROJE.md §4):

    vision/eslestirici → "bu leke pim_0_0, parça şurada duruyor"
    yetenek/hedefler   → "pim_0_0'a GİDİLMEZ; sıra vida_1_0, vida_1_1, ..."

Dedektör bu kararı veremez ve vermemelidir: pim deliği ile vida deliği optik
olarak aynıdır, aradaki fark ürün bilgisidir. Görüntü koduna ürün bilgisi
gömmek §4'ün yasakladığı kalıptır — ikinci müşteride dedektörü forklamak
zorunda kalırsınız.

Yetenek katmanının parçasıdır: `tara()` bu modülü kullanarak ham
tespitlerden sıralı hedef listesi üretir. Uygulama kodu yalnız listeyi görür.
"""

from __future__ import annotations

import logging
from dataclasses import dataclass
from typing import Any

from common import ayarlar
from common import log as loglama
from common.parca_modeli import DelikModeli, ParcaModeli
from driver.base import Poz
from kinematics import cerceveler
from vision.detector import DURUM_BOS
from vision.eslestirici import Oturtma

_kayitci = logging.getLogger(__name__)

# Bir deliğin neden atlandığı. Operatör ekranında sebebiyle gösterilir
# (PROJE.md §2, adım 7: "atlanan ve sebebi").
SEBEP_TIP_HEDEF_DEGIL = "tip_hedef_degil"
SEBEP_DOLU = "dolu"
SEBEP_HATALI = "hatali"
SEBEP_GUVEN_DUSUK = "guven_dusuk"
SEBEP_BULUNAMADI = "bulunamadi"


@dataclass(frozen=True)
class Hedef:
    """Kolun gideceği tek bir nokta."""

    model_adi: str
    poz_dunyada: Poz
    guven: float


@dataclass(frozen=True)
class Atlanan:
    """Hedef olabilecekken atlanan delik ve sebebi."""

    model_adi: str
    sebep: str


@dataclass(frozen=True)
class HedefListesi:
    hedefler: tuple[Hedef, ...]
    atlananlar: tuple[Atlanan, ...]
    gecerli: bool
    sebep: str


def sec(oturtma: Oturtma, model: ParcaModeli, vision_cfg: dict[str, Any]) -> HedefListesi:
    """Oturtmadan sıralı hedef listesi üretir.

    Bir delik hedeftir ancak ve ancak:
      1. modelde tipi hedef ise (vida; pim ve geçiş değil),
      2. görüntüde bulunmuşsa,
      3. durumu boş ise (dolu delik hedef tipinde olsa da atlanır),
      4. tespitin güveni eşiği geçiyorsa.

    Oturtma geçersiz ya da belirsizse hedef üretilmez. Belirsiz oturtmada
    kimlikler karışmış olabilir; "muhtemelen doğrudur" diye kol göndermek,
    yanlış deliğe vida sıkmaktır.
    """
    if not oturtma.gecerli or oturtma.parca_pozu_dunyada is None:
        return HedefListesi((), (), False, oturtma.sebep)
    if oturtma.belirsiz:
        loglama.uyari(_kayitci, "hedef_uretilmedi", sebep="oturtma_belirsiz")
        return HedefListesi((), (), False, "oturtma_belirsiz")

    asgari_guven = float(ayarlar.al(vision_cfg, "dedektor.delik.asgari_guven"))
    ust_yuzey_z_parcada = model.govde_boyut_m[2] / 2.0

    hedefler: list[Hedef] = []
    atlananlar: list[Atlanan] = []

    for eslesen in oturtma.eslesenler:
        delik = eslesen.model
        if not delik.hedef:
            atlananlar.append(Atlanan(delik.ad, SEBEP_TIP_HEDEF_DEGIL))
            continue

        durum = eslesen.tespit.durum()
        if durum != DURUM_BOS:
            atlananlar.append(
                Atlanan(delik.ad, SEBEP_DOLU if durum == "dolu" else SEBEP_HATALI)
            )
            continue

        if eslesen.tespit.guven < asgari_guven:
            atlananlar.append(Atlanan(delik.ad, SEBEP_GUVEN_DUSUK))
            continue

        hedefler.append(
            Hedef(
                model_adi=delik.ad,
                # Konum HAM TESPİTTEN DEĞİL, oturtmadan türetilir. Ölçüldü:
                # ham tespit 0.078 mm ort / 0.297 mm en kötü, oturtulmuş
                # 0.033 / 0.101 mm. Kazanç sqrt(n)'den geliyor — tek deliğin
                # gürültüsü yerine bütün deliklerin ortalaması kullanılıyor.
                poz_dunyada=_delik_pozu(
                    oturtma.parca_pozu_dunyada, delik, ust_yuzey_z_parcada
                ),
                guven=eslesen.tespit.guven,
            )
        )

    # Modelde olup görüntüde bulunamayan hedef tipi delikler: delik
    # açılmamış, tıkanmış ya da kapanmış olabilir. Modelsiz bir hatta bu
    # bilgi HİÇ elde edilemez — eksik delik sessizce atlanırdı.
    bulunmayan = set(oturtma.eksik_model_delikleri)
    for delik in model.delikler:
        if delik.ad in bulunmayan and delik.hedef:
            atlananlar.append(Atlanan(delik.ad, SEBEP_BULUNAMADI))

    sirala_alani = str(ayarlar.al(vision_cfg, "hedefler.siralama"))
    hedefler.sort(key=lambda hedef: _sira_anahtari(hedef, sirala_alani))

    loglama.olay(
        _kayitci,
        "hedefler_secildi",
        hedef=len(hedefler),
        atlanan=len(atlananlar),
        sebepler=sorted({atlanan.sebep for atlanan in atlananlar}),
    )
    return HedefListesi(tuple(hedefler), tuple(atlananlar), True, "tamam")


def _delik_pozu(parca_pozu_dunyada: Poz, delik: DelikModeli, ust_yuzey_z_parcada: float) -> Poz:
    """Model deliğini parça pozuyla dünyaya taşır — delik ağzının merkezi."""
    delik_pozu_parcada = Poz(
        konum_m=(
            delik.merkez_xy_parcada_m[0],
            delik.merkez_xy_parcada_m[1],
            ust_yuzey_z_parcada,
        ),
        yonelim_quat=(0.0, 0.0, 0.0, 1.0),
    )
    return cerceveler.carp(parca_pozu_dunyada, delik_pozu_parcada)


def _sira_anahtari(hedef: Hedef, alan: str):
    if alan == "model_adi":
        return hedef.model_adi
    if alan == "konum":
        return (hedef.poz_dunyada.konum_m[0], hedef.poz_dunyada.konum_m[1])
    raise ValueError(f"bilinmeyen siralama alani: {alan}")
