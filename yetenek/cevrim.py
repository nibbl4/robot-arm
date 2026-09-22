"""Bir çevrimin yürütülmesi — tarifteki adımları sırayla koşar.

Bu modül **ölçüm yapmaz ve ekran bilmez.** Yalnız tarifi yürütür ve ne olduğunu
sonuç nesnesiyle bildirir. Sebebi iki ayrı tüketicisi olması:

    app/senaryo.py  → sonuca GERÇEK delik konumlarını katıp sapmayı ölçer
                      (yalnız simülasyonda mümkün, §3'ün birincil ölçütü)
    app/panel.py    → aynı sonucu operatör ekranına çevirir
                      (gerçek hücrede de çalışmak zorunda)

Çevrim ikisinde ayrı ayrı yazılsaydı biri değişip diğeri unutulduğunda ekran
ile ölçüm sessizce ayrışırdı: operatör bir şey görür, rapor başka şey söyler.

Tarifte döngü ve koşul YOKTUR (PROJE.md §4). "hedefleri_dolas" bir yetenektir,
döngü onun içindedir. Buradaki döngü tarifin adımları üzerindedir, tekrar
üzerinde değil — tur sayısını çağıran belirler.
"""

from __future__ import annotations

import logging
from dataclasses import dataclass, field
from typing import Any, Optional

from common import ayarlar
from common import log as loglama
from driver.base import SurucuHatasi
from yetenek import tarama as tarama_yetenegi
from yetenek.dolasma import hedefleri_dolas
from yetenek.hatalar import SINIF_OLUMCUL, HataSiniflari
from yetenek.hucre import Hucre
from yetenek.sonuclar import (
    SEBEP_OPERATOR_DURDURDU,
    SEBEP_TAMAM,
    DolasmaSonucu,
    TaramaSonucu,
)

_kayitci = logging.getLogger(__name__)

_YETENEK_TARA = "tara"
_YETENEK_DOLAS = "hedefleri_dolas"


@dataclass(frozen=True)
class DolasmaKaydi:
    """Bir dolaşma ve onu besleyen tarama.

    İkisi birlikte taşınır çünkü dolaşmadaki her iniş, o taramanın ürettiği
    bir hedefe aittir: hedefin komutlanan pozu tarama sonucunda, ucun fiilen
    vardığı yer dolaşma sonucunda. Sapma ikisinin farkıdır ve çiftten ayrı
    düşen bir dolaşmayla hesaplanamaz.
    """

    tarama: TaramaSonucu
    dolasma: DolasmaSonucu


@dataclass(frozen=True)
class TurSonucu:
    """Bir turun ham sonucu — yorumlanmamış.

    tamamlandi: bütün adımlar koşuldu mu. Tarama hedef üretemediğinde tur
        yarıda kalır ve bu False olur; çağıran tarafın onu nasıl sayacağı
        (hata mı, olağan mı) kendi kararıdır.
    basarisiz_tarama: turu yarıda bırakan tarama. Dolu olması tek başına
        "arıza" demek değildir — masada parça olmayabilir.
    sebep: tur tamamlanmadıysa NİÇİN. Tarama sebebinden ayrı bir alan olması
        şart: operatör turun sonunda, tarama çoktan başarıyla bittikten sonra
        da durdurabilir. O anda `tarama.sebep` "tamam" der ve turun neden
        yarım kaldığını söyleyemez.
    """

    tamamlandi: bool
    tur_suresi_s: float
    dolasmalar: tuple[DolasmaKaydi, ...] = field(default_factory=tuple)
    basarisiz_tarama: Optional[TaramaSonucu] = None
    sebep: str = SEBEP_TAMAM

    # Tur ÖLÜMCÜL bir hatayla kesildi mi (§4: "dur ve kilitlen"). Sınıflandırma
    # tarifte durduğu için kararı BURADA veriyoruz ve bayrak olarak taşıyoruz:
    # çağıranın (app/panel.py) tarifi yeniden okuyup sınıflandırmayı ikinci kez
    # türetmesi, iki yerin ayrışabileceği bir kopya olurdu.
    olumcul: bool = False

    def son_kayit(self) -> Optional[DolasmaKaydi]:
        """En son tarama+dolaşma çifti — operatör ekranının gösterdiği şey."""
        return self.dolasmalar[-1] if self.dolasmalar else None


def bir_tur_kos(hucre: Hucre, senaryo_cfg: dict[str, Any]) -> TurSonucu:
    """Tarifteki adımları sırayla koşar.

    Tarama hedef üretemezse tur ORADA biter: dolaşacak bir şey yoktur ve
    başlangıç duruşuna dönüş de yapılmaz — kol zaten tarama pozundadır ve
    bir sonraki tur oraya kendi gidecektir.
    """
    tur_baslangici_s = hucre.kol.durum_al().zaman_damgasi_s
    hata_davranisi = str(ayarlar.al(senaryo_cfg, "senaryo.hata_davranisi"))
    siniflar = HataSiniflari.ayardan(senaryo_cfg)

    tarama_sonucu: Optional[TaramaSonucu] = None
    dolasmalar: list[DolasmaKaydi] = []

    for adim in ayarlar.al(senaryo_cfg, "senaryo.adimlar"):
        yetenek_adi = str(ayarlar.al(adim, "yetenek"))

        if yetenek_adi == _YETENEK_TARA:
            tarama_sonucu = tarama_yetenegi.tara(hucre, adim)
            # Parçanın yeri korumaya BURADAN gider: oturtmanın bulduğu poz,
            # sahnenin bildiği gerçek poz değil. Tarama düşse bile bildirilir
            # (None geçer) — eski bir parça pozuyla korumak, korumamaktan
            # kötüdür: engel artık orada olmayabilir.
            oturtma = getattr(tarama_sonucu, "oturtma", None)
            hucre.parcayi_bildir(
                getattr(oturtma, "parca_pozu_dunyada", None) if oturtma else None
            )
            if not tarama_sonucu.basarili:
                return TurSonucu(
                    tamamlandi=False,
                    tur_suresi_s=_gecen_s(hucre, tur_baslangici_s),
                    dolasmalar=tuple(dolasmalar),
                    basarisiz_tarama=tarama_sonucu,
                    sebep=tarama_sonucu.sebep,
                )

        elif yetenek_adi == _YETENEK_DOLAS:
            if tarama_sonucu is None:
                raise SurucuHatasi(
                    f"tarifte {_YETENEK_DOLAS!r} oncesinde {_YETENEK_TARA!r} yok"
                )
            dolasma_sonucu = hedefleri_dolas(
                hucre,
                tarama_sonucu.hedefler,
                ayarlar.al(adim, "her_hedefte"),
                hata_davranisi,
                siniflar,
            )
            dolasmalar.append(
                DolasmaKaydi(tarama=tarama_sonucu, dolasma=dolasma_sonucu)
            )
            if dolasma_sonucu.sebep == SEBEP_OPERATOR_DURDURDU:
                # Tur ORADA biter ve başlangıç duruşuna dönüş de yapılmaz:
                # dönüş bir harekettir ve operatör kolun durmasını istedi.
                return TurSonucu(
                    tamamlandi=False,
                    tur_suresi_s=_gecen_s(hucre, tur_baslangici_s),
                    dolasmalar=tuple(dolasmalar),
                    sebep=SEBEP_OPERATOR_DURDURDU,
                )

            # ÖLÜMCÜL SINIF — §4: "dur ve kilitlen". 2026-09-21'e kadar bu
            # kontrol YOKTU ve belgeyle kod ayrışıyordu: `yetenek/dolasma.py`
            # ölümcül sebepte yalnız HEDEF döngüsünü kırıyor, tur ise aşağıda
            # `tur_sonunda_baslangica_don` ile KOLU HAREKET ETTİRİP
            # `tamamlandi=True` dönüyordu. Panel de onu HAZIR sayıp bir
            # sonraki tura giriyordu — yani sürücüyle haberleşme koptuğunda
            # sistem koşmaya devam ediyordu.
            #
            # Dönüş YAPILMAZ, çünkü dönüş bir harekettir ve ölümcül hata tam
            # olarak "artık bu kola komut verme" demektir.
            if siniflar.sinif(dolasma_sonucu.sebep) == SINIF_OLUMCUL:
                # Hangi delikte koptuğu son dokunuştan gelir: `DolasmaSonucu`
                # sebebi taşır ama deliği taşımaz.
                son_dokunus = (
                    dolasma_sonucu.dokunuslar[-1]
                    if dolasma_sonucu.dokunuslar
                    else None
                )
                loglama.hata(
                    _kayitci,
                    "tur_olumcul_hatayla_kesildi",
                    sebep=dolasma_sonucu.sebep,
                    delik=son_dokunus.model_adi if son_dokunus else "-",
                    basarisiz=dolasma_sonucu.basarisiz_sayisi,
                )
                return TurSonucu(
                    tamamlandi=False,
                    tur_suresi_s=_gecen_s(hucre, tur_baslangici_s),
                    dolasmalar=tuple(dolasmalar),
                    sebep=dolasma_sonucu.sebep,
                    olumcul=True,
                )

        else:
            raise SurucuHatasi(f"tarifte bilinmeyen yetenek: {yetenek_adi!r}")

    donus_sebebi = SEBEP_TAMAM
    if bool(ayarlar.varsa(senaryo_cfg, "senaryo.tur_sonunda_baslangica_don", True)):
        donus_sebebi = tarama_yetenegi.baslangic_durusuna_don(hucre)

    return TurSonucu(
        # Başlangıca dönüş DURDURULDUYSA tur tamamlanmış sayılmaz: kol
        # bilinmeyen bir yerde duruyor ve sonraki tur oraya kendi gideceğini
        # varsayamaz. Sürücü hatası eski davranışta da turu düşürmüyordu ve
        # düşürmemeye devam eder — orada kol en azından komutu almıştı.
        tamamlandi=donus_sebebi != SEBEP_OPERATOR_DURDURDU,
        sebep=donus_sebebi,
        tur_suresi_s=_gecen_s(hucre, tur_baslangici_s),
        dolasmalar=tuple(dolasmalar),
    )


def _gecen_s(hucre: Hucre, baslangic_s: float) -> float:
    """Sürücünün kendi zaman tabanında geçen süre — duvar saati değil.

    Simülasyon gerçek zamansız koşabilir; duvar saatiyle ölçmek makinenin
    hızını ölçmek olurdu, çevrimin süresini değil.
    """
    return hucre.kol.durum_al().zaman_damgasi_s - baslangic_s
