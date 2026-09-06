"""Hata sınıfları — PROJE.md §4'ün üç sınıfının kod karşılığı.

Belge 2026-08-17'den beri üç sınıf sayıyor:

    Kurtarılabilir     parça tutulamadı, tespit edilemedi  -> tekrar dene, atla
    Müdahale gerektiren tepsi boş, IK çözüm yok            -> OPERATÖRE SOR
    Ölümcül            haberleşme koptu, limit aşıldı      -> dur ve kilitlen

Kodda bu ayrım YOKTU: bütün sebepler tek düzlemdeydi ve hepsine `atla_devam_et`
uygulanıyordu, yani "müdahale gerektiren" sınıfı fiilen "atla ve devam et"
demekti (PROJE.md §10, Faz 11'in dört boşluğundan biri).

**Sınıflandırma koda gömülmez, TARİFE girer.** Sebebi §4'ün kendi kuralı
("uygulama kodunda sabit yok") değil yalnızca; hangi hatanın operatörü
çağıracağı işten işe değişir. Aynı `carpisma_riski` bir işte "atla, sonra
bakarız", başka işte "kimse kola dokunmasın, gel bak" demektir.

Tarif tarafı `config/senaryo/*.yaml`:

    senaryo:
      hata_siniflari:
        kurtarilabilir: [...]
        mudahale:       [...]
        olumcul:        [...]
      otomatik_cevap: atla
      azami_yeniden_deneme: 2

TANIMSIZ SEBEP KURTARILABİLİR SAYILIR ve bu bilinçli: tarifte adı geçmeyen
yeni bir sebep eklendiğinde çevrimin durması, o sebebi ekleyen kişinin
beklemediği bir davranış olurdu. Sınıflandırma bir güvenlik mekanizması
değildir — güvenlik korumadadır (yetenek/koruma.py) ve donanımsal acil
stoptadır (§5).
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Optional

from common import ayarlar

SINIF_KURTARILABILIR = "kurtarilabilir"
SINIF_MUDAHALE = "mudahale"
SINIF_OLUMCUL = "olumcul"

SINIFLAR = (SINIF_KURTARILABILIR, SINIF_MUDAHALE, SINIF_OLUMCUL)


@dataclass(frozen=True)
class HataSiniflari:
    """Sebep -> sınıf eşlemesi ve yeniden deneme sayısı.

    Boş eşleme her sebebi kurtarılabilir sayar: kapısız/tarifsiz çağrılarda
    (testler, doğrudan yetenek kullanımı) davranış Faz 11 öncesiyle birebir
    aynı kalsın diye.
    """

    eslesme: dict[str, str]
    azami_yeniden_deneme: int = 0

    @classmethod
    def ayardan(cls, senaryo_cfg: Optional[dict[str, Any]]) -> "HataSiniflari":
        if not senaryo_cfg:
            return cls({})
        kayit = ayarlar.varsa(senaryo_cfg, "senaryo.hata_siniflari", None)
        eslesme: dict[str, str] = {}
        for sinif in SINIFLAR:
            for sebep in (kayit or {}).get(sinif, ()) or ():
                eslesme[str(sebep)] = sinif
        return cls(
            eslesme,
            int(ayarlar.varsa(senaryo_cfg, "senaryo.azami_yeniden_deneme", 0)),
        )

    def sinif(self, sebep: str) -> str:
        return self.eslesme.get(sebep, SINIF_KURTARILABILIR)
