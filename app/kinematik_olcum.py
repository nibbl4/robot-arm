"""FK/IK doğrulaması — PROJE.md §8 adım 2'yi sayıya çevirir.

Sorulan soru: **erişilebilir olduğu bilinen** bir poz verildiğinde çözücü onu
ne kadar tutturuyor, ne sıklıkla pes ediyor ve hangi duruşla cevap veriyor?

Yöntem, tur başına:

1. Eklem limitleri içinde rastgele bir duruş üretilir.
2. O duruşun TCP pozu ileri kinematikle hesaplanır — **hedef budur.**
   Hedefin erişilebilir olduğu böylece garanti edilir. Rastgele kartezyen poz
   üretmek çoğunlukla çalışma alanı dışına düşer; ölçülen şey çözücünün hatası
   değil "hedef zaten erişilemezdi" olur.
3. Ters kinematik o pozu çözer.
4. Çözüm ileri kinematikle geri hesaplanır, hedefle karşılaştırılır.

İki tohumlama ilkesi AYNI hedefler üzerinde ölçülür, çünkü çözücünün hatası
tek bir sayı değildir — nereden başladığına bağlıdır:

- **uzak tohum:** kol başlangıç duruşundadır, hedefle ilgisi yoktur. Kolun
  çalışma alanının öbür ucundaki bir poza ilk gidişidir; zor durum.
- **yakın tohum:** kol hedef duruşun yakınındadır (ayardaki gürültü kadar).
  İnce yaklaşma anıdır — §3'teki 0.073 mm'lik "kol bileşeni" buradan gelir.

Hedef duruşun kendisiyle tohumlamak ölçülmez: o, cevabı çözücüye söylemektir.

BU SAYI SİMÜLASYONDANDIR. PyBullet çözücüsünün kendi tutarlılığını ölçer.
Gerçek koldaki kinematik hata buradan çıkmaz — o, kalibre edilmiş uzuv
uzunluklarıyla Faz 7'de ölçülür (PROJE.md §9). Buradaki sayı alt sınırdır.

Kol hareket etmez: bütün hesap kinematik ikiz üzerinde yapılır.
"""

from __future__ import annotations

import argparse
import logging
import random
import statistics
import sys
from pathlib import Path
from typing import Any, Sequence

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from common import ayarlar, fabrika  # noqa: E402
from common import log as loglama  # noqa: E402
from driver.base import IKCozumsuz, Poz, RobotDriver, SurucuHatasi  # noqa: E402

_kayitci = logging.getLogger("app.kinematik_olcum")

# Tohumlama ilkelerinin adları. Rapor anahtarlarında da bunlar kullanılır.
UZAK_TOHUM = "uzak_tohum"
YAKIN_TOHUM = "yakin_tohum"

# Çalışma alanı kırılımında kaç kuşak olacağı. Kuşak SINIRLARI sabit değildir:
# örneklenen yarıçapların dilimlerinden türetilir, böylece kuşaklar bu kola ve
# bu limitlere göre kendiliğinden oluşur.
KUSAK_SAYISI = 3


class Ilke:
    """Bir tohumlama ilkesinin biriktirilmiş sonuçları."""

    def __init__(self, ad: str) -> None:
        self.ad = ad
        self.konum_sapmalari_mm: list[float] = []
        self.yonelim_sapmalari_mrad: list[float] = []
        self.durus_sicramalari_rad: list[float] = []
        # Hedefin yarıçapı — kırılım için sapmalarla aynı sırada tutulur.
        self.yaricaplar_m: list[float] = []
        self.cozumsuz = 0
        self.tur = 0

    def basarili_kaydet(
        self,
        konum_sapmasi_m: float,
        yonelim_sapmasi_rad: float,
        durus_sicramasi_rad: float,
        yaricap_m: float,
    ) -> None:
        self.tur += 1
        self.konum_sapmalari_mm.append(konum_sapmasi_m * 1000.0)
        self.yonelim_sapmalari_mrad.append(yonelim_sapmasi_rad * 1000.0)
        self.durus_sicramalari_rad.append(durus_sicramasi_rad)
        self.yaricaplar_m.append(yaricap_m)

    def cozumsuz_kaydet(self) -> None:
        self.tur += 1
        self.cozumsuz += 1

    def cozumsuz_orani(self) -> float:
        return self.cozumsuz / self.tur if self.tur else 0.0

    def rapor(self) -> dict[str, Any]:
        rapor: dict[str, Any] = {
            "tur": self.tur,
            "cozumsuz": self.cozumsuz,
            "cozumsuz_orani": round(self.cozumsuz_orani(), 4),
        }
        rapor.update(_dagilim("konum_mm", self.konum_sapmalari_mm))
        rapor.update(_dagilim("yonelim_mrad", self.yonelim_sapmalari_mrad))
        rapor.update(_dagilim("durus_sicramasi_rad", self.durus_sicramalari_rad))
        return rapor

    def kusaklar(self) -> list[dict[str, Any]]:
        """Sapmayı hedefin yarıçapına göre kuşaklara böler.

        Tek ortalama, çözücünün nerede bozulduğunu gizler: çalışma alanının
        sınırındaki birkaç kötü poz binlerce iyi pozun içinde kaybolur.
        """
        if len(self.yaricaplar_m) < KUSAK_SAYISI:
            return []

        sirali = sorted(self.yaricaplar_m)
        # Kuşak sınırları örneklenen veriden gelir; kodda sabit mesafe yoktur.
        sinirlar = [
            sirali[len(sirali) * (sira + 1) // KUSAK_SAYISI - 1]
            for sira in range(KUSAK_SAYISI)
        ]

        kovalar: list[list[float]] = [[] for _ in range(KUSAK_SAYISI)]
        for yaricap, sapma in zip(self.yaricaplar_m, self.konum_sapmalari_mm):
            for sira, sinir in enumerate(sinirlar):
                if yaricap <= sinir:
                    kovalar[sira].append(sapma)
                    break

        cikti: list[dict[str, Any]] = []
        alt = sirali[0]
        for sira, kova in enumerate(kovalar):
            if kova:
                cikti.append(
                    {
                        "yaricap_alt_m": round(alt, 3),
                        "yaricap_ust_m": round(sinirlar[sira], 3),
                        "adet": len(kova),
                        "ortalama_mm": round(statistics.fmean(kova), 5),
                        "en_kotu_mm": round(max(kova), 5),
                    }
                )
            alt = sinirlar[sira]
        return cikti


def _dagilim(onek: str, degerler: Sequence[float]) -> dict[str, float]:
    """Ortalama / p95 / en kötü. Tek başına ortalama yanıltıcıdır."""
    if not degerler:
        return {}
    sirali = sorted(degerler)
    # p95 için indeks: en az bir eleman kalacak biçimde kırpılır.
    p95_indeks = min(len(sirali) - 1, int(len(sirali) * 0.95))
    return {
        f"{onek}_ortalama": round(statistics.fmean(sirali), 5),
        f"{onek}_p95": round(sirali[p95_indeks], 5),
        f"{onek}_en_kotu": round(sirali[-1], 5),
    }


def _rastgele_durus(
    limitler: Sequence[tuple[float, float]], uretici: random.Random
) -> list[float]:
    """Eklem limitleri içinde düzgün dağılımlı rastgele duruş."""
    return [uretici.uniform(alt, ust) for alt, ust in limitler]


def _yakin_tohum(
    durus: Sequence[float],
    limitler: Sequence[tuple[float, float]],
    gurultu_rad: float,
    uretici: random.Random,
) -> list[float]:
    """Hedef duruşun yakınındaki bir tohum. Limit dışına taşmaz."""
    return [
        min(ust, max(alt, aci + uretici.uniform(-gurultu_rad, gurultu_rad)))
        for aci, (alt, ust) in zip(durus, limitler)
    ]


def _durus_sicramasi_rad(cozum: Sequence[float], uretilen: Sequence[float]) -> float:
    """Çözümün, hedefi üreten duruştan eklem başına en büyük farkı.

    Hata DEĞİLDİR: aynı poza birden çok duruş çözüm olabilir ve çözücünün
    başka bir duruş bulması yanlış değildir. Ama gerçek kolda önemlidir —
    kol beklenmedik bir duruşa geçerek çevresine çarpabilir.
    """
    return max(abs(a - b) for a, b in zip(cozum, uretilen))


def _yaricap_m(poz: Poz) -> float:
    """Robot tabanı ekseninden yatay uzaklık."""
    x, y, _ = poz.konum_m
    return (x * x + y * y) ** 0.5


def _turu_olc(
    kol: RobotDriver,
    hedef: Poz,
    uretilen_durus: Sequence[float],
    tohum: Sequence[float],
    ilke: Ilke,
) -> None:
    """Tek hedefi tek tohumlama ilkesiyle çözer ve sonucu biriktirir."""
    try:
        cozum = kol.ters_kinematik(hedef, tohum_acilar_rad=tohum)
    except IKCozumsuz:
        # Hedefin erişilebilir olduğu KESİN — onu bir duruştan ürettik.
        # Buradaki her sayım çözücünün kendi başarısızlığıdır.
        ilke.cozumsuz_kaydet()
        return

    geri = kol.ileri_kinematik(cozum)
    ilke.basarili_kaydet(
        konum_sapmasi_m=geri.konum_farki_m(hedef),
        yonelim_sapmasi_rad=geri.aci_farki_rad(hedef),
        durus_sicramasi_rad=_durus_sicramasi_rad(cozum, uretilen_durus),
        yaricap_m=_yaricap_m(hedef),
    )


def tarama_yap(
    kol: RobotDriver,
    robot_cfg: dict[str, Any],
    tur_sayisi: int,
    rastgele_tohumu: int,
) -> dict[str, Ilke]:
    """Taramayı koşar ve ilke adına göre sonuçları döndürür.

    Testten de çağrılabilsin diye main()'den ayrıdır: aynı ölçüm hem araçta
    hem regresyon testinde koşar, iki ayrı uygulama olmaz.
    """
    limitler = kol.eklem_limitleri_rad()
    baslangic_durusu = list(ayarlar.al(robot_cfg, "robot.baslangic_eklem_acilari_rad"))
    gurultu_rad = float(ayarlar.al(robot_cfg, "ik.dogrulama.yakin_tohum_gurultusu_rad"))

    uretici = random.Random(rastgele_tohumu)
    ilkeler = {UZAK_TOHUM: Ilke(UZAK_TOHUM), YAKIN_TOHUM: Ilke(YAKIN_TOHUM)}

    for _ in range(tur_sayisi):
        uretilen_durus = _rastgele_durus(limitler, uretici)
        hedef = kol.ileri_kinematik(uretilen_durus)

        # İki ilke AYNI hedef üzerinde ölçülür; aradaki fark yalnız tohumdur.
        _turu_olc(kol, hedef, uretilen_durus, baslangic_durusu, ilkeler[UZAK_TOHUM])
        _turu_olc(
            kol,
            hedef,
            uretilen_durus,
            _yakin_tohum(uretilen_durus, limitler, gurultu_rad, uretici),
            ilkeler[YAKIN_TOHUM],
        )

    return ilkeler


def esikleri_degerlendir(ilkeler: dict[str, Ilke], robot_cfg: dict[str, Any]) -> list[str]:
    """Eşiği aşan ölçüleri döndürür. Boş liste = geçti.

    Eşikler ilke başına ayrıdır: uzak ve yakın tohumun çözümsüz oranları
    beş kat farklıdır, ortak bir eşik ikisinden birini işe yaramaz kılar.

    Eşik tanımlı değilse ölçüm yine raporlanır ve geçmiş sayılır — eşikler
    ilk kez ÖLÇTÜKTEN sonra yazılır.
    """
    esikler = ayarlar.varsa(robot_cfg, "ik.dogrulama.esikler", None)
    if not esikler:
        loglama.uyari(_kayitci, "esik_tanimsiz", sebep="ik.dogrulama.esikler bos")
        return []

    asanlar: list[str] = []
    for ad, ilke in ilkeler.items():
        ilke_esigi = ayarlar.al(esikler, ad)
        rapor = ilke.rapor()
        olculenler = (
            ("konum_mm_en_kotu", rapor.get("konum_mm_en_kotu", 0.0),
             float(ayarlar.al(ilke_esigi, "azami_konum_sapmasi_m")) * 1000.0),
            ("yonelim_mrad_en_kotu", rapor.get("yonelim_mrad_en_kotu", 0.0),
             float(ayarlar.al(ilke_esigi, "azami_yonelim_sapmasi_rad")) * 1000.0),
            ("cozumsuz_orani", rapor["cozumsuz_orani"],
             float(ayarlar.al(ilke_esigi, "azami_cozumsuz_orani"))),
        )
        for olcu, olculen, sinir in olculenler:
            if olculen > sinir:
                asanlar.append(f"{ad}.{olcu}: {olculen} > {sinir}")
                loglama.hata(
                    _kayitci, "esik_asildi", ilke=ad, olcu=olcu, olculen=olculen, sinir=sinir
                )
    return asanlar


def main() -> int:
    ayristirici = argparse.ArgumentParser(description="FK/IK doğrulaması (PROJE.md §8 adım 2)")
    ayristirici.add_argument("--tur", type=int, default=None, help="tur sayısı (ayarı ezer)")
    ayristirici.add_argument("--tohum", type=int, default=None, help="rastgele tohumu (ayarı ezer)")
    secenekler = ayristirici.parse_args()

    robot_cfg = ayarlar.yukle("robot.yaml")
    hucre_cfg = ayarlar.yukle("cell.yaml")
    loglama.kur(ayarlar.al(hucre_cfg, "log"))

    # Ölçüm penceresiz ve gerçek zamansız koşar; kol zaten hiç hareket etmiyor.
    hucre_cfg["simulasyon"]["gui"] = False
    hucre_cfg["simulasyon"]["gercek_zamanli"] = False

    tur_sayisi = secenekler.tur or int(ayarlar.al(robot_cfg, "ik.dogrulama.tur_sayisi"))
    rastgele_tohumu = (
        secenekler.tohum
        if secenekler.tohum is not None
        else int(ayarlar.al(robot_cfg, "ik.dogrulama.rastgele_tohumu"))
    )

    kol = fabrika.robot_surucusu_yap(robot_cfg, hucre_cfg)
    kol.baglan()
    loglama.olay(
        _kayitci, "kinematik_olcum_basladi", tur=tur_sayisi, rastgele_tohumu=rastgele_tohumu
    )

    try:
        ilkeler = tarama_yap(kol, robot_cfg, tur_sayisi, rastgele_tohumu)
    except SurucuHatasi as hatasi:
        loglama.hata(
            _kayitci, "kinematik_olcum_kesildi", sebep=type(hatasi).__name__, mesaj=str(hatasi)
        )
        return 1
    finally:
        kol.kes()

    for ad in (UZAK_TOHUM, YAKIN_TOHUM):
        ilke = ilkeler[ad]
        loglama.olay(_kayitci, "ilke_sonucu", ilke=ad, **ilke.rapor())
        for kusak in ilke.kusaklar():
            loglama.olay(_kayitci, "kusak_sonucu", ilke=ad, **kusak)

    return 1 if esikleri_degerlendir(ilkeler, robot_cfg) else 0


if __name__ == "__main__":
    raise SystemExit(main())
