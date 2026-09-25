"""Senaryo koşucusu — tarifteki yetenekleri dizer ve sapmayı ölçer.

Bu dosyada **tek bir koordinat sayısı yoktur**. Nereye gidileceği görüntüden,
nasıl gidileceği tariften gelir. PROJE.md §4'ün "uygulama kodunda sabit
koordinat" yasağının sınavı budur: `git(0.3, 0.2, 0.1)` yazıldığı an ikinci
müşteride kod forklanmış olur.

Ölçtüğü şey §3'ün BİRİNCİL ölçütüdür: uç indiğinde delik merkezinden sapma.
Sayı tek başına yetmez, bileşenlerine ayrılır:

    toplam  = uç TCP'si (fiili)  ↔ gerçek delik merkezi
    ├─ hedef bileşeni = hedef poz ↔ gerçek delik merkezi   (görüntü hatası)
    └─ kol bileşeni   = uç TCP'si ↔ hedef poz              (kinematik+kontrol)

Ayrım olmazsa sapma büyüdüğünde nereye bakılacağı bilinmez.

Gerçek delik konumları YALNIZCA ölçüm içindir; senaryonun kendisi onları
görmez (sim/sahne.py dosya başındaki nota bakınız).
"""

from __future__ import annotations

import argparse
import logging
import math
import statistics
import sys
from collections import Counter
from pathlib import Path
from typing import Any, Optional

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from common import ayarlar, fabrika, parca_modeli  # noqa: E402
from common import log as loglama  # noqa: E402
from driver.base import SurucuHatasi  # noqa: E402
from yetenek import cevrim  # noqa: E402
from yetenek import kapi as kapi_modulu  # noqa: E402
from yetenek import koruma as koruma_modulu
from yetenek.hucre import Hucre  # noqa: E402

_kayitci = logging.getLogger("app.senaryo")


class Sonuc:
    """Bir senaryo koşusunun biriktirilmiş ölçümleri."""

    def __init__(self) -> None:
        self.tur = 0
        self.tamamlanan_tur = 0
        self.tarama_basarisiz = 0

        # §3 birincil ölçüt ve bileşenleri (mm) — hepsi YATAY
        self.toplam_sapmalar: list[float] = []
        self.hedef_bilesenleri: list[float] = []
        self.kol_bilesenleri: list[float] = []

        # DİKEY bileşen (mm), İŞARETLİ: negatif = plakaya bastırıyor,
        # pozitif = hedefe değmemiş. Yatay ölçütün yerine değil YANINA
        # tutulur — §3'teki bütün geçmiş sayılar yatay ve ölçüt
        # değiştirilirse hiçbiri eskisiyle karşılaştırılamaz.
        # İşaret korunur: ortalaması alınırken bastırma ile değmeme
        # birbirini götürmesin diye en derin ve en yüksek AYRI raporlanır.
        self.dikey_sapmalar: list[float] = []

        self.delik_sureleri_s: list[float] = []
        self.tur_sureleri_s: list[float] = []
        self.dokunus = 0
        self.basarisiz_dokunus = 0
        self.sebepler: Counter = Counter()
        # Hedef olmaması gereken bir deliğe gidildi mi — sapma ölçüsünde
        # ASLA görünmeyecek, ama üretimde parçayı bozacak hata.
        self.yanlis_delige_gidildi = 0
        # Uç indi ama yakınında gerçek bir delik yok: tarif hayalet delik
        # içeriyor olabilir. Sapma ortalamasında GÖRÜNMEZ (o iniş hiç
        # sayılmaz), o yüzden ayrıca sayılır.
        self.eslesmeyen_dokunus = 0

    def rapor(self) -> dict[str, Any]:
        if not self.toplam_sapmalar:
            return {"durum": "hicbir delige inilmedi", "tur": self.tur}
        return {
            "tur": self.tur,
            "tamamlanan_tur": self.tamamlanan_tur,
            "tarama_basarisiz": self.tarama_basarisiz,
            "dokunus": self.dokunus,
            "basarisiz_dokunus": self.basarisiz_dokunus,
            "yanlis_delige_gidildi": self.yanlis_delige_gidildi,
            "eslesmeyen_dokunus": self.eslesmeyen_dokunus,
            "sebepler": dict(self.sebepler),
            # --- §3 birincil ölçüt ---
            "toplam_ortalama_sapma_mm": _yuvarla(self.toplam_sapmalar, statistics.mean),
            "toplam_medyan_sapma_mm": _yuvarla(self.toplam_sapmalar, statistics.median),
            "toplam_en_kotu_sapma_mm": _yuvarla(self.toplam_sapmalar, max),
            # --- bileşenler ---
            "hedef_ortalama_mm": _yuvarla(self.hedef_bilesenleri, statistics.mean),
            "hedef_en_kotu_mm": _yuvarla(self.hedef_bilesenleri, max),
            "kol_ortalama_mm": _yuvarla(self.kol_bilesenleri, statistics.mean),
            "kol_en_kotu_mm": _yuvarla(self.kol_bilesenleri, max),
            # --- DİKEY bileşen (işaretli; negatif = bastırma) ---
            "dikey_ortalama_mm": _yuvarla(self.dikey_sapmalar, statistics.mean),
            "dikey_en_derin_mm": _yuvarla(self.dikey_sapmalar, min),
            "dikey_en_yuksek_mm": _yuvarla(self.dikey_sapmalar, max),
            "dikey_mutlak_en_kotu_mm": _yuvarla(
                [abs(deger) for deger in self.dikey_sapmalar], max
            ),
            "bastiran_inis": sum(1 for deger in self.dikey_sapmalar if deger < 0.0),
            # --- ikincil ölçütler (§3) ---
            "delik_basina_sure_s": _yuvarla(self.delik_sureleri_s, statistics.mean, 2),
            "tur_suresi_s": _yuvarla(self.tur_sureleri_s, statistics.mean, 2),
            # Dağılım: --sabit-parca ile koşulduğunda tekrarlanabilirliktir.
            "sapma_std_mm": round(statistics.pstdev(self.toplam_sapmalar), 4)
            if len(self.toplam_sapmalar) > 1
            else None,
        }


def main(argv: Optional[list[str]] = None) -> int:
    secenekler = _secenekleri_oku(argv)

    robot_cfg = ayarlar.yukle("robot.yaml")
    hucre_cfg = ayarlar.yukle("cell.yaml")
    vision_cfg = ayarlar.yukle("vision.yaml")
    senaryo_cfg = ayarlar.yukle(secenekler.senaryo)
    loglama.kur(ayarlar.al(hucre_cfg, "log"))

    # Senaryo penceresiz koşar; GUI istenirse ayardan değil bayraktan gelir
    # çünkü bu bir ölçüm koşusudur, gösteri değil.
    hucre_cfg["simulasyon"]["gui"] = secenekler.gui
    hucre_cfg["simulasyon"]["gercek_zamanli"] = secenekler.gui

    kol = fabrika.robot_surucusu_yap(robot_cfg, hucre_cfg)
    kol.baglan()
    kamera = fabrika.kamera_yap(hucre_cfg, kol)
    kamera.baglan()
    parca_sahnesi = fabrika.parca_sahnesi_yap(hucre_cfg, kol)
    if parca_sahnesi is None:
        loglama.hata(_kayitci, "olcum_yapilamaz", sebep="gercek_hucrede_gercek_konum_yok")
        return 1

    # Parça tarifi normalde senaryodan gelir; --parca onu geçersiz kılar.
    # Öğretme modunun ürettiği tarifi sınamanın yolu budur (Faz B, B3):
    # SAHNE gerçek plakayı koyar (cell.yaml'dan), SİSTEM öğretilmiş tarifle
    # onu bulmaya çalışır. İkisinin ayrı olması testin bütün anlamı —
    # aynı dosya olsaydı sistem kendi kendini doğrulamış olurdu.
    parca_cfg = ayarlar.yukle(
        secenekler.parca or ayarlar.al(senaryo_cfg, "senaryo.parca")
    )
    hucre = Hucre(
        kol=kol,
        kamera=kamera,
        dedektor=fabrika.dedektor_yap(vision_cfg, parca_cfg, hucre_cfg),
        model=parca_modeli.yukle(parca_cfg),
        robot_cfg=robot_cfg,
        hucre_cfg=hucre_cfg,
        vision_cfg=vision_cfg,
        # Kapı TARİFTEN kurulur: müdahale sınıfı bir hatada operatörsüz
        # koşunun ne yapacağını senaryo söyler (senaryo.otomatik_cevap).
        kapi=kapi_modulu.ayardan(senaryo_cfg),
    )

    sonuc = Sonuc()
    loglama.olay(
        _kayitci,
        "senaryo_basladi",
        ad=ayarlar.al(senaryo_cfg, "senaryo.ad"),
        tur=secenekler.tur,
    )

    try:
        # Tekrarlanabilirlik ölçümünde parça SABİT durur. Doğruluk ile
        # tekrarlanabilirlik farklı şeylerdir (PROJE.md §15): kamera
        # doğruluğu düzeltir, tekrarlanabilirliği DÜZELTEMEZ. Parça
        # oynarken ölçülen dağılım ikisinin toplamıdır; ayırmak için
        # fikstürsüzlüğü kapatmak gerekir.
        sabit_poz = parca_sahnesi.yerlestir() if secenekler.sabit_parca else None
        for _ in range(secenekler.tur):
            sonuc.tur += 1
            parca_sahnesi.yerlestir(sabit_poz)
            _turu_kos(hucre, senaryo_cfg, parca_sahnesi, sonuc)
    except SurucuHatasi as hatasi:
        loglama.hata(
            _kayitci, "senaryo_kesildi", sebep=type(hatasi).__name__, mesaj=str(hatasi)
        )
        return 1
    finally:
        kamera.kes()
        kol.kes()

    rapor = sonuc.rapor()
    koruma_modulu.bosluk_raporu(hucre.koruma)
    loglama.olay(_kayitci, "senaryo_bitti", **rapor)
    return _hedefi_degerlendir(rapor, vision_cfg, senaryo_cfg)


def _turu_kos(hucre: Hucre, senaryo_cfg: dict, parca_sahnesi: Any, sonuc: Sonuc) -> None:
    """Bir tur koşar ve ÖLÇÜMÜ ekler.

    Çevrimin kendisi yetenek/cevrim.py'dedir ve gerçek delik konumlarını
    görmez; ölçüm burada, sonucun üstüne eklenir. Ayrım sayesinde operatör
    ekranı (app/panel.py) aynı çevrimi ölçüm olmadan koşabiliyor — gerçek
    hücrede ölçülecek bir "gerçek konum" yoktur.
    """
    tur = cevrim.bir_tur_kos(hucre, senaryo_cfg)

    if tur.basarisiz_tarama is not None:
        sonuc.tarama_basarisiz += 1
        sonuc.sebepler[tur.basarisiz_tarama.sebep] += 1
        return

    for kayit in tur.dolasmalar:
        _dokunuslari_olc(
            kayit.dolasma, kayit.tarama, parca_sahnesi, sonuc, hucre.vision_cfg
        )

    if tur.tamamlandi:
        sonuc.tamamlanan_tur += 1
        sonuc.tur_sureleri_s.append(tur.tur_suresi_s)


def _dokunuslari_olc(
    dolasma: Any, tarama_sonucu: Any, parca_sahnesi: Any, sonuc: Sonuc, vision_cfg: dict
) -> None:
    """Her inişi §3'ün birincil ölçütüne çevirir.

    Gerçek delik konumları buradan okunur — senaryonun kendisi onları
    görmez. Bu ayrım şart: ölçüm için gereken bilgiyi karar yoluna sokmak,
    simülasyonda çalışıp gerçekte çalışmayan bir sistem üretir.

    Gerçek delik ADA göre değil KONUMA göre bulunur. Ad tabanlı eşleme,
    tarifin sahneyle aynı delik adlarını kullanmasını şart koşar; öğretme
    modunun ürettiği tarifte (Faz B) adlar `delik_0`, `delik_1`... olur ve
    sahnenin `vida_0_0` adlarını tutmaz — tutması da BEKLENMEZ, öğretme
    sahnenin iç adlarını bilmez ve bilmemelidir. Ad eşlemesi kullanıldığında
    bu sessizce "hiçbir deliğe inilmedi" olarak görünüyordu: kol aslında üç
    deliğe de inmişti, ölçüm onları tanıyamadı (ölçüldü).
    """
    gercekler = parca_sahnesi.delikler()
    hedef_pozlari = {hedef.model_adi: hedef.poz_dunyada for hedef in tarama_sonucu.hedefler}
    eslesme_kati = float(ayarlar.al(vision_cfg, "olcum.eslesme_yaricap_kati"))

    for dokunus in dolasma.dokunuslar:
        sonuc.dokunus += 1
        sonuc.sebepler[dokunus.sebep] += 1
        if not dokunus.basarili:
            sonuc.basarisiz_dokunus += 1
            continue

        gercek = _gercek_deligi_bul(dokunus, gercekler, eslesme_kati)
        if gercek is None:
            sonuc.eslesmeyen_dokunus += 1
            continue

        # Hedef olmaması gereken bir deliğe gidildi mi.
        if gercek.durum != "bos" or gercek.tip != "vida":
            sonuc.yanlis_delige_gidildi += 1

        gercek_xy = gercek.merkez_pozu_dunyada.konum_m[:2]
        uc_xy = dokunus.uc_pozu_dunyada.konum_m[:2]
        hedef_poz = hedef_pozlari.get(dokunus.model_adi)

        sonuc.toplam_sapmalar.append(math.dist(uc_xy, gercek_xy) * 1000.0)
        sonuc.kol_bilesenleri.append(dokunus.sapma_m * 1000.0)
        sonuc.dikey_sapmalar.append(dokunus.dikey_sapma_m * 1000.0)
        if hedef_poz is not None:
            sonuc.hedef_bilesenleri.append(
                math.dist(hedef_poz.konum_m[:2], gercek_xy) * 1000.0
            )
        sonuc.delik_sureleri_s.append(dokunus.sure_s)


def _gercek_deligi_bul(dokunus: Any, gercekler: Any, eslesme_kati: float) -> Any:
    """Ucun indiği noktaya en yakın gerçek deliği bulur.

    Eşik delik yarıçapının katıdır (config/vision.yaml: olcum.eslesme_yaricap_kati).
    Bu bir KALİTE ölçütü değil EŞLEME ölçütüdür: "bu iniş hangi deliğe aitti"
    sorusunu cevaplar, "iyi mi" sorusunu değil. Kalite ayrıca ölçülür — ikisi
    karıştırılırsa kötü bir sistem her inişi bir deliğe eşleyip iyi görünür.
    """
    uc_xy = dokunus.uc_pozu_dunyada.konum_m[:2]
    en_yakin, en_yakin_uzaklik = None, float("inf")
    for delik in gercekler:
        uzaklik = math.dist(uc_xy, delik.merkez_pozu_dunyada.konum_m[:2])
        if uzaklik < en_yakin_uzaklik:
            en_yakin, en_yakin_uzaklik = delik, uzaklik

    if en_yakin is None:
        return None
    return en_yakin if en_yakin_uzaklik <= en_yakin.cap_m / 2.0 * eslesme_kati else None


def cevrim_suresi_asildi_mi(
    rapor: dict[str, Any], senaryo_cfg: dict
) -> Optional[float]:
    """Çevrim süresi regresyon sınırını aştı mı; aştıysa SINIRI döner.

    Sınır bir HEDEF DEĞİL (§3'ün hedef alanı boş ve öyle kalıyor — onu ilk
    gerçek işin şartnamesi belirleyecek). Yaptığı iş BOZULMAYI yakalamak:
    doğrusal hızı düşüren, yaklaşma yüksekliğini artıran ya da yola bir adım
    ekleyen bir değişiklik çevrim süresini uzatır ve bu bugüne kadar hiçbir
    yerde görünmüyordu — araç sayıyı basıyor, kimse bakmıyordu.

    Süre DUVAR SAATİ DEĞİL, sürücünün kendi zaman damgasından geliyor
    (yetenek/dolasma.py), yani simülasyonda adım sayısı x dt. Makineden ve
    CI yükünden bağımsız; iki ayrı koşu birebir aynı sayıyı veriyor.
    """
    sinir = ayarlar.varsa(senaryo_cfg, "senaryo.azami_delik_basina_sure_s")
    olculen = rapor.get("delik_basina_sure_s")
    if sinir is None or olculen is None:
        return None
    return float(sinir) if float(olculen) > float(sinir) else None


def _hedefi_degerlendir(
    rapor: dict[str, Any], vision_cfg: dict, senaryo_cfg: dict
) -> int:
    """Hedefe ulaşıldı mı — çıkış kodu bunu bildirir."""
    if "toplam_ortalama_sapma_mm" not in rapor:
        return 1

    hedef_ort = float(ayarlar.al(vision_cfg, "olcum.hedef_ortalama_sapma_mm"))
    hedef_kotu = float(ayarlar.al(vision_cfg, "olcum.hedef_en_kotu_sapma_mm"))
    asilan_sinir = cevrim_suresi_asildi_mi(rapor, senaryo_cfg)
    tuttu = (
        rapor["toplam_ortalama_sapma_mm"] <= hedef_ort
        and rapor["toplam_en_kotu_sapma_mm"] <= hedef_kotu
        and rapor["basarisiz_dokunus"] == 0
        and rapor["tarama_basarisiz"] == 0
        and rapor["yanlis_delige_gidildi"] == 0
        and rapor["eslesmeyen_dokunus"] == 0
        and asilan_sinir is None
    )
    loglama.olay(
        _kayitci,
        "hedef_degerlendirmesi",
        tuttu=tuttu,
        hedef_ortalama_mm=hedef_ort,
        hedef_en_kotu_mm=hedef_kotu,
        cevrim_suresi_siniri_s=asilan_sinir if asilan_sinir is not None else "-",
    )
    return 0 if tuttu else 1


def _yuvarla(degerler: list[float], islev, basamak: int = 4):
    """Boş listede None — "ölçülmedi" ile "sıfır çıktı" karışmasın."""
    return round(islev(degerler), basamak) if degerler else None


def _secenekleri_oku(argv: Optional[list[str]]) -> argparse.Namespace:
    ayristirici = argparse.ArgumentParser(description="Senaryo koşucusu ve sapma ölçümü")
    ayristirici.add_argument(
        "--tur", type=int, default=5,
        help="kaç tur koşulacak (her tur parçayı yeni bir poza koyar)",
    )
    ayristirici.add_argument(
        "--senaryo", default="senaryo/delik_dolasma.yaml", help="senaryo tarif dosyası",
    )
    ayristirici.add_argument(
        "--parca",
        help="parça tarifini senaryodakinin yerine buradan al (ör. öğretilmiş tarif)",
    )
    ayristirici.add_argument(
        "--gui", action="store_true", help="pencere aç ve gerçek zamanlı koş (gösteri)",
    )
    ayristirici.add_argument(
        "--sabit-parca", action="store_true",
        help="parçayı her turda aynı poza koy (TEKRARLANABİLİRLİK ölçümü: "
             "fikstürsüzlük kapatılır, yalnız kol ölçülür)",
    )
    return ayristirici.parse_args(argv)


if __name__ == "__main__":
    sys.exit(main())
