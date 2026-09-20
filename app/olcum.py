"""Dedektör sapma ölçümü — PROJE.md §3'ün birincil ölçütünü sayıya çevirir.

Kol bir tarama pozuna gider, kamera bakar, dedektör çalışır ve bulunan delik
merkezleri gerçek delik merkezleriyle karşılaştırılır. Çıktı milimetredir:
"simülasyonda güzel çalışıyor" değil, "100 turda ortalama 0.09 mm, en kötü
0.28 mm".

HIZ NOTU: kol her turda hareket ettirilmez. Bir kez tarama pozuna gider, sonra
parça ışınlanarak yeni yerleşimlere konur. Yüz tur böylece dakikalar yerine
saniyeler sürer. Bakış geometrisine körleşmemek için ayardaki bütün tarama
pozları sırayla dolaşılır.

Ölçüm yalnızca simülasyonda yapılabilir: gerçek delik konumlarını bilmek
gerekir. Gerçek hücrede bu sayı komparatörle üretilir (PROJE.md §9).
"""

from __future__ import annotations

import argparse
import dataclasses
import logging
import statistics
import sys
from pathlib import Path
from typing import Any, Optional, Sequence

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from common import ayarlar, fabrika  # noqa: E402
from common import log as loglama  # noqa: E402
from driver.base import DurumKodu, Poz, RobotDriver, SurucuHatasi  # noqa: E402
from driver.camera import Camera  # noqa: E402
from vision.detector import TIP_DELIK, TIP_PARCA, Detector, Tespit  # noqa: E402
from vision import eslestirici  # noqa: E402
from common import parca_modeli  # noqa: E402
from common.parca_modeli import ParcaModeli  # noqa: E402
from kinematics import cerceveler  # noqa: E402
from yetenek import hedefler as hedef_secici  # noqa: E402

_kayitci = logging.getLogger("app.olcum")


class Sonuc:
    """Bir ölçüm koşusunun biriktirilmiş sonuçları."""

    def __init__(self) -> None:
        self.sapmalar_mm: list[float] = []
        self.eksenden_uzakliklar_mm: list[float] = []
        # Plaka sapması YATAY ölçülür. Eskiden 3B mesafe alınıyordu ve
        # ölçülen 3.0 mm'nin tamamı z farkından geliyordu: dedektör plaka
        # pozunu delik ağzının bulunduğu ÜST YÜZEYDE raporlar, gerçek değer
        # ise parça MERKEZİDİR — arada tam yarım kalınlık (3 mm) vardır.
        # Yani ölçülen şey dedektörün hatası değil, iki farklı noktanın
        # karşılaştırılmasıydı. Yatay bileşen 0.008 mm çıkıyor.
        self.plaka_yatay_sapmalari_mm: list[float] = []
        self.plaka_aci_sapmalari_derece: list[float] = []
        self.kacirilan = 0
        self.yanlis_tespit = 0
        self.yanlis_siniflandirma = 0
        self.gercek_delik = 0

        # --- model eşleştirme metrikleri ---
        self.oturtma_sayisi = 0
        self.oturtma_gecersiz = 0
        self.oturtma_belirsiz = 0
        self.kimlik_dogru = 0
        self.kimlik_toplam = 0
        self.oturtulmus_sapmalar_mm: list[float] = []
        self.oturtma_artiklari_mm: list[float] = []
        self.oturtma_yatay_sapmalari_mm: list[float] = []
        self.oturtma_aci_sapmalari_derece: list[float] = []
        self.eksik_bildirilen = 0
        self.eslesmeyen_tespit = 0
        self.hedef_sayisi = 0
        self.hedef_hatali = 0

    def rapor(self) -> dict[str, Any]:
        if not self.sapmalar_mm:
            return {"durum": "hicbir delik eslenmedi"}
        return {
            "eslenen_delik": len(self.sapmalar_mm),
            "gercek_delik": self.gercek_delik,
            "kacirilan": self.kacirilan,
            "yanlis_tespit": self.yanlis_tespit,
            "yanlis_siniflandirma": self.yanlis_siniflandirma,
            "ortalama_sapma_mm": round(statistics.mean(self.sapmalar_mm), 3),
            "medyan_sapma_mm": round(statistics.median(self.sapmalar_mm), 3),
            "en_kotu_sapma_mm": round(max(self.sapmalar_mm), 3),
            "plaka_ortalama_yatay_sapma_mm": _yuvarla(
                self.plaka_yatay_sapmalari_mm, statistics.mean
            ),
            "plaka_en_kotu_aci_sapmasi_derece": _yuvarla(
                self.plaka_aci_sapmalari_derece, max
            ),
            # --- model eşleştirme ---
            "oturtma": self.oturtma_sayisi,
            "oturtma_gecersiz": self.oturtma_gecersiz,
            "oturtma_belirsiz": self.oturtma_belirsiz,
            "kimlik_dogrulugu_yuzde": round(
                100.0 * self.kimlik_dogru / self.kimlik_toplam, 2
            )
            if self.kimlik_toplam
            else None,
            "oturtulmus_ortalama_sapma_mm": _yuvarla(
                self.oturtulmus_sapmalar_mm, statistics.mean
            ),
            "oturtulmus_en_kotu_sapma_mm": _yuvarla(self.oturtulmus_sapmalar_mm, max),
            "oturtma_ortalama_artik_mm": _yuvarla(
                self.oturtma_artiklari_mm, statistics.mean
            ),
            "oturtma_parca_yatay_sapma_mm": _yuvarla(
                self.oturtma_yatay_sapmalari_mm, statistics.mean
            ),
            "oturtma_parca_aci_sapmasi_derece": _yuvarla(
                self.oturtma_aci_sapmalari_derece, max
            ),
            "eksik_bildirilen": self.eksik_bildirilen,
            "eslesmeyen_tespit": self.eslesmeyen_tespit,
            "hedef": self.hedef_sayisi,
            "hedef_hatali": self.hedef_hatali,
        }


def _yuvarla(degerler: list[float], islev, basamak: int = 4):
    """Boş listede None döner — "ölçülmedi" ile "sıfır çıktı" karışmasın."""
    return round(islev(degerler), basamak) if degerler else None


def main(argv: Optional[list[str]] = None) -> int:
    secenekler = _secenekleri_oku(argv)

    robot_cfg = ayarlar.yukle("robot.yaml")
    hucre_cfg = ayarlar.yukle("cell.yaml")
    vision_cfg = ayarlar.yukle("vision.yaml")
    loglama.kur(ayarlar.al(hucre_cfg, "log"))

    # --parca SAHNENİN parçasını değiştirir, yalnız modeli değil: dedektör,
    # eşleştirici ve sahne aynı tarifi görmek zorunda. Yalnız model
    # değiştirilseydi dedektör yanlış ölçüde plaka arar ve bütün tespit
    # sessizce boşa düşerdi.
    if secenekler.parca:
        hucre_cfg["hucre"]["parca"]["tanim_dosyasi"] = secenekler.parca

    # Ölçüm penceresiz ve gerçek zamansız koşar: yüz turu duvar saatine
    # yaslanarak beklemenin bir anlamı yok.
    hucre_cfg["simulasyon"]["gui"] = False
    hucre_cfg["simulasyon"]["gercek_zamanli"] = False

    kol = fabrika.robot_surucusu_yap(robot_cfg, hucre_cfg)
    kol.baglan()
    kamera = fabrika.kamera_yap(hucre_cfg, kol)
    kamera.baglan()

    parca_sahnesi = fabrika.parca_sahnesi_yap(hucre_cfg, kol)
    if parca_sahnesi is None:
        loglama.hata(_kayitci, "olcum_yapilamaz", sebep="gercek_hucrede_gercek_konum_bilinmiyor")
        return 1

    parca_cfg = ayarlar.yukle(ayarlar.al(hucre_cfg, "hucre.parca.tanim_dosyasi"))
    dedektor = fabrika.dedektor_yap(vision_cfg, parca_cfg, hucre_cfg)
    # Eşleştiricinin oturtacağı model. Sahne de aynı modeli okur; tarif tek
    # yerden geldiği için ölçüm ile sahne asla ayrışmaz.
    model = parca_modeli.yukle(parca_cfg)

    # ÖLÇÜM SEÇENEĞİ, üretim davranışı değil: yönelim öncelini kaldırıp
    # kimlik belirsizliğinin ne sıklıkla kalktığını ölçmek için. Simetrik
    # bir parçada öncel yoksa eşleştirici belirsizliği RAPORLAR, uydurmaz
    # (vision/eslestirici.py, _yaw_kabul) — ölçülen şey o raporun sıklığıdır.
    if secenekler.yaw_onceli_yok:
        model = dataclasses.replace(model, yaw_araligi_rad=None)
        loglama.olay(_kayitci, "yaw_onceli_kaldirildi", parca=model.ad)

    # Tur sayısı ayardan gelir (§3 koşusu 100 tur). `--tur` yalnız onu EZER
    # ve varsayılanı yoktur: CI'ın bu aracı kısa modda kapı olarak koşması
    # için var. Kısa koşu §3 rakamı ÜRETMEZ — ölçüm günlüğüne yazılacak sayı
    # her zaman tam koşudan gelir; buradaki iş bozulmayı yakalamaktır.
    tur_sayisi = int(
        secenekler.tur
        if secenekler.tur is not None
        else ayarlar.al(vision_cfg, "olcum.tur_sayisi")
    )
    eslesme_kati = float(ayarlar.al(vision_cfg, "olcum.eslesme_yaricap_kati"))
    tarama_pozlari = ayarlar.al(hucre_cfg, "tarama.pozlar")

    bekleme_s = float(ayarlar.al(hucre_cfg, "tarama.bekleme_s"))

    sonuc = Sonuc()
    loglama.olay(_kayitci, "olcum_basladi", tur=tur_sayisi, tarama_pozu=len(tarama_pozlari))

    try:
        # Dış döngü tarama pozu, iç döngü tur. Bu sıralama kasıtlı: kol her
        # tarama pozuna BİR kez gider, turlar parça ışınlanarak dönülür.
        # Ters sıralama (her turda kolu yeniden götürmek) aynı ölçümü onlarca
        # kat yavaş yapıyor, üstelik hiçbir şey kazandırmıyor.
        for poz_sirasi, tarama in enumerate(tarama_pozlari):
            tur_payi = _tur_payi(tur_sayisi, len(tarama_pozlari), poz_sirasi)
            if tur_payi == 0:
                continue

            if not _tarama_pozuna_git(kol, robot_cfg, tarama, bekleme_s):
                sonuc.kacirilan += tur_payi * len(parca_sahnesi.delikler())
                continue

            for _ in range(tur_payi):
                parca_sahnesi.yerlestir()
                _turu_olc(
                    dedektor, kamera, parca_sahnesi, sonuc, eslesme_kati, model, vision_cfg
                )
    except SurucuHatasi as hatasi:
        loglama.hata(_kayitci, "olcum_kesildi", sebep=type(hatasi).__name__, mesaj=str(hatasi))
        return 1
    finally:
        kamera.kes()
        kol.kes()

    rapor = sonuc.rapor()
    loglama.olay(_kayitci, "olcum_bitti", **rapor)
    return _hedefi_degerlendir(rapor, vision_cfg)


def _tur_payi(tur_sayisi: int, poz_sayisi: int, poz_sirasi: int) -> int:
    """Turları tarama pozlarına eşit böler; artan turlar ilk pozlara dağıtılır."""
    return tur_sayisi // poz_sayisi + (1 if poz_sirasi < tur_sayisi % poz_sayisi else 0)


def _tarama_pozuna_git(
    kol: RobotDriver,
    robot_cfg: dict,
    tarama: dict,
    bekleme_s: float,
) -> bool:
    """Kolu tarama pozuna götürür.

    Önce başlangıç duruşuna dönülür. Ters kinematik yerel bir çözücüdür ve
    mevcut eklem durumundan tohumlanır; bir tarama pozundan diğerine doğrudan
    geçildiğinde bilek limite dayanıp çözüm bulunamayabiliyor (ölçüldü).
    Bilinen bir duruştan gitmek diziyi belirlenimci kılar.
    """
    kol.eklem_git(ayarlar.al(robot_cfg, "robot.baslangic_eklem_acilari_rad"))
    while not kol.bitti_mi():
        pass

    hedef = Poz.rpy_den(ayarlar.al(tarama, "konum_m"), ayarlar.al(tarama, "rpy_rad"))
    kol.poz_git(hedef)
    while not kol.bitti_mi():
        pass

    if kol.durum_al().durum is not DurumKodu.HAZIR:
        loglama.uyari(_kayitci, "tarama_pozuna_gidilemedi", ad=ayarlar.al(tarama, "ad"))
        return False

    if bekleme_s > 0.0:
        baslangic = kol.durum_al().zaman_damgasi_s
        while kol.durum_al().zaman_damgasi_s - baslangic < bekleme_s:
            pass
    return True


def _turu_olc(
    dedektor: Detector,
    kamera: Camera,
    parca_sahnesi: Any,
    sonuc: Sonuc,
    eslesme_kati: float,
    model: ParcaModeli,
    vision_cfg: dict,
) -> None:
    """Tek bir turu ölçer ve sonuçları biriktirir."""
    # Poz ve kare aynı anda alınır; arası açılırsa dünya koordinatları kayar.
    kamera_pozu_dunyada = kamera.poz_al_dunyada()
    kare = kamera.kare_al()
    tespitler = dedektor.bul(kare, kamera.ic_parametreler(), kamera_pozu_dunyada)

    gercek_delikler = list(parca_sahnesi.delikler())
    sonuc.gercek_delik += len(gercek_delikler)

    for tespit in tespitler:
        if tespit.tip == TIP_PARCA:
            gercek_parca = parca_sahnesi.parca_pozu_dunyada()
            # Yatay ölçülür: z karşılaştırması iki farklı noktayı (üst yüzey
            # ile parça merkezi) kıyaslamak olurdu, dosya başındaki nota bak.
            sonuc.plaka_yatay_sapmalari_mm.append(
                _yatay_uzaklik_m(tespit.poz_dunyada, gercek_parca) * 1000.0
            )
            sonuc.plaka_aci_sapmalari_derece.append(
                abs(_yaw_farki_derece(tespit.poz_dunyada, gercek_parca))
            )

    delik_tespitleri = [t for t in tespitler if t.tip == TIP_DELIK]
    eslesenler: set[str] = set()

    for tespit in delik_tespitleri:
        en_yakin, uzaklik_m = _en_yakin_gercek(tespit, gercek_delikler)
        if en_yakin is None:
            sonuc.yanlis_tespit += 1
            continue

        # Eşleme yarıçapı bir KALİTE ölçütü değil, "bu tespit hangi deliğe ait"
        # sorusunun cevabıdır. Gevşek olması kasıtlı; kalite ayrı raporlanıyor.
        if uzaklik_m > (en_yakin.cap_m / 2.0) * eslesme_kati:
            sonuc.yanlis_tespit += 1
            continue

        eslesenler.add(en_yakin.ad)
        sonuc.sapmalar_mm.append(uzaklik_m * 1000.0)
        sonuc.eksenden_uzakliklar_mm.append(
            _eksenden_uzaklik_mm(en_yakin, kamera_pozu_dunyada)
        )
        if tespit.durum() != en_yakin.durum:
            sonuc.yanlis_siniflandirma += 1

    sonuc.kacirilan += sum(1 for d in gercek_delikler if d.ad not in eslesenler)

    _oturtmayi_olc(tespitler, gercek_delikler, parca_sahnesi, sonuc, model, vision_cfg)


def _oturtmayi_olc(
    tespitler: Sequence[Tespit],
    gercek_delikler: Sequence[Any],
    parca_sahnesi: Any,
    sonuc: Sonuc,
    model: ParcaModeli,
    vision_cfg: dict,
) -> None:
    """Model eşleştirmesini ölçer: kimlik, poz, sqrt(n) kazancı, eksik delik.

    Ham tespit metrikleri (yukarıda) KORUNUR. İkisi yan yana durmalı ki
    eşleştirmenin ne kattığı görülebilsin ve dedektörde bir gerileme
    olduğunda oturtmanın arkasına saklanmasın.
    """
    oturtma = eslestirici.oturt(tespitler, model, vision_cfg)
    sonuc.oturtma_sayisi += 1
    if not oturtma.gecerli:
        sonuc.oturtma_gecersiz += 1
        return
    if oturtma.belirsiz:
        sonuc.oturtma_belirsiz += 1

    sonuc.oturtma_artiklari_mm.append(oturtma.artik_rms_m * 1000.0)
    sonuc.eksik_bildirilen += len(oturtma.eksik_model_delikleri)
    sonuc.eslesmeyen_tespit += len(oturtma.eslesmeyen_tespitler)

    gercek_parca = parca_sahnesi.parca_pozu_dunyada()
    sonuc.oturtma_yatay_sapmalari_mm.append(
        _yatay_uzaklik_m(oturtma.parca_pozu_dunyada, gercek_parca) * 1000.0
    )
    sonuc.oturtma_aci_sapmalari_derece.append(
        abs(_yaw_farki_derece(oturtma.parca_pozu_dunyada, gercek_parca))
    )

    gercekler = {delik.ad: delik for delik in gercek_delikler}
    ust_yuzey_z_parcada = model.govde_boyut_m[2] / 2.0

    for eslesen in oturtma.eslesenler:
        gercek = gercekler.get(eslesen.model.ad)
        sonuc.kimlik_toplam += 1
        if gercek is None:
            continue

        # Kimlik doğru mu: eşleştiricinin dediği delik, tespite fiilen en
        # yakın gerçek delikle aynı mı. Yanlış kimlik, kolu komşu deliğe
        # gönderir ve bu sapma ölçüsünde görünmez — ayrı sayılması şart.
        en_yakin, _ = _en_yakin_gercek(eslesen.tespit, gercek_delikler)
        if en_yakin is not None and en_yakin.ad == eslesen.model.ad:
            sonuc.kimlik_dogru += 1

        oturtulmus = cerceveler.carp(
            oturtma.parca_pozu_dunyada,
            Poz(
                konum_m=(*eslesen.model.merkez_xy_parcada_m, ust_yuzey_z_parcada),
                yonelim_quat=(0.0, 0.0, 0.0, 1.0),
            ),
        )
        sonuc.oturtulmus_sapmalar_mm.append(
            _yatay_uzaklik_m(oturtulmus, gercek.merkez_pozu_dunyada) * 1000.0
        )

    _hedefleri_olc(oturtma, gercekler, sonuc, model, vision_cfg)


def _hedefleri_olc(
    oturtma: Any,
    gercekler: dict,
    sonuc: Sonuc,
    model: ParcaModeli,
    vision_cfg: dict,
) -> None:
    """Hedef listesi doğru mu: hedef olmayan bir deliğe gidilecek mi.

    "hedef_hatali" sıfırdan farklıysa kol pim deliğine ya da dolu deliğe
    gidiyor demektir — sapma ölçüsünde asla görünmeyecek, ama üretimde
    parçayı bozacak bir hata.
    """
    liste = hedef_secici.sec(oturtma, model, vision_cfg)
    if not liste.gecerli:
        return
    sonuc.hedef_sayisi += len(liste.hedefler)
    for hedef in liste.hedefler:
        gercek = gercekler.get(hedef.model_adi)
        model_deligi = model.delik(hedef.model_adi)
        if gercek is None or not model_deligi.hedef or gercek.durum != "bos":
            sonuc.hedef_hatali += 1


def _en_yakin_gercek(tespit: Tespit, gercek_delikler: Sequence[Any]):
    if not gercek_delikler:
        return None, 0.0
    en_yakin = min(
        gercek_delikler,
        key=lambda d: _yatay_uzaklik_m(d.merkez_pozu_dunyada, tespit.poz_dunyada),
    )
    return en_yakin, _yatay_uzaklik_m(en_yakin.merkez_pozu_dunyada, tespit.poz_dunyada)


def _yatay_uzaklik_m(sol: Poz, sag: Poz) -> float:
    """Yalnız x-y düzlemindeki uzaklık.

    Dikey bileşen kasıtlı olarak dışarıda: delik ağzının z'si zaten bilinen
    yüzey yüksekliğidir, ölçülen bir büyüklük değildir. Onu sapmaya katmak
    dedektörü ölçmeyi bırakıp ayar dosyasını ölçmek olurdu.
    """
    return ((sol.konum_m[0] - sag.konum_m[0]) ** 2 + (sol.konum_m[1] - sag.konum_m[1]) ** 2) ** 0.5


def _eksenden_uzaklik_mm(delik: Any, kamera_pozu_dunyada: Poz) -> float:
    """Deliğin, kameranın tam altındaki noktadan uzaklığı.

    Sapmanın bu uzaklıkla büyüyüp büyümediği, geometrik bir sistematiğin
    kaldığını gösterir.
    """
    return (
        (delik.merkez_pozu_dunyada.konum_m[0] - kamera_pozu_dunyada.konum_m[0]) ** 2
        + (delik.merkez_pozu_dunyada.konum_m[1] - kamera_pozu_dunyada.konum_m[1]) ** 2
    ) ** 0.5 * 1000.0


def _yaw_farki_derece(sol: Poz, sag: Poz) -> float:
    import math

    def yaw(poz: Poz) -> float:
        x, y, z, w = poz.yonelim_quat
        return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))

    # Dikdörtgen plaka yarım turda simetriktir.
    fark = (yaw(sol) - yaw(sag) + math.pi / 2.0) % math.pi - math.pi / 2.0
    return math.degrees(fark)


def _hedefi_degerlendir(rapor: dict[str, Any], vision_cfg: dict) -> int:
    """Hedefe ulaşıldı mı — çıkış kodu bunu bildirir."""
    if "ortalama_sapma_mm" not in rapor:
        return 1

    hedef_ort = float(ayarlar.al(vision_cfg, "olcum.hedef_ortalama_sapma_mm"))
    hedef_kotu = float(ayarlar.al(vision_cfg, "olcum.hedef_en_kotu_sapma_mm"))
    # Kimlik ve hedef doğruluğu da kabul ölçütüdür: yanlış kimlik sapma
    # ölçüsünde GÖRÜNMEZ (kol komşu deliğe gider, tespit yine "yakın" çıkar),
    # o yüzden ayrıca şart koşulur.
    tuttu = (
        rapor["ortalama_sapma_mm"] <= hedef_ort
        and rapor["en_kotu_sapma_mm"] <= hedef_kotu
        and rapor["kacirilan"] == 0
        and rapor["yanlis_siniflandirma"] == 0
        and rapor.get("oturtma_gecersiz") == 0
        and rapor.get("oturtma_belirsiz") == 0
        and rapor.get("kimlik_dogrulugu_yuzde") == 100.0
        and rapor.get("hedef_hatali") == 0
    )
    loglama.olay(
        _kayitci,
        "hedef_degerlendirmesi",
        tuttu=tuttu,
        hedef_ortalama_mm=hedef_ort,
        hedef_en_kotu_mm=hedef_kotu,
    )
    return 0 if tuttu else 1


def _secenekleri_oku(argv: Optional[list[str]]) -> argparse.Namespace:
    ayristirici = argparse.ArgumentParser(
        description="Dedektör ve eşleştirici sapma ölçümü (PROJE.md §3)"
    )
    ayristirici.add_argument(
        "--parca", help="sahnenin parça tarifini buradan al (ör. parts/plaka.yaml)"
    )
    ayristirici.add_argument(
        "--tur", type=int, default=None,
        help="tur sayisini ayardakinin yerine buradan al (CI'in kisa kosusu)",
    )
    ayristirici.add_argument(
        "--yaw-onceli-yok", action="store_true",
        help="yönelim öncelini KALDIR — kimlik belirsizliğinin sıklığını ölçmek için",
    )
    return ayristirici.parse_args(argv)


if __name__ == "__main__":
    sys.exit(main())
