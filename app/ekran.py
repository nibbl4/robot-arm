"""Operatör ekranı — PROJE.md §2 madde 7.

    "Ekranda gösterir: bulunan delik sayısı, işlenen, atlanan ve sebebi,
     ortalama sapma, çevrim süresi."

Solda kameranın gördüğü kare ve üstüne çizilmiş tespitler, sağda sayılar.
Aynı çevrimi app/senaryo.py da koşar (yetenek/cevrim.py); fark, senaryonun
sonuca GERÇEK delik konumlarını katıp sapmayı ölçmesi. Bu araç onu yapmaz ve
YAPAMAZ — gerçek hücrede ölçülecek bir "gerçek konum" yoktur.

Ekrandaki sapma komutlanan hedef ile ucun fiilen vardığı yer arasındaki
farktır (kol bileşeni) ve gerçek kolda da eklem geri beslemesiyle elde edilir.

`--kaydet` pencere açmadan ekranı PNG'ye yazar: başsız ortamda (CI) test
edilebilmesi ve belgeye ekran görüntüsü konabilmesi için.

DOSYA ADI NEDEN `operator.py` DEĞİL: bir betik doğrudan çalıştırıldığında
kendi klasörü `sys.path`'in BAŞINA geçer; `app/operator.py` o an standart
kütüphanenin `operator` modülünü gölgeler ve yorumlayıcı daha `argparse`
yüklenirken çöker (`re` → `enum` → `operator` zinciri). Ayar dosyasındaki
bölüm adı `operator` olarak kaldı, çünkü orada böyle bir çakışma yok ve
PROJE.md §2'nin dili odur.
"""

from __future__ import annotations

import argparse
import logging
import sys
from pathlib import Path
from typing import Any, Optional

import cv2

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from common import ayarlar, fabrika, parca_modeli  # noqa: E402
from common import log as loglama  # noqa: E402
from driver.base import SurucuHatasi  # noqa: E402
from vision import cizim  # noqa: E402
from vision.detector import DURUM_BOS  # noqa: E402
from yetenek import cevrim, ozet as ozet_modulu  # noqa: E402
from yetenek.hedefler import SEBEP_BULUNAMADI, delik_pozu  # noqa: E402
from yetenek import kapi as kapi_modulu  # noqa: E402
from yetenek.hucre import Hucre  # noqa: E402

_kayitci = logging.getLogger("app.operator")

# Tuş adı -> OpenCV kodu (app/demo.py ile aynı tablo).
_OZEL_TUSLAR = {"esc": 27}


def main(argv: Optional[list[str]] = None) -> int:
    secenekler = _secenekleri_oku(argv)

    robot_cfg = ayarlar.yukle("robot.yaml")
    hucre_cfg = ayarlar.yukle("cell.yaml")
    vision_cfg = ayarlar.yukle("vision.yaml")
    senaryo_cfg = ayarlar.yukle(secenekler.senaryo)
    loglama.kur(ayarlar.al(hucre_cfg, "log"))

    hucre_cfg["simulasyon"]["gui"] = secenekler.gui
    hucre_cfg["simulasyon"]["gercek_zamanli"] = secenekler.gui

    parca_cfg = ayarlar.yukle(
        secenekler.parca or ayarlar.al(senaryo_cfg, "senaryo.parca")
    )
    operator_cfg = ayarlar.al(hucre_cfg, "operator")

    kol = fabrika.robot_surucusu_yap(robot_cfg, hucre_cfg)
    kol.baglan()
    kamera = fabrika.kamera_yap(hucre_cfg, kol)
    kamera.baglan()
    model = parca_modeli.yukle(parca_cfg)
    hucre = Hucre(
        kol=kol,
        kamera=kamera,
        dedektor=fabrika.dedektor_yap(vision_cfg, parca_cfg, hucre_cfg),
        model=model,
        robot_cfg=robot_cfg,
        hucre_cfg=hucre_cfg,
        vision_cfg=vision_cfg,
        # Kapı TARİFTEN kurulur: müdahale sınıfı bir hatada operatörsüz
        # koşunun ne yapacağını senaryo söyler (senaryo.otomatik_cevap).
        kapi=kapi_modulu.ayardan(senaryo_cfg),
    )

    # Simülasyonda parçayı sahne koyar; gerçek hücrede operatör koymuştur.
    parca_sahnesi = fabrika.parca_sahnesi_yap(hucre_cfg, kol)

    pencere_adi = str(ayarlar.al(operator_cfg, "pencere_adi"))
    cikis_kodlari = _cikis_kodlari(ayarlar.al(operator_cfg, "cikis_tuslari"))
    loglama.olay(_kayitci, "operator_basladi", parca=model.ad, tur=secenekler.tur)

    try:
        for tur_sirasi in range(1, secenekler.tur + 1):
            if parca_sahnesi is not None:
                parca_sahnesi.yerlestir()

            tur = cevrim.bir_tur_kos(hucre, senaryo_cfg)
            ozet = ozet_modulu.ozetle(tur)
            loglama.olay(_kayitci, "tur_bitti", tur=tur_sirasi, **_log_alanlari(ozet))

            ekran = _ekrani_ciz(
                tur, ozet, model, kamera.ic_parametreler(),
                operator_cfg, tur_sirasi, secenekler.tur,
            )
            if ekran is None:
                loglama.uyari(_kayitci, "ekran_cizilemedi", tur=tur_sirasi, sebep=ozet.sebep)
                continue

            if secenekler.kaydet:
                _kaydet(ekran, Path(secenekler.kaydet), tur_sirasi, secenekler.tur)
            elif not _goster(ekran, pencere_adi, cikis_kodlari):
                break
    except SurucuHatasi as hatasi:
        loglama.hata(
            _kayitci, "operator_kesildi", sebep=type(hatasi).__name__, mesaj=str(hatasi)
        )
        return 1
    finally:
        kamera.kes()
        kol.kes()
        if not secenekler.kaydet:
            cv2.destroyAllWindows()

    loglama.olay(_kayitci, "operator_bitti")
    return 0


# --- ekran ---------------------------------------------------------------


def _ekrani_ciz(
    tur: cevrim.TurSonucu,
    ozet: ozet_modulu.OperatorOzeti,
    model: Any,
    ic_parametreler: Any,
    operator_cfg: dict,
    tur_sirasi: int,
    tur_sayisi: int,
):
    """Görüntü + panel. Kare yoksa None döner (tarama poza hiç gidemedi)."""
    tarama = tur.basarisiz_tarama or (tur.son_kayit().tarama if tur.son_kayit() else None)
    if tarama is None or tarama.kare is None or tarama.kamera_pozu_dunyada is None:
        return None

    gorunum = cizim.isaretleri_ciz(
        tarama.kare.renk,
        ic_parametreler,
        # Poz, kareyle AYNI ANDA alınmış olandır (yetenek/tarama.py'deki
        # kural). Kameraya şimdi sorulsaydı kol çoktan başka yerde olurdu ve
        # bütün işaretler kayardı.
        tarama.kamera_pozu_dunyada,
        _isaretler(tarama, model),
        operator_cfg,
    )
    panel = cizim.panel_ciz(
        gorunum.shape[0],
        _panel_satirlari(ozet, tarama, tur_sirasi, tur_sayisi),
        operator_cfg,
        baslik=model.ad,
    )
    return cizim.yan_yana(gorunum, panel)


def _isaretler(tarama: Any, model: Any) -> list[cizim.Isaret]:
    """Tarama sonucunu çizilecek işaretlere çevirir.

    Çeviri UYGULAMA katmanında yapılır: vision/cizim.py yetenek tiplerini
    tanımaz, yetenek katmanı da cv2 bilmez. Aradaki köprü burasıdır.
    """
    isaretler: list[cizim.Isaret] = []
    oturtma = tarama.oturtma

    for hedef in tarama.hedefler:
        isaretler.append(
            cizim.Isaret(hedef.poz_dunyada.konum_m, hedef.model_adi, cizim.SINIF_HEDEF)
        )

    if oturtma is None or oturtma.parca_pozu_dunyada is None:
        return isaretler

    ust_yuzey_z = model.govde_boyut_m[2] / 2.0

    for atlanan in tarama.atlananlar:
        # Bulunamayan delik görüntüde yok; yeri modelden hesaplanır ve
        # "baktık, göremedik" anlamında çarpıyla çizilir.
        eslesen = oturtma.delik(atlanan.model_adi)
        if atlanan.sebep == SEBEP_BULUNAMADI or eslesen is None:
            konum = delik_pozu(
                oturtma.parca_pozu_dunyada, model.delik(atlanan.model_adi), ust_yuzey_z
            ).konum_m
            sinif = cizim.SINIF_EKSIK
        else:
            konum = eslesen.tespit.poz_dunyada.konum_m
            sinif = cizim.SINIF_ATLANAN
        isaretler.append(
            cizim.Isaret(konum, f"{atlanan.model_adi}: {atlanan.sebep}", sinif)
        )

    for tespit in oturtma.eslesmeyen_tespitler:
        durum = tespit.nitelikler.get("durum", DURUM_BOS)
        isaretler.append(
            cizim.Isaret(tespit.poz_dunyada.konum_m, f"? {durum}", cizim.SINIF_ESLESMEYEN)
        )

    return isaretler


def _panel_satirlari(
    ozet: ozet_modulu.OperatorOzeti, tarama: Any, tur_sirasi: int, tur_sayisi: int
) -> list[tuple[str, str]]:
    """§2 madde 7'nin istediği sayılar, artı kalite göstergeleri.

    Etiketi '!' ile başlayan satır uyarı rengiyle çizilir — operatörün gözü
    ilk oraya gitsin.
    """
    satirlar: list[tuple[str, str]] = [
        ("tur", f"{tur_sirasi} / {tur_sayisi}"),
        ("bulunan delik", str(ozet.bulunan_delik)),
        ("islenen", str(ozet.islenen)),
        ("atlanan", str(ozet.atlanan_sayisi())),
        ("", ""),
        ("ortalama sapma", _mm(ozet.ortalama_sapma_mm)),
        ("en kotu sapma", _mm(ozet.en_kotu_sapma_mm)),
        ("oturtma artigi", _mm(ozet.oturtma_artigi_mm)),
        ("", ""),
        ("cevrim suresi", f"{ozet.tur_suresi_s:.2f} s"),
        ("delik basina", _saniye(ozet.delik_basina_sure_s)),
        ("tarama", f"{ozet.tarama_suresi_s:.2f} s · {tarama.kullanilan_tarama_pozu}"),
    ]

    if ozet.atlananlar:
        satirlar.append(("", ""))
        satirlar.append(("atlananlar", ""))
        satirlar.extend((f"  {ad}", sebep) for ad, sebep in ozet.atlananlar)

    uyarilar: list[tuple[str, str]] = []
    if ozet.kimlik_belirsiz:
        # Sapma ölçüsünde HİÇ görünmeyen ama üretimde parçayı bozan hata.
        uyarilar.append(("!kimlik belirsiz", "rakip cozum var"))
    if ozet.basarisiz:
        uyarilar.append(("!basarisiz inis", str(ozet.basarisiz)))
    if ozet.eksik_delikler:
        uyarilar.append(("!bulunamayan delik", str(len(ozet.eksik_delikler))))
    if ozet.eslesmeyen_tespit:
        uyarilar.append(("!modelde olmayan leke", str(ozet.eslesmeyen_tespit)))
    if not ozet.tamamlandi:
        uyarilar.append(("!tur yarim kaldi", ozet.sebep))

    if uyarilar:
        satirlar.append(("", ""))
        satirlar.extend(uyarilar)
    return satirlar


def _goster(ekran, pencere_adi: str, cikis_kodlari: set) -> bool:
    """Ekranı gösterir; çıkış tuşuna basıldıysa False döner."""
    cv2.imshow(pencere_adi, ekran)
    # waitKey olmadan pencere çizilmez (app/demo.py'deki aynı sebep).
    tus = cv2.waitKey(1) & 0xFF
    if tus in cikis_kodlari:
        loglama.olay(_kayitci, "kullanici_cikisi", tus=tus)
        return False
    return True


def _kaydet(ekran, yol: Path, tur_sirasi: int, tur_sayisi: int) -> None:
    """Pencere açmadan diske yazar. Birden çok turda dosya adına sıra eklenir."""
    hedef = yol if tur_sayisi == 1 else yol.with_name(f"{yol.stem}_{tur_sirasi}{yol.suffix}")
    hedef.parent.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(hedef), ekran):
        raise SurucuHatasi(f"ekran yazilamadi: {hedef}")
    loglama.olay(_kayitci, "ekran_kaydedildi", yol=str(hedef))


# --- küçük yardımcılar ---------------------------------------------------


def _log_alanlari(ozet: ozet_modulu.OperatorOzeti) -> dict:
    return {
        "bulunan": ozet.bulunan_delik,
        "islenen": ozet.islenen,
        "atlanan": ozet.atlanan_sayisi(),
        "ortalama_sapma_mm": ozet.ortalama_sapma_mm,
        "sure_s": round(ozet.tur_suresi_s, 2),
        "sebepler": dict(ozet.sebepler),
    }


def _mm(deger: Optional[float]) -> str:
    return "-" if deger is None else f"{deger:.3f} mm"


def _saniye(deger: Optional[float]) -> str:
    return "-" if deger is None else f"{deger:.2f} s"


def _cikis_kodlari(tus_adlari: list) -> set:
    return {_OZEL_TUSLAR.get(str(ad).lower(), ord(str(ad)[:1])) for ad in tus_adlari}


def _secenekleri_oku(argv: Optional[list[str]]) -> argparse.Namespace:
    ayristirici = argparse.ArgumentParser(
        description="Operatör ekranı: bulunan, işlenen, atlanan ve sebebi, sapma, süre"
    )
    ayristirici.add_argument("--tur", type=int, default=5, help="kaç çevrim koşulacak")
    ayristirici.add_argument(
        "--senaryo", default="senaryo/delik_dolasma.yaml", help="senaryo tarif dosyası"
    )
    ayristirici.add_argument(
        "--parca", help="parça tarifini senaryodakinin yerine buradan al"
    )
    ayristirici.add_argument(
        "--gui", action="store_true", help="simülasyon penceresini de aç"
    )
    ayristirici.add_argument(
        "--kaydet", help="pencere açma, ekranı bu PNG yoluna yaz (başsız ortam / CI)"
    )
    return ayristirici.parse_args(argv)


if __name__ == "__main__":
    sys.exit(main())
