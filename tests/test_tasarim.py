"""config/kol_tasarimi.yaml'ın `kol:` bloğu bugün de türetilebiliyor mu.

BU DOSYA DA SÖZ VERİLMİŞTİ AMA YAZILMAMIŞTI (2026-09-05'te bulundu):
`app/tasarim_turet.py` ve `config/kol_tasarimi.yaml` "tests/test_tasarim.py
aracın bugün de aynı sayıları ürettiğini doğrular" diyordu.

NEYİ KORUDUĞU — dosyanın kendi kuralı: `tasarim.*` GİRDİDİR (elle yazılır),
`kol.*` ÇIKTIDIR (elle DEĞİŞTİRİLMEZ). Bu ayrımı ayakta tutan tek şey buydu
ve yoktu. Çıktı bloğu elle "bir tık" düzeltilirse — ya da girdi değişip araç
yeniden koşulmazsa — erişim, uzuv boyları ve eklem limitleri artık hiçbir
görev zarfının cevabı olmaz. Sayı yine makul görünür; sürüklendiği hiçbir
yerde yazmaz.

Erişimin bir GİRDİ değil ÇIKTI olduğu iddiası (PROJE.md §3, §5) tam olarak
bu testle ölçülebilir hâle geliyor.
"""

from __future__ import annotations

import math

import pytest

from app.tasarim_turet import EKLEM_ADLARI, turet
from common import ayarlar

# Türetme kayan noktalıdır ve ayar dosyasına yuvarlanarak yazılır.
# tasarim.uzuvlar.yuvarlama_m 1 mm; kıyas ondan bir mertebe sıkı yapılır ki
# yuvarlamanın kendisi kaymayı gizlemesin.
_UZUV_TOLERANS_M = 1e-4
# Limitler radyan yazılır, dört basamağa yuvarlanmış.
_LIMIT_TOLERANS_RAD = 1e-4


@pytest.fixture(scope="module")
def tasarim_cfg() -> dict:
    return ayarlar.yukle("kol_tasarimi.yaml")


@pytest.fixture(scope="module")
def turetilen(tasarim_cfg: dict) -> dict:
    """Aracı üretimdeki AYNI girdilerle koşar.

    Girdiler elle sayılmaz; hangi dosyaların okunduğu aracın kendi
    varsayılanlarıdır (app/tasarim_turet.py, main).
    """
    return turet(
        tasarim_cfg,
        ayarlar.yukle("cell.yaml"),
        ayarlar.yukle("senaryo/delik_dolasma.yaml"),
        ayarlar.yukle("robot.yaml"),
    )


def test_uzuv_uzunluklari_surukelenmedi(tasarim_cfg: dict, turetilen: dict) -> None:
    """Yazılı uzuv boyları bugün türetilenlerle aynı olmalı."""
    yazili = ayarlar.al(tasarim_cfg, "kol.uzuvlar")
    geom = turetilen["geometri"]

    for anahtar, hesaplanan in (
        ("kaide_m", geom.kaide_m),
        ("ust_kol_m", geom.ust_kol_m),
        ("on_kol_m", geom.on_kol_m),
        ("bilek_m", geom.bilek_m),
    ):
        assert float(ayarlar.al(yazili, anahtar)) == pytest.approx(
            hesaplanan, abs=_UZUV_TOLERANS_M
        ), (
            f"{anahtar} surukelenmis: yazili {ayarlar.al(yazili, anahtar)}, "
            f"turetilen {hesaplanan:.6f}. Cozum: .venv/bin/python app/tasarim_turet.py"
        )


def test_erisim_bir_cikti(tasarim_cfg: dict, turetilen: dict) -> None:
    """ERİŞİM BİR GİRDİ DEĞİL, TÜRETMENİN ÇIKTISIDIR (PROJE.md §5).

    Yazılı uzuvlardan hesaplanan erişim, görev zarfından türetilenle aynı
    olmalı. Ayrışırsa "0.376 m küçük makine kararı" artık hiçbir görevin
    cevabı değildir — yalnızca dosyada duran bir sayıdır.
    """
    yazili = ayarlar.al(tasarim_cfg, "kol.uzuvlar")
    yazili_erisim = sum(
        float(ayarlar.al(yazili, ad)) for ad in ("ust_kol_m", "on_kol_m", "bilek_m")
    )
    assert yazili_erisim == pytest.approx(
        turetilen["geometri"].erisim_m, abs=_UZUV_TOLERANS_M
    )

    # Erişim, tasarımın erişim bandı kuralını da sağlamalı: hiçbir hedef
    # omuzdan iki uzuv boyunun ust_oran'ından uzakta olamaz.
    band = ayarlar.al(tasarim_cfg, "tasarim.erisim_bandi")
    yerlesim = turetilen["yerlesim"]
    kullanim = yerlesim["en_uzak_m"] / yerlesim["iki_uzuv_m"]
    assert kullanim <= float(ayarlar.al(band, "ust_oran")) + 1e-9
    assert yerlesim["en_yakin_m"] / yerlesim["iki_uzuv_m"] >= float(
        ayarlar.al(band, "alt_oran")
    ) - 1e-9


def test_eklem_limitleri_surukelenmedi(tasarim_cfg: dict, turetilen: dict) -> None:
    """Yazılı limitler, ölçülen aralık + pay ile aynı olmalı.

    Limitler türetmenin en kırılgan çıktısı: `tarama_yan` pozu j4'ten
    105.1 derece istiyor ve pay hesaba katılmadan yazılan bir limit
    sürücünün konum_pay_orani'yla (0.98) daralıp pozu çözümsüz bırakıyordu
    (config/kol_tasarimi.yaml'daki not). O arıza bir kez yaşandı; bu test
    ikinci kez sessizce yaşanmasını engelliyor.
    """
    kol = ayarlar.al(tasarim_cfg, "kol")
    bilek_tipi = str(ayarlar.al(kol, "bilek"))
    yazili = {
        str(ayarlar.al(e, "ad")): e
        for e in list(ayarlar.al(kol, "eklemler"))
        + list(ayarlar.al(ayarlar.al(kol, "bilek_eklemleri"), bilek_tipi))
    }

    for ad, (alt, ust) in zip(EKLEM_ADLARI, turetilen["limitler_rad"]):
        assert ad in yazili, f"{ad} kol_tasarimi.yaml'da yok"
        assert float(ayarlar.al(yazili[ad], "alt_limit_rad")) == pytest.approx(
            alt, abs=_LIMIT_TOLERANS_RAD
        ), f"{ad} alt limiti surukelenmis"
        assert float(ayarlar.al(yazili[ad], "ust_limit_rad")) == pytest.approx(
            ust, abs=_LIMIT_TOLERANS_RAD
        ), f"{ad} ust limiti surukelenmis"


def test_turetme_belirlenimci(tasarim_cfg: dict, turetilen: dict) -> None:
    """Aynı girdi aynı sayıyı üretmezse regresyon ölçülemez.

    Türetme bir tarama içeriyor; sıralama ya da kayan nokta kararsızlığı
    girerse iki koşu farklı kol üretir ve yukarıdaki testler rastgele düşer.
    """
    tekrar = turet(
        tasarim_cfg,
        ayarlar.yukle("cell.yaml"),
        ayarlar.yukle("senaryo/delik_dolasma.yaml"),
        ayarlar.yukle("robot.yaml"),
    )
    assert tekrar["geometri"] == turetilen["geometri"]
    assert tekrar["limitler_rad"] == turetilen["limitler_rad"]
    assert tekrar["kamera_mesafesi_m"] == turetilen["kamera_mesafesi_m"]


def test_olcek_tarama_pozlariyla_tutarli(turetilen: dict) -> None:
    """Türetmenin varsaydığı bakış mesafesi, hücrenin tarama pozlarıyla uyuşmalı.

    Türetme "kamera zarfı şu mesafeden görecek" diyerek kolu boyutlandırıyor;
    cell.yaml'daki tarama pozları da kamerayı bir mesafeye koyuyor. İkisi
    ayrışırsa kol, fiilen kullanılmayan bir görüş geometrisine göre
    boyutlandırılmış olur — ve bu hiçbir yerde hata vermez.

    Sınır gevşek tutuldu (%20): tarama pozları braket boşluğu ve piksel payı
    gibi ek ölçütlerle seçiliyor (cell.yaml), bire bir eşitlik beklenmez.
    Aranan şey aynı mertebede olmaları.
    """
    hucre_cfg = ayarlar.yukle("cell.yaml")
    yuzey_z = 0.0  # tarama pozları taban çerçevesinde; taban çalışma yüzeyinde
    alet_z = float(
        ayarlar.al(
            ayarlar.yukle(ayarlar.al(hucre_cfg, "alet.tanim_dosyasi")),
            "alet.uc_ofseti.konum_m",
        )[2]
    )

    mesafeler = [
        float(ayarlar.al(poz, "konum_m")[2]) - yuzey_z + alet_z
        for poz in ayarlar.al(hucre_cfg, "tarama.pozlar")
    ]
    turetilen_m = turetilen["kamera_mesafesi_m"]
    for mesafe in mesafeler:
        assert mesafe == pytest.approx(turetilen_m, rel=0.20), (
            f"tarama pozu kamerayi {mesafe:.3f} m'ye koyuyor ama kol "
            f"{turetilen_m:.3f} m icin boyutlandirildi"
        )


def test_j5_araligi_tarama_yawlarini_karsiliyor(tasarim_cfg: dict) -> None:
    """J5 limiti, tarama pozlarının istediği yaw çeşitliliğini karşılamalı.

    Tarama pozlarının yaw'ı braket boşluğuna göre seçiliyor (cell.yaml) ve
    o seçim J5'ten belli bir aralık istiyor. Limit daralırsa tarama pozu
    sessizce çözümsüz kalır.
    """
    hucre_cfg = ayarlar.yukle("cell.yaml")
    yawlar = [
        float(ayarlar.al(poz, "rpy_rad")[2])
        for poz in ayarlar.al(hucre_cfg, "tarama.pozlar")
    ]
    istenen_rad = max(yawlar) - min(yawlar)

    bilek = ayarlar.al(
        ayarlar.al(tasarim_cfg, "kol.bilek_eklemleri"),
        str(ayarlar.al(tasarim_cfg, "kol.bilek")),
    )
    j5 = next(e for e in bilek if str(ayarlar.al(e, "ad")) == "j5")
    aralik = float(ayarlar.al(j5, "ust_limit_rad")) - float(
        ayarlar.al(j5, "alt_limit_rad")
    )
    assert aralik >= istenen_rad, (
        f"j5 araligi {math.degrees(aralik):.1f} derece ama tarama pozlari "
        f"{math.degrees(istenen_rad):.1f} derece istiyor"
    )
