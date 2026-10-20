"""Taşınabilir çarpışma modeli PyBullet'le aynı gerçeği mi görüyor (Faz 10, adım 2).

NEYİ KORUYOR. `kinematics/carpisma.py` korumanın (adım 3) tek bilgi kaynağıdır
ve gerçek kolda PyBullet olmayacağı için orada tek başına çalışacak. Modelin
sessizce yanlış olması, korumanın "yol temiz" deyip kolu bir şeye sürmesi
demektir — ve bu, korumanın hiç olmamasından KÖTÜDÜR, çünkü ona güvenilir.

KABUL ÖLÇÜTÜ TEK YÖNLÜDÜR: model, PyBullet'in çarpışma dediği hiçbir duruşa
temiz diyemez. Ters yön (modelin gereğinden karamsar olması) serbesttir ve
ölçülür — model bilinçli olarak karamsardır (kutu kesitler çevrel yarıçapla
sarılır, kapsül-kutu mesafesinden örnekleme payı düşülür).
"""

from __future__ import annotations

import math
import random

import numpy as np
import pytest

from app.carpisma_olcum import Ikiz, _cift_anahtari, _engelleri_kutuya_cevir
from common import ayarlar, fabrika
from driver.base import Poz
from kinematics import carpisma

# BU DOSYA AĞIR: PyBullet bağlantısı kuruyor ve/veya kare render ediyor
# (Faz 18 PR 6g). `pytest -m "not agir"` ile dışarıda bırakılabilir.
pytestmark = pytest.mark.agir



# Karar bandı: PyBullet'in boşluğunun sıfıra bu kadar yakın olduğu bölge.
# Korumanın kararı burada verilir; modelin PyBullet'in ÜSTÜNE çıkmaması
# gereken yer de burasıdır. Derin girmelerde iki ölçü farklı büyüklüklerdir
# (nokta-kutu "en yakın yüz" ile temas normali boyunca ayırma) ve orada fark
# zararsızdır — ikisi de çarpışma der.
_KARAR_BANDI_M = 0.005

_TOHUM = 20260904


@pytest.fixture(scope="module")
def kurulum(robot_cfg, hucre_cfg):
    # Ayarlar tests/conftest.py'den geliyor (Faz 18 PR 6g). Bu dosya yüklenen
    # sözlüğü KOPYALAMADAN değiştiriyordu; fixture artık kopyalıyor.
    parca_cfg = ayarlar.yukle(str(ayarlar.al(hucre_cfg, "hucre.parca.tanim_dosyasi")))

    kol = fabrika.robot_surucusu_yap(robot_cfg, hucre_cfg)
    kol.baglan()
    sahne = fabrika.parca_sahnesi_yap(hucre_cfg, kol)
    parca_pozu = sahne.yerlestir()

    ikiz = Ikiz(robot_cfg, hucre_cfg, parca_cfg)
    ikiz.parcayi_koy(parca_pozu)
    model = carpisma.KolModeli.ayardan(
        ayarlar.yukle(str(ayarlar.al(robot_cfg, "robot.tasarim_dosyasi"))),
        ayarlar.yukle(str(ayarlar.al(hucre_cfg, "alet.tanim_dosyasi"))),
    )
    engeller = _engelleri_kutuya_cevir(hucre_cfg, parca_cfg, parca_pozu)
    limitler = kol.eklem_limitleri_rad()
    baslangic = ayarlar.al(robot_cfg, "robot.baslangic_eklem_acilari_rad")
    try:
        yield {
            "ikiz": ikiz, "model": model, "engeller": engeller,
            "limitler": limitler, "baslangic": baslangic,
        }
    finally:
        kol.kes()
        ikiz.kes()


def _model_yapisal(kurulum) -> set:
    """Modelin kendi türettiği yapısal + cıvatalı çiftler."""
    montaj = next(e for e in kurulum["engeller"] if e.ad == "masa")
    return kurulum["model"].yapisal_ciftler(kurulum["baslangic"]) | carpisma.civatali_ciftler(
        kurulum["model"], kurulum["baslangic"], montaj, 0.002
    )


def test_yapisal_ciftler_pybulletin_olctugu_kumeyle_ayni(kurulum) -> None:
    """Model zincirden TÜRETİYOR, PyBullet 200 duruş tarayarak ÖLÇÜYOR.

    İkisinin aynı çıkması tesadüf değil ama garanti de değil: "komşuları atla"
    kuralının yetmediği ölçülerek bulunmuştu (link_4 ile link_5 aynı eklem
    merkezini paylaşır, bu yüzden komşu OLMAYAN link_3 <-> link_5 de yapısal).
    Model uç noktası paylaşımına bakıyor; bu test o kuralın ölçümle aynı
    kümeyi verdiğini sabitler.

    `link_1 <-> masa` de bu kümededir ve anlamı şudur: kaide sütunu masadan
    hiçbir duruşta ayrılmaz — çünkü robot ona CIVATALIDIR. PyBullet bunu
    adım 0'da ölçmüştü; üretim sahnesinde aynı gerçeğin temas kısıtı olarak
    durduğu ise Faz 10 adım 1c'de bulundu (PROJE.md §3).
    """
    olculen = set(
        kurulum["ikiz"].yapisal_ciftleri_bul(kurulum["limitler"], 200, _TOHUM).keys()
    )
    turetilen = _model_yapisal(kurulum)
    assert {_cift_anahtari(a) for a in turetilen} == {_cift_anahtari(a) for a in olculen}


def test_model_pybullete_karsi_yanlis_temiz_vermiyor(kurulum) -> None:
    """Fazın kabul ölçütü: yanlış-temiz SIFIR, karar bandında iyimserlik yok.

    Tam tarama araçta kalır (`app/carpisma_olcum.py --modeli-dogrula`,
    500 duruş); buradaki küçük sürüm takımın bütçesine sığar ve bozulmayı
    yakalar. Ölçülen (500 duruş): yanlış-temiz 0, karar bandında en iyimser
    -0.012 mm, ortalama karamsarlık 12.9 mm.
    """
    kurulum["ikiz"].yapisal_ciftleri_bul(kurulum["limitler"], 200, _TOHUM)
    yapisal = _model_yapisal(kurulum)
    secici = random.Random(_TOHUM)

    yanlis_temiz = []
    en_iyimser = -math.inf
    karsilastirilan = 0
    for _ in range(120):
        durus = [secici.uniform(alt, ust) for alt, ust in kurulum["limitler"]]
        kurulum["ikiz"].durusa_getir(durus)
        gercek = {
            _cift_anahtari(ad): bosluk
            for ad, bosluk in kurulum["ikiz"].bosluklar(0.05)
        }
        tahmin = carpisma.bosluklar(
            kurulum["model"], durus, kurulum["engeller"], 0.002, yapisal
        )
        for ad, model_m in tahmin.items():
            anahtar = _cift_anahtari(ad)
            if anahtar not in gercek:
                continue
            karsilastirilan += 1
            pybullet_m = gercek[anahtar]
            if pybullet_m < 0.0 <= model_m:
                yanlis_temiz.append((ad, pybullet_m, model_m))
            if pybullet_m > -_KARAR_BANDI_M:
                en_iyimser = max(en_iyimser, model_m - pybullet_m)

    assert karsilastirilan > 100, "karsilastirilacak cift bulunamadi; test bos kosuyor"
    assert not yanlis_temiz, f"model kirliye temiz dedi: {yanlis_temiz[:3]}"
    assert en_iyimser <= 1e-6, (
        f"karar bandinda model PyBullet'in {en_iyimser*1000:.4f} mm ustunde; "
        "koruma kirliye temiz diyebilir"
    )


def test_kapsul_kapsul_elle_hesaplanan_durumlar() -> None:
    """Kapalı form, elle çözülebilen üç durumda doğrulanır.

    Ayrık durumlar bilerek seçildi: paralel parçalar (payda sıfıra gider),
    sıfır boylu parça (bilek uzuvlarında olabiliyor) ve kesişen parçalar.
    """
    def birim(a, b, r):
        return carpisma.Kapsul("x", np.array(a, float), np.array(b, float), r)

    # Paralel, 3 m ayrık, yarıçaplar 0.5 + 0.25 -> bosluk 2.25
    assert carpisma.kapsul_kapsul_uzakligi_m(
        birim([0, 0, 0], [1, 0, 0], 0.5), birim([0, 3, 0], [1, 3, 0], 0.25)
    ) == pytest.approx(2.25)

    # Sıfır boylu (nokta) ile parça: dik uzaklık 4, yarıçaplar 1 -> 2
    assert carpisma.kapsul_kapsul_uzakligi_m(
        birim([0, 0, 0], [0, 0, 0], 1.0), birim([-5, 4, 0], [5, 4, 0], 1.0)
    ) == pytest.approx(2.0)

    # Kesişen parçalar: mesafe 0, yarıçaplar toplamı kadar NEGATİF
    assert carpisma.kapsul_kapsul_uzakligi_m(
        birim([-1, 0, 0], [1, 0, 0], 0.1), birim([0, -1, 0], [0, 1, 0], 0.2)
    ) == pytest.approx(-0.3)


def test_kapsul_kutu_ornekleme_gercegin_ustune_cikmaz() -> None:
    """Kaba örnekleme, ince örneklemenin verdiğinden BÜYÜK bir boşluk vermemeli.

    Örnekleme payı (adim/2) bunun için düşülüyor: mesafe fonksiyonu doğru
    parçası boyunca 1-Lipschitz olduğu için iki örnek arasında kalan gerçek
    en küçük değer, örneklerin en küçüğünden en fazla adim/2 aşağıdadır.
    Yani örnekleme kirliyi temiz gösteremez. Bu test o savı, kaba (5 mm) ile
    çok ince (0.05 mm) örneklemeyi karşılaştırarak sınar.
    """
    kutu = carpisma.Kutu.pozdan(
        "masa", Poz.rpy_den([0.0, 0.0, 0.0], [0.0, 0.3, 0.0]), [0.4, 0.4, 0.1]
    )
    secici = random.Random(_TOHUM)
    for _ in range(200):
        a = np.array([secici.uniform(-0.5, 0.5) for _ in range(3)])
        b = np.array([secici.uniform(-0.5, 0.5) for _ in range(3)])
        kapsul = carpisma.Kapsul("uzuv", a, b, secici.uniform(0.005, 0.05))
        kaba = carpisma.kapsul_kutu_uzakligi_m(kapsul, kutu, 0.005)
        ince = carpisma.kapsul_kutu_uzakligi_m(kapsul, kutu, 0.00005)
        assert kaba <= ince + 1e-12, (
            f"kaba ornekleme {kaba:.6f} > ince {ince:.6f}: pay yetmiyor"
        )
