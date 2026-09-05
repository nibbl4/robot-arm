"""FK/IK doğrulaması — PROJE.md §8 adım 2'nin regresyon testi.

Araç (app/kinematik_olcum.py) tam taramayı 1000 turda koşar; bu dosya aynı
ölçümü küçük ve sabit tohumlu bir örnekle tekrarlar. İki ayrı uygulama yok:
test aracın kendi fonksiyonunu çağırır, yoksa ikisi zamanla ayrışır.

Testin işi "çözücü iyi mi" demek değil, BOZULMAYI yakalamaktır. Eşikler
config/robot.yaml içindeki ik.dogrulama.esikler altındadır ve ölçüldükten
sonra yazılmıştır.

Ayrıca kinematik metotların sözleşmesi sınanır: bunlar saf hesaptır — kolu
hareket ettirmez, sürücü durumunu bozmaz.
"""

from __future__ import annotations

import contextlib
import copy

import pytest

from app.kinematik_olcum import (
    UZAK_TOHUM,
    YAKIN_TOHUM,
    esikleri_degerlendir,
    tarama_yap,
)
from common import ayarlar, fabrika
from driver.base import DurumKodu, IKCozumsuz, Poz, RobotDriver


@pytest.fixture(scope="module")
def robot_cfg() -> dict:
    return ayarlar.yukle("robot.yaml")


@pytest.fixture(scope="module")
def hucre_cfg() -> dict:
    cfg = copy.deepcopy(ayarlar.yukle("cell.yaml"))
    cfg["simulasyon"]["gui"] = False
    cfg["simulasyon"]["gercek_zamanli"] = False
    return cfg


@pytest.fixture(scope="module")
def kol(robot_cfg: dict, hucre_cfg: dict) -> RobotDriver:
    """Modül boyunca tek sürücü: tarama kolu hiç hareket ettirmiyor."""
    surucu = fabrika.robot_surucusu_yap(robot_cfg, hucre_cfg)
    surucu.baglan()
    yield surucu
    surucu.kes()


@pytest.fixture(scope="module")
def tarama(kol: RobotDriver, robot_cfg: dict) -> dict:
    """Taramayı bir kez koşar; eşik testleri aynı sonucu paylaşır."""
    return tarama_yap(
        kol,
        robot_cfg,
        tur_sayisi=int(ayarlar.al(robot_cfg, "ik.dogrulama.test_tur_sayisi")),
        rastgele_tohumu=int(ayarlar.al(robot_cfg, "ik.dogrulama.rastgele_tohumu")),
    )


# --- kinematik metotların sözleşmesi -------------------------------------


def test_ileri_kinematik_canli_pozla_ortusur(kol: RobotDriver, robot_cfg: dict) -> None:
    """FK ile bildirilen poz, aynı duruşta durum_al()'ın söylediğidir.

    Bu test iki büyüklüğün aynı çerçevede ve aynı uç ofsetiyle hesaplandığını
    doğrular. Ayrışsalardı bütün ölçüm sessizce yanlış olurdu.
    """
    durus = list(ayarlar.al(robot_cfg, "robot.baslangic_eklem_acilari_rad"))
    hesaplanan = kol.ileri_kinematik(durus)
    canli = kol.durum_al().uc_pozu_robot_tabaninda

    tolerans_m = float(ayarlar.al(robot_cfg, "ik.kabul_mesafesi_m"))
    assert hesaplanan.konum_farki_m(canli) < tolerans_m


def test_kinematik_hesap_kolu_oynatmaz(kol: RobotDriver, robot_cfg: dict) -> None:
    """Saf hesaptır: eklem açıları ve durum değişmez."""
    once = kol.durum_al()

    limitler = kol.eklem_limitleri_rad()
    # Limitlerin ortası: erişilebilir bir duruş (pozu ondan üretiyoruz) ama
    # mevcut duruş değil. Çözücü bunu başlangıç duruşundan tohumlandığında
    # ıskalayabilir — ölçümün ana bulgusu tam olarak budur. Testin sınadığı
    # şey çözümün başarısı değil YAN ETKİSİZLİK: iki sonuçta da kol
    # yerinden oynamamalı ve durum bozulmamalıdır.
    baska_durus = [(alt + ust) / 2.0 for alt, ust in limitler]
    hedef = kol.ileri_kinematik(baska_durus)
    with contextlib.suppress(IKCozumsuz):
        kol.ters_kinematik(hedef)

    sonra = kol.durum_al()
    # Tam eşitlik ARANMAZ: durum_al() simülasyonu bir adım ilerletir, yani
    # iki ölçüm arasında fizik kendiliğinden işler ve eklem açıları sayısal
    # gürültü kadar (~1e-8 rad) oynar. Sorulan soru "kol yerinden oynadı mı",
    # ölçütü de projenin kendi eklem toleransıdır.
    tolerans_rad = float(ayarlar.al(robot_cfg, "hareket.eklem_tolerans_rad"))
    assert all(
        abs(yeni - eski) < tolerans_rad
        for yeni, eski in zip(sonra.eklem_acilari_rad, once.eklem_acilari_rad)
    )
    assert sonra.durum is once.durum


def test_cozumsuz_sorgu_surucuyu_bozmaz(kol: RobotDriver) -> None:
    """Erişilemez poz sorgulamak arıza değildir; durum HAZIR kalır.

    Hareket denemesinde durum HATA olur — orası doğrudur. Ama sorguda kol
    yerinden oynamamıştır ve 1000 turluk tarama ilk çözümsüz pozdan sonra
    bozuk bir sürücüyle devam edemez.
    """
    uzak = Poz.rpy_den([10.0, 10.0, 10.0], [0.0, 0.0, 0.0])
    with pytest.raises(IKCozumsuz):
        kol.ters_kinematik(uzak)
    assert kol.durum_al().durum is DurumKodu.HAZIR


def test_eklem_limitleri_urdf_ile_tutarli(kol: RobotDriver, robot_cfg: dict) -> None:
    """Etkin limitler eklem sayısı kadardır ve alt < ust olur."""
    limitler = kol.eklem_limitleri_rad()
    assert len(limitler) == len(ayarlar.al(robot_cfg, "robot.baslangic_eklem_acilari_rad"))
    assert all(alt < ust for alt, ust in limitler)


# --- §8 adım 2: geri hesaplama hatası ------------------------------------


def test_tarama_iki_ilkeyi_de_olcer(tarama: dict, robot_cfg: dict) -> None:
    tur_sayisi = int(ayarlar.al(robot_cfg, "ik.dogrulama.test_tur_sayisi"))
    assert set(tarama) == {UZAK_TOHUM, YAKIN_TOHUM}
    assert all(ilke.tur == tur_sayisi for ilke in tarama.values())


def test_esikler_asilmiyor(tarama: dict, robot_cfg: dict) -> None:
    """§8 adım 2'nin kabul testi. Aşılırsa mesaj hangi ölçü olduğunu söyler."""
    asanlar = esikleri_degerlendir(tarama, robot_cfg)
    assert not asanlar, "kabul esigi asildi: " + "; ".join(asanlar)


def test_cozulebilirlik_tohumdan_bagimsiz(tarama: dict) -> None:
    """Kapalı formda tohum çözümün VARLIĞINI etkilemez — yeni ana bulgu.

    BU TEST 2026-09-05'te (Faz 8) YENİDEN YAZILDI. Eskisi "yakın tohum daha
    az çözümsüz bırakır" diyordu ve sayısal çözücüde doğruydu (KUKA iiwa:
    uzak %47.5, yakın %9.0). Kapalı formda o bulgu ÇÜRÜDÜ: çözücünün pes
    etmesi diye bir hâl yok, ya çözüm vardır ya hedef erişilemezdir.
    Ölçüldü — 4 tohum x 1000 tur x 2 ilke = 8000 hedef, çözümsüz 0.

    Eski testin kendi notu bunu şart koşuyordu: "büyüklük sırası değişirse
    bu bulgu çürümüş demektir ve §3'teki yorum yeniden yazılmalıdır."
    Yeniden yazılan yorum §3'tedir.
    """
    assert tarama[UZAK_TOHUM].cozumsuz_orani() == 0.0
    assert tarama[YAKIN_TOHUM].cozumsuz_orani() == 0.0


def test_soguk_tohum_da_ayni_durusu_buluyor(tarama: dict) -> None:
    """Çözüm, hedefi üreten duruşun ta kendisidir — soğuk tohumdan bile.

    Bu bir şans değil, j3 limitinin sonucu: aralığı [0.5516, 2.7887] tamamen
    pozitif olduğu için dirsek aşağı dalı hiçbir zaman limitlerin içine
    düşmüyor ve poz verilince duruş tek türlü kalıyor.

    NEDEN ÖNEMLİ: duruş tek türlü olmazsa kol aynı poza başka bir duruşla
    giderek çevresine çarpabilir; doğrusal yolda ise ara nokta ortasında dal
    değiştirip savrulur. 6. eksen eklendiği ya da j3 limiti negatife
    açıldığı gün bu test DÜŞECEKTİR ve düşmesi doğrudur — o zaman duruş
    seçimi açık bir karar hâline gelmiş demektir.
    """
    for ad in (UZAK_TOHUM, YAKIN_TOHUM):
        en_kotu = tarama[ad].rapor()["durus_sicramasi_rad_en_kotu"]
        assert en_kotu == 0.0, f"{ad}: duruş sıçraması {en_kotu} rad"


def test_tarama_ayni_tohumda_ayni_sonucu_verir(
    kol: RobotDriver, robot_cfg: dict, tarama: dict
) -> None:
    """Belirlenimcilik: aynı tohum aynı sayıyı üretmezse regresyon ölçülemez."""
    tekrar = tarama_yap(
        kol,
        robot_cfg,
        tur_sayisi=int(ayarlar.al(robot_cfg, "ik.dogrulama.test_tur_sayisi")),
        rastgele_tohumu=int(ayarlar.al(robot_cfg, "ik.dogrulama.rastgele_tohumu")),
    )
    for ad in (UZAK_TOHUM, YAKIN_TOHUM):
        assert tekrar[ad].rapor() == tarama[ad].rapor()
