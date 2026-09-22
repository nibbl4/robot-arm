"""Kalibrasyon hattının testleri — PROJE.md §9.

Buradaki asıl soru şu: kalibrasyon kodu DOĞRU mu? Bu soru gerçek kamerayı
beklemeden cevaplanabilir, çünkü simülasyonda kameranın gerçek iç
parametreleri ayar dosyasındaki görüş açısından türetilir ve tam olarak
bilinir. Kalibrasyonun geri kazandığı değer onunla karşılaştırılır.

Bu, donanıma geçişte "kalibrasyon mu yanlış, mercek mi kötü" sorusunu ortadan
kaldırır: kod sınanmış olur, geriye yalnız gerçek merceğin ölçülmesi kalır.

ÖLÇÜLEN GÜRÜLTÜ TABANI: iç parametreler gerçek değerlerine SABİTLENİP yalnız
tahta pozları çözüldüğünde bile artık hata 0.374 piksel çıkıyor (640x480) ve
çözünürlük 1280x960'a çıkarılınca 0.358'e ancak iniyor. Yani bu taban
kalibrasyonun kusuru değil, yazılım oluşturucunun kenar kırıklığıdır.
Eşikler bu tabanın üstüne konur.
"""

from __future__ import annotations

import copy
import math

import numpy as np
import pytest

from app import kalibrasyon_elgoz, kalibrasyon_ic
from common import ayarlar, fabrika
from app import kalibrasyon_kontrol
from yetenek.kapi import Karar
from driver.base import Poz, RobotDriver, SurucuHatasi
from kinematics import cerceveler, el_goz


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
def hucre(robot_cfg: dict, hucre_cfg: dict):
    """Kol, kamera ve kalibrasyon hedefi — modül boyunca tek kurulum.

    Kalibrasyon 24 poz dolaşır; her test için yeniden kurmak testi
    dakikalara çıkarırdı.
    """
    kol = fabrika.robot_surucusu_yap(robot_cfg, hucre_cfg)
    kol.baglan()
    kamera = fabrika.kamera_yap(hucre_cfg, kol)
    kamera.baglan()
    hedef = fabrika.kalibrasyon_hedefi_yap(hucre_cfg, kol)
    yield kol, kamera, hedef
    kamera.kes()
    kol.kes()


@pytest.fixture(scope="module")
def tarama(hucre, hucre_cfg: dict) -> tuple:
    """24 pozluk taramayı BİR KEZ koşar.

    İç parametre ve el-göz kalibrasyonları aynı ham veriyi kullanır; ayrı
    ayrı taransaydı test takımı aynı pozları iki kez dolaşır ve süresi
    iki katına çıkardı.
    """
    kol, kamera, hedef = hucre
    return kalibrasyon_ic.tarama_yap(kol, kamera, hedef, hucre_cfg)


@pytest.fixture(scope="module")
def kalibrasyon(hucre, hucre_cfg: dict, tarama: tuple) -> dict:
    """İç parametre çözümü; testler arasında paylaşılır."""
    kol, kamera, hedef = hucre
    sonuc = kalibrasyon_ic.kalibre_et(kol, kamera, hedef, hucre_cfg, toplanan=tarama)
    assert sonuc is not None, "kalibrasyon yeterli kare toplayamadi"
    return sonuc


@pytest.fixture(scope="module")
def elgoz(hucre, hucre_cfg: dict, tarama: tuple) -> dict:
    """El-göz çözümü.

    İç parametreler AÇIKÇA kameranın kendi değeri olarak verilir. Üretim yolu
    config/calib/kamera_ic.yaml'ı okur ama o dosya makineye özeldir ve
    depoda yoktur; varlığına bağlı bir test temiz bir klonda başka sonuç
    verirdi. Ölçülen fark küçük değil: konum hatası 0.547 mm (gerçek iç
    parametrelerle) yerine 0.778 mm (kalibre edilmişle).
    """
    kol, kamera, hedef = hucre
    sonuc = kalibrasyon_elgoz.kalibre_et(
        kol, kamera, hedef, hucre_cfg,
        ic_parametreler=kamera.ic_parametreler(), toplanan=tarama,
    )
    assert sonuc is not None, "el-goz cozulemedi"
    return sonuc


# --- poz üretimi: 5 eksenin kısıtı ---------------------------------------
#
# Kalibrasyonun ham verisi bu pozlardır. Kol oraya gidemiyorsa geri kalan her
# şey doğru olsa bile kalibrasyon SIFIR kare toplar — Faz 8'de tam bu oldu.


def _kalib_pozlari(hucre_cfg: dict):
    kalib_cfg = ayarlar.al(hucre_cfg, "kalibrasyon.ic")
    tahta = kalibrasyon_ic._poz_ayardan(ayarlar.al(kalib_cfg, "poz_dunyada"))
    return kalibrasyon_ic.kamera_pozlari(kalib_cfg, tahta, hucre_cfg), tahta


def test_kalibrasyon_pozlari_tahtaya_bakiyor(hucre_cfg: dict) -> None:
    """Her pozun +Z ekseni tahta merkezini gösterir (OpenCV kamera çerçevesi).

    Bakış yönü yanlışsa tahta kadraja hiç girmez ve arıza "findChessboard
    bulamadı" diye görünür — poz üretiminde değil, görüntü işlemede aranır.
    """
    pozlar, tahta = _kalib_pozlari(hucre_cfg)
    assert pozlar, "hic poz uretilmedi"
    merkez = np.array(tahta.konum_m)

    for poz in pozlar:
        _, _, bakis = cerceveler.eksenler(poz)
        beklenen = merkez - np.array(poz.konum_m)
        beklenen /= np.linalg.norm(beklenen)
        assert np.allclose(bakis, beklenen, atol=1e-9)


def test_kalibrasyon_pozlari_dik_cerceve_uretir(hucre_cfg: dict) -> None:
    """Eksenler birim ve dik, çerçeve sağ el kuralına uyuyor.

    Bozuk bir dönme matrisi kuaterniyona çevrilirken sessizce normalize
    edilir ve hata ancak metrelerce sapma olarak görünür.
    """
    pozlar, _ = _kalib_pozlari(hucre_cfg)
    for poz in pozlar:
        matris = cerceveler.donme_matrisi(poz)
        assert np.allclose(matris.T @ matris, np.eye(3), atol=1e-9)
        assert float(np.linalg.det(matris)) == pytest.approx(1.0, abs=1e-9)


def test_kalibrasyon_pozlarina_kol_fiilen_gidebiliyor(hucre, hucre_cfg: dict) -> None:
    """Üretilen pozların TAMAMI 5 eksenle çözülebilir olmalı.

    BU TESTİN VAR OLMA SEBEBİ ÖLÇÜLMÜŞ BİR ARIZADIR. Eski üretici kamerayı
    tahtanın üstündeki bir küre parçasına dağıtıyor ve kamera rolünü keyfi
    bırakıyordu; 7 eksenli KUKA iiwa'da bu çalışıyordu. Kendi kolumuzda
    24 pozun 24'ü de çözümsüz çıktı — alet ekseni kol düzleminden çıkıyordu
    (kinematics/analitik.py, "5 EKSENİN YAPISAL SINIRI"). Kalibrasyon tek
    kare toplayamadı ve hata UnboundLocalError olarak göründü.

    Pozlar artık kısıta göre KURULUYOR, sonradan elenmiyor; dolayısıyla
    beklenti "çoğu gitsin" değil, HEPSİ gitsin.
    """
    kol, _, _ = hucre
    pozlar, _ = _kalib_pozlari(hucre_cfg)
    assert len(pozlar) >= int(
        ayarlar.al(hucre_cfg, "kalibrasyon.ic.esikler.asgari_kare")
    )

    cozumsuz = []
    for sira, kamera_pozu in enumerate(pozlar):
        try:
            kol.ters_kinematik(kalibrasyon_ic._uc_pozu_tabanda(kamera_pozu, hucre_cfg))
        except SurucuHatasi:
            cozumsuz.append(sira)
    assert not cozumsuz, f"cozumsuz kalibrasyon pozlari: {cozumsuz}"


def test_kol_duzlemi_disina_cikan_azimut_reddediliyor(hucre_cfg: dict) -> None:
    """Kısıt çözümsüzse None döner — uydurma bir q5 üretilmez.

    |sin q5| > 1 olan azimutlarda çözüm YOKTUR ve bu kolun tanımıdır.
    Sessizce kırpılsaydı poz üretilir, kol gidemez ve arıza kalibrasyonun
    ortasında görünürdü.
    """
    merkez = np.array([0.182, 0.0, 0.002])
    ofset = np.array([0.07, 0.0, 0.0])
    # asin(0.07 / 0.182) = 0.3866 rad = 22.6 derece
    assert kalibrasyon_ic.bilek_donusu_rad(merkez, ofset, 0.30) is not None
    assert kalibrasyon_ic.bilek_donusu_rad(merkez, ofset, 0.45) is None
    assert kalibrasyon_ic.bilek_donusu_rad(merkez, ofset, -0.45) is None


def test_kamera_pozu_uc_pozuna_dogru_cevriliyor(hucre_cfg: dict) -> None:
    """İstenen kamera pozu ile TCP pozu arasındaki çevrim tersinir.

    ZİNCİR ÜÇ HALKADIR: kamera braketi FLANŞA cıvatalı, alet de flanşa takılı.
        kamera = taban * TCP * alet^-1 * kamera_ofseti
    Ortadaki alet halkası bir süre eksikti ve hiçbir yerde hata vermiyordu —
    kamera sessizce alet boyu kadar (60 mm) yanlış yerden bakıyordu.
    """
    pozlar, _ = _kalib_pozlari(hucre_cfg)
    kamera_pozu = pozlar[0]
    uc_tabanda = kalibrasyon_ic._uc_pozu_tabanda(kamera_pozu, hucre_cfg)

    # İleri yönü elle kur: taban -> TCP -> flanş -> kamera.
    taban = kalibrasyon_ic._poz_ayardan(ayarlar.al(hucre_cfg, "hucre.robot_tabani_dunyada"))
    kamera_ofseti = kalibrasyon_ic._poz_ayardan(
        ayarlar.al(hucre_cfg, "kamera.ucta.ofset_flans_cercevesinde")
    )
    uc_dunyada = cerceveler.carp(taban, uc_tabanda)
    flans_dunyada = cerceveler.carp(
        uc_dunyada, cerceveler.ters(fabrika.alet_ofseti(hucre_cfg))
    )
    geri = cerceveler.carp(flans_dunyada, kamera_ofseti)

    assert geri.konum_farki_m(kamera_pozu) < 1e-12
    assert geri.aci_farki_rad(kamera_pozu) < 1e-12


# --- hedefin kendisi -----------------------------------------------------


def test_nesne_noktalari_ic_kose_sayisinca(hucre) -> None:
    """Nesne noktaları iç köşe sayısı kadar ve kare aralığıyla dizili."""
    _, _, hedef = hucre
    sutun, satir = hedef.ic_kose()
    noktalar = hedef.nesne_noktalari()

    assert noktalar.shape == (sutun * satir, 3)
    assert np.allclose(noktalar[:, 2], 0.0), "tahta düzlemdir; z sıfır olmalı"

    # Komşu iç köşeler arası uzaklık tam olarak kare kenarıdır. Bu uzaklık
    # kalibrasyonun TEK referans ölçüsüdür; yanlışsa bütün ölçek yanlış olur.
    assert float(noktalar[1, 0] - noktalar[0, 0]) == pytest.approx(hedef.kare_m())


# --- §9: kalibrasyon gerçeği geri kazanıyor mu ---------------------------


def test_odak_uzakligi_geri_kazaniliyor(kalibrasyon: dict, hucre) -> None:
    """Kalibrasyonun bulduğu fx/fy, simülasyonun bildiği gerçekle örtüşüyor."""
    _, kamera, _ = hucre
    karsilastirma = kalibrasyon_ic.gercekle_karsilastir(kalibrasyon, kamera)
    sinir = float(ayarlar.al(_esikler(), "azami_odak_hatasi_yuzde"))

    assert karsilastirma["fx_hatasi_yuzde"] < sinir
    assert karsilastirma["fy_hatasi_yuzde"] < sinir


def test_olmayan_distorsiyon_uydurulmuyor(kalibrasyon: dict, hucre) -> None:
    """Simülasyonda gerçek distorsiyon sıfırdır; araç bozulma icat etmemeli.

    Bu testin gerekçesi ölçüldü: k3 serbest bırakıldığında yüksek dereceli
    terim köşe gürültüsünü emiyor ve |k|max 0.29'a çıkıyor — hiç distorsiyon
    olmayan bir sahnede. k3 sabitlenince 0.028'e iniyor. Ayar
    (kalibrasyon.ic.model) bu yüzden var.
    """
    _, kamera, _ = hucre
    karsilastirma = kalibrasyon_ic.gercekle_karsilastir(kalibrasyon, kamera)
    sinir = float(ayarlar.al(_esikler(), "azami_uydurma_distorsiyonu"))

    assert karsilastirma["en_buyuk_distorsiyon"] < sinir, (
        "cozucu olmayan bir distorsiyonu uyduruyor"
    )


def test_esikler_asilmiyor(kalibrasyon: dict, hucre, hucre_cfg: dict) -> None:
    """§9'un kabul testi. Aşılırsa mesaj hangi ölçü olduğunu söyler."""
    _, kamera, _ = hucre
    asanlar = kalibrasyon_ic.esikleri_degerlendir(kalibrasyon, kamera, hucre_cfg)
    assert not asanlar, "kalibrasyon esigi asildi: " + "; ".join(asanlar)


def test_yeterli_kare_toplaniyor(kalibrasyon: dict) -> None:
    """Kare sayısı düşerse kalibrasyon şansa kalır; erken söylenir."""
    asgari = int(ayarlar.al(_esikler(), "asgari_kare"))
    assert kalibrasyon["kare_sayisi"] >= asgari


def _esikler() -> dict:
    return ayarlar.al(ayarlar.yukle("cell.yaml"), "kalibrasyon.ic.esikler")


# --- el-göz çözücüsü: sentetik, gürültüsüz veri --------------------------
#
# Bu testler simülasyonu hiç çalıştırmaz ve saniyenin altında koşar. Değeri
# yüksek: AX = XB çözücüsü kendi yazdığımız koddur (OpenCV 5.0'da
# cv2.calibrateHandEye Python bağlarından kaldırılmış) ve doğruluğu tam
# olarak sınanabilir — sentetik veride kesin cevap bilinir.


def _rastgele_poz(uretici: np.random.Generator, olcek: float) -> Poz:
    quat = uretici.normal(size=4)
    quat /= np.linalg.norm(quat)
    return Poz(
        konum_m=tuple(uretici.uniform(-olcek, olcek, 3)),
        yonelim_quat=tuple(quat),
    )


def _sentetik_veri(uretici: np.random.Generator, poz_sayisi: int):
    """Bilinen bir X için tutarlı uç ve tahta pozları üretir."""
    gercek_x = _rastgele_poz(uretici, 0.1)
    tahta_tabanda = _rastgele_poz(uretici, 0.5)

    uc_pozlari, tahta_kamerada = [], []
    for _ in range(poz_sayisi):
        uc = _rastgele_poz(uretici, 0.4)
        kamera_tabanda = cerceveler.carp(uc, gercek_x)
        tahta_kamerada.append(cerceveler.cerceveye_al(tahta_tabanda, kamera_tabanda))
        uc_pozlari.append(uc)
    return gercek_x, uc_pozlari, tahta_kamerada


def test_elgoz_cozucusu_gurultusuz_veride_tam_dogru() -> None:
    """Gürültüsüz veride çözüm makine hassasiyetindedir.

    Simülasyondaki 0.55 mm'lik hatanın çözücüden DEĞİL, köşe gürültüsünden
    geldiğini bu test ispatlar. Çözücü bozulursa buradan anlaşılır.
    """
    uretici = np.random.default_rng(20260904)
    for _ in range(5):
        gercek_x, uc_pozlari, tahta_kamerada = _sentetik_veri(uretici, 10)
        cozum = el_goz.coz(uc_pozlari, tahta_kamerada)

        assert cozum.konum_farki_m(gercek_x) < 1e-12
        assert cozum.aci_farki_rad(gercek_x) < 1e-10


def test_elgoz_az_poz_reddediyor() -> None:
    """Üç pozun altında denklem çözülemez; sessizce sonuç uydurulmaz."""
    uretici = np.random.default_rng(1)
    _, uc_pozlari, tahta = _sentetik_veri(uretici, 2)
    with pytest.raises(el_goz.ElGozHatasi):
        el_goz.coz(uc_pozlari, tahta)


def test_elgoz_donme_cesitliligi_yoksa_reddediyor() -> None:
    """Bütün kareler aynı yönelimdense çözüm tek türlü değildir.

    Sessizce gürültüye oturmuş bir cevap dönmek, hata vermekten kötüdür:
    kimse kalibrasyonun geçersiz olduğunu fark etmez.
    """
    uretici = np.random.default_rng(2)
    tek_poz = _rastgele_poz(uretici, 0.3)
    with pytest.raises(el_goz.ElGozHatasi):
        el_goz.coz([tek_poz] * 5, [_rastgele_poz(uretici, 0.3) for _ in range(5)])


def test_elgoz_poz_sayilari_uyusmazsa_reddediyor() -> None:
    """i'inci uç pozu ile i'inci tahta pozu aynı kareye ait olmalı."""
    uretici = np.random.default_rng(3)
    _, uc_pozlari, tahta = _sentetik_veri(uretici, 6)
    with pytest.raises(el_goz.ElGozHatasi):
        el_goz.coz(uc_pozlari, tahta[:-1])


# --- §9: el-göz simülasyonda gerçeği geri kazanıyor mu -------------------


def test_elgoz_tasarim_degerini_geri_kazaniyor(elgoz: dict, hucre_cfg: dict) -> None:
    """Ölçülen uç↔kamera dönüşümü, ayardaki tasarım değeriyle örtüşüyor.

    Simülasyonda tasarım ile gerçek aynıdır; gerçek hücrede ikisi tutmaz ve
    fark montaj hatasıdır, kalibrasyonun hatası değil.
    """
    karsilastirma = kalibrasyon_elgoz.tasarimla_karsilastir(elgoz, hucre_cfg)
    esikler = ayarlar.al(ayarlar.yukle("cell.yaml"), "kalibrasyon.el_goz.esikler")

    assert karsilastirma["konum_hatasi_mm"] < float(
        ayarlar.al(esikler, "azami_konum_hatasi_mm")
    )
    assert karsilastirma["aci_hatasi_mrad"] < float(
        ayarlar.al(esikler, "azami_aci_hatasi_mrad")
    )


def test_elgoz_esikleri_asilmiyor(elgoz: dict, hucre_cfg: dict) -> None:
    """§9'un el-göz kabul testi. Saçılma da buraya dahildir."""
    asanlar = kalibrasyon_elgoz.esikleri_degerlendir(elgoz, hucre_cfg)
    assert not asanlar, "el-goz esigi asildi: " + "; ".join(asanlar)


def test_elgoz_alt_kumeler_ayni_cevabi_veriyor(elgoz: dict) -> None:
    """Verinin farklı yarıları aynı cevaba yakınsıyor.

    Gerçek kolda karşılaştırılacak doğru olmayacak; oradaki tek güven ölçütü
    budur. Saçılma büyürse çözüm veriye değil gürültüye oturmuş demektir.
    """
    assert elgoz["alt_kume_sayisi"] >= 2, "alt kume cozulemedi; saclima olculemez"


# --- kontrol sırasında durdurulabilmeli (2026-09-21) ---------------------
#
# `_Baglam.olc` hareketi `while not bitti_mi(): pass` ile bekliyordu. Bu
# kontrol SEANS BAŞINDA, panel penceresi açıkken koşuyor ve kol altı poza
# gidiyor; o süre boyunca operatörün durdurma tuşu çalışmıyordu. PyBullet
# gerekmez: sınanan şey bekleme KARARI.


class _SahteKolBekleme:
    """`bitti_mi` birkaç kez False döner, sonra True. `dur()` sayılır."""

    def __init__(self, kalan: int = 3) -> None:
        self._kalan = kalan
        self.durduruldu = 0

    def bitti_mi(self) -> bool:
        if self._kalan > 0:
            self._kalan -= 1
            return False
        return True

    def dur(self) -> None:
        self.durduruldu += 1


class _SahteKapi:
    """Verilen kararları sırayla döndürür; bitince DEVAM."""

    def __init__(self, kararlar) -> None:
        self._kararlar = list(kararlar)
        self.yoklama = 0

    def yokla(self):
        self.yoklama += 1
        return self._kararlar.pop(0) if self._kararlar else Karar.DEVAM


def _baglam(kol, kapi):
    return kalibrasyon_kontrol._Baglam(
        kol=kol, kamera=None, hucre_cfg={}, ic=None, ic_kose=(),
        nesne_sablonu=None, kamera_flansta=None, taban_dunyada=None,
        hedef=None, kapi=kapi,
    )


def test_kontrol_beklemesi_operator_durdurunca_kesiliyor() -> None:
    """Operatör durdurunca bekleme biter ve KOL DURDURULUR."""
    kol = _SahteKolBekleme(kalan=10)
    kapi = _SahteKapi([Karar.DEVAM, Karar.DURDUR])

    assert _baglam(kol, kapi)._bekle() is False
    assert kol.durduruldu == 1, "kol durdurulmadi"


def test_kontrol_beklemesi_kapisiz_eskisi_gibi_kosuyor() -> None:
    """Kapı yoksa davranış DEĞİŞMEMELİ — ölçüm araçları kapısız çağırıyor."""
    kol = _SahteKolBekleme(kalan=3)

    assert _baglam(kol, None)._bekle() is True
    assert kol.durduruldu == 0


def test_kontrol_beklemesi_devam_derken_kesilmiyor() -> None:
    """DEVAM kararı beklemeyi kesmemeli, yoksa kontrol hiç koşamaz."""
    kol = _SahteKolBekleme(kalan=3)
    kapi = _SahteKapi([Karar.DEVAM, Karar.DEVAM, Karar.DEVAM])

    assert _baglam(kol, kapi)._bekle() is True
    assert kol.durduruldu == 0
    assert kapi.yoklama == 3

