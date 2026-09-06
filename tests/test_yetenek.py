"""Yetenek katmanı testleri — sahte sürücüyle, simülatör açılmadan.

`RobotDriver` soyut bir arayüz olduğu için sahte uygulama yazmak kolaydır ve
bu, arayüzün gerçekten donanımdan bağımsız olduğunun kanıtıdır: yetenekler
PyBullet'i değil arayüzü tanıyor.

Buradaki testler yeteneklerin KARAR mantığını sınar — hata durumunda ne
yapıldığını. Gerçek hareket testleri pahalıdır (tests/test_senaryo.py) ve
az sayıda tutulur; hata yollarını orada üretmek zordur, burada kolaydır.
"""

from __future__ import annotations

import math

import pytest

from common import ayarlar
from common.parca_modeli import DelikModeli, ParcaModeli
from driver.base import DurumKodu, IKCozumsuz, LimitIhlali, Poz, RobotDurumu
from yetenek import sonuclar
from yetenek.dolasma import HATA_ATLA_DEVAM, HATA_DURDUR, hedefleri_dolas
from yetenek.hareket import dokun, git
from yetenek.hucre import Hucre

# Delik ağzının DÜNYA çerçevesindeki yüksekliği: çalışma yüzeyi + plaka
# kalınlığı. Yetenek katmanı hedefleri dünya çerçevesinde alır.
UST_YUZEY_Z_M = 0.306


def _taban_z_m(hucre_cfg: dict) -> float:
    """Robot tabanının dünyadaki yüksekliği.

    Kolun komutları TABAN çerçevesindedir; yetenekler dünyadan tabana
    çeviriyor (yetenek/hucre.py). Taban 2026-09-05'te çalışma yüzeyine
    monte edildi (z = 0.30) ve iki çerçeve artık çakışmıyor — bu testlerin
    beklentileri o güne kadar farkı görmediği için dünya sayısıyla yazılıydı.
    """
    return float(ayarlar.al(hucre_cfg, "hucre.robot_tabani_dunyada.konum_m")[2])


class SahteKol:
    """Komutları kaydeden, sonucu testin belirlediği sahte sürücü.

    Gerçek sürücünün üç davranışını taklit eder: hareket komutları bloklamaz,
    bitti_mi() yoklanır, başarı durum_al() ile anlaşılır.
    """

    def __init__(
        self,
        dusecek_komut: int | None = None,
        dusme_tipi: str = "durum",
        varis_kaymasi_m: tuple[float, float, float] = (0.0, 0.0, 0.0),
    ) -> None:
        self.komutlar: list[tuple[str, Poz | None]] = []
        self.poz = Poz(konum_m=(0.5, 0.0, 0.5), yonelim_quat=(0.0, 0.0, 0.0, 1.0))
        self.zaman_s = 0.0
        self._dusecek_komut = dusecek_komut
        self._dusme_tipi = dusme_tipi
        # Kol hedefe TAM oturmaz; varış kayması gerçek kolun sapmasını taklit
        # eder. Sıfır kayma "sapma yok" demektir ve sapmanın işaretini sınayan
        # testler bunu ayırt edemezdi.
        self._varis_kaymasi_m = varis_kaymasi_m
        self._durum = DurumKodu.HAZIR
        # Kolun bilinen başlangıç duruşu — ters_kinematik açıklamasına bakınız.
        self._durus = tuple(
            ayarlar.al(ayarlar.yukle("robot.yaml"), "robot.baslangic_eklem_acilari_rad")
        )

    def _komut(self, ad: str, hedef: Poz) -> None:
        self.komutlar.append((ad, hedef))
        self.zaman_s += 1.0
        if self._dusecek_komut is not None and len(self.komutlar) == self._dusecek_komut:
            if self._dusme_tipi == "ik":
                raise IKCozumsuz("test")
            if self._dusme_tipi == "limit":
                raise LimitIhlali("test")
            self._durum = DurumKodu.HATA
            return
        self._durum = DurumKodu.HAZIR
        self.poz = Poz(
            konum_m=tuple(
                deger + kayma
                for deger, kayma in zip(hedef.konum_m, self._varis_kaymasi_m)
            ),
            yonelim_quat=hedef.yonelim_quat,
        )

    def poz_git(self, hedef: Poz, hiz_olcegi=None) -> None:
        self._komut("poz_git", hedef)

    def dogrusal_git(self, hedef: Poz, hiz_olcegi=None) -> None:
        self._komut("dogrusal_git", hedef)

    def eklem_git(self, acilar, hiz_olcegi=None) -> None:
        self.komutlar.append(("eklem_git", None))
        self._durum = DurumKodu.HAZIR

    def bitti_mi(self) -> bool:
        return True

    def ters_kinematik(self, hedef: Poz, tohum=None):
        """Sürücü arayüzünün parçası (driver/base.py) — sahte de uygulamalı.

        2026-09-06'da eklendi: çarpışma koruması (yetenek/koruma.py) yolu
        taramak için sürücünün kendi çözücüsünü kullanıyor ve sahte kol onu
        uygulamadığı için on test birden düştü. Sahtenin eksikliği, korumanın
        hatası değildi — arayüzün bir metodu taklit edilmemişti.

        Sabit duruş döner: bu testler HAREKET MANTIĞINI sınıyor (komut
        sırası, hata yolları), kinematiği değil. Korumanın kendi testleri
        gerçek sürücüyle koşuyor (tests/test_koruma.py).
        """
        return self._durus

    def eklem_limitleri_rad(self):
        return tuple((-3.0, 3.0) for _ in self._durus)

    def durum_al(self) -> RobotDurumu:
        return RobotDurumu(
            eklem_acilari_rad=self._durus,
            eklem_hizlari_rad_s=tuple(0.0 for _ in self._durus),
            uc_pozu_robot_tabaninda=self.poz,
            # Sahte sürücüde alet ofseti yok: TCP ile flanş çakışık.
            flans_pozu_robot_tabaninda=self.poz,
            durum=self._durum,
            zaman_damgasi_s=self.zaman_s,
        )


@pytest.fixture(scope="module")
def cfgler() -> tuple[dict, dict, dict]:
    return ayarlar.yukle("robot.yaml"), ayarlar.yukle("cell.yaml"), ayarlar.yukle("vision.yaml")


def _hucre(kol: SahteKol, cfgler) -> Hucre:
    robot_cfg, hucre_cfg, vision_cfg = cfgler
    return Hucre(
        kol=kol, kamera=None, dedektor=None, model=None,
        robot_cfg=robot_cfg, hucre_cfg=hucre_cfg, vision_cfg=vision_cfg,
    )


DOKUN_CFG = {
    "yaklasma_yuksekligi_m": 0.06,
    "inis_derinligi_m": 0.0,
    "temas_bekleme_s": 0.0,
    "uc_roll_pitch_rad": [math.pi, 0.0],
    "yaw_otomatik": True,
}


def _hedef_poz() -> Poz:
    return Poz(konum_m=(0.55, 0.02, UST_YUZEY_Z_M), yonelim_quat=(0.0, 0.0, 0.0, 1.0))


# --- git -----------------------------------------------------------------


def test_git_ik_cozumsuzde_istisna_firlatmaz(cfgler) -> None:
    """Yetenekler istisna fırlatmaz; sebep döner. Tek delik bütün çevrimi düşürmemeli."""
    kol = SahteKol(dusecek_komut=1, dusme_tipi="ik")
    sonuc = git(_hucre(kol, cfgler), _hedef_poz())

    assert not sonuc.basarili
    assert sonuc.sebep == sonuclar.SEBEP_IK_COZUMSUZ


def test_git_limit_ihlalinde_sebep_dondurur(cfgler) -> None:
    kol = SahteKol(dusecek_komut=1, dusme_tipi="limit")
    sonuc = git(_hucre(kol, cfgler), _hedef_poz())

    assert not sonuc.basarili
    assert sonuc.sebep == sonuclar.SEBEP_LIMIT_IHLALI


def test_git_durum_hatada_zaman_asimi_bildirir(cfgler) -> None:
    """bitti_mi() "vardım" demez, "hareket bitti" der; ayrımı durum yapar."""
    kol = SahteKol(dusecek_komut=1, dusme_tipi="durum")
    sonuc = git(_hucre(kol, cfgler), _hedef_poz())

    assert not sonuc.basarili
    assert sonuc.sebep == sonuclar.SEBEP_ZAMAN_ASIMI


def test_git_basarilida_fiili_pozu_dondurur(cfgler) -> None:
    kol = SahteKol()
    sonuc = git(_hucre(kol, cfgler), _hedef_poz())

    assert sonuc.basarili
    assert sonuc.varilan_poz_dunyada is not None
    assert sonuc.sure_s > 0.0


# --- dokun ---------------------------------------------------------------


def test_dokun_yaklasma_inis_kalkis_sirasini_izler(cfgler) -> None:
    """İniş ve kalkış DÜZ ÇİZGİ olmalı: serbest yolda uç plakadan geçebilir."""
    kol = SahteKol()
    sonuc = dokun(_hucre(kol, cfgler), "vida_1_1", _hedef_poz(), DOKUN_CFG)

    assert sonuc.basarili
    assert [ad for ad, _ in kol.komutlar] == ["poz_git", "dogrusal_git", "dogrusal_git"]

    # Komutlar TABAN çerçevesindedir; beklenen değer de oraya indirilir.
    agiz_z = UST_YUZEY_Z_M - _taban_z_m(cfgler[1])
    yaklasma_z = kol.komutlar[0][1].konum_m[2]
    inis_z = kol.komutlar[1][1].konum_m[2]
    kalkis_z = kol.komutlar[2][1].konum_m[2]
    assert yaklasma_z == pytest.approx(agiz_z + 0.06)
    assert inis_z == pytest.approx(agiz_z)
    assert kalkis_z == pytest.approx(yaklasma_z)


def test_dokun_yaw_kolun_uzanma_yonune_hizalanir(cfgler) -> None:
    """Yaw keyfi değil: hizalanmazsa bilek limite dayanır ve IK çözülemez."""
    kol = SahteKol()
    hedef = Poz(konum_m=(0.55, 0.16, UST_YUZEY_Z_M), yonelim_quat=(0.0, 0.0, 0.0, 1.0))

    dokun(_hucre(kol, cfgler), "vida_1_2", hedef, DOKUN_CFG)

    komutlanan = kol.komutlar[0][1]
    x, y, z, w = komutlanan.yonelim_quat
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    assert yaw == pytest.approx(math.atan2(0.16, 0.55), abs=1e-6)


def test_dokun_inis_dusunce_kol_geri_cekilir(cfgler) -> None:
    """Kol deliğin içinde takılı kalırsa sonraki hedef de düşer — kurtarma şart."""
    kol = SahteKol(dusecek_komut=2, dusme_tipi="ik")
    sonuc = dokun(_hucre(kol, cfgler), "vida_1_1", _hedef_poz(), DOKUN_CFG)

    assert not sonuc.basarili
    assert sonuc.sebep == sonuclar.SEBEP_IK_COZUMSUZ
    # 3. komut kurtarma: yaklaşma yüksekliğine geri çekilme.
    assert len(kol.komutlar) == 3
    assert kol.komutlar[2][0] == "poz_git"
    assert kol.komutlar[2][1].konum_m[2] == pytest.approx(
        UST_YUZEY_Z_M - _taban_z_m(cfgler[1]) + 0.06
    )


def test_dokun_yaklasma_dusunce_inis_denenmez(cfgler) -> None:
    """Yaklaşamadıysak inmeye kalkmak kolu bilinmeyen bir yerden indirmektir."""
    kol = SahteKol(dusecek_komut=1, dusme_tipi="ik")
    sonuc = dokun(_hucre(kol, cfgler), "vida_1_1", _hedef_poz(), DOKUN_CFG)

    assert not sonuc.basarili
    assert [ad for ad, _ in kol.komutlar] == ["poz_git"]


def test_dokun_kalkis_dusunce_sapma_yine_raporlanir(cfgler) -> None:
    """İniş ölçümü kalkıştan önce alınır; kalkış düşse de sayı kaybolmaz."""
    kol = SahteKol(dusecek_komut=3, dusme_tipi="durum")
    sonuc = dokun(_hucre(kol, cfgler), "vida_1_1", _hedef_poz(), DOKUN_CFG)

    assert not sonuc.basarili
    assert sonuc.sebep == sonuclar.SEBEP_KALKAMADI
    assert sonuc.uc_pozu_dunyada is not None


# --- hedefleri_dolas -----------------------------------------------------


class SahteHedef:
    def __init__(self, ad: str, x: float) -> None:
        self.model_adi = ad
        self.poz_dunyada = Poz(konum_m=(x, 0.0, UST_YUZEY_Z_M), yonelim_quat=(0.0, 0.0, 0.0, 1.0))
        self.guven = 0.9


def test_dolasma_bir_delik_dusunce_devam_eder(cfgler) -> None:
    """Sanayide olağan olan: deliği atla, say, devam et."""
    kol = SahteKol(dusecek_komut=2, dusme_tipi="ik")
    hedefler = [SahteHedef("a", 0.52), SahteHedef("b", 0.55), SahteHedef("c", 0.58)]

    sonuc = hedefleri_dolas(_hucre(kol, cfgler), hedefler, DOKUN_CFG, HATA_ATLA_DEVAM)

    assert not sonuc.basarili
    assert sonuc.basarisiz_sayisi == 1
    assert len(sonuc.dokunuslar) == 3, "diger hedefler denenmeli"
    assert sonuc.dokunuslar[1].basarili and sonuc.dokunuslar[2].basarili


def test_dolasma_durdur_secenegi_ilk_hatada_durur(cfgler) -> None:
    kol = SahteKol(dusecek_komut=2, dusme_tipi="ik")
    hedefler = [SahteHedef("a", 0.52), SahteHedef("b", 0.55), SahteHedef("c", 0.58)]

    sonuc = hedefleri_dolas(_hucre(kol, cfgler), hedefler, DOKUN_CFG, HATA_DURDUR)

    assert len(sonuc.dokunuslar) == 1
    assert sonuc.basarisiz_sayisi == 1


def test_dolasma_bos_hedef_listesi_cokmez(cfgler) -> None:
    sonuc = hedefleri_dolas(_hucre(SahteKol(), cfgler), [], DOKUN_CFG)

    assert not sonuc.basarili
    assert sonuc.sebep == sonuclar.SEBEP_HEDEF_YOK


def test_dolasma_hepsi_basarilida_basarili(cfgler) -> None:
    kol = SahteKol()
    hedefler = [SahteHedef("a", 0.52), SahteHedef("b", 0.55)]

    sonuc = hedefleri_dolas(_hucre(kol, cfgler), hedefler, DOKUN_CFG)

    assert sonuc.basarili
    assert sonuc.basarisiz_sayisi == 0
    assert len(sonuc.dokunuslar) == 2


# --- dikey sapma (2026-09-06) --------------------------------------------
#
# NEDEN BU TESTLER VAR: dikey bileşen 2026-09-06'ya kadar HİÇ ölçülmüyordu.
# §3'ün birincil ölçütü yalnız yataydı (_yatay_uzaklik_m) ve ölçülünce en
# derin bastırma 3.124 mm çıktı — en kötü yatay kol bileşeninin altı katı.
# İki şey birden korunuyor: bileşenin var olması ve İŞARETİNİN korunması.


def test_dikey_sapma_bastirmada_negatif(cfgler) -> None:
    """Uç komutlanan düzlemin ALTINA inerse dikey sapma negatif olmalı.

    Gerçek hücrede bunun karşılığı plakaya bastırmaktır: basılmış kol eğilir,
    plaka kayar ya da motor kilitlenir. İşaret kaybolursa bu, hedefe hiç
    değmemekle aynı sayıya düşer.
    """
    kol = SahteKol(varis_kaymasi_m=(0.0, 0.0, -0.003))
    sonuc = dokun(_hucre(kol, cfgler), "delik", _hedef_poz(), DOKUN_CFG)

    assert sonuc.dikey_sapma_m == pytest.approx(-0.003, abs=1e-9)

    # 3 mm'lik bastırma, ayardaki bütçeyi (2 mm) AŞIYOR ve dokunuş bu yüzden
    # başarısız sayılıyor — 2026-09-06'da eklenen bastırma bütçesi
    # (config/robot.yaml, carpisma.bastirma_butcesi_m). Test o davranışı
    # birlikte sınıyor: işaret korunmalı VE bütçe aşımı görünmeli. İkisi ayrı
    # şeydir; sapma raporlanmadan reddedilseydi, ne kadar bastırdığı
    # kaybolurdu ve bir sonraki ölçüm dayanaksız kalırdı.
    assert not sonuc.basarili
    assert sonuc.sebep == sonuclar.SEBEP_BASTIRMA_BUTCESI


def test_dikey_sapma_degmemede_pozitif(cfgler) -> None:
    """Uç düzlemin ÜSTÜNDE kalırsa dikey sapma pozitif olmalı.

    Bastırmanın tersi bir arızadır: iş yapılmamıştır. İkisi aynı işaretle
    raporlanırsa ortalamada birbirini götürür ve ikisi de görünmez olur.
    """
    kol = SahteKol(varis_kaymasi_m=(0.0, 0.0, 0.002))
    sonuc = dokun(_hucre(kol, cfgler), "delik", _hedef_poz(), DOKUN_CFG)

    assert sonuc.basarili
    assert sonuc.dikey_sapma_m == pytest.approx(0.002, abs=1e-9)


def test_yatay_sapma_dikey_hatadan_etkilenmez(cfgler) -> None:
    """İki bileşen AYRI kalmalı: saf dikey hata yatay sapmayı kıpırdatmamalı.

    §3'teki bütün geçmiş sayılar yataydır. Dikey bileşen yataya sızarsa o
    tablo sessizce anlamını değiştirir ve hiçbir satırı eskisiyle
    karşılaştırılamaz — bu yüzden dikey bileşen yerine değil YANINA kondu.
    """
    kol = SahteKol(varis_kaymasi_m=(0.0, 0.0, -0.005))
    sonuc = dokun(_hucre(kol, cfgler), "delik", _hedef_poz(), DOKUN_CFG)

    assert sonuc.sapma_m == pytest.approx(0.0, abs=1e-12)
    assert sonuc.dikey_sapma_m == pytest.approx(-0.005, abs=1e-9)


def test_yatay_sapma_yatay_hatayi_olcer(cfgler) -> None:
    """Karşı sınav: yatay kayma varken yatay sapma onu göstermeli."""
    kol = SahteKol(varis_kaymasi_m=(0.003, 0.004, 0.0))
    sonuc = dokun(_hucre(kol, cfgler), "delik", _hedef_poz(), DOKUN_CFG)

    assert sonuc.sapma_m == pytest.approx(0.005, abs=1e-9)
    assert sonuc.dikey_sapma_m == pytest.approx(0.0, abs=1e-12)
