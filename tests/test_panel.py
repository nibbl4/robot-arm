"""Operatör panelinin testleri — Faz 11.

Buradaki testler PENCERE AÇMAZ ve SİMÜLATÖR KURMAZ: sınanan şey çizim değil,
KARAR yollarıdır. Kapı (yetenek/kapi.py) soyut bir sözleşme olduğu için sahte
bir uygulama yazmak kolaydır ve bu, sözleşmenin gerçekten sunumdan bağımsız
olduğunun kanıtıdır.

Korunan şey bir sayı değil bir DAVRANIŞ: kol hareket ederken durdurulabilmeli
ve durduktan sonra kendiliğinden bir sonraki işe geçmemeli. §13 bunu bir
güvenlik şartı olarak yazıyor ve Faz 15'ten (gerçek sürücü) önce bitmesini
istiyor.
"""

from __future__ import annotations

import math

import pytest

from common import ayarlar
from driver.base import DurumKodu, IKCozumsuz, Poz, RobotDurumu
from yetenek import sonuclar
from yetenek import hedefler as hedefler_modulu
from yetenek.dolasma import HATA_ATLA_DEVAM, hedefleri_dolas
from yetenek.hatalar import SINIF_KURTARILABILIR, HataSiniflari
from yetenek.hareket import dokun, git
from yetenek.hucre import Hucre
from yetenek.kapi import (
    CEVAP_ATLA,
    CEVAP_DURDUR,
    CEVAP_TURU_BITIR,
    CEVAP_YENIDEN_DENE,
    Karar,
    OperatorKapisi,
    OtomatikKapi,
    Soru,
)

UST_YUZEY_Z_M = 0.306

DOKUN_CFG = {
    "yaklasma_yuksekligi_m": 0.06,
    "inis_derinligi_m": 0.0,
    "temas_bekleme_s": 0.0,
    "uc_roll_pitch_rad": [math.pi, 0.0],
    "yaw_otomatik": True,
}


# --- sahteler ------------------------------------------------------------


class YavasKol:
    """Hareketi ANINDA bitmeyen sahte sürücü.

    tests/test_yetenek.py'deki SahteKol'dan tek farkı bu ve fark bu dosyanın
    var oluş sebebi: `bitti_mi()` derhâl True dönerse bekleme döngüsü hiç
    dönmez, kapı hiç yoklanmaz ve "hareketin ORTASINDA durdur" sınanamaz.
    """

    def __init__(self, adim_sayisi: int = 5) -> None:
        self.komutlar: list[tuple[str, Poz | None]] = []
        self.dur_sayisi = 0
        self.poz = Poz(konum_m=(0.5, 0.0, 0.5), yonelim_quat=(0.0, 0.0, 0.0, 1.0))
        self.zaman_s = 0.0
        self._adim_sayisi = adim_sayisi
        self._kalan = 0
        self._hedef: Poz | None = None
        self._durum = DurumKodu.HAZIR
        self._durus = tuple(
            ayarlar.al(ayarlar.yukle("robot.yaml"), "robot.baslangic_eklem_acilari_rad")
        )

    def _komut(self, ad: str, hedef: Poz | None) -> None:
        self.komutlar.append((ad, hedef))
        self.zaman_s += 1.0
        self._kalan = self._adim_sayisi
        self._hedef = hedef
        self._durum = DurumKodu.CALISIYOR

    def poz_git(self, hedef: Poz, hiz_olcegi=None) -> None:
        self._komut("poz_git", hedef)

    def dogrusal_git(self, hedef: Poz, hiz_olcegi=None) -> None:
        self._komut("dogrusal_git", hedef)

    def eklem_git(self, acilar, hiz_olcegi=None) -> None:
        self._komut("eklem_git", None)

    def dur(self) -> None:
        """Gerçek sürücünün sözleşmesi: komutu İPTAL eder, HAZIR'a döner."""
        self.dur_sayisi += 1
        self._kalan = 0
        self._hedef = None
        self._durum = DurumKodu.HAZIR

    def bitti_mi(self) -> bool:
        self.zaman_s += 0.1
        if self._kalan <= 0:
            return True
        self._kalan -= 1
        if self._kalan == 0:
            # Hareket kendiliğinden bitti: hedefe varıldı.
            if self._hedef is not None:
                self.poz = self._hedef
            self._durum = DurumKodu.HAZIR
            return True
        return False

    def ters_kinematik(self, hedef: Poz, tohum=None):
        return self._durus

    def eklem_limitleri_rad(self):
        return tuple((-3.0, 3.0) for _ in self._durus)

    def durum_al(self) -> RobotDurumu:
        return RobotDurumu(
            eklem_acilari_rad=self._durus,
            eklem_hizlari_rad_s=tuple(0.0 for _ in self._durus),
            uc_pozu_robot_tabaninda=self.poz,
            flans_pozu_robot_tabaninda=self.poz,
            durum=self._durum,
            zaman_damgasi_s=self.zaman_s,
        )


class ScriptliKapi(OperatorKapisi):
    """Kararları önceden yazılmış kapı. Tükendiğinde DEVAM der."""

    def __init__(self, kararlar=(), devam_kararlari=(), cevaplar=()) -> None:
        self._kararlar = list(kararlar)
        self._devam_kararlari = list(devam_kararlari)
        self._cevaplar = list(cevaplar)
        self.sorulanlar: list[Soru] = []
        self.devam_bekleme_sayisi = 0

    def yokla(self) -> Karar:
        return self._kararlar.pop(0) if self._kararlar else Karar.DEVAM

    def devam_bekle(self) -> Karar:
        self.devam_bekleme_sayisi += 1
        return self._devam_kararlari.pop(0) if self._devam_kararlari else Karar.DEVAM

    def sor(self, soru: Soru):
        self.sorulanlar.append(soru)
        from yetenek.kapi import Cevap

        return Cevap(self._cevaplar.pop(0) if self._cevaplar else CEVAP_ATLA)


@pytest.fixture(scope="module")
def cfgler() -> tuple[dict, dict, dict]:
    return (
        ayarlar.yukle("robot.yaml"),
        ayarlar.yukle("cell.yaml"),
        ayarlar.yukle("vision.yaml"),
    )


def _hucre(kol, cfgler, kapi=None) -> Hucre:
    robot_cfg, hucre_cfg, vision_cfg = cfgler
    return Hucre(
        kol=kol, kamera=None, dedektor=None, model=None,
        robot_cfg=robot_cfg, hucre_cfg=hucre_cfg, vision_cfg=vision_cfg,
        kapi=kapi,
    )


def _hedef_poz(x: float = 0.55) -> Poz:
    return Poz(konum_m=(x, 0.02, UST_YUZEY_Z_M), yonelim_quat=(0.0, 0.0, 0.0, 1.0))


class SahteHedef:
    def __init__(self, model_adi: str, poz: Poz) -> None:
        self.model_adi = model_adi
        self.poz_dunyada = poz


# --- kapısız davranış korunuyor mu --------------------------------------


def test_kapisiz_hucre_otomatik_kapi_takar(cfgler) -> None:
    """Kapı verilmezse davranış eskisiyle aynı olmalı — §3'ün ölçümleri buna bağlı."""
    hucre = _hucre(YavasKol(), cfgler)
    assert isinstance(hucre.kapi, OtomatikKapi)
    assert hucre.kapi.yokla() is Karar.DEVAM


def test_otomatik_kapi_hic_bloklamaz(cfgler) -> None:
    kol = YavasKol()
    sonuc = git(_hucre(kol, cfgler), _hedef_poz())
    assert sonuc.basarili
    assert kol.dur_sayisi == 0


# --- durdur --------------------------------------------------------------


def test_durdur_hareketin_ortasinda_kolu_durdurur(cfgler) -> None:
    """Güvenlik şartının kendisi: tuş, hareket BİTMEDEN etki etmeli."""
    kol = YavasKol(adim_sayisi=5)
    # İlk iki yoklama DEVAM, üçüncüsü DURDUR: hareket henüz sürüyor.
    kapi = ScriptliKapi(kararlar=[Karar.DEVAM, Karar.DEVAM, Karar.DURDUR])
    sonuc = git(_hucre(kol, cfgler, kapi), _hedef_poz())

    assert not sonuc.basarili
    assert sonuc.sebep == sonuclar.SEBEP_OPERATOR_DURDURDU
    assert kol.dur_sayisi == 1
    # Hedefe VARILMADI: kol yolda durduruldu.
    assert kol.poz.konum_m[0] != pytest.approx(_hedef_poz().konum_m[0])


def test_duraklat_devam_hareketi_yeniden_komutlar(cfgler) -> None:
    """`dur()` komutu iptal eder; devam etmek yeniden komutlamaktır."""
    kol = YavasKol(adim_sayisi=5)
    kapi = ScriptliKapi(
        kararlar=[Karar.DEVAM, Karar.DURAKLA],
        devam_kararlari=[Karar.DEVAM],
    )
    sonuc = git(_hucre(kol, cfgler, kapi), _hedef_poz())

    assert sonuc.basarili
    assert kol.dur_sayisi == 1
    assert kapi.devam_bekleme_sayisi == 1
    # AYNI hedef İKİ kez komutlandı: bir kez baştan, bir kez duraklamadan sonra.
    poz_git_komutlari = [ad for ad, _ in kol.komutlar if ad == "poz_git"]
    assert len(poz_git_komutlari) == 2


def test_duraklarken_durdurulabilir(cfgler) -> None:
    kol = YavasKol(adim_sayisi=5)
    kapi = ScriptliKapi(
        kararlar=[Karar.DURAKLA],
        devam_kararlari=[Karar.DURDUR],
    )
    sonuc = git(_hucre(kol, cfgler, kapi), _hedef_poz())

    assert not sonuc.basarili
    assert sonuc.sebep == sonuclar.SEBEP_OPERATOR_DURDURDU
    assert len([ad for ad, _ in kol.komutlar if ad == "poz_git"]) == 1


def test_durdurma_atla_devam_ete_UYMAZ(cfgler) -> None:
    """Operatör durdurduysa sıradaki deliğe GİDİLMEZ.

    `atla_devam_et` sanayide doğru varsayılandır (bir deliğin tutmaması
    olağandır), ama operatör durdurması bir arıza değil bir KARARDIR ve
    ona uygulanırsa tuşun anlamı kalmaz.
    """
    kol = YavasKol(adim_sayisi=3)
    kapi = ScriptliKapi(kararlar=[Karar.DURDUR])
    hedefler = [SahteHedef("d1", _hedef_poz(0.55)), SahteHedef("d2", _hedef_poz(0.56))]

    sonuc = hedefleri_dolas(
        _hucre(kol, cfgler, kapi), hedefler, DOKUN_CFG, HATA_ATLA_DEVAM
    )

    assert not sonuc.basarili
    assert sonuc.sebep == sonuclar.SEBEP_OPERATOR_DURDURDU
    # İKİNCİ deliğe hiç girişilmedi.
    assert len(sonuc.dokunuslar) == 1


def test_durdurulan_dokunus_kolu_guvenli_yukseklige_ceker(cfgler) -> None:
    """Uç deliğin içinde bırakılmaz — mevcut hata yolu bunu zaten yapıyor."""
    kol = YavasKol(adim_sayisi=4)
    # Yaklaşma tamam, iniş sırasında durdur.
    kapi = ScriptliKapi(
        kararlar=[Karar.DEVAM, Karar.DEVAM, Karar.DEVAM, Karar.DURDUR]
    )
    hucre = _hucre(kol, cfgler, kapi)
    sonuc = dokun(hucre, "d1", _hedef_poz(), DOKUN_CFG)

    assert not sonuc.basarili
    assert sonuc.sebep == sonuclar.SEBEP_OPERATOR_DURDURDU

    # Son komut kolu YUKARI çeken bir harekettir. Karşılaştırma TABAN
    # çerçevesinde yapılır: kola giden pozların çerçevesi odur (yetenek/hucre.py)
    # ve taban çalışma yüzeyine monte olduğu için dünya sayısıyla karşılaştırmak
    # 0.30 m'lik sessiz bir kayma üretirdi.
    delik_agzi_tabanda_z = hucre.dunyadan_tabana(_hedef_poz()).konum_m[2]
    son_hedefler = [hedef for _, hedef in kol.komutlar if hedef is not None]
    assert son_hedefler[-1].konum_m[2] > delik_agzi_tabanda_z
    assert son_hedefler[-1].konum_m[2] == pytest.approx(
        delik_agzi_tabanda_z + DOKUN_CFG["yaklasma_yuksekligi_m"]
    )


# --- otomatik kapının cevabı --------------------------------------------


def test_otomatik_kapi_ayardaki_cevabi_verir() -> None:
    from yetenek import kapi as kapi_modulu

    otomatik = kapi_modulu.ayardan({"senaryo": {"otomatik_cevap": CEVAP_DURDUR}})
    assert otomatik.sor(Soru(sebep="ik_cozumsuz")).secim == CEVAP_DURDUR


def test_otomatik_kapi_varsayilani_bugunku_davranis() -> None:
    """Tarifte yazmıyorsa `atla` — kapı eklenirken davranış sessizce değişmemeli."""
    from yetenek import kapi as kapi_modulu

    assert kapi_modulu.ayardan(None).sor(Soru(sebep="ik_cozumsuz")).secim == CEVAP_ATLA
    assert kapi_modulu.ayardan({}).sor(Soru(sebep="ik_cozumsuz")).secim == CEVAP_ATLA


def test_bilinmeyen_otomatik_cevap_reddedilir() -> None:
    with pytest.raises(ValueError):
        OtomatikKapi("bilinmeyen_cevap")


# --- hata sınıfları (PROJE.md §4) ---------------------------------------


class DusenKol(YavasKol):
    """Her dokunuşta düşen kol — sınıflandırma yollarını sınamak için.

    IK çözümsüzlüğü sürücünün ATTIĞI bir istisnadır; burada durumu HATA'ya
    çekmek yerine gerçek yolu taklit ediyoruz ki `git()` sebebi kendi
    çevirsin.
    """

    def __init__(self, dusme_sayisi: int = 999) -> None:
        super().__init__(adim_sayisi=1)
        self._dusme_sayisi = dusme_sayisi
        self.dusus = 0

    def poz_git(self, hedef, hiz_olcegi=None) -> None:
        if self.dusus < self._dusme_sayisi:
            self.dusus += 1
            self.komutlar.append(("poz_git", hedef))
            raise IKCozumsuz("test")
        super().poz_git(hedef, hiz_olcegi)


def _siniflar(**kayit) -> HataSiniflari:
    return HataSiniflari.ayardan({"senaryo": kayit})


def test_mudahale_sinifi_operatore_sorar(cfgler) -> None:
    kapi = ScriptliKapi(cevaplar=[CEVAP_ATLA])
    hucre = _hucre(DusenKol(), cfgler, kapi)
    hedefler = [SahteHedef("d1", _hedef_poz())]

    hedefleri_dolas(
        hucre, hedefler, DOKUN_CFG, HATA_ATLA_DEVAM,
        _siniflar(hata_siniflari={"mudahale": ["ik_cozumsuz"]}),
    )

    assert len(kapi.sorulanlar) == 1
    assert kapi.sorulanlar[0].sebep == sonuclar.SEBEP_IK_COZUMSUZ
    assert kapi.sorulanlar[0].model_adi == "d1"


def test_kurtarilabilir_sinif_sormaz(cfgler) -> None:
    """Bugünkü davranış: atla, say, devam et — soru yok."""
    kapi = ScriptliKapi()
    hedefler = [SahteHedef("d1", _hedef_poz()), SahteHedef("d2", _hedef_poz(0.56))]

    sonuc = hedefleri_dolas(
        _hucre(DusenKol(), cfgler, kapi), hedefler, DOKUN_CFG, HATA_ATLA_DEVAM,
        _siniflar(hata_siniflari={"kurtarilabilir": ["ik_cozumsuz"]}),
    )

    assert kapi.sorulanlar == []
    # İkisine de girişildi: atlandı ve devam edildi.
    assert len(sonuc.dokunuslar) == 2


def test_olumcul_sinif_dolasmayi_durdurur(cfgler) -> None:
    kapi = ScriptliKapi()
    hedefler = [SahteHedef("d1", _hedef_poz()), SahteHedef("d2", _hedef_poz(0.56))]

    sonuc = hedefleri_dolas(
        _hucre(DusenKol(), cfgler, kapi), hedefler, DOKUN_CFG, HATA_ATLA_DEVAM,
        _siniflar(hata_siniflari={"olumcul": ["ik_cozumsuz"]}),
    )

    assert kapi.sorulanlar == []
    assert len(sonuc.dokunuslar) == 1


def test_yeniden_dene_cevabi_tekrar_dener_ama_sinirsiz_degil(cfgler) -> None:
    """Sınırsız deneme, tek deliğin bütün çevrimi tutması demek olurdu."""
    kol = DusenKol()
    kapi = ScriptliKapi(cevaplar=[CEVAP_YENIDEN_DENE] * 10)

    hedefleri_dolas(
        _hucre(kol, cfgler, kapi), [SahteHedef("d1", _hedef_poz())],
        DOKUN_CFG, HATA_ATLA_DEVAM,
        _siniflar(hata_siniflari={"mudahale": ["ik_cozumsuz"]}, azami_yeniden_deneme=2),
    )

    # İlk deneme + iki yeniden deneme = üç dokunuş girişimi.
    assert len(kapi.sorulanlar) == 3


def test_turu_bitir_cevabi_siradaki_delige_gitmez(cfgler) -> None:
    kapi = ScriptliKapi(cevaplar=[CEVAP_TURU_BITIR])
    hedefler = [SahteHedef("d1", _hedef_poz()), SahteHedef("d2", _hedef_poz(0.56))]

    sonuc = hedefleri_dolas(
        _hucre(DusenKol(), cfgler, kapi), hedefler, DOKUN_CFG, HATA_ATLA_DEVAM,
        _siniflar(hata_siniflari={"mudahale": ["ik_cozumsuz"]}),
    )

    assert len(sonuc.dokunuslar) == 1


def test_siniflandirma_verilmezse_bugunku_davranis(cfgler) -> None:
    """`siniflar` yoksa her sebep kurtarılabilir — Faz 11 öncesiyle birebir."""
    kapi = ScriptliKapi()
    hedefler = [SahteHedef("d1", _hedef_poz()), SahteHedef("d2", _hedef_poz(0.56))]

    sonuc = hedefleri_dolas(
        _hucre(DusenKol(), cfgler, kapi), hedefler, DOKUN_CFG, HATA_ATLA_DEVAM
    )

    assert kapi.sorulanlar == []
    assert len(sonuc.dokunuslar) == 2


def test_tanimsiz_sebep_kurtarilabilir_sayilir() -> None:
    siniflar = _siniflar(hata_siniflari={"mudahale": ["ik_cozumsuz"]})
    assert siniflar.sinif("bugun_eklenen_yeni_sebep") == SINIF_KURTARILABILIR


def test_tarifin_siniflandirmasi_gercek_sebeplere_denk_dusuyor() -> None:
    """Tarifte yazan her sebep kodda GERÇEKTEN var mı.

    Yazım hatası sessizce kurtarılabilir sınıfına düşerdi: `ik_cozumsuzz`
    yazan bir tarif, operatöre hiç sorulmayan bir hücre üretir ve bunu
    hiçbir şey bildirmez.
    """
    senaryo_cfg = ayarlar.yukle("senaryo/delik_dolasma.yaml")
    siniflar = HataSiniflari.ayardan(senaryo_cfg)
    bilinen = {
        deger for ad, deger in vars(sonuclar).items()
        if ad.startswith("SEBEP_") and isinstance(deger, str)
    }
    bilinen |= {
        deger for ad, deger in vars(hedefler_modulu).items()
        if ad.startswith("SEBEP_") and isinstance(deger, str)
    }
    tanimsiz = sorted(set(siniflar.eslesme) - bilinen)
    assert tanimsiz == [], f"tarifte kodda olmayan sebep(ler): {tanimsiz}"
