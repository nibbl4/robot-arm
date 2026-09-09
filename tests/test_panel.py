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
import pathlib

import pytest

from app import kalibrasyon_ic, kalibrasyon_kontrol
from app.seans import GecersizGecis, Seans, SeansDurumu
from common import ayarlar, kalibrasyon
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

_DEPO_KOKU = pathlib.Path(__file__).resolve().parent.parent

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


def test_temas_beklemesinde_durdurulunca_alet_delikte_kalmaz(cfgler) -> None:
    """Uç plakanın İÇİNDEYKEN durdurulursa kol yine de çekilir.

    Bu yol 2026-09-06'da gerçek sürücüyle denenirken bulundu: kod yoruma
    göre kolu güvenli yüksekliğe çekiyor olmalıydı ama ÇEKMİYORDU — alet
    delikte kalıyordu. Bırakılsaydı sonraki tur oradan başlar ve tek bir
    durdurma bütün çevrimi götürürdü (`dokun` docstring'indeki gerekçe).

    Diğer durdurma testleri bu yolu göremezdi: `temas_bekleme_s` orada
    sıfır ve bekleme döngüsüne hiç girilmiyor.
    """
    kol = YavasKol(adim_sayisi=3)
    dokun_cfg = dict(DOKUN_CFG, temas_bekleme_s=0.5, inis_derinligi_m=0.004)
    # Yaklaşma 2, iniş 2 yoklama tüketir; beşincisi temas beklemesindedir.
    kapi = ScriptliKapi(kararlar=[Karar.DEVAM] * 4 + [Karar.DURDUR])
    hucre = _hucre(kol, cfgler, kapi)

    sonuc = dokun(hucre, "d1", _hedef_poz(), dokun_cfg)

    assert not sonuc.basarili
    assert sonuc.sebep == sonuclar.SEBEP_OPERATOR_DURDURDU

    delik_agzi_tabanda_z = hucre.dunyadan_tabana(_hedef_poz()).konum_m[2]
    inis_z = delik_agzi_tabanda_z - dokun_cfg["inis_derinligi_m"]
    son_hedefler = [hedef for _, hedef in kol.komutlar if hedef is not None]
    assert son_hedefler[-1].konum_m[2] > inis_z, "alet delikte birakildi"
    assert son_hedefler[-1].konum_m[2] == pytest.approx(
        delik_agzi_tabanda_z + dokun_cfg["yaklasma_yuksekligi_m"]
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


# --- seans durum makinesi (PROJE.md §4) ---------------------------------


def test_seans_kapalidan_baslar() -> None:
    assert Seans().durum is SeansDurumu.KAPALI


def test_seans_normal_akisi() -> None:
    seans = Seans()
    for hedef in (
        SeansDurumu.KALIBRASYON, SeansDurumu.HAZIR, SeansDurumu.CALISIYOR,
        SeansDurumu.DURDURULDU, SeansDurumu.CALISIYOR, SeansDurumu.HAZIR,
    ):
        seans.gec(hedef)
    assert seans.durum is SeansDurumu.HAZIR


def test_yasak_gecis_reddedilir() -> None:
    """Sessizce yok sayılsaydı panel gerçekte olmayan bir durumu gösterirdi."""
    seans = Seans()
    with pytest.raises(GecersizGecis):
        seans.gec(SeansDurumu.CALISIYOR)
    assert seans.durum is SeansDurumu.KAPALI


def test_hatadan_cikis_yalniz_kapaliya() -> None:
    """§4 ölümcül hata için 'dur ve kilitlen' diyor."""
    seans = Seans()
    seans.gec(SeansDurumu.KALIBRASYON)
    seans.gec(SeansDurumu.HATA, "surucu_hatasi")
    assert not seans.gecebilir_mi(SeansDurumu.HAZIR)
    assert not seans.gecebilir_mi(SeansDurumu.CALISIYOR)
    assert seans.gecebilir_mi(SeansDurumu.KAPALI)


def test_acil_stop_hicbir_gecisin_hedefi_degil() -> None:
    """Acil stop DONANIMSALDIR (§5, §13); yazılım oraya geçiremez.

    Operatörün durdurma tuşu DURDURULDU'ya götürür. Bu ayrım kaybolursa
    panel, olmayan bir donanım korumasını varmış gibi gösterir.
    """
    seans = Seans()
    for durum in SeansDurumu:
        if durum is SeansDurumu.ACIL_STOP:
            continue
        yeni = Seans()
        yeni._durum = durum  # noqa: SLF001 — geçiş tablosunun kendisi sınanıyor
        assert not yeni.gecebilir_mi(SeansDurumu.ACIL_STOP), durum
    assert seans.durum is SeansDurumu.KAPALI


def test_seans_satiri_sebebi_tasir() -> None:
    seans = Seans()
    seans.gec(SeansDurumu.KALIBRASYON)
    seans.gec(SeansDurumu.HATA, "referans_yok")
    assert "referans_yok" in seans.satir()


# --- kalibrasyon kontrolü (PROJE.md §9) ---------------------------------


def test_referans_yoksa_gecti_denmez(monkeypatch) -> None:
    """Kalibre edilmemiş bir hücreyi kalibre saymak, hiç ölçmemekten kötüdür."""
    monkeypatch.setattr(kalibrasyon, "kontrol_referansi_oku", lambda: None)
    hucre_cfg = ayarlar.yukle("cell.yaml")

    sonuc = kalibrasyon_kontrol.kontrol_et(None, None, hucre_cfg)

    assert sonuc.durum == kalibrasyon_kontrol.DURUM_REFERANS_YOK
    assert not sonuc.gecti


def test_el_goz_dosyasi_yoksa_gecti_denmez(monkeypatch) -> None:
    """Zincirin ortası eksikken tasarım değerine düşülmez."""
    monkeypatch.setattr(kalibrasyon, "el_goz_oku", lambda: None)
    hucre_cfg = ayarlar.yukle("cell.yaml")
    referans = {"el_goz_artik_m": 0.001, "pozlar": []}

    sonuc = kalibrasyon_kontrol.kontrol_et(None, None, hucre_cfg, referans)

    assert not sonuc.gecti


def _kontrol_kos(monkeypatch, sapmalar_m, esik_kati=3.0, artik_m=0.001):
    """Ölçüm zincirini sahteleyip kontrolü koşar — simülatör açılmadan.

    Sahtelenen tek şey `_Baglam.olc`: kola gitme, kamera ve solvePnP. Geri
    kalan (eşik hesabı, asgari poz, bütçe) gerçek koddur.
    """
    hucre_cfg = ayarlar.yukle("cell.yaml")
    hucre_cfg["kalibrasyon"]["kontrol"]["esik_kati"] = esik_kati

    referans_pozu = Poz(konum_m=(0.2, 0.0, 0.3), yonelim_quat=(0.0, 0.0, 0.0, 1.0))
    referans = {
        "el_goz_artik_m": artik_m,
        "pozlar": [
            {"kamera_pozu_dunyada": referans_pozu, "isaret_pozu_dunyada": referans_pozu}
            for _ in sapmalar_m
        ],
    }

    sirali = iter(sapmalar_m)
    monkeypatch.setattr(kalibrasyon, "el_goz_oku", lambda: referans_pozu)
    def _sahte_kur(cls, *a, **k):
        baglam = cls.__new__(cls)
        # Gerçek `kur` bunu kalibrasyon hedefiyle doldurur; testte sahne yok.
        # getattr ile yumuşatılmadı: alan eksikse AttributeError gelmeli,
        # yoksa gerçek bir kurulum hatası sessizce geçerdi.
        baglam._hedef = None
        return baglam

    monkeypatch.setattr(
        kalibrasyon_kontrol._Baglam, "kur", classmethod(_sahte_kur)
    )
    monkeypatch.setattr(
        kalibrasyon_kontrol._Baglam, "olc",
        lambda self, poz: (
            None if (sapma := next(sirali)) is None
            else Poz(
                konum_m=(referans_pozu.konum_m[0] + sapma, 0.0, 0.3),
                yonelim_quat=(0.0, 0.0, 0.0, 1.0),
            )
        ),
    )

    class SabitKol:
        def durum_al(self):
            from driver.base import RobotDurumu

            return RobotDurumu((), (), referans_pozu, referans_pozu, DurumKodu.HAZIR, 0.0)

    return kalibrasyon_kontrol.kontrol_et(SabitKol(), None, hucre_cfg, referans)


def test_esik_altindaki_kayma_gecer(monkeypatch) -> None:
    # Eşik = 1000 * 0.001 * 3.0 = 3.0 mm
    sonuc = _kontrol_kos(monkeypatch, [0.001, 0.0012, 0.0009, 0.001])
    assert sonuc.gecti
    assert sonuc.en_kotu_mm == pytest.approx(1.2, abs=1e-3)
    assert sonuc.esik_mm == pytest.approx(3.0)


def test_esigin_ustundeki_kayma_kontrolu_dusurur(monkeypatch) -> None:
    sonuc = _kontrol_kos(monkeypatch, [0.001, 0.005, 0.001, 0.001])
    assert sonuc.durum == kalibrasyon_kontrol.DURUM_SAPMA_BUYUDU
    assert not sonuc.gecti


def test_esik_referanstaki_artiktan_turer(monkeypatch) -> None:
    """Eşik uydurulmuş bir sayı değil, kalibrasyonun kendi gürültüsünün katı."""
    sonuc = _kontrol_kos(monkeypatch, [0.001] * 4, esik_kati=2.0, artik_m=0.0007)
    assert sonuc.esik_mm == pytest.approx(1.4, abs=1e-3)


def test_isaret_yeterince_gorulmezse_olcemedim_denir(monkeypatch) -> None:
    """Hepsinin görülememesi 'sapma yok' değil 'ölçüm yok' demektir."""
    sonuc = _kontrol_kos(monkeypatch, [None, None, None, 0.001])
    assert sonuc.durum == kalibrasyon_kontrol.DURUM_ISARET_GORULMEDI
    assert not sonuc.gecti
    assert sonuc.olculen_poz == 1


def test_kontrol_pozlari_esit_aralikla_secilir() -> None:
    """Baştan N tane alınsaydı hepsi aynı azimut bölgesinden gelirdi."""
    hucre_cfg = ayarlar.yukle("cell.yaml")
    pozlar = kalibrasyon_kontrol.kontrol_pozlari(hucre_cfg)
    istenen = int(ayarlar.al(hucre_cfg, "kalibrasyon.kontrol.poz_sayisi"))
    assert len(pozlar) == istenen

    kalib_cfg = ayarlar.al(hucre_cfg, "kalibrasyon.ic")
    tahta = Poz.rpy_den(
        ayarlar.al(kalib_cfg, "poz_dunyada.konum_m"),
        ayarlar.al(kalib_cfg, "poz_dunyada.rpy_rad"),
    )
    hepsi = kalibrasyon_ic.kamera_pozlari(kalib_cfg, tahta, hucre_cfg)
    # Seçilenler listenin BAŞINA yığılmamış olmalı.
    assert pozlar[-1] in hepsi[len(hepsi) // 2:]


# --- cv2 kapısının tuş çevirisi ve kısması ------------------------------


def _cvi_kapisi(monkeypatch, tuslar, aralik_s=0.0):
    """Pencere açmadan CviKapisi kurar; cv2.waitKey sahtelenir."""
    from app import panel as panel_modulu

    return panel_modulu.CviKapisi(tuslar, aralik_s, lambda *a, **k: None)


def test_tuslar_ayardan_okunur() -> None:
    """Kodda tuş sabiti olmamalı — tuşlar config/cell.yaml'da."""
    kaynak = (_DEPO_KOKU / "app" / "panel.py").read_text(encoding="utf-8")
    hucre_cfg = ayarlar.yukle("cell.yaml")
    kayit = ayarlar.al(hucre_cfg, "operator.tuslar")

    for ad in ("baslat", "duraklat", "durdur", "devam", "cik"):
        assert ad in kayit, ad
    # Tuş harfleri kaynakta geçmemeli.
    for harf in ("ord(\'d\')", "ord(\'c\')", "ord(\'q\')"):
        assert harf not in kaynak, harf


def test_durdur_tusu_durdur_karari_uretir(monkeypatch) -> None:
    kapi = _cvi_kapisi(monkeypatch, {
        "cik": set(), "durdur": {ord("d")}, "duraklat": set(), "devam": set(),
    })
    assert kapi._tusu_karara_cevir(ord("d")) is Karar.DURDUR
    assert not kapi.cikis_istendi


def test_duraklat_tusu_durakla_karari_uretir(monkeypatch) -> None:
    kapi = _cvi_kapisi(monkeypatch, {
        "cik": set(), "durdur": set(), "duraklat": {32}, "devam": set(),
    })
    assert kapi._tusu_karara_cevir(32) is Karar.DURAKLA


def test_cikis_tusu_hem_durdurur_hem_isaretler(monkeypatch) -> None:
    """Çıkış, durdurmanın üstüne bir de seansı bitirmeli."""
    kapi = _cvi_kapisi(monkeypatch, {
        "cik": {ord("q")}, "durdur": set(), "duraklat": set(), "devam": set(),
    })
    assert kapi._tusu_karara_cevir(ord("q")) is Karar.DURDUR
    assert kapi.cikis_istendi


def test_bilinmeyen_tus_devam_der(monkeypatch) -> None:
    """waitKey tuş yokken 255 döner; o DEVAM olmalı, yoksa kol hiç yürümez."""
    kapi = _cvi_kapisi(monkeypatch, {
        "cik": {ord("q")}, "durdur": {ord("d")}, "duraklat": {32}, "devam": {ord("c")},
    })
    assert kapi._tusu_karara_cevir(255) is Karar.DEVAM


def test_yoklama_kisilir(monkeypatch) -> None:
    """Aralık dolmadan cv2.waitKey ÇAĞRILMAMALI.

    Kısılmasaydı çevrim süresini domine ederdi: waitKey(1) çağrı başına
    ~1 ms ve kapı tur başına 1370 kez yoklanıyor (ölçüldü).
    """
    from app import panel as panel_modulu

    sayac = {"n": 0}

    def _sahte_waitkey(_):
        sayac["n"] += 1
        return 255

    # Saat de sahtelenir: gerçek monotonic()'e bağlı bir test, makinenin
    # ne zamandır açık olduğuna bağlı olurdu (ilk yoklamada
    # `simdi - 0.0 < aralik` çıkabilir) ve bazen geçip bazen düşerdi.
    saat = {"t": 1000.0}
    monkeypatch.setattr(panel_modulu.cv2, "waitKey", _sahte_waitkey)
    monkeypatch.setattr(panel_modulu.time, "monotonic", lambda: saat["t"])
    kapi = _cvi_kapisi(monkeypatch, {
        "cik": set(), "durdur": set(), "duraklat": set(), "devam": set(),
    }, aralik_s=0.05)

    for _ in range(50):
        assert kapi.yokla() is Karar.DEVAM
    assert sayac["n"] == 1, "aralik dolmadan waitKey cagrildi"

    saat["t"] += 0.06
    kapi.yokla()
    assert sayac["n"] == 2, "aralik dolunca yoklanmadi"


def test_yoklama_ekrani_da_tazeler(monkeypatch) -> None:
    """`yokla()` waitKey'den ÖNCE ekranı tazelemeli.

    Süs değil şart: `cv2.waitKey` ancak açık bir pencere varken tuş yakalar.
    Tazeleme olmasaydı pencere ilk tur bitene kadar hiç açılmaz ve o tur
    boyunca kol durdurulamazdı — Faz 11'in güvenlik şartının tam tersi.

    Tazelenen şey yalnız durum panelidir: panel çizimi 0.66 ms, kamera
    karesi almak 565 ms (ölçüldü).
    """
    from app import panel as panel_modulu

    cagrilar = []
    saat = {"t": 1000.0}
    monkeypatch.setattr(panel_modulu.cv2, "waitKey", lambda _: cagrilar.append("waitKey") or 255)
    monkeypatch.setattr(panel_modulu.time, "monotonic", lambda: saat["t"])

    kapi = panel_modulu.CviKapisi(
        {"cik": set(), "durdur": set(), "duraklat": set(), "devam": set()},
        0.05,
        lambda *a, **k: cagrilar.append("ciz"),
    )

    kapi.yokla()
    assert cagrilar == ["ciz", "waitKey"], cagrilar

    # Kısma dolmadan ne çizim ne waitKey.
    kapi.yokla()
    assert cagrilar == ["ciz", "waitKey"], cagrilar


def test_panel_pencereyi_cevrimden_once_acar() -> None:
    """Pencere açma çağrısı `kos()` içinde, tur döngüsünden ÖNCE olmalı."""
    kaynak = (_DEPO_KOKU / "app" / "panel.py").read_text(encoding="utf-8")
    ac = kaynak.index("self._pencereyi_ac()")
    turlar = kaynak.index("self._turlari_kos()")
    assert ac < turlar, "pencere ilk turdan sonra aciliyor"


# --- öğretme tuşu (Faz 17 adım 4) ----------------------------------------
#
# Pencere yine açılmıyor: `cv2.waitKey` senaryolanıyor ve sınanan şey
# tuşun HANGİ DURUMDA ne yaptığı.


def _tus_tablosu() -> dict:
    kayit = ayarlar.al(ayarlar.yukle("cell.yaml"), "operator.tuslar")
    from app.panel import _tus_kodlari

    return {ad: _tus_kodlari(kayit[ad]) for ad in kayit}


def _kapi_kur(monkeypatch, tus_dizisi, ogret):
    from app import panel as panel_modulu

    sira = iter(tus_dizisi)
    monkeypatch.setattr(panel_modulu.cv2, "waitKey", lambda _sure: next(sira))
    monkeypatch.setattr(panel_modulu.cv2, "destroyAllWindows", lambda: None)
    return panel_modulu.CviKapisi(
        _tus_tablosu(), 0.0, lambda *args, **kwargs: None, ogret=ogret
    )


def test_ogret_tusu_durdurulmusken_pencereyi_aciyor(monkeypatch) -> None:
    """DURDURULDU'da 't' öğretmeyi açar, sonra bekleme devam eder.

    Tuşun devam ya da durdur sayılmaması kritik: sayılsaydı operatör
    pencereyi kapattığında kol kendiliğinden harekete geçerdi.
    """
    acildi = []
    # Dizideki -1: pencere kapatıldıktan sonraki `cv2.waitKey(1)` tazelemesi.
    # Gerçekte tuş dönmez; burada da tüketilmesi gerekiyor ki sayım kaymasın.
    kapi = _kapi_kur(
        monkeypatch, [ord("t"), -1, ord("c")], lambda: acildi.append(True)
    )
    assert kapi.devam_bekle() is Karar.DEVAM
    assert acildi == [True], "ogretme penceresi acilmadi"


def test_ogret_tusu_cevrimin_ortasinda_yok_sayiliyor(monkeypatch) -> None:
    """Yoklama yolunda 't' HİÇBİR ŞEY yapmaz.

    `yokla()` kol HAREKET EDERKEN çağrılıyor. Orada pencere açılsaydı
    operatör kolu göremeden ekrana bakar, kol da kendi başına hareketine
    devam ederdi — Faz 11'in güvenlik şartının tam tersi.
    """
    acildi = []
    kapi = _kapi_kur(monkeypatch, [ord("t")], lambda: acildi.append(True))
    assert kapi.yokla() is Karar.DEVAM
    assert acildi == [], "cevrimin ortasinda ogretme penceresi acildi"


def test_ogretme_kapisiz_kuruldugunda_tus_olu(monkeypatch) -> None:
    """Geri çağrı verilmezse (başsız koşu) 't' sıradan bir tuştur."""
    kapi = _kapi_kur(monkeypatch, [ord("t"), ord("c")], None)
    assert kapi.devam_bekle() is Karar.DEVAM


def test_operator_tuslari_cakismiyor() -> None:
    """Aynı tuş kodu iki eyleme atanmamalı.

    Çakışsaydı davranış `_tusu_karara_cevir`'deki kontrol SIRASINA bağlı
    olurdu — ayar dosyasına bakan biri bunu göremez. 'devam' ile 'duraklat'
    boşluğu paylaşıyor ve bu KASITLI (boşluk bir aç/kapa), o yüzden çift
    olarak bakılıyor.
    """
    tablo = _tus_tablosu()
    beklenen_cakisma = {frozenset({"devam", "duraklat"})}
    adlar = sorted(tablo)
    for sira, ad in enumerate(adlar):
        for oteki in adlar[sira + 1 :]:
            ortak = tablo[ad] & tablo[oteki]
            if ortak and frozenset({ad, oteki}) not in beklenen_cakisma:
                raise AssertionError(
                    f"{ad} ile {oteki} ayni tus kodunu paylasiyor: {ortak}"
                )


# --- kurtarılabilir sınıfın "tekrar dene"si (§4, 2026-09-09) -------------
#
# Belge 2026-08-17'den beri "tekrar dene, atla" diyordu; kodda yalnız "atla"
# vardı. Fark SİMÜLASYONDA GÖRÜNMEZ — sim belirlenimcidir, ikinci deneme
# birincisinin kopyasıdır ve hiçbir zaman kurtarmaz. Doğruluğu bu yüzden
# ölçümle değil testle sabitlenir: kol ilk inişte düşer, ikincisinde tutar.


def test_kurtarilabilir_sinif_tekrar_deneyip_BASARIYOR(cfgler) -> None:
    """Geçici hata ikinci denemede tutuyor — özelliğin varlık sebebi.

    Gerçek kolda kurtarılabilir hataların çoğu geçicidir: duruş salınımı,
    sönmemiş titreşim, biraz kaymış parça. Tekrar denemeden atlamak, o
    deliği boşuna kaybetmektir.
    """
    kapi = ScriptliKapi()
    kol = DusenKol(dusme_sayisi=1)
    sonuc = hedefleri_dolas(
        _hucre(kol, cfgler, kapi), [SahteHedef("d1", _hedef_poz())],
        DOKUN_CFG, HATA_ATLA_DEVAM,
        _siniflar(
            hata_siniflari={"kurtarilabilir": ["ik_cozumsuz"]},
            azami_otomatik_deneme=1,
        ),
    )

    assert kol.dusus == 1, "bir kez dusmeliydi"
    assert sonuc.dokunuslar[-1].basarili, "ikinci deneme tutmaliydi"
    assert sonuc.basarisiz_sayisi == 0
    assert kapi.sorulanlar == [], "kurtarilabilir sinifta operatore SORULMAZ"


def test_otomatik_deneme_sayisi_tarifle_SINIRLI(cfgler) -> None:
    """Hak bitince atlanır. Sınırsız olsaydı bir delik bütün çevrimi tutardı."""
    kol = DusenKol()  # her zaman düşer
    sonuc = hedefleri_dolas(
        _hucre(kol, cfgler, ScriptliKapi()), [SahteHedef("d1", _hedef_poz())],
        DOKUN_CFG, HATA_ATLA_DEVAM,
        _siniflar(
            hata_siniflari={"kurtarilabilir": ["ik_cozumsuz"]},
            azami_otomatik_deneme=1,
        ),
    )

    assert kol.dusus == 2, f"1 deneme + 1 tekrar bekleniyordu, {kol.dusus} oldu"
    assert sonuc.basarisiz_sayisi == 1


def test_otomatik_deneme_sifirken_bugunku_davranis(cfgler) -> None:
    """Sayı 0 iken davranış 2026-09-09 öncesiyle BİREBİR aynı: tek deneme.

    §3'ün eski ölçümleriyle karşılaştırılabilir kalmak buna bağlı; tarifsiz
    çağrılar (testler, doğrudan yetenek kullanımı) bu yoldan gider.
    """
    kol = DusenKol()
    hedefleri_dolas(
        _hucre(kol, cfgler, ScriptliKapi()), [SahteHedef("d1", _hedef_poz())],
        DOKUN_CFG, HATA_ATLA_DEVAM,
        _siniflar(hata_siniflari={"kurtarilabilir": ["ik_cozumsuz"]}),
    )
    assert kol.dusus == 1
    assert HataSiniflari({}).azami_otomatik_deneme == 0


def test_iki_deneme_sayaci_AYRI_butceden(cfgler) -> None:
    """Otomatik deneme, operatörün "yeniden dene" hakkını HARCAMAZ.

    Paylaşsalardı makine, hücreye bakıp karar veren insanın hakkını
    tüketmiş olurdu. Müdahale sınıfında otomatik deneme hiç devreye girmez.
    """
    kapi = ScriptliKapi(cevaplar=[CEVAP_YENIDEN_DENE, CEVAP_ATLA])
    kol = DusenKol()
    hedefleri_dolas(
        _hucre(kol, cfgler, kapi), [SahteHedef("d1", _hedef_poz())],
        DOKUN_CFG, HATA_ATLA_DEVAM,
        _siniflar(
            hata_siniflari={"mudahale": ["ik_cozumsuz"]},
            azami_yeniden_deneme=2,
            azami_otomatik_deneme=1,
        ),
    )
    # Operatör bir kez "yeniden dene" dedi: 2 deneme. Otomatik deneme
    # müdahale sınıfında hiç kullanılmadı, yoksa 3 olurdu.
    assert kol.dusus == 2
    assert len(kapi.sorulanlar) == 2


def test_tarif_kurtarilabilir_sinifta_tekrar_denemeyi_ISTIYOR() -> None:
    """Gönderilen senaryo §4'ün "tekrar dene"sini fiilen açmış olmalı.

    Ayarda 0 kalsaydı kod yazılmış ama davranış eski hâlinde kalmış olurdu.
    """
    tarif = ayarlar.yukle("senaryo/delik_dolasma.yaml")
    siniflar = HataSiniflari.ayardan(tarif)
    assert siniflar.azami_otomatik_deneme >= 1
    assert siniflar.azami_otomatik_deneme == int(
        ayarlar.al(tarif, "senaryo.azami_otomatik_deneme")
    )
