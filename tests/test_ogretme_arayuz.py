"""Öğretme arayüzünün testleri — PENCERE AÇMADAN.

`tests/test_panel.py`'nin kalıbı: *"sınanan şey çizim değil, KARAR
yollarıdır."* Dosyanın büyük kısmı `arayuz/form.py`'ye bakar ve PySide6
yüklü olmasa bile koşar; yalnız sondaki birkaç test Qt ister ve o da
`QT_QPA_PLATFORM=offscreen` altında, ekrana hiçbir şey çizmeden.

Neden pencereyi sınamıyoruz: pencerenin doğru çizip çizmediği ancak bakarak
anlaşılır ve otomatik test onu taklit ederse hem kırılgan hem yalancı olur.
Sınanabilir olan şudur — hangi girdi ölçümü BAŞLATIR, hangi sonuç kaydı
ENGELLER, seçilen tip tarife AYNEN düşer mi.
"""

from __future__ import annotations

import ast
import importlib.util
import math
import pickle
import re
from pathlib import Path

import pytest

from arayuz import form
from common import ayarlar
from vision import ogretme as ogretme_mantigi
from yetenek import ogretme as cekirdek


@pytest.fixture(scope="module")
def vision_cfg() -> dict:
    return ayarlar.yukle("vision.yaml")


@pytest.fixture(scope="module")
def tipler(vision_cfg: dict) -> dict:
    return cekirdek.delik_tipleri(vision_cfg)


def _metinler(**degisiklikler) -> dict[str, str]:
    """Geçerli bir formun metinleri — MİLİMETRE ve DERECE cinsinden."""
    temel = {
        form.AD: "plaka_yeni",
        form.BOY_X: "120",
        form.BOY_Y: "80",
        form.BOY_Z: "6",
        form.CAP: "12",
        form.DERINLIK: "4",
        form.DOLU_CIKINTI: "2",
        form.YAW_ALT: "-28.65",
        form.YAW_UST: "28.65",
    }
    temel.update({anahtar: str(deger) for anahtar, deger in degisiklikler.items()})
    return temel


# --- birim çevrimi: ekranda mm, çekirdekte m -----------------------------


def test_milimetre_metreye_ceviriliyor(tipler) -> None:
    """Operatör kumpasın gösterdiğini yazar; çekirdek metre görür.

    Çevrimin TEK yeri form modülüdür. İki yerde yapılsaydı biri unutulur ve
    plaka boyu 1000 kat yanlış giderdi — dedektör alan süzgecini geçemez ve
    hata operatöre "plaka bulunamadı" diye görünürdü, yani sebebi hiç
    söylenmezdi.
    """
    beyan, hatalar = form.beyani_kur(_metinler(), tipler, "vida", True)
    assert hatalar == {}
    assert beyan is not None
    assert beyan.boyut_m == pytest.approx((0.120, 0.080, 0.006))
    assert beyan.cap_m == pytest.approx(0.012)
    assert beyan.derinlik_m == pytest.approx(0.004)
    assert beyan.dolu_cikinti_m == pytest.approx(0.002)


def test_derece_radyana_ceviriliyor(tipler) -> None:
    beyan, _ = form.beyani_kur(_metinler(), tipler, "vida", True)
    assert beyan is not None
    alt, ust = beyan.yaw_araligi_rad
    assert alt == pytest.approx(math.radians(-28.65), abs=1e-9)
    assert ust == pytest.approx(math.radians(28.65), abs=1e-9)


def test_ondalik_virgulle_de_yazilabiliyor(tipler) -> None:
    """Türkçe klavyede ondalık ayırıcı virgüldür; reddetmek suni bir engel."""
    beyan, hatalar = form.beyani_kur(_metinler(cap="12,5"), tipler, "vida", True)
    assert hatalar == {}
    assert beyan is not None
    assert beyan.cap_m == pytest.approx(0.0125)


# --- doğrulama: geçersiz girdi ölçümü BAŞLATMAZ --------------------------


def test_bos_alan_beyani_kurmuyor(tipler) -> None:
    """Eksik alanla ölçüm başlamamalı.

    Başlasaydı kol yedi saniye gezip döner ve sonunda "boyut yanlış" derdi;
    operatör hatayı ölçüme bağlar, forma değil.
    """
    beyan, hatalar = form.beyani_kur(_metinler(cap=""), tipler, "vida", True)
    assert beyan is None
    assert hatalar[form.CAP] == form.HATA_BOS


def test_sayi_olmayan_alan_yakalaniyor(tipler) -> None:
    beyan, hatalar = form.beyani_kur(_metinler(boy_x="oniki"), tipler, "vida", True)
    assert beyan is None
    assert hatalar[form.BOY_X] == form.HATA_SAYI_DEGIL


def test_sifir_ve_negatif_olcu_reddediliyor(tipler) -> None:
    """Sıfır kalınlık ya da negatif çap fiziksel olarak yok."""
    for anahtar in (form.BOY_Z, form.CAP):
        _, hatalar = form.beyani_kur(_metinler(**{anahtar: "0"}), tipler, "vida", True)
        assert hatalar[anahtar] == form.HATA_POZITIF
        _, hatalar = form.beyani_kur(_metinler(**{anahtar: "-3"}), tipler, "vida", True)
        assert hatalar[anahtar] == form.HATA_POZITIF


def test_hatalar_alan_basina_bildiriliyor(tipler) -> None:
    """Tek bir 'geçersiz giriş' mesajı operatörü hangi kutuya bakacağını
    bilmeden bırakır; hata kutunun yanında durmalı."""
    _, hatalar = form.beyani_kur(
        _metinler(cap="", derinlik="abc"), tipler, "vida", True
    )
    assert set(hatalar) == {form.CAP, form.DERINLIK}


def test_yaw_siniri_ters_verilemez(tipler) -> None:
    _, hatalar = form.beyani_kur(
        _metinler(yaw_alt="30", yaw_ust="-30"), tipler, "vida", True
    )
    assert hatalar[form.YAW_ALT] == form.HATA_YAW_SIRASI


def test_yaw_bilinmiyorsa_alanlari_aranmiyor(tipler) -> None:
    """Besleme yönü bilinmiyorsa aralık NONE olur, boş liste değil.

    Eşleştirici None'da önceli yok sayar ve simetrik parçada belirsizliği
    RAPORLAR; boş bir aralık verilseydi hiçbir yönelimi kabul etmezdi.
    """
    beyan, hatalar = form.beyani_kur(
        _metinler(yaw_alt="", yaw_ust=""), tipler, "vida", False
    )
    assert hatalar == {}
    assert beyan is not None
    assert beyan.yaw_araligi_rad is None


# --- parça adı dosya yoluna giriyor --------------------------------------


@pytest.mark.parametrize("ad", ["../cell", "a/b", "plaka 2", "plaka.yaml", ""])
def test_tehlikeli_parca_adi_reddediliyor(tipler, ad: str) -> None:
    """Ad doğrudan `config/parts/<ad>.yaml` yoluna giriyor.

    Komut satırında bu operatörün kendi sorumluluğuydu; serbest metin yazılan
    bir formda değil. "../cell" gibi bir ad hücre ayarının üstüne yazardı.
    """
    _, hatalar = form.beyani_kur(_metinler(ad=ad), tipler, "vida", True)
    assert form.AD in hatalar


def test_gecerli_ad_kabul_ediliyor(tipler) -> None:
    beyan, hatalar = form.beyani_kur(
        _metinler(ad="plaka-v2_kucuk"), tipler, "vida", True
    )
    assert hatalar == {}
    assert beyan is not None
    assert cekirdek.cikti_yolu(beyan.ad).name == "plaka-v2_kucuk.yaml"


# --- tip beyanı: seçim tarife AYNEN düşer --------------------------------


def _olcum_sonucu(
    kabul: bool = True, sacilma_m: float = 0.00002, simetri: bool = False
):
    delikler = tuple(
        ogretme_mantigi.OlculenDelik(
            ad=f"delik_{sira}",
            merkez_xy_parcada_m=(-0.035 + 0.035 * sira, -0.020),
            gorulme=12,
            sacilma_m=sacilma_m,
            en_kotu_sapma_m=sacilma_m * 2,
            olculen_cap_m=0.0133,
        )
        for sira in range(3)
    )
    ham = ogretme_mantigi.OgretmeSonucu(
        gecerli=True,
        sebep=ogretme_mantigi.SEBEP_TAMAM,
        delikler=delikler,
        tur_sayisi=12,
        elenen_kume=0,
        azami_sacilma_m=sacilma_m,
    )
    return cekirdek.OlcumSonucu(
        kabul=kabul,
        sebep=ogretme_mantigi.SEBEP_TAMAM if kabul else ogretme_mantigi.SEBEP_SACILMA_BUYUK,
        ogretme=ham,
        esikte_reddedildi=not kabul,
        simetri_uyarisi=simetri,
    )


def test_secilen_tip_tarife_birebir_giriyor(tipler) -> None:
    """Onay ekranındaki tip seçimi tarifin `tip` alanına aynen düşmeli.

    Tip ÖLÇÜLMEZ, beyan edilir: kamera pim deliği ile vida deliğini ayıramaz.
    Seçim kaybolursa kol gitmemesi gereken deliğe gider ve bu sapma
    ölçüsünde HİÇ görünmez.
    """
    beyan, _ = form.beyani_kur(_metinler(), tipler, "vida", True)
    assert beyan is not None
    secimli = form.tipleri_ata(beyan, {"delik_0": "pim", "delik_2": "gecis"})
    tarif = cekirdek.tarife_cevir(secimli, _olcum_sonucu())

    tipe_gore = {
        delik["ad"]: delik["tip"]
        for delik in tarif["parca"]["delikler"]["ek_delikler"]
    }
    assert tipe_gore == {"delik_0": "pim", "delik_1": "vida", "delik_2": "gecis"}


def test_tanimsiz_tip_secimi_yok_sayiliyor(tipler) -> None:
    """Katalogda olmayan tip beyana geçmez; varsayılan tip korunur."""
    beyan, _ = form.beyani_kur(_metinler(), tipler, "vida", True)
    assert beyan is not None
    secimli = form.tipleri_ata(beyan, {"delik_0": "uydurma_tip"})
    assert secimli.tip_atamalari == {}


def test_tip_katalogu_ayardan_geliyor(vision_cfg: dict, tipler: dict) -> None:
    """Katalog kodda sabit DURMAMALI (docs/CODING_RULES.md).

    Arayüzün açılır listesi ile komut satırının kabul ettiği tipler aynı
    kaynaktan gelmezse aynı ad bir yerde geçerli, bir yerde tanımsız olur.
    """
    assert set(tipler) == set(ayarlar.al(vision_cfg, "ogretme.delik_tipleri"))
    assert any(alanlar.get("hedef") for alanlar in tipler.values())
    kaynak = (_KOK / "app" / "ogretme.py").read_text(encoding="utf-8")
    assert '"vida": {"hedef": True}' not in kaynak


def test_varsayilan_tip_kola_GIDILEBILEN_bir_tip(vision_cfg: dict, tipler: dict) -> None:
    """Varsayılan delik tipinin `hedef` alanı TRUE olmak zorunda.

    2026-09-09'da uçtan uca koşuda yakalanan hatanın bekçisi. Arayüzün açılır
    listesi alfabetik sıralanıyordu ve listenin başına 'gecis' düşüyordu;
    seçili tip o oluyor, öğretilen plakadaki BÜTÜN delikler hedef=false
    tiple yazılıyordu. Sonuç: kol o parçada hiçbir deliğe gitmez
    (yetenek/hedefler.py) ve bu hiçbir yerde HATA olarak görünmez —
    senaryo sessizce "0 dokunuş" der, sapma ölçüsü bomboş çıkar.

    Sessiz kalan hatanın testi de sessiz olmamalı: eşik değil, mantık
    kontrolüdür.
    """
    varsayilan = str(ayarlar.al(vision_cfg, "ogretme.varsayilan_delik_tipi"))
    assert varsayilan in tipler, "varsayilan tip katalogda yok"
    assert tipler[varsayilan].get("hedef") is True, (
        f"varsayilan tip {varsayilan!r} hedef degil; ogretilen parcada kol "
        "hicbir delige gitmez ve bu hata hicbir yerde gorunmez"
    )


# --- Qt: yalnız offscreen, yalnız karar yolları --------------------------

# DİKKAT: modül düzeyinde `importorskip` KULLANILMAZ — dosyanın tamamını
# atlatır ve PySide6 yokken saf karar testleri de sessizce koşmamış olur.
# Atlama yalnız Qt isteyen testlere takılır.
_QT_VAR = importlib.util.find_spec("PySide6") is not None
qt_gerekli = pytest.mark.skipif(not _QT_VAR, reason="PySide6 kurulu degil")

_KOK = Path(__file__).resolve().parent.parent


def test_arayuz_bagimliligi_kurulu_olmali() -> None:
    """requirements.txt Qt'yi sabitliyorsa kurulu OLMAK ZORUNDA.

    skipif'li bir takım tuzak taşır: bağımlılık ortamda yoksa bütün Qt
    testleri sessizce atlanır ve yeşil bir koşu hiçbir şey kanıtlamaz —
    CI'da libEGL eksik olsaydı tam olarak bu olurdu. Bu test o sessizliği
    gürültüye çevirir: atlama yalnız Qt'nin bağımlılık listesinde
    OLMADIĞI durumda meşrudur.
    """
    gereksinimler = (_KOK / "requirements.txt").read_text(encoding="utf-8")
    if "PySide6" not in gereksinimler:
        pytest.skip("Qt bagimlilik listesinde degil")
    assert _QT_VAR, (
        "requirements.txt PySide6 sabitliyor ama import edilemiyor; "
        "arayuz testleri sessizce atlanirdi"
    )


@pytest.fixture(scope="module")
def uygulama():
    """Offscreen QApplication — ekrana hiçbir şey çizilmez."""
    import os

    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PySide6.QtWidgets import QApplication

    mevcut = QApplication.instance() or QApplication([])
    yield mevcut


@pytest.fixture
def pencere(uygulama, vision_cfg: dict):
    from arayuz.ogretme_penceresi import OgretmePenceresi

    return OgretmePenceresi(
        ayarlar.yukle("robot.yaml"), ayarlar.yukle("cell.yaml"), vision_cfg
    )


@qt_gerekli
def test_pencere_kuruluyor(pencere) -> None:
    """Duman testi: Qt gerçekten yüklü ve pencere kurulabiliyor."""
    from arayuz.ogretme_penceresi import SAYFA_BEYAN

    assert pencere.sayfa() == SAYFA_BEYAN


@qt_gerekli
def test_gecersiz_form_olcumu_baslatmiyor(pencere) -> None:
    """Doğrulama başarısızsa `olc()` HİÇ çağrılmaz ve sayfa değişmez."""
    from arayuz.ogretme_penceresi import SAYFA_BEYAN

    assert pencere.olcumu_baslat() is False
    assert pencere.sayfa() == SAYFA_BEYAN


@qt_gerekli
def test_esigi_asan_olcum_kaydettirmiyor(pencere) -> None:
    """Reddedilen ölçümde Kaydet KAPALI ve `kaydet()` dosya yazmaz.

    Kötü bir öğretme dosyaya yazılırsa sonraki bütün koşuların referansı
    olur ve kimse ona şüpheyle bakmaz (yetenek/ogretme.py).
    """
    from arayuz.ogretme_penceresi import SAYFA_ONAY

    pencere.sonucu_goster(_olcum_sonucu(kabul=False))
    assert pencere.sayfa() == SAYFA_ONAY
    assert pencere.kaydet_dugmesi.isEnabled() is False
    assert pencere.kaydet() is None
    assert pencere.yazilan_yol is None


@qt_gerekli
def test_kabul_edilen_olcumde_kaydet_aciliyor(pencere, tipler) -> None:
    pencere.sonucu_goster(_olcum_sonucu(kabul=True))
    assert pencere.kaydet_dugmesi.isEnabled() is True


@qt_gerekli
def test_onay_tablosu_olculeni_milimetre_gosteriyor(pencere) -> None:
    """Operatör metre okumaz; tabloda mm görünmeli."""
    pencere.sonucu_goster(_olcum_sonucu())
    assert pencere.tablo.rowCount() == 3
    assert pencere.tablo.item(0, 0).text() == "delik_0"
    assert pencere.tablo.item(0, 1).text() == "-35.000"


@qt_gerekli
def test_pencere_varsayilan_tipi_ayardan_seciyor(pencere, vision_cfg: dict) -> None:
    """Form ve onay tablosu aynı varsayılanı göstermeli — alfabetik ilk değil."""
    varsayilan = str(ayarlar.al(vision_cfg, "ogretme.varsayilan_delik_tipi"))
    assert pencere._varsayilan_tip.currentText() == varsayilan

    pencere._beyan = None
    pencere.sonucu_goster(_olcum_sonucu())
    secilenler = {
        ad: kutu.currentText() for ad, kutu in pencere._tip_kutulari.items()
    }
    assert set(secilenler.values()) == {varsayilan}


@qt_gerekli
def test_durdurma_dosya_yazmiyor_ve_sayfayi_DEGISTIRMIYOR(pencere) -> None:
    """Durdurulan ölçüm dosya YAZMAZ — ve sayfa yerinde kalır.

    Sayfanın değişmemesi davranışın kendisi: yumuşak durdurma kolun
    durmasını BEKLİYOR ve cevap çocuktan `operator_durdurdu` sonucu olarak
    geliyor. Hemen Beyan sayfasına dönmek, kol hâlâ hareket ediyorken
    operatöre "bitti" demek olurdu.
    """
    from arayuz.ogretme_penceresi import SAYFA_OLCUM

    class _SahteIsci:
        def __init__(self) -> None:
            self.durduruldu = False
            self.iptal_edildi = False

        def durdur(self) -> None:
            self.durduruldu = True

        def iptal_et(self) -> None:
            self.iptal_edildi = True

    isci = _SahteIsci()
    pencere._isci = isci
    pencere._sayfalar.setCurrentIndex(SAYFA_OLCUM)

    pencere.olcumu_durdur()

    assert isci.durduruldu, "yumusak durdurma cagrilmadi"
    assert not isci.iptal_edildi, "pencere DOGRUDAN terminate etti"
    assert pencere.sayfa() == SAYFA_OLCUM, "kol dururken sayfa degisti"
    assert not pencere.durdur_dugmesi.isEnabled(), "ikinci basis engellenmedi"
    assert pencere.kaydet() is None
    assert pencere.yazilan_yol is None


@qt_gerekli
def test_simetri_uyarisi_onay_ekraninda_gorunuyor(pencere) -> None:
    """Simetri uyarısı KAYDETMEDEN ÖNCE görünmeli.

    Sonradan düzeltmek yeniden öğretmek demek. Uyarı kol çalışırken de
    çıkar (panelde "!kimlik belirsiz") ama orada bedeli çoktan ödenmiştir:
    kol yanlış deliğe gitmiştir ve sapma ölçüsü bunu GÖSTERMEZ.
    """
    pencere.sonucu_goster(_olcum_sonucu(simetri=True))
    metin = pencere.uyari_etiketi.text()
    assert "SİMETRİ" in metin
    assert "besleme yönü" in metin

    pencere.sonucu_goster(_olcum_sonucu(simetri=False))
    assert "SİMETRİ" not in pencere.uyari_etiketi.text()


@qt_gerekli
def test_simetri_uyarisi_kaydi_ENGELLEMEZ(pencere) -> None:
    """Uyarıdır, ret değil: operatör besleme yönünü bilmiyor olabilir.

    Eşleştirici belirsizliği raporluyor ve `yetenek/hedefler.py` belirsiz
    oturtmada hedef üretmiyor — yani sistem zaten güvenli tarafa düşüyor.
    Kaydı engellemek, bilgisi olmayan operatörü hiç tanıtamaz hâle
    getirirdi.
    """
    pencere.sonucu_goster(_olcum_sonucu(kabul=True, simetri=True))
    assert pencere.kaydet_dugmesi.isEnabled() is True


# --- önizleme (Faz 18 PR 4) ----------------------------------------------


# `test_arayuz_cv2_ice_aktarmiyor` BURADAN TAŞINDI → tests/test_mimari.py
#
# Sebebi bir ölçüm, üslup değil: buradaki hâli dolaylı cv2'yi `vision.cizim`
# adıyla arıyordu, ama `arayuz/olcum_sureci.py:74` `from vision import cizim`
# yazıyor ve AST'de modül adı yalnız `'vision'` görünüyor — yasak liste o
# satırı hiç görmüyordu. Ölçüldü (2026-10-20): `import arayuz.olcum_sureci`
# sonrası `'cv2' in sys.modules` **True**, yani kural TESADÜFEN geçiyordu.
#
# Yeni yerinde delik kapalı (`ice_aktarilanlar()` iki import biçimini tek ada
# indiriyor) ve istisna adı konmuş: pencere cv2 görmez (`_qt_tarafi()`),
# çocuk süreç Qt görmez (`_COCUK_SURECLERI`). Çocukta cv2 bilinçlidir —
# gerekçesi `arayuz/olcum_sureci.py:60-65`.


def test_olcum_sureci_qt_ice_aktarmiyor() -> None:
    """Çocuk sürecin gövdesinde Qt OLMAMALI.

    `multiprocessing` "spawn" hedef fonksiyonun modülünü yeniden import
    eder; Qt buraya sızsaydı her ölçümde 318 MB'lık PySide6 hiç pencere
    açmayacak bir süreçte de yüklenirdi.
    """
    agac = ast.parse(
        (_KOK / "arayuz" / "olcum_sureci.py").read_text(encoding="utf-8")
    )
    for dugum in ast.walk(agac):
        adlar = []
        if isinstance(dugum, ast.Import):
            adlar = [ad.name for ad in dugum.names]
        elif isinstance(dugum, ast.ImportFrom) and dugum.module:
            adlar = [dugum.module]
        for ad in adlar:
            assert ad.split(".")[0] != "PySide6", (
                f"olcum_sureci.py Qt import ediyor: {ad}"
            )


def test_onizleme_penceresinde_gomulu_renk_kalmadi() -> None:
    """Çizim renkleri ayardan gelmeli (docs/CODING_RULES.md: kodda sabit sayı olmaz).

    Stil sayfası (`_BICIM`) kapsam dışı ve bilinçli: o tek parça opak bir
    varlık, ayrı bir işin konusu. Sınanan şey QPainter'ın çizdiği
    GEOMETRİNİN rengi.
    """
    kaynak = (_KOK / "arayuz" / "ogretme_penceresi.py").read_text(encoding="utf-8")
    govde = kaynak.split("_BICIM = ")[0]
    kacaklar = re.findall(r'QColor\("#[0-9a-fA-F]{3,8}"\)', govde)
    assert not kacaklar, f"kodda gomulu renk kalmis: {kacaklar}"


def _sahte_onizleme(**degisiklikler):
    """Süreç açmadan kurulan önizleme paketi."""
    from arayuz.olcum_sureci import Onizleme

    varsayilan = {
        "kare_cizilmis_bgr": None,
        "poz_adi": "tarama_merkez",
        "delik_adayi": 6,
        "yuzey_parlakligi": 174.0,
        "doygunluk_orani": 0.004,
        "olcek_m": 0.000542,
        "plaka_bulundu": True,
        "en_buyuk_aday_kenarlari_m": None,
        "boyut_uyarisi": None,
    }
    varsayilan.update(degisiklikler)
    return Onizleme(**varsayilan)


def test_onizleme_paketi_picklanabiliyor() -> None:
    """Önizleme süreç sınırından geçecek; turşulanamayan alan SESSİZ ölüm.

    Çocuğa cv2 nesnesi, lambda ya da açık dosya sızarsa süreç kuyruğa
    hiçbir şey bırakmadan ölür ve pencere sonsuza kadar "ölçülüyor"
    der. Testte ise açık bir hata verir.
    """
    import numpy as np

    paket = _sahte_onizleme(
        kare_cizilmis_bgr=np.zeros((4, 4, 3), dtype=np.uint8)
    )
    geri = pickle.loads(pickle.dumps(paket))

    assert geri.poz_adi == paket.poz_adi
    assert geri.delik_adayi == paket.delik_adayi
    assert geri.kare_cizilmis_bgr.shape == (4, 4, 3)


def test_onizleme_metni_dusen_adayin_olcusunu_soyluyor() -> None:
    """PR 4'ün varlık sebebi: "plaka yok" demek YETMEZ, sebebi söylenmeli.

    `arayuz/form.py:17-19`: plaka boyu 0.12 yerine 12 yazılırsa dedektör
    alan süzgecini geçemez ve *"sebebi operatöre hiç anlatılmaz."*
    """
    from arayuz.ogretme_penceresi import OgretmePenceresi

    metin = OgretmePenceresi._onizleme_metni(
        _sahte_onizleme(
            plaka_bulundu=False, en_buyuk_aday_kenarlari_m=(0.120, 0.080)
        )
    )

    assert "BULUNAMADI" in metin
    # EKRANDA MİLİMETRE (arayuz/form.py:9), metre değil.
    assert "120x80 mm" in metin


def test_onizleme_metni_hic_kontur_yokken_baska_sey_soyluyor() -> None:
    """Aday bile yoksa ölçü karşılaştırması anlamsız; sebep başka."""
    from arayuz.ogretme_penceresi import OgretmePenceresi

    metin = OgretmePenceresi._onizleme_metni(
        _sahte_onizleme(plaka_bulundu=False, en_buyuk_aday_kenarlari_m=None)
    )

    assert "BULUNAMADI" in metin
    assert "mm" not in metin


def test_tani_satiri_operator_birimlerinde() -> None:
    """Ekranda MİLİMETRE ve YÜZDE; çekirdekte metre ve oran.

    Ve EŞİK YOK: "doygunluk çok yüksek" diyen bir sınır ölçülmemiş bir
    kalite yargısıdır ve PR 3'ün konusudur. PR 4 sayıyı nötr gösterir.
    """
    from arayuz.ogretme_penceresi import OgretmePenceresi

    metin = OgretmePenceresi._tani_metni(
        _sahte_onizleme(yuzey_parlakligi=174.0, doygunluk_orani=0.004,
                        olcek_m=0.000542)
    )

    assert "174" in metin
    assert "%0.4" in metin
    assert "0.542 mm/piksel" in metin
    for yasak in ("UYARI", "YUKSEK", "çok yüksek"):
        assert yasak not in metin, f"PR 4 kalite yargisi vermemeli: {yasak}"


def test_tanisiz_dedektor_satiri_susturmuyor() -> None:
    """Tanı isteğe bağlı bir yetenek; vermeyen dedektörde ekran yalan söylememeli."""
    from arayuz.ogretme_penceresi import OgretmePenceresi

    metin = OgretmePenceresi._tani_metni(
        _sahte_onizleme(yuzey_parlakligi=None, doygunluk_orani=None, olcek_m=None)
    )
    assert "tanı yok" in metin


@qt_gerekli
def test_bgr_qimage_kanal_sirasi_dogru(uygulama) -> None:
    """Saf MAVİ bir BGR kare ekranda MAVİ görünmeli.

    Kanal takası başka hiçbir testin yakalamadığı, insanın bakar bakmaz
    gördüğü hatadır: kırmızı ile mavi yer değiştirir ve her şey çalışıyor
    görünür.
    """
    import numpy as np

    from arayuz.ogretme_penceresi import pixmap_yap

    # BGR düzeninde (255, 0, 0) = MAVİ (driver/camera.py:53).
    kare = np.zeros((2, 2, 3), dtype=np.uint8)
    kare[:, :, 0] = 255

    renk = pixmap_yap(kare).toImage().pixelColor(0, 0)

    assert (renk.red(), renk.green(), renk.blue()) == (0, 0, 255)


@qt_gerekli
def test_gecersiz_form_onizlemeyi_de_baslatmiyor(pencere) -> None:
    """Önizleme de kolu hareket ettiriyor; doğrulama ondan ÖNCE olmalı."""
    from arayuz.ogretme_penceresi import SAYFA_BEYAN

    assert pencere.onizlemeyi_baslat() is False
    assert pencere.sayfa() == SAYFA_BEYAN
    assert pencere._isci is None, "gecersiz formda olcum sureci dogmus"


@qt_gerekli
def test_onizleme_sayfasi_kareyi_ve_taniyi_gosteriyor(pencere) -> None:
    """Slot doğrudan çağrılıyor: süreç yok, kamera yok, render yok."""
    import numpy as np

    from arayuz.ogretme_penceresi import SAYFA_ONIZLEME

    pencere.onizlemeyi_goster(
        _sahte_onizleme(kare_cizilmis_bgr=np.zeros((8, 8, 3), dtype=np.uint8))
    )

    assert pencere.sayfa() == SAYFA_ONIZLEME
    assert pencere._kare_gorunumu.kare_var_mi()
    assert "174" in pencere._tani_etiketi.text()


@qt_gerekli
def test_basarisizlikta_son_kare_gosteriliyor(pencere) -> None:
    """Ölçüm düştüğünde operatör KAREYİ görmeli, yalnız sebep kodunu değil.

    Eskiden ekranda "Ölçüm yapılamadı: plaka_yok" yazıp Beyan sayfasına
    dönülüyordu; operatör kadraj mı ışık mı beyan mı yanlış bilemeden
    yedi saniyelik ölçümü yeniden koşuyordu.
    """
    import numpy as np

    from arayuz.ogretme_penceresi import SAYFA_ONIZLEME

    pencere._hatayi_goster(
        "plaka_yok",
        _sahte_onizleme(
            kare_cizilmis_bgr=np.zeros((8, 8, 3), dtype=np.uint8),
            plaka_bulundu=False,
            en_buyuk_aday_kenarlari_m=(0.120, 0.080),
        ),
    )

    assert pencere.sayfa() == SAYFA_ONIZLEME
    assert pencere._kare_gorunumu.kare_var_mi()
    assert "120x80 mm" in pencere._onizleme_durumu.text()


@qt_gerekli
def test_karesiz_hata_beyana_donuyor(pencere) -> None:
    """İptal ve "süreç öldü" yollarında gösterilecek kare YOK.

    Boş bir görüntü alanı "kamera bir şey görmüyor" diye okunurdu; oysa
    kamera hiç bakmamıştır.
    """
    from arayuz.ogretme_penceresi import SAYFA_BEYAN

    pencere._hatayi_goster("olcum iptal edildi", None)

    assert pencere.sayfa() == SAYFA_BEYAN
    assert not pencere._kare_gorunumu.kare_var_mi()


# --- işçi: kademeli durdurma (Faz 18 PR 5) -------------------------------
#
# İşçinin durdurma mantığı Qt sinyali göndermiyor, yalnız durum tutuyor —
# bu yüzden pencere açmadan sınanabiliyor. Sınanan şey iki karar: bayat bir
# durdurma sonraki isteği zehirliyor mu, ve yumuşak durdurma cevapsız
# kalınca zorlamaya yükseliyor mu.


def _isci(vision_cfg):
    """Qt'siz kurulabilen işçi — `run()` çağrılmadığı için süreç doğmaz."""
    from arayuz.isci import OlcumIscisi

    return OlcumIscisi({}, {}, vision_cfg)


def _isciyi_birak(isci) -> None:
    """İşçinin istek kuyruğunu bırakır — `close()` TEK BAŞINA YETMİYOR.

    Ölçüldü (2026-10-22): bu testler kuyruğa istek YAZIYOR (`isci.olc(...)`)
    ama süreç hiç başlamadığı için okuyan yok. `close()` tamponu atmaz,
    arkada boşaltmaya çalışır; kuyruk çöp toplandığında besleyici iş
    parçacığı kapanmış bir boruya yazar ve pytest çıktısına sahipsiz bir
    `BrokenPipeError` izi basılır — üstelik o anda koşan BAŞKA bir testin
    satırının altına. On satırlık bir yeniden üretimle doğrulandı: yazılıp
    okunmayan ve `cancel_join_thread`siz kapatılan kuyruk bunu her seferinde
    yapıyor, çocuk süreç hiç olmasa bile.

    İz uzun süre görünmedi çünkü çöp toplamanın ZAMANI tesadüfe bağlıydı;
    Faz 19 Q1a'nın testleri eklenince her tam koşuda görünür oldu. Tamponun
    atılması burada doğru olan: süreç hiç başlamadı, isteğin gideceği yer yok.
    """
    isci._istek_kuyrugu.cancel_join_thread()
    isci._istek_kuyrugu.close()


@qt_gerekli
def test_istek_gonderilince_bayat_durdurma_temizleniyor(vision_cfg) -> None:
    """Durdurulan bir ölçümden sonra "Ölç"e basılırsa yeniden ölçülmeli.

    Olay kurulu kalsaydı yeni ölçüm ilk hareket yoklamasında anında durur
    ve operatör düğmeye bastığı hâlde hiçbir şey olmadığını görürdü.
    """
    isci = _isci(vision_cfg)
    try:
        isci.durdur()
        assert isci._dur_olayi.is_set()

        isci.olc(beyan=None)

        assert not isci._dur_olayi.is_set(), "bayat durdurma yeni istege tasindi"
        assert isci._durdurma_baslangici_s is None
    finally:
        _isciyi_birak(isci)


@qt_gerekli
def test_durdurma_butcesi_dolmadan_zorlamaya_YUKSELMIYOR(vision_cfg) -> None:
    """Kol duruyor olabilir; bütçe dolmadan terminate etmek bağlantıyı
    gereksiz yere öldürürdü."""
    isci = _isci(vision_cfg)
    try:
        isci.durdur()
        assert not isci._durdurmayi_zorlamali()
    finally:
        _isciyi_birak(isci)


@qt_gerekli
def test_durdurma_cevapsiz_kalinca_zorlamaya_yukseliyor(vision_cfg) -> None:
    """Kamera render'ının (565 ms) ortasında kapı yoklanamıyor; takılan bir
    sürücüde yumuşak durdurma hiç cevap vermeyebilir."""
    import time

    isci = _isci(vision_cfg)
    try:
        isci.durdur()
        # Son tarih MONOTONİK saatten okunuyor, mesaj başına sayaçtan değil:
        # ilerleme üreten takılmış bir ölçüm bütçeyi uzatamamalı.
        isci._durdurma_baslangici_s = time.monotonic() - (
            isci._azami_durdurma_s + 1.0
        )
        assert isci._durdurmayi_zorlamali()
    finally:
        _isciyi_birak(isci)


@qt_gerekli
def test_durdurma_istenmeden_zorlama_hic_gundeme_gelmiyor(vision_cfg) -> None:
    """Boşta bekleyen bir işçi kendi kendini sonlandırmamalı."""
    isci = _isci(vision_cfg)
    try:
        assert isci._durdurma_baslangici_s is None
        assert not isci._durdurmayi_zorlamali()
    finally:
        _isciyi_birak(isci)


@qt_gerekli
def test_cevap_gelince_durdurma_son_tarihi_kalkiyor(vision_cfg) -> None:
    """Çocuktan nihai cevap geldi: durdurma yerine oturdu ya da iş bitti."""
    isci = _isci(vision_cfg)
    try:
        isci.durdur()
        isci._bekleyeni_temizle()
        assert isci._durdurma_baslangici_s is None
    finally:
        _isciyi_birak(isci)


# --- işçi: zaman aşımı TOPLAM süredir (Faz 18 PR 6b) ---------------------
#
# 2026-09-25'e kadar sayaç her mesajda sıfırlanıyordu: ayar "ölçüm bu sürede
# bitmezse" diyordu ama kod "iki mesaj arasında bu kadar sessizlik olursa"
# yapıyordu. 12 ilerleme mesajıyla gerçek tavan ~720 saniyeydi.


@qt_gerekli
def test_istek_gonderilince_toplam_son_tarih_kuruluyor(vision_cfg) -> None:
    """Son tarih İLK CEVAPTA değil, düğmeye basıldığında başlar.

    Kurulum bedeli (kol + URDF + kamera + sahne) de bu bütçenin içindedir;
    dışında bırakılsaydı kurulumda takılan bir ölçüm hiç zaman aşımına
    uğramazdı.
    """
    import time

    isci = _isci(vision_cfg)
    try:
        assert isci._son_tarih_s is None
        once = time.monotonic()
        isci.olc(beyan=None)

        assert isci._son_tarih_s is not None
        butce = isci._son_tarih_s - once
        assert butce == pytest.approx(isci._azami_olcum_s, abs=0.5)
    finally:
        _isciyi_birak(isci)


@qt_gerekli
def test_onizleme_butcesi_olcumden_AYRI(vision_cfg) -> None:
    """Önizleme tek poz tek kare; 60 saniye beklemek takılmayı görünmez kılardı."""
    import time

    isci = _isci(vision_cfg)
    try:
        once = time.monotonic()
        isci.onizle(beyan=None)

        butce = isci._son_tarih_s - once
        assert butce == pytest.approx(isci._azami_onizleme_s, abs=0.5)
        assert isci._azami_onizleme_s < isci._azami_olcum_s
    finally:
        _isciyi_birak(isci)


@qt_gerekli
def test_ILERLEME_MESAJLARI_toplam_sureyi_UZATMIYOR(vision_cfg, monkeypatch) -> None:
    """6b'nin asıl kusuru: ilerleme üreten takılmış ölçüm hiç durmuyordu.

    Kuyruk durmadan ilerleme mesajı veriyor — yani pompa BOŞ KUYRUK dalına
    hiç girmiyor. Sınır yalnız orada yoklansaydı bu ölçüm sonsuza kadar
    koşardı.
    """
    from arayuz import isci as isci_modulu
    from arayuz import olcum_sureci

    class _SonsuzIlerleme:
        def get(self, timeout=None):
            return (olcum_sureci.MESAJ_ILERLEME, "tarama_merkez", 1, 3)

    isci = _isci(vision_cfg)
    hatalar = []
    isci.basarisiz.connect(lambda mesaj, _ek: hatalar.append(mesaj))
    try:
        isci.olc(beyan=None)
        # Saat bütçenin ötesine alınıyor; kuyruk hâlâ ilerleme üretiyor.
        son_tarih = isci._son_tarih_s
        monkeypatch.setattr(
            isci_modulu.time, "monotonic", lambda: son_tarih + 1.0
        )

        isci._kuyrugu_bosalt(_SonsuzIlerleme())

        assert hatalar, "ilerleme ureten takilmis olcum hic durmadi"
        assert "toplam" in hatalar[0]
    finally:
        _isciyi_birak(isci)


@qt_gerekli
def test_bekleyen_yokken_sure_ISLEMIYOR(vision_cfg) -> None:
    """Boşta bekleyen pencere 60 saniye sonra "ölçüm bitmedi" dememeli."""
    isci = _isci(vision_cfg)
    try:
        assert isci._son_tarih_s is None
        assert not isci._suresi_doldu()
    finally:
        _isciyi_birak(isci)


@qt_gerekli
def test_cevap_gelince_toplam_son_tarih_kalkiyor(vision_cfg) -> None:
    """Nihai cevap geldi: bekleyen bir iş yok, sayılacak bir süre de yok."""
    isci = _isci(vision_cfg)
    try:
        isci.olc(beyan=None)
        isci._bekleyeni_temizle()
        assert isci._son_tarih_s is None
    finally:
        _isciyi_birak(isci)


# --- deliksiz ret: boş tabloya düşmüyor (Faz 18 PR 5) --------------------


def _deliksiz_ret(sebep: str):
    """`plaka_yok`, `yaw_aralik_disi`, `operator_durdurdu` böyle döner.

    `yetenek/ogretme._red` hiç delik üretmeden bir `OlcumSonucu` kurar;
    onay sayfası o durumda boş bir tablo ve boş bir çizim gösteriyordu.
    """
    return cekirdek.OlcumSonucu(
        kabul=False,
        sebep=sebep,
        ogretme=ogretme_mantigi.OgretmeSonucu(gecerli=False, sebep=sebep),
    )


@qt_gerekli
def test_deliksiz_ret_KAREYE_dusuyor_bos_tabloya_degil(pencere) -> None:
    """Bakılacak yer tabloda değil karede: orada hiç sayı yok."""
    import numpy as np

    from arayuz.ogretme_penceresi import SAYFA_ONIZLEME

    pencere.sonucu_goster(
        _deliksiz_ret("plaka_yok"),
        _sahte_onizleme(
            kare_cizilmis_bgr=np.zeros((8, 8, 3), dtype=np.uint8),
            plaka_bulundu=False,
            en_buyuk_aday_kenarlari_m=(0.120, 0.080),
        ),
    )

    assert pencere.sayfa() == SAYFA_ONIZLEME
    assert pencere._kare_gorunumu.kare_var_mi()
    assert pencere.kaydet() is None, "reddedilen olcum yazilabilir kaldi"


@qt_gerekli
def test_durdurulan_olcum_SEBEBINI_cumleyle_soyluyor(pencere) -> None:
    """Ekranda `operator_durdurdu` diye bir sebep kodu görünmemeli.

    Sebep SABİTLERİ yetenek katmanının sözleşmesi; cümleye çevirmek sunumun
    işi (yetenek/kapi.py'nin kuralı).
    """
    import numpy as np

    pencere.sonucu_goster(
        _deliksiz_ret("operator_durdurdu"),
        _sahte_onizleme(kare_cizilmis_bgr=np.zeros((8, 8, 3), dtype=np.uint8)),
    )

    metin = pencere._onizleme_durumu.text()
    assert "operator_durdurdu" not in metin, "ham sebep kodu ekrana sizdi"
    assert "durduruldu" in metin.lower()
    # En önemli kısım: bağlantı yaşadığı için yeniden denemek ucuz.
    assert "yeniden" in metin.lower()


@qt_gerekli
def test_karesiz_deliksiz_ret_BEYANA_donuyor(pencere) -> None:
    """Gösterilecek kare yoksa boş bir görüntü alanı bırakılmaz."""
    from arayuz.ogretme_penceresi import SAYFA_BEYAN

    pencere.sonucu_goster(_deliksiz_ret("plaka_yok"), None)

    assert pencere.sayfa() == SAYFA_BEYAN
    assert not pencere._kare_gorunumu.kare_var_mi()


@qt_gerekli
def test_DELIKLI_ret_onay_sayfasinda_kaliyor(pencere) -> None:
    """Eşikte reddedilen ama ölçülmüş bir sonuçta bakılacak sayılar VAR.

    `sacilma_buyuk` tam olarak bu: delikler ölçülmüş, saçılmaları tabloda
    duruyor ve operatörün görmesi gereken şey o sayılar.
    """
    from arayuz.ogretme_penceresi import SAYFA_ONAY

    pencere.sonucu_goster(_olcum_sonucu(kabul=False, sacilma_m=0.002))

    assert pencere.sayfa() == SAYFA_ONAY
    assert pencere.tablo.rowCount() == 3
    assert not pencere.kaydet_dugmesi.isEnabled()


# --- plaka boyu çapraz kontrolü, ekranda (Faz 18 PR 5) -------------------


def _boyut_uyarisi(durum: str, beyan_mm=(12.0, 8.0), olculen_mm=(120.0, 80.0),
                   oran: float = 10.0):
    return cekirdek.BoyutUyarisi(
        durum=durum, beyan_mm=beyan_mm, olculen_mm=olculen_mm, oran=oran
    )


def _kenarli_onizleme(uyari):
    return _sahte_onizleme(
        plaka_bulundu=False,
        en_buyuk_aday_kenarlari_m=(0.120, 0.080),
        boyut_uyarisi=uyari,
    )


@qt_gerekli
def test_ondalik_kaymasi_EKRANDA_adiyla_soyleniyor(pencere) -> None:
    """PR 5'in varlık sebebi bu cümle.

    `arayuz/form.py` 2026-09-09'dan beri şunu yazıyordu: 0.12 yerine 12
    yazılırsa *"sebebi operatöre hiç anlatılmaz."*
    """
    metin = pencere._onizleme_metni(
        _kenarli_onizleme(_boyut_uyarisi(cekirdek.BOYUT_ONDALIK_KAYMASI))
    )

    assert "ONDALIK KAYMASI" in metin
    assert "120x80 mm" in metin, "bulunan kontur olcusu kayboldu"
    assert "12x8 mm" in metin, "beyan ekranda yok"
    assert "küçüğü" in metin, "kaymanin YONU soylenmemis"
    assert "MİLİMETRE" in metin


@qt_gerekli
def test_ters_yonlu_kayma_BUYUGU_diyor(pencere) -> None:
    metin = pencere._onizleme_metni(
        _kenarli_onizleme(
            _boyut_uyarisi(
                cekirdek.BOYUT_ONDALIK_KAYMASI,
                beyan_mm=(120.0, 80.0),
                olculen_mm=(12.0, 8.0),
                oran=0.1,
            )
        )
    )
    assert "büyüğü" in metin


@qt_gerekli
def test_uyusan_beyan_operatoru_KADRAJA_yolluyor(pencere) -> None:
    """Ölçüyü ELEMEK, yanlış olduğunu söylemek kadar değerli: operatör
    aksi hâlde doğru olan sayıyı tekrar tekrar düzeltmeye çalışır."""
    metin = pencere._onizleme_metni(
        _kenarli_onizleme(_boyut_uyarisi(cekirdek.BOYUT_UYUYOR, oran=1.0))
    )

    assert "UYUŞUYOR" in metin
    assert "sorun ölçüde değil" in metin
    assert "kadraj" in metin.lower() or "ışık" in metin.lower()


@qt_gerekli
def test_capraz_kontrol_yoksa_ESKI_metin_korunuyor(pencere) -> None:
    """Tanı üretmeyen bir dedektörde uyarı None kalır; ekran susmamalı."""
    metin = pencere._onizleme_metni(_kenarli_onizleme(None))

    assert "Plaka BULUNAMADI" in metin
    assert "120x80 mm" in metin


@qt_gerekli
def test_boyut_uyarisi_sureç_sinirindan_geciyor() -> None:
    """`BoyutUyarisi` çocuk süreçte üretilip kuyruktan geçiyor.

    Turşulanamasaydı süreç kuyruğa hiçbir şey bırakmadan ölür ve pencere
    sonsuza kadar "ölçülüyor" ekranında kalırdı.
    """
    import pickle

    paket = _kenarli_onizleme(_boyut_uyarisi(cekirdek.BOYUT_ONDALIK_KAYMASI))
    geri = pickle.loads(pickle.dumps(paket))

    assert geri.boyut_uyarisi.durum == cekirdek.BOYUT_ONDALIK_KAYMASI
    assert geri.boyut_uyarisi.olculen_mm == (120.0, 80.0)


# --- üzerine yazma, ekranda (Faz 18 PR 5) --------------------------------


def _beyan():
    """Onay ekranının ihtiyaç duyduğu geçerli beyan."""
    from common import ayarlar

    tipler = cekirdek.delik_tipleri(ayarlar.yukle("vision.yaml"))
    beyan, hatalar = form.beyani_kur(_metinler(), tipler, "vida", True)
    assert not hatalar, hatalar
    return beyan



@qt_gerekli
def test_var_olan_tarif_ILK_TIKLAMADA_yazilmiyor(pencere, monkeypatch, tmp_path) -> None:
    """Referans bir tarifi kaybetmek geri alınamaz; bu ekran onu 2026-09-24'e
    kadar sessizce siliyordu."""
    yol = tmp_path / "zaten_var.yaml"
    yol.write_text("elle yazilmis\n", encoding="utf-8")
    monkeypatch.setattr(cekirdek, "cikti_yolu", lambda ad: yol)

    pencere._beyan = _beyan()
    pencere.sonucu_goster(_olcum_sonucu())

    assert pencere.kaydet() is None, "ilk tiklamada yazdi"
    assert yol.read_text(encoding="utf-8") == "elle yazilmis\n"
    assert pencere.uzerine_yaz_dugmesi.isVisible() or pencere.isHidden()
    assert pencere.yazilan_yol is None


@qt_gerekli
def test_onaydan_sonra_yaziyor_ve_YEDEGIN_YOLUNU_soyluyor(
    pencere, monkeypatch, tmp_path
) -> None:
    yol = tmp_path / "zaten_var.yaml"
    yol.write_text("elle yazilmis\n", encoding="utf-8")
    monkeypatch.setattr(cekirdek, "cikti_yolu", lambda ad: yol)

    pencere._beyan = _beyan()
    pencere.sonucu_goster(_olcum_sonucu())
    pencere.kaydet()

    yazilan = pencere._uzerine_yaz()

    assert yazilan == yol
    assert cekirdek.yedek_yolu(yol).read_text(encoding="utf-8") == "elle yazilmis\n"
    assert "Eski hâli" in pencere.uyari_etiketi.text()
    assert cekirdek.yedek_yolu(yol).name in pencere.uyari_etiketi.text()


@qt_gerekli
def test_yeni_ad_TEK_TIKLAMADA_yaziliyor(pencere, monkeypatch, tmp_path) -> None:
    """Koruma, olmayan bir dosya için operatörü ikinci bir tıklamaya
    zorlamamalı — her kayıtta onay istemek onayı anlamsızlaştırır."""
    yol = tmp_path / "yeni.yaml"
    monkeypatch.setattr(cekirdek, "cikti_yolu", lambda ad: yol)

    pencere._beyan = _beyan()
    pencere.sonucu_goster(_olcum_sonucu())

    assert pencere.kaydet() == yol
    assert yol.exists()
    assert not cekirdek.yedek_yolu(yol).exists()


@qt_gerekli
def test_ELLE_YAZILMIS_tarif_daha_agir_uyariyor(pencere) -> None:
    """Kaybedilen şey farklı: elle yazılmış tarif öğretmenin üretmediği
    bölümler içerebilir (`simulasyon`) ve senaryo bir daha koşmaz."""
    ogretilmis = pencere._uzerine_yazma_metni("x", cekirdek.TARIF_OGRETILMIS)
    elle = pencere._uzerine_yazma_metni("x", cekirdek.TARIF_ELLE_YAZILMIS)

    assert "DİKKAT" not in ogretilmis
    assert "DİKKAT" in elle
    assert "simulasyon" in elle
    for metin in (ogretilmis, elle):
        assert ".yedek" in metin, "yedegin yolu soylenmemis"


@qt_gerekli
def test_beyan_sayfasi_var_olan_adi_ONCEDEN_soyluyor(pencere) -> None:
    """Yanlış seçimi ÖNLEME yarısı: ölçümü koşup onay ekranına geldikten
    sonra ad değiştirmek on dakikayı çöpe atmak demek."""
    assert pencere._ad_notu_metni("") == ""
    assert pencere._ad_notu_metni("boyle_bir_parca_yok") == ""

    ogretilmis = pencere._ad_notu_metni("plaka_ogretilen")
    assert "zaten öğretilmiş" in ogretilmis
    assert "yedek" in ogretilmis

    elle = pencere._ad_notu_metni("plaka")
    assert "ELLE YAZILMIŞ" in elle
    assert "simulasyon" in elle


@qt_gerekli
def test_ad_kutusu_degisince_not_guncelleniyor(pencere) -> None:
    """Not doğrulamada değil YAZARKEN çıkmalı."""
    pencere._kutular[form.AD].setText("plaka")
    assert "ELLE YAZILMIŞ" in pencere._ad_notu.text()

    pencere._kutular[form.AD].setText("boyle_bir_parca_yok")
    assert pencere._ad_notu.text() == ""


@qt_gerekli
def test_gecersiz_ad_YAZILIRKEN_pencere_cokmuyor(pencere) -> None:
    """Not operatör YAZARKEN üretiliyor, yani ad yarım olabilir.

    Çekirdek Faz 18 PR 6e'den beri adı doğruluyor ve `cikti_yolu` geçersiz
    adda istisna atıyor. Burada yakalanmasaydı "plaka/" yazan operatör
    uyarı yerine ÇÖKEN bir pencere görürdü.
    """
    pencere._kutular[form.AD].setText("plaka/alt")

    not_metni = pencere._ad_notu.text()
    assert form.HATA_AD_BICIMI in not_metni


@qt_gerekli
def test_yeni_sonuc_eski_UZERINE_YAZ_dugmesini_temizliyor(
    pencere, monkeypatch, tmp_path
) -> None:
    """Bir önceki ölçümden kalan düğme, şu anki sonucun onayı sanılırdı."""
    yol = tmp_path / "zaten_var.yaml"
    yol.write_text("x\n", encoding="utf-8")
    monkeypatch.setattr(cekirdek, "cikti_yolu", lambda ad: yol)

    pencere._beyan = _beyan()
    pencere.sonucu_goster(_olcum_sonucu())
    pencere.kaydet()

    pencere.sonucu_goster(_olcum_sonucu())

    assert not pencere.uzerine_yaz_dugmesi.isVisible()


# --- simetri gölgesi ve toplu tip ataması (Faz 18 PR 5) ------------------


@qt_gerekli
def test_simetri_uyarisinda_GOLGE_ciziliyor(pencere) -> None:
    """Uyarı 2026-09-09'dan beri yalnız metindi ve metin belirsizliği
    ANLATIYOR, GÖSTERMİYORDU."""
    pencere._beyan = _beyan()

    pencere.sonucu_goster(_olcum_sonucu(simetri=True))
    assert pencere._cizim._yansimalar, "golge ciziminde yansima yok"

    pencere.sonucu_goster(_olcum_sonucu(simetri=False))
    assert not pencere._cizim._yansimalar, "uyari yokken golge cizilmis"


@qt_gerekli
def test_golge_KARARIN_kullandigi_sayilar(pencere) -> None:
    """Ayrı hesaplansaydı uyarı "simetrik" derken çizim örtüşmeyen iki küme
    gösterebilir ve operatör hangisine inanacağını bilemezdi."""
    sonuc = _olcum_sonucu(simetri=True)
    pencere._beyan = _beyan()
    pencere.sonucu_goster(sonuc)

    assert pencere._cizim._yansimalar == ogretme_mantigi.yansima_noktalari(
        sonuc.delikler
    )


@qt_gerekli
def test_hepsine_uygula_BUTUN_satirlari_degistiriyor(pencere) -> None:
    pencere._beyan = _beyan()
    pencere.sonucu_goster(_olcum_sonucu())

    pencere._toplu_tip.setCurrentText("pim")
    pencere.hepsine_uygula()

    secilenler = {ad: k.currentText() for ad, k in pencere._tip_kutulari.items()}
    assert set(secilenler.values()) == {"pim"}


@qt_gerekli
def test_secilene_uygula_YALNIZ_secili_satiri_degistiriyor(pencere) -> None:
    pencere._beyan = _beyan()
    pencere.sonucu_goster(_olcum_sonucu())

    pencere.tablo.selectRow(1)
    pencere._toplu_tip.setCurrentText("gecis")
    pencere.secilene_uygula()

    assert pencere._tip_kutulari["delik_1"].currentText() == "gecis"
    assert pencere._tip_kutulari["delik_0"].currentText() != "gecis"
    assert pencere._tip_kutulari["delik_2"].currentText() != "gecis"


@qt_gerekli
def test_secim_yokken_secilene_uygula_HICBIR_SEYI_degistirmiyor(pencere) -> None:
    """Boş seçimi "hepsi" saymak, operatörün bir deliği seçmeyi unuttuğu
    anda bütün tabloyu sessizce değiştirirdi."""
    pencere._beyan = _beyan()
    pencere.sonucu_goster(_olcum_sonucu())
    onceki = {ad: k.currentText() for ad, k in pencere._tip_kutulari.items()}

    pencere.tablo.clearSelection()
    pencere._toplu_tip.setCurrentText("pim")
    pencere.secilene_uygula()

    assert {ad: k.currentText() for ad, k in pencere._tip_kutulari.items()} == onceki


@qt_gerekli
def test_cizimden_secim_TABLO_SATIRINI_seciyor(pencere) -> None:
    """20 delikte operatörün baktığı yer tablo değil örüntüdür."""
    pencere._beyan = _beyan()
    pencere.sonucu_goster(_olcum_sonucu())

    pencere._cizimden_secildi("delik_2")

    assert pencere._secili_delikler() == ["delik_2"]


@qt_gerekli
def test_tablo_secimi_CIZIME_yansiyor(pencere) -> None:
    """Bağ çift yönlü: seçili delik çizimde de işaretlenmeli."""
    pencere._beyan = _beyan()
    pencere.sonucu_goster(_olcum_sonucu())

    pencere.tablo.selectRow(0)

    assert pencere._cizim._secililer == frozenset({"delik_0"})


@qt_gerekli
def test_toplu_atama_TARIFE_geciyor(pencere, monkeypatch, tmp_path) -> None:
    """Uçtan uca: toplu seçim `form.tipleri_ata` üzerinden dosyaya yazılmalı."""
    yol = tmp_path / "toplu.yaml"
    monkeypatch.setattr(cekirdek, "cikti_yolu", lambda ad: yol)

    pencere._beyan = _beyan()
    pencere.sonucu_goster(_olcum_sonucu())
    pencere._toplu_tip.setCurrentText("pim")
    pencere.hepsine_uygula()
    pencere.kaydet()

    import yaml

    tarif = yaml.safe_load(yol.read_text(encoding="utf-8"))
    tipler = {
        delik["ad"]: delik["tip"]
        for delik in tarif["parca"]["delikler"]["ek_delikler"]
    }
    assert set(tipler.values()) == {"pim"}


@qt_gerekli
def test_golge_DELIK_CEMBERINDEN_BUYUK_ciziliyor(pencere) -> None:
    """Gölge aynı yarıçapla çizilmişti ve GÖRÜNMÜYORDU.

    Sebebi uyarının kendisi: örüntü simetrikse yansımalar ölçülen
    deliklerin tam üstüne düşer ve düz çember kesikliyi örter — yani
    gösterilmek istenen şey (iki kümenin çakışması) tam da onu görünmez
    kılıyordu. Üretilen ekran görüntüsüne BAKILARAK bulundu.
    """
    assert pencere._cizim._GOLGE_KATI > 1.0, (
        "golge delik cemberiyle ayni boyutta: simetrik oruntude gorunmez"
    )


@qt_gerekli
def test_simetrik_oruntude_yansimalar_deliklere_OTURUYOR(pencere) -> None:
    """Uyarının iddiası bu: her delik bir yansımanın üstünde.

    Çizim bunu gösteriyorsa sayılar da bunu söylemeli; ayrışırlarsa
    operatör hangisine inanacağını bilemez.
    """
    import math

    sonuc = _olcum_sonucu(simetri=True)
    pencere._beyan = _beyan()
    pencere.sonucu_goster(sonuc)

    for yansima in pencere._cizim._yansimalar:
        en_yakin = min(
            math.dist(delik.merkez_xy_parcada_m, yansima)
            for delik in sonuc.delikler
        )
        assert en_yakin < 0.003, "yansima hicbir delige oturmuyor"


# --- operatör ekranına gömülme: meşgul bilgisi, kapat(), kaydedildi --------


@qt_gerekli
def test_mesgul_degisti_olcum_baslayinca_acik_sonuc_gelince_kapali(pencere) -> None:
    olaylar: list[bool] = []
    pencere.mesgul_degisti.connect(olaylar.append)

    class _Isci:
        def isRunning(self) -> bool:  # noqa: N802 — Qt adı
            return True

        def olc(self, beyan) -> None:
            pass

    pencere._isci = _Isci()
    pencere._beyani_oku = lambda: _beyan()  # form doğrulaması bu testin işi değil
    assert pencere.olcumu_baslat()
    assert pencere.mesgul_mu() and olaylar == [True]

    pencere.sonucu_goster(_olcum_sonucu())
    assert not pencere.mesgul_mu() and olaylar == [True, False]


@qt_gerekli
def test_mesgul_degisti_hata_ve_durdurmada_da_kapaniyor(pencere) -> None:
    olaylar: list[bool] = []
    pencere._mesgul_ayarla(True)
    pencere.mesgul_degisti.connect(olaylar.append)
    pencere._hatayi_goster("kamera yok")
    assert olaylar == [False]
    # Aynı değer tekrar yayılmaz.
    pencere._hatayi_goster("kamera yok")
    assert olaylar == [False]


@qt_gerekli
def test_kapat_islciyi_kapatir_ve_mesgul_bilgisini_temizler(pencere) -> None:
    class _Isci:
        def __init__(self) -> None:
            self.kapatildi = False

        def isRunning(self) -> bool:  # noqa: N802 — Qt adı
            return True

        def kapat(self) -> None:
            self.kapatildi = True

        def wait(self, ms: int = 0) -> bool:
            return True

    isci = _Isci()
    pencere._isci = isci
    pencere._mesgul_ayarla(True)
    pencere.kapat()
    assert isci.kapatildi
    assert pencere._isci is None
    assert not pencere.mesgul_mu()


@qt_gerekli
def test_kaydedildi_sinyali_yazilan_yolu_tasiyor(pencere, monkeypatch, tmp_path) -> None:
    yol = tmp_path / "yeni.yaml"
    monkeypatch.setattr(cekirdek, "cikti_yolu", lambda ad: yol)
    gelen: list = []
    pencere.kaydedildi.connect(gelen.append)

    pencere._beyan = _beyan()
    pencere.sonucu_goster(_olcum_sonucu())
    assert pencere.kaydet() == yol
    assert gelen == [yol]
