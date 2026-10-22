"""Operatör ekranının testleri (PROJE.md §2 madde 7, Faz C).

Testler RENDER ETMEZ: yetenek/ozet.py ve vision/cizim.py saf modüllerdir —
biri sonuç nesnesi tüketip sayı üretir, öteki dizi alıp dizi döndürür.
Simülatör yalnız `--kaydet` uçtan uca testinde açılır.

Korunan şey bir sayı değil bir SINIR: ekran yalnız gerçek hücrede de elde
edilebilen sayıları gösterir. Toplam sapma (ucun GERÇEK delik merkezinden
uzaklığı) sim/sahne.py'den gelir ve gerçek hücrede yoktur.
"""

from __future__ import annotations

import ast
import math
import pathlib
import re

import numpy as np
import pytest

from app import ekran as ekran_modulu
from common import ayarlar
from driver.base import Poz
from vision import cizim
from vision.detector import DURUM_BOS, TIP_DELIK, Tespit
from vision.eslestirici import EslesenDelik, Oturtma
from yetenek import koruma as koruma_modulu
from yetenek import ozet as ozet_modulu
from yetenek.cevrim import DolasmaKaydi, TurSonucu
from yetenek.hedefler import SEBEP_DOLU, SEBEP_TIP_HEDEF_DEGIL, Atlanan, Hedef
from yetenek.sonuclar import (
    SEBEP_IK_COZUMSUZ,
    SEBEP_TAMAM,
    SEBEP_TESPIT_YOK,
    DokunSonucu,
    DolasmaSonucu,
    TaramaSonucu,
)

_DEPO_KOKU = pathlib.Path(__file__).resolve().parent.parent


# --- sahte veri ----------------------------------------------------------


def _poz(x: float, y: float, z: float = 0.306) -> Poz:
    return Poz(konum_m=(x, y, z), yonelim_quat=(0.0, 0.0, 0.0, 1.0))


def _tespit(x: float, y: float) -> Tespit:
    return Tespit(
        tip=TIP_DELIK,
        poz_dunyada=_poz(x, y),
        guven=0.9,
        nitelikler={"durum": DURUM_BOS, "cap_m": 0.012},
    )


class _SahteDelik:
    """DelikModeli yerine geçen en küçük nesne — EslesenDelik yalnız adı okur."""

    def __init__(self, ad: str) -> None:
        self.ad = ad


def _oturtma(eslesen_sayisi: int = 6, **degisiklikler) -> Oturtma:
    varsayilan = {
        "parca_pozu_dunyada": _poz(0.55, 0.0),
        "eslesenler": tuple(
            EslesenDelik(_SahteDelik(f"vida_{i}"), _tespit(0.55 + i * 0.01, 0.0), 0.0001)
            for i in range(eslesen_sayisi)
        ),
        "eksik_model_delikleri": (),
        "eslesmeyen_tespitler": (),
        "artik_rms_m": 0.000103,
        "belirsiz": False,
        "gecerli": True,
        "sebep": SEBEP_TAMAM,
    }
    varsayilan.update(degisiklikler)
    return Oturtma(**varsayilan)


def _tarama(basarili: bool = True, **degisiklikler) -> TaramaSonucu:
    varsayilan = {
        "basarili": basarili,
        "sebep": SEBEP_TAMAM if basarili else SEBEP_TESPIT_YOK,
        "hedefler": (
            Hedef("vida_0", _poz(0.55, 0.0), 0.9),
            Hedef("vida_1", _poz(0.56, 0.0), 0.9),
        ),
        "atlananlar": (
            Atlanan("vida_2", SEBEP_DOLU),
            Atlanan("pim_0", SEBEP_TIP_HEDEF_DEGIL),
        ),
        "kullanilan_tarama_pozu": "tarama_merkez",
        "denenen_poz_sayisi": 1,
        "oturtma": _oturtma(),
        "sure_s": 3.0,
    }
    varsayilan.update(degisiklikler)
    return TaramaSonucu(**varsayilan)


def _dokunus(basarili: bool = True, sapma_m: float = 0.00008) -> DokunSonucu:
    return DokunSonucu(
        basarili=basarili,
        sebep=SEBEP_TAMAM if basarili else SEBEP_IK_COZUMSUZ,
        model_adi="vida_0",
        hedef_poz_dunyada=_poz(0.55, 0.0),
        uc_pozu_dunyada=_poz(0.55, 0.0),
        sapma_m=sapma_m,
        sure_s=2.04,
    )


def _tur(tamamlandi: bool = True, dokunuslar=None, tarama=None) -> TurSonucu:
    tarama = tarama or _tarama()
    dokunuslar = dokunuslar if dokunuslar is not None else (_dokunus(), _dokunus())
    return TurSonucu(
        tamamlandi=tamamlandi,
        tur_suresi_s=12.06,
        dolasmalar=(
            DolasmaKaydi(
                tarama=tarama,
                dolasma=DolasmaSonucu(
                    basarili=True,
                    sebep=SEBEP_TAMAM,
                    dokunuslar=tuple(dokunuslar),
                    basarisiz_sayisi=sum(1 for d in dokunuslar if not d.basarili),
                    sure_s=6.15,
                ),
            ),
        ),
    )


# --- §2 madde 7'nin istedikleri ------------------------------------------


def test_ozet_madde7nin_sayilarini_uretir() -> None:
    """Bulunan, işlenen, atlanan + sebebi, ortalama sapma, çevrim süresi."""
    ozet = ozet_modulu.ozetle(_tur())

    assert ozet.bulunan_delik == 6
    assert ozet.islenen == 2
    assert ozet.atlanan_sayisi() == 2
    assert dict(ozet.sebepler) == {SEBEP_DOLU: 1, SEBEP_TIP_HEDEF_DEGIL: 1}
    assert ozet.ortalama_sapma_mm == pytest.approx(0.08, abs=1e-6)
    assert ozet.tur_suresi_s == pytest.approx(12.06)
    assert ozet.delik_basina_sure_s == pytest.approx(2.04)


def test_atlananin_sebebi_tasinir() -> None:
    """"Atlanan ve sebebi" — sebep kaybolursa madde 7 karşılanmamış olur."""
    ozet = ozet_modulu.ozetle(_tur())
    assert dict(ozet.atlananlar) == {
        "vida_2": SEBEP_DOLU,
        "pim_0": SEBEP_TIP_HEDEF_DEGIL,
    }


def test_basarisiz_inis_sebebiyle_sayilir() -> None:
    """Başarısız iniş de bir sebeple sayılır; sessizce kaybolmaz."""
    ozet = ozet_modulu.ozetle(_tur(dokunuslar=(_dokunus(), _dokunus(basarili=False))))

    assert ozet.islenen == 1
    assert ozet.basarisiz == 1
    assert ozet.sebepler[SEBEP_IK_COZUMSUZ] == 1
    # Başarısız inişin sapması ortalamaya KARIŞMAMALI: varılamamış bir noktanın
    # sapması yoktur, ortalamaya katmak sayıyı iyi gösterir.
    assert ozet.ortalama_sapma_mm == pytest.approx(0.08, abs=1e-6)


def test_tarama_basarisizken_de_ozet_uretilir() -> None:
    """Boş ekran "sistem dondu mu" sorusunu doğurur; sebep söylenmeli.

    Masada parça olmaması olağan bir durumdur, arıza değil.
    """
    tur = TurSonucu(
        tamamlandi=False,
        tur_suresi_s=3.2,
        basarisiz_tarama=_tarama(basarili=False, oturtma=None, hedefler=(), atlananlar=()),
    )
    ozet = ozet_modulu.ozetle(tur)

    assert not ozet.tamamlandi
    assert ozet.sebep == SEBEP_TESPIT_YOK
    assert ozet.bulunan_delik == 0
    assert ozet.ortalama_sapma_mm is None, "olculmemis ile sifir karismamali"


def test_kimlik_belirsizligi_ekrana_cikar() -> None:
    """Sapma ölçüsünde HİÇ görünmeyen, üretimde parçayı bozan hata.

    Kimlik belirsizse kol her turda komşu deliğe gidebilir ve tespit yine
    "yakın" çıkar. Operatör bunu görmezse fark etmesinin yolu yoktur.
    """
    ozet = ozet_modulu.ozetle(_tur(tarama=_tarama(oturtma=_oturtma(belirsiz=True))))
    assert ozet.kimlik_belirsiz


def test_eksik_ve_eslesmeyen_bildirilir() -> None:
    """Modelde olup bulunamayan delik ve modelde olmayan leke ayrı sayılır."""
    ozet = ozet_modulu.ozetle(
        _tur(
            tarama=_tarama(
                oturtma=_oturtma(
                    eksik_model_delikleri=("vida_5",),
                    eslesmeyen_tespitler=(_tespit(0.60, 0.05),),
                )
            )
        )
    )
    assert ozet.eksik_delikler == ("vida_5",)
    assert ozet.eslesmeyen_tespit == 1


# --- sınır: ekran gerçeğe-bağlı sayı göstermez ---------------------------


def test_ozet_gercek_konuma_bagimli_degil() -> None:
    """yetenek/ozet.py sim/sahne.py'yi ya da parça sahnesini TANIMAMALI.

    Toplam sapma (uç ↔ deliğin GERÇEK merkezi) yalnız simülasyonda bilinir.
    Ekran onu gösterirse gerçek hücrede yarısı boş kalır — orada
    `parca_sahnesi` None'dur (common/fabrika.py).

    Kaynak metni üzerinden bakılıyor çünkü kaçak bir bağımlılık simülasyonda
    hata VERMEZ: sahne mevcuttur, test yeşil kalır, gerçek hücrede çöker.
    """
    for yol in (_DEPO_KOKU / "yetenek" / "ozet.py", _DEPO_KOKU / "vision" / "cizim.py"):
        agac = ast.parse(yol.read_text(encoding="utf-8"))
        ice_aktarilan = set()
        for dugum in ast.walk(agac):
            if isinstance(dugum, ast.Import):
                ice_aktarilan.update(ad.name for ad in dugum.names)
            elif isinstance(dugum, ast.ImportFrom) and dugum.module:
                ice_aktarilan.add(dugum.module)

        kacaklar = {ad for ad in ice_aktarilan if ad.split(".")[0] == "sim"}
        assert not kacaklar, f"{yol.name} simulasyona bagimli: {sorted(kacaklar)}"


def test_ozette_toplam_sapma_alani_yok() -> None:
    """Özet nesnesinde gerçeğe karşı ölçülen bir alan bulunmamalı."""
    alanlar = set(ozet_modulu.OperatorOzeti.__dataclass_fields__)
    assert not {ad for ad in alanlar if "toplam" in ad or "gercek" in ad}


def test_cizim_katmani_yetenek_tanimaz() -> None:
    """vision/ katmanı yetenek/ katmanını içe aktarmamalı (PROJE.md §4).

    Katman yönü: yetenek → vision. Ters bağımlılık şemayı bozar ve dedektörü
    göreve bağımlı kılar.
    """
    agac = ast.parse((_DEPO_KOKU / "vision" / "cizim.py").read_text(encoding="utf-8"))
    for dugum in ast.walk(agac):
        modul = None
        if isinstance(dugum, ast.ImportFrom):
            modul = dugum.module
        elif isinstance(dugum, ast.Import):
            modul = dugum.names[0].name
        if modul:
            assert modul.split(".")[0] != "yetenek", f"vision/cizim.py yetenek'e bagimli: {modul}"


# --- çizim ---------------------------------------------------------------


@pytest.fixture(scope="module")
def cizim_cfg() -> dict:
    return ayarlar.al(ayarlar.yukle("cell.yaml"), "operator")


@pytest.fixture(scope="module")
def ic_parametreler():
    from driver.camera import IcParametreler

    return IcParametreler(
        fx=600.0, fy=600.0, cx=320.0, cy=240.0,
        genislik=640, yukseklik=480, distorsiyon=(0.0, 0.0, 0.0, 0.0, 0.0),
    )


def _bos_kare() -> np.ndarray:
    return np.zeros((480, 640, 3), dtype=np.uint8)


def test_cizim_kaynak_kareyi_bozmaz(cizim_cfg, ic_parametreler) -> None:
    """Aynı kare hem çizim hem ölçüm için kullanılabilmeli.

    Yerinde çizilseydi o kareyi sonradan işleyen bir dedektör kendi
    çizgilerimizi tespit ederdi.
    """
    kare = _bos_kare()
    kopya = kare.copy()

    cizim.isaretleri_ciz(
        kare,
        ic_parametreler,
        _poz(0.55, 0.0, 0.9),
        [cizim.Isaret((0.55, 0.0, 0.3), "vida_0", cizim.SINIF_HEDEF)],
        cizim_cfg,
    )
    assert np.array_equal(kare, kopya), "kaynak kare degistirildi"


def test_isaret_kareye_ciziliyor(cizim_cfg, ic_parametreler) -> None:
    kamera_pozu = Poz.rpy_den([0.55, 0.0, 0.9], [3.14159265, 0.0, 0.0])
    cizilmis = cizim.isaretleri_ciz(
        _bos_kare(),
        ic_parametreler,
        kamera_pozu,
        [cizim.Isaret((0.55, 0.0, 0.3), "vida_0", cizim.SINIF_HEDEF)],
        cizim_cfg,
    )
    assert cizilmis.any(), "hicbir sey cizilmedi"


def test_kadraj_disi_isaret_cokertmez(cizim_cfg, ic_parametreler) -> None:
    """Kol hareket hâlindeyken delik kadrajın dışında kalabilir — hata değil."""
    kamera_pozu = Poz.rpy_den([0.55, 0.0, 0.9], [3.14159265, 0.0, 0.0])
    cizilmis = cizim.isaretleri_ciz(
        _bos_kare(),
        ic_parametreler,
        kamera_pozu,
        [
            cizim.Isaret((0.55, 0.0, 5.0), "kamera_arkasi", cizim.SINIF_HEDEF),
            cizim.Isaret((0.55, 0.0, 0.3), "gorunur", cizim.SINIF_HEDEF),
        ],
        cizim_cfg,
    )
    assert cizilmis.shape == (480, 640, 3)


def test_bos_isaret_listesi_kareyi_bozmaz(cizim_cfg, ic_parametreler) -> None:
    kare = _bos_kare()
    cizilmis = cizim.isaretleri_ciz(kare, ic_parametreler, _poz(0.55, 0.0, 0.9), [], cizim_cfg)
    assert np.array_equal(cizilmis, kare)


def test_cakisan_etiketler_ayrisir(cizim_cfg, ic_parametreler) -> None:
    """REGRESYON: komşu iki deliğin etiketi neredeyse tamamen üst üste biniyordu.

    Delik aralığı 70 mm, ekranda ~90 piksel; etiket ~80 piksel. İkisi de
    okunmuyordu. Etiketler artık çakışınca aşağı kaydırılıyor — okunmayan bir
    etiket, olmayan etikettir.

    Ölçüt: iki etiketin çizildiği satırlar farklı olmalı, yani çizilmiş
    piksellerin kapladığı dikey aralık tek etiketinkinden belirgin geniş.
    """
    kamera_pozu = Poz.rpy_den([0.55, 0.0, 0.9], [3.14159265, 0.0, 0.0])

    def dikey_yayilim(isaretler) -> int:
        cizilmis = cizim.isaretleri_ciz(
            _bos_kare(), ic_parametreler, kamera_pozu, isaretler, cizim_cfg
        )
        satirlar = np.where(cizilmis.any(axis=(1, 2)))[0]
        return int(satirlar.max() - satirlar.min()) if satirlar.size else 0

    tek = dikey_yayilim([cizim.Isaret((0.55, 0.0, 0.3), "vida_1_0", cizim.SINIF_HEDEF)])
    cift = dikey_yayilim(
        [
            cizim.Isaret((0.55, 0.0, 0.3), "vida_1_0", cizim.SINIF_HEDEF),
            cizim.Isaret((0.5505, 0.0, 0.3), "vida_1_1", cizim.SINIF_HEDEF),
        ]
    )
    assert cift > tek, "cakisan etiketler ayrismadi"


def test_panel_satirlari_ciziliyor(cizim_cfg) -> None:
    panel = cizim.panel_ciz(
        480, [("bulunan delik", "6"), ("", ""), ("!kimlik belirsiz", "var")], cizim_cfg, "plaka"
    )
    assert panel.shape[0] == 480
    assert panel.shape[1] == int(ayarlar.al(cizim_cfg, "panel_genisligi_px"))
    assert panel.any()


def test_panel_tasan_satirlarda_cokmez(cizim_cfg) -> None:
    """Panel dolduğunda kalan satırlar sessizce düşer, çökmez."""
    panel = cizim.panel_ciz(120, [(f"satir_{i}", str(i)) for i in range(200)], cizim_cfg)
    assert panel.shape[0] == 120


# --- araç: uçtan uca (render eder, bir kez koşar) ------------------------


def test_panel_kaydet_calisan_bir_ekran_uretir(tmp_path) -> None:
    """`--kaydet` başsız ortamda ekranı diske yazar.

    Aracın tek uçtan uca testi. Pahalıdır (render) ama gerekli: yetenek ve
    çizim katmanları ayrı ayrı test edilse de aralarındaki köprü — tarama
    sonucunun işaretlere çevrilmesi, kameranın iç parametreleri, kare ile
    pozun aynı ana ait olması — yalnız burada koşuyor.

    Faz 11'de `app/ekran.py`'den `app/panel.py`'ye taşındı: ekran artık
    betik değil modül. `--kontrolsuz` veriliyor çünkü seans başı kontrolü
    config/calib/ altındaki KALİBRASYON DOSYALARINA bağlıdır; o dosyalar
    makineye özeldir ve depoda yoktur (.gitignore). Varlıklarına bağlı bir
    test temiz bir klonda başka sonuç verirdi.

    Ayrıca içe aktarma zincirini sınar. `app/ekran.py` bir zamanlar
    `app/operator.py` idi ve standart kütüphanenin `operator` modülünü
    gölgeleyip yorumlayıcıyı `argparse` yüklenirken çökertiyordu; böyle bir
    hata ancak aracı gerçekten çalıştıran bir test yakalar.
    """
    import cv2

    from app import panel as panel_araci

    yol = tmp_path / "ekran.png"
    cikis = panel_araci.main(["--tur", "1", "--kontrolsuz", "--kaydet", str(yol)])
    assert cikis == 0
    assert yol.is_file(), "ekran dosyasi yazilmadi"

    goruntu = cv2.imread(str(yol))
    assert goruntu is not None, "yazilan dosya okunamadi"

    hucre_cfg = ayarlar.yukle("cell.yaml")
    beklenen_genislik = (
        int(ayarlar.al(hucre_cfg, "kamera.cozunurluk.genislik"))
        + int(ayarlar.al(hucre_cfg, "operator.panel_genisligi_px"))
    )
    assert goruntu.shape[1] == beklenen_genislik, "goruntu + panel genisligi tutmuyor"
    # Panel satır sayısına göre BÜYÜYEBİLİR (vision/cizim.py); görüntü
    # yüksekliğinin altına ise asla inmez.
    assert goruntu.shape[0] >= int(ayarlar.al(hucre_cfg, "kamera.cozunurluk.yukseklik"))


def test_ekran_modulu_betik_degil() -> None:
    """app/ekran.py saf çizim modülüdür; akış app/panel.py'de (Faz 11).

    Ayrım geri alınırsa iki kapı olur ve operatör hangisini açacağını
    bilemez — §10'un kapattığı boşluk tam olarak buydu.
    """
    from app import ekran as ekran_modulu

    assert not hasattr(ekran_modulu, "main")
    kaynak = (_DEPO_KOKU / "app" / "ekran.py").read_text(encoding="utf-8")
    assert "import cv2" not in kaynak, "cizim modulu pencere acmamali"
    assert "__main__" not in kaynak


def test_panel_satirlari_ekran_modulunde_acik() -> None:
    """Panelin kullandığı üç fonksiyon açık adla durmalı."""
    from app import ekran as ekran_modulu

    for ad in ("ekrani_ciz", "panel_satirlari", "isaretler"):
        assert hasattr(ekran_modulu, ad), ad


# --- çokgen: plaka konturu (Faz 18 PR 4) ---------------------------------
#
# Plaka kadrajın ortasında, kameranın 0.6 m altındaki düzlemde duruyor —
# mevcut çizim testlerinin kullandığı geometrinin aynısı.

# `_poz` KİMLİK yönelimli, yani +Z'ye (yukarı) bakar ve aşağıdaki plaka
# kameranın arkasında kalır. Çizim testleri bu yüzden pozu açıkça kuruyor.
def _kamera_asagi() -> Poz:
    return Poz.rpy_den([0.55, 0.0, 0.9], [3.14159265, 0.0, 0.0])


_PLAKA_KOSELERI = (
    (0.49, -0.04, 0.3), (0.61, -0.04, 0.3),
    (0.61, 0.04, 0.3), (0.49, 0.04, 0.3),
)


def test_cokgen_kareye_ciziliyor(cizim_cfg, ic_parametreler) -> None:
    """Plaka konturu çizilmeli ve kaynak kareyi bozmamalı."""
    kare = _bos_kare()
    kopya = kare.copy()
    cokgen = cizim.Cokgen(_PLAKA_KOSELERI, "plaka", cizim.SINIF_PLAKA)

    cizilmis = cizim.isaretleri_ciz(
        kare, ic_parametreler, _kamera_asagi(), (), cizim_cfg,
        cokgenler=(cokgen,),
    )

    assert cizilmis.any(), "cokgen hic cizilmemis"
    assert np.array_equal(kare, kopya), "kaynak kare yerinde degistirilmis"


def test_cokgen_tek_kose_dusunce_HIC_cizilmiyor(cizim_cfg, ic_parametreler) -> None:
    """Bir köşesi kadraj dışına düşen çokgen TAMAMEN atlanmalı.

    İşaretlerde eksik nokta sessizce atlanır ve doğrudur: kaybolan işaret
    yalnız kendini kaybeder. Çokgende aynısı yanlış olurdu — üç köşeden
    kurulan bir dörtgen, plakanın gerçekte olmadığı bir biçimde durduğunu
    söyler. Eksik bilgiyi göstermemek, yanlış bilgi göstermekten iyidir.
    """
    kare = _bos_kare()
    # Son köşe kameranın ARKASINDA (kamera z = 0.9, bakış aşağı).
    eksik = cizim.Cokgen(
        _PLAKA_KOSELERI[:3] + ((0.49, 0.04, 5.0),),
        "plaka",
        cizim.SINIF_PLAKA,
    )

    cizilmis = cizim.isaretleri_ciz(
        kare, ic_parametreler, _kamera_asagi(), (), cizim_cfg,
        cokgenler=(eksik,),
    )

    assert not cizilmis.any(), "eksik kosesi olan cokgen yine de cizilmis"


def test_onizleme_siniflarinin_rengi_ayarda(cizim_cfg) -> None:
    """Yeni sınıf eklenip rengi unutulursa çizim çalışma anında patlar.

    `_renk` sınıf adını doğrudan ayar anahtarı yapıyor; sözleşme örtük ve
    bu test onu açık hâle getiriyor.
    """
    for sinif in (cizim.SINIF_PLAKA, cizim.SINIF_ADAY):
        renk = cizim._renk(cizim_cfg, sinif)
        assert len(renk) == 3
        assert all(0 <= bilesen <= 255 for bilesen in renk)


# --- çarpışma koruması: operatör onu GÖRÜYOR mu --------------------------
#
# 2026-10-20'ye kadar operatör ekranında "koruma" kelimesi HİÇ geçmiyordu:
# `app/panel.py`, `app/ekran.py`, `yetenek/ozet.py`, `app/seans.py`
# dördünde sıfır eşleşme. `carpisma:` bloğu silinmiş ya da adı yanlış
# yazılmış bir hücrede her hareket korumasız koşuyor ve panel BİREBİR aynı
# görünüyordu. Boşluk sunumda değil VERİ katmanındaydı: `OperatorOzeti`'nde
# koruma alanı yoktu.


class _SahteKoruma:
    """`Koruma` yerine geçen en küçük nesne — `ozet()` yalnız dört sayacı okur.

    Gerçek `Koruma` kurmak URDF, çarpışma modeli ve mobilya ister; ölçülen
    şey ise sayaçların özete DOĞRU taşınması.
    """

    def __init__(
        self,
        denetlenen: int = 40,
        reddedilen: int = 0,
        en_dar_m: float = 0.0085,
        cift: str = "uc_vs_plaka",
    ) -> None:
        self.denetlenen_hareket = denetlenen
        self.reddedilen_hareket = reddedilen
        self.gozlenen_en_dar_m = en_dar_m
        self.gozlenen_en_dar_cift = cift


def _ozet_koruma(**degisiklikler) -> ozet_modulu.OperatorOzeti:
    return ozet_modulu.ozetle(_tur(), koruma_modulu.ozet(_SahteKoruma(**degisiklikler)))


def _etiketler(satirlar) -> list[str]:
    return [etiket for etiket, _ in satirlar]


def test_koruma_kurulu_degilse_UYARI_satiri_cikiyor() -> None:
    """Korumasız hücre ekranda SESSİZ kalamaz.

    tests/test_koruma.py:226 kuralı yazıyor: "korumanın sessizce devre dışı
    kalması, olmamasından kötüdür." O kural bugüne kadar yalnız LOG için
    tutuluyordu; ekran hiçbir şey söylemiyordu.
    """
    ozet = ozet_modulu.ozetle(_tur(), koruma_modulu.ozet(None))
    satirlar = ekran_modulu.panel_satirlari(ozet, _tarama(), 1, 5)
    assert ("!carpisma korumasi", "KURULU DEGIL") in satirlar


def test_koruma_bildirilmediyse_hic_satir_cikmiyor() -> None:
    """`koruma=None` "bilmiyorum"dur, "kapalı" DEĞİL.

    Eski çağrı biçimi (`ozetle(tur)`) korumayı hiç bildirmiyor. Onu
    "KURULU DEGIL" diye basmak, ölçüm araçlarının ekranına yanlış alarm
    koymak olurdu.
    """
    ozet = ozet_modulu.ozetle(_tur())
    assert ozet.koruma is None
    etiketler = _etiketler(ekran_modulu.panel_satirlari(ozet, _tarama(), 1, 5))
    assert not [ad for ad in etiketler if "koruma" in ad]


def test_koruma_kuruluysa_seans_sayaci_ve_en_dar_bosluk() -> None:
    """Kurulu korumada denetlenen hareket ve en dar boşluk görünür.

    Etiket "seans" diyor çünkü sayaçlar tur başına SIFIRLANMIYOR
    (yetenek/koruma.py:126-129): pay seçilecek sayı seans boyunca görülen
    en dar boşluktur.
    """
    satirlar = ekran_modulu.panel_satirlari(_ozet_koruma(), _tarama(), 1, 5)
    assert ("koruma (seans)", "40 denetlendi") in satirlar
    assert ("  en dar bosluk", "8.5 mm · uc_vs_plaka") in satirlar


def test_koruma_reddettiyse_uyari_satiri() -> None:
    """Reddedilen hareket sıfırdan büyükse UYARI (başında '!')."""
    satirlar = ekran_modulu.panel_satirlari(_ozet_koruma(reddedilen=3), _tarama(), 1, 5)
    assert ("!koruma reddetti", "3") in satirlar


def test_koruma_reddetmediyse_satir_yok() -> None:
    """Sıfır redde satır ayırmak paneli gürültüye boğar."""
    etiketler = _etiketler(ekran_modulu.panel_satirlari(_ozet_koruma(), _tarama(), 1, 5))
    assert "!koruma reddetti" not in etiketler


def test_hic_olcum_yoksa_en_dar_bosluk_None() -> None:
    """Hiç hareket denetlenmediyse `math.inf` ekrana ÇIKMAZ.

    inf'i milimetreye çevirip basmak "sonsuz boşluk var" demek olurdu.
    """
    rapor = koruma_modulu.ozet(_SahteKoruma(denetlenen=0, en_dar_m=math.inf, cift=""))
    assert rapor.gozlenen_en_dar_mm is None
    etiketler = _etiketler(
        ekran_modulu.panel_satirlari(
            ozet_modulu.ozetle(_tur(), rapor), _tarama(), 1, 5
        )
    )
    assert "  en dar bosluk" not in etiketler


def test_koruma_ozeti_alanlari_log_satiriyla_AYNI() -> None:
    """`KorumaOzeti` ile `bosluk_raporu`nun logladığı alanlar aynı olmalı.

    Aynı sayı hem ekrana hem loga gidiyor. Ayrışırlarsa "dün gece neden
    reddetti" sorusunun iki ayrı cevabı olur ve hangisinin doğru olduğu
    bilinmez. `kurulu` hariç: o yalnız ekranın sorusu, log zaten
    `koruma is None` iken hiç satır basmıyor.
    """
    kaynak = (_DEPO_KOKU / "yetenek" / "koruma.py").read_text(encoding="utf-8")
    govde = kaynak.split("def bosluk_raporu")[1]
    log_alanlari = set(re.findall(r"(\w+)=rapor\.", govde))
    ozet_alanlari = set(koruma_modulu.KorumaOzeti.__dataclass_fields__) - {"kurulu"}
    assert log_alanlari == ozet_alanlari, (
        f"ekran ile log ayrismis: yalniz logda={sorted(log_alanlari - ozet_alanlari)} "
        f"yalniz ozette={sorted(ozet_alanlari - log_alanlari)}"
    )


# --- sebep histogramı ve bulunamayan deliklerin ADLARI -------------------
#
# `OperatorOzeti.sebepler` 2026-10-20'ye kadar HİÇ gösterilmiyordu (yalnız
# app/panel.py:599'da loglanıyordu); `eksik_delikler` ise yalnız SAYI olarak
# basılıyordu, adları düşürülüyordu. İkisinin verisi de özette hazır duruyordu.


def _cok_sebepli_ozet() -> ozet_modulu.OperatorOzeti:
    """Altı deliğin hepsi atlanmış/düşmüş en kötü durum."""
    tarama = _tarama(
        atlananlar=(
            Atlanan("vida_0", SEBEP_DOLU),
            Atlanan("vida_1", SEBEP_DOLU),
            Atlanan("vida_2", SEBEP_DOLU),
            Atlanan("pim_0", SEBEP_TIP_HEDEF_DEGIL),
            Atlanan("pim_1", SEBEP_TIP_HEDEF_DEGIL),
        ),
        oturtma=_oturtma(
            eksik_model_delikleri=("vida_4", "vida_5"),
            eslesmeyen_tespitler=(_tespit(0.70, 0.10),),
        ),
    )
    return ozet_modulu.ozetle(
        _tur(
            tamamlandi=False,
            tarama=tarama,
            dokunuslar=(_dokunus(basarili=False), _dokunus(basarili=False)),
        ),
        koruma_modulu.ozet(_SahteKoruma(reddedilen=2)),
    )


def test_sebep_histogrami_ekranda() -> None:
    """Atlanan ve başarısız inişleri birlikte sayan tek alan ekrana çıkıyor."""
    satirlar = ekran_modulu.panel_satirlari(_cok_sebepli_ozet(), _tarama(), 1, 5)
    assert ("sebepler", "") in satirlar
    assert (f"  {SEBEP_DOLU}", "3") in satirlar
    assert (f"  {SEBEP_TIP_HEDEF_DEGIL}", "2") in satirlar
    assert (f"  {SEBEP_IK_COZUMSUZ}", "2") in satirlar


def test_sebep_sirasi_BELIRLENIMCI() -> None:
    """Çok olan üstte, eşitlikte ada göre — aynı sahne aynı ekranı vermeli.

    `Counter.most_common()` eşit sayıları EKLEME sırasında bırakır ve o
    sıra tarama sonucunun geliş sırasına bağlıdır; aynı sahne iki koşuda
    iki farklı ekran üretebilirdi ve `--kaydet` görüntüleri sebepsiz
    oynardı.
    """
    from collections import Counter

    sira = ekran_modulu._sebep_sirasi(Counter({"bbb": 1, "aaa": 1, "zzz": 5}))
    assert sira == [("zzz", 5), ("aaa", 1), ("bbb", 1)]
    # Ters eklenmiş aynı histogram AYNI sırayı vermeli.
    assert sira == ekran_modulu._sebep_sirasi(Counter({"zzz": 5, "aaa": 1, "bbb": 1}))


def test_bulunamayan_deliklerin_ADLARI_basiliyor() -> None:
    """Sayı tek başına "hangi delik" sorusunu cevaplamıyordu."""
    satirlar = ekran_modulu.panel_satirlari(_cok_sebepli_ozet(), _tarama(), 1, 5)
    assert ("!bulunamayan delik", "2") in satirlar
    assert ("  vida_4", "") in satirlar
    assert ("  vida_5", "") in satirlar


def test_en_kotu_durumda_SATIR_GIZLENMIYOR(cizim_cfg, monkeypatch) -> None:
    """Satırlar arttı; panel `gereken_yukseklik` ile büyüdüğü sürece hiçbiri düşmemeli.

    `vision/cizim.py:277-290` panel dolunca "+N satir gizlendi" yazıyor ve
    gizlenecek İLK şey uyarılardır — onlar listenin sonunda duruyor. D2 ile
    satır sayısı arttığı için bu yol teste bağlanıyor.

    Ölçüm, çizilen metni OKUMADAN yapılıyor: `cv2.putText` çağrıları
    kaydediliyor ve içlerinde "gizlendi" geçmemesi sınanıyor.
    """
    satirlar = ekran_modulu.panel_satirlari(_cok_sebepli_ozet(), _tarama(), 1, 5)
    yazilanlar: list[str] = []
    asil = cizim.cv2.putText

    def _kaydeden(tuval, metin, *args, **kwargs):
        yazilanlar.append(metin)
        return asil(tuval, metin, *args, **kwargs)

    monkeypatch.setattr(cizim.cv2, "putText", _kaydeden)
    cizim.panel_ciz(
        cizim.gereken_yukseklik(satirlar, cizim_cfg), satirlar, cizim_cfg
    )
    assert not [m for m in yazilanlar if "gizlendi" in m], (
        f"panel satir gizledi: {[m for m in yazilanlar if 'gizlendi' in m]}"
    )
    # Negatif kontrol: panel KASITLI olarak kısılırsa uyarı ÇIKMALI --
    # yoksa test, gizlemenin hiç olmadığı bir dünyada da yeşil kalırdı.
    yazilanlar.clear()
    cizim.panel_ciz(120, satirlar, cizim_cfg)
    assert [m for m in yazilanlar if "gizlendi" in m], "gizleme uyarisi hic calismiyor"


# --- tanı: "kameranın gördüğü" çevrim ekranına geldi ---------------------
#
# PR 4 bu sayıları ÖĞRETME penceresine çıkarmıştı; çevrim ekranına hiç
# gelmiyorlardı çünkü yetenek/tarama.py sade `bul()` çağırıyordu ve `Tani`
# özete hiç ulaşmıyordu. Eleme sayaçları ise yalnız loga gidiyordu.


class _SahteEleme:
    def __init__(self, **sayaclar) -> None:
        varsayilan = {
            "kontur": 8,
            "alan_disi": 2,
            "kirpilan": 0,
            "merkez_yok": 0,
            "projeksiyon_hatasi": 0,
            "kabul": 6,
        }
        varsayilan.update(sayaclar)
        for ad, deger in varsayilan.items():
            setattr(self, ad, deger)


class _SahteTani:
    """`Tani` yerine geçen en küçük nesne — özet alanları ÖRDEK TİPİYLE okuyor."""

    def __init__(self, **degisiklikler) -> None:
        varsayilan = {
            "yuzey_parlakligi": 174.0,
            "doygunluk_orani": 0.012,
            "olcek_m": 0.000542,
            "delik_elemesi": _SahteEleme(),
        }
        varsayilan.update(degisiklikler)
        for ad, deger in varsayilan.items():
            setattr(self, ad, deger)


def test_tani_ozete_tasiniyor() -> None:
    """Ölçek METREDEN milimetreye çevriliyor, ham hâliyle değil."""
    ozet = ozet_modulu.ozetle(_tur(tarama=_tarama(tani=_SahteTani())))
    assert ozet.yuzey_parlakligi == 174.0
    assert ozet.doygunluk_orani == 0.012
    assert ozet.olcek_mm == 0.542


def test_tanisiz_tarama_ozeti_bozmuyor() -> None:
    """Tanı İSTEĞE BAĞLI; yokluğu olağan ve alanlar None kalıyor."""
    ozet = ozet_modulu.ozetle(_tur())
    assert ozet.yuzey_parlakligi is None
    assert ozet.olcek_mm is None
    assert ozet.delik_elemesi == ()


def test_tani_satirlari_ekranda() -> None:
    satirlar = ekran_modulu.panel_satirlari(
        ozet_modulu.ozetle(_tur(tarama=_tarama(tani=_SahteTani()))), _tarama(), 1, 5
    )
    assert ("kameranin gordugu", "") in satirlar
    assert ("  yuzey parlakligi", "174") in satirlar
    assert ("  doygunluk", "%1.2") in satirlar
    assert ("  olcek", "0.542 mm/piksel") in satirlar


def test_cv2_TURKCE_BASABILIYOR() -> None:
    """Depodaki "cv2 Türkçe basamaz" gerekçesi YANLIŞ — ölçüm burada duruyor.

    `arayuz/olcum_sureci.py` etiketleri "cv2.FONT_HERSHEY_* Türkçe karakter
    basamaz" diyerek ASCII tutuyordu. `opencv-python==5.0.0.93` ile
    (requirements.txt:8) bu DOĞRU DEĞİL: Türkçe harfler ASCII
    karşılıklarından FARKLI ve doğru glifler olarak çiziliyor.

    Eski OpenCV'lerde Hershey tabloları yalnız ASCII'ydi; gerekçe o günden
    kalmış. Test, sürüm yükseltmesi gerekçeyi yeniden doğru yaparsa HABER
    VERSİN diye duruyor — o gün etiket kararı yeniden düşünülmeli.
    """
    import cv2
    import numpy as np

    def _piksel(metin: str) -> int:
        tuval = np.zeros((40, 200, 3), np.uint8)
        cv2.putText(
            tuval, metin, (5, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1
        )
        return int((tuval > 0).sum())

    # Noktasız ı, noktalı i'den DAHA AZ piksel: nokta gerçekten çizilmiyor.
    assert _piksel("ı") < _piksel("i")
    # Şapkalı/çengelli harfler ASCII karşılığından daha ÇOK piksel.
    for turkce, ascii_karsiligi in (("ğ", "g"), ("ş", "s"), ("ö", "o"), ("ç", "c")):
        assert _piksel(turkce) > _piksel(ascii_karsiligi), turkce


def test_ekran_etiketleri_cv2nin_BASABILDIGI_karakterlerde() -> None:
    """Etiketler bugün ASCII + orta nokta; ikisi de ölçülerek basılabiliyor.

    Bu bir ASCII dayatması DEĞİL (yukarıdaki test cv2'nin Türkçe de
    basabildiğini gösteriyor); amacı, ekrana farkında olmadan basılamayan
    bir karakter girmesini engellemek. `·` ayraç olarak kasıtlı ve
    çiziliyor (boşlukla aynı tuvali vermiyor).
    """
    izinli_ascii_disi = {"·"}
    # Mümkün olan EN KALABALIK ekran: her blok açık olsun ki hiçbir etiket
    # sınanmadan kalmasın.
    kalabalik = ozet_modulu.ozetle(
        _tur(
            tamamlandi=False,
            tarama=_tarama(
                tani=_SahteTani(),
                oturtma=_oturtma(eksik_model_delikleri=("vida_5",)),
            ),
            dokunuslar=(_dokunus(basarili=False),),
        ),
        koruma_modulu.ozet(_SahteKoruma(reddedilen=2)),
    )
    for etiket, deger in ekran_modulu.panel_satirlari(kalabalik, _tarama(), 1, 5):
        for metin, nere in ((etiket, "etiket"), (deger, "deger")):
            kacaklar = {k for k in metin if not k.isascii()} - izinli_ascii_disi
            assert not kacaklar, f"beklenmedik karakter ({nere}): {sorted(kacaklar)}"


def test_eleme_hunisi_SIRASI_sabit() -> None:
    """Eleme bir histogram değil HUNİ: sıra kaynak sırası, sayıya göre değil.

    Sayıya göre dizmek huniyi okunmaz kılardı — kontur girer, kapılardan
    geçer, kabul çıkar.
    """
    ozet = ozet_modulu.ozetle(
        _tur(tarama=_tarama(tani=_SahteTani(delik_elemesi=_SahteEleme(kirpilan=3))))
    )
    assert ozet.delik_elemesi == (
        ("kontur", 8), ("alan_disi", 2), ("kirpilan", 3), ("kabul", 6),
    )


def test_hic_delik_aranmadiysa_eleme_satiri_yok() -> None:
    """Plaka bulunamadıysa delik hiç aranmaz; sıfır basmak "arandı" derdi."""
    ozet = ozet_modulu.ozetle(
        _tur(tarama=_tarama(tani=_SahteTani(delik_elemesi=None)))
    )
    assert ozet.delik_elemesi == ()
    etiketler = _etiketler(ekran_modulu.panel_satirlari(ozet, _tarama(), 1, 5))
    assert "delik elemesi" not in etiketler


def test_ozet_vision_katmanini_TANIMIYOR() -> None:
    """Tanı ördek tipiyle okunuyor; `yetenek/ozet.py` vision'ı import etmemeli.

    Katman yönü yetenek → vision (PROJE.md §4) ve tests/test_ekran.py'nin
    `test_cizim_katmani_yetenek_tanimaz` testi ters yönü yasaklıyor. Tanı
    için `isinstance` kullanmak `vision/tani.py`'yi buraya sokardı.
    """
    agac = ast.parse((_DEPO_KOKU / "yetenek" / "ozet.py").read_text(encoding="utf-8"))
    for dugum in ast.walk(agac):
        adlar = []
        if isinstance(dugum, ast.Import):
            adlar = [ad.name for ad in dugum.names]
        elif isinstance(dugum, ast.ImportFrom) and dugum.module:
            adlar = [dugum.module]
        for ad in adlar:
            assert ad.split(".")[0] != "vision", f"ozet.py vision'a bagimli: {ad}"
