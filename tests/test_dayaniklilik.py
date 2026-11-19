"""Bozunum fonksiyonları ve kopma ölçütü — RENDER YOK, saniyenin altında.

Asıl süpürme `app/dayaniklilik_olcum.py`'nin işi ve dakikalar sürüyor.
Burada sınanan şey ölçümün DOĞRU ÖLÇÜP ÖLÇMEDİĞİ: bozunum gerçekten
uygulanıyor mu, girdiyi bozuyor mu, kopma ölçütü hangi durumda ne diyor.

Ölçüm aracının kendisi yanlışsa ürettiği tablo yanlış olur ve o tablo
§3'e girip Faz 15'te karar dayanağı yapılacak.
"""

from __future__ import annotations

import ast
import pathlib

import numpy as np
import pytest

from app.dayaniklilik_olcum import SeviyeSonucu, kopma_mu
from common import ayarlar
from vision import bozunum

_KOK = pathlib.Path(__file__).resolve().parent.parent


@pytest.fixture(scope="module")
def vision_cfg() -> dict:
    return ayarlar.yukle("vision.yaml")


def _kare(deger: int = 128, boyut=(40, 60)) -> np.ndarray:
    return np.full((*boyut, 3), deger, dtype=np.uint8)


# --- bozunumlar gerçekten uygulanıyor mu ---------------------------------


def test_gradyan_bir_ucu_karartir_otekine_dokunmaz() -> None:
    bozuk = bozunum.parlaklik_gradyani(_kare(), 0.5)
    assert int(bozuk[0, 0, 0]) == 128, "sol kenar degismemeli"
    assert int(bozuk[0, -1, 0]) == pytest.approx(64, abs=1)


def test_gama_iki_yone_de_calisiyor() -> None:
    """>1 karartır, <1 aydınlatır, 1.0 hiçbir şey yapmaz."""
    temel = _kare()
    assert np.array_equal(bozunum.gama(temel, 1.0), temel)
    assert bozunum.gama(temel, 2.0).mean() < temel.mean()
    assert bozunum.gama(temel, 0.5).mean() > temel.mean()


def test_gama_sifir_reddediliyor() -> None:
    with pytest.raises(ValueError):
        bozunum.gama(_kare(), 0.0)


def test_parlama_en_cok_merkezi_aydinlatir() -> None:
    bozuk = bozunum.parlama(_kare(100), 100.0)
    yukseklik, genislik = bozuk.shape[:2]
    assert int(bozuk[yukseklik // 2, genislik // 2, 0]) > int(bozuk[0, 0, 0])


def test_gurultu_ayni_tohumda_ayni_sonucu_verir() -> None:
    """Tekrarlanabilirlik ŞART: rastgele tohum kopma noktasını koşudan
    koşuya oynatır ve sayı karşılaştırılamaz hâle gelir."""
    ilk = bozunum.gauss_gurultusu(_kare(), 20.0)
    ikinci = bozunum.gauss_gurultusu(_kare(), 20.0)
    assert np.array_equal(ilk, ikinci)
    assert ilk.std() > _kare().std()


def test_ortusme_kareyi_karartiyor() -> None:
    bozuk = bozunum.ortusme(_kare(), 0.5)
    assert int(bozuk.min()) == 0
    kenar = round(min(_kare().shape[:2]) * 0.5)
    assert int((bozuk[:, :, 0] == 0).sum()) == kenar * kenar


def test_sifir_siddette_ortusme_yok() -> None:
    assert np.array_equal(bozunum.ortusme(_kare(), 0.0), _kare())


@pytest.mark.parametrize("ad", bozunum.GORUNTU_BOZUNUMLARI)
def test_bozunum_girdiyi_DEGISTIRMIYOR(ad: str) -> None:
    """Yerinde değiştirseydi bozunumlar birikir ve süpürme anlamını yitirirdi.

    Aynı kare bir şiddette bozulup sonraki şiddette yeniden kullanılıyor;
    girdi kirlenirse "0.4'te koptu" aslında "0.2+0.4 birlikte koptu" olurdu.
    """
    temel = _kare()
    kopya = temel.copy()
    siddet = 1.5 if "gama" in ad else 0.5
    bozunum.uygula(temel, ad, siddet)
    assert np.array_equal(temel, kopya)


def test_kadraj_kaymasi_goruntu_bozunumu_DEGIL() -> None:
    """Kadraj kayması piksellere uygulanmaz; parça dünyada kaydırılır.

    Görüntüyü ötelemek, boşalan yere olmayan bir içerik uydurmak olurdu.
    """
    assert bozunum.KADRAJ_KAYMASI not in bozunum.GORUNTU_BOZUNUMLARI
    with pytest.raises(ValueError):
        bozunum.uygula(_kare(), bozunum.KADRAJ_KAYMASI, 0.05)


# --- kopma ölçütü ---------------------------------------------------------


def _seviye(**alanlar) -> SeviyeSonucu:
    seviye = SeviyeSonucu(siddet=alanlar.pop("siddet", 1.0))
    seviye.gercek_delik = alanlar.pop("gercek_delik", 6)
    seviye.kacirilan = alanlar.pop("kacirilan", 0)
    seviye.yanlis_tespit = alanlar.pop("yanlis_tespit", 0)
    seviye.sapmalar_mm = alanlar.pop("sapmalar_mm", [0.05])
    assert not alanlar
    return seviye


def test_temiz_seviye_kopma_degil() -> None:
    assert kopma_mu(_seviye(), 0, 0, 1.0, 1.5) == ""


def test_kacirilan_delik_kopmadir() -> None:
    """Kaçırılan delik sapma ölçüsünde HİÇ görünmez: kol o deliğe hiç
    gitmez ve geri kalan tespitler pırıl pırıl çıkar."""
    assert "kacirilan" in kopma_mu(_seviye(kacirilan=1), 0, 0, 1.0, 1.5)


def test_gorunmezlik_beklenen_bozunumda_kayip_kopma_degil() -> None:
    """Örtülen delik gerçekten görünmüyor; bulmadı diye dedektör kopmadı.

    O iki bozunumda sorulan soru başka: görünmeye devam eden delikler hâlâ
    doğru okunuyor mu, ve olmayan delik uyduruluyor mu.
    """
    seviye = _seviye(kacirilan=3)
    assert kopma_mu(seviye, 0, 0, 1.0, 1.5, gorunmezlik_bekleniyor=True) == ""
    yanlisli = _seviye(kacirilan=3, yanlis_tespit=1)
    assert "yanlis_tespit" in kopma_mu(
        yanlisli, 0, 0, 1.0, 1.5, gorunmezlik_bekleniyor=True
    )


def test_sapma_hedefi_asinca_kopma() -> None:
    seviye = _seviye(sapmalar_mm=[0.1, 2.0])
    assert "ortalama_sapma" in kopma_mu(seviye, 0, 0, 1.0, 1.5)
    # Ortalama eşiğin ALTINDA (0.85 < 1.0) ama en kötü üstünde (1.6 > 1.5):
    # iki ölçüt ayrı ayrı bakılmazsa böyle bir kopma gözden kaçar.
    seviye = _seviye(sapmalar_mm=[0.1, 1.6])
    assert seviye.ortalama_sapma_mm < 1.0, "test kurgusu bozuk"
    assert "en_kotu_sapma" in kopma_mu(seviye, 0, 0, 1.0, 1.5)


# --- ayar ile kod aynı şeyi mi söylüyor ----------------------------------


def test_ayardaki_her_bozunum_uygulanabiliyor(vision_cfg: dict) -> None:
    """Süpürme listesindeki her ad ya görüntü bozunumudur ya kadraj kayması.

    Yazım hatası aracı ancak koşarken düşürürdü ve süpürme dakikalar sürüyor.
    """
    bilinen = set(bozunum.GORUNTU_BOZUNUMLARI) | {bozunum.KADRAJ_KAYMASI}
    adlar = set(ayarlar.al(vision_cfg, "dayaniklilik.bozunumlar"))
    assert adlar == bilinen, f"ayar ile kod ayrisiyor: {adlar ^ bilinen}"

    for ad in adlar:
        siddetler = ayarlar.al(vision_cfg, f"dayaniklilik.bozunumlar.{ad}")
        assert len(siddetler) >= 2, f"{ad}: supurme icin en az iki seviye lazim"

    beklenen = set(ayarlar.al(vision_cfg, "dayaniklilik.gorunmezlik_bekleniyor"))
    assert beklenen <= adlar, "gorunmezlik listesi tanimsiz bozunum iceriyor"


def test_bozunum_uretim_yolunda_KOSMUYOR() -> None:
    """`vision/bozunum.py`'yi yalnız ölçüm aracı import etmeli.

    Modülün docstring'i "üretim yolunda koşmaz" diyor; iddia testle
    bağlanmazsa bir gün biri onu dedektöre sokar ve sentetik bozunum
    sessizce üretim karesine uygulanır.
    """
    izinli = {"app/dayaniklilik_olcum.py", "tests/test_dayaniklilik.py"}
    kacaklar = []
    for klasor in ("app", "arayuz", "common", "driver", "kinematics", "sim",
                   "vision", "yetenek", "tests"):
        for kaynak in sorted((_KOK / klasor).rglob("*.py")):
            bagil = kaynak.relative_to(_KOK).as_posix()
            if bagil in izinli:
                continue
            agac = ast.parse(kaynak.read_text(encoding="utf-8"))
            for dugum in ast.walk(agac):
                if isinstance(dugum, ast.ImportFrom) and dugum.module and (
                    "bozunum" in dugum.module
                ):
                    kacaklar.append(bagil)
                elif isinstance(dugum, ast.Import) and any(
                    "bozunum" in ad.name for ad in dugum.names
                ):
                    kacaklar.append(bagil)
    assert not kacaklar, f"bozunum uretim koduna sizmis: {sorted(set(kacaklar))}"


# --- Faz 20: gerçek kamera kusurları (bulanıklık, JPEG, mercek bükülmesi) ---


def test_bulaniklik_siddet_sifirken_kareyi_degistirmez() -> None:
    # Düz renkli kare bulanıklıktan etkilenmez; dokulu kare gerekir.
    temel = np.random.default_rng(2).integers(0, 255, size=(48, 48, 3), dtype=np.uint8)
    assert np.array_equal(bozunum.bulaniklik(temel, 0.0), temel)
    assert not np.array_equal(bozunum.bulaniklik(temel, 2.0), temel)


def test_jpeg_sikistirma_siddet_sifirken_degismez_ve_kaybi_artar() -> None:
    temel = np.random.default_rng(1).integers(0, 255, size=(64, 64, 3), dtype=np.uint8)
    assert np.array_equal(bozunum.jpeg_sikistirma(temel, 0.0), temel)
    hafif = np.abs(bozunum.jpeg_sikistirma(temel, 20.0).astype(int) - temel).mean()
    agir = np.abs(bozunum.jpeg_sikistirma(temel, 90.0).astype(int) - temel).mean()
    assert 0.0 < hafif < agir


def test_mercek_bukulmesi_ayni_k1_ile_geri_alinabilir() -> None:
    """Bükülmüş görüntüdeki bir nokta, OpenCV'nin ileri modeliyle tam
    hesaplanan yere düşmeli: bozunum ile dedektörün projeksiyon modeli
    aynı matematiği kullanıyor."""
    import cv2

    from driver.camera import IcParametreler

    ic = IcParametreler(fx=300.0, fy=300.0, cx=160.0, cy=120.0,
                        genislik=320, yukseklik=240, distorsiyon=(0.0,) * 5)
    ideal = np.zeros((240, 320, 3), dtype=np.uint8)
    ideal[40:44, 280:284] = 255  # sağ üst köşeye yakın küçük parlak nokta
    siddet = 0.2
    bozuk = bozunum.mercek_bukulmesi(ideal, siddet, ic)

    # Beklenen yer: idealdeki noktanın OpenCV ileri modeliyle bükülmüş hâli.
    nokta = np.array([[[282.0, 42.0]]], dtype=np.float64)
    normal = cv2.undistortPoints(nokta, ic.matris(), None)
    x, y = normal[0, 0]
    r2 = x * x + y * y
    k1 = -siddet
    beklenen_u = ic.fx * x * (1 + k1 * r2) + ic.cx
    beklenen_v = ic.fy * y * (1 + k1 * r2) + ic.cy
    ys, xs = np.nonzero(bozuk[..., 0] > 128)
    assert abs(xs.mean() - beklenen_u) < 1.0
    assert abs(ys.mean() - beklenen_v) < 1.0


def test_mercek_bukulmesi_siddet_sifirken_degismez() -> None:
    temel = _kare()
    assert np.array_equal(bozunum.mercek_bukulmesi(temel, 0.0), temel)
