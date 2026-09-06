"""Uçtan uca senaryo testleri — gerçek simülasyonda, kol fiilen hareket eder.

Pahalıdır (render + hareket), bu yüzden az sayıda tur koşar. Asıl ölçüm
app/senaryo.py'nin işidir. Buradaki sorular şunlar: kol gerçekten gidiyor mu,
DOĞRU deliklere mi gidiyor, ve bir tur bittiğinde sistem bilinen bir duruma
dönüyor mu.

En kritik test `test_pim_ve_dolu_delige_gidilmiyor`: sapma ölçüsünde ASLA
görünmeyecek bir hatayı yakalar. Kol yanlış deliğe milimetre hassasiyetle
giderse sapma mükemmel çıkar, üretimde parça bozulur.
"""

from __future__ import annotations

import copy
import math

import pytest

from common import ayarlar, fabrika, parca_modeli
from driver.base import DurumKodu
from yetenek import tarama as tarama_yetenegi
from yetenek.sonuclar import SEBEP_TAMAM
from yetenek.dolasma import hedefleri_dolas
from yetenek.hucre import Hucre


@pytest.fixture(scope="module")
def senaryo_cfg() -> dict:
    return ayarlar.yukle("senaryo/delik_dolasma.yaml")


@pytest.fixture(scope="module")
def hucre_ve_sahne(senaryo_cfg: dict):
    robot_cfg = ayarlar.yukle("robot.yaml")
    hucre_cfg = copy.deepcopy(ayarlar.yukle("cell.yaml"))
    hucre_cfg["simulasyon"]["gui"] = False
    hucre_cfg["simulasyon"]["gercek_zamanli"] = False
    vision_cfg = ayarlar.yukle("vision.yaml")
    parca_cfg = ayarlar.yukle(ayarlar.al(senaryo_cfg, "senaryo.parca"))

    kol = fabrika.robot_surucusu_yap(robot_cfg, hucre_cfg)
    kol.baglan()
    kamera = fabrika.kamera_yap(hucre_cfg, kol)
    kamera.baglan()
    parca_sahnesi = fabrika.parca_sahnesi_yap(hucre_cfg, kol)

    hucre = Hucre(
        kol=kol,
        kamera=kamera,
        dedektor=fabrika.dedektor_yap(vision_cfg, parca_cfg, hucre_cfg),
        model=parca_modeli.yukle(parca_cfg),
        robot_cfg=robot_cfg,
        hucre_cfg=hucre_cfg,
        vision_cfg=vision_cfg,
    )
    yield hucre, parca_sahnesi
    kamera.kes()
    kol.kes()


def _adim(senaryo_cfg: dict, yetenek_adi: str) -> dict:
    for adim in ayarlar.al(senaryo_cfg, "senaryo.adimlar"):
        if ayarlar.al(adim, "yetenek") == yetenek_adi:
            return adim
    raise AssertionError(f"tarifte {yetenek_adi} adimi yok")


@pytest.fixture(scope="module")
def tur(hucre_ve_sahne, senaryo_cfg: dict):
    """Bir tam tur koşar: parça yerleşir, taranır, hedefler dolaşılır."""
    hucre, parca_sahnesi = hucre_ve_sahne
    parca_sahnesi.yerlestir()

    tarama_sonucu = tarama_yetenegi.tara(hucre, _adim(senaryo_cfg, "tara"))
    assert tarama_sonucu.basarili, f"tarama basarisiz: {tarama_sonucu.sebep}"

    dolasma = hedefleri_dolas(
        hucre,
        tarama_sonucu.hedefler,
        ayarlar.al(_adim(senaryo_cfg, "hedefleri_dolas"), "her_hedefte"),
    )
    return hucre, parca_sahnesi, tarama_sonucu, dolasma


def test_kol_her_hedefe_fiilen_gidiyor(tur) -> None:
    _, _, tarama_sonucu, dolasma = tur

    assert len(dolasma.dokunuslar) == len(tarama_sonucu.hedefler)
    assert dolasma.basarisiz_sayisi == 0, f"basarisiz dokunus: {dolasma.sebep}"
    for dokunus in dolasma.dokunuslar:
        assert dokunus.basarili
        assert dokunus.uc_pozu_dunyada is not None


def test_pim_ve_dolu_delige_gidilmiyor(tur) -> None:
    """Sapma ölçüsünde görünmeyen hata: doğru yere değil, YANLIŞ deliğe gitmek.

    Uç konumları gerçek delik konumlarıyla karşılaştırılır; kol hangi deliğin
    üstünde durduysa o deliğin hedef olması gerekir.
    """
    _, parca_sahnesi, _, dolasma = tur
    gercekler = list(parca_sahnesi.delikler())
    hedef_disi = [d for d in gercekler if d.tip != "vida" or d.durum != "bos"]
    assert hedef_disi, "tarif dosyasinda hedef disi delik yok; test anlamsiz"

    for dokunus in dolasma.dokunuslar:
        uc_xy = dokunus.uc_pozu_dunyada.konum_m[:2]
        en_yakin = min(
            gercekler, key=lambda d: math.dist(d.merkez_pozu_dunyada.konum_m[:2], uc_xy)
        )
        assert en_yakin.tip == "vida", f"kol {en_yakin.tip} deligine indi: {en_yakin.ad}"
        assert en_yakin.durum == "bos", f"kol dolu delige indi: {en_yakin.ad}"
        assert en_yakin.ad == dokunus.model_adi, "kimlik ile fiili konum uyusmuyor"


def test_uc_delik_merkezinin_uzerinde_duruyor(tur) -> None:
    """§3'ün birincil ölçütü: uç indiğinde delik merkezinden sapma.

    Eşik ölçülerek konuldu. ÖLÇÜM 2026-09-05'te YENİ KOLLA TEKRARLANDI
    (app/senaryo.py --tur 20, 60 dokunuş, hepsi başarılı):

        toplam  ortalama 0.366 mm · medyan 0.356 · en kötü 0.506 · std 0.066
        ├─ hedef bileşeni (görüntü) ortalama 0.020 · en kötü 0.050 mm
        └─ kol bileşeni            ortalama 0.351 · en kötü 0.488 mm

    Eski sayı (0.058 / 0.118 mm) KUKA iiwa'ya ve tam boy plakaya aitti;
    taşınamazdı. Sapmayı artık kol domine ediyor, görüntü değil — küçük kolun
    servo takip hatası büyük kolunkinden büyük. §3'ün 3.0 mm'lik bütçesinde
    hâlâ rahat yer var.

    Sınır ölçülen en kötünün ~2 katıdır; görevi "kol iyi mi" demek değil,
    BOZULMAYI yakalamaktır (ör. yaw hizalaması kaybolursa hedefler hiç
    çözülemez, doğrusal hız eski değerine dönerse iniş yolu 16 mm sapar).
    """
    _, parca_sahnesi, _, dolasma = tur
    gercekler = {d.ad: d for d in parca_sahnesi.delikler()}

    for dokunus in dolasma.dokunuslar:
        gercek = gercekler[dokunus.model_adi]
        sapma_mm = (
            math.dist(
                dokunus.uc_pozu_dunyada.konum_m[:2],
                gercek.merkez_pozu_dunyada.konum_m[:2],
            )
            * 1000.0
        )
        assert sapma_mm < 1.0, f"{dokunus.model_adi}: sapma {sapma_mm:.3f} mm"


def test_uc_delik_agzinda_duruyor_icine_girmiyor(tur) -> None:
    """Uç delik ağzında durur (inis_derinligi_m = 0); plakanın içine girmez."""
    _, parca_sahnesi, _, dolasma = tur
    ust_yuzey_z = parca_sahnesi.ust_yuzey_yuksekligi_m()

    for dokunus in dolasma.dokunuslar:
        z = dokunus.uc_pozu_dunyada.konum_m[2]
        assert z == pytest.approx(ust_yuzey_z, abs=0.005), f"{dokunus.model_adi}: z={z:.5f}"


def test_tur_sonunda_baslangic_durusuna_donuluyor(tur) -> None:
    """Bilinen bir noktadan başlamak ters kinematiği belirlenimci kılar."""
    hucre, _, _, _ = tur

    assert tarama_yetenegi.baslangic_durusuna_don(hucre) == SEBEP_TAMAM
    durum = hucre.kol.durum_al()
    assert durum.durum is DurumKodu.HAZIR
    beklenen = ayarlar.al(hucre.robot_cfg, "robot.baslangic_eklem_acilari_rad")
    tolerans = float(ayarlar.al(hucre.robot_cfg, "hareket.eklem_tolerans_rad"))
    for anlik, hedef in zip(durum.eklem_acilari_rad, beklenen):
        assert abs(anlik - hedef) <= tolerans


def test_tarama_hedef_disi_delikleri_sebebiyle_atliyor(tur) -> None:
    _, _, tarama_sonucu, _ = tur
    sebepler = {atlanan.sebep for atlanan in tarama_sonucu.atlananlar}

    assert tarama_sonucu.atlananlar, "hicbir delik atlanmadi; test anlamsiz"
    assert "tip_hedef_degil" in sebepler
