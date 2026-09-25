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

import math

import pytest

from common import ayarlar, fabrika, parca_modeli
from driver.base import DurumKodu
from yetenek import tarama as tarama_yetenegi
from yetenek.dolasma import hedefleri_dolas
from yetenek.hucre import Hucre
from yetenek.sonuclar import SEBEP_TAMAM

# BU DOSYA AĞIR: PyBullet bağlantısı kuruyor ve/veya kare render ediyor
# (Faz 18 PR 6g). `pytest -m "not agir"` ile dışarıda bırakılabilir.
pytestmark = pytest.mark.agir




# §3'ün birincil ölçütünün regresyon sınırı. Sayı değişmedi (1.0 mm), yalnız
# YERİ değişti: kodda sabit durmak yerine config/regresyon.yaml'dan okunuyor
# (docs/CODING_RULES.md). Ölçüm günlüğü ve neden daraltılmadığı orada.
_UC_SAPMASI_ESIK_MM = float(
    ayarlar.al(ayarlar.yukle("regresyon.yaml"), "senaryo.azami_uc_sapmasi_mm")
)


@pytest.fixture(scope="module")
def senaryo_cfg() -> dict:
    return ayarlar.yukle("senaryo/delik_dolasma.yaml")


@pytest.fixture(scope="module")
def hucre_ve_sahne(senaryo_cfg: dict, robot_cfg, hucre_cfg):
    # Ayarlar tests/conftest.py'den (Faz 18 PR 6g).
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
        assert sapma_mm < _UC_SAPMASI_ESIK_MM, (
            f"{dokunus.model_adi}: sapma {sapma_mm:.3f} mm, "
            f"sinir {_UC_SAPMASI_ESIK_MM} mm"
        )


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


# --- çevrim süresi regresyon sınırı (§3, 2026-09-09) ---------------------
#
# §3'ün "çevrim süresi hedefi" alanı BOŞ ve öyle kalıyor: hedefi ilk gerçek
# işin şartnamesi belirleyecek ve öyle bir iş yok. Uydurulmuş bir hedef,
# tutulduğunda da tutulmadığında da hiçbir şey söylemez.
#
# Buradaki sınır başka bir iş yapıyor: BOZULMAYI yakalıyor. Doğrusal hızı
# düşüren ya da yola bir adım ekleyen bir değişiklik çevrimi uzatır ve bu
# bugüne kadar hiçbir yerde görünmüyordu.


def test_cevrim_suresi_siniri_ayarda_ve_okunuyor() -> None:
    """Sınır tarifte durmalı, kodda değil (docs/CODING_RULES.md)."""
    from app.senaryo import cevrim_suresi_asildi_mi

    tarif = ayarlar.yukle("senaryo/delik_dolasma.yaml")
    sinir = float(ayarlar.al(tarif, "senaryo.azami_delik_basina_sure_s"))
    assert sinir > 0

    assert cevrim_suresi_asildi_mi({"delik_basina_sure_s": sinir - 0.1}, tarif) is None
    assert cevrim_suresi_asildi_mi({"delik_basina_sure_s": sinir + 0.1}, tarif) == sinir


def test_sinirsiz_tarifte_kontrol_yok() -> None:
    """Sınır yazılmamış bir tarif eskisi gibi koşar — sessizce kırılmaz."""
    from app.senaryo import cevrim_suresi_asildi_mi

    assert cevrim_suresi_asildi_mi({"delik_basina_sure_s": 999.0}, {"senaryo": {}}) is None
    assert cevrim_suresi_asildi_mi({}, ayarlar.yukle("senaryo/delik_dolasma.yaml")) is None


def test_gercek_cevrim_suresi_sinirin_altinda() -> None:
    """TEK TUR koşar ve delik başına süreyi sınırla karşılaştırır.

    Bir tur yetiyor çünkü süre BELİRLENİMCİ: sürücünün zaman damgasından
    geliyor (adım sayısı x dt), duvar saatinden değil. İki ayrı koşu birebir
    aynı sayıyı veriyor, dolayısıyla CI yükü sonucu etkilemiyor. Maliyeti
    ~3 s ve karşılığında çevrim süresi KORUNAN bir sayıya dönüşüyor.

    Bu test kırmızıya döndüğünde sorulacak soru "sınırı yükseltelim mi"
    değil: ne yavaşladı ve neden.
    """
    from app import senaryo as senaryo_araci

    sinir = float(
        ayarlar.al(
            ayarlar.yukle("senaryo/delik_dolasma.yaml"),
            "senaryo.azami_delik_basina_sure_s",
        )
    )

    # main() sıfır dışında bir kod döndürüyorsa ölçütlerden biri tutmadı;
    # hangisinin tutmadığı `hedef_degerlendirmesi` olayında yazılı
    # (cevrim_suresi_siniri_s alanı doluysa süre aşılmış demektir).
    cikis = senaryo_araci.main(["--tur", "1"])
    assert cikis == 0, (
        f"senaryo tek turda olcutlerden birini tutturamadi "
        f"(cevrim suresi siniri {sinir} s/delik); "
        "sebebi hedef_degerlendirmesi olayinda"
    )
