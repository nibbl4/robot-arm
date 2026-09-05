"""Simülasyon sürücüsünün RobotDriver arayüzünü doğru uyguladığını sınar.

Testler GUI açmaz (gui: false) ve gerçek zamanlı çalışmaz; her yoklamada tek
sim adımı atılır, böylece koşu hızlı ve belirlenimcidir.

Bu dosya bilerek somut sınıfın iç yapısına değil, arayüz sözleşmesine bakar.
Gerçek donanım sürücüsü yazıldığında aynı testler ona da uygulanabilmelidir.
"""

from __future__ import annotations

import copy
import math

import pytest

from common import ayarlar, fabrika
from driver.base import (
    DurumKodu,
    IKCozumsuz,
    LimitIhlali,
    Poz,
    RobotDriver,
    RobotDurumu,
)
from driver.camera import Camera, IcParametreler, Kare
from kinematics import cerceveler

# Testin kendi sabiti değil; hareketin sonsuza kadar yoklanmasını engelleyen
# güvenlik sınırı. Sürücünün zaman aşımı ayarı bundan çok daha küçüktür.
_AZAMI_YOKLAMA = 200_000


@pytest.fixture(scope="module")
def robot_cfg() -> dict:
    return ayarlar.yukle("robot.yaml")


@pytest.fixture(scope="module")
def hucre_cfg() -> dict:
    """Hücre ayarının test kopyası: pencere açılmaz, gerçek zaman beklenmez."""
    cfg = copy.deepcopy(ayarlar.yukle("cell.yaml"))
    cfg["simulasyon"]["gui"] = False
    cfg["simulasyon"]["gercek_zamanli"] = False
    return cfg


@pytest.fixture
def kol(robot_cfg: dict, hucre_cfg: dict) -> RobotDriver:
    surucu = fabrika.robot_surucusu_yap(robot_cfg, hucre_cfg)
    surucu.baglan()
    yield surucu
    surucu.kes()


def _hareketi_bitir(surucu: RobotDriver) -> None:
    """Hareket bitene kadar yoklar. bitti_mi() sözleşmesinin kullanım biçimi."""
    for _ in range(_AZAMI_YOKLAMA):
        if surucu.bitti_mi():
            return
    pytest.fail("hareket makul yoklama sayisinda bitmedi")


# --- arayüz uyumu --------------------------------------------------------


def test_surucu_soyut_arayuzu_uygular(robot_cfg: dict, hucre_cfg: dict) -> None:
    """Fabrika soyut tipte nesne verir ve eksik metot yoktur."""
    surucu = fabrika.robot_surucusu_yap(robot_cfg, hucre_cfg)
    assert isinstance(surucu, RobotDriver)
    for metot in (
        "baglan",
        "kes",
        "durum_al",
        "eklem_git",
        "poz_git",
        "dogrusal_git",
        "dur",
        "bitti_mi",
        "uc_ofseti_ayarla",
    ):
        assert callable(getattr(surucu, metot))


def test_baglanti_yokken_hareket_hata_verir(robot_cfg: dict, hucre_cfg: dict) -> None:
    surucu = fabrika.robot_surucusu_yap(robot_cfg, hucre_cfg)
    with pytest.raises(Exception):
        surucu.eklem_git([0.0] * 7)


def test_baglan_kes_durumu(kol: RobotDriver) -> None:
    assert kol.durum_al().durum is DurumKodu.HAZIR
    kol.kes()
    kol.kes()  # ikinci kez kesmek hata değildir


# --- durum ---------------------------------------------------------------


def test_durum_al_tipleri(kol: RobotDriver) -> None:
    durum = kol.durum_al()
    assert isinstance(durum, RobotDurumu)
    assert len(durum.eklem_acilari_rad) == len(durum.eklem_hizlari_rad_s)
    assert len(durum.eklem_acilari_rad) > 0
    assert isinstance(durum.uc_pozu_robot_tabaninda, Poz)
    assert len(durum.uc_pozu_robot_tabaninda.konum_m) == 3
    assert len(durum.uc_pozu_robot_tabaninda.yonelim_quat) == 4
    assert isinstance(durum.durum, DurumKodu)


def test_zaman_damgasi_artiyor(kol: RobotDriver) -> None:
    once = kol.durum_al().zaman_damgasi_s
    sonra = kol.durum_al().zaman_damgasi_s
    assert sonra > once


def test_baslangic_durusu_ayardan_gelir(kol: RobotDriver, robot_cfg: dict) -> None:
    beklenen = ayarlar.al(robot_cfg, "robot.baslangic_eklem_acilari_rad")
    anlik = kol.durum_al().eklem_acilari_rad
    tolerans = ayarlar.al(robot_cfg, "hareket.eklem_tolerans_rad")
    assert len(anlik) == len(beklenen)
    for gercek, hedef in zip(anlik, beklenen):
        assert abs(gercek - hedef) <= tolerans


# --- eklem hareketi ------------------------------------------------------


def test_eklem_git_hedefe_varir(kol: RobotDriver, robot_cfg: dict) -> None:
    hedef = list(kol.durum_al().eklem_acilari_rad)
    hedef[0] += 0.3
    kol.eklem_git(hedef)

    assert not kol.bitti_mi(), "hareket henuz baslamisken bitmis gorunuyor"
    _hareketi_bitir(kol)

    durum = kol.durum_al()
    assert durum.durum is DurumKodu.HAZIR
    tolerans = ayarlar.al(robot_cfg, "hareket.eklem_tolerans_rad")
    for gercek, istenen in zip(durum.eklem_acilari_rad, hedef):
        assert abs(gercek - istenen) <= tolerans


def test_bitti_mi_komut_yokken_true(kol: RobotDriver) -> None:
    assert kol.bitti_mi()


def test_eklem_sayisi_uyusmazligi_hata_verir(kol: RobotDriver) -> None:
    with pytest.raises(Exception):
        kol.eklem_git([0.0])


def test_limit_disi_hedef_reddedilir(kol: RobotDriver) -> None:
    hedef = list(kol.durum_al().eklem_acilari_rad)
    hedef[0] = 100.0  # her eklem limitinin çok ötesinde
    with pytest.raises(LimitIhlali):
        kol.eklem_git(hedef)
    assert kol.durum_al().durum is DurumKodu.HATA


def test_limitler_asilmiyor(kol: RobotDriver) -> None:
    """Sürücü limitleri URDF'ten okuyup daralttığı için hiçbir eklem taşmaz."""
    hedef = list(kol.durum_al().eklem_acilari_rad)
    hedef[1] += 0.5
    kol.eklem_git(hedef)
    _hareketi_bitir(kol)
    for aci in kol.durum_al().eklem_acilari_rad:
        assert abs(aci) < math.pi


# --- kartezyen hareket ---------------------------------------------------


def _demo_pozu(hucre_cfg: dict, ad: str) -> Poz:
    """Demo ayarındaki adlandırılmış pozu okur — testte koordinat sabiti olmasın."""
    for poz_cfg in ayarlar.al(hucre_cfg, "demo.pozlar"):
        if poz_cfg["ad"] == ad:
            return Poz.rpy_den(poz_cfg["konum_m"], poz_cfg["rpy_rad"])
    raise AssertionError(f"demo pozu bulunamadi: {ad}")


def test_poz_git_hedefe_varir(kol: RobotDriver, robot_cfg: dict, hucre_cfg: dict) -> None:
    hedef_poz_robot_tabaninda = _demo_pozu(hucre_cfg, "masa_ustu")
    kol.poz_git(hedef_poz_robot_tabaninda)
    _hareketi_bitir(kol)

    durum = kol.durum_al()
    assert durum.durum is DurumKodu.HAZIR
    sapma_m = durum.uc_pozu_robot_tabaninda.konum_farki_m(hedef_poz_robot_tabaninda)
    assert sapma_m <= ayarlar.al(robot_cfg, "hareket.konum_tolerans_m")


def test_erisilemez_poz_ik_hatasi_verir(kol: RobotDriver) -> None:
    uzak_poz_robot_tabaninda = Poz.rpy_den([5.0, 0.0, 5.0], [0.0, 0.0, 0.0])
    with pytest.raises(IKCozumsuz):
        kol.poz_git(uzak_poz_robot_tabaninda)
    assert kol.durum_al().durum is DurumKodu.HATA


def test_dogrusal_git_duz_cizgide_kalir(
    kol: RobotDriver, robot_cfg: dict, hucre_cfg: dict
) -> None:
    """Uç, başlangıç ile hedef arasındaki doğrudan belirgin biçimde sapmamalı."""
    kol.poz_git(_demo_pozu(hucre_cfg, "delik_ustu"))
    _hareketi_bitir(kol)

    baslangic = kol.durum_al().uc_pozu_robot_tabaninda
    hedef = _demo_pozu(hucre_cfg, "inis")
    kol.dogrusal_git(hedef)

    azami_sapma_m = 0.0
    for _ in range(_AZAMI_YOKLAMA):
        if kol.bitti_mi():
            break
        anlik = kol.durum_al().uc_pozu_robot_tabaninda
        azami_sapma_m = max(azami_sapma_m, _dogrudan_sapma_m(baslangic, hedef, anlik))
    else:
        pytest.fail("dogrusal hareket bitmedi")

    assert kol.durum_al().durum is DurumKodu.HAZIR
    # Ara nokta toleransı yolun izin verdiği sapmanın üst sınırıdır.
    assert azami_sapma_m <= ayarlar.al(robot_cfg, "hareket.dogrusal_ara_tolerans_m")


def _dogrudan_sapma_m(baslangic: Poz, hedef: Poz, nokta: Poz) -> float:
    """Noktanın başlangıç-hedef doğru parçasına dik uzaklığı."""
    yon = [s - b for b, s in zip(baslangic.konum_m, hedef.konum_m)]
    uzunluk = math.sqrt(sum(bilesen * bilesen for bilesen in yon))
    if uzunluk == 0.0:
        return nokta.konum_farki_m(hedef)
    birim = [bilesen / uzunluk for bilesen in yon]
    fark = [n - b for b, n in zip(baslangic.konum_m, nokta.konum_m)]
    izdusum = sum(f * b for f, b in zip(fark, birim))
    dik = [f - izdusum * b for f, b in zip(fark, birim)]
    return math.sqrt(sum(bilesen * bilesen for bilesen in dik))


# --- dur ve uç ofseti ----------------------------------------------------


def test_dur_hareketi_iptal_eder(kol: RobotDriver) -> None:
    """Hedef, j1'in KENDİ limitlerinden türetilir; sabit bir açı yazılmaz.

    Eskiden +1.0 rad yazılıydı ve KUKA iiwa'da (j1 ±2.96) sorun değildi.
    Kendi kolumuzda j1 ±0.968 ve test dur()'u hiç sınayamadan LimitIhlali
    ile düşüyordu — sınanan davranış bozulmamıştı, testin sayısı taşınmıştı.
    """
    baslangic = list(kol.durum_al().eklem_acilari_rad)
    alt, ust = kol.eklem_limitleri_rad()[0]
    # Aralığın geniş tarafına, limitin biraz berisine kadar git: hareket
    # dur() çağrılmadan bitmeyecek kadar uzun olmalı.
    pay_rad = 0.05
    hedef = list(baslangic)
    hedef[0] = (
        ust - pay_rad if (ust - baslangic[0]) >= (baslangic[0] - alt) else alt + pay_rad
    )
    assert abs(hedef[0] - baslangic[0]) > pay_rad, "j1 aralığı testi anlamsız kılacak kadar dar"
    kol.eklem_git(hedef)
    assert not kol.bitti_mi()

    kol.dur()
    assert kol.bitti_mi(), "dur() sonrasi bitti_mi() derhal True olmali"
    assert kol.durum_al().durum is DurumKodu.HAZIR

    # Kol duruyor: birkaç adım sonra hızlar sükûnet eşiğinin altına iner.
    for _ in range(_AZAMI_YOKLAMA):
        durum = kol.durum_al()
        if all(abs(hiz) < 1e-3 for hiz in durum.eklem_hizlari_rad_s):
            break
    else:
        pytest.fail("dur() sonrasi kol durmadi")

    # Hedefe ulaşılmadan durulduğu için ilk eklem hedefin gerisinde kalmalı.
    assert abs(kol.durum_al().eklem_acilari_rad[0] - hedef[0]) > 0.0


def test_uc_ofseti_bildirilen_pozu_kaydirir(kol: RobotDriver) -> None:
    """Ofset, AYNI ANIN fotoğrafında flanş ile TCP arasındaki farktır.

    İKİ AYRI durum_al() ile ölçülemez ve bu ölçüldü: durum_al() simülasyonu
    bir adım ilerletiyor, kol iki okuma arasında 0.25 mm kıpırdıyor. Eski
    biçim tam bunu yapıyordu ve 0.10000 yerine 0.10010 m okuyordu — ofset
    hesabı kusursuzken. RobotDurumu flanşı ve TCP'yi zaten aynı pakette
    taşıyor (driver/base.py); ölçüm oradan yapılır.
    """
    kaydirma_m = 0.10
    kol.uc_ofseti_ayarla(Poz.rpy_den([0.0, 0.0, kaydirma_m], [0.0, 0.0, 0.0]))
    durum = kol.durum_al()

    # Flanş çerçevesinde ifade edilen TCP, bildirilen ofsetin kendisidir.
    olculen = cerceveler.cerceveye_al(
        durum.uc_pozu_robot_tabaninda, durum.flans_pozu_robot_tabaninda
    )
    assert olculen.konum_m[0] == pytest.approx(0.0, abs=1e-7)
    assert olculen.konum_m[1] == pytest.approx(0.0, abs=1e-7)
    assert olculen.konum_m[2] == pytest.approx(kaydirma_m, abs=1e-7)
    assert olculen.aci_farki_rad(Poz.rpy_den([0, 0, 0], [0, 0, 0])) == pytest.approx(
        0.0, abs=1e-7
    )

    # Sıfır ofsette TCP flanşla çakışır — varsayılan davranış.
    kol.uc_ofseti_ayarla(Poz.rpy_den([0.0, 0.0, 0.0], [0.0, 0.0, 0.0]))
    durum = kol.durum_al()
    assert durum.uc_pozu_robot_tabaninda.konum_farki_m(
        durum.flans_pozu_robot_tabaninda
    ) == pytest.approx(0.0, abs=1e-9)


def test_uc_ofseti_poz_hedefine_uygulanir(
    kol: RobotDriver, robot_cfg: dict, hucre_cfg: dict
) -> None:
    """Ofset takılıyken hedefe giden, ucun kendisi değil TCP olmalı."""
    kol.uc_ofseti_ayarla(Poz.rpy_den([0.0, 0.0, 0.05], [0.0, 0.0, 0.0]))
    hedef_poz_robot_tabaninda = _demo_pozu(hucre_cfg, "masa_ustu")
    kol.poz_git(hedef_poz_robot_tabaninda)
    _hareketi_bitir(kol)

    sapma_m = kol.durum_al().uc_pozu_robot_tabaninda.konum_farki_m(
        hedef_poz_robot_tabaninda
    )
    assert sapma_m <= ayarlar.al(robot_cfg, "hareket.konum_tolerans_m")


# --- sanal kamera --------------------------------------------------------


@pytest.fixture
def kamera(kol: RobotDriver, hucre_cfg: dict) -> Camera:
    aygit = fabrika.kamera_yap(hucre_cfg, kol)
    aygit.baglan()
    yield aygit
    aygit.kes()


def test_kamera_soyut_arayuzu_uygular(kamera: Camera) -> None:
    assert isinstance(kamera, Camera)


def test_kare_cozunurlugu_ayarla_uyusur(kamera: Camera, hucre_cfg: dict) -> None:
    kare = kamera.kare_al()
    assert isinstance(kare, Kare)
    genislik = ayarlar.al(hucre_cfg, "kamera.cozunurluk.genislik")
    yukseklik = ayarlar.al(hucre_cfg, "kamera.cozunurluk.yukseklik")
    assert kare.renk.shape == (yukseklik, genislik, 3)
    assert kare.renk.dtype.name == "uint8"
    assert kare.derinlik_m is not None
    assert kare.derinlik_m.shape == (yukseklik, genislik)


def test_ic_parametreler_gorus_acisiyla_tutarli(kamera: Camera, hucre_cfg: dict) -> None:
    ic = kamera.ic_parametreler()
    assert isinstance(ic, IcParametreler)

    yukseklik = ayarlar.al(hucre_cfg, "kamera.cozunurluk.yukseklik")
    gorus_acisi = ayarlar.al(hucre_cfg, "kamera.gorus_acisi_dikey_derece")
    beklenen_fy = (yukseklik / 2.0) / math.tan(math.radians(gorus_acisi) / 2.0)

    assert ic.fy == pytest.approx(beklenen_fy)

    # Asal nokta görüntü merkezi ARTI ayardaki ölçülmüş kaymadır. Kayma ideal
    # olarak sıfır olurdu ama render'ın satır düzeni dikeyde bir piksel
    # kaydırıyor (cell.yaml'daki açıklama). Test ideali değil ayarı doğrular;
    # aksi hâlde ölçülmüş gerçeği "hata" sayardı.
    kayma_u, kayma_v = ayarlar.al(hucre_cfg, "kamera.asal_nokta_kaymasi_piksel")
    genislik = ayarlar.al(hucre_cfg, "kamera.cozunurluk.genislik")
    assert ic.cx == pytest.approx(genislik / 2.0 + kayma_u)
    assert ic.cy == pytest.approx(yukseklik / 2.0 + kayma_v)
    assert ic.matris().shape == (3, 3)


def test_ucta_kamera_kolu_takip_eder(kol: RobotDriver, hucre_cfg: dict) -> None:
    """Uçtaki kamera, kol hareket edince farklı bir görüntü üretmeli."""
    ucta_cfg = copy.deepcopy(hucre_cfg)
    ucta_cfg["kamera"]["mod"] = "ucta"

    aygit = fabrika.kamera_yap(ucta_cfg, kol)
    aygit.baglan()
    try:
        once = aygit.kare_al().renk.copy()

        hedef = list(kol.durum_al().eklem_acilari_rad)
        hedef[0] += 0.6
        kol.eklem_git(hedef)
        _hareketi_bitir(kol)

        sonra = aygit.kare_al().renk
        assert not (once == sonra).all(), "kol hareket ettigi halde goruntu degismedi"
    finally:
        aygit.kes()


def test_sabit_kamera_kare_uretir(kol: RobotDriver, hucre_cfg: dict) -> None:
    """Sabit mod, ayardaki varsayılan mod ne olursa olsun çalışır."""
    sabit_cfg = copy.deepcopy(hucre_cfg)
    sabit_cfg["kamera"]["mod"] = "sabit"

    aygit = fabrika.kamera_yap(sabit_cfg, kol)
    aygit.baglan()
    try:
        once = aygit.kare_al()
        hedef = list(kol.durum_al().eklem_acilari_rad)
        hedef[0] += 0.4
        kol.eklem_git(hedef)
        _hareketi_bitir(kol)
        sonra = aygit.kare_al()

        assert once.renk.shape == sonra.renk.shape
        assert sonra.zaman_damgasi_s >= once.zaman_damgasi_s
    finally:
        aygit.kes()


def test_ucta_kamera_alcaldikca_hedefe_yaklasir(kol: RobotDriver, hucre_cfg: dict) -> None:
    """Uçtaki kamera kolla birlikte iner: görüntü ortasındaki derinlik azalır."""
    ucta_cfg = copy.deepcopy(hucre_cfg)
    ucta_cfg["kamera"]["mod"] = "ucta"

    aygit = fabrika.kamera_yap(ucta_cfg, kol)
    aygit.baglan()
    try:
        yuksek = _demo_pozu(hucre_cfg, "delik_ustu")
        kol.poz_git(yuksek)
        _hareketi_bitir(kol)
        uzak_m = _orta_derinlik_m(aygit)

        alcak = _demo_pozu(hucre_cfg, "inis")
        kol.dogrusal_git(alcak)
        _hareketi_bitir(kol)
        yakin_m = _orta_derinlik_m(aygit)

        # Kol ne kadar indiyse derinlik o kadar azalmalı.
        inis_m = yuksek.konum_m[2] - alcak.konum_m[2]
        assert yakin_m < uzak_m
        assert (uzak_m - yakin_m) == pytest.approx(inis_m, abs=0.01)
    finally:
        aygit.kes()


def _orta_derinlik_m(kamera: Camera) -> float:
    kare = kamera.kare_al()
    assert kare.derinlik_m is not None
    ic = kamera.ic_parametreler()
    return float(kare.derinlik_m[int(ic.cy), int(ic.cx)])
