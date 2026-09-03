"""Piksel ile dünya koordinatı arasındaki çevrimin testleri.

Buradaki asıl soru şu: sanal kameranın **ürettiği görüntü** ile bizim
**projeksiyon modelimiz** aynı kamerayı mı anlatıyor? İkisi ayrışırsa dedektör
deliği doğru bulur ama yanlış yere gönderir; hata görüntü kodunda aranır ve
haftalar kaybedilir.

Ölçüt milimetredir: sapmalar sayı olarak üretilir, "tuttu galiba" denmez
(PROJE.md §3).
"""

from __future__ import annotations

import copy
import math

import numpy as np
import pybullet as pb
import pytest

from common import ayarlar, fabrika
from driver.base import Poz, RobotDriver
from vision import projeksiyon
from vision.projeksiyon import ProjeksiyonHatasi

# Projeksiyon zincirinin kendi içindeki tutarlılığı için eşik. Gerçek ölçüm
# hedefi (§3) milimetre mertebesinde; buradaki çevrim onun yanında ihmal
# edilebilir kalmalıdır.
_GIDIS_DONUS_ESIGI_M = 1e-9

# Render ile modelin uyuşma eşiği. Ölçülen: du = 0.00, dv = +0.01 piksel,
# örnek başına dağılım 0.07 piksel (120 örnek, üç tarama pozu). Eşik bunun
# yedi katı; gerçek bir model hatası tek pikselin katları mertebesinde olur.
_RENDER_ESIGI_PIKSEL = 0.5


@pytest.fixture(scope="module")
def robot_cfg() -> dict:
    return ayarlar.yukle("robot.yaml")


@pytest.fixture(scope="module")
def hucre_cfg() -> dict:
    """Sabit kamera modunda, penceresiz hücre ayarı.

    Sabit kamera seçilir çünkü projeksiyon modelinin doğruluğu kolun nerede
    durduğundan bağımsız olmalıdır; uçtaki kamera aynı matematiği kullanır.
    """
    cfg = copy.deepcopy(ayarlar.yukle("cell.yaml"))
    cfg["simulasyon"]["gui"] = False
    cfg["simulasyon"]["gercek_zamanli"] = False
    cfg["kamera"]["mod"] = "sabit"
    return cfg


@pytest.fixture
def sahne_ve_kamera(robot_cfg: dict, hucre_cfg: dict):
    """Parçası yerleştirilmiş bir sahne ve ona bakan kamera."""
    kol: RobotDriver = fabrika.robot_surucusu_yap(robot_cfg, hucre_cfg)
    kol.baglan()
    parca_sahnesi = fabrika.parca_sahnesi_yap(hucre_cfg, kol)
    parca_sahnesi.yerlestir()
    kamera = fabrika.kamera_yap(hucre_cfg, kol)
    kamera.baglan()

    yield parca_sahnesi, kamera

    kamera.kes()
    kol.kes()


@pytest.fixture
def tarama_sahnesi(robot_cfg: dict, hucre_cfg: dict):
    """Uçtaki kamera, ayardaki ilk tarama pozunda; parça yerleştirilmiş.

    Dedektörün gerçekten çalıştığı koşul budur: kol tarama pozuna gider,
    kamera oradan bakar. Sabit kamera bu ölçüm için kullanılamıyor çünkü park
    duruşundaki kol onun görüş hattında duruyor ve gölgesi deliklerin üstüne
    düşerek koyu lekeyi büyütüyor.
    """
    cfg = copy.deepcopy(hucre_cfg)
    cfg["kamera"]["mod"] = "ucta"

    kol: RobotDriver = fabrika.robot_surucusu_yap(robot_cfg, cfg)
    kol.baglan()
    kamera = fabrika.kamera_yap(cfg, kol)
    kamera.baglan()
    parca_sahnesi = fabrika.parca_sahnesi_yap(cfg, kol)

    # Tarama pozuna başlangıç duruşundan gidilir: ters kinematik yerel bir
    # çözücüdür ve mevcut eklem durumundan tohumlanır (cell.yaml'daki not).
    kol.eklem_git(ayarlar.al(robot_cfg, "robot.baslangic_eklem_acilari_rad"))
    while not kol.bitti_mi():
        pass
    tarama = ayarlar.al(cfg, "tarama.pozlar")[0]
    kol.poz_git(Poz.rpy_den(ayarlar.al(tarama, "konum_m"), ayarlar.al(tarama, "rpy_rad")))
    while not kol.bitti_mi():
        pass

    parca_sahnesi.yerlestir()
    yield parca_sahnesi, kamera

    kamera.kes()
    kol.kes()


# --- modelin kendi tutarlılığı -------------------------------------------


def test_gidis_donus_ayni_noktayi_verir(sahne_ve_kamera) -> None:
    """Dünya -> piksel -> dünya çevrimi başladığı noktaya döner.

    Deliklerin gerçek konumları kullanılır; yani test, ölçümde kullanılacak
    noktaların tam olarak o noktalar olduğunu da doğrular.
    """
    parca_sahnesi, kamera = sahne_ve_kamera
    ic = kamera.ic_parametreler()
    kamera_pozu_dunyada = kamera.poz_al_dunyada()
    duzlem_z = parca_sahnesi.ust_yuzey_yuksekligi_m()

    for delik in parca_sahnesi.delikler():
        gercek = delik.merkez_pozu_dunyada.konum_m
        piksel = projeksiyon.piksele_dusur(ic, kamera_pozu_dunyada, gercek)
        geri = projeksiyon.duzleme_dusur(ic, kamera_pozu_dunyada, piksel, duzlem_z)
        sapma_m = math.dist(gercek, geri)
        assert sapma_m < _GIDIS_DONUS_ESIGI_M, (
            f"{delik.ad}: gidis-donus sapmasi {sapma_m * 1000:.6f} mm"
        )


def test_merkez_pikseli_optik_eksende(sahne_ve_kamera) -> None:
    """Görüntü merkezinden çıkan ışın, kameranın bakış ekseniyle aynıdır."""
    _, kamera = sahne_ve_kamera
    ic = kamera.ic_parametreler()
    yon = projeksiyon.piksel_isini(ic, (ic.cx, ic.cy))
    assert np.allclose(yon, [0.0, 0.0, 1.0], atol=1e-12)


def test_asagi_bakan_kamerada_merkez_tam_altina_duser(sahne_ve_kamera) -> None:
    """Dik bakan kamerada görüntü merkezi, kameranın tam altındaki noktadır."""
    parca_sahnesi, kamera = sahne_ve_kamera
    ic = kamera.ic_parametreler()
    kamera_pozu_dunyada = kamera.poz_al_dunyada()
    duzlem_z = parca_sahnesi.ust_yuzey_yuksekligi_m()

    nokta = projeksiyon.duzleme_dusur(ic, kamera_pozu_dunyada, (ic.cx, ic.cy), duzlem_z)
    # Eşik mikron mertebesinde: kameranın rpy=pi yönelimi çift duyarlıkta tam
    # olarak birim kuaterniyona oturmaz, geriye nanometrelik artık kalır.
    assert np.allclose(nokta[:2], kamera_pozu_dunyada.konum_m[:2], atol=1e-6)
    assert math.isclose(nokta[2], duzlem_z, abs_tol=1e-12)


def test_duzlem_kameranin_arkasindaysa_hata_verir(sahne_ve_kamera) -> None:
    """Sessizce uçuk bir koordinat dönmez; hata yükseltilir."""
    _, kamera = sahne_ve_kamera
    ic = kamera.ic_parametreler()
    kamera_pozu_dunyada = kamera.poz_al_dunyada()
    kameranin_ustu_m = kamera_pozu_dunyada.konum_m[2] + 1.0

    with pytest.raises(ProjeksiyonHatasi):
        projeksiyon.duzleme_dusur(ic, kamera_pozu_dunyada, (ic.cx, ic.cy), kameranin_ustu_m)


def test_kameranin_arkasindaki_nokta_piksele_dusurulemez(sahne_ve_kamera) -> None:
    _, kamera = sahne_ve_kamera
    ic = kamera.ic_parametreler()
    kamera_pozu_dunyada = kamera.poz_al_dunyada()
    arkada = (
        kamera_pozu_dunyada.konum_m[0],
        kamera_pozu_dunyada.konum_m[1],
        kamera_pozu_dunyada.konum_m[2] + 0.5,
    )

    with pytest.raises(ProjeksiyonHatasi):
        projeksiyon.piksele_dusur(ic, kamera_pozu_dunyada, arkada)


# --- model ile render'ın uyuşması ----------------------------------------


def test_ic_parametreler_render_matrisiyle_ayni(hucre_cfg: dict, sahne_ve_kamera) -> None:
    """İç parametrelerimiz, render'ın gerçekten kullandığı izdüşüm matrisini anlatıyor mu?

    Bu, projeksiyon zincirinin en kritik halkasıdır. fx'i görüş açısından biz
    hesaplıyoruz, görüntüyü ise Bullet kendi matrisiyle üretiyor; ikisi
    ayrışırsa dedektör deliği doğru bulur ama yanlış yere gönderir ve hata
    görüntü kodunda aranır.

    Karşılaştırma render'a değil doğrudan matrise bakar: aydınlatma, gölge ve
    delik geometrisi işin içine girmediği için sonuç kesindir.
    OpenGL izdüşüm matrisinde P[0][0] = 2*fx/genislik, P[1][1] = 2*fy/yukseklik.
    """
    _, kamera = sahne_ve_kamera
    ic = kamera.ic_parametreler()

    matris = np.array(
        pb.computeProjectionMatrixFOV(
            fov=float(ayarlar.al(hucre_cfg, "kamera.gorus_acisi_dikey_derece")),
            aspect=ic.genislik / ic.yukseklik,
            nearVal=float(ayarlar.al(hucre_cfg, "kamera.yakin_duzlem_m")),
            farVal=float(ayarlar.al(hucre_cfg, "kamera.uzak_duzlem_m")),
        )
    ).reshape(4, 4, order="F")

    assert math.isclose(ic.fx, (ic.genislik / 2.0) * matris[0, 0], abs_tol=1e-3)
    assert math.isclose(ic.fy, (ic.yukseklik / 2.0) * matris[1, 1], abs_tol=1e-3)
    # Asal nokta: görüntü merkezi artı ayardaki ölçülmüş kayma. Bullet ideal
    # pinhole üretir (eğrilik yok) ama döndürdüğü görüntünün satır düzeni
    # dikeyde bir piksel kayıktır; kayma cell.yaml'da ölçülmüş olarak durur.
    kayma_u, kayma_v = ayarlar.al(hucre_cfg, "kamera.asal_nokta_kaymasi_piksel")
    assert math.isclose(ic.cx, ic.genislik / 2.0 + kayma_u)
    assert math.isclose(ic.cy, ic.yukseklik / 2.0 + kayma_v)
    assert not any(ic.distorsiyon)


def test_delikler_goruntude_modelin_dedigi_yerde(tarama_sahnesi) -> None:
    """Model, deliği görüntüde gerçekten deliğin olduğu yere koyuyor mu?

    Bir öncekinin aksine bu test render'a bakar; zincirin tamamını sınar.
    Bu testin gevşek olmaya hakkı yok: ölçülen uyuşma 0.01 piksel.

    Bu eşik bir kez ihlal edildi ve gerçek bir hata çıktı. Render, modele göre
    dikeyde tam bir piksel kayıktı (du = 0.00, dv = -0.99); sebep OpenGL'in
    alttan-yukarı satır düzenini çevirirken oluşan birden-kaymaydı. Ölçülen
    kayma cell.yaml'a asal nokta düzeltmesi olarak yazıldı. Bu test o
    düzeltmenin bekçisidir: kamera uygulaması ya da oluşturucu değişip kayma
    geri gelirse burada yakalanır.
    """
    parca_sahnesi, kamera = tarama_sahnesi
    ic = kamera.ic_parametreler()
    kamera_pozu_dunyada = kamera.poz_al_dunyada()
    gri = kamera.kare_al().renk.mean(axis=2)

    olcek_m = projeksiyon.piksel_basina_metre(
        ic, kamera_pozu_dunyada, parca_sahnesi.ust_yuzey_yuksekligi_m()
    )
    bos_delikler = parca_sahnesi.bos_delikler()
    assert bos_delikler, "ayar dosyasinda hic bos delik yok; test anlamsiz"

    for delik in bos_delikler:
        beklenen = projeksiyon.piksele_dusur(
            ic, kamera_pozu_dunyada, delik.merkez_pozu_dunyada.konum_m
        )
        bulunan = _koyu_lekenin_merkezi(gri, beklenen, (delik.cap_m / 2.0) / olcek_m)
        sapma_piksel = math.dist(beklenen, bulunan)
        assert sapma_piksel <= _RENDER_ESIGI_PIKSEL, (
            f"{delik.ad}: model {beklenen}, goruntu {bulunan}, "
            f"sapma {sapma_piksel:.2f} piksel"
        )


def test_delik_capi_goruntude_beklenen_buyuklukte(sahne_ve_kamera) -> None:
    """Ölçek doğru mu: 12 mm'lik delik görüntüde kaç piksel?

    Delik ağzının iki kenarı dünya koordinatında piksele düşürülür ve aradaki
    uzaklık, ölçekten beklenen çapla karşılaştırılır. fx ile fy birbirinden
    ayrışsaydı (görüş açısı/en-boy oranı hatası) bu test tutmazdı.
    """
    parca_sahnesi, kamera = sahne_ve_kamera
    ic = kamera.ic_parametreler()
    kamera_pozu_dunyada = kamera.poz_al_dunyada()
    olcek_m = projeksiyon.piksel_basina_metre(
        ic, kamera_pozu_dunyada, parca_sahnesi.ust_yuzey_yuksekligi_m()
    )

    delik = parca_sahnesi.bos_delikler()[0]
    merkez = delik.merkez_pozu_dunyada.konum_m
    yaricap = delik.cap_m / 2.0

    sol = projeksiyon.piksele_dusur(
        ic, kamera_pozu_dunyada, (merkez[0] - yaricap, merkez[1], merkez[2])
    )
    sag = projeksiyon.piksele_dusur(
        ic, kamera_pozu_dunyada, (merkez[0] + yaricap, merkez[1], merkez[2])
    )

    olculen_piksel = math.dist(sol, sag)
    beklenen_piksel = delik.cap_m / olcek_m
    # Delik görüntü merkezinde değil; perspektif yüzünden birkaç yüzde sapma
    # olağandır. Ölçek hatası bunun kat kat üstünde olurdu.
    assert math.isclose(olculen_piksel, beklenen_piksel, rel_tol=0.05)


def test_parca_gercek_pozu_goruntude_gorunuyor(sahne_ve_kamera) -> None:
    """Parça kameranın görüş alanında; yoksa dedektör testleri anlamsız olur."""
    parca_sahnesi, kamera = sahne_ve_kamera
    ic = kamera.ic_parametreler()
    kamera_pozu_dunyada = kamera.poz_al_dunyada()

    for delik in parca_sahnesi.delikler():
        u, v = projeksiyon.piksele_dusur(
            ic, kamera_pozu_dunyada, delik.merkez_pozu_dunyada.konum_m
        )
        assert 0 <= u < ic.genislik, f"{delik.ad} goruntu disinda (u={u:.1f})"
        assert 0 <= v < ic.yukseklik, f"{delik.ad} goruntu disinda (v={v:.1f})"


def _koyu_lekenin_merkezi(
    gri: np.ndarray,
    merkez_piksel: tuple[float, float],
    yaricap_piksel: float,
) -> tuple[float, float]:
    """Verilen pencerede koyu lekenin ağırlık merkezini bulur.

    Önce eşikleme yapılır, sonra eşiği geçen piksellerin merkezi alınır.
    Doğrudan koyuluk ağırlığı kullanılmaz: plaka yüzeyindeki aydınlatma
    gradyanı ağırlık merkezini karanlık tarafa çeker ve pencere büyüdükçe
    sapma büyür — ölçerek görüldü.

    Pencere delik yarıçapı kadardır; komşu delikler (en yakını 43 piksel öte)
    içeri girmez.
    """
    yaricap = max(2, int(math.ceil(yaricap_piksel)))
    u_orta, v_orta = int(round(merkez_piksel[0])), int(round(merkez_piksel[1]))
    u_bas, u_son = max(0, u_orta - yaricap), min(gri.shape[1], u_orta + yaricap + 1)
    v_bas, v_son = max(0, v_orta - yaricap), min(gri.shape[0], v_orta + yaricap + 1)

    pencere = gri[v_bas:v_son, u_bas:u_son]
    esik = (float(pencere.min()) + float(pencere.max())) / 2.0
    maske = (pencere < esik).astype(np.float64)
    if maske.sum() <= 0:
        raise AssertionError("pencerede koyu piksel yok; delik goruntude bulunamadi")

    v_izgara, u_izgara = np.mgrid[v_bas:v_son, u_bas:u_son]
    return (
        float((maske * u_izgara).sum() / maske.sum()),
        float((maske * v_izgara).sum() / maske.sum()),
    )
