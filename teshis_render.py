"""GEÇİCİ teşhis — kolun HANGİ duruşunda ve NEDEN donuyor?

Elenenler: bakış açısı (kol başlangıçtayken eğik bakışlar çalışıyor),
çözünürlük, plakanın geometrisi, segmentasyon maskesi. Tek kalan: kolun
duruşu.

Bu betik başlangıç duruşundan donan duruşa ARA ADIMLARLA ilerliyor ve her
adımda önce kameraya en yakın kol parçasının mesafesini basıyor, sonra
render deniyor. Donduğu anda son satır hangi duruşta olduğunu ve kameranın
hangi parçaya ne kadar yakın olduğunu söyler.

Eklem açıları resetJointState ile ANINDA veriliyor: simülasyon adımı yok,
yani hareket kontrolü, tolerans ve zaman aşımı denklemden çıkıyor. Geriye
yalnız "bu duruşta render ne yapıyor" sorusu kalıyor.
"""
import copy
import sys
import time
from pathlib import Path

import pybullet as pb

sys.path.insert(0, str(Path(__file__).resolve().parent))

from common import ayarlar, fabrika
from driver.base import Poz


def yaz(mesaj: str) -> None:
    print(mesaj, flush=True)


robot_cfg = ayarlar.yukle("robot.yaml")
hucre_cfg = copy.deepcopy(ayarlar.yukle("cell.yaml"))
hucre_cfg["simulasyon"]["gui"] = False
hucre_cfg["simulasyon"]["gercek_zamanli"] = False

kol = fabrika.robot_surucusu_yap(robot_cfg, hucre_cfg)
kol.baglan()
kamera = fabrika.kamera_yap(hucre_cfg, kol)
kamera.baglan()
parca_sahnesi = fabrika.parca_sahnesi_yap(hucre_cfg, kol)
parca_sahnesi.yerlestir()

istemci = kol.istemci()
robot = kol._robot_kimligi
eklemler = kol._eklem_indeksleri
yaz(f"kurulum tamam — robot={robot} eklem_sayisi={len(eklemler)}")

baslangic_acilar = list(ayarlar.al(robot_cfg, "robot.baslangic_eklem_acilari_rad"))

# Donan poza karşılık gelen eklem açıları: IK ile çözülüyor (hareket yok).
donan = [p for p in ayarlar.al(hucre_cfg, "tarama.pozlar")
         if ayarlar.al(p, "ad") == "tarama_carpik"][0]
hedef_tcp = Poz.rpy_den(ayarlar.al(donan, "konum_m"), ayarlar.al(donan, "rpy_rad"))
hedef_acilar = list(kol.ters_kinematik(hedef_tcp))
yaz(f"baslangic acilar: {[round(a, 3) for a in baslangic_acilar]}")
yaz(f"donan poz acilar : {[round(a, 3) for a in hedef_acilar]}")


def durusa_getir(acilar) -> None:
    """Eklemleri anında verilen açılara koyar — simülasyon adımı atılmaz."""
    for indeks, aci in zip(eklemler, acilar):
        istemci.resetJointState(robot, indeks, float(aci))


def en_yakin_parca(kamera_konumu):
    """Kameraya en yakın robot linki ve mesafesi."""
    en_yakin_ad, en_yakin_mesafe = "?", float("inf")
    for indeks in range(istemci.getNumJoints(robot)):
        durum = istemci.getLinkState(robot, indeks, computeForwardKinematics=True)
        konum = durum[4]
        mesafe = sum((a - b) ** 2 for a, b in zip(konum, kamera_konumu)) ** 0.5
        if mesafe < en_yakin_mesafe:
            en_yakin_ad = istemci.getJointInfo(robot, indeks)[12].decode()
            en_yakin_mesafe = mesafe
    return en_yakin_ad, en_yakin_mesafe


def render_dene(etiket: str) -> None:
    kamera_pozu = kamera.poz_al_dunyada()
    ad, mesafe = en_yakin_parca(kamera_pozu.konum_m)
    yaz(f"   {etiket}: kamera={[round(k, 3) for k in kamera_pozu.konum_m]} "
        f"en_yakin_link={ad} mesafe={mesafe:.4f} m -> render deneniyor")

    gorus = kamera._gorus_matrisi(kamera_pozu)
    izdusum = istemci.computeProjectionMatrixFOV(
        fov=float(ayarlar.al(hucre_cfg, "kamera.gorus_acisi_dikey_derece")),
        aspect=640 / 480,
        nearVal=float(ayarlar.al(hucre_cfg, "kamera.yakin_duzlem_m")),
        farVal=float(ayarlar.al(hucre_cfg, "kamera.uzak_duzlem_m")),
    )
    baslangic = time.monotonic()
    istemci.getCameraImage(
        width=640, height=480, viewMatrix=gorus, projectionMatrix=izdusum,
        renderer=pb.ER_TINY_RENDERER,
    )
    yaz(f"   {etiket}: render TAMAM {time.monotonic() - baslangic:.3f} s")


# Donan duruş: oran=0.4 (CI'da ölçüldü; 0.3 çalışıyor, 0.4 donuyor).
DONAN_ORAN = 0.4
acilar = [
    bas + (hedef - bas) * DONAN_ORAN
    for bas, hedef in zip(baslangic_acilar, hedef_acilar)
]
durusa_getir(acilar)
yaz(f"kol oran={DONAN_ORAN} durusunda (CI'da burada donuyor)")


def render_ayarli(ofset_m, yakin_m: float, etiket: str) -> None:
    """Kamera ofsetini ve near plane'i değiştirerek render dener."""
    hucre_cfg["kamera"]["ucta"]["ofset_uc_cercevesinde"]["konum_m"] = list(ofset_m)
    kamera_pozu = kamera.poz_al_dunyada()
    ad, mesafe = en_yakin_parca(kamera_pozu.konum_m)
    yaz(f"   {etiket}: ofset={ofset_m} near={yakin_m} "
        f"en_yakin={ad} mesafe={mesafe:.4f} m -> deneniyor")

    gorus = kamera._gorus_matrisi(kamera_pozu)
    izdusum = istemci.computeProjectionMatrixFOV(
        fov=float(ayarlar.al(hucre_cfg, "kamera.gorus_acisi_dikey_derece")),
        aspect=640 / 480, nearVal=yakin_m,
        farVal=float(ayarlar.al(hucre_cfg, "kamera.uzak_duzlem_m")),
    )
    baslangic = time.monotonic()
    istemci.getCameraImage(
        width=640, height=480, viewMatrix=gorus, projectionMatrix=izdusum,
        renderer=pb.ER_TINY_RENDERER,
    )
    yaz(f"   {etiket}: TAMAM {time.monotonic() - baslangic:.3f} s")


# Sıra bilinçli: en umut verici olan EN SONA konmuyor, çünkü ilk donan
# denemede süreç ölüyor ve sonrakiler hiç koşmuyor.
yaz("--- A) near plane buyutulmus (ofset ayni) ---")
render_ayarli([0.0, 0.0, -0.06], 0.15, "near=0.15")

yaz("--- B) kamera flansin YANINA kaydirilmis (near ayni) ---")
render_ayarli([0.10, 0.0, -0.06], 0.05, "ofset x=0.10")

yaz("--- C) mevcut ayar (burada donmasi bekleniyor) ---")
render_ayarli([0.0, 0.0, -0.06], 0.05, "mevcut")

yaz("BITTI — hicbiri donmadi")
kamera.kes()
kol.kes()
