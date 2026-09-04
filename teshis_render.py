"""GEÇİCİ teşhis — donma kolun DURUŞUNDAN mı, kameranın BAKIŞINDAN mı?

Bulgular:
  · hareketsiz ardışık render sorunsuz (0.20 s/kare)
  · tarama_merkez (kamera tam dik aşağı) çalışıyor
  · tarama_yan / tarama_carpik (eğik) ilk karede donuyor — sıra değil, poz
  · segmentasyon maskesini kapatmak ÇÖZMÜYOR

Bu betik kolu hiç kıpırdatmadan görüş matrisini değiştiriyor. Böylece iki
sebep ayrışıyor: sahnedeki kol geometrisi mi, yoksa bakış açısı mı?
"""
import copy
import sys
import time
from pathlib import Path

import pybullet as pb

sys.path.insert(0, str(Path(__file__).resolve().parent))

from common import ayarlar, fabrika
from driver.base import Poz
from kinematics import cerceveler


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
yaz("kurulum tamam — kol BASLANGIC durusunda, hic hareket ettirilmeyecek")


def render(kamera_pozu: Poz, genislik: int, yukseklik: int, etiket: str) -> None:
    gorus = kamera._gorus_matrisi(kamera_pozu)
    izdusum = istemci.computeProjectionMatrixFOV(
        fov=float(ayarlar.al(hucre_cfg, "kamera.gorus_acisi_dikey_derece")),
        aspect=genislik / yukseklik,
        nearVal=float(ayarlar.al(hucre_cfg, "kamera.yakin_duzlem_m")),
        farVal=float(ayarlar.al(hucre_cfg, "kamera.uzak_duzlem_m")),
    )
    baslangic = time.monotonic()
    istemci.getCameraImage(
        width=genislik, height=yukseklik, viewMatrix=gorus,
        projectionMatrix=izdusum, renderer=pb.ER_TINY_RENDERER,
    )
    yaz(f"   {etiket}: {time.monotonic() - baslangic:.3f} s")


# Ölçülen kamera pozları (önceki teşhis koşusundan, dünya çerçevesinde).
KAMERA_POZLARI = {
    "merkez_CALISIYOR": ([0.5599, 0.0, 0.6659], [1.0, 0.0003, 0.0, -0.0]),
    "carpik_DONUYOR": ([0.5399, -0.02, 0.7699], [0.9939, -0.11, 0.0, 0.0]),
    "yan_DONUYOR": ([0.5799, 0.02, 0.7499], [0.9922, 0.1249, 0.0, -0.0]),
}


def poz(ad: str) -> Poz:
    konum, quat = KAMERA_POZLARI[ad]
    return Poz(konum_m=tuple(konum), yonelim_quat=tuple(quat))


yaz("--- 1) kol BASLANGICTA, bakis acisi degistiriliyor (640x480) ---")
for ad in ("merkez_CALISIYOR", "carpik_DONUYOR", "yan_DONUYOR"):
    render(poz(ad), 640, 480, ad)

yaz("--- 2) ayni bakislar, DUSUK cozunurluk (64x48) ---")
for ad in ("carpik_DONUYOR", "yan_DONUYOR"):
    render(poz(ad), 64, 48, ad)

yaz("--- 3) plaka sahneden KALDIRILDI ---")
parca_sahnesi.kaldir()
for ad in ("carpik_DONUYOR", "yan_DONUYOR"):
    render(poz(ad), 640, 480, f"{ad} (plakasiz)")

yaz("BITTI — hicbiri donmadi")
kamera.kes()
kol.kes()
