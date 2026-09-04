"""GEÇİCİ teşhis — donmanın segmentasyon maskesinden gelip gelmediğini sınar.

Bulgular: hareketsiz ardışık render sorunsuz (0.20 s/kare). Kamera TAM DİK
aşağı bakarken (tarama_merkez) render çalışıyor; EĞİK pozlarda (tarama_yan,
tarama_carpik) ilk karede donuyor. Sıra değil, poz belirleyici.

Şüphe: getCameraImage biz istemesek de segmentasyon maskesi üretiyor
(sim/pybullet_camera.py dönen beşinci değeri zaten atıyor). Bu test, donan
pozda önce maskesiz sonra maskeli render deneyerek sebebi doğruluyor.
"""
import copy
import sys
import time
from pathlib import Path

import pybullet as pb

sys.path.insert(0, str(Path(__file__).resolve().parent))

from common import ayarlar, fabrika
from driver.base import Poz
from yetenek import tarama as tarama_yetenegi
from yetenek.hareket import git
from yetenek.hucre import Hucre


def yaz(mesaj: str) -> None:
    print(mesaj, flush=True)


robot_cfg = ayarlar.yukle("robot.yaml")
hucre_cfg = copy.deepcopy(ayarlar.yukle("cell.yaml"))
hucre_cfg["simulasyon"]["gui"] = False
hucre_cfg["simulasyon"]["gercek_zamanli"] = False
vision_cfg = ayarlar.yukle("vision.yaml")

kol = fabrika.robot_surucusu_yap(robot_cfg, hucre_cfg)
kol.baglan()
kamera = fabrika.kamera_yap(hucre_cfg, kol)
kamera.baglan()
parca_sahnesi = fabrika.parca_sahnesi_yap(hucre_cfg, kol)
parca_sahnesi.yerlestir()
yaz("kurulum tamam")

hucre = Hucre(
    kol=kol, kamera=kamera, dedektor=None, model=None,
    robot_cfg=robot_cfg, hucre_cfg=hucre_cfg, vision_cfg=vision_cfg,
)
istemci = kol.istemci()


def ham_render(bayraklar: int, etiket: str) -> None:
    """kare_al'ın yaptığının aynısı, ama bayrak verilebiliyor."""
    kamera_pozu = kamera.poz_al_dunyada()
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
        renderer=pb.ER_TINY_RENDERER, flags=bayraklar,
    )
    yaz(f"      {etiket}: {time.monotonic() - baslangic:.3f} s")


# Donan poz: tarama_carpik (ters sırada ilk sırada bile donuyordu).
donan = [p for p in ayarlar.al(hucre_cfg, "tarama.pozlar")
         if ayarlar.al(p, "ad") == "tarama_carpik"][0]

tarama_yetenegi.baslangic_durusuna_don(hucre)
hedef = Poz.rpy_den(ayarlar.al(donan, "konum_m"), ayarlar.al(donan, "rpy_rad"))
yaz(f"tarama_carpik'e gidildi: varildi={git(hucre, hucre.tabandan_dunyaya(hedef)).basarili}")

yaz("--- 1) SEGMENTASYON MASKESI KAPALI ---")
for sira in range(3):
    ham_render(pb.ER_NO_SEGMENTATION_MASK, f"maskesiz kare {sira}")

yaz("--- 2) MASKE ACIK (mevcut davranis; burada donmasi bekleniyor) ---")
for sira in range(3):
    ham_render(0, f"maskeli kare {sira}")

yaz("BITTI — hicbiri donmadi")
kamera.kes()
kol.kes()
