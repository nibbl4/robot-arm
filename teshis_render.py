"""GEÇİCİ teşhis betiği — CI'da getCameraImage donmasının yerini bulur.

Sorulan iki soru:
  1. Kol hiç hareket etmeden ardışık render kaçıncı karede donuyor?
  2. Aralarına kol hareketi girince davranış değişiyor mu?

Her satır flush edilir; donma anında log son basılan satırda kalır.
"""
import copy
import sys
import time
from pathlib import Path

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

yaz(f"olusturucu={ayarlar.al(hucre_cfg, 'kamera.olusturucu')} "
    f"derinlik={ayarlar.al(hucre_cfg, 'kamera.derinlik_ver')} "
    f"cozunurluk={ayarlar.al(hucre_cfg, 'kamera.cozunurluk')}")

kol = fabrika.robot_surucusu_yap(robot_cfg, hucre_cfg)
kol.baglan()
yaz("1. kol baglandi")

kamera = fabrika.kamera_yap(hucre_cfg, kol)
kamera.baglan()
yaz("2. kamera baglandi")

parca_sahnesi = fabrika.parca_sahnesi_yap(hucre_cfg, kol)
parca_sahnesi.yerlestir()
yaz("3. parca yerlesti")

# --- 1. soru: hareketsiz ardışık render ---------------------------------
yaz("--- hareketsiz ardisik render ---")
for sira in range(8):
    baslangic = time.monotonic()
    kamera.kare_al()
    yaz(f"   kare {sira}: {time.monotonic() - baslangic:.3f} s")

# --- 2. soru: araya kol hareketi girince --------------------------------
yaz("--- tarama pozlari + render ---")
hucre = Hucre(
    kol=kol, kamera=kamera, dedektor=None, model=None,
    robot_cfg=robot_cfg, hucre_cfg=hucre_cfg, vision_cfg=vision_cfg,
)
for tarama_pozu in ayarlar.al(hucre_cfg, "tarama.pozlar"):
    ad = ayarlar.al(tarama_pozu, "ad")

    baslangic = time.monotonic()
    tarama_yetenegi.baslangic_durusuna_don(hucre)
    yaz(f"   {ad}: baslangic durusu {time.monotonic() - baslangic:.3f} s")

    baslangic = time.monotonic()
    hedef = Poz.rpy_den(
        ayarlar.al(tarama_pozu, "konum_m"), ayarlar.al(tarama_pozu, "rpy_rad")
    )
    varildi = git(hucre, hucre.tabandan_dunyaya(hedef)).basarili
    yaz(f"   {ad}: poza gidis {time.monotonic() - baslangic:.3f} s (varildi={varildi})")

    for sira in range(2):
        baslangic = time.monotonic()
        kamera.kare_al()
        yaz(f"   {ad}: kare {sira} {time.monotonic() - baslangic:.3f} s")

yaz("BITTI — donma yok")
kamera.kes()
kol.kes()
