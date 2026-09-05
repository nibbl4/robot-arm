"""Kalibrasyon dosyalarının okunması ve yazılması — PROJE.md §9.

Kalibrasyon sonuçları `config/` altındaki tarif dosyalarına KARIŞMAZ, ayrı
`config/calib/` altında durur ve depoya girmez (.gitignore). Sebebi: tarif
dosyaları kolun ve hücrenin tasarımıdır, her makinede aynıdır; kalibrasyon
ise **o kameranın, o merceğin, o montajın** ölçülmüş hâlidir. İkisi
karışırsa bir kişinin kalibrasyonu başkasının deposuna sızar ve sessizce
yanlış ölçüm üretir.

İki dosya vardır ve §9'un iki ayrı işine karşılık gelir:

  kamera_ic.yaml  — merceğin kendi parametreleri (app/kalibrasyon_ic.py)
  el_goz.yaml     — uç ile kamera arasındaki dönüşüm (app/kalibrasyon_elgoz.py)

Dosya yoksa None döner; çağıran taraf kalibre edilmemiş bir sistemle
çalıştığını bilerek karar verir. Sessizce varsayılan değer uydurulmaz —
kalibre edilmemiş bir kamerayla ölçüm yapmak, ölçüm yapmamaktan kötüdür.
"""

from __future__ import annotations

from pathlib import Path
from typing import Optional

import yaml

from common import ayarlar
from driver.base import Poz
from driver.camera import IcParametreler

IC_DOSYASI = "kamera_ic.yaml"
EL_GOZ_DOSYASI = "el_goz.yaml"


def calib_koku() -> Path:
    return Path(ayarlar.CONFIG_KOKU) / "calib"


# --- iç parametreler ------------------------------------------------------


def ic_parametreler_yaz(
    ic: IcParametreler, artik_piksel: float, kare_sayisi: int, yol: Optional[Path] = None
) -> Path:
    """İç parametreleri diske yazar ve yazılan yolu döndürür."""
    yol = yol or (calib_koku() / IC_DOSYASI)
    yol.parent.mkdir(parents=True, exist_ok=True)
    yol.write_text(
        "\n".join(
            [
                "# Kameranın iç parametreleri — app/kalibrasyon_ic.py üretti.",
                "# ELLE DÜZENLENMEZ. Kamera, lens ya da çözünürlük değişirse",
                "# kalibrasyon yeniden koşulur (PROJE.md §9).",
                "kamera_ic:",
                f"  fx: {ic.fx:.6f}",
                f"  fy: {ic.fy:.6f}",
                f"  cx: {ic.cx:.6f}",
                f"  cy: {ic.cy:.6f}",
                "  distorsiyon: [" + ", ".join(f"{k:.8f}" for k in ic.distorsiyon) + "]",
                f"  genislik: {ic.genislik}",
                f"  yukseklik: {ic.yukseklik}",
                "",
                "  # Kalibrasyonun kendi güven ölçütü: yeniden izdüşüm artık hatası.",
                f"  artik_piksel: {artik_piksel:.6f}",
                f"  kare_sayisi: {kare_sayisi}",
                "",
            ]
        ),
        encoding="utf-8",
    )
    return yol


def ic_parametreler_oku(yol: Optional[Path] = None) -> Optional[IcParametreler]:
    """Kalibre edilmiş iç parametreleri okur; dosya yoksa None.

    Çözünürlük de okunur ve KULLANILIR: kalibrasyon 640x480'de yapılıp
    kamera 1280x960'ta çalıştırılırsa fx/fy/cx/cy'nin hepsi iki kat yanlış
    olur. Bu sessiz hatayı çağıran tarafın yakalayabilmesi için değerler
    olduğu gibi taşınır.
    """
    bolum = _oku(yol or (calib_koku() / IC_DOSYASI), "kamera_ic")
    if bolum is None:
        return None
    return IcParametreler(
        fx=float(bolum["fx"]),
        fy=float(bolum["fy"]),
        cx=float(bolum["cx"]),
        cy=float(bolum["cy"]),
        genislik=int(bolum["genislik"]),
        yukseklik=int(bolum["yukseklik"]),
        distorsiyon=tuple(float(k) for k in bolum["distorsiyon"]),
    )


# --- el-göz ---------------------------------------------------------------


def el_goz_yaz(
    kamera_pozu_flans_cercevesinde: Poz,
    artik_m: float,
    artik_rad: float,
    kare_sayisi: int,
    yol: Optional[Path] = None,
) -> Path:
    """Flanş ↔ kamera dönüşümünü diske yazar."""
    yol = yol or (calib_koku() / EL_GOZ_DOSYASI)
    yol.parent.mkdir(parents=True, exist_ok=True)
    konum = kamera_pozu_flans_cercevesinde.konum_m
    quat = kamera_pozu_flans_cercevesinde.yonelim_quat
    yol.write_text(
        "\n".join(
            [
                "# El-göz kalibrasyonu — app/kalibrasyon_elgoz.py üretti.",
                "# Kameranın FLANŞ ÇERÇEVESİNDEKİ pozu. Kamera söküp takılırsa",
                "# ya da braket oynarsa yeniden koşulur. Uç eleman değişince",
                "# DEĞİŞMEZ: braket flanşa cıvatalı, alete değil.",
                "# Bu dosya cell.yaml'daki kamera.ucta.ofset_flans_cercevesinde",
                "# değerinin ÖLÇÜLMÜŞ karşılığıdır; oradaki değer tasarımdır.",
                "el_goz:",
                "  konum_m: ["
                + ", ".join(f"{deger:.8f}" for deger in konum)
                + "]",
                "  yonelim_quat: ["
                + ", ".join(f"{deger:.8f}" for deger in quat)
                + "]",
                "",
                "  # Tutarlılık ölçütü: aynı çözümün pozlar arası saçılması.",
                f"  artik_m: {artik_m:.8f}",
                f"  artik_rad: {artik_rad:.8f}",
                f"  kare_sayisi: {kare_sayisi}",
                "",
            ]
        ),
        encoding="utf-8",
    )
    return yol


def el_goz_oku(yol: Optional[Path] = None) -> Optional[Poz]:
    """Kameranın flanş çerçevesindeki ölçülmüş pozunu okur; dosya yoksa None."""
    bolum = _oku(yol or (calib_koku() / EL_GOZ_DOSYASI), "el_goz")
    if bolum is None:
        return None
    return Poz(
        konum_m=tuple(float(deger) for deger in bolum["konum_m"]),
        yonelim_quat=tuple(float(deger) for deger in bolum["yonelim_quat"]),
    )


# --- ortak ----------------------------------------------------------------


def _oku(yol: Path, anahtar: str) -> Optional[dict]:
    if not yol.is_file():
        return None
    with yol.open("r", encoding="utf-8") as dosya:
        icerik = yaml.safe_load(dosya)
    if not isinstance(icerik, dict) or anahtar not in icerik:
        raise ayarlar.AyarHatasi(f"kalibrasyon dosyasi bozuk: {yol} ({anahtar} yok)")
    return icerik[anahtar]
