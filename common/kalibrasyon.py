"""Kalibrasyon dosyalarının okunması ve yazılması — PROJE.md §9.

Kalibrasyon sonuçları `config/` altındaki tarif dosyalarına KARIŞMAZ, ayrı
`config/calib/` altında durur ve depoya girmez (.gitignore). Sebebi: tarif
dosyaları kolun ve hücrenin tasarımıdır, her makinede aynıdır; kalibrasyon
ise **o kameranın, o merceğin, o montajın** ölçülmüş hâlidir. İkisi
karışırsa bir kişinin kalibrasyonu başkasının deposuna sızar ve sessizce
yanlış ölçüm üretir.

Üç dosya vardır:

  kamera_ic.yaml           merceğin kendi parametreleri (app/kalibrasyon_ic.py)
  el_goz.yaml              uç ile kamera arasındaki dönüşüm (app/kalibrasyon_elgoz.py)
  kontrol_referansi.yaml   seans başı kontrolün karşılaştıracağı ÖLÇÜM
                           (§9: "her seans başında 60 saniyelik kalibrasyon
                           kontrol rutini... sapma büyümüşse mekanik oynamıştır")

Üçüncüsü ilk ikisiyle AYNI ANDA yazılır ve sebebi şu: kontrolün ölçtüğü şey
"bugünkü zincir kalibrasyon günündekinden ne kadar saptı" sorusudur. Referans
başka bir gün alınırsa arada gerçekleşmiş bir kayma referansın içine girer ve
kontrol onu bir daha göremez.

Dosya yoksa None döner; çağıran taraf kalibre edilmemiş bir sistemle
çalıştığını bilerek karar verir. Sessizce varsayılan değer uydurulmaz —
kalibre edilmemiş bir kamerayla ölçüm yapmak, ölçüm yapmamaktan kötüdür.
"""

from __future__ import annotations

from pathlib import Path
from typing import Optional

import numpy as np
import yaml

from common import ayarlar
from driver.base import Poz
from driver.camera import IcParametreler

IC_DOSYASI = "kamera_ic.yaml"
EL_GOZ_DOSYASI = "el_goz.yaml"
KONTROL_DOSYASI = "kontrol_referansi.yaml"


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


# --- sabit (tripoddaki) kameranın dünyadaki pozu ---------------------------


def sabit_kamera_pozu_oku(yol: Path) -> Optional[Poz]:
    """Tripoda sabitlenmiş kameranın DÜNYA çerçevesindeki pozunu okur; dosya yoksa None.

    Dosyayı `app/kalibrasyon_tripod.py` yazar (tahtanın köşesi dünya başlangıcı).
    Yol çağırandan gelir: hangi kameranın dosyası olduğunu bu katman bilmez.
    """
    bolum = _oku(yol, "kamera_poz")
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


# --- seans başı kontrolün referansı --------------------------------------


def kontrol_referansi_yaz(
    kayitlar: list[dict],
    el_goz_artik_m: float,
    yol: Optional[Path] = None,
) -> Path:
    """Kontrol pozlarını ve o pozlarda ÖLÇÜLEN işaret pozunu diske yazar.

    Her kayıt bir sözlüktür::

        {"kamera_pozu_dunyada": Poz, "isaret_pozu_dunyada": Poz}

    Kamera pozu da yazılır çünkü kontrol AYNI yerlerden bakmak zorunda: başka
    bir açıdan ölçülen sapma, kaymayı değil bakış geometrisini gösterir.
    Poz üretecinin (app/kalibrasyon_ic.py kamera_pozlari) yarın değişmesi
    kontrolü bozmasın diye pozlar üretilmez, KAYDEDİLİR.

    `el_goz_artik_m` kalibrasyonun kendi saçılmasıdır ve eşiğin dayanağıdır:
    kontrol eşiği bu sayının katıdır (config/cell.yaml kalibrasyon.kontrol),
    uydurulmuş bir sayı değil.
    """
    yol = yol or (calib_koku() / KONTROL_DOSYASI)
    yol.parent.mkdir(parents=True, exist_ok=True)
    satirlar = [
        "# Seans başı kalibrasyon kontrolünün referansı — PROJE.md §9.",
        "# app/kalibrasyon_elgoz.py --yaz üretti, ELLE DÜZENLENMEZ.",
        "#",
        "# Bu dosya bir TASARIM değil bir ÖLÇÜMDÜR: kalibrasyonun koşulduğu gün",
        "# işaretin nerede göründüğü. Kontrol bugünkü ölçümü buna karşı",
        "# karşılaştırır; fark büyümüşse MEKANİK oynamıştır (§9).",
        "kontrol_referansi:",
        f"  el_goz_artik_m: {el_goz_artik_m:.8f}",
        f"  poz_sayisi: {len(kayitlar)}",
        "  pozlar:",
    ]
    for kayit in kayitlar:
        for ad in ("kamera_pozu_dunyada", "isaret_pozu_dunyada"):
            poz = kayit[ad]
            onek = "    - " if ad == "kamera_pozu_dunyada" else "      "
            satirlar.append(f"{onek}{ad}:")
            satirlar.append(
                "        konum_m: [" + ", ".join(f"{d:.8f}" for d in poz.konum_m) + "]"
            )
            satirlar.append(
                "        yonelim_quat: ["
                + ", ".join(f"{d:.8f}" for d in poz.yonelim_quat)
                + "]"
            )
    satirlar.append("")
    yol.write_text("\n".join(satirlar), encoding="utf-8")
    return yol


def kontrol_referansi_oku(yol: Optional[Path] = None) -> Optional[dict]:
    """Kontrol referansını okur; dosya yoksa None.

    None dönmesi "kontrol geçti" DEĞİLDİR ve çağıran taraf bunu böyle
    yorumlamak zorundadır: referansı olmayan bir kontrol hiçbir şey ölçmez.
    Modül başlığındaki kural burada da geçerli — kalibre edilmemiş bir
    sistemle ölçüm yapmak, ölçüm yapmamaktan kötüdür.
    """
    bolum = _oku(yol or (calib_koku() / KONTROL_DOSYASI), "kontrol_referansi")
    if bolum is None:
        return None
    return {
        "el_goz_artik_m": float(bolum["el_goz_artik_m"]),
        "pozlar": [
            {
                "kamera_pozu_dunyada": _poz_oku(kayit["kamera_pozu_dunyada"]),
                "isaret_pozu_dunyada": _poz_oku(kayit["isaret_pozu_dunyada"]),
            }
            for kayit in bolum["pozlar"]
        ],
    }


def _poz_oku(kayit: dict) -> Poz:
    return Poz(
        konum_m=tuple(float(d) for d in kayit["konum_m"]),
        yonelim_quat=tuple(float(d) for d in kayit["yonelim_quat"]),
    )


# --- tahtanın geometrisi --------------------------------------------------


def nesne_noktalari(kalib_cfg: dict) -> "np.ndarray":
    """İç köşelerin TAHTA çerçevesindeki 3B konumları (z = 0).

    cv2.calibrateCamera / solvePnP'nin beklediği düzen: satır satır, (0,0)
    köşesinden başlayarak. Bu sıralama findChessboardCorners'ın döndürdüğü
    sırayla eşleşmek zorundadır; ikisi ayrışırsa kalibrasyon sessizce yanlış
    çıkar ve hata piksel değil METRE mertebesinde olur.

    ORTAK YERDE DURMASININ SEBEBİ BU CÜMLE. Hesap 2026-09-06'ya kadar iki
    yerdeydi (sim/sahne.py ve seans kontrolü); ikisinin ayrışması yukarıdaki
    hatayı üretirdi ve hiçbir test yakalamazdı — çünkü her iki taraf da kendi
    içinde tutarlı kalırdı.

    Simülasyondaki tahta nesnesi bunu kendi ayarından çağırır; gerçek hücrede
    tahta nesnesi YOKTUR (operatör masaya koyar) ve ölçüm araçları aynı
    fonksiyonu doğrudan çağırır.
    """
    sutun, satir = (int(deger) for deger in ayarlar.al(kalib_cfg, "ic_kose"))
    kare_m = float(ayarlar.al(kalib_cfg, "kare_m"))
    noktalar = np.zeros((sutun * satir, 3), dtype=np.float32)
    noktalar[:, :2] = np.mgrid[0:sutun, 0:satir].T.reshape(-1, 2)
    return noktalar * kare_m
