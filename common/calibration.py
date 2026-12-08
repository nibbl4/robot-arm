"""Kalibrasyon dosyalarının okunması ve yazılması — PROJE.md §9.

Kalibrasyon sonuçları `config/` altındaki tarif dosyalarına KARIŞMAZ, ayrı
`config/calib/` altında durur ve depoya girmez (.gitignore). Sebebi: tarif
dosyaları kolun ve hücrenin tasarımıdır, her makinede aynıdır; kalibrasyon
ise **o kameranın, o merceğin, o montajın** ölçülmüş hâlidir. İkisi
karışırsa bir kişinin kalibrasyonu başkasının deposuna sızar ve sessizce
yanlış ölçüm üretir.

Üç dosya vardır:

  camera_intrinsics.yaml           merceğin kendi parametreleri (app/calibrate_intrinsics.py)
  hand_eye.yaml              uç ile kamera arasındaki dönüşüm (app/calibrate_hand_eye.py)
  check_reference.yaml   seans başı kontrolün karşılaştıracağı ÖLÇÜM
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

from common import settings
from driver.base import Pose
from driver.camera import Intrinsics

INTRINSICS_FILE = "camera_intrinsics.yaml"
HAND_EYE_FILE = "hand_eye.yaml"
CHECK_FILE = "check_reference.yaml"


def calib_root() -> Path:
    return Path(settings.CONFIG_ROOT) / "calib"


# --- iç parametreler ------------------------------------------------------


def write_intrinsics(
    intrinsics: Intrinsics, residual_px: float, frame_count: int, path: Optional[Path] = None
) -> Path:
    """İç parametreleri diske yazar ve yazılan yolu döndürür."""
    path = path or (calib_root() / INTRINSICS_FILE)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        "\n".join(
            [
                "# Kameranın iç parametreleri — app/calibrate_intrinsics.py üretti.",
                "# ELLE DÜZENLENMEZ. Kamera, lens ya da çözünürlük değişirse",
                "# kalibrasyon yeniden koşulur (PROJE.md §9).",
                "camera_intrinsics:",
                f"  fx: {intrinsics.fx:.6f}",
                f"  fy: {intrinsics.fy:.6f}",
                f"  cx: {intrinsics.cx:.6f}",
                f"  cy: {intrinsics.cy:.6f}",
                "  distortion: [" + ", ".join(f"{k:.8f}" for k in intrinsics.distortion) + "]",
                f"  width: {intrinsics.width}",
                f"  height: {intrinsics.height}",
                "",
                "  # Kalibrasyonun kendi güven ölçütü: yeniden izdüşüm artık hatası.",
                f"  residual_px: {residual_px:.6f}",
                f"  frame_count: {frame_count}",
                "",
            ]
        ),
        encoding="utf-8",
    )
    return path


def read_intrinsics(path: Optional[Path] = None) -> Optional[Intrinsics]:
    """Kalibre edilmiş iç parametreleri okur; dosya yoksa None.

    Çözünürlük de okunur ve KULLANILIR: kalibrasyon 640x480'de yapılıp
    kamera 1280x960'ta çalıştırılırsa fx/fy/cx/cy'nin hepsi iki kat yanlış
    olur. Bu sessiz hatayı çağıran tarafın yakalayabilmesi için değerler
    olduğu gibi taşınır.
    """
    section = _read(path or (calib_root() / INTRINSICS_FILE), "camera_intrinsics")
    if section is None:
        return None
    return Intrinsics(
        fx=float(section["fx"]),
        fy=float(section["fy"]),
        cx=float(section["cx"]),
        cy=float(section["cy"]),
        width=int(section["width"]),
        height=int(section["height"]),
        distortion=tuple(float(k) for k in section["distortion"]),
    )


# --- el-göz ---------------------------------------------------------------


def write_hand_eye(
    camera_pose_in_flange_frame: Pose,
    residual_m: float,
    residual_rad: float,
    frame_count: int,
    path: Optional[Path] = None,
) -> Path:
    """Flanş ↔ kamera dönüşümünü diske yazar."""
    path = path or (calib_root() / HAND_EYE_FILE)
    path.parent.mkdir(parents=True, exist_ok=True)
    position = camera_pose_in_flange_frame.position_m
    quat = camera_pose_in_flange_frame.orientation_quat
    path.write_text(
        "\n".join(
            [
                "# El-göz kalibrasyonu — app/calibrate_hand_eye.py üretti.",
                "# Kameranın FLANŞ ÇERÇEVESİNDEKİ pozu. Kamera söküp takılırsa",
                "# ya da braket oynarsa yeniden koşulur. Uç eleman değişince",
                "# DEĞİŞMEZ: braket flanşa cıvatalı, alete değil.",
                "# Bu dosya cell.yaml'daki camera.on_tip.offset_in_flange_frame",
                "# değerinin ÖLÇÜLMÜŞ karşılığıdır; oradaki değer tasarımdır.",
                "hand_eye:",
                "  position_m: ["
                + ", ".join(f"{value:.8f}" for value in position)
                + "]",
                "  orientation_quat: ["
                + ", ".join(f"{value:.8f}" for value in quat)
                + "]",
                "",
                "  # Tutarlılık ölçütü: aynı çözümün pozlar arası saçılması.",
                f"  residual_m: {residual_m:.8f}",
                f"  residual_rad: {residual_rad:.8f}",
                f"  frame_count: {frame_count}",
                "",
            ]
        ),
        encoding="utf-8",
    )
    return path


def read_hand_eye(path: Optional[Path] = None) -> Optional[Pose]:
    """Kameranın flanş çerçevesindeki ölçülmüş pozunu okur; dosya yoksa None."""
    section = _read(path or (calib_root() / HAND_EYE_FILE), "hand_eye")
    if section is None:
        return None
    return Pose(
        position_m=tuple(float(value) for value in section["position_m"]),
        orientation_quat=tuple(float(value) for value in section["orientation_quat"]),
    )


# --- sabit (tripoddaki) kameranın dünyadaki pozu ---------------------------


def read_fixed_camera_pose(path: Path) -> Optional[Pose]:
    """Tripoda sabitlenmiş kameranın DÜNYA çerçevesindeki pozunu okur; dosya yoksa None.

    Dosyayı `app/kalibrasyon_tripod.py` yazar (tahtanın köşesi dünya başlangıcı).
    Yol çağırandan gelir: hangi kameranın dosyası olduğunu bu katman bilmez.
    """
    section = _read(path, "camera_pose")
    if section is None:
        return None
    return Pose(
        position_m=tuple(float(value) for value in section["position_m"]),
        orientation_quat=tuple(float(value) for value in section["orientation_quat"]),
    )


# --- ortak ----------------------------------------------------------------


def _read(path: Path, key: str) -> Optional[dict]:
    if not path.is_file():
        return None
    with path.open("r", encoding="utf-8") as file:
        content = yaml.safe_load(file)
    if not isinstance(content, dict) or key not in content:
        raise settings.SettingsError(f"kalibrasyon dosyasi bozuk: {path} ({key} yok)")
    return content[key]


# --- seans başı kontrolün referansı --------------------------------------


def write_check_reference(
    records: list[dict],
    hand_eye_residual_m: float,
    path: Optional[Path] = None,
) -> Path:
    """Kontrol pozlarını ve o pozlarda ÖLÇÜLEN işaret pozunu diske yazar.

    Her kayıt bir sözlüktür::

        {"camera_pose_in_world": Poz, "marker_pose_in_world": Poz}

    Kamera pozu da yazılır çünkü kontrol AYNI yerlerden bakmak zorunda: başka
    bir açıdan ölçülen sapma, kaymayı değil bakış geometrisini gösterir.
    Poz üretecinin (app/calibrate_intrinsics.py kamera_pozlari) yarın değişmesi
    kontrolü bozmasın diye pozlar üretilmez, KAYDEDİLİR.

    `hand_eye_residual_m` kalibrasyonun kendi saçılmasıdır ve eşiğin dayanağıdır:
    kontrol eşiği bu sayının katıdır (config/cell.yaml calibration.check),
    uydurulmuş bir sayı değil.
    """
    path = path or (calib_root() / CHECK_FILE)
    path.parent.mkdir(parents=True, exist_ok=True)
    lines = [
        "# Seans başı kalibrasyon kontrolünün referansı — PROJE.md §9.",
        "# app/calibrate_hand_eye.py --write üretti, ELLE DÜZENLENMEZ.",
        "#",
        "# Bu dosya bir TASARIM değil bir ÖLÇÜMDÜR: kalibrasyonun koşulduğu gün",
        "# işaretin nerede göründüğü. Kontrol bugünkü ölçümü buna karşı",
        "# karşılaştırır; fark büyümüşse MEKANİK oynamıştır (§9).",
        "check_reference:",
        f"  hand_eye_residual_m: {hand_eye_residual_m:.8f}",
        f"  pose_count: {len(records)}",
        "  poses:",
    ]
    for record in records:
        for name in ("camera_pose_in_world", "marker_pose_in_world"):
            pose = record[name]
            prefix = "    - " if name == "camera_pose_in_world" else "      "
            lines.append(f"{prefix}{name}:")
            lines.append(
                "        position_m: [" + ", ".join(f"{d:.8f}" for d in pose.position_m) + "]"
            )
            lines.append(
                "        orientation_quat: ["
                + ", ".join(f"{d:.8f}" for d in pose.orientation_quat)
                + "]"
            )
    lines.append("")
    path.write_text("\n".join(lines), encoding="utf-8")
    return path


def read_check_reference(path: Optional[Path] = None) -> Optional[dict]:
    """Kontrol referansını okur; dosya yoksa None.

    None dönmesi "kontrol geçti" DEĞİLDİR ve çağıran taraf bunu böyle
    yorumlamak zorundadır: referansı olmayan bir kontrol hiçbir şey ölçmez.
    Modül başlığındaki kural burada da geçerli — kalibre edilmemiş bir
    sistemle ölçüm yapmak, ölçüm yapmamaktan kötüdür.
    """
    section = _read(path or (calib_root() / CHECK_FILE), "check_reference")
    if section is None:
        return None
    return {
        "hand_eye_residual_m": float(section["hand_eye_residual_m"]),
        "poses": [
            {
                "camera_pose_in_world": _read_pose(record["camera_pose_in_world"]),
                "marker_pose_in_world": _read_pose(record["marker_pose_in_world"]),
            }
            for record in section["poses"]
        ],
    }


def _read_pose(record: dict) -> Pose:
    return Pose(
        position_m=tuple(float(d) for d in record["position_m"]),
        orientation_quat=tuple(float(d) for d in record["orientation_quat"]),
    )


# --- tahtanın geometrisi --------------------------------------------------


def object_points(calib_cfg: dict) -> "np.ndarray":
    """İç köşelerin TAHTA çerçevesindeki 3B konumları (z = 0).

    cv2.calibrateCamera / solvePnP'nin beklediği düzen: satır satır, (0,0)
    köşesinden başlayarak. Bu sıralama findChessboardCorners'ın döndürdüğü
    sırayla eşleşmek zorundadır; ikisi ayrışırsa kalibrasyon sessizce yanlış
    çıkar ve hata piksel değil METRE mertebesinde olur.

    ORTAK YERDE DURMASININ SEBEBİ BU CÜMLE. Hesap 2026-09-06'ya kadar iki
    yerdeydi (sim/scene.py ve seans kontrolü); ikisinin ayrışması yukarıdaki
    hatayı üretirdi ve hiçbir test yakalamazdı — çünkü her iki taraf da kendi
    içinde tutarlı kalırdı.

    Simülasyondaki tahta nesnesi bunu kendi ayarından çağırır; gerçek hücrede
    tahta nesnesi YOKTUR (operatör masaya koyar) ve ölçüm araçları aynı
    fonksiyonu doğrudan çağırır.
    """
    col, row = (int(value) for value in settings.get(calib_cfg, "inner_corners"))
    square_m = float(settings.get(calib_cfg, "square_m"))
    points = np.zeros((col * row, 3), dtype=np.float32)
    points[:, :2] = np.mgrid[0:col, 0:row].T.reshape(-1, 2)
    return points * square_m
