"""Görev zarfından kol geometrisini türetir — Faz 8 adım 8.3.

**Erişim bir girdi değil, bu betiğin çıktısıdır.** Sabitlenen şey görevdir:
parçanın delik örüntüsü, operatörün elle koyma toleransı, kameranın görüş
açısı ve kenar payı, gövdenin plakaya çarpmama şartı. Uzuv uzunlukları ve
eklem aralıkları bunlardan geriye doğru çözülür.

NEDEN BÖYLE: 0.34 m rakamı daha önce hücre yerleşiminden türetilmişti ve o
yerleşim (robot zeminde, masa 30 cm yüksekte) kolu gereksiz uzun istiyordu.
Aynı görev, taban doğru yerleştirilince çok daha kısa bir kolla yapılıyor —
bu betik ikisini yan yana ölçer.

Çıktısı config/kol_tasarimi.yaml'ın `kol:` bölümüne yazılır. tests/test_design.py
oradaki sayıların bu betiğin bugün ürettikleriyle aynı olduğunu doğrular, yani
elle düzenlenip sürüklenemezler.

Koşumu:  .venv/bin/python app/derive_design.py
         .venv/bin/python app/derive_design.py --part parts/plaka.yaml
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path
from typing import Any, Sequence

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from common import settings  # noqa: E402
from driver.base import Pose  # noqa: E402
from kinematics.analytic import AXIS_COUNT, ArmGeometry, inverse  # noqa: E402

JOINT_NAMES = ("j1", "j2", "j3", "j4", "j5")


def _angle_difference(left_side: float, right_side: float) -> float:
    """İki açı arasındaki en kısa fark, (-pi, pi]."""
    return (left_side - right_side + math.pi) % (2.0 * math.pi) - math.pi


# --- görev zarfı ----------------------------------------------------------


def hole_envelope_m(part_cfg: dict[str, Any]) -> tuple[float, float]:
    """Delik MERKEZLERİNİN kaplayabildiği alanın yarı-ölçüleri (x, y).

    Plakanın dış konturu değil delik örüntüsü ölçülür: kameranın görmesi
    gereken şey deliklerdir. Bu ayrım ölçülmüş bir farktır — bugünkü
    tarama_merkez pozunda dış kontura göre hesap kareye SIĞMIYOR görünürken
    delik örüntüsüne göre 59.9 px pay çıkıyor ve ölçülen değer 59.0 px.
    """
    grid = settings.get(part_cfg, "parca.delikler.izgara")
    pattern_x = float(settings.get(grid, "sutun_araligi_m")) * (
        int(settings.get(grid, "sutun")) - 1
    )
    pattern_y = float(settings.get(grid, "satir_araligi_m")) * (
        int(settings.get(grid, "satir")) - 1
    )
    yaw = max(abs(a) for a in settings.get(part_cfg, "parca.yonelim_onceli.yaw_araligi_rad"))
    travel_x, travel_y = placement_widths_m(part_cfg)
    c, s = math.cos(yaw), math.sin(yaw)
    return (
        (pattern_x * c + pattern_y * s + travel_x) / 2.0,
        (pattern_x * s + pattern_y * c + travel_y) / 2.0,
    )


def plate_envelope_half_x_m(part_cfg: dict[str, Any]) -> float:
    """Plakanın DIŞ KONTURUNUN x yönünde kapladığı yarı-ölçü.

    Gövdenin nereye konamayacağını bu belirler: kamera delikleri görür ama
    taban sütunu plakanın kendisine çarpar.
    """
    bx, by, _ = settings.get(part_cfg, "parca.govde.boyut_m")
    yaw = max(abs(a) for a in settings.get(part_cfg, "parca.yonelim_onceli.yaw_araligi_rad"))
    travel_x, _ = placement_widths_m(part_cfg)
    return (float(bx) * math.cos(yaw) + float(by) * math.sin(yaw) + travel_x) / 2.0


def placement_widths_m(part_cfg: dict[str, Any]) -> tuple[float, float]:
    """Operatörün elle koyma toleransı — aralığın GENİŞLİĞİ, yeri değil.

    Yeri hücrenin bilgisidir ve bu betiğin çıktısından gelir; genişliği
    parçanın/işin bilgisidir ve girdidir.
    """
    rand = settings.get(part_cfg, "simulasyon.yerlesim.rastgele")
    x0, x1 = settings.get(rand, "x_araligi_m")
    y0, y1 = settings.get(rand, "y_araligi_m")
    return (abs(float(x1) - float(x0)), abs(float(y1) - float(y0)))


# --- kamera ---------------------------------------------------------------


def camera_distance_m(
    half_x: float, half_y: float, cell_cfg: dict[str, Any], margin_px: float
) -> float:
    """Zarfın tamamı kenar payıyla kareye sığsın diye gereken bakış mesafesi.

    Kısıt kamera yaw'ından bağımsız uygulanır: zarfın ÇEVREL YARIÇAPI her iki
    görüntü ekseninde de paya sığmalı. Gerekçesi kol_tasarimi.yaml'da.
    """
    height = int(settings.get(cell_cfg, "kamera.cozunurluk.yukseklik"))
    fov_vertical = math.radians(float(settings.get(cell_cfg, "kamera.gorus_acisi_dikey_derece")))
    half_vertical = math.tan(fov_vertical / 2.0)
    usable = (height / 2.0 - margin_px) / (height / 2.0)
    return math.hypot(half_x, half_y) / (half_vertical * usable)


def scale_mm_px(distance_m: float, cell_cfg: dict[str, Any]) -> float:
    height = int(settings.get(cell_cfg, "kamera.cozunurluk.yukseklik"))
    fov_vertical = math.radians(float(settings.get(cell_cfg, "kamera.gorus_acisi_dikey_derece")))
    return 2.0 * distance_m * math.tan(fov_vertical / 2.0) / height * 1000.0


# --- kolun ulaşması gereken nokta bulutu ----------------------------------


def tcp_cloud(
    half_x: float,
    half_y: float,
    camera_d: float,
    design: dict[str, Any],
    approach_m: float,
) -> list[tuple[float, float, float]]:
    """TCP'nin gitmesi gereken noktalar, ZARF MERKEZİNE göre. z=0 plaka yüzeyi.

    Üç küme: iniş (yüzeyde), yaklaşma (yüzeyin üstünde) ve tarama. Tarama
    noktaları bir ÇEMBERDİR, tek nokta değil: kamera braketi alet ekseninin
    yanındadır, dolayısıyla kamera zarf merkezinde dururken TCP braket
    yarıçapı kadar yanda olur ve nerede olduğu alet yaw'ına bağlıdır. Yaw
    henüz seçilmediği için bütün çember istenir.
    """
    r_lateral = float(settings.get(design, "kamera_braketi.yanal_yaricap_m"))
    back_pose = float(settings.get(design, "kamera_braketi.eksenel_geri_m"))
    points = []
    for sx in (-1, 0, 1):
        for sy in (-1, 0, 1):
            points.append((sx * half_x, sy * half_y, 0.0))
            points.append((sx * half_x, sy * half_y, approach_m))
    scan_z = camera_d - back_pose
    for k in range(24):
        a = 2.0 * math.pi * k / 24.0
        points.append((-r_lateral * math.cos(a), -r_lateral * math.sin(a), scan_z))
    return points


def solve_placement(
    points: Sequence[tuple[float, float, float]],
    plate_half_x: float,
    design: dict[str, Any],
) -> dict[str, float] | None:
    """Tabanı tarayıp en KISA kolu veren yerleşimi bulur.

    Değişkenler: tabanın zarf merkezine yatay uzaklığı (Rc) ve omuz yüksekliği.
    Kısıtlar fizikseldir: taban sütunu plakaya çarpamaz, hiçbir hedef ölü
    silindirin içinde olamaz, her hedef omuzdan erişim bandında durmalı.

    DİKKAT — ÖLÇÜLEN NOKTA TCP DEĞİL BİLEKTİR. İki uzuvlu bölümün (üst kol +
    ön kol) ulaşması gereken yer J4 eksenidir; bilek uzuvu oradan TCP'ye
    uzanır. Alet dik aşağı baktığı için bilek noktası TCP'nin bilek uzunluğu
    kadar ÜSTÜNDEDİR, yani omuza TCP'den daha UZAKTIR. İlk sürüm bunu
    atlamıştı ve türetilen kol iki noktaya yetişemiyordu; hata betiğin kendi
    tutarlılık kontrolünde yakalandı.
    """
    r_body = float(settings.get(design, "yerlesim.govde_yaricapi_m"))
    clearance = float(settings.get(design, "yerlesim.govde_plaka_boslugu_m"))
    z_base = float(settings.get(design, "yerlesim.asgari_omuz_yuksekligi_m"))
    wrist = float(settings.get(design, "uzuvlar.bilek_m"))
    lower = float(settings.get(design, "erisim_bandi.alt_oran"))
    upper = float(settings.get(design, "erisim_bandi.ust_oran"))

    # Alet dik aşağı: bilek noktası TCP'nin bilek uzunluğu kadar üstünde.
    wrists = [(p[0], p[1], p[2] + wrist) for p in points]

    rc_min = plate_half_x + r_body + clearance
    best: dict[str, float] | None = None
    for i in range(0, 260):
        rc = rc_min + i * 0.002
        for j in range(0, 160):
            zs = z_base + j * 0.002
            shoulder = (-rc, 0.0, zs)
            dist_value = [math.dist(w, shoulder) for w in wrists]
            horizontal = [math.hypot(p[0] - shoulder[0], p[1] - shoulder[1]) for p in points]
            two_link = max(dist_value) / upper          # ust_kol + on_kol
            if min(dist_value) < lower * two_link:
                continue
            if min(horizontal) < r_body:
                continue
            if best is None or two_link < best["iki_uzuv_m"]:
                best = {
                    "iki_uzuv_m": two_link,
                    "erisim_m": two_link + wrist,
                    "taban_uzakligi_m": rc,
                    "omuz_yuksekligi_m": zs,
                    "en_yakin_m": min(dist_value),
                    "en_uzak_m": max(dist_value),
                }
    return best


# --- uzuvlara bölme ve eklem aralıkları -----------------------------------


def split_into_links(
    two_link_m: float, shoulder_height_m: float, design: dict[str, Any]
) -> ArmGeometry:
    wrist = float(settings.get(design, "uzuvlar.bilek_m"))
    ratio = float(settings.get(design, "uzuvlar.ust_on_kol_orani"))
    step = float(settings.get(design, "uzuvlar.yuvarlama_m"))
    remaining = two_link_m
    forearm = remaining / (1.0 + ratio)
    upper_arm = remaining - forearm

    def round_to(value: float) -> float:
        return round(round(value / step) * step, 6)

    return ArmGeometry(
        pedestal_m=round_to(shoulder_height_m),
        upper_arm_m=round_to(upper_arm),
        forearm_m=round_to(forearm),
        wrist_m=round_to(wrist),
    )


def joint_ranges(
    geom: ArmGeometry,
    points: Sequence[tuple[float, float, float]],
    base_distance_m: float,
    design: dict[str, Any],
    position_margin_ratio: float = 1.0,
) -> list[tuple[float, float]]:
    """Bulutun tamamına ulaşmak için gereken eklem aralıklarını ÖLÇER.

    Her nokta için hedef poz kurulur (alet dik aşağı, yaw kolun uzanma
    yönünde — skills/motion.py'nin kullandığı sözleşmenin aynısı), kapalı
    form çözülür ve kolun fiilen kullanacağı dal seçilir. Limitler bu ölçülen
    aralığın üstüne pay konarak yazılır; ters yönde, önce limit yazıp sonra
    ölçüme uydurmak sayı uydurmak olurdu.
    """
    margin = float(settings.get(design, "eklem_payi.aci_payi_rad"))
    j5_min = float(settings.get(design, "eklem_payi.j5_asgari_rad"))

    # DAL POLİTİKASI — ölçüm ancak tek bir dal üzerinden anlamlıdır.
    # Kapalı form her hedef için dört dal döndürür (2 taban yönü x 2 dirsek).
    # Noktadan noktaya dal değiştirilirse ölçülen "aralık" iki ayrı duruş
    # ailesinin birleşimi olur ve gereğinden çok geniş çıkar (ölçüldü: j3
    # 86 derece yerine 289 derece).
    #
    # Seçilen: kol ÖNE uzanır (q1 = hedefin azimutu) ve dirsek TEK YÖNE
    # kırılır (q3 >= 0). Ötekinde (q3 <= 0) j2 [99.5, 188.9] derece çıkıyor,
    # yani üst kol tabanın arkasına devriliyor — aynı noktalara ulaşır ama
    # gövdeyi süpürür.
    at_least = [math.inf] * AXIS_COUNT
    most = [-math.inf] * AXIS_COUNT
    unreachable_count = 0
    for px, py, pz in points:
        # Zarf merkezi tabandan +x yönünde taban_uzakligi_m kadar uzakta.
        x = px + base_distance_m
        y = py
        yaw = math.atan2(y, x)
        target = Pose.from_rpy([x, y, pz], [math.pi, 0.0, yaw])
        chosen = None
        for solution in inverse(geom, target):
            reaching_forward = abs(_angle_difference(solution[0], yaw)) < 1e-6
            if reaching_forward and solution[2] >= 0.0:
                chosen = solution
                break
        if chosen is None:
            unreachable_count += 1
            continue
        for idx, angle in enumerate(chosen):
            at_least[idx] = min(at_least[idx], angle)
            most[idx] = max(most[idx], angle)

    if unreachable_count:
        raise SystemExit(
            f"HATA: {unreachable_count} nokta secilen dalda cozulemedi. "
            "Uzuv uzunluklari ya da yerlesim tutarsiz."
        )

    # SÜRÜCÜNÜN PAYI GERİ ALINIR. config/robot.yaml'daki limitler.konum_pay_orani
    # (0.98) URDF limitlerini sıfıra doğru daraltır; yani URDF'e yazılan sayı
    # fiilen kullanılabilen sayı DEĞİLDİR. Bölmezsek türetilmiş limit sessizce
    # %2 kırpılır ve ölçülen çalışma aralığının kenarı dışarıda kalır.
    #
    # ÖLÇÜLDÜ, teorik değil: `tarama_yan` pozu j4'ten 105.1 derece istiyor;
    # türetilen URDF limiti 105.5 dereceydi ve 0.98 ile 103.4'e inince poz
    # çözümsüz kaldı. Test "tarama basarisiz: varilamadi" diyordu ve sebebi
    # ayar dosyasının hiçbir yerinde görünmüyordu.
    limits = []
    for idx in range(AXIS_COUNT):
        lower, upper = at_least[idx] - margin, most[idx] + margin
        if JOINT_NAMES[idx] == "j5":
            lower, upper = min(lower, -j5_min), max(upper, j5_min)
        limits.append(
            (round(lower / position_margin_ratio, 4), round(upper / position_margin_ratio, 4))
        )
    return limits


# --- rapor ----------------------------------------------------------------


def derive(
    design_cfg: dict[str, Any],
    cell_cfg: dict[str, Any],
    scenario_cfg: dict[str, Any],
    robot_cfg: dict[str, Any] | None = None,
) -> dict[str, Any]:
    design = settings.get(design_cfg, "tasarim")
    part_cfg = settings.load(str(settings.get(design, "parca_dosyasi")))
    margin_px = float(settings.get(design, "gorus.asgari_kenar_payi_piksel"))
    approach = float(
        settings.get(scenario_cfg, "senaryo.adimlar")[1]["her_hedefte"]["yaklasma_yuksekligi_m"]
    )

    half_x, half_y = hole_envelope_m(part_cfg)
    camera_d = camera_distance_m(half_x, half_y, cell_cfg, margin_px)
    points = tcp_cloud(half_x, half_y, camera_d, design, approach)
    layout_math = solve_placement(points, plate_envelope_half_x_m(part_cfg), design)
    if layout_math is None:
        raise SystemExit("HATA: kisitlari saglayan bir yerlesim bulunamadi.")

    geom = split_into_links(layout_math["iki_uzuv_m"], layout_math["omuz_yuksekligi_m"], design)
    margin_ratio = (
        float(settings.get(robot_cfg, "limitler.konum_pay_orani")) if robot_cfg else 1.0
    )
    limits = joint_ranges(
        geom, points, layout_math["taban_uzakligi_m"], design, margin_ratio
    )
    return {
        "zarf_yari_m": (half_x, half_y),
        "kamera_mesafesi_m": camera_d,
        "olcek_mm_px": scale_mm_px(camera_d, cell_cfg),
        "yerlesim": layout_math,
        "geometri": geom,
        "limitler_rad": limits,
        "yaklasma_m": approach,
    }


def print_report(result: dict[str, Any]) -> None:
    half_x, half_y = result["zarf_yari_m"]
    y = result["yerlesim"]
    g: ArmGeometry = result["geometri"]
    print("--- gorev zarfi ---")
    print(f"  delik zarfi (yari)      : {half_x*1000:.1f} x {half_y*1000:.1f} mm")
    print(f"  kamera bakis mesafesi   : {result['kamera_mesafesi_m']:.3f} m")
    print(f"  olcek                   : {result['olcek_mm_px']:.3f} mm/piksel")
    print("--- yerlesim (turetildi) ---")
    print(f"  taban -> zarf merkezi   : {y['taban_uzakligi_m']:.3f} m")
    print(f"  omuz yuksekligi         : {y['omuz_yuksekligi_m']:.3f} m (calisma yuzeyinin ustunde)")
    print(f"  omuz -> bilek, en yakin : {y['en_yakin_m']:.3f} m")
    print(f"  omuz -> bilek, en uzak  : {y['en_uzak_m']:.3f} m")
    print(
        f"  iki uzuv bandi kullanimi: {y['en_yakin_m']/y['iki_uzuv_m']:.3f}"
        f" .. {y['en_uzak_m']/y['iki_uzuv_m']:.3f}"
    )
    print("--- kol (turetildi) ---")
    print(f"  ERISIM                  : {g.reach_m:.3f} m")
    print(f"  kaide  (taban -> J2)    : {g.pedestal_m:.3f} m")
    print(f"  ust kol (J2 -> J3)      : {g.upper_arm_m:.3f} m")
    print(f"  on kol  (J3 -> J4)      : {g.forearm_m:.3f} m")
    print(f"  bilek   (J4 -> tool0)   : {g.wrist_m:.3f} m")
    print("--- eklem araliklari (olculdu + pay, surucu payi geri alinmis) ---")
    for name, (lower, upper) in zip(JOINT_NAMES, result["limitler_rad"]):
        print(
            f"  {name}: [{lower:+.4f}, {upper:+.4f}] rad  = "
            f" [{math.degrees(lower):+7.1f}, {math.degrees(upper):+7.1f}] derece"
        )


def main() -> int:
    parser = argparse.ArgumentParser(description="Gorev zarfindan kol geometrisi turetir")
    parser.add_argument("--design", default="kol_tasarimi.yaml")
    parser.add_argument("--cell", default="cell.yaml")
    parser.add_argument("--scenario", default="senaryo/delik_dolasma.yaml")
    parser.add_argument("--robot", default="robot.yaml")
    parser.add_argument(
        "--part",
        default=None,
        help="tasarim dosyasindaki parcayi gecersiz kilar (karsilastirma icin)",
    )
    options = parser.parse_args()

    design_cfg = settings.load(options.design)
    if options.part is not None:
        design_cfg["tasarim"]["parca_dosyasi"] = options.part
        print(f"(parca gecersiz kilindi: {options.part})")

    result = derive(
        design_cfg,
        settings.load(options.cell),
        settings.load(options.scenario),
        settings.load(options.robot),
    )
    print_report(result)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
