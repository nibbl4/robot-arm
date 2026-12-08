"""config/kol_tasarimi.yaml -> urdf/kol.urdf üreticisi.

NEDEN ÜRETİLİYOR. docs/CODING_RULES.md: "Kodda sabit sayı olmaz; hepsi config/ altındaki
YAML dosyalarında." Elle yazılmış bir URDF tam olarak bunun ihlalidir — ve
daha kötüsü, aynı uzuv uzunluğunu hem URDF'te hem tasarım dosyasında tutar.
İki yerde duran sayı er geç ayrışır. xacro seçenek değil: ROS 2 kullanmıyoruz.

Üretilen dosya DEPOYA GİRER. Sebep: PyBullet onu okuyor ve CI'ın her koşuda
üretici çalıştırmak zorunda kalması gereksiz bir bağımlılık olurdu. Elle
düzenlenmesini engelleyen şey tests/test_urdf.py'dir: üreticinin bugünkü
çıktısı depodaki dosyayla birebir aynı olmak zorunda.

ATALETLER TÜRETİLİR, UYDURULMAZ. Her uzuv bir primitif (kutu ya da silindir)
olarak modellenir, kütlesi hacim x etkin yoğunluktur, ataleti primitifin
kapalı form ataletidir. Motorlar NOKTA KÜTLE olarak eklenir ve birleşik atalet
paralel eksen teoremiyle bulunur. Faz 12'de CAD çıkınca ölçülen değerlerle
değiştirilecek (PROJE.md §8).

MOTORUN DURDUĞU YER SÜRDÜĞÜ EKLEMDEN AYRIDIR ve config'den gelir
(tasarim.tahrik.motor_yerlesimi). 2026-09-07'ye kadar her motor sürdüğü
eklemin merkezindeydi; PROJE.md §5 ise "motorlar mümkün olduğunca tabana
yakın, kayış redüksiyonla sürülür" diyor. Bir uzvun başlangıcında birden çok
motor toplanabilir — uzaktan sürmenin bütün anlamı budur.

BİLEK TİPİ:
  pr  -> J4 pitch + J5 roll             = 5 eksen (bugün inşa edilen)
  rpr -> J4 roll + J5 pitch + J6 roll   = 6 eksen (küresel bilek)

Koşumu:  .venv/bin/python -m kinematics.generate_urdf          (ekrana basar)
         .venv/bin/python -m kinematics.generate_urdf --write    (urdf/kol.urdf)
"""

from __future__ import annotations

import argparse
import math
from typing import Any, Sequence

from common import settings

OUTPUT_PATH = "urdf/kol.urdf"

# tool0 ve link_5 arasındaki sabit dönme. Keyfi DEĞİLDİR — kinematics/analytic.py
# modül açıklamasına bakınız: onsuz "alet yaw'ı kolun uzanma yönünde" hâli
# J5'i limit ucuna, bu sabitle aralığın ortasına düşürüyor.
FLANGE_RPY = (0.0, 0.0, math.pi)


class UrdfError(Exception):
    """Tasarım dosyası URDF'e çevrilemedi."""


# --- atalet ---------------------------------------------------------------


def _box_inertia(mass: float, dimensions: Sequence[float]) -> tuple[float, float, float]:
    x, y, z = (float(o) for o in dimensions)
    k = mass / 12.0
    return (k * (y * y + z * z), k * (x * x + z * z), k * (x * x + y * y))


def _cylinder_inertia(mass: float, radius: float, length: float) -> tuple[float, float, float]:
    horizontal = mass * (3.0 * radius * radius + length * length) / 12.0
    return (horizontal, horizontal, mass * radius * radius / 2.0)


def _combine(
    body_mass: float,
    body_center_z: float,
    body_inertia: tuple[float, float, float],
    point_mass: float,
    point_z: float,
) -> tuple[float, float, tuple[float, float, float]]:
    """Gövde + uzvun başlangıcındaki motor nokta kütlesi. Paralel eksen teoremi.

    Uzuvlar z ekseni boyunca uzandığı için birleşik ağırlık merkezi de z
    üzerindedir; kayma yalnız x ve y ataletlerini büyütür.
    """
    total = body_mass + point_mass
    if total <= 0.0:
        return (0.0, 0.0, (0.0, 0.0, 0.0))
    center = (body_mass * body_center_z + point_mass * point_z) / total
    ixx, iyy, izz = body_inertia
    ixx += body_mass * (body_center_z - center) ** 2
    iyy += body_mass * (body_center_z - center) ** 2
    ixx += point_mass * (point_z - center) ** 2
    iyy += point_mass * (point_z - center) ** 2
    return (total, center, (ixx, iyy, izz))


def _motor_point_masses(
    expected: Sequence[str],
    placement_cfg: dict[str, Any],
    motor: float,
    wrist_motor: float,
) -> dict[str, float]:
    """Her uzvun BAŞLANGICINDA biriken motor nokta kütlesi.

    Anahtar URDF uzuv adıdır ve link_N = jN'in sürdüğü uzuvdur. Bir uzuvda
    birden çok motor toplanabilir; uzaktan sürmenin bütün anlamı budur.

    İki kural sınanır ve ikisi de fizikseldir:
      - adı verilen eklem var olmalı (yazım hatası sessizce kimliğe düşmesin),
      - motor süreceği eklemin ÖTESİNDE duramaz. "j2: j4" demek, J2'yi süren
        motorun J2'nin taşıdığı bir uzva monte edilmesi demektir; o motor
        kendini kaldırmaya çalışırdı.
    """
    order = {name: i for i, name in enumerate(expected)}
    masses = {f"link_{i + 1}": 0.0 for i in range(len(expected))}
    for driven in expected:
        seated = str(settings.get(placement_cfg, driven))
        if seated not in order:
            raise UrdfError(
                f"motor_yerlesimi.{driven}: bilinmeyen eklem {seated!r} "
                f"(secenekler: {', '.join(expected)})"
            )
        if order[seated] > order[driven]:
            raise UrdfError(
                f"motor_yerlesimi.{driven}: motor {seated} cercevesinde duramaz, "
                f"surdugu eklemin OTESINDE kalir"
            )
        # Bilek eksenleri daha hafif tahrik edilir (govde.bilek_motor_kutlesi_kg);
        # hangi motorun takildigi SURULEN eklemin isidir, motorun nerede
        # oturduguyla ilgisi yok.
        masses[f"link_{order[seated] + 1}"] += motor if order[driven] < 3 else wrist_motor
    return masses


def _drive_limits(
    expected: Sequence[str], drive_cfg: dict[str, Any]
) -> dict[str, tuple[float, float]]:
    """Eklem başına (hız rad/s, kuvvet Nm) — motordan ve redüksiyondan TÜRETİLİR.

    2026-09-07'ye kadar bu ikisi elle yazılmış iki BAĞIMSIZ sayıydı. Oysa
    aynı fiziksel seçimden gelirler ve ZIT yönde hareket ederler: aynı
    motordan daha çok tork almak, aynı oranda hız kaybetmektir. Ayrı sayılar
    olarak birbiriyle çelişen bir çift yazılabiliyordu ve hiçbir şey itiraz
    etmezdi (config/kol_tasarimi.yaml, tahrik bloğu).

        kuvvet(j) = yuvarla(motor_tork_nm * reduksiyon[j])
        hiz(j)    = min(yuvarla(2*pi * motor_azami_tur_s / reduksiyon[j]),
                        azami_hiz_siniri_rad_s)

    Hız sınırı ÖLÇÜLMEMİŞ bir marjdır ve ayar dosyasında öyle işaretlidir;
    burada uygulanıyor, savunulmuyor.
    """
    motor_nm = float(settings.get(drive_cfg, "motor_tork_nm"))
    turn_s = float(settings.get(drive_cfg, "motor_azami_tur_s"))
    step_nm = float(settings.get(drive_cfg, "yuvarlama_nm"))
    step_rad_s = float(settings.get(drive_cfg, "yuvarlama_rad_s"))
    speed_limit = float(settings.get(drive_cfg, "azami_hiz_siniri_rad_s"))
    gear_ratio = settings.get(drive_cfg, "reduksiyon")

    def round_to(value: float, step: float) -> float:
        return round(round(value / step) * step, 6)

    limits: dict[str, tuple[float, float]] = {}
    for name in expected:
        ratio = float(settings.get(gear_ratio, name))
        if ratio <= 0.0:
            raise UrdfError(f"tahrik.reduksiyon.{name}: oran pozitif olmali, {ratio} verildi")
        effort = round_to(motor_nm * ratio, step_nm)
        speed = min(round_to(2.0 * math.pi * turn_s / ratio, step_rad_s), speed_limit)
        if effort <= 0.0 or speed <= 0.0:
            raise UrdfError(
                f"{name}: turetilen tahrik sifira yuvarlandi "
                f"(kuvvet {effort} Nm, hiz {speed} rad/s); yuvarlama adimi cok kaba"
            )
        limits[name] = (speed, effort)
    return limits


# --- XML parçaları --------------------------------------------------------


def _number(value: float) -> str:
    return f"{value:.9g}"


def _triple(values: Sequence[float]) -> str:
    return " ".join(_number(float(d)) for d in values)


def _inertia_block(mass: float, center_z: float, inertia: tuple[float, float, float]) -> str:
    ixx, iyy, izz = inertia
    return (
        f'    <inertial>\n'
        f'      <origin xyz="0 0 {_number(center_z)}" rpy="0 0 0"/>\n'
        f'      <mass value="{_number(mass)}"/>\n'
        f'      <inertia ixx="{_number(ixx)}" ixy="0" ixz="0" '
        f'iyy="{_number(iyy)}" iyz="0" izz="{_number(izz)}"/>\n'
        f'    </inertial>\n'
    )


def _shape_block(label: str, shape: str, center_z: float, color: str | None = None) -> str:
    color_line = f'      <material name="{color}"/>\n' if color else ""
    return (
        f'    <{label}>\n'
        f'      <origin xyz="0 0 {_number(center_z)}" rpy="0 0 0"/>\n'
        f'      <geometry>{shape}</geometry>\n'
        f'{color_line}'
        f'    </{label}>\n'
    )


def _empty_inertia(name: str) -> str:
    """Kütlesiz çerçeve uzvu — açıkça sıfır, boş değil.

    base_link ve tool0 fiziksel gövde değil çerçevedir. Boş <link> bırakmak
    PyBullet'te 1 kg'a dönüşür (yukarıdaki nota bakınız).
    """
    return (
        f'  <link name="{name}">\n'
        f'    <inertial>\n'
        f'      <origin xyz="0 0 0" rpy="0 0 0"/>\n'
        f'      <mass value="0"/>\n'
        f'      <inertia ixx="0" ixy="0" ixz="0" iyy="0" iyz="0" izz="0"/>\n'
        f'    </inertial>\n'
        f'  </link>\n'
    )


def _box_link(name: str, dimensions: Sequence[float], length: float, mass: float,
               inertia: tuple[float, float, float], center_z: float, color: str) -> str:
    shape = f'<box size="{_triple(dimensions[:2])} {_number(length)}"/>'
    return (
        f'  <link name="{name}">\n'
        + _inertia_block(mass, center_z, inertia)
        + _shape_block("visual", shape, length / 2.0, color)
        + _shape_block("collision", shape, length / 2.0)
        + '  </link>\n'
    )


def _cylinder_link(name: str, radius: float, length: float, mass: float,
                   inertia: tuple[float, float, float], center_z: float, color: str) -> str:
    shape = f'<cylinder radius="{_number(radius)}" length="{_number(length)}"/>'
    return (
        f'  <link name="{name}">\n'
        + _inertia_block(mass, center_z, inertia)
        + _shape_block("visual", shape, length / 2.0, color)
        + _shape_block("collision", shape, length / 2.0)
        + '  </link>\n'
    )


def _joint(name: str, upper: str, lower: str, xyz: Sequence[float], axis: Sequence[float],
           lower_limit: float, upper_limit: float, speed: float, effort: float,
           rpy: Sequence[float] = (0.0, 0.0, 0.0)) -> str:
    return (
        f'  <joint name="{name}" type="revolute">\n'
        f'    <parent link="{upper}"/>\n'
        f'    <child link="{lower}"/>\n'
        f'    <origin xyz="{_triple(xyz)}" rpy="{_triple(rpy)}"/>\n'
        f'    <axis xyz="{_triple(axis)}"/>\n'
        f'    <limit lower="{_number(lower_limit)}" upper="{_number(upper_limit)}" '
        f'velocity="{_number(speed)}" effort="{_number(effort)}"/>\n'
        f'  </joint>\n'
    )


# --- kamera braketi -------------------------------------------------------


def _camera_bracket(bracket_cfg: dict[str, Any]) -> str:
    """Kamera gövdesinin kaba kutusu — tool0'a cıvatalı.

    NEDEN ROBOTUN TARİFİNDE: braket flanşa cıvatalıdır, alete değil. Alet
    değiştiğinde kamera kıpırdamaz (driver/base.py'deki flans_pozu / uc_pozu
    ayrımının sebebi de budur). Bu yüzden alet geometrisi config/tools/*.yaml'da
    kalırken braket URDF'e girer.

    ÇERÇEVE: eklem başlangıcı config/cell.yaml'daki
    kamera.ucta.ofset_flans_cercevesinde ile AYNI sayıdır ve AYNI çerçevededir
    (tool0'daki sabit Rz(pi) zaten uygulanmış durumda). İki dosyada duran aynı
    sayıyı tests/test_cell_layout.py birbirine bağlar; ayrışırsa kamera
    modelde bir yerde, URDF'te başka yerde olur ve hiçbir şey patlamaz.

    KUTUNUN MERKEZİ MERCEK NOKTASIDIR — Faz 8 ve Faz 10 adım 0'daki bütün
    braket boşluk ölçümlerinin varsaydığı düzen (config/kol_tasarimi.yaml,
    kamera_braketi.govde_boyut_m açıklaması). Boyut sırası [radyal, yanal,
    eksenel], yani tool çerçevesinde x, y, z.

    GÖRSEL GÖVDE YOK, YALNIZ ÇARPIŞMA. Ölçülmüş bir arızadır, tercih değil:
    kameranın kendi origin'i tam bu kutunun merkezindedir, yani görsel gövde
    konsaydı kamera kendi mesh'inin İÇİNDE kalırdı. TinyRenderer'ın Linux
    derlemesi o düzende getCameraImage'da kilitleniyor — CI'ı 20 dakika
    donduran arıza buydu ve yakın düzlemi 0.05 -> 0.15 m büyütmek ÇÖZMEMİŞTİ
    (PROJE.md §3). Çarpışma gövdesi oluşturucuya görünmez, bu yüzden güvenli.

    KÜTLE 2026-09-06'da (Faz 10 adım 1c) eklendi. Ondan önce braket yalnızca
    app/measure_collision.py'nin ölçüm ikizinde, kütlesiz bir kutu olarak vardı;
    yani üretim sahnesinde ne gövdesi ne ağırlığı vardı ve §5'in yük tablosu
    kolun fiilen taşıdığı bir kütleyi hesaba katmıyordu.
    """
    size = [float(o) for o in settings.get(bracket_cfg, "govde_boyut_m")]
    mass = float(settings.get(bracket_cfg, "kutle_kg"))
    radius = float(settings.get(bracket_cfg, "yanal_yaricap_m"))
    shape = f'<box size="{_triple(size)}"/>'
    return (
        "  <!-- KAMERA BRAKETI - govdesi ve kutlesi. GORSEL YOK; sebebi\n"
        "       kinematics/generate_urdf.py _kamera_braketi aciklamasinda:\n"
        "       kamera tam bu kutunun MERKEZINDE oturuyor ve gorsel govde\n"
        "       konsa kendi mesh'inin icinde kalirdi. -->\n"
        f'  <joint name="kamera_braketi_eklemi" type="fixed">\n'
        f'    <parent link="tool0"/>\n'
        f'    <child link="kamera_braketi"/>\n'
        f'    <origin xyz="{_triple([radius, 0.0, 0.0])}" rpy="0 0 0"/>\n'
        f'  </joint>\n'
        f'  <link name="kamera_braketi">\n'
        + _inertia_block(mass, 0.0, _box_inertia(mass, size))
        + _shape_block("collision", shape, 0.0)
        + '  </link>\n'
    )


# --- üretici --------------------------------------------------------------


def generate(design_cfg: dict[str, Any]) -> str:
    """Tasarım ayarından tam URDF metni üretir."""
    design = settings.get(design_cfg, "tasarim")
    arm = settings.get(design_cfg, "kol")
    body = settings.get(design, "govde")
    drive = settings.get(design, "tahrik")
    link = settings.get(arm, "uzuvlar")

    wrist_kind = str(settings.get(arm, "bilek"))
    if wrist_kind not in ("pr", "rpr"):
        raise UrdfError(f"bilinmeyen bilek tipi: {wrist_kind} (pr ya da rpr olmali)")

    # Kol eklemleri (j1-j3) her iki bilek tipinde ORTAKTIR; bilek eklemleri
    # modulden gelir. Ayrim bilincli: 6 eksene gecis flansa eklenen bir eksen
    # degil, bilegin komple degismesidir ve eksenler de degisir (pr'de j4
    # pitch, rpr'de j4 roll). Tek liste ikisini birden tasiyamaz.
    joints = {str(settings.get(e, "ad")): e for e in settings.get(arm, "eklemler")}
    wrist_module = settings.get(settings.get(arm, "bilek_eklemleri"), wrist_kind)
    joints.update({str(settings.get(e, "ad")): e for e in wrist_module})

    expected = ("j1", "j2", "j3", "j4", "j5") if wrist_kind == "pr" else (
        "j1", "j2", "j3", "j4", "j5", "j6"
    )
    missing = [name for name in expected if name not in joints]
    if missing:
        raise UrdfError(f"bilek tipi {wrist_kind} icin eksik eklem tanimi: {missing}")

    density = float(settings.get(body, "etkin_yogunluk_kg_m3"))
    motor = float(settings.get(body, "motor_kutlesi_kg"))
    wrist_motor = float(settings.get(body, "bilek_motor_kutlesi_kg"))
    drive_limits = _drive_limits(expected, drive)
    point = _motor_point_masses(
        expected, settings.get(drive, "motor_yerlesimi"), motor, wrist_motor
    )

    pedestal = float(settings.get(link, "kaide_m"))
    upper_arm = float(settings.get(link, "ust_kol_m"))
    forearm = float(settings.get(link, "on_kol_m"))
    wrist = float(settings.get(link, "bilek_m"))

    r_pedestal = float(settings.get(body, "kaide_yaricapi_m"))
    section_upper = [float(v) for v in settings.get(body, "ust_kol_kesiti_m")]
    section_fore = [float(v) for v in settings.get(body, "on_kol_kesiti_m")]
    r_wrist = float(settings.get(body, "bilek_yaricapi_m"))

    # J4 gövdesi kısa bir eğim kutusudur; bilek uzunluğu J5 tüpündedir.
    pitch_length = round(min(0.025, wrist / 3.0), 6)

    def box(dimensions: Sequence[float], length: float, point: float):
        mass = float(dimensions[0]) * float(dimensions[1]) * length * density
        return _combine(
            mass, length / 2.0, _box_inertia(mass, [*dimensions[:2], length]), point, 0.0
        )

    def cylinder(radius: float, length: float, point: float):
        mass = math.pi * radius * radius * length * density
        return _combine(mass, length / 2.0, _cylinder_inertia(mass, radius, length), point, 0.0)

    lines: list[str] = [
        '<?xml version="1.0"?>',
        "<!-- URETILMISTIR - ELLE DUZENLEMEYIN.",
        "     Kaynak: config/kol_tasarimi.yaml",
        "     Uretici: kinematics/generate_urdf.py  (.venv/bin/python -m kinematics.generate_urdf --write)",
        "     tests/test_urdf.py bu dosyanin ureticinin ciktisiyla ayni oldugunu dogrular. -->",
        f'<robot name="{settings.get(arm, "ad")}">',
        '  <material name="govde"><color rgba="0.30 0.32 0.36 1.0"/></material>',
        '  <material name="uzuv"><color rgba="0.82 0.55 0.15 1.0"/></material>',
        '  <material name="bilek"><color rgba="0.55 0.57 0.60 1.0"/></material>',
        "",
        "  <!-- Taban: robotun civatalandigi yuzey. Calisma yuzeyiyle ayni duzlemdedir",
        "       (config/kol_tasarimi.yaml, kaide_m calisma yuzeyinin ustundeki omuz yuksekligi).",
        "",
        "       ATALET BLOKLARI BOS BIRAKILAMAZ. PyBullet inertial etiketi olmayan bir",
        "       uzva SESSIZCE mass=1, inertia=(1,1,1) atar. tool0 icin bu, flansta",
        "       hayalet bir kilogram demektir; olculdu: J2'nin yercekimi torku 5.35 Nm",
        "       cikiyordu, olculen dogrusu 1.66 Nm. Sifir kutleli acik blok bunu engeller. -->",
        _empty_inertia("base_link"),
        "",
    ]

    def add(text: str) -> None:
        lines.append(text.rstrip("\n"))

    def limits_of(name: str) -> tuple[float, float, list[float], float, float]:
        """Eklemin açı limitleri, ekseni ve TÜRETİLMİŞ tahrik limitleri."""
        e = joints[name]
        speed, effort = drive_limits[name]
        return (
            float(settings.get(e, "alt_limit_rad")),
            float(settings.get(e, "ust_limit_rad")),
            [float(v) for v in settings.get(e, "eksen")],
            speed,
            effort,
        )

    # J1 + kaide sutunu
    lower, upper, axis, speed, effort = limits_of("j1")
    add(_joint("j1", "base_link", "link_1", (0, 0, 0), axis, lower, upper, speed, effort))
    k, mz, at = cylinder(r_pedestal, pedestal, point["link_1"])
    add(_cylinder_link("link_1", r_pedestal, pedestal, k, at, mz, "govde"))

    # J2 + ust kol
    lower, upper, axis, speed, effort = limits_of("j2")
    add(_joint("j2", "link_1", "link_2", (0, 0, pedestal), axis, lower, upper, speed, effort))
    k, mz, at = box(section_upper, upper_arm, point["link_2"])
    add(_box_link("link_2", section_upper, upper_arm, k, at, mz, "uzuv"))

    # J3 + on kol
    lower, upper, axis, speed, effort = limits_of("j3")
    add(_joint("j3", "link_2", "link_3", (0, 0, upper_arm), axis, lower, upper, speed, effort))
    k, mz, at = box(section_fore, forearm, point["link_3"])
    add(_box_link("link_3", section_fore, forearm, k, at, mz, "uzuv"))

    # Bilek modulu
    if wrist_kind == "pr":
        lower, upper, axis, speed, effort = limits_of("j4")
        add(_joint("j4", "link_3", "link_4", (0, 0, forearm), axis, lower, upper, speed, effort))
        k, mz, at = cylinder(r_wrist, pitch_length, point["link_4"])
        add(_cylinder_link("link_4", r_wrist, pitch_length, k, at, mz, "bilek"))

        lower, upper, axis, speed, effort = limits_of("j5")
        add(_joint("j5", "link_4", "link_5", (0, 0, 0), axis, lower, upper, speed, effort))
        k, mz, at = cylinder(r_wrist, wrist, point["link_5"])
        add(_cylinder_link("link_5", r_wrist, wrist, k, at, mz, "bilek"))
        last_link = "link_5"
    else:
        # Kuresel bilek: roll - pitch - roll. Uc eksen tek noktada kesisir,
        # kapali form IK (Pieper) bunu ister. 5 eksenli surumden farki, J4'un
        # flansa EKLENEN bir eksen degil, bilegin ICINE giren bir eksen olmasi.
        roll_length = round(wrist / 2.0, 6)
        lower, upper, axis, speed, effort = limits_of("j4")
        add(_joint("j4", "link_3", "link_4", (0, 0, forearm), axis, lower, upper, speed, effort))
        k, mz, at = cylinder(r_wrist, roll_length, point["link_4"])
        add(_cylinder_link("link_4", r_wrist, roll_length, k, at, mz, "bilek"))

        lower, upper, axis, speed, effort = limits_of("j5")
        add(
            _joint("j5", "link_4", "link_5", (0, 0, roll_length), axis, lower, upper, speed, effort)
        )
        k, mz, at = cylinder(r_wrist, pitch_length, point["link_5"])
        add(_cylinder_link("link_5", r_wrist, pitch_length, k, at, mz, "bilek"))

        lower, upper, axis, speed, effort = limits_of("j6")
        add(_joint("j6", "link_5", "link_6", (0, 0, 0), axis, lower, upper, speed, effort))
        k, mz, at = cylinder(r_wrist, wrist - roll_length, point["link_6"])
        add(_cylinder_link("link_6", r_wrist, wrist - roll_length, k, at, mz, "bilek"))
        last_link = "link_6"

    wrist_remainder = wrist if wrist_kind == "pr" else wrist - round(wrist / 2.0, 6)
    lines.append("")
    lines.append("  <!-- FLANS YUZU. URDF BURADA BITER: alet geometrisi robotun tarifinde")
    lines.append("       bulunmaz, config/tools/*.yaml'da durur. Kamera braketi de tool0'a")
    lines.append("       baglanir, TCP'ye degil - alet degisince kamera kipirdamamali.")
    lines.append(
        "       rpy'deki pi keyfi degil: kinematics/analytic.py"
        " aciklamasina bakiniz. -->"
    )
    lines.append(
        f'  <joint name="flans_eklemi" type="fixed">\n'
        f'    <parent link="{last_link}"/>\n'
        f'    <child link="tool0"/>\n'
        f'    <origin xyz="0 0 {_number(wrist_remainder)}" rpy="{_triple(FLANGE_RPY)}"/>\n'
        f'  </joint>'
    )
    lines.append(_empty_inertia("tool0").rstrip("\n"))
    lines.append("")
    lines.append(_camera_bracket(settings.get(design, "kamera_braketi")).rstrip("\n"))
    lines.append("</robot>")
    return "\n".join(lines) + "\n"


def main() -> int:
    parser = argparse.ArgumentParser(description="config/kol_tasarimi.yaml -> urdf/kol.urdf")
    parser.add_argument("--design", default="kol_tasarimi.yaml")
    parser.add_argument("--write", action="store_true", help=f"{OUTPUT_PATH} dosyasina yazar")
    options = parser.parse_args()

    text = generate(settings.load(options.design))
    if options.write:
        path = settings.REPO_ROOT / OUTPUT_PATH
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text, encoding="utf-8")
        print(f"yazildi: {path}")
    else:
        print(text, end="")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
