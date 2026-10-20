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

Koşumu:  .venv/bin/python -m kinematics.urdf_uret          (ekrana basar)
         .venv/bin/python -m kinematics.urdf_uret --yaz    (urdf/kol.urdf)
"""

from __future__ import annotations

import argparse
import math
from typing import Any, Sequence

from common import ayarlar

CIKTI_YOLU = "urdf/kol.urdf"

# tool0 ve link_5 arasındaki sabit dönme. Keyfi DEĞİLDİR — kinematics/analitik.py
# modül açıklamasına bakınız: onsuz "alet yaw'ı kolun uzanma yönünde" hâli
# J5'i limit ucuna, bu sabitle aralığın ortasına düşürüyor.
FLANS_RPY = (0.0, 0.0, math.pi)


class UrdfHatasi(Exception):
    """Tasarım dosyası URDF'e çevrilemedi."""


# --- atalet ---------------------------------------------------------------


def _kutu_ataleti(kutle: float, olculer: Sequence[float]) -> tuple[float, float, float]:
    x, y, z = (float(o) for o in olculer)
    k = kutle / 12.0
    return (k * (y * y + z * z), k * (x * x + z * z), k * (x * x + y * y))


def _silindir_ataleti(kutle: float, yaricap: float, boy: float) -> tuple[float, float, float]:
    yatay = kutle * (3.0 * yaricap * yaricap + boy * boy) / 12.0
    return (yatay, yatay, kutle * yaricap * yaricap / 2.0)


def _birlestir(
    govde_kutlesi: float,
    govde_merkezi_z: float,
    govde_ataleti: tuple[float, float, float],
    nokta_kutlesi: float,
    nokta_z: float,
) -> tuple[float, float, tuple[float, float, float]]:
    """Gövde + uzvun başlangıcındaki motor nokta kütlesi. Paralel eksen teoremi.

    Uzuvlar z ekseni boyunca uzandığı için birleşik ağırlık merkezi de z
    üzerindedir; kayma yalnız x ve y ataletlerini büyütür.
    """
    toplam = govde_kutlesi + nokta_kutlesi
    if toplam <= 0.0:
        return (0.0, 0.0, (0.0, 0.0, 0.0))
    merkez = (govde_kutlesi * govde_merkezi_z + nokta_kutlesi * nokta_z) / toplam
    ixx, iyy, izz = govde_ataleti
    ixx += govde_kutlesi * (govde_merkezi_z - merkez) ** 2
    iyy += govde_kutlesi * (govde_merkezi_z - merkez) ** 2
    ixx += nokta_kutlesi * (nokta_z - merkez) ** 2
    iyy += nokta_kutlesi * (nokta_z - merkez) ** 2
    return (toplam, merkez, (ixx, iyy, izz))


def _motor_nokta_kutleleri(
    beklenen: Sequence[str],
    yerlesim_cfg: dict[str, Any],
    motor: float,
    bilek_motor: float,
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
    sira = {ad: i for i, ad in enumerate(beklenen)}
    kutleler = {f"link_{i + 1}": 0.0 for i in range(len(beklenen))}
    for surulen in beklenen:
        oturan = str(ayarlar.al(yerlesim_cfg, surulen))
        if oturan not in sira:
            raise UrdfHatasi(
                f"motor_yerlesimi.{surulen}: bilinmeyen eklem {oturan!r} "
                f"(secenekler: {', '.join(beklenen)})"
            )
        if sira[oturan] > sira[surulen]:
            raise UrdfHatasi(
                f"motor_yerlesimi.{surulen}: motor {oturan} cercevesinde duramaz, "
                f"surdugu eklemin OTESINDE kalir"
            )
        # Bilek eksenleri daha hafif tahrik edilir (govde.bilek_motor_kutlesi_kg);
        # hangi motorun takildigi SURULEN eklemin isidir, motorun nerede
        # oturduguyla ilgisi yok.
        kutleler[f"link_{sira[oturan] + 1}"] += motor if sira[surulen] < 3 else bilek_motor
    return kutleler


def _tahrik_limitleri(
    beklenen: Sequence[str], tahrik_cfg: dict[str, Any]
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
    motor_nm = float(ayarlar.al(tahrik_cfg, "motor_tork_nm"))
    tur_s = float(ayarlar.al(tahrik_cfg, "motor_azami_tur_s"))
    adim_nm = float(ayarlar.al(tahrik_cfg, "yuvarlama_nm"))
    adim_rad_s = float(ayarlar.al(tahrik_cfg, "yuvarlama_rad_s"))
    hiz_siniri = float(ayarlar.al(tahrik_cfg, "azami_hiz_siniri_rad_s"))
    reduksiyon = ayarlar.al(tahrik_cfg, "reduksiyon")

    def yuvarla(deger: float, adim: float) -> float:
        return round(round(deger / adim) * adim, 6)

    limitler: dict[str, tuple[float, float]] = {}
    for ad in beklenen:
        oran = float(ayarlar.al(reduksiyon, ad))
        if oran <= 0.0:
            raise UrdfHatasi(f"tahrik.reduksiyon.{ad}: oran pozitif olmali, {oran} verildi")
        kuvvet = yuvarla(motor_nm * oran, adim_nm)
        hiz = min(yuvarla(2.0 * math.pi * tur_s / oran, adim_rad_s), hiz_siniri)
        if kuvvet <= 0.0 or hiz <= 0.0:
            raise UrdfHatasi(
                f"{ad}: turetilen tahrik sifira yuvarlandi "
                f"(kuvvet {kuvvet} Nm, hiz {hiz} rad/s); yuvarlama adimi cok kaba"
            )
        limitler[ad] = (hiz, kuvvet)
    return limitler


# --- XML parçaları --------------------------------------------------------


def _sayi(deger: float) -> str:
    return f"{deger:.9g}"


def _uc(degerler: Sequence[float]) -> str:
    return " ".join(_sayi(float(d)) for d in degerler)


def _atalet_blogu(kutle: float, merkez_z: float, atalet: tuple[float, float, float]) -> str:
    ixx, iyy, izz = atalet
    return (
        f'    <inertial>\n'
        f'      <origin xyz="0 0 {_sayi(merkez_z)}" rpy="0 0 0"/>\n'
        f'      <mass value="{_sayi(kutle)}"/>\n'
        f'      <inertia ixx="{_sayi(ixx)}" ixy="0" ixz="0" '
        f'iyy="{_sayi(iyy)}" iyz="0" izz="{_sayi(izz)}"/>\n'
        f'    </inertial>\n'
    )


def _sekil_blogu(etiket: str, sekil: str, merkez_z: float, renk: str | None = None) -> str:
    renk_satiri = f'      <material name="{renk}"/>\n' if renk else ""
    return (
        f'    <{etiket}>\n'
        f'      <origin xyz="0 0 {_sayi(merkez_z)}" rpy="0 0 0"/>\n'
        f'      <geometry>{sekil}</geometry>\n'
        f'{renk_satiri}'
        f'    </{etiket}>\n'
    )


def _bos_atalet(ad: str) -> str:
    """Kütlesiz çerçeve uzvu — açıkça sıfır, boş değil.

    base_link ve tool0 fiziksel gövde değil çerçevedir. Boş <link> bırakmak
    PyBullet'te 1 kg'a dönüşür (yukarıdaki nota bakınız).
    """
    return (
        f'  <link name="{ad}">\n'
        f'    <inertial>\n'
        f'      <origin xyz="0 0 0" rpy="0 0 0"/>\n'
        f'      <mass value="0"/>\n'
        f'      <inertia ixx="0" ixy="0" ixz="0" iyy="0" iyz="0" izz="0"/>\n'
        f'    </inertial>\n'
        f'  </link>\n'
    )


def _kutu_uzvu(ad: str, olculer: Sequence[float], boy: float, kutle: float,
               atalet: tuple[float, float, float], merkez_z: float, renk: str) -> str:
    sekil = f'<box size="{_uc(olculer[:2])} {_sayi(boy)}"/>'
    return (
        f'  <link name="{ad}">\n'
        + _atalet_blogu(kutle, merkez_z, atalet)
        + _sekil_blogu("visual", sekil, boy / 2.0, renk)
        + _sekil_blogu("collision", sekil, boy / 2.0)
        + '  </link>\n'
    )


def _silindir_uzvu(ad: str, yaricap: float, boy: float, kutle: float,
                   atalet: tuple[float, float, float], merkez_z: float, renk: str) -> str:
    sekil = f'<cylinder radius="{_sayi(yaricap)}" length="{_sayi(boy)}"/>'
    return (
        f'  <link name="{ad}">\n'
        + _atalet_blogu(kutle, merkez_z, atalet)
        + _sekil_blogu("visual", sekil, boy / 2.0, renk)
        + _sekil_blogu("collision", sekil, boy / 2.0)
        + '  </link>\n'
    )


def _eklem(ad: str, ust: str, alt: str, xyz: Sequence[float], eksen: Sequence[float],
           alt_limit: float, ust_limit: float, hiz: float, kuvvet: float,
           rpy: Sequence[float] = (0.0, 0.0, 0.0)) -> str:
    return (
        f'  <joint name="{ad}" type="revolute">\n'
        f'    <parent link="{ust}"/>\n'
        f'    <child link="{alt}"/>\n'
        f'    <origin xyz="{_uc(xyz)}" rpy="{_uc(rpy)}"/>\n'
        f'    <axis xyz="{_uc(eksen)}"/>\n'
        f'    <limit lower="{_sayi(alt_limit)}" upper="{_sayi(ust_limit)}" '
        f'velocity="{_sayi(hiz)}" effort="{_sayi(kuvvet)}"/>\n'
        f'  </joint>\n'
    )


# --- kamera braketi -------------------------------------------------------


def _kamera_braketi(braket_cfg: dict[str, Any]) -> str:
    """Kamera gövdesinin kaba kutusu — tool0'a cıvatalı.

    NEDEN ROBOTUN TARİFİNDE: braket flanşa cıvatalıdır, alete değil. Alet
    değiştiğinde kamera kıpırdamaz (driver/base.py'deki flans_pozu / uc_pozu
    ayrımının sebebi de budur). Bu yüzden alet geometrisi config/tools/*.yaml'da
    kalırken braket URDF'e girer.

    ÇERÇEVE: eklem başlangıcı config/cell.yaml'daki
    kamera.ucta.ofset_flans_cercevesinde ile AYNI sayıdır ve AYNI çerçevededir
    (tool0'daki sabit Rz(pi) zaten uygulanmış durumda). İki dosyada duran aynı
    sayıyı tests/test_hucre_yerlesimi.py birbirine bağlar; ayrışırsa kamera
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
    app/carpisma_olcum.py'nin ölçüm ikizinde, kütlesiz bir kutu olarak vardı;
    yani üretim sahnesinde ne gövdesi ne ağırlığı vardı ve §5'in yük tablosu
    kolun fiilen taşıdığı bir kütleyi hesaba katmıyordu.
    """
    boyut = [float(o) for o in ayarlar.al(braket_cfg, "govde_boyut_m")]
    kutle = float(ayarlar.al(braket_cfg, "kutle_kg"))
    yaricap = float(ayarlar.al(braket_cfg, "yanal_yaricap_m"))
    sekil = f'<box size="{_uc(boyut)}"/>'
    return (
        "  <!-- KAMERA BRAKETI - govdesi ve kutlesi. GORSEL YOK; sebebi\n"
        "       kinematics/urdf_uret.py _kamera_braketi aciklamasinda:\n"
        "       kamera tam bu kutunun MERKEZINDE oturuyor ve gorsel govde\n"
        "       konsa kendi mesh'inin icinde kalirdi. -->\n"
        f'  <joint name="kamera_braketi_eklemi" type="fixed">\n'
        f'    <parent link="tool0"/>\n'
        f'    <child link="kamera_braketi"/>\n'
        f'    <origin xyz="{_uc([yaricap, 0.0, 0.0])}" rpy="0 0 0"/>\n'
        f'  </joint>\n'
        f'  <link name="kamera_braketi">\n'
        + _atalet_blogu(kutle, 0.0, _kutu_ataleti(kutle, boyut))
        + _sekil_blogu("collision", sekil, 0.0)
        + '  </link>\n'
    )


# --- üretici --------------------------------------------------------------


def uret(tasarim_cfg: dict[str, Any]) -> str:
    """Tasarım ayarından tam URDF metni üretir."""
    tasarim = ayarlar.al(tasarim_cfg, "tasarim")
    kol = ayarlar.al(tasarim_cfg, "kol")
    govde = ayarlar.al(tasarim, "govde")
    tahrik = ayarlar.al(tasarim, "tahrik")
    uzuv = ayarlar.al(kol, "uzuvlar")

    bilek_tipi = str(ayarlar.al(kol, "bilek"))
    if bilek_tipi not in ("pr", "rpr"):
        raise UrdfHatasi(f"bilinmeyen bilek tipi: {bilek_tipi} (pr ya da rpr olmali)")

    # Kol eklemleri (j1-j3) her iki bilek tipinde ORTAKTIR; bilek eklemleri
    # modulden gelir. Ayrim bilincli: 6 eksene gecis flansa eklenen bir eksen
    # degil, bilegin komple degismesidir ve eksenler de degisir (pr'de j4
    # pitch, rpr'de j4 roll). Tek liste ikisini birden tasiyamaz.
    eklemler = {str(ayarlar.al(e, "ad")): e for e in ayarlar.al(kol, "eklemler")}
    bilek_modulu = ayarlar.al(ayarlar.al(kol, "bilek_eklemleri"), bilek_tipi)
    eklemler.update({str(ayarlar.al(e, "ad")): e for e in bilek_modulu})

    beklenen = ("j1", "j2", "j3", "j4", "j5") if bilek_tipi == "pr" else (
        "j1", "j2", "j3", "j4", "j5", "j6"
    )
    eksik = [ad for ad in beklenen if ad not in eklemler]
    if eksik:
        raise UrdfHatasi(f"bilek tipi {bilek_tipi} icin eksik eklem tanimi: {eksik}")

    yogunluk = float(ayarlar.al(govde, "etkin_yogunluk_kg_m3"))
    motor = float(ayarlar.al(govde, "motor_kutlesi_kg"))
    bilek_motor = float(ayarlar.al(govde, "bilek_motor_kutlesi_kg"))
    tahrik_limitleri = _tahrik_limitleri(beklenen, tahrik)
    nokta = _motor_nokta_kutleleri(
        beklenen, ayarlar.al(tahrik, "motor_yerlesimi"), motor, bilek_motor
    )

    kaide = float(ayarlar.al(uzuv, "kaide_m"))
    ust_kol = float(ayarlar.al(uzuv, "ust_kol_m"))
    on_kol = float(ayarlar.al(uzuv, "on_kol_m"))
    bilek = float(ayarlar.al(uzuv, "bilek_m"))

    r_kaide = float(ayarlar.al(govde, "kaide_yaricapi_m"))
    kesit_ust = [float(v) for v in ayarlar.al(govde, "ust_kol_kesiti_m")]
    kesit_on = [float(v) for v in ayarlar.al(govde, "on_kol_kesiti_m")]
    r_bilek = float(ayarlar.al(govde, "bilek_yaricapi_m"))

    # J4 gövdesi kısa bir eğim kutusudur; bilek uzunluğu J5 tüpündedir.
    egim_boyu = round(min(0.025, bilek / 3.0), 6)

    def kutu(olculer: Sequence[float], boy: float, nokta: float):
        kutle = float(olculer[0]) * float(olculer[1]) * boy * yogunluk
        return _birlestir(kutle, boy / 2.0, _kutu_ataleti(kutle, [*olculer[:2], boy]), nokta, 0.0)

    def silindir(yaricap: float, boy: float, nokta: float):
        kutle = math.pi * yaricap * yaricap * boy * yogunluk
        return _birlestir(kutle, boy / 2.0, _silindir_ataleti(kutle, yaricap, boy), nokta, 0.0)

    satirlar: list[str] = [
        "<?xml version=\"1.0\"?>",
        "<!-- URETILMISTIR - ELLE DUZENLEMEYIN.",
        "     Kaynak: config/kol_tasarimi.yaml",
        "     Uretici: kinematics/urdf_uret.py  (.venv/bin/python -m kinematics.urdf_uret --yaz)",
        "     tests/test_urdf.py bu dosyanin ureticinin ciktisiyla ayni oldugunu dogrular. -->",
        f'<robot name="{ayarlar.al(kol, "ad")}">',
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
        _bos_atalet("base_link"),
        "",
    ]

    def ekle(metin: str) -> None:
        satirlar.append(metin.rstrip("\n"))

    def limitleri(ad: str) -> tuple[float, float, list[float], float, float]:
        """Eklemin açı limitleri, ekseni ve TÜRETİLMİŞ tahrik limitleri."""
        e = eklemler[ad]
        hiz, kuvvet = tahrik_limitleri[ad]
        return (
            float(ayarlar.al(e, "alt_limit_rad")),
            float(ayarlar.al(e, "ust_limit_rad")),
            [float(v) for v in ayarlar.al(e, "eksen")],
            hiz,
            kuvvet,
        )

    # J1 + kaide sutunu
    alt, ust, eksen, hiz, kuvvet = limitleri("j1")
    ekle(_eklem("j1", "base_link", "link_1", (0, 0, 0), eksen, alt, ust, hiz, kuvvet))
    k, mz, at = silindir(r_kaide, kaide, nokta["link_1"])
    ekle(_silindir_uzvu("link_1", r_kaide, kaide, k, at, mz, "govde"))

    # J2 + ust kol
    alt, ust, eksen, hiz, kuvvet = limitleri("j2")
    ekle(_eklem("j2", "link_1", "link_2", (0, 0, kaide), eksen, alt, ust, hiz, kuvvet))
    k, mz, at = kutu(kesit_ust, ust_kol, nokta["link_2"])
    ekle(_kutu_uzvu("link_2", kesit_ust, ust_kol, k, at, mz, "uzuv"))

    # J3 + on kol
    alt, ust, eksen, hiz, kuvvet = limitleri("j3")
    ekle(_eklem("j3", "link_2", "link_3", (0, 0, ust_kol), eksen, alt, ust, hiz, kuvvet))
    k, mz, at = kutu(kesit_on, on_kol, nokta["link_3"])
    ekle(_kutu_uzvu("link_3", kesit_on, on_kol, k, at, mz, "uzuv"))

    # Bilek modulu
    if bilek_tipi == "pr":
        alt, ust, eksen, hiz, kuvvet = limitleri("j4")
        ekle(_eklem("j4", "link_3", "link_4", (0, 0, on_kol), eksen, alt, ust, hiz, kuvvet))
        k, mz, at = silindir(r_bilek, egim_boyu, nokta["link_4"])
        ekle(_silindir_uzvu("link_4", r_bilek, egim_boyu, k, at, mz, "bilek"))

        alt, ust, eksen, hiz, kuvvet = limitleri("j5")
        ekle(_eklem("j5", "link_4", "link_5", (0, 0, 0), eksen, alt, ust, hiz, kuvvet))
        k, mz, at = silindir(r_bilek, bilek, nokta["link_5"])
        ekle(_silindir_uzvu("link_5", r_bilek, bilek, k, at, mz, "bilek"))
        son_uzuv = "link_5"
    else:
        # Kuresel bilek: roll - pitch - roll. Uc eksen tek noktada kesisir,
        # kapali form IK (Pieper) bunu ister. 5 eksenli surumden farki, J4'un
        # flansa EKLENEN bir eksen degil, bilegin ICINE giren bir eksen olmasi.
        roll_boyu = round(bilek / 2.0, 6)
        alt, ust, eksen, hiz, kuvvet = limitleri("j4")
        ekle(_eklem("j4", "link_3", "link_4", (0, 0, on_kol), eksen, alt, ust, hiz, kuvvet))
        k, mz, at = silindir(r_bilek, roll_boyu, nokta["link_4"])
        ekle(_silindir_uzvu("link_4", r_bilek, roll_boyu, k, at, mz, "bilek"))

        alt, ust, eksen, hiz, kuvvet = limitleri("j5")
        ekle(_eklem("j5", "link_4", "link_5", (0, 0, roll_boyu), eksen, alt, ust, hiz, kuvvet))
        k, mz, at = silindir(r_bilek, egim_boyu, nokta["link_5"])
        ekle(_silindir_uzvu("link_5", r_bilek, egim_boyu, k, at, mz, "bilek"))

        alt, ust, eksen, hiz, kuvvet = limitleri("j6")
        ekle(_eklem("j6", "link_5", "link_6", (0, 0, 0), eksen, alt, ust, hiz, kuvvet))
        k, mz, at = silindir(r_bilek, bilek - roll_boyu, nokta["link_6"])
        ekle(_silindir_uzvu("link_6", r_bilek, bilek - roll_boyu, k, at, mz, "bilek"))
        son_uzuv = "link_6"

    bilek_kalani = bilek if bilek_tipi == "pr" else bilek - round(bilek / 2.0, 6)
    satirlar.append("")
    satirlar.append("  <!-- FLANS YUZU. URDF BURADA BITER: alet geometrisi robotun tarifinde")
    satirlar.append("       bulunmaz, config/tools/*.yaml'da durur. Kamera braketi de tool0'a")
    satirlar.append("       baglanir, TCP'ye degil - alet degisince kamera kipirdamamali.")
    satirlar.append(
        "       rpy'deki pi keyfi degil: kinematics/analitik.py"
        " aciklamasina bakiniz. -->"
    )
    satirlar.append(
        f'  <joint name="flans_eklemi" type="fixed">\n'
        f'    <parent link="{son_uzuv}"/>\n'
        f'    <child link="tool0"/>\n'
        f'    <origin xyz="0 0 {_sayi(bilek_kalani)}" rpy="{_uc(FLANS_RPY)}"/>\n'
        f'  </joint>'
    )
    satirlar.append(_bos_atalet("tool0").rstrip("\n"))
    satirlar.append("")
    satirlar.append(_kamera_braketi(ayarlar.al(tasarim, "kamera_braketi")).rstrip("\n"))
    satirlar.append("</robot>")
    return "\n".join(satirlar) + "\n"


def main() -> int:
    ayristirici = argparse.ArgumentParser(description="config/kol_tasarimi.yaml -> urdf/kol.urdf")
    ayristirici.add_argument("--tasarim", default="kol_tasarimi.yaml")
    ayristirici.add_argument("--yaz", action="store_true", help=f"{CIKTI_YOLU} dosyasina yazar")
    secenekler = ayristirici.parse_args()

    metin = uret(ayarlar.yukle(secenekler.tasarim))
    if secenekler.yaz:
        yol = ayarlar.DEPO_KOKU / CIKTI_YOLU
        yol.parent.mkdir(parents=True, exist_ok=True)
        yol.write_text(metin, encoding="utf-8")
        print(f"yazildi: {yol}")
    else:
        print(metin, end="")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
