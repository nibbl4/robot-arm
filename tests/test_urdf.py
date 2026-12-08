"""urdf/kol.urdf üreticinin çıktısıyla aynı mı — Faz 8'in temel iddiası.

BU DOSYA DÖRT YERDE SÖZ VERİLMİŞTİ AMA YAZILMAMIŞTI (2026-09-05'te bulundu):
`config/robot.yaml`, `config/kol_tasarimi.yaml`, `kinematics/generate_urdf.py`
ve üretilen URDF'in kendi başlığı "tests/test_urdf.py sürüklenmediğini
doğrular" diyordu. Söz verilen güvence yoktu.

Neyi koruduğu: docs/CODING_RULES.md "kodda sabit sayı olmaz" diyor ve elle yazılmış bir
URDF tam olarak bunun ihlalidir — üstelik aynı uzuv uzunluğunu robot.yaml ile
ikinci kez tutar. Üretici varken bile dosya elle "hızlıca" düzenlenebilir ve
o an iki kaynak sessizce ayrışır: `kinematics/analytic.py` kol_tasarimi.yaml'ı
okur, PyBullet urdf/kol.urdf'i okur. İkisi ayrışırsa kapalı form IK ile
simülasyonun kinematiği farklı iki kolu tarif eder ve hiçbir yerde hata
görünmez — yalnız sapma büyür.
"""

from __future__ import annotations

import copy
import math
import re
from xml.etree import ElementTree

import pytest

from common import settings
from kinematics import generate_urdf


@pytest.fixture(scope="module")
def design_cfg() -> dict:
    return settings.load("kol_tasarimi.yaml")


def _urdf_on_disk() -> str:
    return (settings.REPO_ROOT / generate_urdf.OUTPUT_PATH).read_text(encoding="utf-8")


def test_urdf_matches_generator_output(design_cfg: dict) -> None:
    """Depodaki URDF, bugün üretilenle BİREBİR aynı olmalı.

    Aşarsa iki ihtimal var ve ikisi de elle çözülmeli: ya dosya elle
    düzenlendi (geri alınmalı), ya tasarım değişti ve URDF yeniden
    üretilmedi (`.venv/bin/python -m kinematics.generate_urdf --write`).
    """
    generated = generate_urdf.generate(design_cfg)
    on_disk = _urdf_on_disk()

    if generated != on_disk:
        generated_lines = generated.splitlines()
        disk_lines = on_disk.splitlines()
        for order, (u, d) in enumerate(zip(generated_lines, disk_lines), 1):
            if u != d:
                pytest.fail(
                    f"urdf/kol.urdf ureticinin ciktisindan sapmis (satir {order}):\n"
                    f"  uretilen: {u}\n"
                    f"  diskteki: {d}\n"
                    "Cozum: .venv/bin/python -m kinematics.generate_urdf --write"
                )
        pytest.fail(
            f"satir sayisi farkli: uretilen {len(generated_lines)}, "
            f"diskteki {len(disk_lines)}"
        )


def test_urdf_warns_against_hand_edits() -> None:
    """Dosyanın başlığı okuyanı üreticiye yönlendirmeli.

    Uyarı olmadan, dosyayı açan kişi onu kaynak sanır ve elle düzenler.
    """
    head = _urdf_on_disk()[:600]
    assert "URETILMISTIR" in head
    assert "config/kol_tasarimi.yaml" in head
    assert "generate_urdf" in head


def test_urdf_joint_limits_match_design(design_cfg: dict) -> None:
    """URDF'teki ham limitler kol_tasarimi.yaml'daki türetilmiş değerlerdir.

    Bu, metin karşılaştırmasının yakalayamayacağı bir şeyi ayrıca sınamaz —
    ama arıza mesajını okunur kılar: "satır 32 farklı" yerine "j2'nin üst
    limiti kaymış" der.
    """
    on_disk = _urdf_on_disk()
    arm = settings.get(design_cfg, "kol")
    wrist_kind = str(settings.get(arm, "bilek"))
    joints = list(settings.get(arm, "eklemler")) + list(
        settings.get(settings.get(arm, "bilek_eklemleri"), wrist_kind)
    )

    for joint in joints:
        lower = float(settings.get(joint, "alt_limit_rad"))
        upper = float(settings.get(joint, "ust_limit_rad"))
        # Üretici sayıları kendi biçimiyle yazıyor; ikisini de aynı biçimden
        # geçirip arıyoruz ki kıyas biçim farkına takılmasın.
        expected = f'lower="{generate_urdf._number(lower)}" upper="{generate_urdf._number(upper)}"'
        assert expected in on_disk, (
            f"{settings.get(joint, 'ad')} limiti URDF'te bulunamadi: {expected}"
        )


def test_five_axes_and_tool0_exist(design_cfg: dict) -> None:
    """Sürücü uç link'i ADA GÖRE arıyor; adı değişirse hiçbir şey çalışmaz.

    `config/robot.yaml` `robot.uc_link_adi: tool0` diyor. URDF'te o ad yoksa
    sürücü bağlanamaz — bu testin işi o sözleşmeyi sabitlemek.
    """
    on_disk = _urdf_on_disk()
    robot_cfg = settings.load("robot.yaml")
    tip_name = str(settings.get(robot_cfg, "robot.uc_link_adi"))
    assert f'<link name="{tip_name}"' in on_disk

    joint_count = len(settings.get(robot_cfg, "robot.baslangic_eklem_acilari_rad"))
    returned_value = on_disk.count('type="revolute"')
    assert returned_value == joint_count, (
        f"URDF'te {returned_value} doner eklem var, robot.yaml {joint_count} eksen bekliyor"
    )


def test_tool0_has_explicit_inertia() -> None:
    """tool0'ın <inertial> bloğu AÇIKÇA yazılmış olmalı — ölçülmüş bir arıza.

    PyBullet, inertial etiketi olmayan uzva sessizce mass=1, inertia=(1,1,1)
    atıyor. tool0 için bu, flanşta hayalet bir kilogram demek: J2'nin
    yerçekimi torku 5.35 Nm çıkıyordu, ölçülen doğrusu 1.66 Nm. Yani tahrik
    boyutlandırması 3 kat yanlış olurdu ve hata hiçbir yerde görünmezdi.
    """
    on_disk = _urdf_on_disk()
    for link_name in ("base_link", "tool0"):
        head = on_disk.index(f'<link name="{link_name}"')
        last = on_disk.index("</link>", head)
        assert "<inertial>" in on_disk[head:last], (
            f"{link_name} atalet blogu YOK; PyBullet oraya sessizce 1 kg atar"
        )


# --- kamera braketi (Faz 10, adım 1c) -------------------------------------


def _tree():
    """URDF'i XML olarak ayrıştırır — YORUMLARI ATARAK.

    Dosya katı XML DEĞİLDİR ve bu bilinçlidir: başlıktaki koşum satırı
    `--write` bayrağını taşıyor ve XML, yorumun içinde çift tireyi yasaklıyor.
    PyBullet'in ayrıştırıcısı (tinyxml) kabul ediyor, dosyanın tek tüketicisi
    de odur. Test yalnız etiketlere baktığı için yorumları atmak yeterli;
    başlığın kendisi ayrıca test_urdf_elle_duzenlenmeye_karsi_uyariyor ile
    sınanıyor.
    """
    import re
    import xml.etree.ElementTree as ET

    return ET.fromstring(re.sub(r"<!--.*?-->", "", _urdf_on_disk(), flags=re.S))


def _bracket_link():
    """Üretilen URDF'ten `kamera_braketi` uzvunu ayrıştırır."""
    root = _tree()
    for link in root.findall("link"):
        if link.get("name") == "kamera_braketi":
            return link
    pytest.fail("URDF'te kamera_braketi uzvu YOK")


def _bracket_joint():
    root = _tree()
    for joint in root.findall("joint"):
        if joint.get("name") == "kamera_braketi_eklemi":
            return joint
    pytest.fail("URDF'te kamera_braketi_eklemi YOK")


def test_camera_bracket_attached_to_tool0(design_cfg: dict) -> None:
    """Braket flanşa (tool0) cıvatalıdır — TCP'ye değil.

    Fark ölçülebilir bir şeydir: TCP'ye bağlansaydı "tornavida ucunu 60 mm'den
    200 mm'ye çıkar" gibi bir ALET ayarı kamerayı da 140 mm oynatırdı, oysa
    gerçekte braket yerinde durur. Aynı ayrım driver/base.py'de flans_pozu ile
    uc_pozu'nun neden iki ayrı şey olduğunu da açıklıyor.
    """
    joint = _bracket_joint()
    assert joint.get("type") == "fixed"
    assert joint.find("parent").get("link") == "tool0"
    assert joint.find("child").get("link") == "kamera_braketi"

    radius = float(settings.get(design_cfg, "tasarim.kamera_braketi.yanal_yaricap_m"))
    xyz = [float(v) for v in joint.find("origin").get("xyz").split()]
    assert xyz == pytest.approx([radius, 0.0, 0.0], abs=1e-12)


def test_camera_bracket_mass_and_box_from_config(design_cfg: dict) -> None:
    """Kütle ve kutu ölçüsü ayar dosyasındaki sayılar olmalı.

    Kütle 2026-09-06'da eklendi ve ETKİSİ ÖLÇÜLDÜ: braketin GEOMETRİSİ hiçbir
    şeye değmiyor (kütlesiz braketle ölçülen boşluklar braketsizle bit düzeyinde
    aynı çıktı), ama 0.08 kg'lık KÜTLESİ 9 inişin 6'sını düşürüyor — kol
    doğrusal yolu izleyemiyor. Yani buradaki sayı süs değil, §5'in yük
    marjının doğrudan karşılığı.
    """
    bracket = settings.get(design_cfg, "tasarim.kamera_braketi")
    link = _bracket_link()

    mass = float(link.find("inertial/mass").get("value"))
    assert mass == pytest.approx(float(settings.get(bracket, "kutle_kg")), abs=1e-12)

    size = [float(v) for v in settings.get(bracket, "govde_boyut_m")]
    box = [float(v) for v in link.find("collision/geometry/box").get("size").split()]
    assert box == pytest.approx(size, abs=1e-12)


def test_camera_bracket_has_no_visual_body() -> None:
    """Braketin `<visual>`ı OLMAMALI — ölçülmüş bir arıza, üslup tercihi değil.

    Kameranın kendi origin'i tam bu kutunun MERKEZİNDEDİR (cell.yaml,
    kamera.ucta.ofset_flans_cercevesinde ile aynı nokta). Görsel gövde
    konulsaydı kamera kendi mesh'inin içinde kalırdı ve TinyRenderer'ın Linux
    derlemesi o düzende getCameraImage'da KİLİTLENİYOR — CI'ı 20 dakika
    donduran arıza buydu (PROJE.md §3). Yakın düzlemi 0.05 -> 0.15 m büyütmek
    denendi ve ÇÖZMEDİ; yani "kamera biraz uzaklaşsın" bir çözüm değil.

    Çarpışma gövdesi oluşturucuya görünmez, bu yüzden ölçüm etkilenmez.
    """
    link = _bracket_link()
    assert link.find("visual") is None, (
        "kamera_braketi'ne <visual> eklenmis; kamera o kutunun MERKEZINDE "
        "oturuyor ve TinyRenderer bu duzende donuyor (CI 20 dk kilitlendi)"
    )
    assert link.find("collision") is not None


# --- motor yerlesimi (Faz 12 adim 0a) --------------------------------------


def _link_masses(text: str) -> dict[str, float]:
    """URDF metnindeki uzuv adı -> kütle. Sıraya değil ADA bakar.

    Yorumlar atılıyor: dosya katı XML değildir, sebebi `_agac()`'ta yazılı
    (başlıktaki `--write` bayrağı XML yorumunda yasak olan çift tireyi taşır).
    """
    root = ElementTree.fromstring(re.sub(r"<!--.*?-->", "", text, flags=re.S))
    return {
        link.get("name"): float(link.find("inertial/mass").get("value"))
        for link in root.findall("link")
    }


def _change_placement(design_cfg: dict, **new: str) -> dict:
    duplicate = copy.deepcopy(design_cfg)
    settings.get(duplicate, "tasarim.tahrik.motor_yerlesimi").update(new)
    return duplicate


def test_motor_placement_moves_mass_conserving_it(design_cfg: dict) -> None:
    """Motoru geriye almak kütleyi TAŞIR, yaratmaz ya da yok etmez.

    Bu testin işi bir hesabı değil bir SINIRI korumak: yerleşim, kolun neyi
    taşıdığını değiştirmemeli, yalnız NEREDE taşıdığını değiştirmeli. Toplam
    kütle kayarsa J2'nin torku "iyileşmiş" görünür ama sebebi mekanik değil
    muhasebe hatası olur — yani tam olarak PROJE.md §5'in düzeltmek için
    yazıldığı hata sınıfı.
    """
    identity = _link_masses(generate_urdf.generate(design_cfg))
    relocated = _link_masses(
        generate_urdf.generate(_change_placement(design_cfg, j3="j2", j4="j2"))
    )

    # TOLERANS TÜRETİLDİ, SEÇİLMEDİ: kütleler URDF'e METİN olarak yazılıyor ve
    # urdf_uret._sayi biçimi "%.9g", yani ~1 kg'lik bir değerde mutlak hata
    # ~1e-9. Sekiz uzvun toplamında ~1e-8. Daha dar bir tolerans metin
    # yuvarlamasını mekanik bir arıza gibi gösterirdi.
    assert sum(identity.values()) == pytest.approx(sum(relocated.values()), abs=1e-8)

    body = settings.get(design_cfg, "tasarim.govde")
    motor = float(settings.get(body, "motor_kutlesi_kg"))
    wrist_motor = float(settings.get(body, "bilek_motor_kutlesi_kg"))

    # j3'un motoru link_3'ten, j4'unki link_4'ten CIKIP link_2'ye eklenmeli.
    assert relocated["link_2"] - identity["link_2"] == pytest.approx(motor + wrist_motor, abs=1e-9)
    assert identity["link_3"] - relocated["link_3"] == pytest.approx(motor, abs=1e-9)
    assert identity["link_4"] - relocated["link_4"] == pytest.approx(wrist_motor, abs=1e-9)


def test_identity_placement_gives_old_urdf(design_cfg: dict) -> None:
    """Kimlik yerleşimi ("j3: j3") 2026-09-07 ÖNCESİYLE birebir aynı olmalı.

    Mekanizma bilinçli olarak ölçüm değiştirmeden eklendi: §3'ün bütün
    sayıları kimlik yerleşimiyle ölçüldü ve karşılaştırılabilir kalmalı.
    Bu testin işi, yerleşim ayarı ileride değiştiğinde bile üreticinin
    kimlik dalının kaymadığını sabitlemek.

    Not: `test_urdf_ureticinin_ciktisiyla_ayni` bugün aynı şeyi diskteki
    dosya üzerinden söylüyor — ama yalnız `config`'de kimlik yazdığı SÜRECE.
    Yerleşim değiştirilip URDF yeniden üretildiği gün o test yeni dosyayı
    doğrular ve kimlik dalını kimse sınamaz olur. Bu test o boşluğu kapatır.
    """
    identity = _change_placement(
        design_cfg, **{f"j{n}": f"j{n}" for n in range(1, 7)}
    )
    expected = _link_masses(generate_urdf.generate(identity))

    # Faz 12 oncesi uretilmis URDF'in kutleleri — ELLE YAZILDI ve bilincli:
    # ureticinin kendi ciktisindan alinsa test kendini dogrulardi.
    assert expected["link_1"] == pytest.approx(0.992513214, abs=1e-9)
    assert expected["link_2"] == pytest.approx(0.40852, abs=1e-9)
    assert expected["link_3"] == pytest.approx(0.38178784, abs=1e-9)
    assert expected["link_4"] == pytest.approx(0.12413714, abs=1e-9)
    assert expected["link_5"] == pytest.approx(0.172412454, abs=1e-9)


def test_motor_cannot_sit_beyond_its_joint(design_cfg: dict) -> None:
    """"j2: j4" reddedilmeli — motor kendini kaldıramaz.

    Sessizce kabul edilseydi model fiziksel olarak imkânsız bir montajı
    tarif eder ve J2'nin torku olduğundan KÜÇÜK çıkardı: motorun kütlesi
    J2'nin taşıdığı bir uzva yazılmış olmasına rağmen orada J2'yi süren
    bir şey duramaz.
    """
    with pytest.raises(generate_urdf.UrdfError, match="OTESINDE"):
        generate_urdf.generate(_change_placement(design_cfg, j2="j4"))


def test_placement_typo_does_not_fall_back_silently(design_cfg: dict) -> None:
    """Bilinmeyen eklem adı hata vermeli, varsayılana düşmemeli.

    Sessiz varsayılan burada özellikle tehlikeli: "j3: j@" yazan biri motoru
    taşıdığını sanır, model taşımaz, ve fark yalnız tork ölçümünde —
    beklenenden 0.42 Nm yüksek bir sayı olarak — görünür.
    """
    with pytest.raises(generate_urdf.UrdfError, match="bilinmeyen eklem"):
        generate_urdf.generate(_change_placement(design_cfg, j3="j9"))


# --- turetilen tahrik (Faz 12 adim 0b) -------------------------------------


def _joint_drive(text: str, name: str) -> tuple[float, float]:
    """URDF'teki eklemin (velocity, effort) çifti."""
    block = re.search(rf'<joint name="{name}".*?</joint>', text, re.S)
    assert block is not None, f"URDF'te {name} eklemi yok"
    speed = re.search(r'velocity="([^"]+)"', block.group())
    effort = re.search(r'effort="([^"]+)"', block.group())
    assert speed is not None and effort is not None
    return (float(speed.group(1)), float(effort.group(1)))


def test_drive_derived_into_urdf_from_config(design_cfg: dict) -> None:
    """URDF'teki her `effort`/`velocity`, tahrik bloğunun formülünün sonucu olmalı.

    Bu testin işi bir sayıyı değil bir ZİNCİRİ korumak: motor ve redüksiyon
    değiştiğinde URDF'in kendiliğinden takip ettiğini garanti eder. Zincir
    kopsaydı Faz 13'te motor seçmek yine iki ayrı sayıyı elle güncellemek
    olurdu — ve biri unutulduğunda hiçbir şey itiraz etmezdi.
    """
    drive = settings.get(design_cfg, "tasarim.tahrik")
    motor_nm = float(settings.get(drive, "motor_tork_nm"))
    turn_s = float(settings.get(drive, "motor_azami_tur_s"))
    step_nm = float(settings.get(drive, "yuvarlama_nm"))
    step_rad_s = float(settings.get(drive, "yuvarlama_rad_s"))
    limit_of = float(settings.get(drive, "azami_hiz_siniri_rad_s"))
    on_disk = _urdf_on_disk()

    for name in ("j1", "j2", "j3", "j4", "j5"):
        ratio = float(settings.get(drive, f"reduksiyon.{name}"))
        expected_effort = round(round(motor_nm * ratio / step_nm) * step_nm, 6)
        expected_speed = min(
            round(round(2.0 * math.pi * turn_s / ratio / step_rad_s) * step_rad_s, 6), limit_of
        )
        speed, effort = _joint_drive(on_disk, name)
        assert effort == pytest.approx(expected_effort, abs=1e-9), f"{name} effort"
        assert speed == pytest.approx(expected_speed, abs=1e-9), f"{name} velocity"


def test_gear_ratio_moves_torque_and_speed_oppositely(design_cfg: dict) -> None:
    """Oranı büyütmek torku artırıp hızı DÜŞÜRMELİ — bu bloğun tek sebebi.

    2026-09-07 öncesinde tork ve hız iki bağımsız elle yazılmış sayıydı ve
    birbiriyle çelişen bir çift yazılabiliyordu (ör. "8:1'in torku, 4:1'in
    hızı"). Daha kötüsü §5'in tork süpürmesi torku HIZDAN BAĞIMSIZ gibi
    fiyatlıyordu: gerçekte redüksiyonla alınan her Nm, aynı oranda rad/s
    ödemesi demek. Test o takası sabitliyor.
    """
    duplicate = copy.deepcopy(design_cfg)
    duplicate["tasarim"]["tahrik"]["reduksiyon"]["j2"] = 20.0
    # Hız sınırı devrede kalmasın diye sınır da yükseltiliyor; amaç TAKASI
    # görmek, sınırın kırptığı bir sayıyı değil.
    duplicate["tasarim"]["tahrik"]["azami_hiz_siniri_rad_s"] = 1000.0
    basis = copy.deepcopy(design_cfg)
    basis["tasarim"]["tahrik"]["azami_hiz_siniri_rad_s"] = 1000.0

    speed_8, effort_8 = _joint_drive(generate_urdf.generate(basis), "j2")
    speed_20, effort_20 = _joint_drive(generate_urdf.generate(duplicate), "j2")

    assert effort_20 > effort_8, "oran buyudu, tork artmadi"
    assert speed_20 < speed_8, "oran buyudu ama hiz dusmedi — takas kopmus"
    # Çarpım korunur: motor aynı motordur (yuvarlama payı içinde).
    assert effort_20 * speed_20 == pytest.approx(effort_8 * speed_8, rel=0.02)


def test_speed_limit_clips_derived_ceiling(design_cfg: dict) -> None:
    """`azami_hiz_siniri_rad_s` bağlayıcı olduğunda URDF'e o sayı yazılmalı.

    Sınır ÖLÇÜLMEMİŞ bir marjdır (ayar dosyasında öyle işaretli) ve bugün
    8:1'de fiilen bağlayıcıdır: motordan türetilen tavan 7.9 rad/s, yazılan
    6.0. Sessizce devre dışı kalırsa kol, ölçülmemiş bir marjın koruduğu
    varsayılan hızın üstünde koşar.
    """
    drive = settings.get(design_cfg, "tasarim.tahrik")
    limit_of = float(settings.get(drive, "azami_hiz_siniri_rad_s"))
    turn_s = float(settings.get(drive, "motor_azami_tur_s"))
    ratio = float(settings.get(drive, "reduksiyon.j2"))

    assert 2.0 * math.pi * turn_s / ratio > limit_of, (
        "bu test sinirın BAGLAYICI oldugu bir ayarda anlamli; ayar degistiyse "
        "testin dayanagi da degismis demektir"
    )
    speed, _ = _joint_drive(_urdf_on_disk(), "j2")
    assert speed == pytest.approx(limit_of, abs=1e-9)


def test_invalid_gear_ratio_rejected(design_cfg: dict) -> None:
    """Sıfır ya da negatif oran hata vermeli — sessizce sonsuz tork üretmesin."""
    duplicate = copy.deepcopy(design_cfg)
    duplicate["tasarim"]["tahrik"]["reduksiyon"]["j2"] = 0.0
    with pytest.raises(generate_urdf.UrdfError, match="pozitif olmali"):
        generate_urdf.generate(duplicate)


# --- oran supurmesi araci (Faz 12 adim 0c) ---------------------------------


def test_ratio_sweep_goes_through_generator() -> None:
    """`--ratio` kendi tahrik modelini kurmamalı, üreticiyi çağırmalı.

    İkinci bir kopya yazılsaydı araç ile üretici sessizce ayrışabilirdi ve
    süpürme, hiç inşa edilmeyecek bir kolu ölçerdi — §5'in iki kez kaydettiği
    hata sınıfı ("ölçen aracın kendisi ölçümün parçasıdır").

    Kaynak ağacından denetleniyor: `tests/test_detector.py` ve
    `tests/test_screen.py`'deki kalıp.
    """
    source = (settings.REPO_ROOT / "app" / "measure_dynamic_torque.py").read_text(
        encoding="utf-8"
    )
    assert "generate_urdf.generate(" in source, (
        "oran supurmesi URDF'i ureticiden gecirmiyor; ikinci bir tahrik "
        "modeli yazilmis olabilir"
    )
    # Tahrik formulunun kopyasi ARACA yazilmamis olmali.
    assert "motor_tork_nm" not in source, (
        "tahrik formulu araca kopyalanmis; tek kaynak kinematics/generate_urdf"
    )
