"""urdf/kol.urdf üreticinin çıktısıyla aynı mı — Faz 8'in temel iddiası.

BU DOSYA DÖRT YERDE SÖZ VERİLMİŞTİ AMA YAZILMAMIŞTI (2026-09-05'te bulundu):
`config/robot.yaml`, `config/kol_tasarimi.yaml`, `kinematics/urdf_uret.py`
ve üretilen URDF'in kendi başlığı "tests/test_urdf.py sürüklenmediğini
doğrular" diyordu. Söz verilen güvence yoktu.

Neyi koruduğu: docs/CODING_RULES.md "kodda sabit sayı olmaz" diyor ve elle yazılmış bir
URDF tam olarak bunun ihlalidir — üstelik aynı uzuv uzunluğunu robot.yaml ile
ikinci kez tutar. Üretici varken bile dosya elle "hızlıca" düzenlenebilir ve
o an iki kaynak sessizce ayrışır: `kinematics/analitik.py` kol_tasarimi.yaml'ı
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

from common import ayarlar
from kinematics import urdf_uret


@pytest.fixture(scope="module")
def tasarim_cfg() -> dict:
    return ayarlar.yukle("kol_tasarimi.yaml")


def _diskteki_urdf() -> str:
    return (ayarlar.DEPO_KOKU / urdf_uret.CIKTI_YOLU).read_text(encoding="utf-8")


def test_urdf_ureticinin_ciktisiyla_ayni(tasarim_cfg: dict) -> None:
    """Depodaki URDF, bugün üretilenle BİREBİR aynı olmalı.

    Aşarsa iki ihtimal var ve ikisi de elle çözülmeli: ya dosya elle
    düzenlendi (geri alınmalı), ya tasarım değişti ve URDF yeniden
    üretilmedi (`.venv/bin/python -m kinematics.urdf_uret --yaz`).
    """
    uretilen = urdf_uret.uret(tasarim_cfg)
    diskteki = _diskteki_urdf()

    if uretilen != diskteki:
        uretilen_satirlar = uretilen.splitlines()
        diskteki_satirlar = diskteki.splitlines()
        for sira, (u, d) in enumerate(zip(uretilen_satirlar, diskteki_satirlar), 1):
            if u != d:
                pytest.fail(
                    f"urdf/kol.urdf ureticinin ciktisindan sapmis (satir {sira}):\n"
                    f"  uretilen: {u}\n"
                    f"  diskteki: {d}\n"
                    "Cozum: .venv/bin/python -m kinematics.urdf_uret --yaz"
                )
        pytest.fail(
            f"satir sayisi farkli: uretilen {len(uretilen_satirlar)}, "
            f"diskteki {len(diskteki_satirlar)}"
        )


def test_urdf_elle_duzenlenmeye_karsi_uyariyor() -> None:
    """Dosyanın başlığı okuyanı üreticiye yönlendirmeli.

    Uyarı olmadan, dosyayı açan kişi onu kaynak sanır ve elle düzenler.
    """
    bas = _diskteki_urdf()[:600]
    assert "URETILMISTIR" in bas
    assert "config/kol_tasarimi.yaml" in bas
    assert "urdf_uret" in bas


def test_urdf_eklem_limitleri_tasarimla_ortusuyor(tasarim_cfg: dict) -> None:
    """URDF'teki ham limitler kol_tasarimi.yaml'daki türetilmiş değerlerdir.

    Bu, metin karşılaştırmasının yakalayamayacağı bir şeyi ayrıca sınamaz —
    ama arıza mesajını okunur kılar: "satır 32 farklı" yerine "j2'nin üst
    limiti kaymış" der.
    """
    diskteki = _diskteki_urdf()
    kol = ayarlar.al(tasarim_cfg, "kol")
    bilek_tipi = str(ayarlar.al(kol, "bilek"))
    eklemler = list(ayarlar.al(kol, "eklemler")) + list(
        ayarlar.al(ayarlar.al(kol, "bilek_eklemleri"), bilek_tipi)
    )

    for eklem in eklemler:
        alt = float(ayarlar.al(eklem, "alt_limit_rad"))
        ust = float(ayarlar.al(eklem, "ust_limit_rad"))
        # Üretici sayıları kendi biçimiyle yazıyor; ikisini de aynı biçimden
        # geçirip arıyoruz ki kıyas biçim farkına takılmasın.
        beklenen = f'lower="{urdf_uret._sayi(alt)}" upper="{urdf_uret._sayi(ust)}"'
        assert beklenen in diskteki, (
            f"{ayarlar.al(eklem, 'ad')} limiti URDF'te bulunamadi: {beklenen}"
        )


def test_bes_eksen_ve_tool0_var(tasarim_cfg: dict) -> None:
    """Sürücü uç link'i ADA GÖRE arıyor; adı değişirse hiçbir şey çalışmaz.

    `config/robot.yaml` `robot.uc_link_adi: tool0` diyor. URDF'te o ad yoksa
    sürücü bağlanamaz — bu testin işi o sözleşmeyi sabitlemek.
    """
    diskteki = _diskteki_urdf()
    robot_cfg = ayarlar.yukle("robot.yaml")
    uc_adi = str(ayarlar.al(robot_cfg, "robot.uc_link_adi"))
    assert f'<link name="{uc_adi}"' in diskteki

    eklem_sayisi = len(ayarlar.al(robot_cfg, "robot.baslangic_eklem_acilari_rad"))
    donen = diskteki.count('type="revolute"')
    assert donen == eklem_sayisi, (
        f"URDF'te {donen} doner eklem var, robot.yaml {eklem_sayisi} eksen bekliyor"
    )


def test_tool0_atalet_blogu_acik() -> None:
    """tool0'ın <inertial> bloğu AÇIKÇA yazılmış olmalı — ölçülmüş bir arıza.

    PyBullet, inertial etiketi olmayan uzva sessizce mass=1, inertia=(1,1,1)
    atıyor. tool0 için bu, flanşta hayalet bir kilogram demek: J2'nin
    yerçekimi torku 5.35 Nm çıkıyordu, ölçülen doğrusu 1.66 Nm. Yani tahrik
    boyutlandırması 3 kat yanlış olurdu ve hata hiçbir yerde görünmezdi.
    """
    diskteki = _diskteki_urdf()
    for link_adi in ("base_link", "tool0"):
        bas = diskteki.index(f'<link name="{link_adi}"')
        son = diskteki.index("</link>", bas)
        assert "<inertial>" in diskteki[bas:son], (
            f"{link_adi} atalet blogu YOK; PyBullet oraya sessizce 1 kg atar"
        )


# --- kamera braketi (Faz 10, adım 1c) -------------------------------------


def _agac():
    """URDF'i XML olarak ayrıştırır — YORUMLARI ATARAK.

    Dosya katı XML DEĞİLDİR ve bu bilinçlidir: başlıktaki koşum satırı
    `--yaz` bayrağını taşıyor ve XML, yorumun içinde çift tireyi yasaklıyor.
    PyBullet'in ayrıştırıcısı (tinyxml) kabul ediyor, dosyanın tek tüketicisi
    de odur. Test yalnız etiketlere baktığı için yorumları atmak yeterli;
    başlığın kendisi ayrıca test_urdf_elle_duzenlenmeye_karsi_uyariyor ile
    sınanıyor.
    """
    import re
    import xml.etree.ElementTree as ET

    return ET.fromstring(re.sub(r"<!--.*?-->", "", _diskteki_urdf(), flags=re.S))


def _braket_uzvu():
    """Üretilen URDF'ten `kamera_braketi` uzvunu ayrıştırır."""
    kok = _agac()
    for uzuv in kok.findall("link"):
        if uzuv.get("name") == "kamera_braketi":
            return uzuv
    pytest.fail("URDF'te kamera_braketi uzvu YOK")


def _braket_eklemi():
    kok = _agac()
    for eklem in kok.findall("joint"):
        if eklem.get("name") == "kamera_braketi_eklemi":
            return eklem
    pytest.fail("URDF'te kamera_braketi_eklemi YOK")


def test_kamera_braketi_tool0a_bagli(tasarim_cfg: dict) -> None:
    """Braket flanşa (tool0) cıvatalıdır — TCP'ye değil.

    Fark ölçülebilir bir şeydir: TCP'ye bağlansaydı "tornavida ucunu 60 mm'den
    200 mm'ye çıkar" gibi bir ALET ayarı kamerayı da 140 mm oynatırdı, oysa
    gerçekte braket yerinde durur. Aynı ayrım driver/base.py'de flans_pozu ile
    uc_pozu'nun neden iki ayrı şey olduğunu da açıklıyor.
    """
    eklem = _braket_eklemi()
    assert eklem.get("type") == "fixed"
    assert eklem.find("parent").get("link") == "tool0"
    assert eklem.find("child").get("link") == "kamera_braketi"

    yaricap = float(ayarlar.al(tasarim_cfg, "tasarim.kamera_braketi.yanal_yaricap_m"))
    xyz = [float(v) for v in eklem.find("origin").get("xyz").split()]
    assert xyz == pytest.approx([yaricap, 0.0, 0.0], abs=1e-12)


def test_kamera_braketinin_kutlesi_ve_kutusu_ayardan_geliyor(tasarim_cfg: dict) -> None:
    """Kütle ve kutu ölçüsü ayar dosyasındaki sayılar olmalı.

    Kütle 2026-09-06'da eklendi ve ETKİSİ ÖLÇÜLDÜ: braketin GEOMETRİSİ hiçbir
    şeye değmiyor (kütlesiz braketle ölçülen boşluklar braketsizle bit düzeyinde
    aynı çıktı), ama 0.08 kg'lık KÜTLESİ 9 inişin 6'sını düşürüyor — kol
    doğrusal yolu izleyemiyor. Yani buradaki sayı süs değil, §5'in yük
    marjının doğrudan karşılığı.
    """
    braket = ayarlar.al(tasarim_cfg, "tasarim.kamera_braketi")
    uzuv = _braket_uzvu()

    kutle = float(uzuv.find("inertial/mass").get("value"))
    assert kutle == pytest.approx(float(ayarlar.al(braket, "kutle_kg")), abs=1e-12)

    boyut = [float(v) for v in ayarlar.al(braket, "govde_boyut_m")]
    kutu = [float(v) for v in uzuv.find("collision/geometry/box").get("size").split()]
    assert kutu == pytest.approx(boyut, abs=1e-12)


def test_kamera_braketinin_gorsel_govdesi_yok() -> None:
    """Braketin `<visual>`ı OLMAMALI — ölçülmüş bir arıza, üslup tercihi değil.

    Kameranın kendi origin'i tam bu kutunun MERKEZİNDEDİR (cell.yaml,
    kamera.ucta.ofset_flans_cercevesinde ile aynı nokta). Görsel gövde
    konulsaydı kamera kendi mesh'inin içinde kalırdı ve TinyRenderer'ın Linux
    derlemesi o düzende getCameraImage'da KİLİTLENİYOR — CI'ı 20 dakika
    donduran arıza buydu (PROJE.md §3). Yakın düzlemi 0.05 -> 0.15 m büyütmek
    denendi ve ÇÖZMEDİ; yani "kamera biraz uzaklaşsın" bir çözüm değil.

    Çarpışma gövdesi oluşturucuya görünmez, bu yüzden ölçüm etkilenmez.
    """
    uzuv = _braket_uzvu()
    assert uzuv.find("visual") is None, (
        "kamera_braketi'ne <visual> eklenmis; kamera o kutunun MERKEZINDE "
        "oturuyor ve TinyRenderer bu duzende donuyor (CI 20 dk kilitlendi)"
    )
    assert uzuv.find("collision") is not None


# --- motor yerlesimi (Faz 12 adim 0a) --------------------------------------


def _uzuv_kutleleri(metin: str) -> dict[str, float]:
    """URDF metnindeki uzuv adı -> kütle. Sıraya değil ADA bakar.

    Yorumlar atılıyor: dosya katı XML değildir, sebebi `_agac()`'ta yazılı
    (başlıktaki `--yaz` bayrağı XML yorumunda yasak olan çift tireyi taşır).
    """
    kok = ElementTree.fromstring(re.sub(r"<!--.*?-->", "", metin, flags=re.S))
    return {
        uzuv.get("name"): float(uzuv.find("inertial/mass").get("value"))
        for uzuv in kok.findall("link")
    }


def _yerlesimi_degistir(tasarim_cfg: dict, **yeni: str) -> dict:
    kopya = copy.deepcopy(tasarim_cfg)
    ayarlar.al(kopya, "tasarim.tahrik.motor_yerlesimi").update(yeni)
    return kopya


def test_motor_yerlesimi_kutleyi_KORUYARAK_tasiyor(tasarim_cfg: dict) -> None:
    """Motoru geriye almak kütleyi TAŞIR, yaratmaz ya da yok etmez.

    Bu testin işi bir hesabı değil bir SINIRI korumak: yerleşim, kolun neyi
    taşıdığını değiştirmemeli, yalnız NEREDE taşıdığını değiştirmeli. Toplam
    kütle kayarsa J2'nin torku "iyileşmiş" görünür ama sebebi mekanik değil
    muhasebe hatası olur — yani tam olarak PROJE.md §5'in düzeltmek için
    yazıldığı hata sınıfı.
    """
    kimlik = _uzuv_kutleleri(urdf_uret.uret(tasarim_cfg))
    tasinmis = _uzuv_kutleleri(
        urdf_uret.uret(_yerlesimi_degistir(tasarim_cfg, j3="j2", j4="j2"))
    )

    # TOLERANS TÜRETİLDİ, SEÇİLMEDİ: kütleler URDF'e METİN olarak yazılıyor ve
    # urdf_uret._sayi biçimi "%.9g", yani ~1 kg'lik bir değerde mutlak hata
    # ~1e-9. Sekiz uzvun toplamında ~1e-8. Daha dar bir tolerans metin
    # yuvarlamasını mekanik bir arıza gibi gösterirdi.
    assert sum(kimlik.values()) == pytest.approx(sum(tasinmis.values()), abs=1e-8)

    govde = ayarlar.al(tasarim_cfg, "tasarim.govde")
    motor = float(ayarlar.al(govde, "motor_kutlesi_kg"))
    bilek_motor = float(ayarlar.al(govde, "bilek_motor_kutlesi_kg"))

    # j3'un motoru link_3'ten, j4'unki link_4'ten CIKIP link_2'ye eklenmeli.
    assert tasinmis["link_2"] - kimlik["link_2"] == pytest.approx(motor + bilek_motor, abs=1e-9)
    assert kimlik["link_3"] - tasinmis["link_3"] == pytest.approx(motor, abs=1e-9)
    assert kimlik["link_4"] - tasinmis["link_4"] == pytest.approx(bilek_motor, abs=1e-9)


def test_kimlik_yerlesimi_eski_urdfi_uretir(tasarim_cfg: dict) -> None:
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
    kimlik = _yerlesimi_degistir(
        tasarim_cfg, **{f"j{n}": f"j{n}" for n in range(1, 7)}
    )
    beklenen = _uzuv_kutleleri(urdf_uret.uret(kimlik))

    # Faz 12 oncesi uretilmis URDF'in kutleleri — ELLE YAZILDI ve bilincli:
    # ureticinin kendi ciktisindan alinsa test kendini dogrulardi.
    assert beklenen["link_1"] == pytest.approx(0.992513214, abs=1e-9)
    assert beklenen["link_2"] == pytest.approx(0.40852, abs=1e-9)
    assert beklenen["link_3"] == pytest.approx(0.38178784, abs=1e-9)
    assert beklenen["link_4"] == pytest.approx(0.12413714, abs=1e-9)
    assert beklenen["link_5"] == pytest.approx(0.172412454, abs=1e-9)


def test_motor_surdugu_eklemin_otesine_konamaz(tasarim_cfg: dict) -> None:
    """"j2: j4" reddedilmeli — motor kendini kaldıramaz.

    Sessizce kabul edilseydi model fiziksel olarak imkânsız bir montajı
    tarif eder ve J2'nin torku olduğundan KÜÇÜK çıkardı: motorun kütlesi
    J2'nin taşıdığı bir uzva yazılmış olmasına rağmen orada J2'yi süren
    bir şey duramaz.
    """
    with pytest.raises(urdf_uret.UrdfHatasi, match="OTESINDE"):
        urdf_uret.uret(_yerlesimi_degistir(tasarim_cfg, j2="j4"))


def test_yerlesimde_yazim_hatasi_sessizce_kimlige_dusmez(tasarim_cfg: dict) -> None:
    """Bilinmeyen eklem adı hata vermeli, varsayılana düşmemeli.

    Sessiz varsayılan burada özellikle tehlikeli: "j3: j@" yazan biri motoru
    taşıdığını sanır, model taşımaz, ve fark yalnız tork ölçümünde —
    beklenenden 0.42 Nm yüksek bir sayı olarak — görünür.
    """
    with pytest.raises(urdf_uret.UrdfHatasi, match="bilinmeyen eklem"):
        urdf_uret.uret(_yerlesimi_degistir(tasarim_cfg, j3="j9"))


# --- turetilen tahrik (Faz 12 adim 0b) -------------------------------------


def _eklem_tahriki(metin: str, ad: str) -> tuple[float, float]:
    """URDF'teki eklemin (velocity, effort) çifti."""
    blok = re.search(rf'<joint name="{ad}".*?</joint>', metin, re.S)
    assert blok is not None, f"URDF'te {ad} eklemi yok"
    hiz = re.search(r'velocity="([^"]+)"', blok.group())
    kuvvet = re.search(r'effort="([^"]+)"', blok.group())
    assert hiz is not None and kuvvet is not None
    return (float(hiz.group(1)), float(kuvvet.group(1)))


def test_tahrik_urdfe_ayardan_TURETILEREK_giriyor(tasarim_cfg: dict) -> None:
    """URDF'teki her `effort`/`velocity`, tahrik bloğunun formülünün sonucu olmalı.

    Bu testin işi bir sayıyı değil bir ZİNCİRİ korumak: motor ve redüksiyon
    değiştiğinde URDF'in kendiliğinden takip ettiğini garanti eder. Zincir
    kopsaydı Faz 13'te motor seçmek yine iki ayrı sayıyı elle güncellemek
    olurdu — ve biri unutulduğunda hiçbir şey itiraz etmezdi.
    """
    tahrik = ayarlar.al(tasarim_cfg, "tasarim.tahrik")
    motor_nm = float(ayarlar.al(tahrik, "motor_tork_nm"))
    tur_s = float(ayarlar.al(tahrik, "motor_azami_tur_s"))
    adim_nm = float(ayarlar.al(tahrik, "yuvarlama_nm"))
    adim_rad_s = float(ayarlar.al(tahrik, "yuvarlama_rad_s"))
    siniri = float(ayarlar.al(tahrik, "azami_hiz_siniri_rad_s"))
    diskteki = _diskteki_urdf()

    for ad in ("j1", "j2", "j3", "j4", "j5"):
        oran = float(ayarlar.al(tahrik, f"reduksiyon.{ad}"))
        beklenen_kuvvet = round(round(motor_nm * oran / adim_nm) * adim_nm, 6)
        beklenen_hiz = min(
            round(round(2.0 * math.pi * tur_s / oran / adim_rad_s) * adim_rad_s, 6), siniri
        )
        hiz, kuvvet = _eklem_tahriki(diskteki, ad)
        assert kuvvet == pytest.approx(beklenen_kuvvet, abs=1e-9), f"{ad} effort"
        assert hiz == pytest.approx(beklenen_hiz, abs=1e-9), f"{ad} velocity"


def test_reduksiyon_torku_ve_hizi_ZIT_yonde_degistirir(tasarim_cfg: dict) -> None:
    """Oranı büyütmek torku artırıp hızı DÜŞÜRMELİ — bu bloğun tek sebebi.

    2026-09-07 öncesinde tork ve hız iki bağımsız elle yazılmış sayıydı ve
    birbiriyle çelişen bir çift yazılabiliyordu (ör. "8:1'in torku, 4:1'in
    hızı"). Daha kötüsü §5'in tork süpürmesi torku HIZDAN BAĞIMSIZ gibi
    fiyatlıyordu: gerçekte redüksiyonla alınan her Nm, aynı oranda rad/s
    ödemesi demek. Test o takası sabitliyor.
    """
    kopya = copy.deepcopy(tasarim_cfg)
    kopya["tasarim"]["tahrik"]["reduksiyon"]["j2"] = 20.0
    # Hız sınırı devrede kalmasın diye sınır da yükseltiliyor; amaç TAKASI
    # görmek, sınırın kırptığı bir sayıyı değil.
    kopya["tasarim"]["tahrik"]["azami_hiz_siniri_rad_s"] = 1000.0
    temel = copy.deepcopy(tasarim_cfg)
    temel["tasarim"]["tahrik"]["azami_hiz_siniri_rad_s"] = 1000.0

    hiz_8, kuvvet_8 = _eklem_tahriki(urdf_uret.uret(temel), "j2")
    hiz_20, kuvvet_20 = _eklem_tahriki(urdf_uret.uret(kopya), "j2")

    assert kuvvet_20 > kuvvet_8, "oran buyudu, tork artmadi"
    assert hiz_20 < hiz_8, "oran buyudu ama hiz dusmedi — takas kopmus"
    # Çarpım korunur: motor aynı motordur (yuvarlama payı içinde).
    assert kuvvet_20 * hiz_20 == pytest.approx(kuvvet_8 * hiz_8, rel=0.02)


def test_hiz_siniri_turetilen_tavani_kirpiyor(tasarim_cfg: dict) -> None:
    """`azami_hiz_siniri_rad_s` bağlayıcı olduğunda URDF'e o sayı yazılmalı.

    Sınır ÖLÇÜLMEMİŞ bir marjdır (ayar dosyasında öyle işaretli) ve bugün
    8:1'de fiilen bağlayıcıdır: motordan türetilen tavan 7.9 rad/s, yazılan
    6.0. Sessizce devre dışı kalırsa kol, ölçülmemiş bir marjın koruduğu
    varsayılan hızın üstünde koşar.
    """
    tahrik = ayarlar.al(tasarim_cfg, "tasarim.tahrik")
    siniri = float(ayarlar.al(tahrik, "azami_hiz_siniri_rad_s"))
    tur_s = float(ayarlar.al(tahrik, "motor_azami_tur_s"))
    oran = float(ayarlar.al(tahrik, "reduksiyon.j2"))

    assert 2.0 * math.pi * tur_s / oran > siniri, (
        "bu test sinirın BAGLAYICI oldugu bir ayarda anlamli; ayar degistiyse "
        "testin dayanagi da degismis demektir"
    )
    hiz, _ = _eklem_tahriki(_diskteki_urdf(), "j2")
    assert hiz == pytest.approx(siniri, abs=1e-9)


def test_gecersiz_reduksiyon_reddediliyor(tasarim_cfg: dict) -> None:
    """Sıfır ya da negatif oran hata vermeli — sessizce sonsuz tork üretmesin."""
    kopya = copy.deepcopy(tasarim_cfg)
    kopya["tasarim"]["tahrik"]["reduksiyon"]["j2"] = 0.0
    with pytest.raises(urdf_uret.UrdfHatasi, match="pozitif olmali"):
        urdf_uret.uret(kopya)


# --- oran supurmesi araci (Faz 12 adim 0c) ---------------------------------


def test_oran_supurmesi_urdfi_uretinden_geciriyor() -> None:
    """`--oran` kendi tahrik modelini kurmamalı, üreticiyi çağırmalı.

    İkinci bir kopya yazılsaydı araç ile üretici sessizce ayrışabilirdi ve
    süpürme, hiç inşa edilmeyecek bir kolu ölçerdi — §5'in iki kez kaydettiği
    hata sınıfı ("ölçen aracın kendisi ölçümün parçasıdır").

    Kaynak ağacından denetleniyor: `tests/test_dedektor.py` ve
    `tests/test_ekran.py`'deki kalıp.
    """
    kaynak = (ayarlar.DEPO_KOKU / "app" / "tork_dinamik_olcum.py").read_text(
        encoding="utf-8"
    )
    assert "urdf_uret.uret(" in kaynak, (
        "oran supurmesi URDF'i ureticiden gecirmiyor; ikinci bir tahrik "
        "modeli yazilmis olabilir"
    )
    # Tahrik formulunun kopyasi ARACA yazilmamis olmali.
    assert "motor_tork_nm" not in kaynak, (
        "tahrik formulu araca kopyalanmis; tek kaynak kinematics/urdf_uret"
    )
