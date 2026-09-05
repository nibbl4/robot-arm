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
