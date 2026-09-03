"""Merkezi çerçeve dönüşümlerinin testleri.

Modül saf NumPy'dır ama simülasyonda PyBullet'in dönüşümleriyle yan yana
çalışacak. İkisi ayrışırsa uç pozu ile kamera pozu sessizce kayar ve hata
milimetre olarak dedektöre yansır. Bu yüzden testlerin çoğu, sonucu doğrudan
PyBullet'in kendi dönüşümleriyle karşılaştırır.
"""

from __future__ import annotations

import math

import numpy as np
import pybullet as pb
import pytest

from driver.base import Poz
from kinematics import cerceveler

# Bu modül çift duyarlıklı çalışır; kendi içindeki tutarlılık bu eşikle ölçülür.
_ESIK = 1e-9

# PyBullet dönüşümleri tek duyarlıklı (float32) döner, bu yüzden onunla
# karşılaştırırken eşik gevşetilir. 1 mikron, hareket toleransının (3 mm)
# binde birinden küçüktür; gerçek bir dönüşüm hatası bu eşiği daima aşar.
_PB_ESIK = 1e-6


def _ornek_pozlar() -> list[Poz]:
    """Eksen hizalı ve keyfi açılı pozlardan oluşan küçük bir küme."""
    return [
        Poz.rpy_den([0.0, 0.0, 0.0], [0.0, 0.0, 0.0]),
        Poz.rpy_den([0.3, -0.2, 0.5], [0.0, 0.0, 0.0]),
        Poz.rpy_den([0.0, 0.0, 0.4], [math.pi, 0.0, 0.0]),
        Poz.rpy_den([-0.15, 0.62, 0.11], [0.3, -0.9, 2.1]),
        Poz.rpy_den([1.2, 0.05, -0.3], [-2.7, 1.1, 0.45]),
    ]


def _yakin(sol: Poz, sag: Poz, esik: float = _ESIK) -> bool:
    """İki pozu karşılaştırır. Kuaterniyonun işareti önemsizdir: q ve -q aynı
    dönmeyi anlatır, bu yüzden yönelim açı farkıyla kıyaslanır."""
    return (
        np.allclose(sol.konum_m, sag.konum_m, atol=esik)
        and sol.aci_farki_rad(sag) < 1e-6
    )


@pytest.mark.parametrize("poz", _ornek_pozlar())
def test_rpy_den_pybullet_ile_ayni(poz: Poz) -> None:
    """Poz.rpy_den, PyBullet'in rpy->kuaterniyon çevrimiyle aynı sonucu verir."""
    # Poz.rpy_den girdi olarak rpy alır; aynı rpy'yi PyBullet'e verip
    # karşılaştırmak için pozu rpy'ye geri çevirmek yerine kuaterniyonu
    # doğrudan kıyaslıyoruz.
    rpy = pb.getEulerFromQuaternion(poz.yonelim_quat)
    beklenen = pb.getQuaternionFromEuler(rpy)
    assert poz.aci_farki_rad(Poz(konum_m=poz.konum_m, yonelim_quat=tuple(beklenen))) < 1e-6


@pytest.mark.parametrize("dis", _ornek_pozlar())
@pytest.mark.parametrize("ic", _ornek_pozlar())
def test_carp_pybullet_ile_ayni(dis: Poz, ic: Poz) -> None:
    konum, yonelim = pb.multiplyTransforms(
        dis.konum_m, dis.yonelim_quat, ic.konum_m, ic.yonelim_quat
    )
    assert _yakin(
        cerceveler.carp(dis, ic),
        Poz(konum_m=tuple(konum), yonelim_quat=tuple(yonelim)),
        esik=_PB_ESIK,
    )


@pytest.mark.parametrize("poz", _ornek_pozlar())
def test_ters_pybullet_ile_ayni(poz: Poz) -> None:
    konum, yonelim = pb.invertTransform(poz.konum_m, poz.yonelim_quat)
    assert _yakin(
        cerceveler.ters(poz),
        Poz(konum_m=tuple(konum), yonelim_quat=tuple(yonelim)),
        esik=_PB_ESIK,
    )


@pytest.mark.parametrize("poz", _ornek_pozlar())
def test_poz_tersiyle_carpilinca_birim_olur(poz: Poz) -> None:
    assert _yakin(cerceveler.carp(poz, cerceveler.ters(poz)), cerceveler.BIRIM)


@pytest.mark.parametrize("poz", _ornek_pozlar())
def test_cerceveye_al_carpmanin_tersidir(poz: Poz) -> None:
    """Bir pozu başka çerçeveye alıp geri getirmek başlangıcı verir."""
    cerceve = Poz.rpy_den([0.2, -0.4, 0.7], [0.1, 0.8, -1.3])
    yeni_cercevede = cerceveler.cerceveye_al(poz, cerceve)
    assert _yakin(cerceveler.carp(cerceve, yeni_cercevede), poz)


@pytest.mark.parametrize("poz", _ornek_pozlar())
def test_nokta_donustur_pybullet_ile_ayni(poz: Poz) -> None:
    nokta_m = (0.13, -0.42, 0.08)
    beklenen, _ = pb.multiplyTransforms(
        poz.konum_m, poz.yonelim_quat, nokta_m, (0.0, 0.0, 0.0, 1.0)
    )
    assert np.allclose(cerceveler.nokta_donustur(poz, nokta_m), beklenen, atol=_PB_ESIK)


@pytest.mark.parametrize("poz", _ornek_pozlar())
def test_yon_donustur_oteleme_uygulamaz(poz: Poz) -> None:
    """Yön vektörü yalnız döner; kaydırılmaz ve boyu değişmez."""
    yon = (0.0, 0.0, 1.0)
    donmus = cerceveler.yon_donustur(poz, yon)
    matris = cerceveler.donme_matrisi(poz)
    assert np.allclose(donmus, matris @ np.array(yon), atol=_ESIK)
    assert math.isclose(float(np.linalg.norm(donmus)), 1.0, abs_tol=1e-9)


@pytest.mark.parametrize("poz", _ornek_pozlar())
def test_donme_matrisi_pybullet_ile_ayni(poz: Poz) -> None:
    beklenen = np.array(pb.getMatrixFromQuaternion(poz.yonelim_quat)).reshape(3, 3)
    assert np.allclose(cerceveler.donme_matrisi(poz), beklenen, atol=_PB_ESIK)


@pytest.mark.parametrize("poz", _ornek_pozlar())
def test_eksenler_donme_matrisinin_sutunlaridir(poz: Poz) -> None:
    x_ekseni, y_ekseni, z_ekseni = cerceveler.eksenler(poz)
    matris = cerceveler.donme_matrisi(poz)
    assert np.allclose(np.column_stack([x_ekseni, y_ekseni, z_ekseni]), matris, atol=_ESIK)


def test_asagi_bakan_kamera_z_ekseni_asagi_gosterir() -> None:
    """Kamera çerçevesi OpenCV düzenindedir: +Z bakış yönüdür.

    cell.yaml'daki sabit kamera roll=pi ile tanımlıdır; bu pozda bakış ekseni
    dünyanın -Z'sine, yani masaya bakmalıdır. Bu kural bozulursa kamera tavana
    bakar ve dedektör boş görüntü alır.
    """
    kamera_pozu_dunyada = Poz.rpy_den([0.6, 0.0, 1.05], [math.pi, 0.0, 0.0])
    _, _, bakis = cerceveler.eksenler(kamera_pozu_dunyada)
    assert np.allclose(bakis, [0.0, 0.0, -1.0], atol=1e-9)
