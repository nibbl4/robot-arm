"""Dinamik tork ölçüm aracının kendi doğruluğu (app/measure_dynamic_torque.py).

NEYİ KORUYOR. Bu araç §5'in tork alt sınırını yeniden ölçüyor ve o sayı
Faz 12/13'te MOTOR SEÇECEK. Aracın sessizce yanlış ölçmesi, yanlış motorun
satın alınması demektir — sim'de görünmeyen, para harcandıktan sonra ortaya
çıkan bir hata sınıfı.

PYBULLET KOŞULMAZ. Sınanan şey fizik değil, ölçüm mantığıdır: düzlem nereden
türetiliyor, "düzlem altı gezi" nasıl gruplanıyor, doyum nasıl sayılıyor,
tavan aşıldığında ne oluyor. Üçü de sentetik diziyle sınanabilir ve öyle
sınanmalıdır — 20 turluk bir koşuyu teste sokmak testi dakikalara çıkarır
ve hatayı gösterdiği yeri kaybettirir.
"""

from __future__ import annotations

import pytest

from app.measure_dynamic_torque import (
    SaturationMeasurement,
    _touch_setting,
    _verify_target,
    target_height_m,
)
from common import settings
from driver.base import DriverError, Pose

# --- iniş düzleminin türetilmesi ----------------------------------------


def test_target_height_is_surface_plus_thickness():
    """Düzlem = çalışma yüzeyi + plaka kalınlığı − iniş derinliği.

    Delik AĞZI plakanın üst yüzeyidir (PROJE.md §3). Yanlış türetilirse aşma
    yanlış bir sıfır noktasına göre ölçülür ve sayı "ölçülmüş" görünmesine
    rağmen anlamsız olur.
    """
    cell_cfg = {"hucre": {"calisma_yuzeyi_yuksekligi_m": 0.30}}
    part_cfg = {"parca": {"govde": {"boyut_m": [0.12, 0.08, 0.006]}}}
    scenario_cfg = {
        "senaryo": {
            "adimlar": [
                {"yetenek": "tara"},
                {"yetenek": "hedefleri_dolas",
                 "her_hedefte": {"yetenek": "dokun", "inis_derinligi_m": 0.0}},
            ]
        }
    }
    assert target_height_m(cell_cfg, part_cfg, scenario_cfg) == pytest.approx(0.306)

    # İniş derinliği verilirse düzlem O KADAR aşağı iner: komutlanan yolun
    # kendisi plakanın içine girer ve aşma ona göre ölçülür.
    scenario_cfg["senaryo"]["adimlar"][1]["her_hedefte"]["inis_derinligi_m"] = 0.002
    assert target_height_m(cell_cfg, part_cfg, scenario_cfg) == pytest.approx(0.304)


def test_missing_touch_step_stops_measurement():
    """'dokun' içermeyen bir tarifte aşma tanımsızdır; sessizce sıfır dönmez."""
    scenario_cfg = {"senaryo": {"adimlar": [{"yetenek": "tara"}]}}
    with pytest.raises(DriverError):
        _touch_setting(scenario_cfg)


def test_derivation_consistent_with_real_recipe_and_cell():
    """Depodaki gerçek ayarlarla türetilen düzlem, deliklerin z'siyle aynı.

    Sabit sayı yazılmaz: iki bağımsız yol (hücre+parça ayarı ile parçanın
    kendi delik tanımı) aynı düzlemi vermek zorundadır.
    """
    cell_cfg = settings.load("cell.yaml")
    scenario_cfg = settings.load("senaryo/delik_dolasma.yaml")
    part_cfg = settings.load(str(settings.get(scenario_cfg, "senaryo.parca")))

    plane_m = target_height_m(cell_cfg, part_cfg, scenario_cfg)
    surface_m = float(settings.get(cell_cfg, "hucre.calisma_yuzeyi_yuksekligi_m"))
    thickness_m = float(settings.get(part_cfg, "parca.govde.boyut_m")[2])
    assert plane_m == pytest.approx(surface_m + thickness_m)


def test_derived_plane_checked_against_commanded_target():
    """Türetme ile kola FİİLEN verilen hedef ayrışırsa ölçüm durur."""
    def _touch_record(z_m):
        class _D:
            target_pose_in_world = Pose(position_m=(0.2, 0.0, z_m), orientation_quat=(0, 0, 0, 1))
        return _D()

    _verify_target([_touch_record(0.306)], 0.306, 0.001)          # tutuyor
    with pytest.raises(DriverError):
        _verify_target([_touch_record(0.310)], 0.306, 0.001)      # 4 mm ayrışma


# --- düzlem altı gezilerin gruplanması ----------------------------------


_MERGE_RADIUS_M = 0.0015  # hareket.konum_tolerans_m


def _measurement(target_z_m=0.306, ceiling_nm=2.0, saturation_threshold=0.999,
           merge_m=_MERGE_RADIUS_M):
    return SaturationMeasurement(target_z_m, [ceiling_nm], saturation_threshold, merge_m)


def _give_sequence(measurement, z_sequence, torque_nm=0.0, xy_m=(0.0, 0.0)):
    for z in z_sequence:
        measurement.sample_once([torque_nm], z, xy_m)
    measurement.shut_down()


def test_one_dive_counts_one_descent():
    """Bir iniş = düzlemin altına inip geri çıkan kesintisiz bir dizi."""
    measurement = _measurement()
    _give_sequence(measurement, [0.310, 0.307, 0.3055, 0.3040, 0.3055, 0.307, 0.310])
    assert len(measurement.excursions_m) == 1
    assert measurement.excursions_m[0] == pytest.approx(0.002, abs=1e-9)  # 0.306 - 0.304


def test_dives_into_separate_holes_counted_separately():
    """Farklı deliklere inen iki dalış birleştirilmez."""
    measurement = _measurement()
    measurement.sample_once([0.0], 0.310, (0.20, 0.0))
    measurement.sample_once([0.0], 0.305, (0.20, 0.0))
    measurement.sample_once([0.0], 0.310, (0.20, 0.0))
    measurement.sample_once([0.0], 0.303, (0.24, 0.0))   # 40 mm ötede: baska delik
    measurement.sample_once([0.0], 0.310, (0.24, 0.0))
    measurement.shut_down()
    assert len(measurement.excursions_m) == 2
    assert measurement.excursions_m[0] == pytest.approx(0.001, abs=1e-9)
    assert measurement.excursions_m[1] == pytest.approx(0.003, abs=1e-9)


def test_two_dives_on_same_target_count_once():
    """ÖLÇÜLEREK BULUNDU: kol dalıp düzlemin üstüne çıkıyor ve yeniden dalıyor.

    Ham gruplama bunu iki iniş sayıyordu (20 turda 77 gezi / 60 iniş) ve her
    fazladan küçük gezi ortalamayı aşağı çekiyordu — ölçüm, ölçtüğü şeyi
    olduğundan İYİ gösteriyordu. Derinlik ikisinin büyüğüdür.
    """
    measurement = _measurement()
    _give_sequence(measurement, [0.310, 0.3030, 0.3065, 0.3050, 0.310], xy_m=(0.20, 0.0))
    assert len(measurement.excursions_m) == 1
    assert measurement.excursions_m[0] == pytest.approx(0.003, abs=1e-9)


def test_open_descent_recorded_at_end():
    """Son iniş düzlemin altındayken koşu biterse o iniş kaybolmaz."""
    measurement = _measurement()
    _give_sequence(measurement, [0.310, 0.304])
    assert measurement.excursions_m == [pytest.approx(0.002, abs=1e-9)]


def test_trace_above_plane_gives_no_overshoot():
    """Hiç değmeyen bir yol aşma üretmez — sıfır ile 'yok' karışmaz."""
    measurement = _measurement()
    _give_sequence(measurement, [0.330, 0.320, 0.310, 0.3061])
    assert measurement.excursions_m == []


# --- doyum sayımı --------------------------------------------------------


def test_saturation_counts_samples_at_ceiling():
    measurement = _measurement(ceiling_nm=2.0, saturation_threshold=0.999)
    for torque in (0.5, 1.9, 2.0, 1.999, 0.0):
        measurement.sample_once([torque], 0.400)
    # 2.0 ve 1.999 esigi (1.998) geciyor; 1.9 gecmiyor.
    assert measurement.saturated_samples[0] == 2
    assert measurement.saturation_ratio_value(0) == pytest.approx(2 / 5)
    assert measurement.peak_torque_nm[0] == pytest.approx(2.0)


def test_torque_over_ceiling_stops_measurement():
    """Tavan türetmesinin sınavı — PyBullet uygulanan torku maxForce'a kırpar.

    Aşılıyorsa türetme (URDF effort x kuvvet_pay_orani) sürücünün fiilen
    uyguladığından ayrışmış demektir ve doyum oranı sessizce yanlış çıkardı.
    """
    measurement = _measurement(ceiling_nm=2.0)
    with pytest.raises(DriverError):
        measurement.sample_once([2.5], 0.400)


def test_no_saturation_ratio_without_samples():
    """Hiç örnek yokken oran None — sıfır bölmesi ya da sahte '%0' olmaz."""
    assert _measurement().saturation_ratio_value(0) is None
