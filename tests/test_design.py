"""config/arm_design.yaml'ın `kol:` bloğu bugün de türetilebiliyor mu.

BU DOSYA DA SÖZ VERİLMİŞTİ AMA YAZILMAMIŞTI (2026-09-05'te bulundu):
`app/derive_design.py` ve `config/arm_design.yaml` "tests/test_design.py
aracın bugün de aynı sayıları ürettiğini doğrular" diyordu.

NEYİ KORUDUĞU — dosyanın kendi kuralı: `tasarim.*` GİRDİDİR (elle yazılır),
`kol.*` ÇIKTIDIR (elle DEĞİŞTİRİLMEZ). Bu ayrımı ayakta tutan tek şey buydu
ve yoktu. Çıktı bloğu elle "bir tık" düzeltilirse — ya da girdi değişip araç
yeniden koşulmazsa — erişim, uzuv boyları ve eklem limitleri artık hiçbir
görev zarfının cevabı olmaz. Sayı yine makul görünür; sürüklendiği hiçbir
yerde yazmaz.

Erişimin bir GİRDİ değil ÇIKTI olduğu iddiası (PROJE.md §3, §5) tam olarak
bu testle ölçülebilir hâle geliyor.
"""

from __future__ import annotations

import math

import pytest

from app.derive_design import JOINT_NAMES, derive
from common import settings

# Türetme kayan noktalıdır ve ayar dosyasına yuvarlanarak yazılır.
# tasarim.uzuvlar.yuvarlama_m 1 mm; kıyas ondan bir mertebe sıkı yapılır ki
# yuvarlamanın kendisi kaymayı gizlemesin.
_LINK_TOLERANCE_M = 1e-4
# Limitler radyan yazılır, dört basamağa yuvarlanmış.
_LIMIT_TOLERANCE_RAD = 1e-4


@pytest.fixture(scope="module")
def design_cfg() -> dict:
    return settings.load("arm_design.yaml")


@pytest.fixture(scope="module")
def derived(design_cfg: dict) -> dict:
    """Aracı üretimdeki AYNI girdilerle koşar.

    Girdiler elle sayılmaz; hangi dosyaların okunduğu aracın kendi
    varsayılanlarıdır (app/derive_design.py, main).
    """
    return derive(
        design_cfg,
        settings.load("cell.yaml"),
        settings.load("scenarios/hole_tour.yaml"),
        settings.load("robot.yaml"),
    )


def test_link_lengths_have_not_drifted(design_cfg: dict, derived: dict) -> None:
    """Yazılı uzuv boyları bugün türetilenlerle aynı olmalı."""
    written_text = settings.get(design_cfg, "arm.links")
    geom = derived["geometry"]

    for key, computed in (
        ("pedestal_m", geom.pedestal_m),
        ("upper_arm_m", geom.upper_arm_m),
        ("forearm_m", geom.forearm_m),
        ("wrist_m", geom.wrist_m),
    ):
        assert float(settings.get(written_text, key)) == pytest.approx(
            computed, abs=_LINK_TOLERANCE_M
        ), (
            f"{key} has drifted: written {settings.get(written_text, key)}, derived "
            f"{computed:.6f}. Fix: .venv/bin/python "
            "app/derive_design.py"
        )


def test_reach_is_an_output(design_cfg: dict, derived: dict) -> None:
    """ERİŞİM BİR GİRDİ DEĞİL, TÜRETMENİN ÇIKTISIDIR (PROJE.md §5).

    Yazılı uzuvlardan hesaplanan erişim, görev zarfından türetilenle aynı
    olmalı. Ayrışırsa "0.376 m küçük makine kararı" artık hiçbir görevin
    cevabı değildir — yalnızca dosyada duran bir sayıdır.
    """
    written_text = settings.get(design_cfg, "arm.links")
    written_reach = sum(
        float(settings.get(written_text, name)) for name in ("upper_arm_m", "forearm_m", "wrist_m")
    )
    assert written_reach == pytest.approx(
        derived["geometry"].reach_m, abs=_LINK_TOLERANCE_M
    )

    # Erişim, tasarımın erişim bandı kuralını da sağlamalı: hiçbir hedef
    # omuzdan iki uzuv boyunun ust_oran'ından uzakta olamaz.
    band = settings.get(design_cfg, "design.reach_band")
    layout_math = derived["placement"]
    usage = layout_math["farthest_m"] / layout_math["two_links_m"]
    assert usage <= float(settings.get(band, "upper_ratio")) + 1e-9
    assert layout_math["nearest_m"] / layout_math["two_links_m"] >= float(
        settings.get(band, "lower_ratio")
    ) - 1e-9


def test_joint_limits_have_not_drifted(design_cfg: dict, derived: dict) -> None:
    """Yazılı limitler, ölçülen aralık + pay ile aynı olmalı.

    Limitler türetmenin en kırılgan çıktısı: `scan_side` pozu j4'ten
    105.1 derece istiyor ve pay hesaba katılmadan yazılan bir limit
    sürücünün position_margin_ratio'yla (0.98) daralıp pozu çözümsüz bırakıyordu
    (config/arm_design.yaml'daki not). O arıza bir kez yaşandı; bu test
    ikinci kez sessizce yaşanmasını engelliyor.
    """
    arm = settings.get(design_cfg, "arm")
    wrist_kind = str(settings.get(arm, "wrist"))
    written_text = {
        str(settings.get(e, "name")): e
        for e in list(settings.get(arm, "joints"))
        + list(settings.get(settings.get(arm, "wrist_joints"), wrist_kind))
    }

    for name, (lower, upper) in zip(JOINT_NAMES, derived["limits_rad"]):
        assert name in written_text, f"{name} is missing from arm_design.yaml"
        assert float(settings.get(written_text[name], "lower_limit_rad")) == pytest.approx(
            lower, abs=_LIMIT_TOLERANCE_RAD
        ), f"the lower limit of {name} has drifted"
        assert float(settings.get(written_text[name], "upper_limit_rad")) == pytest.approx(
            upper, abs=_LIMIT_TOLERANCE_RAD
        ), f"the upper limit of {name} has drifted"


def test_derivation_is_deterministic(design_cfg: dict, derived: dict) -> None:
    """Aynı girdi aynı sayıyı üretmezse regresyon ölçülemez.

    Türetme bir tarama içeriyor; sıralama ya da kayan nokta kararsızlığı
    girerse iki koşu farklı kol üretir ve yukarıdaki testler rastgele düşer.
    """
    recheck = derive(
        design_cfg,
        settings.load("cell.yaml"),
        settings.load("scenarios/hole_tour.yaml"),
        settings.load("robot.yaml"),
    )
    assert recheck["geometry"] == derived["geometry"]
    assert recheck["limits_rad"] == derived["limits_rad"]
    assert recheck["camera_distance_m"] == derived["camera_distance_m"]


def test_scale_consistent_with_scan_poses(derived: dict) -> None:
    """Türetmenin varsaydığı bakış mesafesi, hücrenin tarama pozlarıyla uyuşmalı.

    Türetme "kamera zarfı şu mesafeden görecek" diyerek kolu boyutlandırıyor;
    cell.yaml'daki tarama pozları da kamerayı bir mesafeye koyuyor. İkisi
    ayrışırsa kol, fiilen kullanılmayan bir görüş geometrisine göre
    boyutlandırılmış olur — ve bu hiçbir yerde hata vermez.

    Sınır gevşek tutuldu (%20): tarama pozları braket boşluğu ve piksel payı
    gibi ek ölçütlerle seçiliyor (cell.yaml), bire bir eşitlik beklenmez.
    Aranan şey aynı mertebede olmaları.
    """
    cell_cfg = settings.load("cell.yaml")
    surface_z = 0.0  # tarama pozları taban çerçevesinde; taban çalışma yüzeyinde
    tool_z = float(
        settings.get(
            settings.load(settings.get(cell_cfg, "tool.definition_file")),
            "tool.tip_offset.position_m",
        )[2]
    )

    distances = [
        float(settings.get(pose, "position_m")[2]) - surface_z + tool_z
        for pose in settings.get(cell_cfg, "scan.poses")
    ]
    derived_m = derived["camera_distance_m"]
    for distance in distances:
        assert distance == pytest.approx(derived_m, rel=0.20), (
            f"the scan pose puts the camera at {distance:.3f} m but the arm was sized for "
            f"{derived_m:.3f} m"
        )


def test_j5_range_covers_scan_yaws(design_cfg: dict) -> None:
    """J5 limiti, tarama pozlarının istediği yaw çeşitliliğini karşılamalı.

    Tarama pozlarının yaw'ı braket boşluğuna göre seçiliyor (cell.yaml) ve
    o seçim J5'ten belli bir aralık istiyor. Limit daralırsa tarama pozu
    sessizce çözümsüz kalır.
    """
    cell_cfg = settings.load("cell.yaml")
    yaws = [
        float(settings.get(pose, "rpy_rad")[2])
        for pose in settings.get(cell_cfg, "scan.poses")
    ]
    requested_rad = max(yaws) - min(yaws)

    wrist = settings.get(
        settings.get(design_cfg, "arm.wrist_joints"),
        str(settings.get(design_cfg, "arm.wrist")),
    )
    j5 = next(e for e in wrist if str(settings.get(e, "name")) == "j5")
    interval = float(settings.get(j5, "upper_limit_rad")) - float(
        settings.get(j5, "lower_limit_rad")
    )
    assert interval >= requested_rad, (
        f"j5 range is {math.degrees(interval):.1f} deg but the scan poses need "
        f"{math.degrees(requested_rad):.1f} deg"
    )
