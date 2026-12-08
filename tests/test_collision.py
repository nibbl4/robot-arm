"""Taşınabilir çarpışma modeli PyBullet'le aynı gerçeği mi görüyor (Faz 10, adım 2).

NEYİ KORUYOR. `kinematics/collision.py` korumanın (adım 3) tek bilgi kaynağıdır
ve gerçek kolda PyBullet olmayacağı için orada tek başına çalışacak. Modelin
sessizce yanlış olması, korumanın "yol temiz" deyip kolu bir şeye sürmesi
demektir — ve bu, korumanın hiç olmamasından KÖTÜDÜR, çünkü ona güvenilir.

KABUL ÖLÇÜTÜ TEK YÖNLÜDÜR: model, PyBullet'in çarpışma dediği hiçbir duruşa
temiz diyemez. Ters yön (modelin gereğinden karamsar olması) serbesttir ve
ölçülür — model bilinçli olarak karamsardır (kutu kesitler çevrel yarıçapla
sarılır, kapsül-kutu mesafesinden örnekleme payı düşülür).
"""

from __future__ import annotations

import math
import random

import numpy as np
import pytest

from app.measure_collision import Twin, _obstacles_to_boxes, _pair_key
from common import factory, settings
from driver.base import Pose
from kinematics import collision

# BU DOSYA AĞIR: PyBullet bağlantısı kuruyor ve/veya kare render ediyor
# (Faz 18 PR 6g). `pytest -m "not agir"` ile dışarıda bırakılabilir.
pytestmark = pytest.mark.heavy



# Karar bandı: PyBullet'in boşluğunun sıfıra bu kadar yakın olduğu bölge.
# Korumanın kararı burada verilir; modelin PyBullet'in ÜSTÜNE çıkmaması
# gereken yer de burasıdır. Derin girmelerde iki ölçü farklı büyüklüklerdir
# (nokta-kutu "en yakın yüz" ile temas normali boyunca ayırma) ve orada fark
# zararsızdır — ikisi de çarpışma der.
_DECISION_BAND_M = 0.005

_SEED = 20260904


@pytest.fixture(scope="module")
def setup_state(robot_cfg, cell_cfg):
    # Ayarlar tests/conftest.py'den geliyor (Faz 18 PR 6g). Bu dosya yüklenen
    # sözlüğü KOPYALAMADAN değiştiriyordu; fixture artık kopyalıyor.
    part_cfg = settings.load(str(settings.get(cell_cfg, "cell.part.definition_file")))

    arm = factory.make_robot_driver(robot_cfg, cell_cfg)
    arm.connect()
    scene = factory.make_part_scene(cell_cfg, arm)
    part_pose = scene.place()

    twin = Twin(robot_cfg, cell_cfg, part_cfg)
    twin.put_part(part_pose)
    model = collision.ArmModel.from_settings(
        settings.load(str(settings.get(robot_cfg, "robot.design_file"))),
        settings.load(str(settings.get(cell_cfg, "tool.definition_file"))),
    )
    obstacles = _obstacles_to_boxes(cell_cfg, part_cfg, part_pose)
    limits = arm.joint_limits_rad()
    start = settings.get(robot_cfg, "robot.start_joint_angles_rad")
    try:
        yield {
            "twin": twin, "model": model, "obstacles": obstacles,
            "limits": limits, "start": start,
        }
    finally:
        arm.disconnect()
        twin.disconnect()


def _model_structural(setup_state) -> set:
    """Modelin kendi türettiği yapısal + cıvatalı çiftler."""
    mount = next(e for e in setup_state["obstacles"] if e.name == "table")
    return setup_state["model"].structural_pairs(setup_state["start"]) | collision.bolted_pairs(
        setup_state["model"], setup_state["start"], mount, 0.002
    )


def test_structural_pairs_match_pybullet_measurement(setup_state) -> None:
    """Model zincirden TÜRETİYOR, PyBullet 200 duruş tarayarak ÖLÇÜYOR.

    İkisinin aynı çıkması tesadüf değil ama garanti de değil: "komşuları atla"
    kuralının yetmediği ölçülerek bulunmuştu (link_4 ile link_5 aynı eklem
    merkezini paylaşır, bu yüzden komşu OLMAYAN link_3 <-> link_5 de yapısal).
    Model uç noktası paylaşımına bakıyor; bu test o kuralın ölçümle aynı
    kümeyi verdiğini sabitler.

    `link_1 <-> table` de bu kümededir ve anlamı şudur: kaide sütunu masadan
    hiçbir duruşta ayrılmaz — çünkü robot ona CIVATALIDIR. PyBullet bunu
    adım 0'da ölçmüştü; üretim sahnesinde aynı gerçeğin temas kısıtı olarak
    durduğu ise Faz 10 adım 1c'de bulundu (PROJE.md §3).
    """
    measured = set(
        setup_state["twin"].find_structural_pairs(setup_state["limits"], 200, _SEED).keys()
    )
    derived = _model_structural(setup_state)
    assert {_pair_key(a) for a in derived} == {_pair_key(a) for a in measured}


def test_model_gives_no_false_clear_against_pybullet(setup_state) -> None:
    """Fazın kabul ölçütü: yanlış-temiz SIFIR, karar bandında iyimserlik yok.

    Tam tarama araçta kalır (`app/measure_collision.py --validate-model`,
    500 duruş); buradaki küçük sürüm takımın bütçesine sığar ve bozulmayı
    yakalar. Ölçülen (500 duruş): yanlış-temiz 0, karar bandında en iyimser
    -0.012 mm, ortalama karamsarlık 12.9 mm.
    """
    setup_state["twin"].find_structural_pairs(setup_state["limits"], 200, _SEED)
    structural = _model_structural(setup_state)
    picker = random.Random(_SEED)

    false_clear = []
    most_optimistic = -math.inf
    compared = 0
    for _ in range(120):
        configuration = [picker.uniform(lower, upper) for lower, upper in setup_state["limits"]]
        setup_state["twin"].set_configuration(configuration)
        actual = {
            _pair_key(name): clearance
            for name, clearance in setup_state["twin"].clearances(0.05)
        }
        estimate = collision.clearances(
            setup_state["model"], configuration, setup_state["obstacles"], 0.002, structural
        )
        for name, model_m in estimate.items():
            key = _pair_key(name)
            if key not in actual:
                continue
            compared += 1
            pybullet_m = actual[key]
            if pybullet_m < 0.0 <= model_m:
                false_clear.append((name, pybullet_m, model_m))
            if pybullet_m > -_DECISION_BAND_M:
                most_optimistic = max(most_optimistic, model_m - pybullet_m)

    assert compared > 100, "no pair to compare; the test is running empty"
    assert not false_clear, f"the model called a dirty pose clean: {false_clear[:3]}"
    assert most_optimistic <= 1e-6, (
        f"in the decision band the model is {most_optimistic * 1000:.4f} mm above PyBullet; the "
        "guard could call a dirty "
        "pose clean"
    )


def test_capsule_capsule_hand_computed_cases() -> None:
    """Kapalı form, elle çözülebilen üç durumda doğrulanır.

    Ayrık durumlar bilerek seçildi: paralel parçalar (payda sıfıra gider),
    sıfır boylu parça (bilek uzuvlarında olabiliyor) ve kesişen parçalar.
    """
    def unit(a, b, r):
        return collision.Capsule("x", np.array(a, float), np.array(b, float), r)

    # Paralel, 3 m ayrık, yarıçaplar 0.5 + 0.25 -> bosluk 2.25
    assert collision.capsule_capsule_distance_m(
        unit([0, 0, 0], [1, 0, 0], 0.5), unit([0, 3, 0], [1, 3, 0], 0.25)
    ) == pytest.approx(2.25)

    # Sıfır boylu (nokta) ile parça: dik uzaklık 4, yarıçaplar 1 -> 2
    assert collision.capsule_capsule_distance_m(
        unit([0, 0, 0], [0, 0, 0], 1.0), unit([-5, 4, 0], [5, 4, 0], 1.0)
    ) == pytest.approx(2.0)

    # Kesişen parçalar: mesafe 0, yarıçaplar toplamı kadar NEGATİF
    assert collision.capsule_capsule_distance_m(
        unit([-1, 0, 0], [1, 0, 0], 0.1), unit([0, -1, 0], [0, 1, 0], 0.2)
    ) == pytest.approx(-0.3)


def test_capsule_box_sampling_never_exceeds_truth() -> None:
    """Kaba örnekleme, ince örneklemenin verdiğinden BÜYÜK bir boşluk vermemeli.

    Örnekleme payı (adim/2) bunun için düşülüyor: mesafe fonksiyonu doğru
    parçası boyunca 1-Lipschitz olduğu için iki örnek arasında kalan gerçek
    en küçük değer, örneklerin en küçüğünden en fazla adim/2 aşağıdadır.
    Yani örnekleme kirliyi temiz gösteremez. Bu test o savı, kaba (5 mm) ile
    çok ince (0.05 mm) örneklemeyi karşılaştırarak sınar.
    """
    box = collision.Box.from_pose(
        "table", Pose.from_rpy([0.0, 0.0, 0.0], [0.0, 0.3, 0.0]), [0.4, 0.4, 0.1]
    )
    picker = random.Random(_SEED)
    for _ in range(200):
        a = np.array([picker.uniform(-0.5, 0.5) for _ in range(3)])
        b = np.array([picker.uniform(-0.5, 0.5) for _ in range(3)])
        capsule = collision.Capsule("link", a, b, picker.uniform(0.005, 0.05))
        coarse = collision.capsule_box_distance_m(capsule, box, 0.005)
        thin = collision.capsule_box_distance_m(capsule, box, 0.00005)
        assert coarse <= thin + 1e-12, (
            f"coarse sampling {coarse:.6f} > fine {thin:.6f}: the margin is not enough"
        )
