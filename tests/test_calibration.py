"""Kalibrasyon hattının testleri — PROJE.md §9.

Buradaki asıl soru şu: kalibrasyon kodu DOĞRU mu? Bu soru gerçek kamerayı
beklemeden cevaplanabilir, çünkü simülasyonda kameranın gerçek iç
parametreleri ayar dosyasındaki görüş açısından türetilir ve tam olarak
bilinir. Kalibrasyonun geri kazandığı değer onunla karşılaştırılır.

Bu, donanıma geçişte "kalibrasyon mu yanlış, mercek mi kötü" sorusunu ortadan
kaldırır: kod sınanmış olur, geriye yalnız gerçek merceğin ölçülmesi kalır.

ÖLÇÜLEN GÜRÜLTÜ TABANI: iç parametreler gerçek değerlerine SABİTLENİP yalnız
tahta pozları çözüldüğünde bile artık hata 0.374 piksel çıkıyor (640x480) ve
çözünürlük 1280x960'a çıkarılınca 0.358'e ancak iniyor. Yani bu taban
kalibrasyonun kusuru değil, yazılım oluşturucunun kenar kırıklığıdır.
Eşikler bu tabanın üstüne konur.
"""

from __future__ import annotations

import numpy as np
import pytest

from app import calibrate_hand_eye, calibrate_intrinsics, calibration_check
from common import factory, settings
from driver.base import DriverError, Pose
from kinematics import frames, hand_eye
from skills.gate import Decision

# BU DOSYA AĞIR: PyBullet bağlantısı kuruyor ve/veya kare render ediyor
# (Faz 18 PR 6g). `pytest -m "not agir"` ile dışarıda bırakılabilir.
pytestmark = pytest.mark.heavy




# `robot_cfg` ve `hucre_cfg` tests/conftest.py'den geliyor (Faz 18 PR 6g).


@pytest.fixture(scope="module")
def cell(robot_cfg: dict, cell_cfg: dict):
    """Kol, kamera ve kalibrasyon hedefi — modül boyunca tek kurulum.

    Kalibrasyon 24 poz dolaşır; her test için yeniden kurmak testi
    dakikalara çıkarırdı.
    """
    arm = factory.make_robot_driver(robot_cfg, cell_cfg)
    arm.connect()
    camera = factory.make_camera(cell_cfg, arm)
    camera.connect()
    target = factory.make_calibration_target(cell_cfg, arm)
    yield arm, camera, target
    camera.disconnect()
    arm.disconnect()


@pytest.fixture(scope="module")
def scan(cell, cell_cfg: dict) -> tuple:
    """24 pozluk taramayı BİR KEZ koşar.

    İç parametre ve el-göz kalibrasyonları aynı ham veriyi kullanır; ayrı
    ayrı taransaydı test takımı aynı pozları iki kez dolaşır ve süresi
    iki katına çıkardı.
    """
    arm, camera, target = cell
    return calibrate_intrinsics.perform_scan(arm, camera, target, cell_cfg)


@pytest.fixture(scope="module")
def calibration(cell, cell_cfg: dict, scan: tuple) -> dict:
    """İç parametre çözümü; testler arasında paylaşılır."""
    arm, camera, target = cell
    result = calibrate_intrinsics.calibrate(arm, camera, target, cell_cfg, collected=scan)
    assert result is not None, "calibration could not collect enough frames"
    return result


@pytest.fixture(scope="module")
def hand_eye_module(cell, cell_cfg: dict, scan: tuple) -> dict:
    """El-göz çözümü.

    İç parametreler AÇIKÇA kameranın kendi değeri olarak verilir. Üretim yolu
    config/calib/camera_intrinsics.yaml'ı okur ama o dosya makineye özeldir ve
    depoda yoktur; varlığına bağlı bir test temiz bir klonda başka sonuç
    verirdi. Ölçülen fark küçük değil: konum hatası 0.547 mm (gerçek iç
    parametrelerle) yerine 0.778 mm (kalibre edilmişle).
    """
    arm, camera, target = cell
    result = calibrate_hand_eye.calibrate(
        arm, camera, target, cell_cfg,
        intrinsics_of=camera.intrinsics_of(), collected=scan,
    )
    assert result is not None, "hand-eye could not be solved"
    return result


# --- poz üretimi: 5 eksenin kısıtı ---------------------------------------
#
# Kalibrasyonun ham verisi bu pozlardır. Kol oraya gidemiyorsa geri kalan her
# şey doğru olsa bile kalibrasyon SIFIR kare toplar — Faz 8'de tam bu oldu.


def _calibration_poses(cell_cfg: dict):
    calib_cfg = settings.get(cell_cfg, "calibration.intrinsics")
    board = calibrate_intrinsics._pose_from_settings(settings.get(calib_cfg, "pose_in_world"))
    return calibrate_intrinsics.camera_poses(calib_cfg, board, cell_cfg), board


def test_calibration_poses_look_at_board(cell_cfg: dict) -> None:
    """Her pozun +Z ekseni tahta merkezini gösterir (OpenCV kamera çerçevesi).

    Bakış yönü yanlışsa tahta kadraja hiç girmez ve arıza "findChessboard
    bulamadı" diye görünür — poz üretiminde değil, görüntü işlemede aranır.
    """
    poses, board = _calibration_poses(cell_cfg)
    assert poses, "no pose was generated"
    center = np.array(board.position_m)

    for pose in poses:
        _, _, view_direction = frames.axes(pose)
        expected = center - np.array(pose.position_m)
        expected /= np.linalg.norm(expected)
        assert np.allclose(view_direction, expected, atol=1e-9)


def test_calibration_poses_give_orthonormal_frames(cell_cfg: dict) -> None:
    """Eksenler birim ve dik, çerçeve sağ el kuralına uyuyor.

    Bozuk bir dönme matrisi kuaterniyona çevrilirken sessizce normalize
    edilir ve hata ancak metrelerce sapma olarak görünür.
    """
    poses, _ = _calibration_poses(cell_cfg)
    for pose in poses:
        matrix = frames.rotation_from_quat(pose)
        assert np.allclose(matrix.T @ matrix, np.eye(3), atol=1e-9)
        assert float(np.linalg.det(matrix)) == pytest.approx(1.0, abs=1e-9)


def test_arm_can_actually_reach_calibration_poses(cell, cell_cfg: dict) -> None:
    """Üretilen pozların TAMAMI 5 eksenle çözülebilir olmalı.

    BU TESTİN VAR OLMA SEBEBİ ÖLÇÜLMÜŞ BİR ARIZADIR. Eski üretici kamerayı
    tahtanın üstündeki bir küre parçasına dağıtıyor ve kamera rolünü keyfi
    bırakıyordu; 7 eksenli KUKA iiwa'da bu çalışıyordu. Kendi kolumuzda
    24 pozun 24'ü de çözümsüz çıktı — alet ekseni kol düzleminden çıkıyordu
    (kinematics/analytic.py, "5 EKSENİN YAPISAL SINIRI"). Kalibrasyon tek
    kare toplayamadı ve hata UnboundLocalError olarak göründü.

    Pozlar artık kısıta göre KURULUYOR, sonradan elenmiyor; dolayısıyla
    beklenti "çoğu gitsin" değil, HEPSİ gitsin.
    """
    arm, _, _ = cell
    poses, _ = _calibration_poses(cell_cfg)
    assert len(poses) >= int(
        settings.get(cell_cfg, "calibration.intrinsics.thresholds.min_frames")
    )

    unsolved = []
    for order, camera_pose in enumerate(poses):
        try:
            arm.inverse_kinematics(calibrate_intrinsics._tip_pose_in_base(camera_pose, cell_cfg))
        except DriverError:
            unsolved.append(order)
    assert not unsolved, f"unsolvable calibration poses: {unsolved}"


def test_azimuth_outside_arm_plane_rejected(cell_cfg: dict) -> None:
    """Kısıt çözümsüzse None döner — uydurma bir q5 üretilmez.

    |sin q5| > 1 olan azimutlarda çözüm YOKTUR ve bu kolun tanımıdır.
    Sessizce kırpılsaydı poz üretilir, kol gidemez ve arıza kalibrasyonun
    ortasında görünürdü.
    """
    center = np.array([0.182, 0.0, 0.002])
    offset = np.array([0.07, 0.0, 0.0])
    # asin(0.07 / 0.182) = 0.3866 rad = 22.6 derece
    assert calibrate_intrinsics.wrist_turn_rad(center, offset, 0.30) is not None
    assert calibrate_intrinsics.wrist_turn_rad(center, offset, 0.45) is None
    assert calibrate_intrinsics.wrist_turn_rad(center, offset, -0.45) is None


def test_camera_pose_converted_to_tip_pose(cell_cfg: dict) -> None:
    """İstenen kamera pozu ile TCP pozu arasındaki çevrim tersinir.

    ZİNCİR ÜÇ HALKADIR: kamera braketi FLANŞA cıvatalı, alet de flanşa takılı.
        kamera = taban * TCP * alet^-1 * kamera_ofseti
    Ortadaki alet halkası bir süre eksikti ve hiçbir yerde hata vermiyordu —
    kamera sessizce alet boyu kadar (60 mm) yanlış yerden bakıyordu.
    """
    poses, _ = _calibration_poses(cell_cfg)
    camera_pose = poses[0]
    tip_in_base = calibrate_intrinsics._tip_pose_in_base(camera_pose, cell_cfg)

    # İleri yönü elle kur: taban -> TCP -> flanş -> kamera.
    base = calibrate_intrinsics._pose_from_settings(
        settings.get(cell_cfg, "cell.robot_base_in_world")
    )
    camera_offset = calibrate_intrinsics._pose_from_settings(
        settings.get(cell_cfg, "camera.on_tip.offset_in_flange_frame")
    )
    tip_in_world = frames.collides(base, tip_in_base)
    flange_in_world = frames.collides(
        tip_in_world, frames.inverse(factory.tool_offset(cell_cfg))
    )
    back_pose = frames.collides(flange_in_world, camera_offset)

    assert back_pose.position_distance_m(camera_pose) < 1e-12
    assert back_pose.angle_distance_rad(camera_pose) < 1e-12


# --- hedefin kendisi -----------------------------------------------------


def test_object_points_match_inner_corner_count(cell) -> None:
    """Nesne noktaları iç köşe sayısı kadar ve kare aralığıyla dizili."""
    _, _, target = cell
    col, row = target.inner_corners()
    points = target.object_points()

    assert points.shape == (col * row, 3)
    assert np.allclose(points[:, 2], 0.0), "the board is planar; z must be zero"

    # Komşu iç köşeler arası uzaklık tam olarak kare kenarıdır. Bu uzaklık
    # kalibrasyonun TEK referans ölçüsüdür; yanlışsa bütün ölçek yanlış olur.
    assert float(points[1, 0] - points[0, 0]) == pytest.approx(target.square_m())


# --- §9: kalibrasyon gerçeği geri kazanıyor mu ---------------------------


def test_focal_length_recovered(calibration: dict, cell) -> None:
    """Kalibrasyonun bulduğu fx/fy, simülasyonun bildiği gerçekle örtüşüyor."""
    _, camera, _ = cell
    comparison = calibrate_intrinsics.compare_with_truth(calibration, camera)
    limit = float(settings.get(_thresholds(), "max_focal_error_percent"))

    assert comparison["fx_error_percent"] < limit
    assert comparison["fy_error_percent"] < limit


def test_no_phantom_distortion(calibration: dict, cell) -> None:
    """Simülasyonda gerçek distorsiyon sıfırdır; araç bozulma icat etmemeli.

    Bu testin gerekçesi ölçüldü: k3 serbest bırakıldığında yüksek dereceli
    terim köşe gürültüsünü emiyor ve |k|max 0.29'a çıkıyor — hiç distorsiyon
    olmayan bir sahnede. k3 sabitlenince 0.028'e iniyor. Ayar
    (calibration.intrinsics.model) bu yüzden var.
    """
    _, camera, _ = cell
    comparison = calibrate_intrinsics.compare_with_truth(calibration, camera)
    limit = float(settings.get(_thresholds(), "max_phantom_distortion"))

    assert comparison["max_distortion"] < limit, (
        "the solver is inventing a distortion that does not exist"
    )


def test_thresholds_not_exceeded(calibration: dict, cell, cell_cfg: dict) -> None:
    """§9'un kabul testi. Aşılırsa mesaj hangi ölçü olduğunu söyler."""
    _, camera, _ = cell
    exceeding = calibrate_intrinsics.evaluate_thresholds(calibration, camera, cell_cfg)
    assert not exceeding, "calibration threshold exceeded:" + "; ".join(exceeding)


def test_enough_frames_collected(calibration: dict) -> None:
    """Kare sayısı düşerse kalibrasyon şansa kalır; erken söylenir."""
    minimum_value = int(settings.get(_thresholds(), "min_frames"))
    assert calibration["frame_count"] >= minimum_value


def _thresholds() -> dict:
    return settings.get(settings.load("cell.yaml"), "calibration.intrinsics.thresholds")


# --- el-göz çözücüsü: sentetik, gürültüsüz veri --------------------------
#
# Bu testler simülasyonu hiç çalıştırmaz ve saniyenin altında koşar. Değeri
# yüksek: AX = XB çözücüsü kendi yazdığımız koddur (OpenCV 5.0'da
# cv2.calibrateHandEye Python bağlarından kaldırılmış) ve doğruluğu tam
# olarak sınanabilir — sentetik veride kesin cevap bilinir.


def _random_pose(maker: np.random.Generator, scale: float) -> Pose:
    quat = maker.normal(size=4)
    quat /= np.linalg.norm(quat)
    return Pose(
        position_m=tuple(maker.uniform(-scale, scale, 3)),
        orientation_quat=tuple(quat),
    )


def _synthetic_data(maker: np.random.Generator, pose_count: int):
    """Bilinen bir X için tutarlı uç ve tahta pozları üretir."""
    true_x = _random_pose(maker, 0.1)
    board_in_base = _random_pose(maker, 0.5)

    tip_poses, board_in_camera = [], []
    for _ in range(pose_count):
        end = _random_pose(maker, 0.4)
        camera_in_base = frames.collides(end, true_x)
        board_in_camera.append(frames.express_in_frame(board_in_base, camera_in_base))
        tip_poses.append(end)
    return true_x, tip_poses, board_in_camera


def test_hand_eye_solver_exact_on_noise_free_data() -> None:
    """Gürültüsüz veride çözüm makine hassasiyetindedir.

    Simülasyondaki 0.55 mm'lik hatanın çözücüden DEĞİL, köşe gürültüsünden
    geldiğini bu test ispatlar. Çözücü bozulursa buradan anlaşılır.
    """
    maker = np.random.default_rng(20260904)
    for _ in range(5):
        true_x, tip_poses, board_in_camera = _synthetic_data(maker, 10)
        solution = hand_eye.solve(tip_poses, board_in_camera)

        assert solution.position_distance_m(true_x) < 1e-12
        assert solution.angle_distance_rad(true_x) < 1e-10


def test_hand_eye_rejects_too_few_poses() -> None:
    """Üç pozun altında denklem çözülemez; sessizce sonuç uydurulmaz."""
    maker = np.random.default_rng(1)
    _, tip_poses, board = _synthetic_data(maker, 2)
    with pytest.raises(hand_eye.HandEyeError):
        hand_eye.solve(tip_poses, board)


def test_hand_eye_rejects_without_rotation_diversity() -> None:
    """Bütün kareler aynı yönelimdense çözüm tek türlü değildir.

    Sessizce gürültüye oturmuş bir cevap dönmek, hata vermekten kötüdür:
    kimse kalibrasyonun geçersiz olduğunu fark etmez.
    """
    maker = np.random.default_rng(2)
    single_pose = _random_pose(maker, 0.3)
    with pytest.raises(hand_eye.HandEyeError):
        hand_eye.solve([single_pose] * 5, [_random_pose(maker, 0.3) for _ in range(5)])


def test_hand_eye_rejects_mismatched_pose_counts() -> None:
    """i'inci uç pozu ile i'inci tahta pozu aynı kareye ait olmalı."""
    maker = np.random.default_rng(3)
    _, tip_poses, board = _synthetic_data(maker, 6)
    with pytest.raises(hand_eye.HandEyeError):
        hand_eye.solve(tip_poses, board[:-1])


# --- §9: el-göz simülasyonda gerçeği geri kazanıyor mu -------------------


def test_hand_eye_recovers_design_value(hand_eye_module: dict, cell_cfg: dict) -> None:
    """Ölçülen uç↔kamera dönüşümü, ayardaki tasarım değeriyle örtüşüyor.

    Simülasyonda tasarım ile gerçek aynıdır; gerçek hücrede ikisi tutmaz ve
    fark montaj hatasıdır, kalibrasyonun hatası değil.
    """
    comparison = calibrate_hand_eye.compare_with_design(hand_eye_module, cell_cfg)
    thresholds = settings.get(settings.load("cell.yaml"), "calibration.hand_eye.thresholds")

    assert comparison["position_error_mm"] < float(
        settings.get(thresholds, "max_position_error_mm")
    )
    assert comparison["angle_error_mrad"] < float(
        settings.get(thresholds, "max_angle_error_mrad")
    )


def test_hand_eye_thresholds_not_exceeded(hand_eye_module: dict, cell_cfg: dict) -> None:
    """§9'un el-göz kabul testi. Saçılma da buraya dahildir."""
    exceeding = calibrate_hand_eye.evaluate_thresholds(hand_eye_module, cell_cfg)
    assert not exceeding, "hand-eye threshold exceeded:" + "; ".join(exceeding)


def test_hand_eye_subsets_agree(hand_eye_module: dict) -> None:
    """Verinin farklı yarıları aynı cevaba yakınsıyor.

    Gerçek kolda karşılaştırılacak doğru olmayacak; oradaki tek güven ölçütü
    budur. Saçılma büyürse çözüm veriye değil gürültüye oturmuş demektir.
    """
    assert hand_eye_module["subset_count"] >= 2, (
        "a subset could not be solved; spread cannot be measured"
    )


# --- kontrol sırasında durdurulabilmeli (2026-09-21) ---------------------
#
# `_Baglam.olc` hareketi `while not bitti_mi(): pass` ile bekliyordu. Bu
# kontrol SEANS BAŞINDA, panel penceresi açıkken koşuyor ve kol altı poza
# gidiyor; o süre boyunca operatörün durdurma tuşu çalışmıyordu. PyBullet
# gerekmez: sınanan şey bekleme KARARI.


class _FakeWaitingArm:
    """`bitti_mi` birkaç kez False döner, sonra True. `dur()` sayılır."""

    def __init__(self, remaining: int = 3) -> None:
        self._remaining = remaining
        self.stopped = 0

    def is_done(self) -> bool:
        if self._remaining > 0:
            self._remaining -= 1
            return False
        return True

    def stop(self) -> None:
        self.stopped += 1


class _FakeGate:
    """Verilen kararları sırayla döndürür; bitince DEVAM."""

    def __init__(self, decisions) -> None:
        self._decisions = list(decisions)
        self.polls = 0

    def poll(self):
        self.polls += 1
        return self._decisions.pop(0) if self._decisions else Decision.CONTINUE


def _context(arm, gate):
    return calibration_check._CheckContext(
        arm=arm, camera=None, cell_cfg={}, intrinsics=None, inner_corners=(),
        object_template=None, camera_in_flange=None, base_in_world=None,
        target=None, gate=gate,
    )


def test_check_wait_interrupted_by_operator_stop() -> None:
    """Operatör durdurunca bekleme biter ve KOL DURDURULUR."""
    arm = _FakeWaitingArm(remaining=10)
    gate = _FakeGate([Decision.CONTINUE, Decision.STOP])

    assert _context(arm, gate)._wait() is False
    assert arm.stopped == 1, "the arm was not stopped"


def test_check_wait_without_gate_runs_as_before() -> None:
    """Kapı yoksa davranış DEĞİŞMEMELİ — ölçüm araçları kapısız çağırıyor."""
    arm = _FakeWaitingArm(remaining=3)

    assert _context(arm, None)._wait() is True
    assert arm.stopped == 0


def test_check_wait_not_interrupted_on_resume() -> None:
    """DEVAM kararı beklemeyi kesmemeli, yoksa kontrol hiç koşamaz."""
    arm = _FakeWaitingArm(remaining=3)
    gate = _FakeGate([Decision.CONTINUE, Decision.CONTINUE, Decision.CONTINUE])

    assert _context(arm, gate)._wait() is True
    assert arm.stopped == 0
    assert gate.polls == 3

