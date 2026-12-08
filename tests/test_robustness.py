"""Bozunum fonksiyonları ve kopma ölçütü — RENDER YOK, saniyenin altında.

Asıl süpürme `app/measure_robustness.py`'nin işi ve dakikalar sürüyor.
Burada sınanan şey ölçümün DOĞRU ÖLÇÜP ÖLÇMEDİĞİ: bozunum gerçekten
uygulanıyor mu, girdiyi bozuyor mu, kopma ölçütü hangi durumda ne diyor.

Ölçüm aracının kendisi yanlışsa ürettiği tablo yanlış olur ve o tablo
§3'e girip Faz 15'te karar dayanağı yapılacak.
"""

from __future__ import annotations

import ast
import pathlib

import numpy as np
import pytest

from app.measure_robustness import LevelResult, is_breakdown
from common import settings
from vision import degradation

_ROOT = pathlib.Path(__file__).resolve().parent.parent


@pytest.fixture(scope="module")
def vision_cfg() -> dict:
    return settings.load("vision.yaml")


def _frame_view(value: int = 128, size=(40, 60)) -> np.ndarray:
    return np.full((*size, 3), value, dtype=np.uint8)


# --- bozunumlar gerçekten uygulanıyor mu ---------------------------------


def test_gradient_darkens_one_end_only() -> None:
    distorted = degradation.brightness_gradient(_frame_view(), 0.5)
    assert int(distorted[0, 0, 0]) == 128, "the left edge must not change"
    assert int(distorted[0, -1, 0]) == pytest.approx(64, abs=1)


def test_gamma_works_both_directions() -> None:
    """>1 karartır, <1 aydınlatır, 1.0 hiçbir şey yapmaz."""
    basis = _frame_view()
    assert np.array_equal(degradation.gamma(basis, 1.0), basis)
    assert degradation.gamma(basis, 2.0).mean() < basis.mean()
    assert degradation.gamma(basis, 0.5).mean() > basis.mean()


def test_zero_gamma_rejected() -> None:
    with pytest.raises(ValueError):
        degradation.gamma(_frame_view(), 0.0)


def test_glare_brightens_center_most() -> None:
    distorted = degradation.glare(_frame_view(100), 100.0)
    height, width = distorted.shape[:2]
    assert int(distorted[height // 2, width // 2, 0]) > int(distorted[0, 0, 0])


def test_noise_same_seed_same_result() -> None:
    """Tekrarlanabilirlik ŞART: rastgele tohum kopma noktasını koşudan
    koşuya oynatır ve sayı karşılaştırılamaz hâle gelir."""
    first = degradation.gaussian_noise(_frame_view(), 20.0)
    second = degradation.gaussian_noise(_frame_view(), 20.0)
    assert np.array_equal(first, second)
    assert first.std() > _frame_view().std()


def test_occlusion_darkens_frame() -> None:
    distorted = degradation.occlusion(_frame_view(), 0.5)
    assert int(distorted.min()) == 0
    edge = round(min(_frame_view().shape[:2]) * 0.5)
    assert int((distorted[:, :, 0] == 0).sum()) == edge * edge


def test_zero_severity_no_occlusion() -> None:
    assert np.array_equal(degradation.occlusion(_frame_view(), 0.0), _frame_view())


@pytest.mark.parametrize("name", degradation.IMAGE_DEGRADATIONS)
def test_degradation_does_not_modify_input(name: str) -> None:
    """Yerinde değiştirseydi bozunumlar birikir ve süpürme anlamını yitirirdi.

    Aynı kare bir şiddette bozulup sonraki şiddette yeniden kullanılıyor;
    girdi kirlenirse "0.4'te koptu" aslında "0.2+0.4 birlikte koptu" olurdu.
    """
    basis = _frame_view()
    duplicate = basis.copy()
    severity = 1.5 if "gamma" in name else 0.5
    degradation.apply(basis, name, severity)
    assert np.array_equal(basis, duplicate)


def test_framing_shift_is_not_an_image_degradation() -> None:
    """Kadraj kayması piksellere uygulanmaz; parça dünyada kaydırılır.

    Görüntüyü ötelemek, boşalan yere olmayan bir içerik uydurmak olurdu.
    """
    assert degradation.FRAMING_SHIFT not in degradation.IMAGE_DEGRADATIONS
    with pytest.raises(ValueError):
        degradation.apply(_frame_view(), degradation.FRAMING_SHIFT, 0.05)


# --- kopma ölçütü ---------------------------------------------------------


def _level(**fields) -> LevelResult:
    level = LevelResult(severity=fields.pop("severity", 1.0))
    level.true_holes = fields.pop("true_holes", 6)
    level.missed = fields.pop("missed", 0)
    level.false_detections = fields.pop("false_detections", 0)
    level.errors_mm = fields.pop("errors_mm", [0.05])
    assert not fields
    return level


def test_clean_level_is_not_breakdown() -> None:
    assert is_breakdown(_level(), 0, 0, 1.0, 1.5) == ""


def test_missed_hole_is_breakdown() -> None:
    """Kaçırılan delik sapma ölçüsünde HİÇ görünmez: kol o deliğe hiç
    gitmez ve geri kalan tespitler pırıl pırıl çıkar."""
    assert "missed" in is_breakdown(_level(missed=1), 0, 0, 1.0, 1.5)


def test_loss_under_invisibility_is_not_breakdown() -> None:
    """Örtülen delik gerçekten görünmüyor; bulmadı diye dedektör kopmadı.

    O iki bozunumda sorulan soru başka: görünmeye devam eden delikler hâlâ
    doğru okunuyor mu, ve olmayan delik uyduruluyor mu.
    """
    level = _level(missed=3)
    assert is_breakdown(level, 0, 0, 1.0, 1.5, invisibility_expected=True) == ""
    with_false = _level(missed=3, false_detections=1)
    assert "false_detections" in is_breakdown(
        with_false, 0, 0, 1.0, 1.5, invisibility_expected=True
    )


def test_error_over_target_is_breakdown() -> None:
    level = _level(errors_mm=[0.1, 2.0])
    assert "mean_error" in is_breakdown(level, 0, 0, 1.0, 1.5)
    # Ortalama eşiğin ALTINDA (0.85 < 1.0) ama en kötü üstünde (1.6 > 1.5):
    # iki ölçüt ayrı ayrı bakılmazsa böyle bir kopma gözden kaçar.
    level = _level(errors_mm=[0.1, 1.6])
    assert level.mean_error_mm < 1.0, "the test setup is broken"
    assert "worst_error" in is_breakdown(level, 0, 0, 1.0, 1.5)


# --- ayar ile kod aynı şeyi mi söylüyor ----------------------------------


def test_every_configured_degradation_can_be_applied(vision_cfg: dict) -> None:
    """Süpürme listesindeki her ad ya görüntü bozunumudur ya kadraj kayması.

    Yazım hatası aracı ancak koşarken düşürürdü ve süpürme dakikalar sürüyor.
    """
    known = set(degradation.IMAGE_DEGRADATIONS) | {degradation.FRAMING_SHIFT}
    names = set(settings.get(vision_cfg, "robustness.degradations"))
    assert names == known, f"settings and code differ: {names ^ known}"

    for name in names:
        severities = settings.get(vision_cfg, f"robustness.degradations.{name}")
        assert len(severities) >= 2, f"{name}: a sweep needs at least two levels"

    expected = set(settings.get(vision_cfg, "robustness.invisibility_expected"))
    assert expected <= names, "the invisibility list contains an undefined degradation"


def test_degradation_not_run_in_production_path() -> None:
    """`vision/degradation.py`'yi yalnız ölçüm aracı import etmeli.

    Modülün docstring'i "üretim yolunda koşmaz" diyor; iddia testle
    bağlanmazsa bir gün biri onu dedektöre sokar ve sentetik bozunum
    sessizce üretim karesine uygulanır.
    """
    allowed = {"app/measure_robustness.py", "tests/test_robustness.py"}
    leaks = []
    for folder in ("app", "ui", "common", "driver", "kinematics", "sim",
                   "vision", "skill", "tests"):
        for source in sorted((_ROOT / folder).rglob("*.py")):
            relative = source.relative_to(_ROOT).as_posix()
            if relative in allowed:
                continue
            tree = ast.parse(source.read_text(encoding="utf-8"))
            for node in ast.walk(tree):
                if isinstance(node, ast.ImportFrom) and node.module and (
                    "degradation" in node.module
                ):
                    leaks.append(relative)
                elif isinstance(node, ast.Import) and any(
                    "degradation" in name.name for name in node.names
                ):
                    leaks.append(relative)
    assert not leaks, f"degradation leaked into production code: {sorted(set(leaks))}"


# --- Faz 20: gerçek kamera kusurları (bulanıklık, JPEG, mercek bükülmesi) ---


def test_blur_zero_severity_keeps_frame() -> None:
    # Düz renkli kare bulanıklıktan etkilenmez; dokulu kare gerekir.
    basis = np.random.default_rng(2).integers(0, 255, size=(48, 48, 3), dtype=np.uint8)
    assert np.array_equal(degradation.blur(basis, 0.0), basis)
    assert not np.array_equal(degradation.blur(basis, 2.0), basis)


def test_jpeg_zero_severity_unchanged_and_loss_grows() -> None:
    basis = np.random.default_rng(1).integers(0, 255, size=(64, 64, 3), dtype=np.uint8)
    assert np.array_equal(degradation.jpeg_compression(basis, 0.0), basis)
    light_imports = np.abs(degradation.jpeg_compression(basis, 20.0).astype(int) - basis).mean()
    heavy = np.abs(degradation.jpeg_compression(basis, 90.0).astype(int) - basis).mean()
    assert 0.0 < light_imports < heavy


def test_lens_distortion_reversible_with_same_k1() -> None:
    """Bükülmüş görüntüdeki bir nokta, OpenCV'nin ileri modeliyle tam
    hesaplanan yere düşmeli: bozunum ile dedektörün projeksiyon modeli
    aynı matematiği kullanıyor."""
    import cv2

    from driver.camera import Intrinsics

    intrinsics = Intrinsics(fx=300.0, fy=300.0, cx=160.0, cy=120.0,
                        width=320, height=240, distortion=(0.0,) * 5)
    ideal = np.zeros((240, 320, 3), dtype=np.uint8)
    ideal[40:44, 280:284] = 255  # sağ üst köşeye yakın küçük parlak nokta
    severity = 0.2
    distorted = degradation.lens_distortion(ideal, severity, intrinsics)

    # Beklenen yer: idealdeki noktanın OpenCV ileri modeliyle bükülmüş hâli.
    point = np.array([[[282.0, 42.0]]], dtype=np.float64)
    normal = cv2.undistortPoints(point, intrinsics.matrix(), None)
    x, y = normal[0, 0]
    r2 = x * x + y * y
    k1 = -severity
    expected_u = intrinsics.fx * x * (1 + k1 * r2) + intrinsics.cx
    expected_v = intrinsics.fy * y * (1 + k1 * r2) + intrinsics.cy
    ys, xs = np.nonzero(distorted[..., 0] > 128)
    assert abs(xs.mean() - expected_u) < 1.0
    assert abs(ys.mean() - expected_v) < 1.0


def test_lens_distortion_zero_severity_keeps_frame() -> None:
    basis = _frame_view()
    assert np.array_equal(degradation.lens_distortion(basis, 0.0), basis)
