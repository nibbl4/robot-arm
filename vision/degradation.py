"""Synthetic image degradations, used to measure where the detector breaks.

This module does not run on the production path. Nothing calls it except
`app/measure_robustness.py`; the detector and the skill layer do not know it
exists. It lives here so that it can be tested: the functions are pure, an array
goes in and an array comes out, and no simulator is needed.

Why it is needed (PROJECT.md §3, phase 15): all current thresholds are tuned to
PyBullet's scene, which has no noise, no shadows and a single part. Knowing in
advance what surprises a real camera brings is cheaper than asking "is the
calibration wrong, is the lens bad or is code missing" all at once on that day.

Degradations are measured, not corrected. Which ones to correct is a separate,
later decision; correcting without measuring means winning in simulation and
losing in reality.
"""

from __future__ import annotations

import cv2
import numpy as np

# Degradation names: the settings file, the measurement output and the tests use the same constant.
BRIGHTNESS_GRADIENT = "brightness_gradient"
# The two directions of gamma are swept separately: mixed in one list, "stop at
# the first break" would lose its meaning, since darkening holds while
# brightening breaks, and one breaking point cannot describe both (measured).
GAMMA_DARKEN = "gamma_darken"
GAMMA_BRIGHTEN = "gamma_brighten"
GLARE = "glare"
GAUSSIAN_NOISE = "gaussian_noise"
OCCLUSION = "occlusion"
FRAMING_SHIFT = "framing_shift"
# Three typical faults of a real camera (phase 20). The first three did not exist
# in simulation at all: PyBullet gives a sharp, uncompressed, undistorted image.
BLUR = "blur"
JPEG_COMPRESSION = "jpeg_compression"
# Lens distortion is two separate questions: (1) there is distortion and the
# detector does not know it, meaning calibration was not done or went bad;
# (2) there is distortion and the calibration knows it, meaning normal
# operation. The image is the same in both; the difference is in the intrinsics
# given to the detector (app/measure_robustness.py).
LENS_DISTORTION = "lens_distortion"
LENS_DISTORTION_CALIBRATED = "lens_distortion_calibrated"

# The ones applied in image space. Framing shift is not here and must not be:
# it moves the part in the world, not the pixels (see the note below).
IMAGE_DEGRADATIONS = (
    BRIGHTNESS_GRADIENT,
    GAMMA_DARKEN,
    GAMMA_BRIGHTEN,
    GLARE,
    GAUSSIAN_NOISE,
    OCCLUSION,
    BLUR,
    JPEG_COMPRESSION,
    LENS_DISTORTION,
    LENS_DISTORTION_CALIBRATED,
)


def apply(
    image: np.ndarray, name: str, severity: float, intrinsics_of=None
) -> np.ndarray:
    """Applies a degradation to the frame and returns a new array.

    intrinsics_of is used only for lens distortion: distortion is defined relative
    to the focal length of the camera.

    Not modifying the input in place is deliberate: the same frame is tried at
    several severities, and if degradations accumulated the sweep would lose its
    meaning.
    """
    if name == BRIGHTNESS_GRADIENT:
        return brightness_gradient(image, severity)
    if name in (GAMMA_DARKEN, GAMMA_BRIGHTEN):
        return gamma(image, severity)
    if name == GLARE:
        return glare(image, severity)
    if name == GAUSSIAN_NOISE:
        return gaussian_noise(image, severity)
    if name == OCCLUSION:
        return occlusion(image, severity)
    if name == BLUR:
        return blur(image, severity)
    if name == JPEG_COMPRESSION:
        return jpeg_compression(image, severity)
    if name in (LENS_DISTORTION, LENS_DISTORTION_CALIBRATED):
        return lens_distortion(image, severity, intrinsics_of)
    raise ValueError(f"unknown degradation: {name}")


def brightness_gradient(image: np.ndarray, severity: float) -> np.ndarray:
    """One sided lighting: a frame darkening linearly from left to right.

    severity: how much brightness is lost, as a ratio, at the darkest edge
              (0.0 = no change, 0.6 = right edge 60% darker).

    There is no defence against this today, for a measurable reason: the detector
    takes the surface brightness of the whole mask as a single number (75th
    percentile, `_surface_brightness`). If the dark end of the plate falls below
    that one threshold it becomes one "blob", while a real hole at the bright end
    stays above the threshold and is lost.
    """
    height, width = image.shape[:2]
    ramp = 1.0 - severity * (np.arange(width, dtype=np.float32) / max(width - 1, 1))
    factor = np.repeat(ramp[np.newaxis, :], height, axis=0)
    if image.ndim == 3:
        factor = factor[:, :, np.newaxis]
    return np.clip(image.astype(np.float32) * factor, 0, 255).astype(np.uint8)


def gamma(image: np.ndarray, severity: float) -> np.ndarray:
    """Change of ambient light. severity = gamma exponent (1.0 = no change).

    >1 darkens the frame, <1 brightens it. Because the detector's thresholds are
    ratios (blob_threshold_ratio, empty_brightness_ratio), it was expected to
    withstand this.

    Measurement refuted the expectation and the result is asymmetric (§3 robustness
    table): darkening does not break up to 4.0, brightening breaks at 0.6. After
    PR 2 the symptom changed: holes no longer disappear, false blobs appear in
    saturation (2026-09-22). Since "we turned the light up a bit" is the most likely
    intervention in a real cell, the direction that breaks is the expensive one.
    """
    if severity <= 0.0:
        raise ValueError("gamma must be greater than zero")
    scaled_image = image.astype(np.float32) / 255.0
    return np.clip((scaled_image ** severity) * 255.0, 0, 255).astype(np.uint8)


def glare(image: np.ndarray, severity: float) -> np.ndarray:
    """Bright spot reflected from a metal surface (specular).

    severity: brightness added at the peak (grey levels).

    It is placed at the frame centre because that is where the plate sits; at the
    edge the measurement would hit nothing in most rounds. The radius is one sixth
    of the image height, a few times the hole diameter: large enough to swallow a
    hole but not the plate.
    """
    height, width = image.shape[:2]
    radius = height / 6.0
    ys, xs = np.mgrid[0:height, 0:width]
    distance_sq = (xs - width / 2.0) ** 2 + (ys - height / 2.0) ** 2
    blob = severity * np.exp(-distance_sq / (2.0 * radius * radius))
    blob = blob.astype(np.float32)
    if image.ndim == 3:
        blob = blob[:, :, np.newaxis]
    return np.clip(image.astype(np.float32) + blob, 0, 255).astype(np.uint8)


def gaussian_noise(image: np.ndarray, severity: float, seed: int = 0) -> np.ndarray:
    """Sensor noise. severity = standard deviation (grey levels).

    The seed is fixed: the same severity should produce the same noise so that the
    sweep is repeatable. A random seed moves the breaking point from run to run and
    the numbers cannot be compared.

    The detector has no preprocessing at all; searching for `GaussianBlur` or
    `morphologyEx` returns nothing. The only defence against noise is the area and
    solidity filters.
    """
    generator = np.random.default_rng(seed)
    noise = generator.normal(0.0, severity, size=image.shape).astype(np.float32)
    return np.clip(image.astype(np.float32) + noise, 0, 255).astype(np.uint8)


def occlusion(image: np.ndarray, severity: float) -> np.ndarray:
    """Shadow of the arm or an object passing above: a dark rectangle.

    severity: a square cover whose side is this ratio of the short side of the frame
              (0.0 = none, 0.5 = half the short side).

    It sits slightly left of centre: at the exact centre it would cover every hole
    of a symmetric plate equally and "which hole was lost" would be meaningless.
    """
    if severity <= 0.0:
        return image.copy()
    height, width = image.shape[:2]
    edge = int(round(min(height, width) * severity))
    if edge <= 0:
        return image.copy()
    center_x = int(width * 0.40)
    center_y = height // 2
    left_side = max(0, center_x - edge // 2)
    upper = max(0, center_y - edge // 2)
    distorted = image.copy()
    distorted[upper : upper + edge, left_side : left_side + edge] = 0
    return distorted


def blur(image: np.ndarray, severity: float) -> np.ndarray:
    """Focus drift or motion softening. severity = sigma of the Gaussian kernel (pixels).

    0 = no change. It softens hole edges; since the blob threshold rests on edge
    pixels, the measured diameter and centre can move.
    """
    if severity <= 0.0:
        return image.copy()
    return cv2.GaussianBlur(image, (0, 0), float(severity))


def jpeg_compression(image: np.ndarray, severity: float) -> np.ndarray:
    """JPEG compression of the phone. severity = quality loss (0-95); quality = 100 - severity.

    0 = no change (JPEG is not applied at all). At high loss 8x8 block artefacts and
    ringing around edges appear.
    """
    if severity <= 0.0:
        return image.copy()
    quality = int(round(100.0 - min(severity, 95.0)))
    ok, encoded = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, quality])
    if not ok:
        raise ValueError("jpeg encoding failed")
    return cv2.imdecode(encoded, cv2.IMREAD_UNCHANGED)


def lens_distortion(image: np.ndarray, severity: float, intrinsics_of=None) -> np.ndarray:
    """Barrel type radial distortion. severity = -k1 (k1 is negative in the OpenCV model).

    0 = no change. Typical values for phone cameras are 0.05-0.3. For every output
    pixel the ideal image is sampled at the undistorted coordinate
    (cv2.undistortPoints), so the result is exactly consistent with the OpenCV
    projection model: given the same k1, the detector undoes the distortion fully.
    """
    if severity == 0.0:
        return image.copy()
    height, width = image.shape[:2]
    if intrinsics_of is not None:
        matrix = intrinsics_of.matrix()
    else:
        focal = float(width)
        matrix = np.array(
            [[focal, 0.0, width / 2.0], [0.0, focal, height / 2.0], [0.0, 0.0, 1.0]]
        )
    coefficients = np.array([-float(severity), 0.0, 0.0, 0.0, 0.0])
    xs, ys = np.meshgrid(np.arange(width), np.arange(height))
    distorted = np.stack([xs, ys], axis=-1).reshape(-1, 1, 2).astype(np.float64)
    ideal = cv2.undistortPoints(distorted, matrix, coefficients, P=matrix)
    remap_table = ideal.reshape(height, width, 2).astype(np.float32)
    return cv2.remap(
        image, remap_table[..., 0], remap_table[..., 1], cv2.INTER_LINEAR,
        # With barrel distortion the corners look at content outside the frame.
        # Filling with black (first attempt) made a dark blob in the corner that
        # the detector took for a hole; on a real camera that corner is content
        # the sensor sees, not black. Extending the edge pixel is more honest.
        borderMode=cv2.BORDER_REPLICATE,
    )
