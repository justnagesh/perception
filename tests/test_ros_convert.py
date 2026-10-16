import cv2
import numpy as np
import pytest

from slam.ros_convert import camera_from_k, image_to_gray, rotation_to_quaternion


def rgb_image(h=4, w=5, seed=0):
    return np.random.default_rng(seed).integers(0, 256, (h, w, 3), dtype=np.uint8)


@pytest.mark.parametrize(
    "encoding, convert",
    [
        ("rgb8", lambda rgb: rgb),
        ("bgr8", lambda rgb: rgb[:, :, ::-1]),
        ("rgba8", lambda rgb: np.dstack([rgb, np.full(rgb.shape[:2], 255, np.uint8)])),
        ("bgra8", lambda rgb: np.dstack([rgb[:, :, ::-1], np.zeros(rgb.shape[:2], np.uint8)])),
    ],
)
def test_color_image_to_gray_matches_opencv(encoding, convert):
    rgb = rgb_image()
    pixels = convert(rgb)
    h, w, c = pixels.shape

    gray = image_to_gray(h, w, encoding, w * c, pixels.tobytes())

    expected = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
    assert gray.shape == (h, w)
    assert np.abs(gray.astype(int) - expected).max() <= 1


def test_mono_image_with_row_padding():
    h, w, step = 3, 5, 8
    padded = np.arange(h * step, dtype=np.uint8).reshape(h, step)

    gray = image_to_gray(h, w, "mono8", step, padded.tobytes())

    assert np.array_equal(gray, padded[:, :w])


def test_unsupported_encoding_raises():
    with pytest.raises(ValueError):
        image_to_gray(1, 1, "16UC1", 2, b"\x00\x00")


def test_camera_from_k():
    cam = camera_from_k([554.3, 0, 320.5, 0, 554.3, 240.5, 0, 0, 1])
    assert (cam.fx, cam.fy, cam.cx, cam.cy) == (554.3, 554.3, 320.5, 240.5)


@pytest.mark.parametrize("seed", range(20))
def test_rotation_to_quaternion_round_trip(seed):
    rvec = np.random.default_rng(seed).uniform(-np.pi, np.pi, 3)
    R, _ = cv2.Rodrigues(rvec)

    x, y, z, w = rotation_to_quaternion(R)

    R_back = np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )
    assert np.allclose(R_back, R, atol=1e-9)
