"""Conversions between ROS message fields and the SLAM pipeline's types.

Kept free of ROS imports so it can be unit tested without a ROS install.
"""

import numpy as np

from slam.camera import Camera

# encoding -> (channels, OpenCV-style channel order)
_ENCODINGS = {
    "mono8": (1, None),
    "8UC1": (1, None),
    "rgb8": (3, "rgb"),
    "bgr8": (3, "bgr"),
    "rgba8": (4, "rgb"),
    "bgra8": (4, "bgr"),
}

# ITU-R BT.601 luma weights, matching cv2.COLOR_*2GRAY
_LUMA_RGB = np.array([0.299, 0.587, 0.114])


def image_to_gray(height: int, width: int, encoding: str, step: int, data) -> np.ndarray:
    """Convert raw sensor_msgs/Image fields to an HxW uint8 grayscale array."""
    if encoding not in _ENCODINGS:
        raise ValueError(f"Unsupported image encoding: {encoding}")
    channels, order = _ENCODINGS[encoding]

    buf = np.frombuffer(bytes(data), dtype=np.uint8).reshape(height, step)
    pixels = buf[:, : width * channels].reshape(height, width, channels)
    if channels == 1:
        return pixels[:, :, 0].copy()

    rgb = pixels[:, :, :3] if order == "rgb" else pixels[:, :, 2::-1]
    return np.clip(rgb @ _LUMA_RGB + 0.5, 0, 255).astype(np.uint8)


def camera_from_k(k) -> Camera:
    """Build a Camera from the row-major 3x3 K of sensor_msgs/CameraInfo."""
    k = np.asarray(k, dtype=np.float64).reshape(3, 3)
    return Camera(fx=k[0, 0], fy=k[1, 1], cx=k[0, 2], cy=k[1, 2])


def rotation_to_quaternion(R: np.ndarray) -> np.ndarray:
    """Convert a 3x3 rotation matrix to a unit quaternion (x, y, z, w)."""
    m = R
    trace = np.trace(m)
    if trace > 0:
        s = 2.0 * np.sqrt(trace + 1.0)
        q = [(m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s, 0.25 * s]
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = 2.0 * np.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2])
        q = [0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s, (m[2, 1] - m[1, 2]) / s]
    elif m[1, 1] > m[2, 2]:
        s = 2.0 * np.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2])
        q = [(m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s, (m[0, 2] - m[2, 0]) / s]
    else:
        s = 2.0 * np.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1])
        q = [(m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s, (m[1, 0] - m[0, 1]) / s]
    q = np.array(q)
    return q / np.linalg.norm(q)
