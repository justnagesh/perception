from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class Features:
    keypoints: np.ndarray  # Nx2 pixel coordinates
    descriptors: np.ndarray | None  # NxD binary descriptors


class FeatureExtractor:
    """Detects ORB features and matches them between frames."""

    def __init__(self, n_features: int = 2000, ratio: float = 0.75):
        self.orb = cv2.ORB_create(nfeatures=n_features)
        self.matcher = cv2.BFMatcher(cv2.NORM_HAMMING)
        self.ratio = ratio

    def extract(self, image: np.ndarray) -> Features:
        if image.ndim == 3:
            image = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        kps, desc = self.orb.detectAndCompute(image, None)
        pts = np.array([kp.pt for kp in kps], dtype=np.float64).reshape(-1, 2)
        return Features(pts, desc)

    def match(self, a: Features, b: Features) -> tuple[np.ndarray, np.ndarray]:
        """Return index arrays (idx_a, idx_b) of matched keypoints using Lowe's ratio test."""
        empty = np.empty(0, dtype=int)
        if a.descriptors is None or b.descriptors is None:
            return empty, empty
        if len(a.descriptors) < 2 or len(b.descriptors) < 2:
            return empty, empty

        good = []
        for pair in self.matcher.knnMatch(a.descriptors, b.descriptors, k=2):
            if len(pair) == 2 and pair[0].distance < self.ratio * pair[1].distance:
                good.append(pair[0])
        if not good:
            return empty, empty

        idx_a = np.array([m.queryIdx for m in good])
        idx_b = np.array([m.trainIdx for m in good])
        return idx_a, idx_b
