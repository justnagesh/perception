from dataclasses import dataclass, field

import numpy as np

from slam.features import Features


@dataclass
class Keyframe:
    index: int
    pose: np.ndarray  # 4x4 camera-to-world transform
    features: Features
    # Per-keypoint depth in this keyframe's camera frame at map scale; NaN
    # where the keypoint was not triangulated. Used to keep scale consistent.
    depths: np.ndarray | None = None


@dataclass
class Map:
    keyframes: list[Keyframe] = field(default_factory=list)
    points: list[np.ndarray] = field(default_factory=list)  # Nx3 world points per batch

    def add_keyframe(self, keyframe: Keyframe) -> None:
        self.keyframes.append(keyframe)

    def add_points(self, points_world: np.ndarray) -> None:
        if len(points_world):
            self.points.append(points_world)

    def all_points(self) -> np.ndarray:
        if not self.points:
            return np.empty((0, 3))
        return np.vstack(self.points)
