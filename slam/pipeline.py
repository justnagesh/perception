import logging

import numpy as np

from slam.camera import Camera
from slam.features import FeatureExtractor
from slam.geometry import (
    estimate_relative_pose,
    is_pure_rotation,
    make_pose,
    triangulate,
)
from slam.mapping import Keyframe, Map

log = logging.getLogger(__name__)


class SlamPipeline:
    """Monocular SLAM workflow: track -> estimate pose -> select keyframe -> map.

    Each incoming frame is matched against the latest keyframe. When the
    median feature displacement exceeds ``min_parallax`` pixels, the relative
    pose is estimated, the frame becomes a new keyframe and matched points
    are triangulated into the map.

    The first keyframe step defines the map's scale (unit length). Later steps
    are rescaled so that points seen by both pairs keep the same depth, so the
    whole trajectory and map share one scale (still unknown in metres).
    """

    def __init__(
        self,
        camera: Camera,
        extractor: FeatureExtractor | None = None,
        min_parallax: float = 15.0,
        min_matches: int = 50,
        min_scale_points: int = 10,
    ):
        self.camera = camera
        self.extractor = extractor or FeatureExtractor()
        self.min_parallax = min_parallax
        self.min_matches = min_matches
        self.min_scale_points = min_scale_points
        self.map = Map()
        self.trajectory: list[np.ndarray] = []  # camera-to-world pose per frame
        self._frame_index = 0
        self._last_scale = 1.0
        self.lost_frames = 0  # consecutive frames with too few matches

    @property
    def current_pose(self) -> np.ndarray:
        return self.map.keyframes[-1].pose if self.map.keyframes else np.eye(4)

    def process(self, image: np.ndarray) -> np.ndarray:
        """Process one frame and return its estimated camera-to-world pose."""
        features = self.extractor.extract(image)
        index = self._frame_index
        self._frame_index += 1

        if not self.map.keyframes:
            self.map.add_keyframe(Keyframe(index, np.eye(4), features, _no_depths(features)))
            self.trajectory.append(np.eye(4))
            return np.eye(4)

        last_kf = self.map.keyframes[-1]
        pose = self._track(last_kf, features, index)
        self.trajectory.append(pose)
        return pose

    def _track(self, last_kf: Keyframe, features, index: int) -> np.ndarray:
        idx_kf, idx_cur = self.extractor.match(last_kf.features, features)
        if len(idx_kf) < self.min_matches:
            if self.lost_frames == 0:
                log.warning("Tracking lost at frame %d: %d matches", index, len(idx_kf))
            self.lost_frames += 1
            return last_kf.pose
        if self.lost_frames:
            log.info("Tracking recovered at frame %d after %d frames", index, self.lost_frames)
            self.lost_frames = 0

        pts_kf = last_kf.features.keypoints[idx_kf]
        pts_cur = features.keypoints[idx_cur]
        parallax = np.median(np.linalg.norm(pts_cur - pts_kf, axis=1))
        if parallax < self.min_parallax:
            return last_kf.pose

        K = self.camera.K
        # Mostly-rotational motion: no baseline to triangulate from, and the
        # essential matrix (hence R, t) is degenerate.
        if is_pure_rotation(pts_kf, pts_cur, K):
            return last_kf.pose

        result = estimate_relative_pose(pts_kf, pts_cur, K)
        if result is None:
            return last_kf.pose
        R, t, inliers = result
        idx_kf, idx_cur = idx_kf[inliers], idx_cur[inliers]
        pts_kf, pts_cur = pts_kf[inliers], pts_cur[inliers]

        points_kf, keep = triangulate(pts_kf, pts_cur, K, R, t)
        idx_kf, idx_cur = idx_kf[keep], idx_cur[keep]
        scale = self._estimate_scale(last_kf.depths[idx_kf], points_kf[:, 2])
        points_kf *= scale
        t = t * scale

        # recoverPose gives the keyframe->current transform; invert it to get
        # the current camera's pose relative to the keyframe.
        T_cur_kf = make_pose(R, t)
        pose = last_kf.pose @ np.linalg.inv(T_cur_kf)
        points_world = (last_kf.pose[:3, :3] @ points_kf.T).T + last_kf.pose[:3, 3]

        depths = _no_depths(features)
        depths[idx_cur] = (points_kf @ R.T + t)[:, 2]
        self.map.add_keyframe(Keyframe(index, pose, features, depths))
        self.map.add_points(points_world)
        return pose

    def _estimate_scale(self, prev_depths: np.ndarray, unit_depths: np.ndarray) -> float:
        """Scale for a unit-baseline pair, from depths of points the last pair also saw."""
        shared = np.isfinite(prev_depths)
        if shared.sum() >= self.min_scale_points:
            self._last_scale = float(np.median(prev_depths[shared] / unit_depths[shared]))
        elif len(self.map.keyframes) > 1:
            log.warning("Too few shared points for scale; reusing the last step's scale")
        return self._last_scale

    def save_trajectory(self, path: str) -> None:
        """Write one line per frame: index tx ty tz (camera position in world)."""
        with open(path, "w") as f:
            for i, T in enumerate(self.trajectory):
                tx, ty, tz = T[:3, 3]
                f.write(f"{i} {tx:.6f} {ty:.6f} {tz:.6f}\n")


def _no_depths(features) -> np.ndarray:
    return np.full(len(features.keypoints), np.nan)
