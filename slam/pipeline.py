import numpy as np

from slam.camera import Camera
from slam.features import FeatureExtractor
from slam.geometry import estimate_relative_pose, make_pose, triangulate
from slam.mapping import Keyframe, Map


class SlamPipeline:
    """Monocular SLAM workflow: track -> estimate pose -> select keyframe -> map.

    Each incoming frame is matched against the latest keyframe. When the
    median feature displacement exceeds ``min_parallax`` pixels, the relative
    pose is estimated, the frame becomes a new keyframe and matched points
    are triangulated into the map. Translation per keyframe is unit length,
    so the trajectory is only correct up to scale.
    """

    def __init__(
        self,
        camera: Camera,
        extractor: FeatureExtractor | None = None,
        min_parallax: float = 15.0,
        min_matches: int = 50,
    ):
        self.camera = camera
        self.extractor = extractor or FeatureExtractor()
        self.min_parallax = min_parallax
        self.min_matches = min_matches
        self.map = Map()
        self.trajectory: list[np.ndarray] = []  # camera-to-world pose per frame
        self._frame_index = 0

    @property
    def current_pose(self) -> np.ndarray:
        return self.map.keyframes[-1].pose if self.map.keyframes else np.eye(4)

    def process(self, image: np.ndarray) -> np.ndarray:
        """Process one frame and return its estimated camera-to-world pose."""
        features = self.extractor.extract(image)
        index = self._frame_index
        self._frame_index += 1

        if not self.map.keyframes:
            self.map.add_keyframe(Keyframe(index, np.eye(4), features))
            self.trajectory.append(np.eye(4))
            return np.eye(4)

        last_kf = self.map.keyframes[-1]
        pose = self._track(last_kf, features, index)
        self.trajectory.append(pose)
        return pose

    def _track(self, last_kf: Keyframe, features, index: int) -> np.ndarray:
        pts_kf, pts_cur = self.extractor.match(last_kf.features, features)
        if len(pts_kf) < self.min_matches:
            return last_kf.pose

        parallax = np.median(np.linalg.norm(pts_cur - pts_kf, axis=1))
        if parallax < self.min_parallax:
            return last_kf.pose

        K = self.camera.K
        result = estimate_relative_pose(pts_kf, pts_cur, K)
        if result is None:
            return last_kf.pose
        R, t, inliers = result

        # recoverPose gives the keyframe->current transform; invert it to get
        # the current camera's pose relative to the keyframe.
        T_cur_kf = make_pose(R, t)
        pose = last_kf.pose @ np.linalg.inv(T_cur_kf)

        points_kf = triangulate(pts_kf[inliers], pts_cur[inliers], K, R, t)
        points_world = (last_kf.pose[:3, :3] @ points_kf.T).T + last_kf.pose[:3, 3]

        self.map.add_keyframe(Keyframe(index, pose, features))
        self.map.add_points(points_world)
        return pose

    def save_trajectory(self, path: str) -> None:
        """Write one line per frame: index tx ty tz (camera position in world)."""
        with open(path, "w") as f:
            for i, T in enumerate(self.trajectory):
                tx, ty, tz = T[:3, 3]
                f.write(f"{i} {tx:.6f} {ty:.6f} {tz:.6f}\n")
