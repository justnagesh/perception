import cv2
import numpy as np

from slam import Camera, SlamPipeline
from slam.features import Features
from slam.geometry import estimate_relative_pose, make_pose, triangulate

CAMERA = Camera(fx=500.0, fy=500.0, cx=320.0, cy=240.0)


def random_points(n=300, seed=0):
    rng = np.random.default_rng(seed)
    return np.column_stack(
        [rng.uniform(-5, 5, n), rng.uniform(-3, 3, n), rng.uniform(8, 20, n)]
    )


def to_camera(points_world, T_wc):
    T_cw = np.linalg.inv(T_wc)
    return points_world @ T_cw[:3, :3].T + T_cw[:3, 3]


def rotation_y(deg):
    R, _ = cv2.Rodrigues(np.array([0.0, np.deg2rad(deg), 0.0]))
    return R


def test_relative_pose_recovers_motion():
    X1 = random_points()
    R_true = rotation_y(5)
    t_true = np.array([1.0, 0.0, 0.2])
    X2 = X1 @ R_true.T + t_true

    R, t, inliers = estimate_relative_pose(CAMERA.project(X1), CAMERA.project(X2), CAMERA.K)

    assert inliers.sum() > 250
    assert np.allclose(R, R_true, atol=1e-3)
    assert np.allclose(t, t_true / np.linalg.norm(t_true), atol=1e-3)


def test_triangulate_recovers_points_up_to_scale():
    X1 = random_points()
    R = rotation_y(3)
    t = np.array([1.0, 0.0, 0.0])
    X2 = X1 @ R.T + t

    points = triangulate(CAMERA.project(X1), CAMERA.project(X2), CAMERA.K, R, t)

    assert len(points) == len(X1)
    assert np.allclose(points, X1, atol=1e-6)


class ProjectedPointExtractor:
    """Test double: a 'frame' is already an Nx2 array of points with known ids."""

    def extract(self, frame):
        return Features(frame, None)

    def match(self, a, b):
        return a.keypoints, b.keypoints


def test_pipeline_tracks_camera_moving_along_x():
    world = random_points()
    pipeline = SlamPipeline(CAMERA, ProjectedPointExtractor(), min_parallax=5.0)

    for x in np.linspace(0, 4, 9):
        T_wc = make_pose(np.eye(3), [x, 0.0, 0.0])
        pipeline.process(CAMERA.project(to_camera(world, T_wc)))

    positions = np.array([T[:3, 3] for T in pipeline.trajectory])
    assert len(positions) == 9
    assert len(pipeline.map.keyframes) > 2
    # Monocular: unit-length steps along +x, no drift in y/z.
    assert np.all(np.diff(positions[:, 0]) >= 0)
    assert positions[-1, 0] > 1.0
    assert np.allclose(positions[:, 1:], 0.0, atol=1e-3)
    assert len(pipeline.map.all_points()) > 0


def test_pipeline_runs_on_real_images(tmp_path):
    rng = np.random.default_rng(1)
    base = cv2.GaussianBlur(rng.integers(0, 255, (480, 700), dtype=np.uint8), (3, 3), 0)
    pipeline = SlamPipeline(CAMERA)

    for shift in range(0, 60, 10):
        pipeline.process(base[:, shift : shift + 640])

    assert len(pipeline.trajectory) == 6
    out = tmp_path / "trajectory.txt"
    pipeline.save_trajectory(str(out))
    assert len(out.read_text().splitlines()) == 6
