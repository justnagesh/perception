import cv2
import numpy as np


def make_pose(R: np.ndarray, t: np.ndarray) -> np.ndarray:
    """Build a 4x4 homogeneous transform from rotation and translation."""
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = np.asarray(t).ravel()
    return T


def estimate_relative_pose(
    pts1: np.ndarray, pts2: np.ndarray, K: np.ndarray
) -> tuple[np.ndarray, np.ndarray, np.ndarray] | None:
    """Estimate the motion from view 1 to view 2 from matched pixel points.

    Returns (R, t, inlier_mask) such that X2 = R @ X1 + t for a 3D point
    expressed in each camera's frame. ``t`` has unit norm because monocular
    scale is unobservable. Returns None when there are too few inliers.
    """
    if len(pts1) < 8:
        return None
    E, mask = cv2.findEssentialMat(
        pts1, pts2, K, method=cv2.RANSAC, prob=0.999, threshold=1.0
    )
    if E is None or E.shape != (3, 3):
        return None
    n_inliers, R, t, mask = cv2.recoverPose(E, pts1, pts2, K, mask=mask)
    if n_inliers < 8:
        return None
    return R, t.ravel(), mask.ravel().astype(bool)


def triangulate(
    pts1: np.ndarray, pts2: np.ndarray, K: np.ndarray, R: np.ndarray, t: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    """Triangulate points into view 1's frame.

    Returns (points, keep): the points in front of both views, and the boolean
    mask over the inputs that selects them.
    """
    P1 = K @ np.hstack([np.eye(3), np.zeros((3, 1))])
    P2 = K @ np.hstack([R, t.reshape(3, 1)])
    X_h = cv2.triangulatePoints(P1, P2, pts1.T, pts2.T)
    X = (X_h[:3] / X_h[3]).T

    depth1 = X[:, 2]
    depth2 = (X @ R.T + t)[:, 2]
    keep = (depth1 > 0) & (depth2 > 0)
    return X[keep], keep


def is_pure_rotation(
    pts1: np.ndarray,
    pts2: np.ndarray,
    K: np.ndarray,
    min_inlier_ratio: float = 0.8,
    max_orthogonality_error: float = 0.02,
) -> bool:
    """True when the matches are explained by a rotation alone (no baseline).

    Pure rotation maps pixels by the homography H = K R K^-1, so K^-1 H K is
    (up to scale) orthonormal. A planar scene seen with real translation also
    fits a homography, but K^-1 H K = R + t n^T / d is then not orthonormal.
    The essential matrix is degenerate in the rotation case, so check first.
    """
    H, mask = cv2.findHomography(pts1, pts2, cv2.RANSAC, 2.0)
    if H is None or mask.mean() < min_inlier_ratio:
        return False
    A = np.linalg.inv(K) @ H @ K
    A /= np.cbrt(np.linalg.det(A))
    return np.linalg.norm(A @ A.T - np.eye(3)) < max_orthogonality_error
