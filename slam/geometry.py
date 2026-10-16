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
) -> np.ndarray:
    """Triangulate points into view 1's frame, keeping those in front of both views."""
    P1 = K @ np.hstack([np.eye(3), np.zeros((3, 1))])
    P2 = K @ np.hstack([R, t.reshape(3, 1)])
    X_h = cv2.triangulatePoints(P1, P2, pts1.T, pts2.T)
    X = (X_h[:3] / X_h[3]).T

    depth1 = X[:, 2]
    depth2 = (X @ R.T + t)[:, 2]
    return X[(depth1 > 0) & (depth2 > 0)]
