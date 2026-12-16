
import cv2
import numpy as np


def estimate_stereo_pose(
    points_3d,
    image_points,
    camera_matrix,
    reprojection_error=2.0
):
    """
    Estimate camera-to-camera motion using 3D-2D correspondences.

    points_3d: 3D points in previous camera coordinates
    image_points: corresponding 2D points in current image
    camera_matrix: calibrated camera matrix

    Returns:
        success, R, t, inliers, reprojection_errors
    """

    points_3d = np.asarray(
        points_3d, dtype=np.float32
    ).reshape(-1, 3)

    image_points = np.asarray(
        image_points, dtype=np.float32
    ).reshape(-1, 2)

    if len(points_3d) < 6:
        raise ValueError("At least 6 correspondences are required")

    success, rvec, tvec, inliers = cv2.solvePnPRansac(
        points_3d,
        image_points,
        camera_matrix,
        None,
        iterationsCount=2000,
        reprojectionError=reprojection_error,
        confidence=0.999,
        flags=cv2.SOLVEPNP_ITERATIVE
    )

    if not success or inliers is None or len(inliers) < 6:
        return False, None, None, inliers, None

    # Refine using only RANSAC inliers
    inlier_indices = inliers.ravel()

    rvec, tvec = cv2.solvePnPRefineLM(
        points_3d[inlier_indices],
        image_points[inlier_indices],
        camera_matrix,
        None,
        rvec,
        tvec
    )

    R, _ = cv2.Rodrigues(rvec)

    # Reproject inlier 3D points into the current image
    projected, _ = cv2.projectPoints(
        points_3d[inlier_indices],
        rvec,
        tvec,
        camera_matrix,
        None
    )

    projected = projected.reshape(-1, 2)

    errors = np.linalg.norm(
        projected - image_points[inlier_indices],
        axis=1
    )

    return True, R, tvec, inliers, errors
