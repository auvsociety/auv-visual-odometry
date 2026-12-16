
from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class PoseEstimate:
    success: bool
    rotation: np.ndarray = None
    translation: np.ndarray = None
    rotation_vector: np.ndarray = None
    inlier_indices: np.ndarray = None
    camera_position: np.ndarray = None
    reprojection_rmse: float = None


class RGBDPoseEstimator:

    def __init__(
        self,
        reprojection_error=2.0,
        confidence=0.999,
        iterations=1000,
        min_inliers=10
    ):
        self.reprojection_error = reprojection_error
        self.confidence = confidence
        self.iterations = iterations
        self.min_inliers = min_inliers

    def estimate(
        self,
        points_3d,
        image_points,
        camera_matrix,
        distortion_coefficients=None
    ):
        """
        Estimate the transformation from the previous camera
        coordinate frame to the current camera coordinate frame.

        P_current = R @ P_previous + t

        camera_position = -R.T @ t

        points_3d: Nx3 previous-frame 3D points, metres.
        image_points: Nx2 corresponding current-frame pixels.
        camera_matrix: 3x3 camera intrinsic matrix.

        Returns:
            PoseEstimate
        """

        points_3d = np.asarray(
            points_3d, dtype=np.float32
        ).reshape(-1, 3)

        image_points = np.asarray(
            image_points, dtype=np.float32
        ).reshape(-1, 2)

        camera_matrix = np.asarray(
            camera_matrix, dtype=np.float64
        )

        if len(points_3d) != len(image_points):
            raise ValueError(
                '3D and 2D correspondence counts must match'
            )

        if camera_matrix.shape != (3, 3):
            raise ValueError('Camera matrix must be 3x3')

        if not np.all(np.isfinite(points_3d)):
            raise ValueError('3D points contain invalid values')

        if not np.all(np.isfinite(image_points)):
            raise ValueError('2D points contain invalid values')

        if len(points_3d) < 4:
            return PoseEstimate(success=False)

        if distortion_coefficients is None:
            distortion_coefficients = np.zeros(
                (5, 1), dtype=np.float64
            )

        else:
            distortion_coefficients = np.asarray(
                distortion_coefficients,
                dtype=np.float64
            )

        success, rvec, tvec, inliers = cv2.solvePnPRansac(
            objectPoints=points_3d,
            imagePoints=image_points,
            cameraMatrix=camera_matrix,
            distCoeffs=distortion_coefficients,
            iterationsCount=self.iterations,
            reprojectionError=self.reprojection_error,
            confidence=self.confidence,
            flags=cv2.SOLVEPNP_EPNP
        )

        if not success or inliers is None:
            return PoseEstimate(success=False)

        inlier_indices = inliers.reshape(-1)

        if len(inlier_indices) < self.min_inliers:
            return PoseEstimate(success=False)

        inlier_3d = points_3d[inlier_indices]
        inlier_2d = image_points[inlier_indices]

        # Refine the pose using RANSAC inliers.
        if hasattr(cv2, 'solvePnPRefineLM'):
            try:
                rvec, tvec = cv2.solvePnPRefineLM(
                    inlier_3d,
                    inlier_2d,
                    camera_matrix,
                    distortion_coefficients,
                    rvec,
                    tvec
                )
            except cv2.error:
                pass

        rotation, _ = cv2.Rodrigues(rvec)

        # Camera centre expressed in the previous camera frame.
        camera_position = -rotation.T @ tvec.reshape(3, 1)

        # Calculate reprojection RMSE using refined pose.
        projected_points, _ = cv2.projectPoints(
            inlier_3d,
            rvec,
            tvec,
            camera_matrix,
            distortion_coefficients
        )

        residuals = (
            projected_points.reshape(-1, 2) - inlier_2d
        )

        reprojection_rmse = float(
            np.sqrt(np.mean(np.sum(residuals ** 2, axis=1)))
        )

        return PoseEstimate(
            success=True,
            rotation=rotation,
            translation=tvec.reshape(3),
            rotation_vector=rvec.reshape(3),
            inlier_indices=inlier_indices,
            camera_position=camera_position.reshape(3),
            reprojection_rmse=reprojection_rmse
        )
