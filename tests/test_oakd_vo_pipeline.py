import unittest

import cv2
import numpy as np
from sensor_msgs.msg import CameraInfo

from oakd_vo.calibration import CameraIntrinsics
from oakd_vo.depth_processor import (
    depth_to_disparity,
    depth_to_meters,
    sample_depth,
)
from oakd_vo.feature_tracker import ORBFeatureTracker
from oakd_vo.pose_estimator import RGBDPoseEstimator
from oakd_vo.rgbd_correspondences import generate_rgbd_correspondences
from oakd_vo.trajectory import PoseAccumulator


def make_camera_info(width=640, height=480, fx=500.0, fy=500.0, cx=320.0, cy=240.0):
    msg = CameraInfo()
    msg.width = width
    msg.height = height
    msg.k = [
        fx, 0.0, cx,
        0.0, fy, cy,
        0.0, 0.0, 1.0,
    ]
    return msg


class TestOAKDVOPipeline(unittest.TestCase):

    def test_calibration_and_invalid_inputs(self):
        info = make_camera_info()
        intrinsics = CameraIntrinsics.from_camera_info(info)
        self.assertEqual((intrinsics.width, intrinsics.height), (640, 480))
        x, y, z = intrinsics.backproject(420.0, 290.0, 2.0)
        np.testing.assert_allclose([x, y, z], [0.4, 0.2, 2.0], atol=1e-9)

        with self.assertRaises(ValueError):
            CameraIntrinsics.from_camera_info(make_camera_info(width=0))
        with self.assertRaises(ValueError):
            CameraIntrinsics.from_camera_info(make_camera_info(fx=0.0))
        with self.assertRaises(ValueError):
            intrinsics.backproject(320.0, 240.0, 0.0)

    def test_depth_processor_encodings_and_invalid_values(self):
        depth_16u = np.array([[0, 2000, 5000]], dtype=np.uint16)
        converted_16u = depth_to_meters(depth_16u, '16UC1')
        self.assertTrue(np.isnan(converted_16u[0, 0]))
        np.testing.assert_allclose(converted_16u[0, 1:], [2.0, 5.0], atol=1e-6)

        depth_32f = np.array([[-1.0, 0.0, np.inf, np.nan, 3.5]], dtype=np.float32)
        converted_32f = depth_to_meters(depth_32f, '32FC1')
        self.assertTrue(np.all(np.isnan(converted_32f[0, :4])))
        np.testing.assert_allclose(converted_32f[0, 4], 3.5, atol=1e-6)

        with self.assertRaises(ValueError):
            depth_to_meters(depth_16u, 'mono8')

        patch = np.array([
            [np.nan, 1.0, np.nan],
            [2.0, np.nan, 3.0],
            [np.nan, np.nan, np.nan],
        ], dtype=np.float32)
        self.assertAlmostEqual(sample_depth(patch, 1, 1, radius=1), 2.0, places=6)
        self.assertIsNone(sample_depth(patch, -1, 0, radius=1))
        self.assertAlmostEqual(depth_to_disparity(2.0, 500.0, 0.075), 18.75, places=6)
        self.assertIsNone(depth_to_disparity(0.0, 500.0, 0.075))

    def test_correspondence_filtering_and_shape_validation(self):
        intrinsics = CameraIntrinsics.from_camera_info(make_camera_info())
        depth = np.full((480, 640), np.nan, dtype=np.float32)
        depth[100, 100] = 2.0    # valid
        depth[100, 200] = 0.05   # below min_depth
        depth[100, 300] = 25.0   # above max_depth
        # (400, 100) left as NaN

        prev_pts = np.array([
            [100.0, 100.0],
            [200.0, 100.0],
            [300.0, 100.0],
            [400.0, 100.0],
        ], dtype=np.float32)
        curr_pts = prev_pts.copy()

        pts_3d, img_pts, valid_idx, depths = generate_rgbd_correspondences(
            prev_pts, curr_pts, depth, intrinsics, min_depth=0.1, max_depth=20.0
        )
        self.assertEqual(len(pts_3d), 1)
        self.assertEqual(len(img_pts), 1)
        self.assertEqual(valid_idx.tolist(), [0])
        np.testing.assert_allclose(depths, [2.0], atol=1e-6)

        with self.assertRaises(ValueError):
            generate_rgbd_correspondences(
                prev_pts, curr_pts, np.ones((100, 100), dtype=np.float32), intrinsics
            )

    def test_pose_estimator_handles_insufficient_points(self):
        estimator = RGBDPoseEstimator(min_inliers=10)
        camera_matrix = np.array([
            [500.0, 0.0, 320.0],
            [0.0, 500.0, 240.0],
            [0.0, 0.0, 1.0],
        ], dtype=np.float64)
        estimate = estimator.estimate(
            np.zeros((3, 3), dtype=np.float32),
            np.zeros((3, 2), dtype=np.float32),
            camera_matrix,
        )
        self.assertFalse(estimate.success)

    def test_pose_estimator_recovers_known_rotation_and_translation(self):
        rng = np.random.default_rng(7)
        points_3d = np.column_stack([
            rng.uniform(-1.0, 1.0, size=60),
            rng.uniform(-0.7, 0.7, size=60),
            rng.uniform(2.5, 8.0, size=60),
        ]).astype(np.float32)

        camera_matrix = np.array([
            [500.0, 0.0, 320.0],
            [0.0, 500.0, 240.0],
            [0.0, 0.0, 1.0],
        ], dtype=np.float64)
        dist = np.zeros((5, 1), dtype=np.float64)
        rvec_gt = np.array([[0.05], [-0.08], [0.03]], dtype=np.float64)
        tvec_gt = np.array([[-0.10], [0.05], [-0.20]], dtype=np.float64)
        r_gt, _ = cv2.Rodrigues(rvec_gt)
        cam_pos_gt = (-r_gt.T @ tvec_gt).reshape(3)

        projected, _ = cv2.projectPoints(points_3d, rvec_gt, tvec_gt, camera_matrix, dist)
        image_points = projected.reshape(-1, 2).astype(np.float32)

        estimator = RGBDPoseEstimator(min_inliers=20)
        estimate = estimator.estimate(points_3d, image_points, camera_matrix, dist)

        self.assertTrue(estimate.success)
        self.assertGreaterEqual(len(estimate.inlier_indices), 55)
        self.assertLess(estimate.reprojection_rmse, 0.1)
        np.testing.assert_allclose(estimate.rotation, r_gt, atol=1e-2)
        np.testing.assert_allclose(estimate.translation, tvec_gt.reshape(3), atol=1e-2)
        np.testing.assert_allclose(estimate.camera_position, cam_pos_gt, atol=1e-2)

    def test_trajectory_accumulator_convention_and_reset(self):
        acc = PoseAccumulator()
        r_z90 = np.array([
            [0.0, -1.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0],
        ], dtype=np.float64)
        pos1 = acc.update(r_z90, np.array([0.2, 0.0, 0.0]))
        np.testing.assert_allclose(pos1, [0.0, 0.2, 0.0], atol=1e-9)

        # Moving +0.5 m along the rotated local +X maps to -Y in world frame.
        pos2 = acc.update(np.eye(3), np.array([-0.5, 0.0, 0.0]))
        np.testing.assert_allclose(pos2, [0.0, -0.3, 0.0], atol=1e-9)

        acc.reset()
        np.testing.assert_allclose(acc.get_current_pose(), np.eye(4), atol=1e-9)
        self.assertEqual(acc.get_trajectory().shape, (1, 3))

    def test_synthetic_sequence_end_to_end(self):
        width, height = 640, 480
        fx = fy = 500.0
        cx, cy = 320.0, 240.0
        depth_m = 5.0
        motion_per_frame = 0.05
        num_frames = 10

        intrinsics = CameraIntrinsics.from_camera_info(
            make_camera_info(width, height, fx, fy, cx, cy)
        )
        camera_matrix = np.array([
            [fx, 0.0, cx],
            [0.0, fy, cy],
            [0.0, 0.0, 1.0],
        ], dtype=np.float64)

        rng = np.random.default_rng(42)
        texture = rng.integers(0, 256, size=(height, width + 500), dtype=np.uint8)
        for _ in range(100):
            x = int(rng.integers(0, texture.shape[1]))
            y = int(rng.integers(0, height))
            radius = int(rng.integers(3, 15))
            cv2.circle(texture, (x, y), radius, int(rng.integers(0, 256)), 2)

        tracker = ORBFeatureTracker()
        estimator = RGBDPoseEstimator(min_inliers=10)
        accumulator = PoseAccumulator()

        prev_rgb = None
        prev_depth = None

        for i in range(num_frames):
            shift = int(i * motion_per_frame * fx / depth_m)
            start = 50 + shift
            rgb = cv2.cvtColor(texture[:height, start:start + width], cv2.COLOR_GRAY2BGR)
            raw_depth = np.full((height, width), int(depth_m * 1000), dtype=np.uint16)
            depth = depth_to_meters(raw_depth, '16UC1')

            if prev_rgb is not None:
                prev_pts, curr_pts, _ = tracker.track(prev_rgb, rgb)
                pts_3d, img_pts, _, _ = generate_rgbd_correspondences(
                    prev_pts, curr_pts, prev_depth, intrinsics,
                    min_depth=0.1, max_depth=20.0
                )
                self.assertGreaterEqual(len(pts_3d), 20)
                estimate = estimator.estimate(
                    pts_3d, img_pts, camera_matrix,
                    distortion_coefficients=np.zeros((5, 1))
                )
                self.assertTrue(estimate.success)
                self.assertGreaterEqual(len(estimate.inlier_indices), 100)
                self.assertLess(estimate.reprojection_rmse, 2.0)
                pos = accumulator.update(estimate.rotation, estimate.translation)
                self.assertTrue(np.all(np.isfinite(pos)))

            prev_rgb = rgb
            prev_depth = depth

        trajectory = accumulator.get_trajectory()
        self.assertEqual(trajectory.shape, (num_frames, 3))
        np.testing.assert_allclose(trajectory[0], np.zeros(3), atol=1e-9)

        expected_x = (num_frames - 1) * motion_per_frame
        self.assertGreaterEqual(trajectory[-1, 0], expected_x - 0.07)
        self.assertLessEqual(trajectory[-1, 0], expected_x + 0.07)
        self.assertLess(abs(trajectory[-1, 1]), 0.05)
        self.assertLess(abs(trajectory[-1, 2]), 0.05)

        steps = np.linalg.norm(np.diff(trajectory, axis=0), axis=1)
        self.assertTrue(np.all((steps > 0.02) & (steps < 0.08)))

        final_pose = accumulator.get_current_pose()
        rot = final_pose[:3, :3]
        np.testing.assert_allclose(rot.T @ rot, np.eye(3), atol=1e-6)
        self.assertAlmostEqual(float(np.linalg.det(rot)), 1.0, places=5)


if __name__ == '__main__':
    unittest.main(verbosity=2)
