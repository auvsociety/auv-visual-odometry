# Project overview

## Objective

Develop Visual Odometry for an underwater AUV, using the OAK-D RGB-D camera as the deployment target. The current milestone is a ROS 2 Humble RGB-D VO software pipeline. Full SLAM is a later project stage.

## Development stages

1. **Monocular camera/video exploration:** initial camera tests and video inspection, using laptop video because direct camera access from WSL was unavailable. Known sample: `datasets/laptop_test.mp4.mp4` (1920×1080, ~29.57 FPS, 996 frames, ~33.68 s).
2. **Stereo VO with KITTI:** stereo feature detection/matching, disparity/depth, 3D reconstruction, temporal correspondences, PnP/RANSAC, pose accumulation, evaluation and visualization.
3. **Reusable RGB-D modules:** calibration, depth conversion, feature tracking, RGB-D correspondence generation, PnP pose estimation and trajectory accumulation.
4. **OAK-D ROS 2 integration:** package `oakd_vo`, driver configuration, CameraInfo subscription, RGB/depth synchronization, odometry outputs and synthetic ROS testing.

## Architecture

The OAK-D integration is intended to be a thin ROS layer around reusable vision modules:

- ROS inputs: RGB, aligned depth and CameraInfo.
- Generic image/geometry modules: `calibration.py`, `depth_processor.py`, `feature_tracker.py`, `rgbd_correspondences.py`.
- Motion estimation: `pose_estimator.py`.
- Pose integration: `trajectory.py`.
- ROS orchestration and publication: `visual_odometry_node.py`.

The OAK-D pipeline uses camera-provided depth. It does not use the host-side KITTI SGBM depth implementation.

## Environment

Windows + WSL2, Ubuntu 22.04, ROS 2 Humble, Python 3.10.12, OpenCV 4.5.4, NumPy 1.21.5. The intended physical camera is the standard OAK-D.

## Current boundary

The current code is Visual Odometry, not full SLAM. Mapping, loop closure, pose graph optimization and underwater calibration are not implemented. Physical OAK-D testing is deferred until hardware access is available at college.
