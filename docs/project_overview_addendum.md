# Project overview

## Objective

Develop Visual Odometry for the AUV Society's underwater AUV using the **OAK-D RGB-D camera** and **ROS 2 Humble**. Full SLAM is a later project stage.

## Architecture (primary OAK-D path)

The OAK-D integration (`ros2_ws/src/oakd_vo/`) is a thin ROS 2 layer around six reusable vision modules:

- ROS inputs: aligned RGB, depth (`16UC1` or `32FC1`), and `CameraInfo`
- Generic modules: `calibration.py`, `depth_processor.py`, `feature_tracker.py`, `rgbd_correspondences.py`
- Motion estimation: `pose_estimator.py` (`RGBDPoseEstimator`)
- Pose integration: `trajectory.py` (`PoseAccumulator`)
- ROS orchestration & outputs: `visual_odometry_node.py` (`/visual_odometry/pose`, `/visual_odometry/path`, TF `odom -> camera`) and `oakd_camera_node.py` (`camera_diagnostic`)

The OAK-D pipeline uses camera-provided depth, not host-side Stereo SGBM.

## Supported environments

- **Native Ubuntu 22.04 (Dual-Boot / onboard AUV PC):** Primary team setup using standard ROS 2 Humble commands.
- **Windows + WSL2 (Ubuntu 22.04):** Supported development setup requiring CycloneDDS, `ROS_LOCALHOST_ONLY=1`, and raised UDP socket buffers (see `docs/oakd_rgbd_guide.md`).

Recorded software versions: ROS 2 Humble, Python 3.10.12, OpenCV 4.5.4, NumPy 1.21.5. Target hardware: standard OAK-D (not OAK-D Pro).

## Prior groundwork kept in the repo

1. **Monocular camera/video exploration (`camera/`, `features/`, `motion/`, `odometry/`):** initial tests used to understand ORB tracking and Essential Matrix pose recovery (`datasets/laptop_test.mp4.mp4`, not tracked in Git).
2. **KITTI stereo VO validation (`odometry/`, `evaluation/`, `visualization/`):** used to validate stereo depth, 3D-to-2D correspondences, PnP/RANSAC, and pose accumulation before building the OAK-D ROS 2 package. Saved outputs live in `evaluation/artifacts/` (baseline snapshots in `evaluation/previous_runs/`).

## Current boundary

The software-only OAK-D RGB-D Visual Odometry milestone is complete on synthetic data. Mapping, loop closure, pose-graph optimization, physical OAK-D validation, and underwater housing calibration are deferred to later stages.