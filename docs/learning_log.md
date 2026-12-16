# Visual Odometry — Learning and Development Log

This document records the major learning stages of the project.
The detailed chronological development record is in development_history.md.

## Stage 1 — Monocular camera and video experiments

Initial work focused on camera input, video inspection, feature detection,
feature matching, temporal tracking and relative camera motion.

The laptop video was used for development because physical OAK-D hardware
was not available at home.

## Stage 2 — Stereo Visual Odometry with KITTI

The project progressed to stereo image pairs and KITTI ground truth.

Key concepts implemented and evaluated included:

- Stereo correspondence and disparity.
- Depth reconstruction using camera calibration and baseline.
- ORB feature detection and matching.
- Stereo SGBM.
- 3D-to-2D correspondence generation.
- PnP with RANSAC.
- Relative pose estimation and trajectory accumulation.
- ATE, RMSE, direction error and reprojection error.

## Stage 3 — OAK-D RGB-D integration

The architecture moved to OAK-D-provided RGB and depth images.

The computer vision functionality was separated into reusable modules
and integrated into a ROS 2 Humble Python package.

See oakd_rgbd_guide.md and testing_and_results.md for implementation
details and the current software status.
