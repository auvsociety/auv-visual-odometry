# Technical Notes

## Current OAK-D RGB-D architecture

The OAK-D supplies RGB images and stereo-derived depth. The ROS 2
Visual Odometry node synchronizes the image streams and uses the
previous frame's depth to construct 3D-to-2D correspondences.

Reusable modules:

- calibration.py
- depth_processor.py
- feature_tracker.py
- rgbd_correspondences.py
- pose_estimator.py
- trajectory.py

## Coordinate convention

The current PnP convention is:

P_current = R @ P_previous + t

The camera centre expressed in previous-camera coordinates is:

C_previous = -R.T @ t

Pose accumulation uses camera-to-world transforms:

T_world_current =
    T_world_previous @ inverse(T_current_previous)

Do not change these conventions without checking all callers and tests.

## Depth conventions

The current RGB-D depth processor supports:

- 16UC1: depth represented in millimetres, converted to metres.
- 32FC1: depth represented in metres.

Invalid depth measurements must not be treated as valid 3D points.

## Image geometry assumptions

The current OAK-D implementation assumes rectified RGB images and
depth aligned to RGB. Actual dimensions, calibration, alignment,
encoding and frame IDs must be checked with physical hardware.

## Synthetic test limitation

The synthetic publisher uses a textured planar scene and constant depth.
It validates software behavior under controlled conditions; it does
not establish real camera accuracy or underwater performance.

## KITTI evaluation

Previously recorded ORB and SGBM results are documented in
testing_and_results.md. Do not restart those experiments without
a demonstrated technical reason.
