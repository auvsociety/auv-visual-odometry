# Development history

## 1. Initial monocular camera/video stage (background)

The project began with monocular webcam/video exploration to learn core VO concepts. Because `/dev/video*` was not exposed on WSL initially, a recorded laptop video was used (`datasets/laptop_test.mp4.mp4`, 1920×1080, ~29.57 FPS, 996 frames, ~33.68 s; ignored by Git). Scripts remain under `camera/`, `features/`, `motion/`, `odometry/`, and `visualization/`.

## 2. KITTI stereo Visual Odometry (algorithm validation)

Sequence: `datasets/KITTI_sequence_2` (51 left/right images and 51 poses, 376×1241, `fx=fy=718.856`, `cx=607.1928`, `cy=185.2157`, baseline ≈ 0.5371657189 m; raw images ignored by Git).

- **ORB stereo VO:** 2000 features, 0.75 ratio threshold, 2 px vertical tolerance, 0.5–80 m depth range. Recorded 926 valid stereo matches, 626 valid 3D points (862 at 150 m max), 50/50 PnP transitions, mean ATE ≈ 2.1947, ATE RMSE ≈ 2.7131, final ATE ≈ 4.8981, mean direction error ≈ 1.461°.
- **SGBM stereo comparison:** 128 disparities, block size 5, ~84.62% valid disparity coverage, 720 valid depth points. Recorded mean ATE ≈ 2.1646, RMSE ≈ 2.5392, final ATE ≈ 4.4366, mean translation error ≈ 9.7753%, mean direction error ≈ 1.107°.

KITTI validation was judged sufficient to move to the target OAK-D camera. Saved `.npy`, `.npz`, and `.png` outputs were later consolidated into `evaluation/artifacts/` (frozen baseline copies remain in `evaluation/previous_runs/`).

## 3. OAK-D RGB-D ROS 2 stage (primary target)

The chosen deployment architecture is OAK-D RGB-D: the camera publishes RGB and stereo-derived depth, and `ros2_ws/src/oakd_vo/` reuses six generic modules (`calibration.py`, `depth_processor.py`, `feature_tracker.py`, `rgbd_correspondences.py`, `pose_estimator.py`, `trajectory.py`) through `visual_odometry_node.py`.

A synthetic ROS publisher (`tests/synthetic_rgbd_publisher.py`) generates 50 frames (640×480, `fx=fy=500`, `cx=320`, `cy=240`, constant 5 m `16UC1` depth, nominal `+0.05 m/frame` along X) at a `1.0` s timer.

- **Resolved WSL2 delivery issue:** Early WSL2 runs dropped most RGB/depth images due to FastDDS SHM/UDP limits and WSL2's `212992` B default socket buffers (not a bug in `visual_odometry_node.py` or `ApproximateTimeSynchronizer`). Switching WSL2 to `rmw_cyclonedds_cpp`, `ROS_LOCALHOST_ONLY=1`, and raised UDP buffers delivered **50/50 frames** at 1.0 Hz with final position `[2.398, -0.001, -0.001]` m vs. `2.450` m nominal and live `/visual_odometry/pose`, `/visual_odometry/path`, and TF verified.
- **Automated tests & package cleanup:** Added `tests/test_oakd_vo_pipeline.py` (7/7 passing in 0.709 s), updated `oakd_camera_node.py` subscriptions to `qos_profile_sensor_data` (built cleanly; runtime test pending), aligned `setup.py` description, and cleaned up root-level historical artifacts and unused setup files.

Dual-boot Ubuntu 22.04 teammates can run the standard ROS 2 commands directly; physical OAK-D and underwater validation are the next stage.