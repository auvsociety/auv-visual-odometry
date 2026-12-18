# Current status and next steps

## Completed (software-only OAK-D RGB-D VO milestone)

- Initial monocular camera/video experiments preserved under `camera/`, `features/`, `motion/`, `odometry/`, and `visualization/`.
- KITTI sequence 2 loader and stereo VO benchmarks (ORB stereo and SGBM comparison) completed and documented in `testing_and_results.md`.
- Reusable OAK-D RGB-D modules audited and verified: `calibration.py`, `depth_processor.py`, `feature_tracker.py`, `rgbd_correspondences.py`, `pose_estimator.py`, and `trajectory.py` (no duplicate CV implementations inside `visual_odometry_node.py`).
- Diagnosed and resolved the WSL2 ROS 2 RGB-D message-delivery issue (caused by default FastDDS SHM/UDP transport limits and WSL2 `212992` B kernel socket buffers, not a bug in `visual_odometry_node.py` or `ApproximateTimeSynchronizer`).
- Completed full 50-frame end-to-end synthetic RGB-D VO run at 1.0 Hz with 50/50 frames received, live `/visual_odometry/pose` and `/visual_odometry/path` verified, and `odom -> oak_rgb_camera_optical_frame` TF verified via `tf2_echo`.
- Fixed `oakd_camera_node.py` (`camera_diagnostic`) subscriptions from default `RELIABLE` depth `10` to `qos_profile_sensor_data` to match `BEST_EFFORT` sensor streams.
- Aligned `setup.py` package description with `package.xml` and rebuilt cleanly with `colcon build --symlink-install`.
- Added reproducible test suite `tests/test_oakd_vo_pipeline.py` (7/7 tests passing in 0.709 s).
- Checked `.gitignore` hygiene patterns (`*.save`, Windows metadata sidecars) and stray backup cleanup (`odometry/visual_odometry.py.save`), and refreshed `README.md`, `docs/oakd_rgbd_guide.md`, `docs/testing_and_results.md`, and this file.

## Known minor items (non-blocking)

- Run a brief runtime sanity check of `camera_diagnostic` after the QoS fix against `synthetic_rgbd_publisher.py`.
- `visual_odometry_node.py` appends every pose indefinitely to `self.path_msg.poses`; monitor/bound path length later if running very long missions.
- Add a small offline `/visual_odometry/path` (or `ros2 bag`) exporter feeding `visualization/trajectory_plot.py` once physical camera runs are recorded.
- Optionally review tracked KITTI `.npy`/`.npz`/`.png` artifacts for size/organization if the repository grows.
- Optionally audit `docs/script_catalog.md` against monocular source contents when needed.

## Next phase (requires physical OAK-D at college)

Follow the hardware checklist in [`docs/oakd_rgbd_guide.md`](oakd_rgbd_guide.md) (Section 9): verify `depthai_ros_driver_v3` launch/YAML compatibility, real topics/QoS, encodings, RGB rectification and distortion handling, depth alignment, frame IDs/TF ownership, metric accuracy in air, and underwater housing calibration.

## Outside current scope

- Mapping, loop closure, pose-graph optimization, and full SLAM.
- Further KITTI tuning without a specific defect.
- Replacing or duplicating the existing reusable RGB-D modules.