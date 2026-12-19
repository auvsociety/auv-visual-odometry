# Current status and next steps

## Completed (software-only OAK-D RGB-D VO milestone)

- Audited and preserved all six reusable OAK-D RGB-D modules (`calibration.py`, `depth_processor.py`, `feature_tracker.py`, `rgbd_correspondences.py`, `pose_estimator.py`, `trajectory.py`) inside `ros2_ws/src/oakd_vo/oakd_vo/`.
- Diagnosed and resolved WSL2 RGB-D message drops (`rmw_cyclonedds_cpp` + `ROS_LOCALHOST_ONLY=1` + raised UDP socket buffers).
- Completed 50-frame end-to-end synthetic RGB-D VO run at 1.0 Hz (`50/50` delivered, live `/visual_odometry/pose`, `/visual_odometry/path`, and `odom -> oak_rgb_camera_optical_frame` TF verified).
- Updated `oakd_camera_node.py` (`camera_diagnostic`) to `qos_profile_sensor_data` and aligned `setup.py` description with `package.xml`.
- Added reproducible test suite `tests/test_oakd_vo_pipeline.py` (7/7 passing in 0.709 s).
- Organized repo for team use: moved root `.npy`/`.npz`/`.png` artifacts into `evaluation/artifacts/` (updating 14 referencing scripts), removed obsolete root `depth_processor.py`, `REPOSITORY_SETUP_NOTES.md`, `odometry/visual_odometry.py.save`, and `AGENTS.md`, and updated docs to lead with OAK-D and separate **Dual-Boot Ubuntu 22.04** from **WSL2** commands.

## Known minor items (non-blocking)

- Run a brief runtime sanity check of patched `camera_diagnostic` against `synthetic_rgbd_publisher.py`.
- `visual_odometry_node.py` appends every pose to `self.path_msg.poses`; bound path length later if running very long missions.
- Add an offline `/visual_odometry/path` (or `ros2 bag`) exporter feeding `visualization/trajectory_plot.py` once physical camera runs are recorded.
- Keep `evaluation/compare_stereo_vo_methods.py`'s `ORB_PATH` in mind if re-running that legacy script from the repo root.

## Next phase (requires physical OAK-D testing at college)

Follow Section 9 of [`docs/oakd_rgbd_guide.md`](oakd_rgbd_guide.md): verify `depthai_ros_driver_v3` launch/YAML compatibility, real topics/QoS, encodings, RGB rectification and distortion handling, depth alignment, frame IDs/TF ownership, metric accuracy in air, and underwater housing calibration.

## Outside current scope

- Mapping, loop closure, pose-graph optimization, and full SLAM.
- Further KITTI tuning without a specific defect.
- Replacing or duplicating the existing reusable RGB-D modules.