# Testing and recorded results

## KITTI sequence 2

Known data: 51 stereo pairs, 51 ground-truth poses, 376×1241 images, fx=fy=718.856, cx=607.1928, cy=185.2157, baseline≈0.5371657189 m.

### ORB stereo depth/matching

- ORB features: 2000; ratio threshold: 0.75; vertical error tolerance: 2 px; min disparity: 1 px; depth limits: 0.5–80 m.
- Keypoints: 1924/1930; ratio matches: 1026; valid stereo matches: 926; mean vertical error: 0.439 px; median disparity: 8.64 px.
- Valid 3D points: 626 (mean depth 41.37 m, median 35.1 m); at 150 m max depth: 862 valid points.

### ORB stereo VO

- PnP success: 50/50 transitions.
- Mean ATE: 2.1947; ATE RMSE: 2.7131; final ATE: 4.8981.
- Mean direction error: 1.461°; mean PnP inliers: 199.7; mean correspondences: 256.36.

### SGBM comparison

- Disparities: 128; block size: 5; valid disparity pixels: 84.62%.
- Valid SGBM depth points: 720; ORB depth points: 626; common points: 580.
- Mean ATE: 2.1646; ATE RMSE: 2.5392; final ATE: 4.4366.
- Mean translation error: 9.7753%; mean direction error: 1.107°.
- Mean PnP inliers: 393.82; mean correspondences: 501.14.

## Individual RGB-D unit checks (earlier baseline)

- Calibration/depth sample: centre depth 2.0 m, derived disparity 18.75 px, back-projected `(0.4, 0.2, 2.0)` m.
- Feature tracking: ~577 pairs, median shift `[-8, 5]` px.
- RGB-D PnP: 95 inliers, RMSE≈0.274 px, rotation error≈0.000506, translation error≈0.00118, camera position error≈0.00116.
- Trajectory accumulation test ended near `[-0.4729, 0.1463, 0.0]`.

## ROS 2 message-delivery root-cause diagnosis (WSL2 Ubuntu 22.04)

`synthetic_rgbd_publisher.py` generated frames on schedule (0.006–0.074 s per frame at 4.0 s timer). Controlled transport tests isolated the bottleneck:

| Test configuration | Observed delivery | Conclusion |
|---|---|---|
| Default FastDDS (`rmw_fastrtps_cpp`), raw probe (no synchronizer), `rmem_max=212992`, 50 frames @ 4.0 s | `CameraInfo` (~300 B): **50/50**; `Depth` (~614 KB): **12/50**; `RGB` (~921 KB): **5/50**; both same frame: **2/50** | Drops scale with payload size before `ApproximateTimeSynchronizer` |
| Default FastDDS + raised UDP buffers (`26214400`), VO node | 1/50 synchronized pair received (~48 s after `CameraInfo`) | Kernel UDP buffers alone did not fix default FastDDS SHM transport |
| FastDDS UDPv4-only XML (`10 MB` buffers), first 5 frames | 3/5 frames received (Frames 0, 1, 4); VO computed accurate poses | SHM was a primary blocker; FastDDS UDP still dropped 2/5 frames |
| CycloneDDS (`rmw_cyclonedds_cpp`), no `ROS_LOCALHOST_ONLY`, through Frame 7 | 1 frame received | `eth0` (1500 B MTU) fragmentation still caused heavy loss |
| CycloneDDS + `ROS_LOCALHOST_ONLY=1`, reset `rmem_max=212992`, through Frame 5 | 1 frame received (Frame 0 arrived immediately before `CameraInfo`) | WSL2 reset `sysctl` buffers to 208 KB, capping CycloneDDS sockets |
| **CycloneDDS + `ROS_LOCALHOST_ONLY=1` + `rmem`/`wmem=26214400` + `netdev_max_backlog=5000`**, @ 4.0 s (Frames 0–5) | **6/6 (0% drop)**; positions stepped `0.050 → 0.243 m` (nominal `0.05 → 0.25 m`), callback `0.148–0.228 s` | Root cause resolved for WSL2 development |

## Full end-to-end synthetic ROS 2 VO run (1.0 Hz, 50 frames)

Run with `rmw_cyclonedds_cpp`, `ROS_LOCALHOST_ONLY=1`, `26214400` B UDP buffers, `netdev_max_backlog=5000`, and `synthetic_rgbd_publisher.py` set to `1.0` s timer:

- **Frames delivered:** `RECEIVED FRAME 1` through `RECEIVED FRAME 50` (**50/50**; Frame 1 initialized tracking).
- **Frames 2–5 (sample):** Matches/valid depth `964–1001`, PnP inliers `899–939`, RMSE `0.548–0.566 px`, callback `0.062–0.097 s`.
- **Frames 46–50 (sample):** Matches/valid depth `944–973`, PnP inliers `883–928`, RMSE `0.502–0.575 px`, callback `0.071–0.096 s`.
- **Final estimated position (Frame 50):** `[2.398, -0.001, -0.001]` m vs. nominal `[2.450, 0.0, 0.0]` m (~2.1% X discrepancy, ~1 mm Y/Z drift).
- **Live outputs verified during run:**
  - `/visual_odometry/pose`: `frame_id: odom`, live snapshot `x=0.8788, y=0.0041, z=0.0015`.
  - `/visual_odometry/path`: `frame_id: odom`, growing `PoseStamped` sequence (length `20` at snapshot).
  - TF `odom → oak_rgb_camera_optical_frame` (`tf2_echo`): smooth progression `1.026 → 1.074 → 1.123 → 1.171 m`, pitch drift ~`0.136°–0.164°`.

## Automated RGB-D pipeline test suite

Command:

```bash
python3 tests/test_oakd_vo_pipeline.py
```

Result: **7/7 tests passed in 0.709 s** (`test_calibration_and_invalid_inputs`, `test_depth_processor_encodings_and_invalid_values`, `test_correspondence_filtering_and_shape_validation`, `test_pose_estimator_handles_insufficient_points`, `test_pose_estimator_recovers_known_rotation_and_translation`, `test_trajectory_accumulator_convention_and_reset`, `test_synthetic_sequence_end_to_end`).

## Validation boundary

All OAK-D tests above use idealized synthetic planar RGB-D data. Physical OAK-D calibration, real stereo depth noise, image rectification/alignment, and underwater housing refraction remain unverified until hardware testing.