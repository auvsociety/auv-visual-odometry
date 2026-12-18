# OAK-D RGB-D Visual Odometry — ROS 2 guide

## 1. Architecture

The intended OAK-D path is RGB-D, not host-side Stereo SGBM. The OAK-D driver produces RGB and stereo-derived depth. The VO node tracks RGB features, samples the aligned depth map to construct 3D-to-2D correspondences, estimates frame-to-frame motion with PnP/RANSAC (EPNP + optional LM refinement), accumulates camera-to-world poses, and publishes ROS 2 odometry outputs.

Core reusable modules (`ros2_ws/src/oakd_vo/oakd_vo/`):

- `calibration.py` — `CameraIntrinsics` dataclass, `from_camera_info()`, pinhole back-projection
- `depth_processor.py` — `16UC1` (mm → m) and `32FC1` (m) conversion, invalid→`NaN`, median patch sampling
- `feature_tracker.py` — `ORBFeatureTracker` (2000 features, BF Hamming, 0.75 ratio test)
- `rgbd_correspondences.py` — `generate_rgbd_correspondences()` (previous depth + current 2D pixels)
- `pose_estimator.py` — `RGBDPoseEstimator` (`P_current = R @ P_previous + t`, camera centre `-R.T @ t`)
- `trajectory.py` — `PoseAccumulator` (`T_world_curr = T_world_prev @ inv(T_curr_prev)`)

ROS 2 integration (`ros2_ws/src/oakd_vo/`):

- `oakd_vo/visual_odometry_node.py` — executable `visual_odometry`
- `oakd_vo/oakd_camera_node.py` — executable `camera_diagnostic` (QoS aligned to `qos_profile_sensor_data`)
- `launch/oakd_rgbd.launch.py` — launches `depthai_ros_driver_v3` using the package YAML config
- `config/oakd_rgbd.yaml` — driver configuration loaded at launch

## 2. Package dependencies

`package.xml` declares `rclpy`, `sensor_msgs`, `cv_bridge`, `message_filters`, `geometry_msgs`, `nav_msgs`, `std_msgs`, `tf2_ros`, `launch`, `launch_ros`, `python3-numpy`, and `python3-opencv`. Physical camera launch also uses `depthai_ros_driver_v3`.

Recorded development environment: Ubuntu 22.04 (WSL2), ROS 2 Humble, Python 3.10.12, OpenCV 4.5.4, NumPy 1.21.5.

## 3. Topics, QoS, and parameters

Default subscriptions (all use `qos_profile_sensor_data`, i.e., `BEST_EFFORT`/`VOLATILE`):

| Input | Topic |
|---|---|
| RGB | `/oak/rgb/image_raw` |
| Depth | `/oak/stereo/image_raw` |
| CameraInfo | `/oak/rgb/camera_info` |

Outputs:

| Output | Topic / Frame |
|---|---|
| Path | `/visual_odometry/path` (`nav_msgs/Path`, frame `odom`) |
| Pose | `/visual_odometry/pose` (`geometry_msgs/PoseStamped`, frame `odom`) |
| TF | `odom` → camera frame (`msg.header.frame_id`, fallback `camera_link`) |

VO parameters:

- `rgb_topic` (default `/oak/rgb/image_raw`)
- `depth_topic` (default `/oak/stereo/image_raw`)
- `camera_info_topic` (default `/oak/rgb/camera_info`)
- `sync_slop` (default `0.03` s; `ApproximateTimeSynchronizer` queue size `10`)
- `min_depth` (default `0.1` m)
- `max_depth` (default `20.0` m)
- `min_correspondences` (default `20`)

Note on QoS compatibility: `oakd_camera_node.py` previously used integer queue depth `10` (`RELIABLE`), which does not match `BEST_EFFORT` sensor publishers. It was updated to `qos_profile_sensor_data`.

## 4. Driver configuration

Both copies (`config/oakd/oakd_rgbd.yaml` and `ros2_ws/src/oakd_vo/config/oakd_rgbd.yaml`) are identical. `oakd_rgbd.launch.py` loads `ros2_ws/src/oakd_vo/config/oakd_rgbd.yaml`:

```yaml
/oak:
  ros__parameters:
    pipeline_gen:
      i_nn_type: none
      i_enable_rgbd: true
      i_pipeline_type: rgbd
    rgb:
      i_publish_topic: true
    stereo:
      i_depth_preset: DEFAULT
      i_aligned: true
      i_output_disparity: false
    rgbd:
      i_publish_topic: true
      i_run_sync_on_host: true
```

Validate all parameter names and values against the installed `depthai_ros_driver_v3` version on the actual OAK-D hardware.

## 5. Build and automated test

```bash
cd ~/projects/visual-odometry/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash

cd ~/projects/visual-odometry
python3 tests/test_oakd_vo_pipeline.py
```

`tests/test_oakd_vo_pipeline.py` runs 7 unit and 10-frame synthetic pipeline checks (requires ROS sourced because `calibration.py` imports `sensor_msgs.msg.CameraInfo`).

## 6. WSL2 DDS setup for reliable RGB-D image delivery

During debugging on WSL2 Ubuntu 22.04, uncompressed 640×480 images (~921 KB BGR RGB, ~614 KB `16UC1` depth) experienced heavy packet loss under default ROS 2 Humble transport settings:

- Linux defaults `net.core.rmem_max` / `wmem_max` to `212992` bytes (~208 KB), smaller than a single image frame.
- FastDDS (`rmw_fastrtps_cpp`) typically uses a fixed default shared-memory segment (~512 KB) and fragmented UDP bursts over `eth0` (1500 B MTU).
- Combining `rmw_cyclonedds_cpp` + `ROS_LOCALHOST_ONLY=1` (loopback `lo`, 65536 B MTU) + raised kernel UDP buffers (`26214400` bytes) and `netdev_max_backlog=5000` resolved the drops in testing (50/50 frames delivered at 1.0 Hz).

Install CycloneDDS once:

```bash
sudo apt update && sudo apt install -y ros-humble-rmw-cyclonedds-cpp
```

Apply kernel buffers per WSL2 session (WSL2 usually resets `sysctl -w` values after restart):

```bash
sudo sysctl -w \
  net.core.rmem_max=26214400 \
  net.core.rmem_default=26214400 \
  net.core.wmem_max=26214400 \
  net.core.wmem_default=26214400 \
  net.core.netdev_max_backlog=5000
```

To persist across WSL2 restarts, place the same key-value pairs in `/etc/sysctl.d/99-ros2-dds.conf` and run `sudo sysctl --system`.

Note: `ROS_LOCALHOST_ONLY=1` restricts discovery to the local machine; unset it when viewing topics across two machines on the AUV network.

## 7. Run synthetic RGB-D integration test

`tests/synthetic_rgbd_publisher.py` publishes 50 synthetic 640×480 frames at `1.0` Hz (`fx=fy=500`, `cx=320`, `cy=240`, constant 5 m `16UC1` depth, nominal `+0.05 m/frame` along X, frame `oak_rgb_camera_optical_frame`).

**Terminal A — VO node**

```bash
cd ~/projects/visual-odometry/ros2_ws
export ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run oakd_vo visual_odometry
```

**Terminal B — synthetic publisher**

```bash
cd ~/projects/visual-odometry
export ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
source /opt/ros/humble/setup.bash
python3 tests/synthetic_rgbd_publisher.py
```

**Terminal C — inspect live outputs & TF**

```bash
export ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
source /opt/ros/humble/setup.bash
ros2 topic echo /visual_odometry/pose --once
ros2 topic echo /visual_odometry/path --once --no-arr
timeout 5 ros2 run tf2_ros tf2_echo odom oak_rgb_camera_optical_frame
```

You can also view `/visual_odometry/path` live in RViz2 with Fixed Frame set to `odom`. Do not run the synthetic publisher and the physical OAK-D driver simultaneously on the same topics.

## 8. What synthetic testing does not prove

The synthetic scene is a textured plane at constant depth (5 m). It does not reproduce real 3D geometry, stereo depth noise, auto-exposure, motion blur, water turbidity/backscatter, housing refraction, or physical OAK-D calibration.

## 9. Physical OAK-D checkist 

When hardware is available:

- Confirm installed `depthai_ros_driver_v3` version and launch arguments in `oakd_rgbd.launch.py`.
- Confirm parameters in `ros2_ws/src/oakd_vo/config/oakd_rgbd.yaml` are accepted without warnings.
- Verify live RGB, depth, and `CameraInfo` topic names and QoS profiles (`ros2 topic info --verbose`).
- Verify image dimensions, encodings (`bgr8`, `16UC1` or `32FC1`), depth units, and alignment to RGB.
- Verify RGB rectification and distortion model (`CameraInfo.d` vs. zero-distortion assumption in `visual_odometry_node.py`).
- Verify timestamp synchronization skew and optical frame IDs / TF tree (check `oakd_vo` `odom -> camera` TF does not conflict with driver/robot TF).
- Check depth validity and metric accuracy across the target working range.
- Record real runs (`ros2 bag record`) for offline trajectory plotting via `visualization/trajectory_plot.py`.
- Perform camera calibration with the underwater housing and water interface before trusting underwater metric scale.