# OAK-D RGB-D Visual Odometry — ROS 2 guide

## 1. Architecture

The target OAK-D pipeline is RGB-D rather than host-side Stereo SGBM. The OAK-D driver publishes RGB and stereo-derived depth. The VO node tracks RGB features, samples the aligned depth map to build 3D-to-2D correspondences, estimates frame-to-frame motion with PnP/RANSAC (EPNP + optional LM refinement), accumulates camera-to-world poses, and publishes ROS 2 odometry outputs.

Core reusable modules (`ros2_ws/src/oakd_vo/oakd_vo/`):

- `calibration.py` — `CameraIntrinsics` dataclass, `from_camera_info()`, pinhole back-projection
- `depth_processor.py` — `16UC1` (mm → m) and `32FC1` (m) conversion, invalid → `NaN`, median patch sampling
- `feature_tracker.py` — `ORBFeatureTracker` (2000 features, BF Hamming, 0.75 ratio test)
- `rgbd_correspondences.py` — `generate_rgbd_correspondences()` (previous depth + current 2D pixels)
- `pose_estimator.py` — `RGBDPoseEstimator` (`P_current = R @ P_previous + t`, camera centre `-R.T @ t`)
- `trajectory.py` — `PoseAccumulator` (`T_world_curr = T_world_prev @ inv(T_curr_prev)`)

ROS 2 integration (`ros2_ws/src/oakd_vo/`):

- `oakd_vo/visual_odometry_node.py` — executable `visual_odometry`
- `oakd_vo/oakd_camera_node.py` — executable `camera_diagnostic` (QoS set to `qos_profile_sensor_data`)
- `launch/oakd_rgbd.launch.py` — launches `depthai_ros_driver_v3` using the package YAML config
- `config/oakd_rgbd.yaml` — driver configuration loaded at launch

## 2. Environments and dependencies

Supported development setups:

- **Native Ubuntu 22.04 (Dual-Boot / onboard AUV PC):** Recommended team setup. Uses standard ROS 2 Humble commands.
- **Windows + WSL2 Ubuntu 22.04:** Supported with the CycloneDDS + loopback + kernel UDP buffer setup in Section 6B.

`package.xml` declares `rclpy`, `sensor_msgs`, `cv_bridge`, `message_filters`, `geometry_msgs`, `nav_msgs`, `std_msgs`, `tf2_ros`, `launch`, `launch_ros`, `python3-numpy`, and `python3-opencv`. Physical camera launch also uses `depthai_ros_driver_v3`.

Recorded library versions: ROS 2 Humble, Python 3.10.12, OpenCV 4.5.4, NumPy 1.21.5.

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

Note on QoS compatibility: `oakd_camera_node.py` previously used integer queue depth `10` (`RELIABLE`), which silently fails to match `BEST_EFFORT` sensor publishers. It was updated to `qos_profile_sensor_data` (built cleanly; runtime check pending).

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

Validate all parameter names and values against the installed `depthai_ros_driver_v3` version on physical OAK-D hardware.

## 5. Build and automated pipeline test (all platforms)

Replace `~/projects/visual-odometry` with your local clone path:

```bash
cd ~/projects/visual-odometry/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash

cd ~/projects/visual-odometry
python3 tests/test_oakd_vo_pipeline.py
```

`tests/test_oakd_vo_pipeline.py` runs 7 unit and 10-frame synthetic checks (requires ROS sourced because `calibration.py` imports `sensor_msgs.msg.CameraInfo`).

## 6. Running the synthetic RGB-D integration test

`tests/synthetic_rgbd_publisher.py` publishes 50 synthetic 640×480 frames at `1.0` Hz (`fx=fy=500`, `cx=320`, `cy=240`, constant 5 m `16UC1` depth, nominal `+0.05 m/frame` along X, frame `oak_rgb_camera_optical_frame`).

Do not run the synthetic publisher and the physical OAK-D driver simultaneously on the same topics.

### 6A. Native Ubuntu 22.04 (Dual-Boot)

**Terminal A — VO node**

```bash
cd ~/projects/visual-odometry/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run oakd_vo visual_odometry
```

**Terminal B — synthetic publisher**

```bash
cd ~/projects/visual-odometry
source /opt/ros/humble/setup.bash
python3 tests/synthetic_rgbd_publisher.py
```

**Terminal C — inspect live outputs & TF**

```bash
source /opt/ros/humble/setup.bash
ros2 topic echo /visual_odometry/pose --once
ros2 topic echo /visual_odometry/path --once --no-arr
timeout 5 ros2 run tf2_ros tf2_echo odom oak_rgb_camera_optical_frame
```

*(Native Ubuntu typically delivers large local image topics directly over shared memory without extra flags. If you ever observe dropped image frames on high-bandwidth camera streams, applying CycloneDDS and the raised `sysctl` UDP buffers from Section 6B is a standard Linux troubleshooting step.)*

### 6B. WSL2 (Ubuntu 22.04 on Windows)

During testing on WSL2, uncompressed 640×480 images (~921 KB BGR RGB, ~614 KB `16UC1` depth) dropped heavily under default ROS 2 Humble settings:

- Linux defaulted `net.core.rmem_max` / `wmem_max` to `212992` bytes (~208 KB), smaller than one image frame.
- FastDDS (`rmw_fastrtps_cpp`) uses a small default shared-memory segment and fragmented UDP bursts over WSL2's `eth0` (1500 B MTU).
- Combining `rmw_cyclonedds_cpp` + `ROS_LOCALHOST_ONLY=1` (loopback `lo`, 65536 B MTU) + raised UDP buffers (`26214400` bytes) and `netdev_max_backlog=5000` achieved 50/50 frame delivery at 1.0 Hz.

Install CycloneDDS once:

```bash
sudo apt update && sudo apt install -y ros-humble-rmw-cyclonedds-cpp
```

Apply kernel buffers per WSL2 session (WSL2 usually resets `sysctl -w` after restart):

```bash
sudo sysctl -w \
  net.core.rmem_max=26214400 \
  net.core.rmem_default=26214400 \
  net.core.wmem_max=26214400 \
  net.core.wmem_default=26214400 \
  net.core.netdev_max_backlog=5000
```

To persist across WSL2 restarts, place those five `key=value` pairs in `/etc/sysctl.d/99-ros2-dds.conf` and run `sudo sysctl --system`.

Run each terminal with `ROS_LOCALHOST_ONLY=1` and `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`:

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

Note: `ROS_LOCALHOST_ONLY=1` limits DDS discovery to one machine; unset it when viewing topics or RViz2 from a second laptop on the AUV network.

## 7. Visualization

- **Live:** Open RViz2, add a `Path` display for `/visual_odometry/path` (and optional `Pose` / `TF` displays), and set Fixed Frame to `odom`.
- **Offline (later):** Record real hardware runs with `ros2 bag record /visual_odometry/path /visual_odometry/pose` and plot exported `(N, 3)` NumPy trajectories using `visualization/trajectory_plot.py`.

## 8. What synthetic testing does not prove

The synthetic scene is a textured plane at constant depth (5 m). It does not reproduce real 3D geometry, stereo depth noise, auto-exposure, motion blur, water turbidity/backscatter, housing refraction, or physical OAK-D calibration.

## 9. Physical OAK-D checklist for college validation

When hardware is available:

- Launch the driver with `ros2 launch oakd_vo oakd_rgbd.launch.py` and confirm `depthai_ros_driver_v3` version and launch arguments.
- Confirm parameters in `ros2_ws/src/oakd_vo/config/oakd_rgbd.yaml` are accepted without warnings.
- Run `ros2 run oakd_vo camera_diagnostic` and verify live RGB, depth, and `CameraInfo` topic names and QoS (`ros2 topic info --verbose`).
- Verify image dimensions, encodings (`bgr8`, `16UC1` or `32FC1`), depth units, and alignment to RGB.
- Verify RGB rectification and distortion model (`CameraInfo.d` vs. zero-distortion assumption in `visual_odometry_node.py`).
- Verify timestamp synchronization skew and optical frame IDs / TF tree (check `oakd_vo` `odom -> camera` TF does not conflict with driver/robot TF).
- Check depth validity and metric accuracy across the target working range.
- Perform camera calibration with the underwater housing and water interface before trusting underwater metric scale.