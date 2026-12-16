# OAK-D RGB-D Visual Odometry — ROS 2 guide

## 1. Architecture

The intended OAK-D path is RGB-D, not host-side Stereo SGBM. The OAK-D driver produces RGB and stereo-derived depth. The VO node uses RGB features and the aligned depth map to construct 3D-to-2D correspondences, estimate relative motion with PnP/RANSAC, accumulate camera poses and publish ROS odometry outputs.

Core modules:

- `oakd_vo/calibration.py`
- `oakd_vo/depth_processor.py`
- `oakd_vo/feature_tracker.py`
- `oakd_vo/rgbd_correspondences.py`
- `oakd_vo/pose_estimator.py`
- `oakd_vo/trajectory.py`

ROS integration:

- `oakd_vo/visual_odometry_node.py`
- `oakd_vo/oakd_camera_node.py`
- `launch/oakd_rgbd.launch.py`
- `config/oakd_rgbd.yaml`

## 2. Package dependencies

Known ROS dependencies include `rclpy`, `sensor_msgs`, `cv_bridge`, `message_filters`, `geometry_msgs`, `nav_msgs`, `std_msgs` and `tf2_ros`. The environment also has `depthai_ros_driver_v3`. Check `package.xml` and the installed driver version for exact requirements.

Root Python environment recorded during development: Python 3.10.12, OpenCV 4.5.4 and NumPy 1.21.5. Root dependencies are in `requirements.txt`.

## 3. Topics and parameters

Current default subscriptions:

| Input | Topic |
|---|---|
| RGB | `/oak/rgb/image_raw` |
| Depth | `/oak/stereo/image_raw` |
| CameraInfo | `/oak/rgb/camera_info` |

Current output topics:

| Output | Topic |
|---|---|
| Path | `/visual_odometry/path` |
| Pose | `/visual_odometry/pose` |
| TF | `odom` → camera frame |

Known VO parameters:

- `rgb_topic` default `/oak/rgb/image_raw`
- `depth_topic` default `/oak/stereo/image_raw`
- `camera_info_topic` default `/oak/rgb/camera_info`
- `sync_slop` default `0.03` seconds
- `min_depth` default `0.1` metres
- `max_depth` default `20.0` metres
- `min_correspondences` default `20`

The RGB/depth subscriptions use `qos_profile_sensor_data`. RGB/depth messages are paired by `message_filters.ApproximateTimeSynchronizer` with queue size 10. CameraInfo also uses sensor-data QoS.

## 4. Driver configuration

The root configuration is `config/oakd/oakd_rgbd.yaml`; a package copy is `ros2_ws/src/oakd_vo/config/oakd_rgbd.yaml`. The recorded configuration requests an RGB-D pipeline, publishes RGB, enables aligned stereo depth, publishes RGB-D and runs synchronization on the host. Compare both copies and validate all parameter names against the installed DepthAI ROS driver version.

Current documented configuration:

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

## 5. Build the ROS package

```bash
cd ~/projects/visual-odometry/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Run the diagnostic node:

```bash
ros2 run oakd_vo camera_diagnostic
```

Run the VO node:

```bash
ros2 run oakd_vo visual_odometry
```

## 6. Synthetic RGB-D integration input

The existing publisher is `tests/synthetic_rgbd_publisher.py`. It publishes RGB, depth and CameraInfo on the same topic names as the VO node. It uses 640×480 images, fx=fy=500, centre=(320,240), constant 5 m depth encoded as `16UC1` millimetres, 50 frames, and a timer currently configured to 4 seconds. Its textured planar scene shifts by about 5 pixels for each nominal 0.05 m lateral step.

Run VO in one terminal and the publisher in another:

**Terminal A**

```bash
cd ~/projects/visual-odometry/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run oakd_vo visual_odometry
```

**Terminal B**

```bash
cd ~/projects/visual-odometry
source /opt/ros/humble/setup.bash
python3 tests/synthetic_rgbd_publisher.py
```

Do not run physical OAK-D driver and the synthetic publisher simultaneously on the same topics.

## 7. What the synthetic publisher does not prove

The test scene is idealized and has constant depth. It does not reproduce a rich 3D underwater environment, real stereo depth noise, camera auto-exposure, motion blur, lighting variation, housing refraction or physical camera calibration. Passing it would demonstrate software integration under controlled conditions, not underwater accuracy.

## 8. Current message-delivery blocker

The publisher and VO code both use sensor-data QoS. RGB/depth stamps are assigned identically. The synchronizer is configured with queue size 10 and a 0.03 second slop. `visual_odometry_node.py` uses `rclpy.spin(node)`.

A previous run produced only a first synchronized callback near synthetic publisher frame 42, despite the node being started before the publisher. In a subsequent run, the complete VO log had no `RECEIVED FRAME` line. `ros2 topic hz` monitors reported irregular and much lower observed rates than the publisher's configured 0.25 Hz. These observations do not yet locate the fault or prove that the publisher failed to generate all messages.

Trace publisher generation, individual RGB reception, individual depth reception, synchronizer pairing, VO callback execution and output publication separately. Do not blindly alter QoS, synchronizer slop, queue size or executor.

## 9. Physical OAK-D checklist for later college validation

When hardware is available, verify:

- Actual driver package/version and launch arguments.
- Actual RGB, depth and CameraInfo topic names.
- RGB and depth image dimensions.
- Image encodings and depth units.
- Depth alignment to RGB.
- RGB rectification and distortion model.
- CameraInfo intrinsics correspond to the published RGB stream.
- Message timestamp synchronization.
- Optical frame IDs and TF tree.
- Depth validity and metric accuracy across the working range.
- Camera calibration with the underwater housing and water interface; air calibration alone is insufficient.
