# AUV Society — Visual Odometry

**Repository:** [`auvsociety/auv-visual-odometry`](https://github.com/auvsociety/auv-visual-odometry)
**Current target:** OAK-D RGB-D Visual Odometry with ROS 2 Humble
**Development platform:** Ubuntu 22.04 (WSL2), Python 3.10.12, OpenCV 4.5.4, NumPy 1.21.5

This repository preserves the progression of the AUV Society Visual Odometry project from initial monocular camera/video experiments, through KITTI stereo Visual Odometry validation, to the OAK-D RGB-D ROS 2 Humble integration.

> **Current status:** The **software-only OAK-D RGB-D Visual Odometry milestone is complete** under controlled synthetic testing (50/50 frames received and processed with CycloneDDS + loopback + raised UDP buffers on WSL2; live `/visual_odometry/pose`, `/visual_odometry/path`, and TF verified; 7/7 tests passing in `tests/test_oakd_vo_pipeline.py`). Physical OAK-D validation and underwater optical calibration are pending campus hardware access. Full SLAM (mapping, loop closure, pose-graph optimization) is out of scope for this milestone.

## Quick start (clone, build, test)

### 1. Root Python dependencies

```bash
cd ~/projects/visual-odometry
python3 -m pip install -r requirements.txt
```

### 2. Build the ROS 2 package

```bash
cd ~/projects/visual-odometry/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

### 3. Run the automated RGB-D pipeline tests (no camera needed)

```bash
cd ~/projects/visual-odometry
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
python3 tests/test_oakd_vo_pipeline.py
```

### 4. Run end-to-end synthetic RGB-D VO

On WSL2, install CycloneDDS once (`sudo apt install -y ros-humble-rmw-cyclonedds-cpp`), raise UDP socket buffers (see [`docs/oakd_rgbd_guide.md`](docs/oakd_rgbd_guide.md)), and run both nodes with `ROS_LOCALHOST_ONLY=1` and `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`:

**Terminal A — VO node**

```bash
sudo sysctl -w net.core.rmem_max=26214400 net.core.rmem_default=26214400 \
  net.core.wmem_max=26214400 net.core.wmem_default=26214400 \
  net.core.netdev_max_backlog=5000

cd ~/projects/visual-odometry/ros2_ws
export ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run oakd_vo visual_odometry
```

**Terminal B — synthetic RGB-D publisher (1.0 Hz, 50 frames)**

```bash
cd ~/projects/visual-odometry
export ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
source /opt/ros/humble/setup.bash
python3 tests/synthetic_rgbd_publisher.py
```

**Diagnostic node (optional)**

```bash
ros2 run oakd_vo camera_diagnostic
```

Do not run the synthetic publisher and the physical OAK-D driver simultaneously on the same topics.

## Default OAK-D topics

| Purpose | Topic |
|---|---|
| RGB image | `/oak/rgb/image_raw` |
| Depth image | `/oak/stereo/image_raw` |
| RGB CameraInfo | `/oak/rgb/camera_info` |
| Estimated path | `/visual_odometry/path` |
| Estimated pose | `/visual_odometry/pose` |
| TF transform | `odom` → camera frame (`oak_rgb_camera_optical_frame` in synthetic test) |

The implementation assumes rectified RGB images and depth aligned to RGB. Verify driver topics, encoding, units, calibration, timestamps, and frame IDs on physical hardware before relying on metric results.

## Start here (documentation)

1. [`docs/oakd_rgbd_guide.md`](docs/oakd_rgbd_guide.md) — ROS 2 package layout, WSL2 DDS tuning, run commands, and college hardware checklist.
2. [`docs/current_status_and_next_steps.md`](docs/current_status_and_next_steps.md) — completed software milestone and next physical-hardware tasks.
3. [`docs/testing_and_results.md`](docs/testing_and_results.md) — KITTI metrics, WSL2 DDS root-cause diagnosis, 50-frame synthetic VO results, and pipeline test results.
4. [`docs/project_overview_addendum.md`](docs/project_overview_addendum.md) — project objective, scope, and architecture.
5. [`docs/development_history.md`](docs/development_history.md) — progression from monocular work to KITTI and OAK-D.
6. [`docs/script_catalog.md`](docs/script_catalog.md) — inventory of scripts across project folders.
7. [`AGENTS.md`](AGENTS.md) — guidelines for contributors and AI assistants.

## Repository layout

```text
.
├── README.md
├── AGENTS.md
├── .gitignore
├── requirements.txt
├── camera/                         # initial monocular camera/video experiments
├── config/oakd/                    # reference copy of OAK-D RGB-D driver config
├── datasets/                       # local datasets (raw data ignored by git)
├── docs/                           # history, ROS 2 guide, results, status
├── evaluation/                     # KITTI evaluation scripts and saved runs
├── features/                       # monocular & KITTI feature detection/matching
├── motion/                         # monocular & KITTI geometry/depth/PnP modules
├── odometry/                       # monocular & KITTI stereo VO pipelines
├── ros2_ws/src/oakd_vo/            # OAK-D RGB-D ROS 2 Humble package
├── tests/                          # KITTI checks, synthetic publisher, OAK-D pipeline test
└── visualization/                  # 2D/3D trajectory and KITTI plotting helpers
```

Note: `ros2_ws/src/oakd_vo/config/oakd_rgbd.yaml` is the copy loaded by `oakd_rgbd.launch.py` (`config/oakd/oakd_rgbd.yaml` is kept identical as a top-level reference). Root `depth_processor.py` is a historical placeholder; active code lives in `ros2_ws/src/oakd_vo/oakd_vo/depth_processor.py`.

## Data and scope policy

- Raw datasets (`datasets/*` except `README.md`/`.gitkeep`), videos (`*.mp4`, `*.avi`), ROS bags (`*.bag`), ROS build artifacts (`build/`, `install/`, `log/`), editor backups (`*.save`), and Windows metadata sidecars are excluded via `.gitignore`.
- Current milestone scope is **Visual Odometry only**. Mapping, loop closure, pose-graph optimization, and full SLAM belong to a later stage.