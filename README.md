# AUV Society — OAK-D Visual Odometry

**Repository:** [`auvsociety/auv-visual-odometry`](https://github.com/auvsociety/auv-visual-odometry)  
**Primary target:** OAK-D RGB-D Visual Odometry on ROS 2 Humble  
**Supported dev environments:** Native Ubuntu 22.04 (Dual-Boot / onboard AUV PC) and Ubuntu 22.04 on WSL2  
**Recorded versions:** Python 3.10.12, OpenCV 4.5.4, NumPy 1.21.5

This repository implements the AUV Society's **OAK-D RGB-D Visual Odometry** pipeline in ROS 2 Humble (`ros2_ws/src/oakd_vo/`). Earlier monocular camera experiments and KITTI stereo benchmarks are preserved in the repo for background and validation, with their saved outputs grouped under `evaluation/artifacts/`.

> **Current status:** The **software-only OAK-D RGB-D Visual Odometry milestone is complete** under controlled synthetic testing (50/50 frames delivered and processed at 1.0 Hz, live `/visual_odometry/pose`, `/visual_odometry/path`, and TF verified, and 7/7 tests passing in `tests/test_oakd_vo_pipeline.py`). Physical OAK-D validation and underwater optical calibration are pending campus hardware access. Full SLAM (mapping, loop closure, pose-graph optimization) is out of scope for this milestone.

---

## OAK-D ROS 2 Quick Start

Replace `~/projects/visual-odometry` below with the path where you cloned the repo.

### 1. Build the `oakd_vo` package (all platforms)

```bash
cd ~/projects/visual-odometry/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

*(Install root Python packages with `python3 -m pip install -r requirements.txt` only if you also plan to run the standalone KITTI/plotting scripts; `oakd_vo` itself uses `python3-numpy` and `python3-opencv`.)*

### 2. Run the automated pipeline tests (no camera required, all platforms)

```bash
cd ~/projects/visual-odometry
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
python3 tests/test_oakd_vo_pipeline.py
```

### 3. Run the synthetic RGB-D integration test

Choose the block matching your system. Do **not** run the synthetic publisher and physical OAK-D driver at the same time.

#### Option A — Native Ubuntu 22.04 (Dual-Boot / standard Linux)

Dual-boot Ubuntu generally works with standard ROS 2 commands and does not usually need the WSL2 loopback or socket workarounds.

**Terminal A — VO node**

```bash
cd ~/projects/visual-odometry/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run oakd_vo visual_odometry
```

**Terminal B — synthetic RGB-D publisher (1.0 Hz, 50 frames)**

```bash
cd ~/projects/visual-odometry
source /opt/ros/humble/setup.bash
python3 tests/synthetic_rgbd_publisher.py
```

**Optional diagnostic node (instead of or alongside VO)**

```bash
ros2 run oakd_vo camera_diagnostic
```

*(If uncompressed image topics ever drop frames on native Ubuntu, see the CycloneDDS + UDP buffer troubleshooting note in [`docs/oakd_rgbd_guide.md`](docs/oakd_rgbd_guide.md).)*

#### Option B — WSL2 (Ubuntu 22.04 on Windows)

WSL2's virtual network interface and default `212992` B kernel socket buffer caused heavy RGB-D frame drops under default FastDDS during testing. Install CycloneDDS once:

```bash
sudo apt update && sudo apt install -y ros-humble-rmw-cyclonedds-cpp
```

Raise kernel UDP buffers in each WSL2 session (WSL2 usually resets `sysctl -w` on restart; see [`docs/oakd_rgbd_guide.md`](docs/oakd_rgbd_guide.md) to persist them):

```bash
sudo sysctl -w \
  net.core.rmem_max=26214400 \
  net.core.rmem_default=26214400 \
  net.core.wmem_max=26214400 \
  net.core.wmem_default=26214400 \
  net.core.netdev_max_backlog=5000
```

Then run both nodes with `ROS_LOCALHOST_ONLY=1` and `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`:

**Terminal A — VO node**

```bash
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

### 4. Physical OAK-D launch (college hardware testing)

```bash
cd ~/projects/visual-odometry/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch oakd_vo oakd_rgbd.launch.py
```

In a second sourced terminal, verify streams with `ros2 run oakd_vo camera_diagnostic` before running `ros2 run oakd_vo visual_odometry`. Leave `ROS_LOCALHOST_ONLY` unset when viewing topics or RViz2 from a second laptop on the AUV network.

---

## Default OAK-D Topics

| Purpose | Topic / Frame |
|---|---|
| RGB image | `/oak/rgb/image_raw` |
| Depth image | `/oak/stereo/image_raw` |
| RGB CameraInfo | `/oak/rgb/camera_info` |
| Estimated path | `/visual_odometry/path` |
| Estimated pose | `/visual_odometry/pose` |
| TF transform | `odom` → camera frame (`oak_rgb_camera_optical_frame` in synthetic test) |

The node assumes rectified RGB images and depth aligned to RGB. Verify driver topic names, encoding, units, calibration, timestamps, and frame IDs on the physical camera before relying on metric results.

---

## Documentation Guide

1. [`docs/oakd_rgbd_guide.md`](docs/oakd_rgbd_guide.md) — OAK-D ROS 2 architecture, topics/QoS, Dual-Boot vs. WSL2 run guides, and college hardware checklist.
2. [`docs/current_status_and_next_steps.md`](docs/current_status_and_next_steps.md) — completed software milestone and next hardware tasks.
3. [`docs/testing_and_results.md`](docs/testing_and_results.md) — automated tests, 50-frame synthetic VO results, WSL2 transport diagnosis, and KITTI baselines.
4. [`docs/project_overview_addendum.md`](docs/project_overview_addendum.md) — project objective, architecture, and supported environments.
5. [`docs/development_history.md`](docs/development_history.md) — progression from monocular prototypes to KITTI validation and OAK-D.
6. [`docs/script_catalog.md`](docs/script_catalog.md) — inventory of scripts across project folders.

---

## Repository Layout

```text
.
├── README.md
├── .gitignore
├── requirements.txt
├── ros2_ws/src/oakd_vo/            # PRIMARY: OAK-D RGB-D ROS 2 Humble package
├── config/oakd/                    # Reference copy of OAK-D RGB-D driver config
├── tests/                          # OAK-D pipeline test, synthetic publisher, KITTI loader checks
├── docs/                           # Guides, test results, status, and history
├── visualization/                  # 2D/3D trajectory and KITTI plotting helpers
├── evaluation/                     # KITTI analysis scripts + artifacts/ (.npy/.npz/.png) + previous_runs/
├── features/                       # Background: monocular & KITTI feature scripts
├── motion/                         # Background: monocular & KITTI geometry/depth/PnP scripts
├── odometry/                       # Background: monocular & KITTI stereo VO pipelines
├── camera/                         # Background: initial webcam/video inspection scripts
└── datasets/                       # Local datasets (raw data excluded by .gitignore)
```

- `ros2_ws/src/oakd_vo/config/oakd_rgbd.yaml` is the config file loaded by `oakd_rgbd.launch.py` (`config/oakd/oakd_rgbd.yaml` is kept identical as a top-level reference).
- Saved monocular/KITTI `.npy`, `.npz`, and `.png` outputs live in `evaluation/artifacts/` (with frozen baseline copies in `evaluation/previous_runs/`). Run those legacy scripts from the repo root so relative paths resolve.

## Background & Scope

- **Why monocular and KITTI folders exist:** They were used to prototype and validate ORB tracking, stereo depth, PnP/RANSAC, and pose accumulation before building the `oakd_vo` ROS 2 package.
- **Data policy:** Raw datasets (`datasets/*` except `README.md`/`.gitkeep`), videos (`*.mp4`, `*.avi`), ROS bags (`*.bag`), ROS build folders (`build/`, `install/`, `log/`), editor backups (`*.save`), and Windows metadata sidecars are ignored by Git.
- **Scope boundary:** Current milestone scope is **Visual Odometry only**. Mapping, loop closure, pose-graph optimization, and full SLAM belong to a later stage.