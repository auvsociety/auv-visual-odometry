# AUV Society — Visual Odometry

**Repository:** [`auvsociety/auv-visual-odometry`](https://github.com/auvsociety/auv-visual-odometry)
**Current target:** OAK-D RGB-D Visual Odometry with ROS 2 Humble
**Development platform:** Ubuntu 22.04 on WSL2, Python 3.10, OpenCV 4.5.4

This repository preserves the development of the AUV Society Visual Odometry project from initial monocular camera/video experiments, through stereo Visual Odometry experiments using KITTI, to the current OAK-D RGB-D ROS 2 integration.

> **Current status:** KITTI stereo VO development and evaluation are considered sufficiently validated for the current stage. The reusable RGB-D algorithm modules have been implemented and individually tested. The OAK-D ROS 2 package builds. The remaining software blocker is reliable RGB/depth message delivery and synchronized callback execution during synthetic end-to-end testing. Physical OAK-D and underwater validation are deferred until hardware access is available at college. This repository currently contains Visual Odometry work, not a completed SLAM system.

## Start here

Read these documents first:

1. [`docs/project_overview_addendum.md`](docs/project_overview_addendum.md) — project objective, scope and architecture.
2. [`docs/development_history.md`](docs/development_history.md) — progression from monocular work to KITTI and OAK-D.
3. [`docs/script_catalog.md`](docs/script_catalog.md) — inventory of scripts in every project folder, including `features/`, `motion/`, `odometry/`, `evaluation/`, `visualization/`, `tests/` and the ROS 2 package.
4. [`docs/oakd_rgbd_guide.md`](docs/oakd_rgbd_guide.md) — ROS 2 package layout, dependencies, topics, build and run procedures.
5. [`docs/testing_and_results.md`](docs/testing_and_results.md) — completed tests, KITTI metrics and current integration observations.
6. [`docs/current_status_and_next_steps.md`](docs/current_status_and_next_steps.md) — confirmed pending work and out-of-scope items.
7. [`AGENTS.md`](AGENTS.md) — instructions for AI coding assistants and human contributors.

## Repository layout

```text
.
├── README.md
├── AGENTS.md
├── .gitignore
├── requirements.txt
├── camera/                         # initial camera and video experiments
├── config/oakd/                    # OAK-D RGB-D driver configuration
├── datasets/                       # local datasets; raw data is not committed by default
├── docs/                           # project history, architecture, script catalogue and guides
├── evaluation/                     # evaluation and diagnostics for VO experiments
├── features/                       # feature detection, matching and tracking
├── motion/                         # camera geometry, depth, motion and pose estimation
├── odometry/                       # monocular/stereo VO pipelines and data handling
├── ros2_ws/src/oakd_vo/            # OAK-D RGB-D ROS 2 package
├── tests/                          # dataset checks and synthetic RGB-D publisher
└── visualization/                  # trajectories, KITTI comparisons and point clouds
```

The detailed catalogue lists each currently inventoried script. The role summaries are based on filenames and project history until the implementation of each file has been source-audited; source code is authoritative.

## Environment

Known development environment:

- Windows host with WSL2
- Ubuntu 22.04
- ROS 2 Humble
- Python 3.10.12
- OpenCV 4.5.4
- NumPy 1.21.5

Install root Python dependencies where appropriate:

```bash
cd ~/projects/visual-odometry
python3 -m pip install -r requirements.txt
```

Build the ROS 2 package:

```bash
cd ~/projects/visual-odometry/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Run the package executables:

```bash
ros2 run oakd_vo camera_diagnostic
ros2 run oakd_vo visual_odometry
```

For synthetic ROS RGB-D input, use a separate terminal:

```bash
cd ~/projects/visual-odometry
source /opt/ros/humble/setup.bash
python3 tests/synthetic_rgbd_publisher.py
```

Do not run the synthetic publisher and physical OAK-D driver simultaneously on the same topics.

## Default OAK-D topics

| Purpose | Topic |
|---|---|
| RGB image | `/oak/rgb/image_raw` |
| Depth image | `/oak/stereo/image_raw` |
| RGB CameraInfo | `/oak/rgb/camera_info` |
| Estimated path | `/visual_odometry/path` |
| Estimated pose | `/visual_odometry/pose` |

The current implementation assumes rectified RGB and depth aligned to RGB. Verify image geometry, encoding, units, CameraInfo, timestamps and frame IDs on physical hardware before relying on metric results.

## Data and publication policy

The local development tree includes approximately 25 MB of KITTI sequence data and a 72 MB laptop video, plus Windows metadata sidecars. Do not publish these automatically. Check dataset redistribution rights and the AUV Society's data policy first. Prefer documenting how to obtain datasets separately. Generated ROS `build/`, `install/`, `log/`, Python caches and local environment files must not be committed.

Small `.npy`, `.npz` and `.png` experiment artifacts should be reviewed for size, provenance and usefulness before inclusion. Preserve the recorded evaluation results in documentation even if large generated artifacts are excluded.

## Scope boundary

The present milestone is Visual Odometry. Mapping, loop closure, pose-graph optimization and a full SLAM system are future work. Physical camera validation and underwater calibration are deferred until the developer has access to the OAK-D at college.
