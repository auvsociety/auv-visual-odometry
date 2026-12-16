# Script catalogue

This catalogue includes the inventoried scripts reported from the working tree. The short role descriptions below are based on filenames and the recorded project history. **They are not a substitute for source-level review:** read each file before relying on details such as function signatures, coordinate conventions, CLI arguments or output filenames.

## `camera/` — initial camera/video work

| File | Likely responsibility | Stage |
|---|---|---|
| `camera/camera_test.py` | Initial camera input test/diagnostic. | Monocular exploration |
| `camera/video_inspection.py` | Inspect video properties and/or frames. | Monocular exploration |

## Root-level utility

| File | Likely responsibility | Stage |
|---|---|---|
| `depth_processor.py` | Historical placeholder; the active implementation is in `ros2_ws/src/oakd_vo/oakd_vo/depth_processor.py`. | Not used by the current OAK-D package |

## `features/` — detection, matching and tracking

| File | Likely responsibility | Stage |
|---|---|---|
| `features/orb_detection.py` | ORB keypoint and descriptor detection. | Monocular/stereo foundation |
| `features/feature_matching.py` | Descriptor matching between images. | Monocular/stereo foundation |
| `features/temporal_tracking.py` | Feature tracking across consecutive frames. | Temporal VO |
| `features/stereo_matching.py` | Stereo correspondence matching. | Stereo VO |
| `features/kitti_features.py` | KITTI-specific feature processing. | KITTI |
| `features/kitti_stereo_matching.py` | KITTI stereo matching/correspondences. | KITTI |
| `features/kitti_stereo_pair.py` | KITTI stereo-pair processing. | KITTI |
| `features/stereo_sgbm.py` | Stereo SGBM disparity/depth processing. | KITTI/stereo |

## `motion/` — geometry, depth and relative motion

| File | Likely responsibility | Stage |
|---|---|---|
| `motion/camera_geometry.py` | Camera projection/back-projection and geometric utilities. | Generic foundation |
| `motion/essential_matrix.py` | Essential-matrix relative motion estimation. | Monocular VO |
| `motion/kitti_essential_matrix.py` | KITTI-specific essential-matrix experiment. | KITTI |
| `motion/kitti_pose.py` | KITTI pose estimation/handling. | KITTI |
| `motion/stereo_depth.py` | Stereo disparity-to-depth computation. | Stereo VO |
| `motion/stereo_pnp.py` | PnP motion from stereo-derived 3D points. | Stereo VO |
| `motion/stereo_reconstruction.py` | Stereo 3D reconstruction. | Stereo VO |

## `odometry/` — VO pipelines and data handling

| File | Likely responsibility | Stage |
|---|---|---|
| `odometry/visual_odometry.py` | Earlier/general VO implementation. Confirm input type and stage from source. | Earlier VO |
| `odometry/visual_odometry_video.py` | VO processing from video input. | Monocular/video |
| `odometry/kitti_data.py` | KITTI images, calibration and pose loading. | KITTI |
| `odometry/kitti_visual_odometry.py` | KITTI-specific VO pipeline. | KITTI |
| `odometry/pose_accumulation.py` | Integrate relative poses into a trajectory. Compare with ROS package `trajectory.py`. | Generic/KITTI |
| `odometry/stereo_visual_odometry.py` | Stereo VO pipeline; associated with ORB stereo route in project history. | KITTI/stereo |
| `odometry/stereo_visual_odometry_sgbm.py` | Stereo VO using SGBM depth. | KITTI/stereo |

## `evaluation/` — metrics, comparisons and diagnostics

| File | Likely responsibility | Stage |
|---|---|---|
| `evaluation/compare_stereo_vo_methods.py` | Compare stereo VO methods and results. | KITTI/stereo |
| `evaluation/kitti_stereo_pnp_test.py` | KITTI stereo PnP experiment. | KITTI |
| `evaluation/kitti_stereo_sgbm_test.py` | KITTI SGBM experiment. | KITTI |
| `evaluation/previous_runs/stereo_visual_odometry_orb_baseline.py` | Archived ORB stereo baseline. Preserve as historical reference unless reviewed. | KITTI/history |
| `evaluation/relative_motion_evaluation.py` | Evaluate relative motion estimates. | Motion evaluation |
| `evaluation/stereo_depth_motion_analysis.py` | Analyze depth statistics versus motion. | Stereo diagnostics |
| `evaluation/stereo_motion_diagnostics.py` | Diagnostic analysis of stereo motion. | Stereo diagnostics |
| `evaluation/stereo_motion_error_analysis.py` | Analyze motion-estimation error. | Stereo evaluation |
| `evaluation/stereo_trajectory_evaluation.py` | Evaluate stereo trajectory against ground truth. | KITTI/stereo |
| `evaluation/trajectory_evaluation.py` | General trajectory evaluation. | VO evaluation |

## `visualization/` — plots and reconstruction views

| File | Likely responsibility | Stage |
|---|---|---|
| `visualization/kitti_comparison.py` | Plot estimated versus ground-truth KITTI results. | KITTI |
| `visualization/kitti_point_cloud.py` | Visualize KITTI point cloud/reconstruction. | KITTI |
| `visualization/kitti_sparse_depth.py` | Visualize sparse depth estimates. | KITTI |
| `visualization/trajectory_3d.py` | Three-dimensional trajectory visualization. | General VO |
| `visualization/trajectory_plot.py` | Trajectory plotting. | General VO |

## `tests/` — dataset checks and synthetic ROS input

| File | Likely responsibility | Stage/status |
|---|---|---|
| `tests/inspect_kitti.py` | Inspect KITTI files, images or calibration. | KITTI utility |
| `tests/test_kitti_loader.py` | Validate KITTI loading; previously reported 51 left, 51 right and 51 GT poses. | KITTI test |
| `tests/synthetic_rgbd_publisher.py` | Publish synthetic RGB, 16UC1 depth and CameraInfo to ROS topics. | OAK-D ROS integration |

## `ros2_ws/src/oakd_vo/` — OAK-D ROS 2 package

| File | Responsibility | Role/status |
|---|---|---|
| `oakd_vo/calibration.py` | `CameraIntrinsics`, CameraInfo conversion and back-projection. | Reusable RGB-D core |
| `oakd_vo/depth_processor.py` | Convert 16UC1 mm / 32FC1 m depth to metres; invalid values and sampling. | Reusable RGB-D core |
| `oakd_vo/feature_tracker.py` | ORB feature tracking between RGB frames. | Reusable RGB-D core |
| `oakd_vo/rgbd_correspondences.py` | Generate 3D previous-frame to 2D current-frame correspondences. | Reusable RGB-D core |
| `oakd_vo/pose_estimator.py` | RGB-D PnP/RANSAC, refinement and reprojection metrics. | Reusable RGB-D core |
| `oakd_vo/trajectory.py` | Camera-to-world pose accumulation. | Reusable RGB-D core |
| `oakd_vo/oakd_camera_node.py` | Camera diagnostic ROS node; executable `camera_diagnostic`. | ROS integration |
| `oakd_vo/visual_odometry_node.py` | Main RGB-D VO ROS node; executable `visual_odometry`. | Primary integration; message delivery unresolved |
| `oakd_vo/__init__.py` | Python package initialization. | Package support |
| `launch/oakd_rgbd.launch.py` | Launch file for OAK-D RGB-D integration. Inspect actual launch arguments before documenting hardware invocation. | ROS launch |
| `config/oakd_rgbd.yaml` | Package copy of OAK-D RGB-D driver parameters. Compare with root configuration. | ROS configuration |
| `test/test_copyright.py` | ROS package copyright/lint test. | Package test |
| `test/test_flake8.py` | Flake8 style test. | Package test |
| `test/test_pep257.py` | PEP257 docstring style test. | Package test |
| `package.xml` | ROS package metadata and dependencies. | Package metadata |
| `setup.py` | Python packaging and console-script registration. | Package metadata |
| `setup.cfg` | Setuptools configuration. | Package metadata |

## Configuration, project docs and root files

| File | Purpose |
|---|---|
| `config/oakd/oakd_rgbd.yaml` | Root OAK-D RGB-D driver configuration. |
| `README.md` | Main repository entry point. |
| `requirements.txt` | Root Python dependencies. |
| `docs/project_overview.md` | Existing project overview; retain and update. |
| `docs/learning_log.md` | Learning/development record, especially useful for the early monocular phase. |
| `docs/technical_notes.md` | Technical decisions and implementation notes. |
| `docs/experiments.md` | Experiment history. |
| `docs/references.md` | External references. |

## Recorded root-level experiment artifacts

The working tree inventory included:

- `kitti_ground_truth.npy`
- `kitti_trajectory.npy`
- `relative_motion_results.npz`
- `stereo_ground_truth.npy`
- `stereo_sgbm_ground_truth.npy`
- `stereo_sgbm_trajectory.npy`
- `stereo_sgbm_vo_results.npz`
- `stereo_trajectory.npy`
- `stereo_vo_results.npz`
- `trajectory.npy`
- `trajectory_test.png`

Measure sizes, inspect keys and identify generating scripts before deciding which artifacts to commit. Preserve key metrics in `testing_and_results.md` even if binary artifacts are not committed.

## Historical backup file

| File | Description | Status |
|---|---|---|
| `odometry/visual_odometry.py.save` | Older backup of `visual_odometry.py`, created before the current implementation was updated. | Historical reference only; do not execute as the active VO script. |
