# Current status and next steps

## Completed or implemented

- Initial monocular camera/video exploration and supporting scripts are present in the repository; exact individual behavior still requires source-level catalogue review.
- KITTI sequence 2 loader and stereo VO experiments have been completed to a level the project owner considers sufficient.
- ORB stereo route and SGBM comparison have recorded metrics in `testing_and_results.md`.
- Reusable OAK-D RGB-D modules exist: calibration, depth conversion, temporal feature tracking, RGB-D correspondence generation, PnP pose estimation and pose accumulation.
- The ROS 2 Python package `oakd_vo` exists and has built successfully with colcon.
- Camera diagnostic and main Visual Odometry executables are registered.
- A synthetic RGB-D ROS publisher exists.
- Individual synthetic algorithm tests have previously been exercised.

## Main unfinished software blocker

Reliable RGB/depth message delivery and execution of synchronized callbacks in `visual_odometry_node.py` have not been demonstrated. Prior outputs show either a first pair only after a long delay or no received image pair, while `ros2 topic hz` monitors observed irregular rates. The root cause remains unknown.

## Required order of work

1. **Trace ROS message path without speculative edits.** Establish whether the publisher generated each frame, whether RGB and depth independently reach the VO process, whether message_filters pairs them, and whether `rgbd_callback` executes. Examine publisher QoS, subscription QoS, timestamps, graph, middleware/domain settings, CPU scheduling and executor/callback behavior only as evidence suggests.
2. **Complete a synthetic end-to-end VO run.** Verify multiple consecutive pairs, tracking, valid depth, 3D–2D correspondences, PnP success/inliers, reprojection RMSE, pose accumulation, `/visual_odometry/path`, `/visual_odometry/pose` and TF.
3. **Consolidate final tests.** Inspect `tests/` and ROS package tests first. Add an integration test only if an equivalent does not already exist. Avoid adding diagnostic scripts that duplicate one-off checks.
4. **Final source/configuration audit.** Verify launch file, driver config, topic names, encoding/units, alignment, rectification assumptions, CameraInfo, frame IDs, package metadata, installation and documentation.
5. **Document software milestone.** Record exact command lines, tested behavior and unresolved hardware-only assumptions.

## Outside current scope

- Physical OAK-D testing (deferred until college access).
- Underwater camera/housing calibration and metric accuracy validation.
- Mapping, loop closure, pose-graph optimization and complete SLAM.
- Further KITTI optimization absent a proven defect.
- Replacing or duplicating existing reusable RGB-D modules.

## Completion criterion for software-only OAK-D VO

The software milestone is complete when the existing ROS package reliably processes multiple consecutive synchronized synthetic RGB-D pairs, produces valid frame-to-frame PnP estimates and accumulated poses, publishes the documented ROS outputs and TF, and has reproducible build/run/test documentation. This milestone does not imply physical camera or underwater validation.
