# Contribution instructions for AI coding agents

This is an existing AUV Society Visual Odometry project. Read `README.md` and the relevant `docs/` pages before making changes. The current source tree is the source of truth; do not infer exact implementation details from filenames alone.

## Preserve the existing project

1. Do not rebuild the project from scratch.
2. Do not delete or rename historical monocular or KITTI scripts just because the current target is OAK-D.
3. Do not restart KITTI optimization unless a concrete defect is demonstrated.
4. Reuse the existing OAK-D RGB-D modules under `ros2_ws/src/oakd_vo/oakd_vo/`: `calibration.py`, `depth_processor.py`, `feature_tracker.py`, `rgbd_correspondences.py`, `pose_estimator.py`, and `trajectory.py`.
5. Keep ROS-specific integration in `visual_odometry_node.py`; do not duplicate the vision algorithms in another ROS node.
6. Keep KITTI-specific, OAK-D-specific and generic reusable functionality clearly distinguished.

## Coordinate and validation conventions

- Current PnP convention: `P_current = R @ P_previous + t`.
- Camera centre in previous-camera coordinates: `-R.T @ t`.
- Pose accumulation uses camera-to-world updates: `T_world_current = T_world_previous @ inverse(T_current_previous)`.
- Do not alter these conventions without tracing all callers and adding a targeted test.
- Distinguish unit tests, synthetic pipeline tests, live camera tests and underwater validation. Passing one does not imply passing the others.
- A `ros2 topic hz` report measures frequency observed by that monitor subscriber; it does not, by itself, prove publisher generation rate or locate message loss.

## Current known blocker

The main unfinished software issue is irregular or absent RGB/depth pair delivery to the `message_filters.ApproximateTimeSynchronizer` callback during synthetic ROS 2 runs. QoS profiles were inspected and appeared compatible; RGB/depth messages were stamped equally; the synchronizer uses queue size 10 and default slop 0.03 seconds; the node uses `rclpy.spin(node)`. The root cause is not established.

Trace each stage separately: publisher generation, individual RGB subscription, individual depth subscription, synchronizer pairing, registered callback, RGB-D processing and output publication. Do not change QoS, queue size, slop or executor settings speculatively.

## Workflow

1. Inspect `git status`, the tree, `.gitignore`, and relevant source files before editing.
2. Inspect callers, inputs, outputs, units and coordinate conventions before changing code.
3. Make the smallest justified change.
4. Run only tests that resolve a stated uncertainty; do not repeat already validated KITTI experiments.
5. Update `docs/script_catalog.md`, `docs/testing_and_results.md` and `docs/current_status_and_next_steps.md` when their contents change.
6. Record exact commands and observed outcomes.
7. Do not claim physical OAK-D or underwater validation until it has actually happened.
8. Do not add raw datasets, local videos, credentials, Python caches, ROS build products or OS metadata files without explicit review.

## Developer preferences

Use complete, copyable terminal commands and identify the working directory. Explain why a test is necessary and what its possible outcomes mean. Avoid loops of speculative testing and avoid asking for information already present in the repository or project notes.
