# Testing and recorded results

## KITTI sequence 2

Known data: 51 stereo pairs, 51 ground-truth poses, 376×1241 images, fx=fy=718.856, cx=607.1928, cy=185.2157, baseline≈0.5371657189 m.

### ORB stereo depth/matching

- ORB features: 2000.
- Ratio threshold: 0.75.
- Vertical error tolerance: 2 px.
- Minimum disparity: 1 px.
- Initial depth limits: 0.5–80 m.
- Keypoints: 1924/1930.
- Ratio matches: 1026.
- Valid stereo matches: 926.
- Mean vertical error: 0.439 px.
- Median disparity: 8.64 px.
- Valid 3D points: 626.
- Mean depth: 41.37 m; median depth: 35.1 m.
- At 150 m maximum depth: 862 valid points.

### ORB stereo VO

- PnP success: 50/50 transitions.
- Mean ATE: 2.1947.
- ATE RMSE: 2.7131.
- Final ATE: 4.8981.
- Mean direction error: 1.461°.
- Mean PnP inliers: 199.7.
- Mean correspondences: 256.36.

### SGBM comparison

- Disparities: 128; block size: 5.
- Valid disparity pixels: 84.62%.
- Valid SGBM depth points: 720.
- ORB depth points: 626.
- Common points: 580.
- Mean ATE: 2.1646.
- ATE RMSE: 2.5392.
- Final ATE: 4.4366.
- Mean translation error: 9.7753%.
- Mean direction error: 1.107°.
- Mean PnP inliers: 393.82.
- Mean correspondences: 501.14.

These were recorded project results and were judged good enough to proceed to OAK-D. Do not restart tuning without a demonstrated need.

## Individual RGB-D algorithm tests

Earlier synthetic checks recorded:

- Calibration/depth sample: centre depth 2.0 m; derived disparity 18.75 px; back-projected sample `(0.4, 0.2, 2.0)` m.
- Feature tracking: approximately 577 point pairs, median shift `[-8, 5]` px.
- RGB-D PnP: 95 inliers, RMSE≈0.274 px, rotation error≈0.000506, translation error≈0.00118, camera position error≈0.00116.
- Trajectory accumulation test ended near `[-0.4729, 0.1463, 0.0]`.

These checks validate individual synthetic algorithm behavior only; they do not demonstrate a reliable complete ROS message pipeline or physical-camera accuracy.

## ROS package build

`colcon build --symlink-install` previously completed successfully for `oakd_vo`.

This confirms package build success, not end-to-end runtime reliability.

## Synthetic ROS delivery observations

The synthetic publisher has `create_timer(4.0, self.publish_frame)`, publishes RGB, depth and CameraInfo per frame, assigns the same timestamp to RGB and depth, and increments the frame index after publication.

In one recorded run, VO started near timestamp 1797318496, CameraInfo arrived near 1797318504, but the first and only callback shown in the complete VO terminal output had timestamp near 1797318672 (approximately publisher frame 42). It initialized tracking but had no second pair for pose estimation.

In a later run, the complete VO log showed initialization and CameraInfo but no received image pair. Separate `ros2 topic hz` monitors observed highly irregular intervals and averages around 0.045–0.058 Hz for RGB and 0.031–0.056 Hz for depth. `ros2 topic hz` sees traffic from its own monitor subscription and cannot by itself establish source generation rate or the point of loss.

Root cause remains unknown. QoS profiles appeared compatible in an earlier `ros2 topic info --verbose` check: BEST_EFFORT and VOLATILE for publisher and subscriber. Avoid claiming a confirmed DDS, WSL or message_filters defect until targeted evidence identifies it.
