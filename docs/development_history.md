# Development history

## 1. Initial monocular camera/video stage

The project began with camera and video exploration. WSL initially did not expose `/dev/video*`, so laptop video was used. The inventory includes `camera/camera_test.py`, `camera/video_inspection.py`, `features/orb_detection.py`, `features/feature_matching.py`, `features/temporal_tracking.py`, `motion/essential_matrix.py`, `motion/camera_geometry.py`, `odometry/visual_odometry.py` and `odometry/visual_odometry_video.py`. Their exact role and sequence must be confirmed by reading each source file and the original `docs/learning_log.md`, `docs/experiments.md` and `docs/technical_notes.md`. Do not infer more than the source shows.

Known video: `datasets/laptop_test.mp4.mp4`, 1920×1080, ~29.57 FPS, 996 frames, ~33.68 s.

## 2. KITTI stereo Visual Odometry

Sequence: `datasets/KITTI_sequence_2`, containing 51 left/right images and 51 poses. Calibration: fx=fy=718.856, cx=607.1928, cy=185.2157, baseline≈0.5371657189 m.

The ORB stereo route used about 2000 ORB features, 0.75 ratio threshold, 2-pixel vertical tolerance, minimum disparity 1 pixel, initial depth range 0.5–80 m. Results recorded in project history: 1924/1930 keypoints, 1026 ratio matches, 926 valid stereo matches, mean vertical error 0.439 px, median disparity 8.64 px, 626 valid 3D points (mean depth≈41.37 m; median≈35.1 m). With 150 m maximum depth, 862 points were obtained.

ORB stereo VO: 50/50 successful PnP transitions, mean ATE≈2.1947, ATE RMSE≈2.7131, final ATE≈4.8981, mean direction error≈1.461°, mean PnP inliers≈199.7, mean correspondences≈256.36.

A second Stereo SGBM depth route used 128 disparities and block size 5. SGBM valid disparity coverage was≈84.62%; 720 valid SGBM depths vs 626 ORB depths, 580 common points. SGBM VO: mean ATE≈2.1646, RMSE≈2.5392, final ATE≈4.4366, mean translation error≈9.7753%, mean direction error≈1.107°, mean PnP inliers≈393.82, mean correspondences≈501.14.

The project owner considered KITTI validation sufficient and moved to OAK-D. Do not restart KITTI tuning without an identified defect.

## 3. OAK-D RGB-D stage

The selected architecture is RGB-D: OAK-D publishes RGB and its stereo-derived depth; the host uses the depth map directly. No host-side SGBM is required for this pipeline. Reusable modules were placed in the ROS Python package and integrated through `visual_odometry_node.py`.

A synthetic ROS publisher creates 640×480 RGB and 16UC1 depth at 5 m, using fx=fy=500 and cx=320, cy=240. It generates 50 frames at a configured 4-second timer, with nominal lateral movement of 0.05 m per generated frame. This is a simplified planar/constant-depth scene, not a realistic underwater scene.

Individual tests previously exercised depth conversion/back-projection, feature tracking, RGB-D PnP and trajectory accumulation. The ROS package built successfully. However, the complete ROS image delivery and synchronized callback path remains unreliable and is not yet considered finished.
