import cv2
import numpy as np

from odometry.kitti_data import KITTIData


# --------------------------------------------------
# 1. LOAD DATASET
# --------------------------------------------------

dataset = KITTIData("datasets/KITTI_sequence_2")

K = dataset.K

orb = cv2.ORB_create(nfeatures=1000)
bf = cv2.BFMatcher(cv2.NORM_HAMMING)


# --------------------------------------------------
# 2. INITIALIZE CAMERA POSE
# --------------------------------------------------

R_world_camera = np.eye(3)

camera_position = np.zeros((3, 1))

trajectory = [camera_position.flatten()]

ground_truth_trajectory = [
    dataset.get_ground_truth(0)[:, 3]
]


# --------------------------------------------------
# 3. PROCESS CONSECUTIVE FRAMES
# --------------------------------------------------

for i in range(len(dataset.left_images) - 1):

    image1 = dataset.get_left_image(i)
    image2 = dataset.get_left_image(i + 1)

    # Detect features
    kp1, des1 = orb.detectAndCompute(image1, None)
    kp2, des2 = orb.detectAndCompute(image2, None)

    if des1 is None or des2 is None:
        print(f"Frame {i}: No descriptors")
        trajectory.append(camera_position.flatten())
        ground_truth_trajectory.append(
            dataset.get_ground_truth(i + 1)[:, 3]
        )
        continue

    # Feature matching
    matches = bf.knnMatch(des1, des2, k=2)

    good_matches = []

    for pair in matches:
        if len(pair) == 2:
            m, n = pair
            if m.distance < 0.75 * n.distance:
                good_matches.append(m)

    if len(good_matches) < 5:
        print(f"Frame {i}: Not enough matches")
        trajectory.append(camera_position.flatten())
        ground_truth_trajectory.append(
            dataset.get_ground_truth(i + 1)[:, 3]
        )
        continue

    # Extract matching coordinates
    points1 = np.float32([
        kp1[m.queryIdx].pt for m in good_matches
    ])

    points2 = np.float32([
        kp2[m.trainIdx].pt for m in good_matches
    ])

    # Essential Matrix estimation
    E, mask = cv2.findEssentialMat(
        points1,
        points2,
        K,
        method=cv2.RANSAC,
        prob=0.999,
        threshold=1.0
    )

    if E is None or mask is None:
        print(f"Frame {i}: Essential Matrix failed")
        trajectory.append(camera_position.flatten())
        ground_truth_trajectory.append(
            dataset.get_ground_truth(i + 1)[:, 3]
        )
        continue

    # Preserve original RANSAC mask
    ransac_mask = mask.copy()

    # Recover relative camera pose
    pose_inliers, R, t, pose_mask, triangulated_points = (
        cv2.recoverPose(
            E,
            points1,
            points2,
            K,
            distanceThresh=1000.0,
            mask=ransac_mask
        )
    )

    if pose_inliers < 5:
        print(f"Frame {i}: Too few pose inliers")
        trajectory.append(camera_position.flatten())
        ground_truth_trajectory.append(
            dataset.get_ground_truth(i + 1)[:, 3]
        )
        continue

    # --------------------------------------------------
    # 4. ACCUMULATE CAMERA MOVEMENT
    # --------------------------------------------------

    # Update position using previous orientation
    camera_position = camera_position - (
        R_world_camera @ R.T @ t
    )

    # Update camera orientation
    R_world_camera = R_world_camera @ R.T

    trajectory.append(camera_position.flatten())

    # Store KITTI ground-truth camera position
    gt_pose = dataset.get_ground_truth(i + 1)
    ground_truth_trajectory.append(gt_pose[:, 3])

    print(
        f"Frame {i + 1:02d} | "
        f"Matches: {len(good_matches):3d} | "
        f"RANSAC: {int(mask.sum()):3d} | "
        f"Pose: {pose_inliers:3d} | "
        f"Position: {camera_position.flatten().round(3)}"
    )


# --------------------------------------------------
# 5. SAVE TRAJECTORIES
# --------------------------------------------------

trajectory = np.array(trajectory)
ground_truth_trajectory = np.array(
    ground_truth_trajectory
)

np.save("evaluation/artifacts/kitti_trajectory.npy", trajectory)

np.save(
    "evaluation/artifacts/kitti_ground_truth.npy",
    ground_truth_trajectory
)

print("\nVISUAL ODOMETRY COMPLETED")

print("Estimated trajectory shape:", trajectory.shape)

print(
    "Ground-truth trajectory shape:",
    ground_truth_trajectory.shape
)

print("Final estimated position:", trajectory[-1])

print("Final ground-truth position:",
      ground_truth_trajectory[-1])

print("\nTrajectories saved successfully.")
