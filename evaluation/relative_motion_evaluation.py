
import cv2
import numpy as np
import matplotlib.pyplot as plt

from odometry.kitti_data import KITTIData


dataset = KITTIData("datasets/KITTI_sequence_2")

K = dataset.K
orb = cv2.ORB_create(nfeatures=1000)
bf = cv2.BFMatcher(cv2.NORM_HAMMING)

rotation_errors = []
translation_errors = []
match_counts = []
ransac_counts = []
pose_counts = []


def rotation_error_degrees(R_est, R_gt):

    R_error = R_est @ R_gt.T

    cosine = (np.trace(R_error) - 1) / 2
    cosine = np.clip(cosine, -1.0, 1.0)

    return np.degrees(np.arccos(cosine))


def translation_error_degrees(t_est, t_gt):

    t_est = t_est.flatten()
    t_gt = t_gt.flatten()

    t_est = t_est / np.linalg.norm(t_est)
    t_gt = t_gt / np.linalg.norm(t_gt)

    cosine = np.dot(t_est, t_gt)
    cosine = np.clip(cosine, -1.0, 1.0)

    return np.degrees(np.arccos(cosine))


for i in range(len(dataset.left_images) - 1):

    image1 = dataset.get_left_image(i)
    image2 = dataset.get_left_image(i + 1)

    kp1, des1 = orb.detectAndCompute(image1, None)
    kp2, des2 = orb.detectAndCompute(image2, None)

    # Handle missing descriptors
    if des1 is None or des2 is None:
        rotation_errors.append(np.nan)
        translation_errors.append(np.nan)
        match_counts.append(0)
        ransac_counts.append(0)
        pose_counts.append(0)
        continue

    matches = bf.knnMatch(des1, des2, k=2)

    good_matches = []

    for pair in matches:
        if len(pair) == 2:
            m, n = pair

            if m.distance < 0.75 * n.distance:
                good_matches.append(m)

    match_counts.append(len(good_matches))

    if len(good_matches) < 5:
        rotation_errors.append(np.nan)
        translation_errors.append(np.nan)
        ransac_counts.append(0)
        pose_counts.append(0)
        continue

    points1 = np.float32([
        kp1[m.queryIdx].pt for m in good_matches
    ])

    points2 = np.float32([
        kp2[m.trainIdx].pt for m in good_matches
    ])

    E, mask = cv2.findEssentialMat(
        points1,
        points2,
        K,
        method=cv2.RANSAC,
        prob=0.999,
        threshold=1.0
    )

    if E is None or mask is None:
        rotation_errors.append(np.nan)
        translation_errors.append(np.nan)
        ransac_counts.append(0)
        pose_counts.append(0)
        continue

    # Keep one 3x3 Essential Matrix if multiple are returned
    if E.shape[0] > 3:
        E = E[:3, :]

    ransac_mask = mask.copy()
    ransac_counts.append(int(ransac_mask.sum()))

    pose_inliers, R_est, t_est, pose_mask, points_3d = (
        cv2.recoverPose(
            E,
            points1,
            points2,
            K,
            distanceThresh=1000.0,
            mask=ransac_mask
        )
    )

    pose_counts.append(pose_inliers)

    if pose_inliers < 5:
        rotation_errors.append(np.nan)
        translation_errors.append(np.nan)
        continue

    # Ground-truth relative motion
    pose1 = dataset.get_ground_truth(i)
    pose2 = dataset.get_ground_truth(i + 1)

    R1 = pose1[:, :3]
    R2 = pose2[:, :3]

    t1 = pose1[:, 3]
    t2 = pose2[:, 3]

    R_gt = R2.T @ R1
    t_gt = R2.T @ (t1 - t2)

    # Compare estimated motion against ground truth
    rot_error = rotation_error_degrees(R_est, R_gt)

    trans_error = translation_error_degrees(t_est, t_gt)

    rotation_errors.append(rot_error)
    translation_errors.append(trans_error)

    print(
        f"Frame {i:02d} -> {i+1:02d} | "
        f"Matches: {len(good_matches):3d} | "
        f"RANSAC: {int(mask.sum()):3d} | "
        f"Pose: {pose_inliers:3d} | "
        f"Rotation error: {rot_error:6.2f} deg | "
        f"Translation error: {trans_error:6.2f} deg"
    )


rotation_errors = np.array(rotation_errors)
translation_errors = np.array(translation_errors)

# Summary
print("\nRELATIVE MOTION EVALUATION")
print("--------------------------")

print(
    "Valid transitions:",
    np.sum(np.isfinite(rotation_errors)),
    "/",
    len(rotation_errors)
)

print(
    "Mean rotation error:",
    np.nanmean(rotation_errors),
    "degrees"
)

print(
    "Mean translation direction error:",
    np.nanmean(translation_errors),
    "degrees"
)

# Plot rotation error
plt.figure(figsize=(11, 5))

plt.plot(rotation_errors, marker="o")

plt.xlabel("Frame Transition")
plt.ylabel("Rotation Error (degrees)")
plt.title("Relative Rotation Error")
plt.grid(True)
plt.tight_layout()
plt.show()

# Plot translation direction error
plt.figure(figsize=(11, 5))

plt.plot(translation_errors, marker="o")

plt.xlabel("Frame Transition")
plt.ylabel("Translation Direction Error (degrees)")
plt.title("Relative Translation Direction Error")
plt.grid(True)
plt.tight_layout()
plt.show()

# Save diagnostic data
np.savez(
    "evaluation/artifacts/relative_motion_results.npz",
    rotation_errors=rotation_errors,
    translation_errors=translation_errors,
    match_counts=match_counts,
    ransac_counts=ransac_counts,
    pose_counts=pose_counts
)

# Worst transitions
print("\nWORST TRANSLATION ESTIMATES")

valid_indices = np.where(
    np.isfinite(translation_errors)
)[0]

worst = valid_indices[
    np.argsort(translation_errors[valid_indices])[-5:][::-1]
]

for i in worst:
    print(
        f"Transition {i:02d} -> {i+1:02d}: "
        f"{translation_errors[i]:.2f} degrees"
    )
