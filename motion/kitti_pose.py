
import cv2
import numpy as np

from odometry.kitti_data import KITTIData

# Load dataset
dataset = KITTIData("datasets/KITTI_sequence_2")

image1 = dataset.get_left_image(0)
image2 = dataset.get_left_image(1)

K = dataset.K

# ORB feature detection
orb = cv2.ORB_create(nfeatures=1000)

kp1, des1 = orb.detectAndCompute(image1, None)
kp2, des2 = orb.detectAndCompute(image2, None)

# KNN matching
bf = cv2.BFMatcher(cv2.NORM_HAMMING)

matches = bf.knnMatch(des1, des2, k=2)

# Lowe's Ratio Test
good_matches = []

for m, n in matches:
    if m.distance < 0.75 * n.distance:
        good_matches.append(m)

print("Good matches:", len(good_matches))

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
    raise RuntimeError("Essential Matrix estimation failed")

print("RANSAC inliers:", int(mask.sum()))

print("\nPOSE RECOVERY DIAGNOSTICS")
print("Essential Matrix shape:", E.shape)
print("RANSAC mask shape:", mask.shape)
print("RANSAC mask inliers:", int(mask.sum()))
print("Distance threshold: 1000.0")

ransac_mask = mask.copy()

# Recover relative camera pose
pose_inliers, R, t, pose_mask, triangulated_points = cv2.recoverPose(
    E,
    points1,
    points2,
    K,
    distanceThresh=1000.0,
    mask=ransac_mask
)

# Measure pixel displacement of RANSAC inliers
ransac_points1 = points1[mask.ravel() == 1]
ransac_points2 = points2[mask.ravel() == 1]

displacements = np.linalg.norm(
    ransac_points2 - ransac_points1,
    axis=1
)

print("\nPARALLAX ANALYSIS")
print("Median displacement:", np.median(displacements))
print("Mean displacement:", np.mean(displacements))
print("Minimum displacement:", np.min(displacements))
print("Maximum displacement:", np.max(displacements))

print("\nRECOVERED CAMERA MOTION")

print("Pose inliers:", pose_inliers)

print("Pose mask inliers:", int(pose_mask.sum()))


# Visualize RANSAC inliers and pose inliers separately

ransac_matches = [
    m for i, m in enumerate(good_matches)
    if mask[i, 0] == 1
]

pose_matches = [
    m for i, m in enumerate(good_matches)
    if pose_mask[i, 0] == 1
]

ransac_image = cv2.drawMatches(
    image1, kp1,
    image2, kp2,
    ransac_matches,
    None,
    flags=cv2.DrawMatchesFlags_NOT_DRAW_SINGLE_POINTS
)

pose_image = cv2.drawMatches(
    image1, kp1,
    image2, kp2,
    pose_matches,
    None,
    flags=cv2.DrawMatchesFlags_NOT_DRAW_SINGLE_POINTS
)

# Resize visualization windows
ransac_image = cv2.resize(ransac_image, (1000, 350))
pose_image = cv2.resize(pose_image, (1000, 350))

cv2.imshow("RANSAC Inliers - 334", ransac_image)
cv2.imshow("Pose Inliers - 18", pose_image)

cv2.waitKey(0)
cv2.destroyAllWindows()

print("\nRotation matrix:")
print(R)

print("\nTranslation direction:")
print(t)

print("\nTranslation vector magnitude:")
print(np.linalg.norm(t))

# KITTI ground-truth poses
pose1 = dataset.get_ground_truth(0)
pose2 = dataset.get_ground_truth(1)

R1 = pose1[:, :3]
R2 = pose2[:, :3]

t1 = pose1[:, 3]
t2 = pose2[:, 3]

# Convert ground truth to camera-1 -> camera-2 convention
R_gt = R2.T @ R1
t_gt = R2.T @ (t1 - t2)

print("\nGROUND TRUTH RELATIVE MOTION")

print("Rotation:")
print(R_gt)

print("\nTranslation:")
print(t_gt)

print("\nGround-truth translation magnitude:")
print(np.linalg.norm(t_gt))

print("\nGround-truth translation direction:")
print(t_gt / np.linalg.norm(t_gt))
