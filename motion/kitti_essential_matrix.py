
import cv2
import numpy as np

from odometry.kitti_data import KITTIData

# Load dataset
dataset = KITTIData("datasets/KITTI_sequence_2")

# Load consecutive left-camera frames
image1 = dataset.get_left_image(0)
image2 = dataset.get_left_image(1)

# Camera calibration
K = dataset.K

# Detect ORB features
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

# Extract corresponding image coordinates
points1 = np.float32([
    kp1[m.queryIdx].pt for m in good_matches
])

points2 = np.float32([
    kp2[m.trainIdx].pt for m in good_matches
])

# Estimate Essential Matrix using RANSAC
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

# Separate inliers and outliers
inlier_count = int(mask.sum())
outlier_count = len(good_matches) - inlier_count

print("RANSAC inliers:", inlier_count)
print("RANSAC outliers:", outlier_count)

# Visualize geometrically consistent matches
output = cv2.drawMatches(
    image1, kp1,
    image2, kp2,
    good_matches,
    None,
    matchColor=(0, 255, 0),
    singlePointColor=(255, 0, 0),
    matchesMask=mask.ravel().tolist(),
    flags=cv2.DrawMatchesFlags_NOT_DRAW_SINGLE_POINTS
)

cv2.imshow("Essential Matrix - RANSAC Inliers", output)
cv2.waitKey(0)
cv2.destroyAllWindows()
