
import cv2
import numpy as np

from odometry.kitti_data import KITTIData
from features.stereo_matching import match_stereo_features
from features.temporal_tracking import match_temporal_features
from motion.stereo_depth import disparity_to_depth
from motion.stereo_pnp import estimate_stereo_pose


# --------------------------------------------------
# 1. LOAD CONSECUTIVE STEREO FRAMES
# --------------------------------------------------

dataset = KITTIData("datasets/KITTI_sequence_2")

left0 = dataset.get_left_image(0)
right0 = dataset.get_right_image(0)
left1 = dataset.get_left_image(1)

P0 = dataset.P0
P1 = dataset.P1

K = P0[:, :3]

fx = K[0, 0]
fy = K[1, 1]
cx = K[0, 2]
cy = K[1, 2]

baseline = abs(P1[0, 3] / P1[0, 0])


# --------------------------------------------------
# 2. RECONSTRUCT 3D POINTS FROM FRAME 0 STEREO PAIR
# --------------------------------------------------

(
    kp_left0,
    kp_right0,
    stereo_matches,
    disparities,
    vertical_errors,
    ratio_count
) = match_stereo_features(left0, right0)

depths = disparity_to_depth(
    disparities,
    fx,
    baseline
)

# Initial working depth range
valid_depth = (
    np.isfinite(depths)
    & (depths >= 0.5)
    & (depths <= 80.0)
)

# Map each frame-0 left feature index to its 3D point
points_3d_by_index = {}

for match, depth, valid in zip(
    stereo_matches, depths, valid_depth
):

    if not valid:
        continue

    u, v = kp_left0[match.queryIdx].pt

    X = (u - cx) * depth / fx
    Y = (v - cy) * depth / fy
    Z = depth

    points_3d_by_index[match.queryIdx] = [X, Y, Z]


# --------------------------------------------------
# 3. TEMPORAL MATCHING: LEFT FRAME 0 -> LEFT FRAME 1
# --------------------------------------------------

kp0, kp1, temporal_matches = match_temporal_features(
    left0,
    left1
)

print("\nSTEREO PNP INPUT")
print("----------------")
print("Stereo matches:", len(stereo_matches))
print("Valid 3D points:", len(points_3d_by_index))
print("Temporal matches:", len(temporal_matches))


# --------------------------------------------------
# 4. BUILD 3D-2D CORRESPONDENCES
# --------------------------------------------------

object_points = []
image_points = []
corresponding_matches = []

used_indices = set()

for match in temporal_matches:

    idx0 = match.queryIdx
    idx1 = match.trainIdx

    if idx0 not in points_3d_by_index:
        continue

    if idx0 in used_indices:
        continue

    object_points.append(points_3d_by_index[idx0])
    image_points.append(kp1[idx1].pt)

    corresponding_matches.append(match)
    used_indices.add(idx0)


object_points = np.asarray(object_points, dtype=np.float32)
image_points = np.asarray(image_points, dtype=np.float32)

print("3D-2D correspondences:", len(object_points))


# --------------------------------------------------
# 5. ESTIMATE RELATIVE CAMERA POSE
# --------------------------------------------------

success, R, t, inliers, errors = estimate_stereo_pose(
    object_points,
    image_points,
    K,
    reprojection_error=2.0
)

if not success:
    raise RuntimeError("Stereo PnP failed!")

inlier_matches = [
    corresponding_matches[i]
    for i in inliers.ravel()
]

print("\nSTEREO PNP RESULTS")
print("------------------")

print("PnP inliers:", len(inliers))
print("Inlier ratio:",
      round(len(inliers) / len(object_points), 3))

print("\nRotation:")
print(R)

print("\nTranslation (metres):")
print(t.ravel())

print("Translation magnitude:",
      round(np.linalg.norm(t), 4), "m")

print("\nReprojection error:")
print("Mean:", round(float(np.mean(errors)), 3), "pixels")
print("Median:", round(float(np.median(errors)), 3), "pixels")
print("Maximum:", round(float(np.max(errors)), 3), "pixels")


# --------------------------------------------------
# 6. COMPARE WITH KITTI GROUND TRUTH
# --------------------------------------------------

pose0 = dataset.get_ground_truth(0)
pose1 = dataset.get_ground_truth(1)

R0 = pose0[:, :3]
R1 = pose1[:, :3]

t0 = pose0[:, 3]
t1 = pose1[:, 3]

# Relative transform: camera 0 coordinates -> camera 1 coordinates
R_gt = R1.T @ R0
t_gt = R1.T @ (t0 - t1)

rotation_difference = R @ R_gt.T

cos_angle = (
    np.trace(rotation_difference) - 1
) / 2

rotation_error = np.degrees(
    np.arccos(np.clip(cos_angle, -1.0, 1.0))
)

translation_error = np.linalg.norm(t.ravel() - t_gt)

print("\nGROUND TRUTH COMPARISON")
print("-----------------------")
print("GT translation:", t_gt)
print("Estimated translation:", t.ravel())

print("Rotation error:",
      round(rotation_error, 4), "degrees")

print("Translation vector error:",
      round(translation_error, 4), "metres")

print("GT translation magnitude:",
      round(np.linalg.norm(t_gt), 4), "m")


# --------------------------------------------------
# 7. DISPLAY INLIER MATCHES
# --------------------------------------------------

visualization = cv2.drawMatches(
    left0,
    kp0,
    left1,
    kp1,
    inlier_matches[:100],
    None,
    flags=cv2.DrawMatchesFlags_NOT_DRAW_SINGLE_POINTS
)

def show_resized(title, image, max_width=1100, max_height=650):

    h, w = image.shape[:2]

    scale = min(
        max_width / w,
        max_height / h,
        1.0
    )

    display = cv2.resize(
        image,
        (int(w * scale), int(h * scale))
    )

    cv2.namedWindow(title, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(title, display.shape[1], display.shape[0])
    cv2.imshow(title, display)


show_resized("Stereo PnP Inlier Matches", visualization)

cv2.waitKey(0)
cv2.destroyAllWindows()
