
import cv2
import numpy as np

from odometry.kitti_data import KITTIData
from features.stereo_matching import match_stereo_features
from motion.stereo_depth import disparity_to_depth


# 1. LOAD DATASET
dataset = KITTIData("datasets/KITTI_sequence_2")

left = dataset.get_left_image(0)
right = dataset.get_right_image(0)

fx = dataset.P0[0, 0]
baseline = abs(dataset.P1[0, 3] / dataset.P1[0, 0])


# 2. MATCH STEREO FEATURES
(
    kp_left,
    kp_right,
    stereo_matches,
    disparities,
    vertical_errors,
    ratio_match_count
) = match_stereo_features(left, right)


print("\nSTEREO DEPTH ESTIMATION")
print("-----------------------")
print("Left keypoints:", len(kp_left))
print("Right keypoints:", len(kp_right))
print("Ratio-test matches:", ratio_match_count)
print("Valid stereo matches:", len(stereo_matches))


# 3. CALCULATE DEPTH
disparities = np.asarray(disparities)

depths = disparity_to_depth(
    disparities,
    fx,
    baseline
)

# For this initial visualization, retain points
# between 0.5 m and 80 m.
valid_depth = (
    np.isfinite(depths)
    & (depths >= 0.5)
    & (depths <= 80.0)
)

'''valid_depth = (
    np.isfinite(depths)
    & (depths >= 0.5)
    & (depths <= 200.0)
)'''

valid_depths = depths[valid_depth]

valid_matches = [
    match for match, valid in zip(stereo_matches, valid_depth)
    if valid
]


print("Usable depth points:", len(valid_depths))

if len(valid_depths) == 0:
    raise RuntimeError("No depth points within selected range!")


# 4. CREATE SPARSE DEPTH VISUALIZATION
depth_image = np.zeros(left.shape, dtype=np.uint8)

# Each point is drawn at its left-image feature location.
# Brighter values represent nearer points.
for match, depth, valid in zip(
    stereo_matches, depths, valid_depth
):

    if not valid:
        continue

    x, y = kp_left[match.queryIdx].pt

    # Map 0.5–80 metres to intensity 255–0.
    intensity = int(
        255 * (80.0 - depth) / (80.0 - 0.5)
    )

    intensity = np.clip(intensity, 0, 255)

    cv2.circle(
        depth_image,
        (int(x), int(y)),
        3,
        int(intensity),
        -1
    )


# Apply colour map for visualization
colored_depth = cv2.applyColorMap(
    depth_image,
    cv2.COLORMAP_TURBO
)

# Keep unmeasured pixels black
colored_depth[depth_image == 0] = (0, 0, 0)

left_color = cv2.cvtColor(
    left,
    cv2.COLOR_GRAY2BGR
)

overlay = cv2.addWeighted(
    left_color,
    0.65,
    colored_depth,
    0.75,
    0
)


# 5. DISPLAY WITH SCREEN-FRIENDLY WINDOW SIZE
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


show_resized("KITTI Left Image", left_color)
show_resized("Sparse Stereo Depth", overlay)

cv2.waitKey(0)
cv2.destroyAllWindows()


# 6. DEPTH STATISTICS
print("\nDEPTH STATISTICS")
print("----------------")

print("Minimum depth:",
      round(np.min(valid_depths), 2), "m")

print("Maximum depth:",
      round(np.max(valid_depths), 2), "m")

print("Mean depth:",
      round(np.mean(valid_depths), 2), "m")

print("Median depth:",
      round(np.median(valid_depths), 2), "m")

print("Depth standard deviation:",
      round(np.std(valid_depths), 2), "m")
