
import cv2
import numpy as np

from odometry.kitti_data import KITTIData


# 1. LOAD STEREO IMAGES
dataset = KITTIData("datasets/KITTI_sequence_2")

left = dataset.get_left_image(0)
right = dataset.get_right_image(0)


# 2. DETECT ORB FEATURES
orb = cv2.ORB_create(nfeatures=2000)

kp_left, des_left = orb.detectAndCompute(left, None)
kp_right, des_right = orb.detectAndCompute(right, None)

print("Left keypoints:", len(kp_left))
print("Right keypoints:", len(kp_right))


# 3. MATCH FEATURES
bf = cv2.BFMatcher(cv2.NORM_HAMMING)

matches = bf.knnMatch(
    des_left,
    des_right,
    k=2
)

good_matches = []

for pair in matches:

    if len(pair) < 2:
        continue

    m, n = pair

    if m.distance < 0.75 * n.distance:
        good_matches.append(m)


print("Ratio-test matches:", len(good_matches))


# 4. APPLY STEREO GEOMETRY CONSTRAINTS
stereo_matches = []

vertical_errors = []
disparities = []

for match in good_matches:

    x_left, y_left = kp_left[match.queryIdx].pt
    x_right, y_right = kp_right[match.trainIdx].pt

    vertical_error = abs(y_left - y_right)
    disparity = x_left - x_right

    # Rectified stereo: corresponding points
    # should lie approximately on the same row.
    if vertical_error > 2.0:
        continue

    # For this camera arrangement, disparity
    # should be positive.
    if disparity <= 0:
        continue

    stereo_matches.append(match)
    vertical_errors.append(vertical_error)
    disparities.append(disparity)


print("Valid stereo matches:", len(stereo_matches))

if len(stereo_matches) == 0:
    raise RuntimeError("No valid stereo matches found!")


# 5. DISPLAY MATCHES
visualization = cv2.drawMatches(
    left,
    kp_left,
    right,
    kp_right,
    stereo_matches[:100],
    None,
    flags=cv2.DrawMatchesFlags_NOT_DRAW_SINGLE_POINTS
)

cv2.imshow("Stereo Feature Matches", visualization)

cv2.waitKey(0)
cv2.destroyAllWindows()


# 6. MATCHING STATISTICS
vertical_errors = np.array(vertical_errors)
disparities = np.array(disparities)

print("\nSTEREO MATCHING STATISTICS")
print("-------------------------")

print("Mean vertical error:",
      round(np.mean(vertical_errors), 3), "pixels")

print("Median disparity:",
      round(np.median(disparities), 3), "pixels")

print("Minimum disparity:",
      round(np.min(disparities), 3), "pixels")

print("Maximum disparity:",
      round(np.max(disparities), 3), "pixels")
