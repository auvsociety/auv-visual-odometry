
import cv2
import numpy as np

from odometry.kitti_data import KITTIData

# Load dataset
dataset = KITTIData("datasets/KITTI_sequence_2")

# Load synchronized stereo images
left = dataset.get_left_image(0)
right = dataset.get_right_image(0)

# Calibration
P0 = dataset.P0
P1 = dataset.P1

fx = P0[0, 0]
baseline = abs(P1[0, 3] / P1[0, 0])

print("\nSTEREO CAMERA INFORMATION")
print("-------------------------")
print("Left image:", left.shape)
print("Right image:", right.shape)
print("Focal length:", fx)
print("Baseline:", baseline, "metres")

assert left.shape == right.shape, "Image dimensions differ!"

# Draw horizontal reference lines
left_color = cv2.cvtColor(left, cv2.COLOR_GRAY2BGR)
right_color = cv2.cvtColor(right, cv2.COLOR_GRAY2BGR)

for y in range(0, left.shape[0], 50):
    cv2.line(left_color, (0, y), (left.shape[1], y),
             (0, 255, 0), 1)

    cv2.line(right_color, (0, y), (right.shape[1], y),
             (0, 255, 0), 1)

combined = np.hstack((left_color, right_color))

cv2.imshow("Left | Right Stereo Pair", combined)

cv2.waitKey(0)
cv2.destroyAllWindows()
