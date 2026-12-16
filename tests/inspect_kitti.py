import os
import glob
import cv2
import numpy as np

DATASET = "datasets/KITTI_sequence_2"

left_dir = os.path.join(DATASET, "image_l")
right_dir = os.path.join(DATASET, "image_r")

# Find image files
left_images = sorted(glob.glob(os.path.join(left_dir, "*")))
right_images = sorted(glob.glob(os.path.join(right_dir, "*")))

# Count ground-truth poses
poses_path = os.path.join(DATASET, "poses.txt")

with open(poses_path, "r") as f:
    pose_lines = f.readlines()

# Read calibration
calib_path = os.path.join(DATASET, "calib.txt")

with open(calib_path, "r") as f:
    calib_values = np.fromstring(f.read(), sep=" ")

if calib_values.size != 24:
    raise ValueError(
        f"Expected 24 calibration values, got {calib_values.size}"
    )

P0 = calib_values[:12].reshape(3, 4)
P1 = calib_values[12:].reshape(3, 4)

# Left camera intrinsic matrix
K = P0[:, :3]

# Inspect first images
left_image = cv2.imread(left_images[0], cv2.IMREAD_GRAYSCALE)
right_image = cv2.imread(right_images[0], cv2.IMREAD_GRAYSCALE)

print("\n===== KITTI DATASET INSPECTION =====")

print("\nIMAGE INFORMATION")
print("Left images:", len(left_images))
print("Right images:", len(right_images))
print("First left image:", os.path.basename(left_images[0]))
print("First right image:", os.path.basename(right_images[0]))
print("Left image shape:", left_image.shape)
print("Right image shape:", right_image.shape)

print("\nCALIBRATION INFORMATION")

print("Left camera projection matrix P0:")
print(P0)

print("\nRight camera projection matrix P1:")
print(P1)

print("\nLeft camera intrinsic matrix K:")
print(K)
