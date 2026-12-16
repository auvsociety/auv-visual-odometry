
from odometry.kitti_data import KITTIData

dataset = KITTIData(
    "datasets/KITTI_sequence_2"
)

# Load two consecutive left images
image1 = dataset.get_left_image(0)
image2 = dataset.get_left_image(1)

# Load their ground-truth poses
pose1 = dataset.get_ground_truth(0)
pose2 = dataset.get_ground_truth(1)

print("\nIMAGE TEST")
print("Image 1 shape:", image1.shape)
print("Image 2 shape:", image2.shape)

print("\nCALIBRATION TEST")
print(dataset.K)

print("\nGROUND TRUTH TEST")
print("Initial pose:")
print(pose1)

print("\nSecond pose:")
print(pose2)

print("\nKITTI loader test completed.")
