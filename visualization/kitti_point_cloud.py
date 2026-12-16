
import cv2
import numpy as np
import matplotlib.pyplot as plt

from odometry.kitti_data import KITTIData
from features.stereo_matching import match_stereo_features
from motion.stereo_depth import disparity_to_depth
from motion.stereo_reconstruction import reconstruct_3d_points


# 1. LOAD DATA
dataset = KITTIData("datasets/KITTI_sequence_2")

left = dataset.get_left_image(0)
right = dataset.get_right_image(0)

P0 = dataset.P0

fx = P0[0, 0]
fy = P0[1, 1]
cx = P0[0, 2]
cy = P0[1, 2]

baseline = abs(dataset.P1[0, 3] / dataset.P1[0, 0])


# 2. STEREO MATCHING
(
    kp_left,
    kp_right,
    matches,
    disparities,
    vertical_errors,
    ratio_count
) = match_stereo_features(left, right)


# 3. DEPTH ESTIMATION
depths = disparity_to_depth(
    disparities,
    fx,
    baseline
)

valid = (
    np.isfinite(depths)
    & (depths >= 0.5)
    & (depths <= 80.0)
)

valid_matches = [
    m for m, keep in zip(matches, valid) if keep
]

valid_depths = depths[valid]


# 4. RECONSTRUCT 3D POINTS
points_3d, pixels = reconstruct_3d_points(
    kp_left,
    valid_matches,
    valid_depths,
    fx,
    fy,
    cx,
    cy
)


print("\n3D RECONSTRUCTION RESULTS")
print("-------------------------")
print("Ratio-test matches:", ratio_count)
print("Valid 3D points:", len(points_3d))

print("\nCoordinate ranges:")
print("X:", points_3d[:, 0].min(), "to", points_3d[:, 0].max())
print("Y:", points_3d[:, 1].min(), "to", points_3d[:, 1].max())
print("Z:", points_3d[:, 2].min(), "to", points_3d[:, 2].max())


# 5. VISUALIZE 3D POINT CLOUD
fig = plt.figure(figsize=(10, 7))

ax = fig.add_subplot(111, projection="3d")

scatter = ax.scatter(
    points_3d[:, 0],
    points_3d[:, 1],
    points_3d[:, 2],
    c=points_3d[:, 2],
    cmap="turbo",
    s=5
)

ax.set_xlabel("X (metres)")
ax.set_ylabel("Y (metres)")
ax.set_zlabel("Z (metres)")

ax.set_title("KITTI Sparse Stereo Point Cloud")

fig.colorbar(scatter, ax=ax, label="Depth (metres)", shrink=0.7)

plt.tight_layout()
plt.show()
