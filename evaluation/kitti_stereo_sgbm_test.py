import numpy as np
import matplotlib.pyplot as plt

from odometry.kitti_data import KITTIData

from features.stereo_matching import match_stereo_features
from features.stereo_sgbm import (
    compute_sgbm_disparity,
    sample_disparity_at_keypoints
)

from motion.stereo_depth import disparity_to_depth
from motion.stereo_reconstruction import reconstruct_3d_points


# --------------------------------------------------
# CONFIGURATION
# --------------------------------------------------

DATASET_PATH = "datasets/KITTI_sequence_2"

FRAME_INDEX = 0

MIN_DEPTH = 0.5
MAX_DEPTH = 80.0

# --------------------------------------------------
# LOAD DATASET AND CALIBRATION
# --------------------------------------------------

dataset = KITTIData(DATASET_PATH)

left = dataset.get_left_image(FRAME_INDEX)
right = dataset.get_right_image(FRAME_INDEX)

K = dataset.K

fx = K[0, 0]
fy = K[1, 1]
cx = K[0, 2]
cy = K[1, 2]

baseline = abs(dataset.P1[0, 3] / dataset.P1[0, 0])

print("\nCALIBRATION")
print("-" * 50)
print("Focal length:", fx)
print("Baseline:", baseline)


# --------------------------------------------------
# EXISTING ORB STEREO MATCHING
# --------------------------------------------------

(
    kp_left,
    kp_right,
    stereo_matches,
    orb_disparities,
    vertical_errors,
    ratio_match_count
) = match_stereo_features(
    left,
    right
)

orb_disparities = np.asarray(
    orb_disparities,
    dtype=np.float32
)

print("\nORB STEREO")
print("-" * 50)
print("Left keypoints:", len(kp_left))
print("Right keypoints:", len(kp_right))
print("Ratio matches:", ratio_match_count)
print("Valid stereo matches:", len(stereo_matches))


# --------------------------------------------------
# DENSE SGBM DISPARITY
# --------------------------------------------------

sgbm_disparity = compute_sgbm_disparity(
    left,
    right,
    min_disparity=0,
    num_disparities=128,
    block_size=5
)

valid_pixels = np.isfinite(sgbm_disparity)

print("\nSGBM")
print("-" * 50)
print("Disparity map shape:", sgbm_disparity.shape)
print("Valid disparity pixels:", np.sum(valid_pixels))
print(
    "Valid pixel percentage:",
    100 * np.mean(valid_pixels)
)


# --------------------------------------------------
# SAMPLE SGBM AT THE SAME ORB FEATURE LOCATIONS
# --------------------------------------------------

matched_left_keypoints = [
    kp_left[match.queryIdx]
    for match in stereo_matches
]

sgbm_disparities = sample_disparity_at_keypoints(
    sgbm_disparity,
    matched_left_keypoints,
    window_size=5,
    min_valid_samples=3
)

print("\nFEATURE-LEVEL DISPARITY")
print("-" * 50)

print("ORB disparity samples:", len(orb_disparities))
print(
    "Valid SGBM samples:",
    np.sum(np.isfinite(sgbm_disparities))
)


# --------------------------------------------------
# CONVERT DISPARITY INTO DEPTH
# --------------------------------------------------

orb_depths = disparity_to_depth(
    orb_disparities,
    fx,
    baseline
)

sgbm_depths = disparity_to_depth(
    sgbm_disparities,
    fx,
    baseline
)


# --------------------------------------------------
# DEPTH FILTERING
# --------------------------------------------------

orb_valid = (
    np.isfinite(orb_depths)
    & (orb_depths >= MIN_DEPTH)
    & (orb_depths <= MAX_DEPTH)
)

sgbm_valid = (
    np.isfinite(sgbm_depths)
    & (sgbm_depths >= MIN_DEPTH)
    & (sgbm_depths <= MAX_DEPTH)
)

common_valid = orb_valid & sgbm_valid

print("\nVALID DEPTH COUNTS")
print("-" * 50)
print("ORB:", np.sum(orb_valid))
print("SGBM:", np.sum(sgbm_valid))
print("Valid in both methods:", np.sum(common_valid))


# --------------------------------------------------
# COMPARE BOTH METHODS AT COMMON LOCATIONS
# --------------------------------------------------

if np.sum(common_valid) > 0:

    common_orb_depth = orb_depths[common_valid]
    common_sgbm_depth = sgbm_depths[common_valid]

    depth_difference = np.abs(
        common_orb_depth - common_sgbm_depth
    )

    relative_difference = (
        depth_difference / common_orb_depth
    ) * 100

    disparity_difference = np.abs(
        orb_disparities[common_valid]
        - sgbm_disparities[common_valid]
    )

    print("\nDEPTH COMPARISON")
    print("-" * 50)

    print(
        "ORB median depth:",
        np.median(common_orb_depth)
    )

    print(
        "SGBM median depth:",
        np.median(common_sgbm_depth)
    )

    print(
        "Median absolute depth difference:",
        np.median(depth_difference),
        "m"
    )

    print(
        "Median relative depth difference:",
        np.median(relative_difference),
        "%"
    )

    print(
        "Median absolute disparity difference:",
        np.median(disparity_difference),
        "pixels"
    )

    # Reconstruct points at exactly the same locations.

    common_matches = [
        match
        for match, valid in zip(stereo_matches, common_valid)
        if valid
    ]

    orb_points, _ = reconstruct_3d_points(
        kp_left,
        common_matches,
        common_orb_depth,
        fx,
        fy,
        cx,
        cy
    )

    sgbm_points, _ = reconstruct_3d_points(
        kp_left,
        common_matches,
        common_sgbm_depth,
        fx,
        fy,
        cx,
        cy
    )

    point_difference = np.linalg.norm(
        orb_points - sgbm_points,
        axis=1
    )

    print(
        "Median 3D point difference:",
        np.median(point_difference),
        "m"
    )

else:
    print("\nNo common valid depth samples found.")


# --------------------------------------------------
# VISUALIZE DENSE DISPARITY
# --------------------------------------------------

fig, axes = plt.subplots(1, 2, figsize=(12, 5))

axes[0].imshow(left, cmap="gray")
axes[0].set_title("KITTI Left Image")
axes[0].axis("off")

display_map = np.ma.masked_invalid(sgbm_disparity)

im = axes[1].imshow(
    display_map,
    cmap="plasma",
    vmin=0,
    vmax=64
)

axes[1].set_title("SGBM Disparity Map")
axes[1].axis("off")

fig.colorbar(
    im,
    ax=axes[1],
    label="Disparity (pixels)"
)

plt.tight_layout()
plt.show()
