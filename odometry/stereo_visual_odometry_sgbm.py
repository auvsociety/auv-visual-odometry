
import cv2
import numpy as np

from odometry.kitti_data import KITTIData

from features.stereo_sgbm import (
    compute_sgbm_disparity,
    sample_disparity_at_keypoints
)

from features.temporal_tracking import match_temporal_features

from motion.stereo_depth import disparity_to_depth
from motion.stereo_pnp import estimate_stereo_pose


# ==================================================
# CONFIGURATION
# ==================================================

DATASET_PATH = "datasets/KITTI_sequence_2"

MIN_DEPTH = 0.5
MAX_DEPTH = 80.0

ORB_FEATURES = 2000

MIN_CORRESPONDENCES = 20
MIN_PNP_INLIERS = 15

REPROJECTION_ERROR = 2.0

# SGBM configuration
MIN_DISPARITY = 0
NUM_DISPARITIES = 128
BLOCK_SIZE = 5

SGBM_WINDOW_SIZE = 5
MIN_VALID_SGBM_SAMPLES = 3


# ==================================================
# LOAD DATASET AND CALIBRATION
# ==================================================

dataset = KITTIData(DATASET_PATH)

K = dataset.P0[:, :3]

fx = K[0, 0]
fy = K[1, 1]
cx = K[0, 2]
cy = K[1, 2]

baseline = abs(
    dataset.P1[0, 3] / dataset.P1[0, 0]
)

print("\nSTEREO VO CONFIGURATION")
print("-----------------------")

print("Stereo method: SGBM")
print("Focal length:", fx)
print("Baseline:", baseline, "m")
print("Depth range:", MIN_DEPTH, "-", MAX_DEPTH, "m")

print("\nSGBM parameters")
print("Number of disparities:", NUM_DISPARITIES)
print("Block size:", BLOCK_SIZE)
print("Sampling window:", SGBM_WINDOW_SIZE)


# ==================================================
# INITIALIZE CAMERA POSE
# ==================================================

R_world_camera = np.eye(3)

camera_position = np.zeros((3, 1))

estimated_trajectory = [
    camera_position.flatten().copy()
]

ground_truth_trajectory = [
    dataset.get_ground_truth(0)[:, 3].copy()
]

rotation_history = [
    R_world_camera.copy()
]


# ==================================================
# INITIALIZE METRICS
# ==================================================

pnp_inlier_counts = []
correspondence_counts = []
reprojection_errors = []

all_median_depths = []
inlier_median_depths = []

all_median_disparities = []
inlier_median_disparities = []

inlier_depth_q25 = []
inlier_depth_q75 = []
inlier_depth_std = []

inlier_spatial_coverage = []

sgbm_valid_keypoint_counts = []
depth_valid_keypoint_counts = []

successful_transitions = 0
failed_transitions = 0


# ==================================================
# PROCESS COMPLETE SEQUENCE
# ==================================================

for frame in range(len(dataset.left_images) - 1):

    print(f"\nProcessing frame {frame} -> {frame + 1}")


    # ----------------------------------------------
    # 1. LOAD PREVIOUS STEREO PAIR
    # ----------------------------------------------

    left_previous = dataset.get_left_image(frame)

    right_previous = dataset.get_right_image(frame)

    left_current = dataset.get_left_image(frame + 1)


    # ----------------------------------------------
    # 2. DETECT ORB FEATURES IN LEFT IMAGE
    # ----------------------------------------------

    # Use the same ORB configuration as the existing
    # stereo matching and temporal tracking pipeline.

    orb = cv2.ORB_create(
        nfeatures=ORB_FEATURES
    )

    kp_left, descriptors_left = orb.detectAndCompute(
        left_previous,
        None
    )


    # ----------------------------------------------
    # 3. COMPUTE DENSE SGBM DISPARITY
    # ----------------------------------------------

    disparity_map = compute_sgbm_disparity(
        left_previous,
        right_previous,
        min_disparity=MIN_DISPARITY,
        num_disparities=NUM_DISPARITIES,
        block_size=BLOCK_SIZE
    )


    # ----------------------------------------------
    # 4. SAMPLE DISPARITY AT ORB KEYPOINTS
    # ----------------------------------------------

    sampled_disparities = sample_disparity_at_keypoints(
        disparity_map,
        kp_left,
        window_size=SGBM_WINDOW_SIZE,
        min_valid_samples=MIN_VALID_SGBM_SAMPLES
    )

    depths = disparity_to_depth(
        sampled_disparities,
        fx,
        baseline
    )

    sgbm_valid_keypoints = int(
        np.sum(np.isfinite(sampled_disparities))
    )

    valid_depth_mask = (
        np.isfinite(depths)
        & (depths >= MIN_DEPTH)
        & (depths <= MAX_DEPTH)
    )

    depth_valid_keypoints = int(
        np.sum(valid_depth_mask)
    )

    sgbm_valid_keypoint_counts.append(
        sgbm_valid_keypoints
    )

    depth_valid_keypoint_counts.append(
        depth_valid_keypoints
    )


    # ----------------------------------------------
    # 5. CONSTRUCT 3D POINTS
    # ----------------------------------------------

    points_3d_by_index = {}

    depth_by_index = {}

    disparity_by_index = {}

    for idx, (keypoint, depth, disparity) in enumerate(
        zip(kp_left, depths, sampled_disparities)
    ):

        if not np.isfinite(depth):
            continue

        if depth < MIN_DEPTH or depth > MAX_DEPTH:
            continue

        u, v = keypoint.pt

        X = (u - cx) * depth / fx

        Y = (v - cy) * depth / fy

        Z = depth

        points_3d_by_index[idx] = [
            X, Y, Z
        ]

        depth_by_index[idx] = float(depth)

        disparity_by_index[idx] = float(disparity)


    # ----------------------------------------------
    # 6. TEMPORAL FEATURE MATCHING
    # ----------------------------------------------

    kp0, kp1, temporal_matches = match_temporal_features(
        left_previous,
        left_current
    )


    # ----------------------------------------------
    # 7. VERIFY FEATURE INDEX CONSISTENCY
    # ----------------------------------------------

    stereo_points = np.array(
        [kp.pt for kp in kp_left],
        dtype=np.float32
    ).reshape(-1, 2)

    temporal_points = np.array(
        [kp.pt for kp in kp0],
        dtype=np.float32
    ).reshape(-1, 2)

    same_keypoints = (
        stereo_points.shape == temporal_points.shape
        and np.allclose(stereo_points, temporal_points)
    )

    if not same_keypoints:

        raise RuntimeError(
            f"Keypoint indexing mismatch at frame {frame}"
        )

    if frame == 0:

        print("\nKEYPOINT CONSISTENCY CHECK")
        print("--------------------------")

        print("SGBM keypoints:", len(kp_left))

        print("Temporal keypoints:", len(kp0))

        print(
            "Identical keypoint ordering:",
            same_keypoints
        )


    # ----------------------------------------------
    # 8. BUILD 3D-2D CORRESPONDENCES
    # ----------------------------------------------

    object_points = []

    image_points = []

    correspondence_depths = []

    correspondence_disparities = []

    used_indices = set()

    for match in temporal_matches:

        idx_previous = match.queryIdx

        idx_current = match.trainIdx

        if idx_previous not in points_3d_by_index:
            continue

        if idx_previous in used_indices:
            continue

        object_points.append(
            points_3d_by_index[idx_previous]
        )

        image_points.append(
            kp1[idx_current].pt
        )

        correspondence_depths.append(
            depth_by_index[idx_previous]
        )

        correspondence_disparities.append(
            disparity_by_index[idx_previous]
        )

        used_indices.add(idx_previous)


    object_points = np.asarray(
        object_points,
        dtype=np.float32
    ).reshape(-1, 3)

    image_points = np.asarray(
        image_points,
        dtype=np.float32
    ).reshape(-1, 2)

    correspondence_depths = np.asarray(
        correspondence_depths,
        dtype=np.float64
    )

    correspondence_disparities = np.asarray(
        correspondence_disparities,
        dtype=np.float64
    )


    # ----------------------------------------------
    # 9. RECORD GENERAL CORRESPONDENCE STATISTICS
    # ----------------------------------------------

    all_median_depths.append(
        float(np.median(correspondence_depths))
        if len(correspondence_depths)
        else np.nan
    )

    all_median_disparities.append(
        float(np.median(correspondence_disparities))
        if len(correspondence_disparities)
        else np.nan
    )

    correspondence_count = len(object_points)


    # ----------------------------------------------
    # 10. ESTIMATE RELATIVE POSE USING PNP
    # ----------------------------------------------

    pose_success = False

    if correspondence_count >= MIN_CORRESPONDENCES:

        try:

            success, R, t, inliers, errors = estimate_stereo_pose(
                object_points,
                image_points,
                K,
                reprojection_error=REPROJECTION_ERROR
            )

            if (
                success
                and inliers is not None
                and len(inliers) >= MIN_PNP_INLIERS
            ):

                pose_success = True

        except (cv2.error, ValueError) as error:

            print("PnP error:", error)


    # ----------------------------------------------
    # 11. ACCUMULATE CAMERA MOVEMENT
    # ----------------------------------------------

    if pose_success:

        # PnP convention:
        # X_current = R @ X_previous + t

        camera_position = camera_position - (
            R_world_camera @ R.T @ t
        )

        R_world_camera = R_world_camera @ R.T

        successful_transitions += 1

        pnp_inliers = len(inliers)

        inlier_indices = inliers.flatten()

        inlier_depths = correspondence_depths[inlier_indices]

        inlier_depth_q25.append(
            float(np.percentile(inlier_depths, 25))
        )

        inlier_depth_q75.append(
            float(np.percentile(inlier_depths, 75))
        )

        inlier_depth_std.append(
            float(np.std(inlier_depths))
        )


        # Spatial distribution of PnP inlier features

        inlier_image_points = image_points[inlier_indices]

        x_spread = (
            np.percentile(inlier_image_points[:, 0], 90)
            - np.percentile(inlier_image_points[:, 0], 10)
        )

        y_spread = (
            np.percentile(inlier_image_points[:, 1], 90)
            - np.percentile(inlier_image_points[:, 1], 10)
        )

        inlier_spatial_coverage.append(
            float(x_spread * y_spread)
        )


        inlier_disparities = correspondence_disparities[
            inlier_indices
        ]

        inlier_median_depths.append(
            float(np.median(inlier_depths))
        )

        inlier_median_disparities.append(
            float(np.median(inlier_disparities))
        )

        mean_error = float(np.mean(errors))

        pnp_inlier_counts.append(pnp_inliers)

        correspondence_counts.append(correspondence_count)

        reprojection_errors.append(mean_error)


        print(
            f"Matches: {len(temporal_matches):4d} | "
            f"3D-2D: {correspondence_count:4d} | "
            f"PnP: {pnp_inliers:4d} | "
            f"SGBM depth: {depth_valid_keypoints:4d} | "
            f"Reprojection: {mean_error:.3f}px | "
            f"Position: {camera_position.flatten().round(3)}"
        )


    else:

        failed_transitions += 1

        pnp_inlier_counts.append(0)

        correspondence_counts.append(correspondence_count)

        reprojection_errors.append(np.nan)

        inlier_median_depths.append(np.nan)

        inlier_median_disparities.append(np.nan)

        inlier_depth_q25.append(np.nan)

        inlier_depth_q75.append(np.nan)

        inlier_depth_std.append(np.nan)

        inlier_spatial_coverage.append(np.nan)

        print(
            "Pose estimation failed. "
            "Keeping previous camera position."
        )


    # ----------------------------------------------
    # 12. SAVE FRAME POSE
    # ----------------------------------------------

    estimated_trajectory.append(
        camera_position.flatten().copy()
    )

    rotation_history.append(
        R_world_camera.copy()
    )

    ground_truth_trajectory.append(
        dataset.get_ground_truth(frame + 1)[:, 3].copy()
    )


# ==================================================
# SAVE RESULTS
# ==================================================

estimated_trajectory = np.asarray(
    estimated_trajectory
)

ground_truth_trajectory = np.asarray(
    ground_truth_trajectory
)

rotation_history = np.asarray(
    rotation_history
)


# Use separate filenames to protect the ORB baseline.

np.save(
    "evaluation/artifacts/stereo_sgbm_trajectory.npy",
    estimated_trajectory
)

np.save(
    "evaluation/artifacts/stereo_sgbm_ground_truth.npy",
    ground_truth_trajectory
)


np.savez(
    "evaluation/artifacts/stereo_sgbm_vo_results.npz",

    trajectory=estimated_trajectory,

    ground_truth=ground_truth_trajectory,

    rotations=rotation_history,

    pnp_inliers=np.asarray(pnp_inlier_counts),

    correspondences=np.asarray(correspondence_counts),

    reprojection_errors=np.asarray(reprojection_errors),

    all_median_depths=np.asarray(all_median_depths),

    inlier_median_depths=np.asarray(inlier_median_depths),

    all_median_disparities=np.asarray(all_median_disparities),

    inlier_median_disparities=np.asarray(inlier_median_disparities),

    inlier_depth_q25=np.asarray(inlier_depth_q25),

    inlier_depth_q75=np.asarray(inlier_depth_q75),

    inlier_depth_std=np.asarray(inlier_depth_std),

    inlier_spatial_coverage=np.asarray(inlier_spatial_coverage),

    sgbm_valid_keypoints=np.asarray(sgbm_valid_keypoint_counts),

    depth_valid_keypoints=np.asarray(depth_valid_keypoint_counts)
)


# ==================================================
# FINAL SUMMARY
# ==================================================

total_transitions = len(dataset.left_images) - 1

print("\n" + "=" * 50)

print("SGBM STEREO VISUAL ODOMETRY COMPLETED")

print("=" * 50)

print("Total transitions:", total_transitions)

print("Successful transitions:", successful_transitions)

print("Failed transitions:", failed_transitions)

print(
    "Success rate:",
    round(
        100 * successful_transitions / total_transitions,
        2
    ),
    "%"
)

print("\nEstimated trajectory shape:", estimated_trajectory.shape)

print("Ground truth shape:", ground_truth_trajectory.shape)

print("\nFinal estimated position:")

print(estimated_trajectory[-1])

print("\nFinal ground-truth position:")

print(ground_truth_trajectory[-1])

print("\nResults saved:")

print("- stereo_sgbm_trajectory.npy")

print("- stereo_sgbm_ground_truth.npy")

print("- stereo_sgbm_vo_results.npz")
