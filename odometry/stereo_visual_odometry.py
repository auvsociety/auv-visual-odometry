
import cv2
import numpy as np

from odometry.kitti_data import KITTIData
from features.stereo_matching import match_stereo_features
from features.temporal_tracking import match_temporal_features
from motion.stereo_depth import disparity_to_depth
from motion.stereo_pnp import estimate_stereo_pose


# ==================================================
# CONFIGURATION
# ==================================================

DATASET_PATH = "datasets/KITTI_sequence_2"

MIN_DEPTH = 0.5
MAX_DEPTH = 80.0

MIN_CORRESPONDENCES = 20
MIN_PNP_INLIERS = 15

REPROJECTION_ERROR = 2.0


# ==================================================
# LOAD DATASET AND CALIBRATION
# ==================================================

dataset = KITTIData(DATASET_PATH)

K = dataset.P0[:, :3]

fx = K[0, 0]
fy = K[1, 1]
cx = K[0, 2]
cy = K[1, 2]

baseline = abs(dataset.P1[0, 3] / dataset.P1[0, 0])

print("\nSTEREO VO CONFIGURATION")
print("-----------------------")
print("Focal length:", fx)
print("Baseline:", baseline, "m")
print("Depth range:", MIN_DEPTH, "-", MAX_DEPTH, "m")


# ==================================================
# INITIALIZE CAMERA POSE
# ==================================================

# R_world_camera maps camera coordinates into world coordinates.
R_world_camera = np.eye(3)

# Camera centre in world coordinates.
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

successful_transitions = 0
failed_transitions = 0


# ==================================================
# PROCESS THE COMPLETE SEQUENCE
# ==================================================

for frame in range(len(dataset.left_images) - 1):

    print(f"\nProcessing frame {frame} -> {frame + 1}")

    # ----------------------------------------------
    # 1. LOAD STEREO PAIR AT PREVIOUS FRAME
    # ----------------------------------------------

    left_previous = dataset.get_left_image(frame)
    right_previous = dataset.get_right_image(frame)

    left_current = dataset.get_left_image(frame + 1)

    # ----------------------------------------------
    # 2. STEREO MATCHING
    # ----------------------------------------------

    (
        kp_left,
        kp_right,
        stereo_matches,
        disparities,
        vertical_errors,
        ratio_count
    ) = match_stereo_features(
        left_previous,
        right_previous
    )

    depths = disparity_to_depth(
        disparities,
        fx,
        baseline
    )

    # Map left-camera feature index -> 3D point
    points_3d_by_index = {}
    depth_by_index = {}
    disparity_by_index = {}

    '''for match, depth in zip(stereo_matches, depths):

        if not np.isfinite(depth):
            continue

        if depth < MIN_DEPTH or depth > MAX_DEPTH:
            continue

        u, v = kp_left[match.queryIdx].pt

        X = (u - cx) * depth / fx
        Y = (v - cy) * depth / fy
        Z = depth

        points_3d_by_index[match.queryIdx] = [
            X, Y, Z
        ]'''

    #Adding disparity in the loop, for improvement
    #We now preserve the depth and disparity associated with each left-camera feature.

    for match, depth, disparity in zip(
    stereo_matches, depths, disparities):

        if not np.isfinite(depth):
            continue

        if depth < MIN_DEPTH or depth > MAX_DEPTH:
            continue

        u, v = kp_left[match.queryIdx].pt

        X = (u - cx) * depth / fx
        Y = (v - cy) * depth / fy
        Z = depth

        idx = match.queryIdx

        points_3d_by_index[idx] = [X, Y, Z]
        depth_by_index[idx] = float(depth)
        disparity_by_index[idx] = float(disparity)


    # ----------------------------------------------
    # 3. TEMPORAL FEATURE MATCHING
    # ----------------------------------------------

    kp0, kp1, temporal_matches = match_temporal_features(
        left_previous,
        left_current
    )

     # VERIFY FEATURE INDEX CONSISTENCY
    stereo_points = np.array(
        [kp.pt for kp in kp_left],
        dtype=np.float32
    )

    temporal_points = np.array(
        [kp.pt for kp in kp0],
        dtype=np.float32
    )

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
        print("Stereo keypoints:", len(kp_left))
        print("Temporal keypoints:", len(kp0))
        print("Identical keypoint ordering:", same_keypoints)

    # ----------------------------------------------
    # 4. BUILD 3D-2D CORRESPONDENCES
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

    all_median_depths.append(
        float(np.median(correspondence_depths))
        if len(correspondence_depths) else np.nan
    )

    all_median_disparities.append(
        float(np.median(correspondence_disparities))
        if len(correspondence_disparities) else np.nan
    )

    correspondence_count = len(object_points)

    # ----------------------------------------------
    # 5. ESTIMATE RELATIVE POSE USING PNP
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
    # 6. ACCUMULATE CAMERA MOVEMENT
    # ----------------------------------------------

    if pose_success:

        # PnP convention:
        # X_current = R @ X_previous + t

        # Convert relative motion into world coordinates.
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

        inlier_disparities = correspondence_disparities[inlier_indices]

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
    # 7. SAVE FRAME POSE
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

rotation_history = np.asarray(rotation_history)

np.save(
    "evaluation/artifacts/stereo_trajectory.npy",
    estimated_trajectory
)

np.save(
    "evaluation/artifacts/stereo_ground_truth.npy",
    ground_truth_trajectory
)

np.savez(
    "evaluation/artifacts/stereo_vo_results.npz",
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
    inlier_spatial_coverage=np.asarray(inlier_spatial_coverage)
)


# ==================================================
# FINAL SUMMARY
# ==================================================

print("\n" + "=" * 45)
print("STEREO VISUAL ODOMETRY COMPLETED")
print("=" * 45)

print("Total transitions:", len(dataset.left_images) - 1)
print("Successful transitions:", successful_transitions)
print("Failed transitions:", failed_transitions)

print(
    "Success rate:",
    round(
        100 * successful_transitions /
        (len(dataset.left_images) - 1),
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
print("- stereo_trajectory.npy")
print("- stereo_ground_truth.npy")
print("- stereo_vo_results.npz")
