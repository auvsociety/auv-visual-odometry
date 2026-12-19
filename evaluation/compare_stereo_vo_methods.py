
import numpy as np


ORB_PATH = (
    "evaluation/previous_runs/"
    "kitti_seq2_orb_baseline_20261211.npz"
)

SGBM_PATH = "evaluation/artifacts/stereo_sgbm_vo_results.npz"


def evaluate_method(path, name):

    data = np.load(path)

    estimated = data["trajectory"]
    ground_truth = data["ground_truth"]

    if estimated.shape != ground_truth.shape:
        raise ValueError(
            f"{name}: trajectory and ground truth shapes differ"
        )

    # ------------------------------------------
    # TRAJECTORY ERRORS
    # ------------------------------------------

    position_errors = np.linalg.norm(
        estimated - ground_truth,
        axis=1
    )

    mean_ate = np.mean(position_errors)

    rmse_ate = np.sqrt(
        np.mean(position_errors ** 2)
    )

    final_position_error = position_errors[-1]

    # ------------------------------------------
    # FRAME-TO-FRAME MOVEMENT
    # ------------------------------------------

    estimated_motion = np.diff(
        estimated,
        axis=0
    )

    gt_motion = np.diff(
        ground_truth,
        axis=0
    )

    estimated_distance = np.linalg.norm(
        estimated_motion,
        axis=1
    )

    gt_distance = np.linalg.norm(
        gt_motion,
        axis=1
    )

    valid = gt_distance > 1e-9

    magnitude_error = np.full(
        len(gt_distance),
        np.nan
    )

    magnitude_error[valid] = (
        np.abs(
            estimated_distance[valid]
            - gt_distance[valid]
        ) / gt_distance[valid]
    ) * 100

    # ------------------------------------------
    # MOVEMENT DIRECTION ERROR
    # ------------------------------------------

    estimated_norm = np.linalg.norm(
        estimated_motion,
        axis=1
    )

    direction_valid = (
        (gt_distance > 1e-9)
        & (estimated_norm > 1e-9)
    )

    direction_errors = np.full(
        len(gt_distance),
        np.nan
    )

    dot_products = np.sum(
        estimated_motion * gt_motion,
        axis=1
    )

    cos_angles = (
        dot_products
        / (estimated_norm * gt_distance + 1e-12)
    )

    direction_errors[direction_valid] = np.degrees(
        np.arccos(
            np.clip(
                cos_angles[direction_valid],
                -1.0,
                1.0
            )
        )
    )

    # ------------------------------------------
    # PNP STATISTICS
    # ------------------------------------------

    pnp_inliers = data["pnp_inliers"]

    correspondences = data["correspondences"]

    reprojection = data["reprojection_errors"]

    success_mask = pnp_inliers >= 15

    success_rate = (
        np.sum(success_mask) / len(pnp_inliers)
    ) * 100

    mean_inliers = (
        np.mean(pnp_inliers[success_mask])
        if np.any(success_mask)
        else np.nan
    )

    mean_correspondences = np.mean(correspondences)

    valid_reprojection = reprojection[
        np.isfinite(reprojection)
    ]

    mean_reprojection = (
        np.mean(valid_reprojection)
        if len(valid_reprojection)
        else np.nan
    )

    return {
        "name": name,
        "position_errors": position_errors,
        "magnitude_error": magnitude_error,
        "direction_errors": direction_errors,
        "mean_ate": mean_ate,
        "rmse_ate": rmse_ate,
        "final_error": final_position_error,
        "mean_magnitude_error": np.nanmean(
            magnitude_error
        ),
        "mean_direction_error": np.nanmean(
            direction_errors
        ),
        "success_rate": success_rate,
        "mean_inliers": mean_inliers,
        "mean_correspondences": mean_correspondences,
        "mean_reprojection": mean_reprojection
    }


# ==========================================
# LOAD AND EVALUATE BOTH METHODS
# ==========================================

orb = evaluate_method(
    ORB_PATH,
    "ORB"
)

sgbm = evaluate_method(
    SGBM_PATH,
    "SGBM"
)


# ==========================================
# VERIFY IDENTICAL GROUND TRUTH
# ==========================================

orb_data = np.load(ORB_PATH)

sgbm_data = np.load(SGBM_PATH)

if not np.allclose(
    orb_data["ground_truth"],
    sgbm_data["ground_truth"]
):
    raise RuntimeError(
        "Ground-truth trajectories do not match"
    )


# ==========================================
# OVERALL COMPARISON
# ==========================================

print("\nSTEREO VO METHOD COMPARISON")
print("=" * 85)

print(
    f"{'Metric':30s} | "
    f"{'ORB':>15s} | "
    f"{'SGBM':>15s}"
)

print("-" * 85)

metrics = [
    ("Mean ATE (m)", "mean_ate"),
    ("RMSE ATE (m)", "rmse_ate"),
    ("Final position error (m)", "final_error"),
    ("Mean translation error (%)", "mean_magnitude_error"),
    ("Mean direction error (deg)", "mean_direction_error"),
    ("PnP success rate (%)", "success_rate"),
    ("Mean PnP inliers", "mean_inliers"),
    ("Mean correspondences", "mean_correspondences"),
    ("Mean reprojection error (px)", "mean_reprojection")
]

for label, key in metrics:

    print(
        f"{label:30s} | "
        f"{orb[key]:15.4f} | "
        f"{sgbm[key]:15.4f}"
    )


# ==========================================
# IMPORTANT TRANSITION COMPARISON
# ==========================================

print("\nSELECTED TRANSITION COMPARISON")
print("=" * 85)

print(
    "Transition | ORB Error % | SGBM Error % | "
    "ORB Inliers | SGBM Inliers"
)

print("-" * 85)

for i in [0, 8, 20, 23, 24, 30, 36]:

    print(
        f"{i:5d} -> {i+1:<5d} | "
        f"{orb['magnitude_error'][i]:11.2f} | "
        f"{sgbm['magnitude_error'][i]:12.2f} | "
        f"{int(orb_data['pnp_inliers'][i]):11d} | "
        f"{int(sgbm_data['pnp_inliers'][i]):12d}"
    )


# ==========================================
# WORST TRANSITIONS FOR EACH METHOD
# ==========================================

for result in [orb, sgbm]:

    print(
        f"\nTOP 5 ERRORS — {result['name']}"
    )

    indices = np.argsort(
        np.nan_to_num(
            result["magnitude_error"],
            nan=-np.inf
        )
    )[::-1]

    for i in indices[:5]:

        print(
            f"{i} -> {i+1}: "
            f"{result['magnitude_error'][i]:.2f}%"
        )


print("\nCOMPARISON COMPLETED")


import matplotlib.pyplot as plt

# ==========================================
# FRAME-TO-FRAME TRANSLATION VECTOR ERROR
# ==========================================

orb_est = orb_data["trajectory"]
orb_gt = orb_data["ground_truth"]

sgbm_est = sgbm_data["trajectory"]
sgbm_gt = sgbm_data["ground_truth"]

orb_motion = np.diff(orb_est, axis=0)
sgbm_motion = np.diff(sgbm_est, axis=0)

gt_motion = np.diff(orb_gt, axis=0)

orb_vector_error = np.linalg.norm(
    orb_motion - gt_motion,
    axis=1
)

sgbm_vector_error = np.linalg.norm(
    sgbm_motion - gt_motion,
    axis=1
)

improved = sgbm_vector_error < orb_vector_error

print("\nTRANSLATION VECTOR ERROR")
print("=" * 65)

print(
    "ORB mean vector error:",
    np.mean(orb_vector_error), "m"
)

print(
    "SGBM mean vector error:",
    np.mean(sgbm_vector_error), "m"
)

print(
    "ORB RMSE vector error:",
    np.sqrt(np.mean(orb_vector_error ** 2)), "m"
)

print(
    "SGBM RMSE vector error:",
    np.sqrt(np.mean(sgbm_vector_error ** 2)), "m"
)

print("\nTRANSITION WIN/LOSS")
print("-" * 65)

print("SGBM improved:", np.sum(improved))
print("ORB better:", np.sum(~improved))

print("\nBEST SGBM IMPROVEMENTS")

delta = sgbm_vector_error - orb_vector_error

for i in np.argsort(delta)[:5]:
    print(
        f"{i} -> {i+1}: "
        f"ORB={orb_vector_error[i]:.3f}m, "
        f"SGBM={sgbm_vector_error[i]:.3f}m"
    )

print("\nLARGEST SGBM REGRESSIONS")

for i in np.argsort(delta)[-5:][::-1]:
    print(
        f"{i} -> {i+1}: "
        f"ORB={orb_vector_error[i]:.3f}m, "
        f"SGBM={sgbm_vector_error[i]:.3f}m"
    )


# ==========================================
# PLOT 1: TRAJECTORY COMPARISON
# ==========================================

plt.figure(figsize=(10, 7))

plt.plot(
    orb_gt[:, 0],
    orb_gt[:, 2],
    label="Ground Truth"
)

plt.plot(
    orb_est[:, 0],
    orb_est[:, 2],
    label="ORB"
)

plt.plot(
    sgbm_est[:, 0],
    sgbm_est[:, 2],
    label="SGBM"
)

plt.xlabel("X Position (m)")
plt.ylabel("Z Position (m)")

plt.title("Stereo VO Trajectory Comparison (XZ Plane)")

plt.legend()
plt.grid(True)
plt.axis("equal")
plt.tight_layout()
plt.show()


# ==========================================
# PLOT 2: FRAME-TO-FRAME VECTOR ERROR
# ==========================================

frames = np.arange(len(orb_vector_error))

plt.figure(figsize=(11, 6))

plt.plot(
    frames,
    orb_vector_error,
    marker="o",
    label="ORB"
)

plt.plot(
    frames,
    sgbm_vector_error,
    marker="o",
    label="SGBM"
)

plt.xlabel("Transition Index")
plt.ylabel("Translation Vector Error (m)")

plt.title("Frame-to-Frame Translation Vector Error")

plt.legend()
plt.grid(True)
plt.tight_layout()
plt.show()


# ==========================================
# PLOT 3: ABSOLUTE TRAJECTORY ERROR
# ==========================================

orb_ate = np.linalg.norm(
    orb_est - orb_gt,
    axis=1
)

sgbm_ate = np.linalg.norm(
    sgbm_est - sgbm_gt,
    axis=1
)

plt.figure(figsize=(11, 6))

plt.plot(
    np.arange(len(orb_ate)),
    orb_ate,
    label="ORB"
)

plt.plot(
    np.arange(len(sgbm_ate)),
    sgbm_ate,
    label="SGBM"
)

plt.xlabel("Frame")
plt.ylabel("Position Error (m)")

plt.title("Absolute Trajectory Error Comparison")

plt.legend()
plt.grid(True)
plt.tight_layout()
plt.show()
