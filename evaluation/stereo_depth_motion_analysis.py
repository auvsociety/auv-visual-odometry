
import numpy as np
import matplotlib.pyplot as plt
from scipy.stats import spearmanr

data = np.load("evaluation/artifacts/stereo_vo_results.npz")

depth_q25 = data["inlier_depth_q25"]
depth_q75 = data["inlier_depth_q75"]
depth_std = data["inlier_depth_std"]
spatial_coverage = data["inlier_spatial_coverage"]

depth_iqr = depth_q75 - depth_q25

estimated = data["trajectory"]
ground_truth = data["ground_truth"]

all_depth = data["all_median_depths"]
inlier_depth = data["inlier_median_depths"]

all_disparity = data["all_median_disparities"]
inlier_disparity = data["inlier_median_disparities"]

pnp_inliers = data["pnp_inliers"]
reprojection = data["reprojection_errors"]

# Calculate frame-to-frame movement
est_motion = np.diff(estimated, axis=0)
gt_motion = np.diff(ground_truth, axis=0)

est_distance = np.linalg.norm(est_motion, axis=1)
gt_distance = np.linalg.norm(gt_motion, axis=1)

percentage_error = (
    np.abs(est_distance - gt_distance) / gt_distance
) * 100

print("\nSTEREO DEPTH AND MOTION ANALYSIS")
print("=" * 100)

print(
    "Frame | Error % | All depth | Inlier depth | "
    "All disparity | Inlier disparity | PnP | Reproj"
)

print("-" * 100)

for i in range(len(est_distance)):
    print(
        f"{i:5d} | "
        f"{percentage_error[i]:7.2f} | "
        f"{all_depth[i]:9.2f} | "
        f"{inlier_depth[i]:12.2f} | "
        f"{all_disparity[i]:13.2f} | "
        f"{inlier_disparity[i]:16.2f} | "
        f"{pnp_inliers[i]:3d} | "
        f"{reprojection[i]:6.3f}"
    )

# Correlations between motion error and depth statistics
print("\nCORRELATION ANALYSIS")
print("-" * 50)

metrics = {
    "All median depth": all_depth,
    "Inlier median depth": inlier_depth,
    "All median disparity": all_disparity,
    "Inlier median disparity": inlier_disparity,
    "PnP inliers": pnp_inliers,
    "Reprojection error": reprojection
}

for name, values in metrics.items():
    valid = np.isfinite(values) & np.isfinite(percentage_error)

    if np.sum(valid) >= 3:
        correlation = np.corrcoef(
            percentage_error[valid],
            values[valid]
        )[0, 1]

        print(f"{name:25s}: {correlation:+.4f}")

metrics = {
    "Depth IQR": depth_iqr,
    "Depth Std": depth_std,
    "Spatial Coverage": spatial_coverage
}

for name, values in metrics.items():
    valid = np.isfinite(values) & np.isfinite(percentage_error)

    if np.sum(valid) >= 3:
        correlation = np.corrcoef(
            percentage_error[valid],
            values[valid]
        )[0, 1]

        print(f"{name:25s}: {correlation:+.4f}")
    else:
        print(f"{name:25s}: Not enough valid data")

print("\nPEARSON vs SPEARMAN CORRELATION")
print("-" * 65)

metrics = {
    "Depth Std": depth_std,
    "Depth IQR": depth_iqr,
    "Spatial Coverage": spatial_coverage,
    "Inlier Median Depth": inlier_depth,
    "PnP Inliers": pnp_inliers,
    "Reprojection Error": reprojection
}

for name, values in metrics.items():

    valid = (
        np.isfinite(values) &
        np.isfinite(percentage_error)
    )

    x = values[valid]
    y = percentage_error[valid]

    if len(x) >= 3 and np.std(x) > 0 and np.std(y) > 0:

        pearson = np.corrcoef(x, y)[0, 1]
        spearman, p_value = spearmanr(x, y)

        print(
            f"{name:23s} | "
            f"Pearson: {pearson:+.4f} | "
            f"Spearman: {spearman:+.4f} | "
            f"p-value: {p_value:.4f}"
        )

plt.figure(figsize=(10, 6))

plt.scatter(
    depth_std,
    percentage_error
)

plt.xlabel("Inlier Depth Standard Deviation (m)")
plt.ylabel("Translation Magnitude Error (%)")
plt.title("Depth Variation vs Translation Error")

plt.grid(True)
plt.tight_layout()
plt.show()

print("\nTOP 10 TRANSLATION ERRORS")
print("=" * 100)

print(
    "Transition | Error % | Depth Std | Depth IQR | "
    "Median Depth | Spatial Coverage | PnP | Reproj"
)

print("-" * 100)

sorted_indices = np.argsort(percentage_error)[::-1]

for i in sorted_indices[:10]:

    print(
        f"{i:5d} -> {i+1:<5d} | "
        f"{percentage_error[i]:7.2f} | "
        f"{depth_std[i]:9.2f} | "
        f"{depth_iqr[i]:9.2f} | "
        f"{inlier_depth[i]:12.2f} | "
        f"{spatial_coverage[i]:16.0f} | "
        f"{pnp_inliers[i]:3d} | "
        f"{reprojection[i]:6.3f}"
    )


print("\nBEST 5 TRANSITIONS")
print("=" * 100)

best_indices = np.argsort(percentage_error)[:5]

print(
    "Transition | Error % | Depth Std | Depth IQR | "
    "Median Depth | Spatial Coverage | PnP | Reproj"
)

for i in best_indices:
    print(
        f"{i:5d} -> {i+1:<5d} | "
        f"{percentage_error[i]:7.2f} | "
        f"{depth_std[i]:9.2f} | "
        f"{depth_iqr[i]:9.2f} | "
        f"{inlier_depth[i]:12.2f} | "
        f"{spatial_coverage[i]:16.0f} | "
        f"{pnp_inliers[i]:3d} | "
        f"{reprojection[i]:6.3f}"
    )


print("\nERROR QUARTILE COMPARISON")
print("=" * 85)

low_threshold = np.percentile(percentage_error, 25)
high_threshold = np.percentile(percentage_error, 75)

low_mask = percentage_error <= low_threshold
high_mask = percentage_error >= high_threshold

comparison_metrics = {
    "Depth Std": depth_std,
    "Depth IQR": depth_iqr,
    "Median Depth": inlier_depth,
    "Spatial Coverage": spatial_coverage,
    "PnP Inliers": pnp_inliers,
    "Reprojection Error": reprojection
}

print(f"Low-error threshold:  {low_threshold:.2f}%")
print(f"High-error threshold: {high_threshold:.2f}%")

print("\nMetric                  | Low-error median | High-error median")
print("-" * 70)

for name, values in comparison_metrics.items():

    low_values = values[low_mask]
    high_values = values[high_mask]

    low_values = low_values[np.isfinite(low_values)]
    high_values = high_values[np.isfinite(high_values)]

    print(
        f"{name:23s} | "
        f"{np.median(low_values):16.3f} | "
        f"{np.median(high_values):17.3f}"
    )

print("\nDEPTH DISTRIBUTION SHAPE ANALYSIS")
print("=" * 70)

depth_spread_ratio = depth_std / depth_iqr

for name, mask in [
    ("Low-error group", low_mask),
    ("High-error group", high_mask)
]:
    values = depth_spread_ratio[mask]
    values = values[np.isfinite(values)]

    print(
        f"{name:20s}: "
        f"Median Std/IQR = {np.median(values):.3f}"
    )

print("\nSELECTED TRANSITIONS")
print("-" * 70)

for i in [8, 23, 24]:
    print(
        f"{i} -> {i+1}: "
        f"Error={percentage_error[i]:.2f}%, "
        f"Q25={depth_q25[i]:.2f}m, "
        f"Q75={depth_q75[i]:.2f}m, "
        f"IQR={depth_iqr[i]:.2f}m, "
        f"Std={depth_std[i]:.2f}m"
    )
