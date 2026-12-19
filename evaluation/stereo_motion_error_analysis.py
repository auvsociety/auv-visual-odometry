
import numpy as np

# Load saved stereo VO results
data = np.load("evaluation/artifacts/stereo_vo_results.npz")

estimated = data["trajectory"]
ground_truth = data["ground_truth"]

pnp_inliers = data["pnp_inliers"]
correspondences = data["correspondences"]
reprojection_errors = data["reprojection_errors"]

# Calculate movement between consecutive frames
estimated_motion = np.diff(estimated, axis=0)
ground_truth_motion = np.diff(ground_truth, axis=0)

# Calculate translation magnitudes
estimated_distance = np.linalg.norm(estimated_motion, axis=1)
ground_truth_distance = np.linalg.norm(ground_truth_motion, axis=1)

# Magnitude errors
absolute_error = np.abs(estimated_distance - ground_truth_distance)

percentage_error = (
    absolute_error / ground_truth_distance
) * 100

distance_ratio = estimated_distance / ground_truth_distance

# Calculate direction errors
dot_products = np.sum(
    estimated_motion * ground_truth_motion, axis=1
)

denominators = estimated_distance * ground_truth_distance

cos_angles = np.clip(
    dot_products / denominators, -1.0, 1.0
)

direction_errors = np.degrees(np.arccos(cos_angles))

# Print overall statistics
print("\nSTEREO MOTION ERROR ANALYSIS")
print("--------------------------------")

print("Transitions:", len(estimated_distance))

print(
    f"Mean estimated movement: "
    f"{np.mean(estimated_distance):.4f} m"
)

print(
    f"Mean ground truth movement: "
    f"{np.mean(ground_truth_distance):.4f} m"
)

print(
    f"Mean absolute magnitude error: "
    f"{np.mean(absolute_error):.4f} m"
)

print(
    f"Mean percentage magnitude error: "
    f"{np.mean(percentage_error):.2f}%"
)

print(
    f"Mean distance ratio: "
    f"{np.mean(distance_ratio):.4f}"
)

print(
    f"Mean direction error: "
    f"{np.mean(direction_errors):.4f} degrees"
)

# Detailed frame-by-frame results
print("\nFRAME-BY-FRAME DIAGNOSTICS")
print("---------------------------------------------------------------")
print(
    "Frame | Est(m) | GT(m) | Error(m) | Error(%) | "
    "PnP | Corr | Reproj(px)"
)
print("---------------------------------------------------------------")

for i in range(len(estimated_distance)):
    print(
        f"{i:5d} | "
        f"{estimated_distance[i]:6.3f} | "
        f"{ground_truth_distance[i]:5.3f} | "
        f"{absolute_error[i]:8.3f} | "
        f"{percentage_error[i]:8.2f} | "
        f"{pnp_inliers[i]:3d} | "
        f"{correspondences[i]:4d} | "
        f"{reprojection_errors[i]:10.3f}"
    )

# Find the 10 worst transitions by percentage magnitude error
worst_indices = np.argsort(percentage_error)[-10:][::-1]

print("\nWORST 10 TRANSITIONS BY MAGNITUDE ERROR")
print("---------------------------------------------------------------")

for i in worst_indices:
    print(
        f"Frame {i}->{i+1}: "
        f"Error={percentage_error[i]:.2f}% | "
        f"Distance ratio={distance_ratio[i]:.3f} | "
        f"PnP={pnp_inliers[i]} | "
        f"Correspondences={correspondences[i]} | "
        f"Reprojection={reprojection_errors[i]:.3f}px"
    )
