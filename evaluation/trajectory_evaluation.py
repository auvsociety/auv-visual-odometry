
import numpy as np
import matplotlib.pyplot as plt


def align_trajectories(estimated, ground_truth):

    # Calculate centroids
    mean_est = np.mean(estimated, axis=0)
    mean_gt = np.mean(ground_truth, axis=0)

    # Center both trajectories
    est_centered = estimated - mean_est
    gt_centered = ground_truth - mean_gt

    # Calculate covariance
    covariance = gt_centered.T @ est_centered / len(estimated)

    U, singular_values, Vt = np.linalg.svd(covariance)

    # Correct reflection if necessary
    correction = np.eye(3)

    if np.linalg.det(U @ Vt) < 0:
        correction[2, 2] = -1

    # Calculate rotation
    R = U @ correction @ Vt

    # Calculate scale
    variance = np.mean(np.sum(est_centered ** 2, axis=1))

    scale = np.sum(singular_values * np.diag(correction)) / variance

    # Calculate translation
    translation = mean_gt - scale * (R @ mean_est)

    # Align estimated trajectory
    aligned = (scale * (R @ estimated.T)).T + translation

    return aligned, scale, R, translation


# Load trajectories
estimated = np.load("evaluation/artifacts/kitti_trajectory.npy")
ground_truth = np.load("evaluation/artifacts/kitti_ground_truth.npy")

# Align
aligned, scale, R, translation = align_trajectories(
    estimated,
    ground_truth
)

# Calculate ATE
errors = np.linalg.norm(aligned - ground_truth, axis=1)

rmse = np.sqrt(np.mean(errors ** 2))
mean_error = np.mean(errors)
max_error = np.max(errors)

print("TRAJECTORY EVALUATION")
print("---------------------")
print("Scale factor:", scale)
print("Mean ATE:", mean_error)
print("RMSE ATE:", rmse)
print("Maximum ATE:", max_error)

# Plot aligned trajectories
fig = plt.figure(figsize=(11, 8))
ax = fig.add_subplot(111, projection="3d")

ax.plot(
    aligned[:, 0],
    aligned[:, 1],
    aligned[:, 2],
    label="Aligned VO",
    linewidth=2
)

ax.plot(
    ground_truth[:, 0],
    ground_truth[:, 1],
    ground_truth[:, 2],
    label="Ground Truth",
    linewidth=2
)

ax.set_xlabel("X")
ax.set_ylabel("Y")
ax.set_zlabel("Z")
ax.set_title("Aligned KITTI Trajectories")
ax.legend()

plt.tight_layout()
plt.show()

# Plot top-down view
plt.figure(figsize=(10, 7))

plt.plot(
    aligned[:, 0],
    aligned[:, 2],
    label="Aligned VO"
)

plt.plot(
    ground_truth[:, 0],
    ground_truth[:, 2],
    label="Ground Truth"
)

plt.xlabel("X")
plt.ylabel("Z")
plt.title("Aligned Trajectory - Top View")
plt.axis("equal")
plt.grid(True)
plt.legend()

plt.show()

# FRAME-WISE ATE
plt.figure(figsize=(11, 5))

plt.plot(
    range(len(errors)),
    errors,
    marker="o",
    markersize=4,
    linewidth=1.5
)

plt.axhline(
    mean_error,
    linestyle="--",
    label=f"Mean ATE = {mean_error:.3f} m"
)

plt.xlabel("Frame Number")
plt.ylabel("Position Error (m)")
plt.title("Absolute Trajectory Error - Frame by Frame")
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.show()

# Identify the worst frames
worst_frames = np.argsort(errors)[-5:][::-1]

print("\nTOP 5 WORST FRAMES")
for frame in worst_frames:
    print(
        f"Frame {frame:02d}: "
        f"ATE = {errors[frame]:.3f} m"
    )
