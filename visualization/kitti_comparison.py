
import numpy as np
import matplotlib.pyplot as plt

# Load trajectories
estimated = np.load("evaluation/artifacts/kitti_trajectory.npy")
ground_truth = np.load("evaluation/artifacts/kitti_ground_truth.npy")

# Extract coordinates
x_est, y_est, z_est = estimated.T
x_gt, y_gt, z_gt = ground_truth.T

# Create 3D comparison
fig = plt.figure(figsize=(11, 8))
ax = fig.add_subplot(111, projection="3d")

ax.plot(
    x_est, y_est, z_est,
    label="Estimated VO",
    linewidth=2
)

ax.plot(
    x_gt, y_gt, z_gt,
    label="KITTI Ground Truth",
    linewidth=2
)

ax.scatter(x_est[0], y_est[0], z_est[0], marker="o", label="VO Start")
ax.scatter(x_gt[-1], y_gt[-1], z_gt[-1], marker="x", label="GT End")

ax.set_xlabel("X")
ax.set_ylabel("Y")
ax.set_zlabel("Z")

ax.set_title("KITTI Visual Odometry vs Ground Truth")
ax.legend()

plt.tight_layout()
plt.show()


# Top-down comparison
plt.figure(figsize=(10, 7))

plt.plot(x_est, z_est, label="Estimated VO", linewidth=2)
plt.plot(x_gt, z_gt, label="KITTI Ground Truth", linewidth=2)

plt.xlabel("X")
plt.ylabel("Z")
plt.title("Top-Down Camera Trajectory")
plt.axis("equal")
plt.legend()
plt.grid(True)

plt.show()
