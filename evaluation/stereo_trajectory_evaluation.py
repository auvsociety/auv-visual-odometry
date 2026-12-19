
import numpy as np
import matplotlib.pyplot as plt


# Load metric trajectories
estimated = np.load("evaluation/artifacts/stereo_trajectory.npy")
ground_truth = np.load("evaluation/artifacts/stereo_ground_truth.npy")

assert estimated.shape == ground_truth.shape
assert estimated.shape[1] == 3

# Position error at each frame
errors = np.linalg.norm(
    estimated - ground_truth,
    axis=1
)

mean_ate = np.mean(errors)
rmse_ate = np.sqrt(np.mean(errors ** 2))
max_ate = np.max(errors)

print("\nSTEREO VO TRAJECTORY EVALUATION")
print("--------------------------------")
print("Frames:", len(estimated))
print("Mean ATE:", round(mean_ate, 4), "m")
print("RMSE ATE:", round(rmse_ate, 4), "m")
print("Maximum ATE:", round(max_ate, 4), "m")
print("Final position error:", round(errors[-1], 4), "m")

print("\nWORST 5 FRAMES")

for i in np.argsort(errors)[-5:][::-1]:
    print(f"Frame {i:02d}: {errors[i]:.4f} m")


# -----------------------------------------
# 3D TRAJECTORY
# -----------------------------------------

fig = plt.figure(figsize=(10, 6))
ax = fig.add_subplot(111, projection="3d")

ax.plot(
    estimated[:, 0],
    estimated[:, 1],
    estimated[:, 2],
    label="Stereo VO",
    linewidth=2
)

ax.plot(
    ground_truth[:, 0],
    ground_truth[:, 1],
    ground_truth[:, 2],
    label="Ground Truth",
    linewidth=2
)

ax.set_xlabel("X (m)")
ax.set_ylabel("Y (m)")
ax.set_zlabel("Z (m)")
ax.set_title("Stereo VO vs KITTI Ground Truth")
ax.legend()

plt.tight_layout()


# -----------------------------------------
# TOP-DOWN TRAJECTORY
# -----------------------------------------

plt.figure(figsize=(10, 6))

plt.plot(
    estimated[:, 0],
    estimated[:, 2],
    label="Stereo VO",
    linewidth=2
)

plt.plot(
    ground_truth[:, 0],
    ground_truth[:, 2],
    label="Ground Truth",
    linewidth=2
)

plt.xlabel("X (m)")
plt.ylabel("Z (m)")
plt.title("Stereo VO - Top View")
plt.axis("equal")
plt.grid(True)
plt.legend()

plt.tight_layout()


# -----------------------------------------
# FRAME-BY-FRAME ERROR
# -----------------------------------------

plt.figure(figsize=(10, 5))

plt.plot(errors, marker="o", label="Position error")
plt.axhline(
    mean_ate,
    linestyle="--",
    label=f"Mean ATE = {mean_ate:.3f} m"
)

plt.xlabel("Frame")
plt.ylabel("Position error (m)")
plt.title("Stereo VO Absolute Trajectory Error")
plt.grid(True)
plt.legend()

plt.tight_layout()
plt.show()
