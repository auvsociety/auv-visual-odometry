import numpy as np
import matplotlib.pyplot as plt

# Load estimated camera positions
trajectory = np.load("evaluation/artifacts/trajectory.npy")

# Extract X, Y and Z coordinates
x = trajectory[:, 0]
y = trajectory[:, 1]
z = trajectory[:, 2]

# Calculate movement between consecutive positions
steps = np.linalg.norm(
    np.diff(trajectory, axis=0),
    axis=1
)

print("Total estimated positions:", len(trajectory))
print("Average step length:", np.mean(steps))
print("Total estimated path length:", np.sum(steps))

net_displacement = np.linalg.norm(
    trajectory[-1] - trajectory[0]
)

print("Net displacement:", net_displacement)

# Create 3D figure
fig = plt.figure(figsize=(10, 7))
ax = fig.add_subplot(111, projection="3d")

# Draw camera trajectory
ax.plot(x, y, z, linewidth=2, label="Camera trajectory")

# Mark starting and ending positions
ax.scatter(x[0], y[0], z[0],
           color="green", s=80, label="Start")

ax.scatter(x[-1], y[-1], z[-1],
           color="red", s=80, label="End")

# Labels and title
ax.set_xlabel("X position")
ax.set_ylabel("Y position")
ax.set_zlabel("Z position")

ax.set_title("Visual Odometry - 3D Camera Trajectory")
ax.legend()

plt.tight_layout()
plt.show()
