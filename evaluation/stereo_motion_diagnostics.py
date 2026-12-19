
import numpy as np
import matplotlib.pyplot as plt

estimated = np.load("evaluation/artifacts/stereo_trajectory.npy")
ground_truth = np.load("evaluation/artifacts/stereo_ground_truth.npy")

# Movement between consecutive frames
estimated_steps = np.diff(estimated, axis=0)
gt_steps = np.diff(ground_truth, axis=0)

# Translation magnitude per frame
estimated_distance = np.linalg.norm(estimated_steps, axis=1)
gt_distance = np.linalg.norm(gt_steps, axis=1)

# Translation magnitude ratio
ratios = estimated_distance / np.maximum(gt_distance, 1e-9)

# Direction difference
cos_angles = np.sum(
    estimated_steps * gt_steps, axis=1
) / np.maximum(
    estimated_distance * gt_distance, 1e-9
)

cos_angles = np.clip(cos_angles, -1.0, 1.0)
direction_errors = np.degrees(np.arccos(cos_angles))

print("\nSTEREO MOTION DIAGNOSTICS")
print("-------------------------")
print("Frames:", len(estimated_steps))
print(f"Mean estimated movement: {np.mean(estimated_distance):.4f} m")
print(f"Mean GT movement:        {np.mean(gt_distance):.4f} m")
print(f"Mean movement ratio:     {np.mean(ratios):.4f}")
print(f"Mean direction error:    {np.mean(direction_errors):.4f} degrees")

print("\nWORST 5 DIRECTION ERRORS")
for i in np.argsort(direction_errors)[-5:][::-1]:
    print(
        f"Frame {i}->{i+1}: "
        f"Direction error = {direction_errors[i]:.3f} deg, "
        f"Distance ratio = {ratios[i]:.3f}"
    )

# Plot 1: Movement magnitude
plt.figure(figsize=(10, 6))
plt.plot(estimated_distance, label="Stereo VO")
plt.plot(gt_distance, label="Ground Truth")
plt.title("Translation Magnitude per Frame")
plt.xlabel("Frame transition")
plt.ylabel("Movement (m)")
plt.legend()
plt.grid()
plt.tight_layout()

# Plot 2: Translation magnitude ratio
plt.figure(figsize=(10, 6))
plt.plot(ratios, marker="o")
plt.axhline(1.0, linestyle="--")
plt.title("Estimated / Ground Truth Translation Ratio")
plt.xlabel("Frame transition")
plt.ylabel("Distance ratio")
plt.grid()
plt.tight_layout()

# Plot 3: Direction error
plt.figure(figsize=(10, 6))
plt.plot(direction_errors, marker="o")
plt.title("Translation Direction Error per Frame")
plt.xlabel("Frame transition")
plt.ylabel("Angle error (degrees)")
plt.grid()
plt.tight_layout()

plt.show()
