
import numpy as np
import matplotlib.pyplot as plt


def plot_trajectory(trajectory, save_path=None, show=True):
    """
    Plot a camera trajectory in 3D.

    Parameters
    ----------
    trajectory : numpy.ndarray
        Camera positions with shape (N, 3).

    save_path : str, optional
        Path to save the plot.

    show : bool
        Whether to display the plot.
    """

    trajectory = np.asarray(trajectory, dtype=np.float64)

    if trajectory.ndim != 2 or trajectory.shape[1] != 3:
        raise ValueError("Trajectory must have shape (N, 3)")

    if len(trajectory) < 2:
        raise ValueError("At least two trajectory points are required")

    if not np.all(np.isfinite(trajectory)):
        raise ValueError("Trajectory contains invalid values")

    fig = plt.figure(figsize=(10, 7))
    ax = fig.add_subplot(111, projection="3d")

    x = trajectory[:, 0]
    y = trajectory[:, 1]
    z = trajectory[:, 2]

    ax.plot(x, y, z, label="Camera trajectory")
    ax.scatter(x[0], y[0], z[0], marker="o", s=60, label="Start")
    ax.scatter(x[-1], y[-1], z[-1], marker="^", s=60, label="Current position")

    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    ax.set_zlabel("Z (m)")

    ax.set_title("Visual Odometry Trajectory")
    ax.legend()
    ax.grid(True)

    # Keep the three axes at approximately equal scale.
    ranges = np.array([
        np.ptp(x),
        np.ptp(y),
        np.ptp(z)
    ])

    max_range = max(np.max(ranges), 0.1)

    mid_x = (np.max(x) + np.min(x)) / 2
    mid_y = (np.max(y) + np.min(y)) / 2
    mid_z = (np.max(z) + np.min(z)) / 2

    ax.set_xlim(mid_x - max_range / 2, mid_x + max_range / 2)
    ax.set_ylim(mid_y - max_range / 2, mid_y + max_range / 2)
    ax.set_zlim(mid_z - max_range / 2, mid_z + max_range / 2)

    plt.tight_layout()

    if save_path is not None:
        plt.savefig(save_path, dpi=200)
        print(f"Trajectory plot saved to: {save_path}")

    if show:
        plt.show()

    plt.close(fig)
