
import numpy as np


class PoseAccumulator:

    def __init__(self):

        # Camera-to-world transformation.
        self.current_pose = np.eye(4, dtype=np.float64)

        # Store camera positions in world coordinates.
        self.positions = [
            np.zeros(3, dtype=np.float64)
        ]

        # Store complete camera-to-world transformations.
        self.poses = [
            self.current_pose.copy()
        ]

    def update(self, rotation, translation):
        """
        Accumulate one frame-to-frame PnP transformation.

        PnP convention:
            P_current = R @ P_previous + t

        Accumulation:
            T_world_current =
                T_world_previous @ inverse(T_current_previous)

        Parameters:
            rotation: 3x3 previous-to-current rotation.
            translation: 3-element previous-to-current translation.

        Returns:
            Current camera position in world coordinates.
        """

        rotation = np.asarray(
            rotation, dtype=np.float64
        )

        translation = np.asarray(
            translation, dtype=np.float64
        ).reshape(3)

        if rotation.shape != (3, 3):
            raise ValueError('Rotation must be 3x3')

        if not np.all(np.isfinite(rotation)):
            raise ValueError('Rotation contains invalid values')

        if not np.all(np.isfinite(translation)):
            raise ValueError('Translation contains invalid values')

        if not np.allclose(
            rotation.T @ rotation,
            np.eye(3),
            atol=1e-3
        ):
            raise ValueError('Rotation matrix is not orthogonal')

        if not np.isclose(
            np.linalg.det(rotation),
            1.0,
            atol=1e-3
        ):
            raise ValueError('Rotation determinant must be +1')

        # Construct previous-camera to current-camera transform.
        transform = np.eye(4, dtype=np.float64)

        transform[:3, :3] = rotation
        transform[:3, 3] = translation

        # Invert it to obtain current-camera to previous-camera.
        inverse_transform = np.linalg.inv(transform)

        # Accumulate camera-to-world pose.
        self.current_pose = (
            self.current_pose @ inverse_transform
        )

        position = self.current_pose[:3, 3].copy()

        self.poses.append(self.current_pose.copy())
        self.positions.append(position.copy())

        return position

    def get_current_pose(self):
        return self.current_pose.copy()

    def get_trajectory(self):
        return np.asarray(self.positions, dtype=np.float64)

    def get_all_poses(self):
        return np.asarray(self.poses, dtype=np.float64)

    def reset(self):

        self.current_pose = np.eye(4, dtype=np.float64)

        self.positions = [
            np.zeros(3, dtype=np.float64)
        ]

        self.poses = [
            self.current_pose.copy()
        ]
