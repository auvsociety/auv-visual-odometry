
import numpy as np

from oakd_vo.calibration import CameraIntrinsics
from oakd_vo.depth_processor import sample_depth


def generate_rgbd_correspondences(
    previous_points,
    current_points,
    previous_depth,
    intrinsics,
    depth_radius=2,
    min_depth=0.0,
    max_depth=None
):
    """
    Generate 3D-to-2D correspondences for RGB-D visual odometry.

    Parameters:
        previous_points: Nx2 feature coordinates in previous RGB frame.
        current_points:  Nx2 corresponding coordinates in current RGB frame.
        previous_depth:  Previous depth image, already converted to metres.
        intrinsics:      CameraIntrinsics for the aligned RGB-depth geometry.
        depth_radius:    Radius of neighbourhood used for median depth.
        min_depth:       Minimum accepted depth in metres.
        max_depth:       Optional maximum accepted depth in metres.

    Returns:
        points_3d:       Mx3 previous-frame 3D points, in metres.
        image_points:    Mx2 corresponding current-frame pixels.
        valid_indices:   Original match indices retained.
        sampled_depths:  M accepted depth measurements, in metres.
    """

    previous_points = np.asarray(
        previous_points, dtype=np.float32
    ).reshape(-1, 2)

    current_points = np.asarray(
        current_points, dtype=np.float32
    ).reshape(-1, 2)

    previous_depth = np.asarray(
        previous_depth, dtype=np.float32
    )

    if len(previous_points) != len(current_points):
        raise ValueError(
            'Previous and current point counts must match'
        )

    if previous_depth.ndim != 2:
        raise ValueError('Depth image must be a 2D array')

    if previous_depth.shape != (
        intrinsics.height, intrinsics.width
    ):
        raise ValueError(
            'Depth dimensions must match the calibrated image '
            f'geometry: expected {(intrinsics.height, intrinsics.width)}, '
            f'got {previous_depth.shape}'
        )

    if depth_radius < 0:
        raise ValueError('Depth radius cannot be negative')

    if min_depth < 0:
        raise ValueError('Minimum depth cannot be negative')

    if max_depth is not None and max_depth <= min_depth:
        raise ValueError('Maximum depth must exceed minimum depth')

    points_3d = []
    image_points = []
    valid_indices = []
    sampled_depths = []

    for index, (previous_pixel, current_pixel) in enumerate(
        zip(previous_points, current_points)
    ):

        u, v = previous_pixel

        if not np.all(np.isfinite(previous_pixel)):
            continue

        if not np.all(np.isfinite(current_pixel)):
            continue

        depth = sample_depth(
            previous_depth,
            u,
            v,
            radius=depth_radius
        )

        if depth is None:
            continue

        if depth <= min_depth:
            continue

        if max_depth is not None and depth > max_depth:
            continue

        try:
            point_3d = intrinsics.backproject(
                float(u),
                float(v),
                depth
            )
        except ValueError:
            continue

        points_3d.append(point_3d)
        image_points.append(current_pixel)
        valid_indices.append(index)
        sampled_depths.append(depth)

    return (
        np.asarray(points_3d, dtype=np.float32).reshape(-1, 3),
        np.asarray(image_points, dtype=np.float32).reshape(-1, 2),
        np.asarray(valid_indices, dtype=np.int32),
        np.asarray(sampled_depths, dtype=np.float32)
    )
