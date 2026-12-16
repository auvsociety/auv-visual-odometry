
import numpy as np


def reconstruct_3d_points(
    keypoints,
    matches,
    depths,
    fx,
    fy,
    cx,
    cy
):
    """
    Back-project matched image features into 3D camera coordinates.

    Returns:
        points_3d: Nx3 array [X, Y, Z]
        pixels: Nx2 array [u, v]
    """

    points_3d = []
    pixels = []

    for match, depth in zip(matches, depths):

        if not np.isfinite(depth) or depth <= 0:
            continue

        u, v = keypoints[match.queryIdx].pt

        X = (u - cx) * depth / fx
        Y = (v - cy) * depth / fy
        Z = depth

        points_3d.append([X, Y, Z])
        pixels.append([u, v])

    return (
        np.asarray(points_3d, dtype=np.float64).reshape(-1, 3),
        np.asarray(pixels, dtype=np.float64).reshape(-1, 2)
    )
