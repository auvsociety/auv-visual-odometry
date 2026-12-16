
import numpy as np


def disparity_to_depth(disparities, focal_length, baseline):
    """
    Convert stereo disparity into metric depth.

    Z = (f * B) / d

    Inputs:
        disparities: disparity values in pixels
        focal_length: focal length in pixels
        baseline: camera separation in metres

    Returns:
        Depth values in metres
    """

    disparities = np.asarray(disparities, dtype=np.float64)

    if focal_length <= 0 or baseline <= 0:
        raise ValueError("Focal length and baseline must be positive")

    depths = np.full(disparities.shape, np.nan)

    valid = (
        np.isfinite(disparities)
        & (disparities > 0)
    )

    depths[valid] = (
        focal_length * baseline / disparities[valid]
    )

    return depths
