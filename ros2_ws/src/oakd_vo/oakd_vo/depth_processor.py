
import numpy as np


def depth_to_meters(depth_image, encoding):
    """
    Convert a ROS depth image array into metres.

    Supported encodings:
        16UC1: millimetres
        32FC1: metres
    """

    if encoding == '16UC1':
        depth_m = depth_image.astype(np.float32) / 1000.0

    elif encoding == '32FC1':
        depth_m = depth_image.astype(np.float32)

    else:
        raise ValueError(
            f'Unsupported depth encoding: {encoding}'
        )

    invalid = (
        ~np.isfinite(depth_m) |
        (depth_m <= 0)
    )

    depth_m[invalid] = np.nan

    return depth_m


def sample_depth(depth_image, u, v, radius=2):
    """
    Estimate depth around pixel (u, v) using the median
    of a local neighbourhood.

    depth_image must already be in metres.
    """

    height, width = depth_image.shape[:2]

    u = int(round(u))
    v = int(round(v))

    if not (0 <= u < width and 0 <= v < height):
        return None

    x_min = max(0, u - radius)
    x_max = min(width, u + radius + 1)

    y_min = max(0, v - radius)
    y_max = min(height, v + radius + 1)

    patch = depth_image[y_min:y_max, x_min:x_max]

    valid_depths = patch[np.isfinite(patch)]

    if valid_depths.size == 0:
        return None

    return float(np.median(valid_depths))


def depth_to_disparity(depth, fx, baseline):
    """
    Derive disparity-equivalent values from metric depth.

    depth: metres
    fx: focal length in pixels
    baseline: metres

    disparity = fx * baseline / depth
    """

    if depth <= 0 or fx <= 0 or baseline <= 0:
        return None

    return (fx * baseline) / depth
