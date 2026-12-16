import cv2
import numpy as np


def compute_sgbm_disparity(
    left,
    right,
    min_disparity=0,
    num_disparities=128,
    block_size=5,
    uniqueness_ratio=10,
    speckle_window_size=100,
    speckle_range=2
):
    """
    Compute a dense stereo disparity map using StereoSGBM.

    Inputs:
        left, right: Rectified grayscale uint8 images.

    Returns:
        Dense disparity map in pixels.
        Invalid disparities are represented by NaN.
    """

    left = np.asarray(left)
    right = np.asarray(right)

    if left.ndim != 2 or right.ndim != 2:
        raise ValueError("Both images must be grayscale")

    if left.shape != right.shape:
        raise ValueError("Left and right image dimensions must match")

    if left.dtype != np.uint8 or right.dtype != np.uint8:
        raise TypeError("Images must have uint8 data type")

    if num_disparities <= 0 or num_disparities % 16 != 0:
        raise ValueError("num_disparities must be a positive multiple of 16")

    if block_size <= 0 or block_size % 2 == 0:
        raise ValueError("block_size must be a positive odd number")

    matcher = cv2.StereoSGBM_create(
        minDisparity=min_disparity,
        numDisparities=num_disparities,
        blockSize=block_size,
        P1=8 * block_size ** 2,
        P2=32 * block_size ** 2,
        disp12MaxDiff=1,
        preFilterCap=31,
        uniquenessRatio=uniqueness_ratio,
        speckleWindowSize=speckle_window_size,
        speckleRange=speckle_range,
        mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY
    )

    disparity_raw = matcher.compute(left, right)

    # OpenCV stores disparity with a fixed-point scale of 16.
    disparity = disparity_raw.astype(np.float32) / 16.0

    # The invalid value is encoded as (minDisparity - 1) * 16.
    invalid_value = (min_disparity - 1) * 16

    valid = (
        (disparity_raw > invalid_value)
        & np.isfinite(disparity)
        & (disparity > 0)
    )

    disparity[~valid] = np.nan

    return disparity


def sample_disparity_at_keypoints(
    disparity_map,
    keypoints,
    window_size=5,
    min_valid_samples=3
):
    """
    Sample dense disparity around image keypoints.

    Uses the median of valid disparities inside a local window.

    Returns:
        One disparity value per keypoint.
        NaN when insufficient valid disparity samples exist.
    """

    disparity_map = np.asarray(disparity_map)

    if disparity_map.ndim != 2:
        raise ValueError("Disparity map must be two-dimensional")

    if window_size <= 0 or window_size % 2 == 0:
        raise ValueError("window_size must be a positive odd number")

    if min_valid_samples <= 0:
        raise ValueError("min_valid_samples must be positive")

    height, width = disparity_map.shape
    half = window_size // 2

    sampled_disparities = np.full(
        len(keypoints),
        np.nan,
        dtype=np.float32
    )

    for i, keypoint in enumerate(keypoints):

        u, v = keypoint.pt

        x = int(round(u))
        y = int(round(v))

        if not (0 <= x < width and 0 <= y < height):
            continue

        x0 = max(0, x - half)
        x1 = min(width, x + half + 1)

        y0 = max(0, y - half)
        y1 = min(height, y + half + 1)

        patch = disparity_map[y0:y1, x0:x1]

        valid_values = patch[
            np.isfinite(patch) & (patch > 0)
        ]

        if len(valid_values) < min_valid_samples:
            continue

        sampled_disparities[i] = np.median(valid_values)

    return sampled_disparities
