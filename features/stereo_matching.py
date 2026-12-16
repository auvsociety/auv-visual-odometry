
import cv2


def match_stereo_features(
    left,
    right,
    nfeatures=2000,
    ratio_threshold=0.75,
    max_vertical_error=2.0,
    min_disparity=1.0
):
    """
    Detect and match features between rectified stereo images.

    Returns:
        kp_left
        kp_right
        stereo_matches
        disparities
        vertical_errors
        ratio_match_count
    """

    orb = cv2.ORB_create(nfeatures=nfeatures)

    kp_left, des_left = orb.detectAndCompute(left, None)
    kp_right, des_right = orb.detectAndCompute(right, None)

    if des_left is None or des_right is None:
        return kp_left, kp_right, [], [], [], 0

    matcher = cv2.BFMatcher(cv2.NORM_HAMMING)

    matches = matcher.knnMatch(
        des_left,
        des_right,
        k=2
    )

    good_matches = []

    for pair in matches:
        if len(pair) < 2:
            continue

        m, n = pair

        if m.distance < ratio_threshold * n.distance:
            good_matches.append(m)

    stereo_matches = []
    disparities = []
    vertical_errors = []

    for match in good_matches:

        x_left, y_left = kp_left[match.queryIdx].pt
        x_right, y_right = kp_right[match.trainIdx].pt

        vertical_error = abs(y_left - y_right)
        disparity = x_left - x_right

        if vertical_error > max_vertical_error:
            continue

        if disparity < min_disparity:
            continue

        stereo_matches.append(match)
        disparities.append(disparity)
        vertical_errors.append(vertical_error)

    return (
        kp_left,
        kp_right,
        stereo_matches,
        disparities,
        vertical_errors,
        len(good_matches)
    )
