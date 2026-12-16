
import cv2


def match_temporal_features(
    image1,
    image2,
    nfeatures=2000,
    ratio_threshold=0.75
):
    """
    Match features between two consecutive left-camera frames.
    """

    orb = cv2.ORB_create(nfeatures=nfeatures)

    kp1, des1 = orb.detectAndCompute(image1, None)
    kp2, des2 = orb.detectAndCompute(image2, None)

    if des1 is None or des2 is None:
        return kp1, kp2, []

    matcher = cv2.BFMatcher(cv2.NORM_HAMMING)

    matches = matcher.knnMatch(des1, des2, k=2)

    good_matches = []

    for pair in matches:
        if len(pair) < 2:
            continue

        m, n = pair

        if m.distance < ratio_threshold * n.distance:
            good_matches.append(m)

    return kp1, kp2, good_matches
