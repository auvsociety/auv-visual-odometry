
import cv2
import numpy as np


class ORBFeatureTracker:

    def __init__(
        self,
        max_features=2000,
        scale_factor=1.2,
        n_levels=8,
        ratio_threshold=0.75
    ):

        self.orb = cv2.ORB_create(
            nfeatures=max_features,
            scaleFactor=scale_factor,
            nlevels=n_levels
        )

        self.matcher = cv2.BFMatcher(
            cv2.NORM_HAMMING,
            crossCheck=False
        )

        self.ratio_threshold = ratio_threshold

    @staticmethod
    def to_grayscale(image):

        if image is None:
            raise ValueError('Input image is None')

        if image.ndim == 2:
            return image

        if image.ndim == 3 and image.shape[2] == 3:
            return cv2.cvtColor(
                image,
                cv2.COLOR_BGR2GRAY
            )

        raise ValueError(
            f'Unsupported image shape: {image.shape}'
        )

    def track(self, previous_image, current_image):
        """
        Detect and match ORB features between two consecutive images.

        Returns:
            previous_points: Nx2 float32 pixel coordinates
            current_points:  Nx2 float32 pixel coordinates
            good_matches:   accepted OpenCV DMatch objects
        """

        previous_gray = self.to_grayscale(previous_image)
        current_gray = self.to_grayscale(current_image)

        if previous_gray.shape != current_gray.shape:
            raise ValueError(
                'Previous and current images must have '
                'the same dimensions'
            )

        previous_keypoints, previous_descriptors = (
            self.orb.detectAndCompute(previous_gray, None)
        )

        current_keypoints, current_descriptors = (
            self.orb.detectAndCompute(current_gray, None)
        )

        empty_points = np.empty((0, 2), dtype=np.float32)

        if (
            previous_descriptors is None
            or current_descriptors is None
        ):
            return empty_points, empty_points.copy(), []

        if (
            len(previous_descriptors) < 2
            or len(current_descriptors) < 2
        ):
            return empty_points, empty_points.copy(), []

        candidate_matches = self.matcher.knnMatch(
            previous_descriptors,
            current_descriptors,
            k=2
        )

        good_matches = []

        for pair in candidate_matches:

            if len(pair) < 2:
                continue

            best_match, second_match = pair

            if (
                best_match.distance
                < self.ratio_threshold * second_match.distance
            ):
                good_matches.append(best_match)

        good_matches.sort(key=lambda match: match.distance)

        previous_points = np.array(
            [
                previous_keypoints[match.queryIdx].pt
                for match in good_matches
            ],
            dtype=np.float32
        ).reshape(-1, 2)

        current_points = np.array(
            [
                current_keypoints[match.trainIdx].pt
                for match in good_matches
            ],
            dtype=np.float32
        ).reshape(-1, 2)

        return previous_points, current_points, good_matches
