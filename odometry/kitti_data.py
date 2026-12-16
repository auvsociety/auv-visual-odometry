import os
import glob
import cv2
import numpy as np


class KITTIData:

    def __init__(self, dataset_path):

        self.dataset_path = dataset_path

        self.left_dir = os.path.join(
            dataset_path, "image_l"
        )

        self.right_dir = os.path.join(
            dataset_path, "image_r"
        )

        self.left_images = sorted(
            glob.glob(os.path.join(self.left_dir, "*.png"))
        )

        self.right_images = sorted(
            glob.glob(os.path.join(self.right_dir, "*.png"))
        )

        # Load calibration
        calib_path = os.path.join(
            dataset_path, "calib.txt"
        )

        #calib_values = np.loadtxt(calib_path)

        calib_values = np.loadtxt(calib_path).flatten()

        if calib_values.size != 24:
            raise ValueError("Invalid calibration file")

        self.P0 = calib_values[:12].reshape(3, 4)
        self.P1 = calib_values[12:].reshape(3, 4)

        self.K = self.P0[:, :3]

        # Load ground-truth poses
        poses_path = os.path.join(
            dataset_path, "poses.txt"
        )

        pose_values = np.loadtxt(poses_path)

        if pose_values.ndim != 2 or pose_values.shape[1] != 12:
            raise ValueError("Invalid ground-truth pose format")

        self.poses = pose_values.reshape(-1, 3, 4)

        # Validate sequence
        if not (
            len(self.left_images)
            == len(self.right_images)
            == len(self.poses)
        ):
            raise ValueError("Dataset counts do not match")

        print("KITTI Data Loaded")
        print("Left images:", len(self.left_images))
        print("Right images:", len(self.right_images))
        print("Ground-truth poses:", len(self.poses))

    def get_left_image(self, index):

        image = cv2.imread(
            self.left_images[index],
            cv2.IMREAD_GRAYSCALE
        )

        if image is None:
            raise ValueError("Could not load left image")

        return image

    def get_right_image(self, index):

        image = cv2.imread(
            self.right_images[index],
            cv2.IMREAD_GRAYSCALE
        )

        if image is None:
            raise ValueError("Could not load right image")

        return image

    def get_ground_truth(self, index):

        return self.poses[index]
