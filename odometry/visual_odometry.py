import cv2
import numpy as np

# Load video
cap = cv2.VideoCapture("datasets/laptop_test.mp4.mp4")

if not cap.isOpened():
    print("Error opening video")
    exit()

# Approximate camera intrinsic matrix
K = np.array([
    [1000, 0, 960],
    [0, 1000, 540],
    [0, 0, 1]
], dtype=np.float64)

# ORB feature detector
orb = cv2.ORB_create(nfeatures=1000)

# Brute Force matcher
bf = cv2.BFMatcher(cv2.NORM_HAMMING)

# Initial camera pose
R_world_camera = np.eye(3)
camera_position = np.zeros((3, 1))

# Monocular translation scale
scale = 1.0

# Store trajectory
trajectory = [camera_position.copy()]

# Read first frame
ret, prev_frame = cap.read()

if not ret:
    print("Could not read video")
    exit()

prev_gray = cv2.cvtColor(prev_frame, cv2.COLOR_BGR2GRAY)
kp1, des1 = orb.detectAndCompute(prev_gray, None)

frame_count = 0

print("Visual Odometry Initialized")

'''while True:

    ret, frame = cap.read()

    if not ret:
        break'''

#FRAME_GAP = 5

#FRAME_GAP = 3

FRAME_GAP = 10

while True:
    for _ in range(FRAME_GAP - 1):
        ret, frame = cap.read()
        if not ret:
            break

    if not ret:
        break

    ret, frame = cap.read()
    if not ret:
        break

    frame_count += 1

    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

    # Detect features in the current frame
    kp2, des2 = orb.detectAndCompute(gray, None)

    if des1 is None or des2 is None:
        prev_gray = gray
        kp1, des1 = kp2, des2
        continue

    # Match features between consecutive frames
    matches = bf.knnMatch(des1, des2, k=2)

    good_matches = []

    for pair in matches:
        if len(pair) == 2:
            m, n = pair

            if m.distance < 0.75 * n.distance:
                good_matches.append(m)

    # Estimate relative camera motion
    if len(good_matches) >= 8:

        pts1 = np.float32([
            kp1[m.queryIdx].pt for m in good_matches
        ])

        pts2 = np.float32([
            kp2[m.trainIdx].pt for m in good_matches
        ])

        E, mask = cv2.findEssentialMat(
            pts1,
            pts2,
            K,
            method=cv2.RANSAC,
            prob=0.999,
            threshold=1.0
        )

        if E is not None and mask is not None:

            ransac_inliers = np.count_nonzero(mask)

            retval, R, t, pose_mask = cv2.recoverPose(
                E,
                pts1,
                pts2,
                K,
                mask=mask.copy()
            )

            pose_inliers = retval

            if pose_inliers > 20:

                R_world_camera = R_world_camera @ R.T

                camera_position = camera_position - (
                    R_world_camera @ (scale * t)
                )

                trajectory.append(camera_position.copy())





            if frame_count % 30 == 0:
                print("\nFrame:", frame_count)
                print("Good matches:", len(good_matches))
                print("RANSAC inliers:", ransac_inliers)
                print("Pose inliers:", pose_inliers)

    # Move to the next frame
    prev_gray = gray
    kp1, des1 = kp2, des2

# Release resources
cap.release()
cv2.destroyAllWindows()

print("\nVideo processing completed.")

print("\nFinal Camera Position:")
print(camera_position)

print("\nNumber of Estimated Positions:")
print(len(trajectory))

trajectory_array = np.array(trajectory).reshape(-1, 3)

np.save("evaluation/artifacts/trajectory.npy", trajectory_array)

print("\nTrajectory saved successfully.")
