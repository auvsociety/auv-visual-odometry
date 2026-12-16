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

# ORB detector and matcher
orb = cv2.ORB_create(nfeatures=1000)
bf = cv2.BFMatcher(cv2.NORM_HAMMING)

# Read first frame
ret, prev_frame = cap.read()

if not ret:
    print("Could not read video")
    exit()

prev_gray = cv2.cvtColor(prev_frame, cv2.COLOR_BGR2GRAY)
kp1, des1 = orb.detectAndCompute(prev_gray, None)

frame_count = 0

while True:

    ret, frame = cap.read()

    if not ret:
        break

    frame_count += 1

    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

    kp2, des2 = orb.detectAndCompute(gray, None)

    if des1 is None or des2 is None:
        prev_gray = gray
        kp1, des1 = kp2, des2
        continue

    # Feature matching
    matches = bf.knnMatch(des1, des2, k=2)

    good_matches = []

    for pair in matches:
        if len(pair) == 2:
            m, n = pair

            if m.distance < 0.75 * n.distance:
                good_matches.append(m)

    # Estimate camera geometry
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

        if E is not None:

            # Number of matches accepted by RANSAC
            ransac_inliers = np.count_nonzero(mask)

            # Recover relative camera pose
            retval, R, t, pose_mask = cv2.recoverPose(
                E,
                pts1,
                pts2,
                K,
                mask=mask.copy()
            )

            pose_inliers = retval

            if frame_count % 30 == 0:

                print("\nFrame:", frame_count)
                print("Good matches:", len(good_matches))
                print("RANSAC inliers:", ransac_inliers)
                print("Pose inliers:", pose_inliers)

                print("\nRotation matrix:")
                print(R)

                print("\nTranslation direction:")
                print(t.ravel())

            # Keep only geometrically consistent matches
            inlier_matches = [
                m for i, m in enumerate(good_matches)
                if pose_mask.ravel()[i] != 0
            ]

            output = cv2.drawMatches(
                prev_gray,
                kp1,
                gray,
                kp2,
                inlier_matches[:80],
                None,
                flags=cv2.DrawMatchesFlags_NOT_DRAW_SINGLE_POINTS
            )

            #cv2.imshow("Essential Matrix - Inlier Matches", output)

            # Resize output to fit the screen
            display_width = 1200
            scale = display_width / output.shape[1]

            display_height = int(output.shape[0] * scale)

            resized_output = cv2.resize(
                output,
                (display_width, display_height)
            )

            cv2.imshow("Essential Matrix - Inlier Matches", resized_output)

            if cv2.waitKey(1) & 0xFF == ord('q'):
                break
