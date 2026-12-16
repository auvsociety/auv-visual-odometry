
import cv2

# Open recorded video
cap = cv2.VideoCapture("datasets/laptop_test.mp4.mp4")

if not cap.isOpened():
    print("Error opening video")
    exit()

# Create ORB detector
orb = cv2.ORB_create(nfeatures=1000)

# Create Brute Force matcher using Hamming distance
bf = cv2.BFMatcher(cv2.NORM_HAMMING)

# Read first frame
ret, prev_frame = cap.read()

if not ret:
    print("Could not read video")
    exit()

prev_gray = cv2.cvtColor(prev_frame, cv2.COLOR_BGR2GRAY)

frame_count = 0

while True:

    ret, frame = cap.read()

    if not ret:
        break

    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

    # Detect keypoints and descriptors in both frames
    kp1, des1 = orb.detectAndCompute(prev_gray, None)
    kp2, des2 = orb.detectAndCompute(gray, None)

    good_matches = []

    if des1 is not None and des2 is not None:

        # Find two nearest matches for each descriptor
        matches = bf.knnMatch(des1, des2, k=2)

        # Apply Lowe's ratio test
        for pair in matches:
            if len(pair) == 2:
                m, n = pair

                if m.distance < 0.75 * n.distance:
                    good_matches.append(m)

    # Draw feature matches
    output = cv2.drawMatches(
        prev_gray, kp1,
        gray, kp2,
        good_matches[:80],
        None,
        flags=cv2.DrawMatchesFlags_NOT_DRAW_SINGLE_POINTS
    )

    frame_count += 1

    if frame_count % 30 == 0:
        print("Frame:", frame_count,
              "| Keypoints:", len(kp1), len(kp2),
              "| Good matches:", len(good_matches))

    cv2.imshow("Feature Matching", output)

    if cv2.waitKey(30) & 0xFF == ord('q'):
        break

    # Current frame becomes previous frame
    prev_gray = gray

cap.release()
cv2.destroyAllWindows()
