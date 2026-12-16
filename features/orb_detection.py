
import cv2

# Read video
cap = cv2.VideoCapture("datasets/laptop_test.mp4.mp4")

if not cap.isOpened():
    print("Error opening video")
    exit()

# Create ORB detector
orb = cv2.ORB_create(nfeatures=1000)

while True:

    ret, frame = cap.read()

    if not ret:
        break

    # Convert frame to grayscale
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

    # Detect keypoints and calculate descriptors
    keypoints, descriptors = orb.detectAndCompute(gray, None)

    # Draw detected keypoints
    output = cv2.drawKeypoints(
        frame,
        keypoints,
        None,
        color=(0, 255, 0),
        flags=cv2.DRAW_MATCHES_FLAGS_DRAW_RICH_KEYPOINTS
    )

    # Display result
    cv2.imshow("ORB Feature Detection", output)

    # Print number of detected features
    print("Keypoints detected:", len(keypoints))

    if cv2.waitKey(30) & 0xFF == ord('q'):
        break

cap.release()
cv2.destroyAllWindows()
