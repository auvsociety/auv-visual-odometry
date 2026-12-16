
import cv2

# Open the default camera
#cap = cv2.VideoCapture(0)
cap = cv2.VideoCapture("datasets/ laptop_test.mp4")

if not cap.isOpened():
    print("Error: Could not open camera")
    exit()

print("Camera started. Press Q to quit.")

while True:

    # Capture a frame
    ret, frame = cap.read()

    if not ret:
        print("Error: Could not read frame")
        break

    # Convert the frame to grayscale
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

    # Display original and grayscale frames
    cv2.imshow("Original Camera Feed", frame)
    cv2.imshow("Grayscale Camera Feed", gray)

    # Quit when Q is pressed
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

# Release camera and close windows
cap.release()
cv2.destroyAllWindows()
