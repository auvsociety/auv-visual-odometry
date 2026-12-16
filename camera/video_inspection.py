
import cv2
import numpy as np

# Read the recorded video
cap = cv2.VideoCapture("datasets/laptop_test.mp4.mp4")

if not cap.isOpened():
    print("Error: Could not open video")
    exit()

# Extract video properties
fps = cap.get(cv2.CAP_PROP_FPS)
width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
total_frames = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))

print("VIDEO INFORMATION")
print("-----------------")
print("FPS:", fps)
print("Width:", width)
print("Height:", height)
print("Total frames:", total_frames)
print("Duration:", total_frames / fps, "seconds")

# Read the first frame
ret, frame = cap.read()

if not ret:
    print("Could not read frame")
    cap.release()
    exit()

# Convert to grayscale
gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

print("\nIMAGE INFORMATION")
print("-----------------")
print("Colour image shape:", frame.shape)
print("Grayscale image shape:", gray.shape)
print("Data type:", frame.dtype)
print("Pixel value at (100, 100):", frame[100, 100])
print("Grayscale pixel at (100, 100):", gray[100, 100])

# Display images
cv2.imshow("Original Frame", frame)
cv2.imshow("Grayscale Frame", gray)

cv2.waitKey(0)

cap.release()
cv2.destroyAllWindows()
