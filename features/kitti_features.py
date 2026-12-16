import cv2
from odometry.kitti_data import KITTIData

dataset = KITTIData("datasets/KITTI_sequence_2")

image1 = dataset.get_left_image(0)
image2 = dataset.get_left_image(1)

orb = cv2.ORB_create(nfeatures=1000)

kp1, des1 = orb.detectAndCompute(image1, None)
kp2, des2 = orb.detectAndCompute(image2, None)

# KNN feature matching
bf = cv2.BFMatcher(cv2.NORM_HAMMING)

matches = bf.knnMatch(des1, des2, k=2)

# Lowe's Ratio Test
good_matches = []

for m, n in matches:
    if m.distance < 0.75 * n.distance:
        good_matches.append(m)

print("Frame 1 keypoints:", len(kp1))
print("Frame 2 keypoints:", len(kp2))
print("KNN matches:", len(matches))
print("Good matches:", len(good_matches))

output = cv2.drawMatches(
    image1, kp1,
    image2, kp2,
    good_matches[:100],
    None,
    flags=cv2.DrawMatchesFlags_NOT_DRAW_SINGLE_POINTS
)

cv2.imshow("Filtered KITTI Matches", output)
cv2.waitKey(0)
cv2.destroyAllWindows()