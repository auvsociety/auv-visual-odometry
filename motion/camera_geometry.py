
import numpy as np

# Approximate camera parameters for demonstration
fx = 1000
fy = 1000

cx = 960
cy = 540

# Intrinsic matrix
K = np.array([
    [fx, 0, cx],
    [0, fy, cy],
    [0,  0,  1]
])

# A 3D point in camera coordinates
X = 2
Y = 1
Z = 10

# Project 3D point into image coordinates
u = fx * X / Z + cx
v = fy * Y / Z + cy

print("Intrinsic Matrix:")
print(K)

print("\n3D Point:", (X, Y, Z))
print("Projected Pixel:", (u, v))
