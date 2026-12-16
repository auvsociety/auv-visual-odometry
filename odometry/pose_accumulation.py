import numpy as np

# Initial camera orientation
R_world_camera = np.eye(3)

# Initial camera position
camera_position = np.zeros((3, 1))

# Translation scale (arbitrary units for monocular VO)
scale = 1.0

print("Initial Camera Orientation:")
print(R_world_camera)

print("\nInitial Camera Position:")
print(camera_position)

# Simulated relative rotation (no rotation)
R = np.eye(3)

# Simulated translation
t = np.array([
    [1.0],
    [0.0],
    [0.0]
])

# Update camera orientation
R_world_camera = R_world_camera @ R.T

# Update camera position
camera_position = camera_position - R_world_camera @ (scale * t)

print("\nUpdated Camera Position:")
print(camera_position)

# Simulate 90-degree rotation around Z-axis
R = np.array([
    [0, -1, 0],
    [1,  0, 0],
    [0,  0, 1]
], dtype=float)

# Update orientation
R_world_camera = R_world_camera @ R.T

print("\nOrientation after rotation:")
print(R_world_camera)

# Second relative translation
t = np.array([
    [1.0],
    [0.0],
    [0.0]
])

# Update camera position using current orientation
camera_position = camera_position - R_world_camera @ t

print("\nFinal Camera Position:")
print(camera_position)
