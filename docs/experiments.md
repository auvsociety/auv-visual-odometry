
## Experiment: Stereo PnP — KITTI Frames 0 to 1

**Method:** Stereo depth reconstruction + temporal feature matching + PnP RANSAC.

**Input:**
- Stereo matches: 926
- Valid 3D points: 626
- Temporal matches: 707
- 3D-2D correspondences: 200

**Results:**
- PnP inliers: 147
- Inlier ratio: 73.5%
- Mean reprojection error: 0.787 pixels
- Rotation error: 0.0597 degrees
- Translation vector error: 0.029 metres

**Estimated translation:**
[0.01675, 0.00936, -0.99314] m

**Ground-truth translation:**
[-0.00788, 0.02176, -1.00208] m

**Conclusion:**
Stereo PnP successfully estimated metric camera motion
for the first KITTI frame transition.
Further sequence-level evaluation is required.
