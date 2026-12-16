# Dataset Information

This directory is used for local datasets and test videos.

## KITTI

The project uses KITTI Sequence 2 for stereo Visual Odometry development
and evaluation.

Expected local structure:

datasets/KITTI_sequence_2/
    image_l/
    image_r/
    calib.txt
    poses.txt

Download the dataset from its official source and place it here.
Raw KITTI data is intentionally excluded from this repository.

## Laptop video

The initial monocular experiments used local laptop video recordings.
These videos are not included in the repository.

## Important

Do not commit raw datasets or videos without checking their
redistribution permissions.
