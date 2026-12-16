
import cv2
import time
import numpy as np
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge
import message_filters

from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped, TransformStamped
from tf2_ros import TransformBroadcaster

from oakd_vo.calibration import CameraIntrinsics
from oakd_vo.depth_processor import depth_to_meters
from oakd_vo.feature_tracker import ORBFeatureTracker
from oakd_vo.rgbd_correspondences import generate_rgbd_correspondences
from oakd_vo.pose_estimator import RGBDPoseEstimator
from oakd_vo.trajectory import PoseAccumulator


class VisualOdometryNode(Node):

    def __init__(self):
        super().__init__('visual_odometry_node')

        # Configurable topics.
        self.declare_parameter('rgb_topic', '/oak/rgb/image_raw')
        self.declare_parameter('depth_topic', '/oak/stereo/image_raw')
        self.declare_parameter('camera_info_topic', '/oak/rgb/camera_info')

        self.declare_parameter('sync_slop', 0.03)
        self.declare_parameter('min_depth', 0.1)
        self.declare_parameter('max_depth', 20.0)
        self.declare_parameter('min_correspondences', 20)

        self.rgb_topic = self.get_parameter('rgb_topic').value
        self.depth_topic = self.get_parameter('depth_topic').value
        self.camera_info_topic = self.get_parameter(
            'camera_info_topic'
        ).value

        self.min_depth = self.get_parameter('min_depth').value
        self.max_depth = self.get_parameter('max_depth').value
        self.min_correspondences = self.get_parameter(
            'min_correspondences'
        ).value

        # Existing reusable components.
        self.bridge = CvBridge()
        self.feature_tracker = ORBFeatureTracker()
        self.pose_estimator = RGBDPoseEstimator(
            min_inliers=10
        )
        self.pose_accumulator = PoseAccumulator()

        self.intrinsics = None
        self.previous_rgb = None
        self.previous_depth = None

        self.frame_count = 0
        self.successful_poses = 0

        # Camera calibration subscription.
        self.camera_info_sub = self.create_subscription(
            CameraInfo,
            self.camera_info_topic,
            self.camera_info_callback,
            #10
            qos_profile_sensor_data
        )

        # Synchronize RGB and depth messages.
        self.rgb_sub = message_filters.Subscriber(
            self,
            Image,
            self.rgb_topic,
            qos_profile=qos_profile_sensor_data
        )

        self.depth_sub = message_filters.Subscriber(
            self,
            Image,
            self.depth_topic,
            qos_profile=qos_profile_sensor_data
        )

        self.sync = message_filters.ApproximateTimeSynchronizer(
            [self.rgb_sub, self.depth_sub],
            queue_size=10,
            slop=self.get_parameter('sync_slop').value
        )

        self.sync.registerCallback(self.rgbd_callback)

        # ROS outputs.
        self.path_pub = self.create_publisher(
            Path, '/visual_odometry/path', 10
        )

        self.pose_pub = self.create_publisher(
            PoseStamped, '/visual_odometry/pose', 10
        )

        self.tf_broadcaster = TransformBroadcaster(self)

        self.path_msg = Path()
        self.path_msg.header.frame_id = 'odom'

        self.get_logger().info('RGB-D Visual Odometry initialized')
        self.get_logger().info(f'RGB topic: {self.rgb_topic}')
        self.get_logger().info(f'Depth topic: {self.depth_topic}')
        self.get_logger().info(
            f'CameraInfo topic: {self.camera_info_topic}'
        )

    def camera_info_callback(self, msg):
        try:
            intrinsics = CameraIntrinsics.from_camera_info(msg)

            if self.intrinsics is None:
                self.get_logger().info(
                    f'Camera calibration received: '
                    f'{intrinsics.width}x{intrinsics.height}, '
                    f'fx={intrinsics.fx:.2f}, '
                    f'fy={intrinsics.fy:.2f}'
                )

            self.intrinsics = intrinsics

        except ValueError as error:
            self.intrinsics = None
            self.get_logger().error(
                f'Invalid camera calibration: {error}'
            )

    @staticmethod
    def rotation_to_quaternion(rotation):
        """Convert a 3x3 rotation matrix to ROS x,y,z,w quaternion."""

        trace = np.trace(rotation)

        if trace > 0:
            s = np.sqrt(trace + 1.0) * 2
            w = 0.25 * s
            x = (rotation[2, 1] - rotation[1, 2]) / s
            y = (rotation[0, 2] - rotation[2, 0]) / s
            z = (rotation[1, 0] - rotation[0, 1]) / s

        elif rotation[0, 0] > rotation[1, 1] and rotation[0, 0] > rotation[2, 2]:
            s = np.sqrt(
                1.0 + rotation[0, 0] -
                rotation[1, 1] - rotation[2, 2]
            ) * 2

            w = (rotation[2, 1] - rotation[1, 2]) / s
            x = 0.25 * s
            y = (rotation[0, 1] + rotation[1, 0]) / s
            z = (rotation[0, 2] + rotation[2, 0]) / s

        elif rotation[1, 1] > rotation[2, 2]:
            s = np.sqrt(
                1.0 + rotation[1, 1] -
                rotation[0, 0] - rotation[2, 2]
            ) * 2

            w = (rotation[0, 2] - rotation[2, 0]) / s
            x = (rotation[0, 1] + rotation[1, 0]) / s
            y = 0.25 * s
            z = (rotation[1, 2] + rotation[2, 1]) / s

        else:
            s = np.sqrt(
                1.0 + rotation[2, 2] -
                rotation[0, 0] - rotation[1, 1]
            ) * 2

            w = (rotation[1, 0] - rotation[0, 1]) / s
            x = (rotation[0, 2] + rotation[2, 0]) / s
            y = (rotation[1, 2] + rotation[2, 1]) / s
            z = 0.25 * s

        return x, y, z, w

    def publish_pose(self, stamp, camera_frame):

        transform = self.pose_accumulator.get_current_pose()

        position = transform[:3, 3]
        rotation = transform[:3, :3]

        qx, qy, qz, qw = self.rotation_to_quaternion(rotation)

        pose_msg = PoseStamped()
        pose_msg.header.stamp = stamp
        pose_msg.header.frame_id = 'odom'

        pose_msg.pose.position.x = float(position[0])
        pose_msg.pose.position.y = float(position[1])
        pose_msg.pose.position.z = float(position[2])

        pose_msg.pose.orientation.x = float(qx)
        pose_msg.pose.orientation.y = float(qy)
        pose_msg.pose.orientation.z = float(qz)
        pose_msg.pose.orientation.w = float(qw)

        self.pose_pub.publish(pose_msg)

        self.path_msg.header.stamp = stamp
        self.path_msg.poses.append(pose_msg)
        self.path_pub.publish(self.path_msg)

        tf_msg = TransformStamped()
        tf_msg.header.stamp = stamp
        tf_msg.header.frame_id = 'odom'
        tf_msg.child_frame_id = camera_frame or 'camera_link'

        tf_msg.transform.translation.x = float(position[0])
        tf_msg.transform.translation.y = float(position[1])
        tf_msg.transform.translation.z = float(position[2])

        tf_msg.transform.rotation.x = float(qx)
        tf_msg.transform.rotation.y = float(qy)
        tf_msg.transform.rotation.z = float(qz)
        tf_msg.transform.rotation.w = float(qw)

        self.tf_broadcaster.sendTransform(tf_msg)

    def rgbd_callback(self, rgb_msg, depth_msg):

        self.frame_count += 1
        callback_start = time.perf_counter()

        self.get_logger().info(
            f'RECEIVED FRAME {self.frame_count} | '
            f'RGB stamp: {rgb_msg.header.stamp.sec}.'
            f'{rgb_msg.header.stamp.nanosec} | '
            f'Depth stamp: {depth_msg.header.stamp.sec}.'
            f'{depth_msg.header.stamp.nanosec}'
        )

        if self.intrinsics is None:
            self.get_logger().warning(
                'Waiting for valid CameraInfo'
            )
            return

        try:
            rgb = self.bridge.imgmsg_to_cv2(
                rgb_msg,
                desired_encoding='bgr8'
            )

            raw_depth = self.bridge.imgmsg_to_cv2(
                depth_msg,
                desired_encoding='passthrough'
            )

            depth = depth_to_meters(
                raw_depth,
                depth_msg.encoding
            )

        except Exception as error:
            self.get_logger().error(
                f'Image conversion failed: {error}'
            )
            return

        if rgb.shape[:2] != depth.shape:
            self.get_logger().error(
                'RGB and depth dimensions do not match'
            )
            return

        if (
            rgb.shape[1] != self.intrinsics.width
            or rgb.shape[0] != self.intrinsics.height
        ):
            self.get_logger().error(
                'RGB dimensions do not match CameraInfo'
            )
            return

        # First synchronized frame initializes the tracker.
        if self.previous_rgb is None:
            self.previous_rgb = rgb
            self.previous_depth = depth

            self.get_logger().info(
                'First RGB-D frame received. Tracking initialized.'
            )
            return

        try:
            # 1. Temporal feature tracking.
            previous_points, current_points, matches = (
                self.feature_tracker.track(
                    self.previous_rgb,
                    rgb
                )
            )

            # 2. Generate 3D-to-2D RGB-D correspondences.
            points_3d, image_points, valid_indices, depths = (
                generate_rgbd_correspondences(
                    previous_points,
                    current_points,
                    self.previous_depth,
                    self.intrinsics,
                    min_depth=self.min_depth,
                    max_depth=self.max_depth
                )
            )

            # 3. Estimate frame-to-frame motion.
            if len(points_3d) < self.min_correspondences:
                self.get_logger().warning(
                    f'Insufficient correspondences: {len(points_3d)}'
                )

                self.previous_rgb = rgb
                self.previous_depth = depth
                return

            camera_matrix = np.array([
                [self.intrinsics.fx, 0, self.intrinsics.cx],
                [0, self.intrinsics.fy, self.intrinsics.cy],
                [0, 0, 1]
            ], dtype=np.float64)

            # Current implementation assumes rectified RGB images.
            estimate = self.pose_estimator.estimate(
                points_3d,
                image_points,
                camera_matrix,
                distortion_coefficients=np.zeros((5, 1))
            )

            if not estimate.success:
                self.get_logger().warning(
                    'PnP failed. Skipping this motion estimate.'
                )

                self.previous_rgb = rgb
                self.previous_depth = depth
                return

            # 4. Accumulate camera-to-world pose.
            position = self.pose_accumulator.update(
                estimate.rotation,
                estimate.translation
            )

            # 5. Publish trajectory and pose.
            self.publish_pose(
                rgb_msg.header.stamp,
                rgb_msg.header.frame_id
            )

            self.successful_poses += 1

            self.get_logger().info(
                f'Frame {self.frame_count} | '
                f'Matches: {len(matches)} | '
                f'Valid depth: {len(points_3d)} | '
                f'PnP inliers: {len(estimate.inlier_indices)} | '
                f'Reprojection RMSE: {estimate.reprojection_rmse:.3f}px | '
                f'Position: {np.round(position, 3)}'
            )

        except (ValueError, cv2.error) as error:
            self.get_logger().error(
                f'VO processing error: {error}'
            )

        finally:
            # Advance the reference frame after each synchronized pair.
            self.previous_rgb = rgb
            self.previous_depth = depth

            elapsed = time.perf_counter() - callback_start

            self.get_logger().info(
                f'CALLBACK DURATION: {elapsed:.3f} seconds'
            )


def main(args=None):

    rclpy.init(args=args)
    node = VisualOdometryNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
