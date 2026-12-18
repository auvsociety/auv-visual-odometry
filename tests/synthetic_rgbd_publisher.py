
import cv2
import numpy as np
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge


class SyntheticRGBDPublisher(Node):

    def __init__(self):
        super().__init__('synthetic_rgbd_publisher')

        self.width = 640
        self.height = 480

        self.fx = 500.0
        self.fy = 500.0
        self.cx = 320.0
        self.cy = 240.0

        self.depth_m = 5.0
        self.motion_per_frame = 0.05
        self.frame_index = 0
        self.total_frames = 50

        self.bridge = CvBridge()

        self.rgb_pub = self.create_publisher(
            Image, '/oak/rgb/image_raw',
            qos_profile_sensor_data
        )

        self.depth_pub = self.create_publisher(
            Image, '/oak/stereo/image_raw',
            qos_profile_sensor_data
        )

        self.info_pub = self.create_publisher(
            CameraInfo, '/oak/rgb/camera_info',
            qos_profile_sensor_data
        )

        # Create a larger textured scene so the camera
        # can move without exposing image borders.
        rng = np.random.default_rng(42)

        self.texture = rng.integers(
            0, 256,
            size=(self.height, self.width + 500),
            dtype=np.uint8
        )

        # Add additional geometric features.
        for i in range(100):
            x = int(rng.integers(0, self.texture.shape[1]))
            y = int(rng.integers(0, self.height))
            radius = int(rng.integers(3, 15))

            cv2.circle(
                self.texture, (x, y), radius,
                int(rng.integers(0, 256)), 2
            )

        #self.timer = self.create_timer(0.1, self.publish_frame)
        self.timer = self.create_timer(1.0, self.publish_frame)
        #self.timer = self.create_timer(4.0, self.publish_frame)

        self.get_logger().info(
            'Synthetic RGB-D publisher started'
        )

    def create_camera_info(self, stamp):

        msg = CameraInfo()

        msg.header.stamp = stamp
        msg.header.frame_id = 'oak_rgb_camera_optical_frame'

        msg.width = self.width
        msg.height = self.height

        msg.distortion_model = 'plumb_bob'
        msg.d = [0.0, 0.0, 0.0, 0.0, 0.0]

        msg.k = [
            self.fx, 0.0, self.cx,
            0.0, self.fy, self.cy,
            0.0, 0.0, 1.0
        ]

        msg.r = [
            1.0, 0.0, 0.0,
            0.0, 1.0, 0.0,
            0.0, 0.0, 1.0
        ]

        msg.p = [
            self.fx, 0.0, self.cx, 0.0,
            0.0, self.fy, self.cy, 0.0,
            0.0, 0.0, 1.0, 0.0
        ]

        return msg

    def publish_frame(self):

        import time
        start_time = time.perf_counter()

        if self.frame_index >= self.total_frames:
            self.get_logger().info(
                'Finished publishing synthetic sequence'
            )
            self.timer.cancel()
            return

        # Camera moves +0.05 m along X per frame.
        # At 5 m depth, this produces a 5-pixel shift.
        shift = int(
            self.frame_index *
            self.motion_per_frame *
            self.fx / self.depth_m
        )

        start = 50 + shift

        gray = self.texture[
            :self.height,
            start:start + self.width
        ]

        rgb = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)

        depth = np.full(
            (self.height, self.width),
            int(self.depth_m * 1000),
            dtype=np.uint16
        )

        stamp = self.get_clock().now().to_msg()

        rgb_msg = self.bridge.cv2_to_imgmsg(
            rgb, encoding='bgr8'
        )

        depth_msg = self.bridge.cv2_to_imgmsg(
            depth, encoding='16UC1'
        )

        rgb_msg.header.stamp = stamp
        depth_msg.header.stamp = stamp

        rgb_msg.header.frame_id = 'oak_rgb_camera_optical_frame'
        depth_msg.header.frame_id = 'oak_rgb_camera_optical_frame'

        self.rgb_pub.publish(rgb_msg)
        self.depth_pub.publish(depth_msg)
        self.info_pub.publish(
            self.create_camera_info(stamp)
        )

        self.get_logger().info(
            f'Frame {self.frame_index} | '
            f'Camera X: {self.frame_index * self.motion_per_frame:.2f} m'
        )

        elapsed = time.perf_counter() - start_time
        self.get_logger().info(
            f'Frame processing time: {elapsed:.3f} seconds'
        )

        self.frame_index += 1


def main(args=None):

    rclpy.init(args=args)

    node = SyntheticRGBDPublisher()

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
