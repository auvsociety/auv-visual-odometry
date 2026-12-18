
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge

from oakd_vo.calibration import CameraIntrinsics


class OakdCameraNode(Node):

    def __init__(self):
        super().__init__('oakd_camera_node')

        self.declare_parameter('rgb_topic', '/oak/rgb/image_raw')
        self.declare_parameter('depth_topic', '/oak/stereo/image_raw')
        self.declare_parameter(
            'camera_info_topic',
            '/oak/rgb/camera_info'
        )

        self.rgb_topic = self.get_parameter('rgb_topic').value
        self.depth_topic = self.get_parameter('depth_topic').value
        self.camera_info_topic = self.get_parameter(
            'camera_info_topic'
        ).value

        self.bridge = CvBridge()

        self.rgb_count = 0
        self.depth_count = 0
        self.info_count = 0

        self.rgb_timestamp = None
        self.depth_timestamp = None

        self.intrinsics = None

        self.rgb_sub = self.create_subscription(
            Image,
            self.rgb_topic,
            self.rgb_callback,
            qos_profile_sensor_data
        )

        self.depth_sub = self.create_subscription(
            Image,
            self.depth_topic,
            self.depth_callback,
            qos_profile_sensor_data
        )

        self.info_sub = self.create_subscription(
            CameraInfo,
            self.camera_info_topic,
            self.info_callback,
            qos_profile_sensor_data
        )

        self.status_timer = self.create_timer(
            5.0,
            self.status_callback
        )

        self.get_logger().info(
            'OAK-D RGB-D diagnostic node initialized'
        )

        self.get_logger().info(f'RGB: {self.rgb_topic}')
        self.get_logger().info(f'Depth: {self.depth_topic}')
        self.get_logger().info(
            f'CameraInfo: {self.camera_info_topic}'
        )

    @staticmethod
    def get_timestamp(msg):
        return (
            msg.header.stamp.sec +
            msg.header.stamp.nanosec * 1e-9
        )

    def rgb_callback(self, msg):

        self.rgb_count += 1
        self.rgb_timestamp = self.get_timestamp(msg)

        if self.rgb_count == 1:
            try:
                image = self.bridge.imgmsg_to_cv2(
                    msg,
                    desired_encoding='bgr8'
                )

                self.get_logger().info(
                    f'RGB conversion successful: {image.shape}'
                )

            except Exception as error:
                self.get_logger().error(
                    f'RGB conversion failed: {error}'
                )

            self.get_logger().info(
                f'RGB: {msg.width}x{msg.height}, '
                f'encoding={msg.encoding}, '
                f'frame={msg.header.frame_id}, '
                f'timestamp={self.rgb_timestamp:.6f}'
            )

    def depth_callback(self, msg):

        self.depth_count += 1
        self.depth_timestamp = self.get_timestamp(msg)

        if self.depth_count == 1:
            try:
                depth = self.bridge.imgmsg_to_cv2(
                    msg,
                    desired_encoding='passthrough'
                )

                self.get_logger().info(
                    f'Depth conversion successful: '
                    f'shape={depth.shape}, dtype={depth.dtype}'
                )

            except Exception as error:
                self.get_logger().error(
                    f'Depth conversion failed: {error}'
                )

            self.get_logger().info(
                f'Depth: {msg.width}x{msg.height}, '
                f'encoding={msg.encoding}, '
                f'frame={msg.header.frame_id}, '
                f'timestamp={self.depth_timestamp:.6f}'
            )

    def info_callback(self, msg):

        self.info_count += 1

        if self.info_count == 1:
            try:
                self.intrinsics = CameraIntrinsics.from_camera_info(
                    msg
                )

                self.get_logger().info(
                    f'Camera calibration received: '
                    f'{msg.width}x{msg.height}'
                )

                self.get_logger().info(
                    f'fx={self.intrinsics.fx:.3f}, '
                    f'fy={self.intrinsics.fy:.3f}, '
                    f'cx={self.intrinsics.cx:.3f}, '
                    f'cy={self.intrinsics.cy:.3f}'
                )

            except ValueError as error:
                self.get_logger().error(
                    f'Invalid camera calibration: {error}'
                )

            self.get_logger().info(
                f'CameraInfo frame: {msg.header.frame_id}'
            )

    def status_callback(self):

        self.get_logger().info(
            f'Messages received | '
            f'RGB: {self.rgb_count} | '
            f'Depth: {self.depth_count} | '
            f'CameraInfo: {self.info_count}'
        )

        if (
            self.rgb_timestamp is not None
            and self.depth_timestamp is not None
        ):
            difference = abs(
                self.rgb_timestamp - self.depth_timestamp
            )

            self.get_logger().info(
                f'Latest RGB-depth timestamp difference: '
                f'{difference * 1000:.2f} ms'
            )

            if difference > 0.010:
                self.get_logger().warn(
                    'Latest RGB and depth timestamps differ '
                    'by more than 10 ms'
                )



def main(args=None):

    rclpy.init(args=args)

    node = OakdCameraNode()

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
