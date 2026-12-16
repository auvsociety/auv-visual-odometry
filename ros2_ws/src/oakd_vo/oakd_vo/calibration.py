
from dataclasses import dataclass

from sensor_msgs.msg import CameraInfo


@dataclass
class CameraIntrinsics:
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float

    @classmethod
    def from_camera_info(cls, msg: CameraInfo):
        k = msg.k

        fx = float(k[0])
        fy = float(k[4])
        cx = float(k[2])
        cy = float(k[5])

        if msg.width <= 0 or msg.height <= 0:
            raise ValueError('Invalid camera image dimensions')

        if fx <= 0 or fy <= 0:
            raise ValueError('Invalid focal length in CameraInfo')

        return cls(
            width=msg.width,
            height=msg.height,
            fx=fx,
            fy=fy,
            cx=cx,
            cy=cy
        )

    def backproject(self, u, v, depth):
        """
        Convert an image pixel and metric depth into 3D camera coordinates.

        Assumes a rectified image and depth aligned to that image.

        Returns:
            (X, Y, Z) in metres.
        """

        if depth <= 0:
            raise ValueError('Depth must be positive')

        x = (u - self.cx) * depth / self.fx
        y = (v - self.cy) * depth / self.fy
        z = depth

        return x, y, z
