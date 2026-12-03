from geometry_msgs.msg import TransformStamped
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import StaticTransformBroadcaster

from manipulation_pipeline.vision import (
    CameraIntrinsics,
    render_top_down_box,
    TOP_DOWN_QUATERNION,
)


class SyntheticCamera(Node):
    """
    Simulated top-down RGB-D camera.

    Ray-casts colour and depth images of the cube on the table and publishes
    them with CameraInfo, like a real RGB-D driver would. The cube's true pose
    is only a parameter here: downstream nodes must find it from the images.
    """

    def __init__(self):
        super().__init__('synthetic_camera')
        self.declare_parameter('camera_frame', 'camera_color_optical_frame')
        self.declare_parameter('camera_xyz', [0.55, 0.0, 0.80])
        self.declare_parameter('object_xyz', [0.60, 0.05, 0.02])
        self.declare_parameter('object_size', 0.04)
        self.declare_parameter('width', 640)
        self.declare_parameter('height', 480)
        self.declare_parameter('hfov_deg', 60.0)
        self.declare_parameter('depth_noise_std', 0.001)
        self.declare_parameter('rate_hz', 5.0)

        p = self.get_parameter
        self.frame = p('camera_frame').value
        self.camera_xyz = list(p('camera_xyz').value)
        self.object_xyz = list(p('object_xyz').value)
        self.object_size = float(p('object_size').value)
        self.noise = float(p('depth_noise_std').value)
        self.intrinsics = CameraIntrinsics.from_fov(
            int(p('width').value), int(p('height').value), float(p('hfov_deg').value))
        self.rng = np.random.default_rng()

        self.color_pub = self.create_publisher(Image, '/camera/color/image_raw', 10)
        self.depth_pub = self.create_publisher(Image, '/camera/depth/image_raw', 10)
        self.info_pub = self.create_publisher(CameraInfo, '/camera/color/camera_info', 10)

        self.static_broadcaster = StaticTransformBroadcaster(self)
        self._publish_camera_frame()

        self.timer = self.create_timer(1.0 / float(p('rate_hz').value), self._publish)
        self.get_logger().info(f'Synthetic RGB-D camera publishing in "{self.frame}".')

    def _publish_camera_frame(self):
        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id = 'world'
        tf.child_frame_id = self.frame
        (tf.transform.translation.x, tf.transform.translation.y,
         tf.transform.translation.z) = self.camera_xyz
        (tf.transform.rotation.x, tf.transform.rotation.y,
         tf.transform.rotation.z, tf.transform.rotation.w) = TOP_DOWN_QUATERNION
        self.static_broadcaster.sendTransform(tf)

    def _publish(self):
        bgr, depth = render_top_down_box(
            self.intrinsics, self.camera_xyz, self.object_xyz,
            (self.object_size,) * 3, noise_std=self.noise, rng=self.rng)
        stamp = self.get_clock().now().to_msg()
        self.color_pub.publish(self._image_msg(bgr, 'bgr8', stamp))
        self.depth_pub.publish(self._image_msg(depth, '32FC1', stamp))
        self.info_pub.publish(self._camera_info(stamp))

    def _image_msg(self, array, encoding, stamp):
        msg = Image()
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame
        msg.height, msg.width = array.shape[:2]
        msg.encoding = encoding
        msg.is_bigendian = 0
        data = np.ascontiguousarray(array)
        msg.step = data.strides[0]
        msg.data = data.tobytes()
        return msg

    def _camera_info(self, stamp):
        info = CameraInfo()
        info.header.stamp = stamp
        info.header.frame_id = self.frame
        info.width, info.height = self.intrinsics.width, self.intrinsics.height
        info.distortion_model = 'plumb_bob'
        info.d = [0.0] * 5
        info.k = self.intrinsics.as_k()
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        k = self.intrinsics
        info.p = [k.fx, 0.0, k.cx, 0.0, 0.0, k.fy, k.cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        return info


def main():
    rclpy.init()
    node = SyntheticCamera()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
