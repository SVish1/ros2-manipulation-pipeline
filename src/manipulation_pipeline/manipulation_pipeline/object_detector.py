from geometry_msgs.msg import PoseStamped, TransformStamped
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import TransformBroadcaster

from manipulation_pipeline.vision import CameraIntrinsics, estimate_object_centre


def image_to_array(msg):
    """Convert a sensor_msgs/Image (bgr8, rgb8, 32FC1, 16UC1) to NumPy."""
    if msg.encoding in ('bgr8', 'rgb8'):
        dtype, channels = np.uint8, 3
    elif msg.encoding == '32FC1':
        dtype, channels = np.float32, 1
    elif msg.encoding == '16UC1':
        dtype, channels = np.uint16, 1
    else:
        raise ValueError(f'unsupported image encoding "{msg.encoding}"')
    item = np.dtype(dtype).itemsize * channels
    rows = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(msg.height, msg.step)
    array = rows[:, :msg.width * item].copy().view(dtype)
    array = array.reshape(msg.height, msg.width, channels) if channels > 1 \
        else array.reshape(msg.height, msg.width)
    if msg.encoding == 'rgb8':
        array = array[:, :, ::-1]
    if msg.encoding == '16UC1':
        array = array.astype(np.float32) / 1000.0  # millimetres -> metres
    return array


class ObjectDetector(Node):
    """
    Find the object in RGB-D images and publish its pose over TF2.

    Segments the object by colour, keeps the pixels of its top face, and
    deprojects them with the depth image and camera intrinsics. The result is
    broadcast as the `object` frame, which pick_place_node already uses, so
    the motion code does not change.
    """

    def __init__(self):
        super().__init__('object_detector')
        self.declare_parameter('object_frame', 'object')
        self.declare_parameter('object_size', 0.04)
        self.declare_parameter('min_area_px', 50.0)
        self.declare_parameter('max_depth_age_sec', 0.5)

        self.object_frame = self.get_parameter('object_frame').value
        self.object_size = float(self.get_parameter('object_size').value)
        self.min_area = float(self.get_parameter('min_area_px').value)
        self.max_depth_age = float(self.get_parameter('max_depth_age_sec').value)

        self.intrinsics = None
        self.latest_depth = None

        self.create_subscription(
            CameraInfo, '/camera/color/camera_info', self._on_info, 10)
        self.create_subscription(Image, '/camera/depth/image_raw', self._on_depth, 10)
        self.create_subscription(Image, '/camera/color/image_raw', self._on_color, 10)
        self.pose_pub = self.create_publisher(PoseStamped, '/detected_object', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.get_logger().info('Object detector waiting for RGB-D images...')

    def _on_info(self, msg):
        self.intrinsics = CameraIntrinsics.from_k(list(msg.k), msg.width, msg.height)

    def _on_depth(self, msg):
        self.latest_depth = msg

    def _on_color(self, msg):
        if self.intrinsics is None or self.latest_depth is None:
            return
        if self._stamp_gap(msg, self.latest_depth) > self.max_depth_age:
            self.get_logger().warn('Depth image too old for this colour frame; skipping.',
                                   throttle_duration_sec=2.0)
            return

        centre, detection = estimate_object_centre(
            image_to_array(msg), image_to_array(self.latest_depth),
            self.intrinsics, self.object_size, min_area=self.min_area)
        if centre is None:
            reason = 'no object in view' if detection is None else 'no valid depth on object'
            self.get_logger().warn(f'Detection failed: {reason}.', throttle_duration_sec=2.0)
            return

        self._publish(centre, msg.header)
        self.get_logger().info(
            f'Object at ({centre[0]:.3f}, {centre[1]:.3f}, {centre[2]:.3f}) m '
            f'in {msg.header.frame_id}, blob {detection.area:.0f} px',
            throttle_duration_sec=2.0)

    @staticmethod
    def _stamp_gap(a, b):
        ta = a.header.stamp.sec + a.header.stamp.nanosec * 1e-9
        tb = b.header.stamp.sec + b.header.stamp.nanosec * 1e-9
        return abs(ta - tb)

    def _publish(self, centre, header):
        tf = TransformStamped()
        tf.header = header
        tf.child_frame_id = self.object_frame
        (tf.transform.translation.x, tf.transform.translation.y,
         tf.transform.translation.z) = (float(c) for c in centre)
        # Orientation of the object in the camera frame is not estimated; the
        # grasp only uses its position.
        tf.transform.rotation.w = 1.0
        self.tf_broadcaster.sendTransform(tf)

        pose = PoseStamped()
        pose.header = header
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = (
            float(c) for c in centre)
        pose.pose.orientation.w = 1.0
        self.pose_pub.publish(pose)


def main():
    rclpy.init()
    node = ObjectDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
