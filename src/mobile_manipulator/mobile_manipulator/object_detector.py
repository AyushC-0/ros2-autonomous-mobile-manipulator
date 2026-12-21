"""Find the red block in registered RGB and depth images."""

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from message_filters import Subscriber, ApproximateTimeSynchronizer
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from tf2_ros import Buffer, TransformListener, TransformException

# These match the sensor placement in description/mobile_manipulator.urdf.xacro;
# test_robot.py checks the two stay in agreement.
_PITCH_RAD = 0.32
_SIN_PITCH = float(np.sin(_PITCH_RAD))
_COS_PITCH = float(np.cos(_PITCH_RAD))
CAMERA_HEIGHT = 0.74
CAMERA_LENS_OFFSET = 0.025
OBSTACLE_MIN_HEIGHT = 0.52


def block_center(image, depth, k, transform):
    """Project segmented pixels into the base frame and fit the visible faces."""
    if k[0] == 0 or k[4] == 0:
        return
    if image.dtype == np.uint8:
        r = image[:, :, 2].astype(np.uint16)
        g = image[:, :, 1].astype(np.uint16)
        b = image[:, :, 0].astype(np.uint16)
        red = (r > 70) & (2 * r > 5 * g) & (2 * r > 5 * b)
    else:
        r = image[:, :, 2].astype(np.float32)
        g = image[:, :, 1].astype(np.float32)
        b = image[:, :, 0].astype(np.float32)
        red = (r > 70) & (r > 2.5 * g) & (r > 2.5 * b)
    mask = red & np.isfinite(depth) & (depth > 0)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(mask.astype(np.uint8))
    if count < 2:
        return
    index = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    x0, y0, w, h = stats[index, cv2.CC_STAT_LEFT], stats[index, cv2.CC_STAT_TOP], stats[index, cv2.CC_STAT_WIDTH], stats[index, cv2.CC_STAT_HEIGHT]
    dv, du = np.where(labels[y0:y0 + h, x0:x0 + w] == index)
    if len(du) < 20:
        return
    v = dv + y0
    u = du + x0
    z = depth[v, u]
    points = np.column_stack(((u - k[2]) * z / k[0], (v - k[5]) * z / k[4], z))
    t, q = transform.translation, transform.rotation
    axis = np.array([q.x, q.y, q.z])
    cross = 2 * np.cross(axis, points)
    xyz = points + q.w * cross + np.cross(axis, cross) + [t.x, t.y, t.z]
    low, high = np.percentile(xyz, [2, 98], axis=0)
    if np.max(high - low) > 0.16:
        return
    # The front face is visible during approach. The cube is 80 mm wide.
    return low[0] + 0.04, (low[1] + high[1]) / 2, (low[2] + high[2]) / 2


class Detector(Node):
    def __init__(self):
        super().__init__('object_detector')
        self.bridge = CvBridge()
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.publisher = self.create_publisher(PoseStamped, '/detected_object_pose', 5)
        self.cloud = self.create_publisher(PointCloud2, '/camera/obstacles', 2)
        self.pending_cloud = None
        self._grid_key = None
        self._uv_norm = None
        self.create_timer(0.025, self.publish_cloud)
        self.k = None
        self.create_subscription(CameraInfo, '/camera/camera_info', self.calibration,
                                 qos_profile_sensor_data)
        streams = [Subscriber(self, Image, '/camera/'+name, qos_profile=qos_profile_sensor_data)
                   for name in ['image_raw', 'depth/image_raw']]
        self.sync = ApproximateTimeSynchronizer(streams, 5, 0.03)
        self.sync.registerCallback(self.detect)

    def calibration(self, msg):
        if msg.k[0] != 0.0 and msg.k[4] != 0.0:
            self.k = tuple(msg.k)

    def detect(self, rgb, depth):
        if self.k is None or rgb.width != depth.width or rgb.height != depth.height:
            return
        try:
            tf = self.tf.lookup_transform('base_link', depth.header.frame_id, rclpy.time.Time())
        except TransformException:
            return
        image = self.bridge.imgmsg_to_cv2(rgb, 'bgr8')
        distances = self.bridge.imgmsg_to_cv2(depth, '32FC1')
        self.obstacles(image, distances, depth.header)
        center = block_center(image, distances, self.k, tf.transform)
        if center is None:
            return
        pose = PoseStamped()
        pose.header.stamp = depth.header.stamp
        pose.header.frame_id = 'base_link'
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = center
        pose.pose.orientation.w = 1.0
        self.publisher.publish(pose)

    def obstacles(self, image, depth, header):
        """Map nearby obstacles above the modeled tables, excluding the red payload."""
        self.publish_cloud()
        if self.pending_cloud is not None:
            return
        sub = depth[::4, ::4]
        z = sub
        key = (z.shape, self.k)
        if key != self._grid_key:
            v, u = np.indices(z.shape)
            self._uv_norm = (
                ((4 * u - self.k[2]) / self.k[0]).astype(np.float32),
                ((4 * v - self.k[5]) / self.k[4]).astype(np.float32),
            )
            self._grid_key = key
        u_norm, v_norm = self._uv_norm
        sub_img = image[::4, ::4]
        if sub_img.dtype == np.uint8:
            r = sub_img[:, :, 2].astype(np.uint16)
            g = sub_img[:, :, 1].astype(np.uint16)
            b = sub_img[:, :, 0].astype(np.uint16)
            non_red = 2 * r <= 5 * np.maximum(g, b)
        else:
            r = sub_img[:, :, 2]
            non_red = r <= 2.5 * np.maximum(sub_img[:, :, 1], sub_img[:, :, 0])
        # Non-finite depth fails the range test, so it never reaches the
        # projection arithmetic below (and no copy of the depth frame is made).
        in_range = np.isfinite(z) & (z > 0.05) & (z < 1.2) & non_red
        if not np.any(in_range):
            return
        measured = z[in_range]
        forward = u_norm[in_range] * measured
        lateral = v_norm[in_range] * measured
        # Optical axis pitches down by 0.32 rad from the camera bracket.
        height = (CAMERA_HEIGHT - (measured + CAMERA_LENS_OFFSET) * _SIN_PITCH
                  - lateral * _COS_PITCH)
        above = height > OBSTACLE_MIN_HEIGHT
        if np.any(above):
            points = np.column_stack(
                (forward[above], lateral[above], measured[above])).astype(np.float32)
            self.pending_cloud = create_cloud_xyz32(header, points)

    def publish_cloud(self):
        """Wait for TF at image time, including both chains used by MoveIt's mask."""
        cloud = self.pending_cloud
        if cloud is None:
            return
        stamp = rclpy.time.Time.from_msg(cloud.header.stamp)
        age = (self.get_clock().now()-stamp).nanoseconds
        if age > 500000000 or age < -100000000:
            self.pending_cloud = None
            return
        # Allow the same joint update to reach MoveIt's independent TF buffer.
        if age >= 75000000 and all(
                self.tf.can_transform('base_link', link, stamp)
                for link in ('left_finger', 'right_finger')):
            self.cloud.publish(cloud)
            self.pending_cloud = None


def main():
    rclpy.init()
    node = Detector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        # A signal may invalidate the wait set while spin is waking up.
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
