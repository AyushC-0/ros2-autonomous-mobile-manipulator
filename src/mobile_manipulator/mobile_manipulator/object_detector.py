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


def block_center(image, depth, k, transform):
    """Project segmented pixels into the base frame and fit the visible faces."""
    b, g, r = cv2.split(image.astype(np.float32))
    mask = (r > 70) & (r > 2.5*g) & (r > 2.5*b) & np.isfinite(depth) & (depth > 0)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(mask.astype('uint8'))
    if count < 2:
        return
    index = 1 + np.argmax(stats[1:, cv2.CC_STAT_AREA])
    v, u = np.where(labels == index)
    if len(u) < 20:
        return
    z = depth[v, u]
    points = np.column_stack(((u-k[2])*z/k[0], (v-k[5])*z/k[4], z))
    t, q = transform.translation, transform.rotation
    axis = np.array([q.x, q.y, q.z])
    cross = 2*np.cross(axis, points)
    xyz = points + q.w*cross + np.cross(axis, cross) + [t.x, t.y, t.z]
    low, high = np.percentile(xyz, [2, 98], axis=0)
    if np.max(high-low) > 0.16:
        return
    # The front face is visible during approach. The cube is 80 mm wide.
    return low[0]+0.04, (low[1]+high[1])/2, (low[2]+high[2])/2


class Detector(Node):
    def __init__(self):
        super().__init__('object_detector')
        self.bridge = CvBridge()
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.publisher = self.create_publisher(PoseStamped, '/detected_object_pose', 5)
        self.cloud = self.create_publisher(PointCloud2, '/camera/obstacles', 2)
        self.pending_cloud = None
        self.create_timer(0.025, self.publish_cloud)
        self.k = None
        self.create_subscription(CameraInfo, '/camera/camera_info', self.calibration,
                                 qos_profile_sensor_data)
        streams = [Subscriber(self, Image, '/camera/'+name, qos_profile=qos_profile_sensor_data)
                   for name in ['image_raw', 'depth/image_raw']]
        self.sync = ApproximateTimeSynchronizer(streams, 5, 0.03)
        self.sync.registerCallback(self.detect)

    def calibration(self, msg):
        self.k = msg.k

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
        z = np.nan_to_num(depth[::4, ::4], nan=0., posinf=0., neginf=0.)
        v, u = np.indices(z.shape)
        x = (4*u-self.k[2])*z/self.k[0]
        y = (4*v-self.k[5])*z/self.k[4]
        b, g, r = cv2.split(image[::4, ::4])
        # Optical axis pitches down by 0.32 rad from a 0.74 m bracket.
        height = 0.74 - (z+0.025)*np.sin(0.32) - y*np.cos(0.32)
        valid = (z > 0.05) & (z < 1.2) & (height > 0.52) & (r <= 2.5*np.maximum(g, b))
        points = np.column_stack((x[valid], y[valid], z[valid])).astype(np.float32)
        if points.size:
            self.publish_cloud()
            if self.pending_cloud is None:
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
