"""Remove returns from the pedestal and the camera bracket."""

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

# Matches lidar_link xyz in description/mobile_manipulator.urdf.xacro.
LIDAR_X = 0.245
BODY_HALF_LENGTH = 0.30
BODY_HALF_WIDTH = 0.205


class ScanFilter(Node):
    def __init__(self):
        super().__init__('scan_filter')
        self.publisher = self.create_publisher(LaserScan, '/scan', 10)
        self.create_subscription(LaserScan, '/scan_raw', self.filter, qos_profile_sensor_data)
        self._trig_key = None
        self._cos = None
        self._sin = None

    def filter(self, msg):
        n = len(msg.ranges)
        if n:
            key = (n, msg.angle_min, msg.angle_increment)
            if key != self._trig_key:
                angles = msg.angle_min + np.arange(n, dtype=np.float32) * msg.angle_increment
                self._cos = np.cos(angles)
                self._sin = np.sin(angles)
                self._trig_key = key
            ranges = np.asarray(msg.ranges, dtype=np.float32).copy()
            finite = np.isfinite(ranges)
            x = np.zeros(n, dtype=np.float32)
            y = np.zeros(n, dtype=np.float32)
            x[finite] = LIDAR_X + ranges[finite] * self._cos[finite]
            y[finite] = ranges[finite] * self._sin[finite]
            hit_body = finite & (np.abs(x) < BODY_HALF_LENGTH) & (np.abs(y) < BODY_HALF_WIDTH)
            if np.any(hit_body):
                ranges[hit_body] = np.nan
                msg.ranges = ranges
        self.publisher.publish(msg)


def main():
    rclpy.init()
    node = ScanFilter()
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
