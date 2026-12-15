"""Remove returns from the pedestal and the camera bracket."""

from math import cos, sin

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class ScanFilter(Node):
    def __init__(self):
        super().__init__('scan_filter')
        self.publisher = self.create_publisher(LaserScan, '/scan', 10)
        self.create_subscription(LaserScan, '/scan_raw', self.filter, qos_profile_sensor_data)

    def filter(self, msg):
        for i, distance in enumerate(msg.ranges):
            angle = msg.angle_min + i*msg.angle_increment
            x = 0.245 + distance*cos(angle)
            y = distance*sin(angle)
            if abs(x) < 0.30 and abs(y) < 0.205:
                msg.ranges[i] = float('nan')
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
