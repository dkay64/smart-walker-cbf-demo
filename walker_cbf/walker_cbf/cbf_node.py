"""ROS 2 node: slow the user's speed command near obstacles using a CBF.

Subscribes:  /scan          (LaserScan)  distances from the laser
             /cmd_vel_user  (Twist)      what the user asks for
Publishes:   /cmd_vel       (Twist)      what the robot is told to do
"""

import math

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan

from walker_cbf.filters import cbf_filter


def distance_ahead(ranges, angles, half_width, front_offset):
    """Distance from the robot's front edge to the nearest thing in its path, m.

    The path is a straight strip ahead, half_width to each side of the center.
    Assumes the laser is on the center line and angle 0 is straight ahead.
    Returns infinity if the strip is empty.
    Can be negative if something is right beside the front half of the robot.
    """
    ranges = np.asarray(ranges)
    hit = np.isfinite(ranges)  # infinity means that beam hit nothing
    x = ranges[hit] * np.cos(angles[hit])  # forward of the laser
    y = ranges[hit] * np.sin(angles[hit])  # left of the laser

    in_path = (x > 0) & (np.abs(y) <= half_width)
    if not in_path.any():
        return math.inf
    return float(x[in_path].min()) - front_offset


class CbfNode(Node):
    def __init__(self):
        super().__init__("cbf_node")
        # Settings, changeable at startup with: --ros-args -p tau:=2.0
        self.d_min = self.declare_parameter("d_min", 0.4).value  # m
        self.tau = self.declare_parameter("tau", 1.0).value  # s
        # Robot size, from the TurtleBot3 Waffle simulation model
        self.half_width = self.declare_parameter("half_width", 0.20).value  # m
        self.front_offset = self.declare_parameter("front_offset", 0.13).value  # m
        # A scan older than this is not trusted (scans arrive every 0.2 s)
        self.scan_timeout = self.declare_parameter("scan_timeout", 0.5).value  # s

        self.user_cmd = None  # latest Twist from the user
        self.d = 0.0  # latest distance ahead, m
        self.scan_time = None  # when the latest scan arrived

        self.create_subscription(LaserScan, "scan", self.on_scan, 10)
        self.create_subscription(Twist, "cmd_vel_user", self.on_user_cmd, 10)
        self.pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.create_timer(0.05, self.on_timer)  # 20 times a second

    def on_scan(self, msg):
        angles = msg.angle_min + np.arange(len(msg.ranges)) * msg.angle_increment
        self.d = distance_ahead(msg.ranges, angles, self.half_width, self.front_offset)
        self.scan_time = self.get_clock().now()

    def on_user_cmd(self, msg):
        self.user_cmd = msg

    def scan_is_fresh(self):
        if self.scan_time is None:
            return False
        age = (self.get_clock().now() - self.scan_time).nanoseconds / 1e9
        return age < self.scan_timeout

    def on_timer(self):
        """Filter the latest command again, since the distance keeps changing."""
        if self.user_cmd is None:
            return  # nobody is driving yet, so stay silent

        # Without a fresh scan we are blind: d = 0 blocks forward motion only.
        d = self.d if self.scan_is_fresh() else 0.0

        out = Twist()
        out.linear.x = cbf_filter(self.user_cmd.linear.x, d, self.d_min, self.tau)
        out.angular.z = self.user_cmd.angular.z  # turning is not filtered
        self.pub.publish(out)


def main():
    # Let Python handle Ctrl+C, so ROS is still running when we send the stop below
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = CbfNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass  # Ctrl+C is the normal way to stop
    finally:
        node.pub.publish(Twist())  # tell the robot to stop before we exit
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
