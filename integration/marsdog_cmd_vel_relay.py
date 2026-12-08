#!/usr/bin/env python3
"""Forward local ROS velocity messages to the optional Roll2000-Pitch input."""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from marsdog_lowstate_socket import UnixDatagramWriter, VELOCITY_PACKET


class CommandRelay(Node):
    def __init__(self):
        super().__init__("marsdog_cmd_vel_relay")
        self.declare_parameter("socket_path", "")
        path = self.get_parameter("socket_path").value
        if not path.startswith("/"):
            raise ValueError("socket_path must be absolute")
        self.writer = UnixDatagramWriter(path)
        self.create_subscription(Twist, "/cmd_vel", self.forward, 1)
        self.get_logger().info("Forwarding /cmd_vel to the local Roll2000-Pitch input")

    def forward(self, twist):
        vx, yaw = twist.linear.x, twist.angular.z
        other = (twist.linear.y, twist.linear.z, twist.angular.x, twist.angular.y)
        if not all(math.isfinite(v) for v in (vx, yaw, *other)) or any(other):
            vx, yaw = 0., 0.
        self.writer.send(VELOCITY_PACKET.pack(time.monotonic(), vx, yaw))


def main():
    rclpy.init()
    relay = None
    try:
        relay = CommandRelay()
        rclpy.spin(relay)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if relay is not None:
            relay.writer.close()
            relay.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
