#!/usr/bin/env python3
"""Convert AckermannDriveStamped (/drive) to Twist (/cmd_vel).

In this project the Gazebo vehicle is driven via a diff-drive plugin that expects:
- Twist.linear.x: forward speed (m/s)
- Twist.angular.z: yaw rate (rad/s)

F1TENTH-style controllers typically output:
- AckermannDriveStamped.drive.speed (m/s)
- AckermannDriveStamped.drive.steering_angle (rad)

We convert steering angle to yaw rate using a kinematic bicycle approximation:
  omega = v / wheelbase * tan(steering_angle)
"""

import rclpy
from rclpy.node import Node

from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import Twist
import math


class AckermannToTwist(Node):
    def __init__(self):
        super().__init__('ackermann_to_twist')

        # Parameters
        self.declare_parameter('in_topic', '/drive')
        self.declare_parameter('out_topic', '/cmd_vel')
        self.declare_parameter('wheelbase', 0.324)
        self.declare_parameter('max_yaw_rate', 6.0)

        in_topic = self.get_parameter('in_topic').value
        out_topic = self.get_parameter('out_topic').value
        self.wheelbase = float(self.get_parameter('wheelbase').value)
        self.max_yaw_rate = float(self.get_parameter('max_yaw_rate').value)

        if self.wheelbase <= 0.0:
            self.get_logger().warn('wheelbase <= 0.0, forcing to 0.324')
            self.wheelbase = 0.324

        self._pub = self.create_publisher(Twist, out_topic, 10)
        self._sub = self.create_subscription(AckermannDriveStamped, in_topic, self._cb, 10)

        self.get_logger().info(
            f'Bridging {in_topic} (AckermannDriveStamped) -> {out_topic} (Twist) '
            f'using wheelbase={self.wheelbase:.3f}m'
        )

    def _cb(self, msg: AckermannDriveStamped):
        tw = Twist()
        v = float(msg.drive.speed)
        delta = float(msg.drive.steering_angle)

        tw.linear.x = v
        omega = (v / self.wheelbase) * math.tan(delta) if v != 0.0 else 0.0
        if self.max_yaw_rate > 0.0:
            omega = max(-self.max_yaw_rate, min(self.max_yaw_rate, omega))
        tw.angular.z = omega
        self._pub.publish(tw)


def main(args=None):
    rclpy.init(args=args)
    node = AckermannToTwist()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

