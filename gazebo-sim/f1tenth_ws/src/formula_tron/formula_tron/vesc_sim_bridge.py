#!/usr/bin/env python3
"""
VESC to Sim Bridge Node
Translates "Real Car" VESC commands to Simulation "Drive" commands.
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64
from ackermann_msgs.msg import AckermannDriveStamped

class VescSimBridge(Node):
    def __init__(self):
        super().__init__('vesc_sim_bridge')

        # Real Car Constants (Must match config.py/control_gui.py)
        self.VESC_SPEED_GAIN = 4614.0
        self.VESC_SPEED_OFFSET = 0.0
        self.VESC_STEER_GAIN = -1.2135
        self.VESC_STEER_OFFSET = 0.5304

        # State
        self.current_speed_erpm = 0.0
        self.current_servo_pos = 0.5304

        # Subscribers
        self.speed_sub = self.create_subscription(
            Float64, 
            '/commands/motor/speed', 
            self.speed_callback, 
            10)
            
        self.steer_sub = self.create_subscription(
            Float64, 
            '/commands/servo/position', 
            self.steer_callback, 
            10)

        # Publisher
        self.drive_pub = self.create_publisher(
            AckermannDriveStamped, 
            '/drive', 
            10)

        self.get_logger().info('VESC -> Sim Bridge Started')

    def speed_callback(self, msg):
        self.current_speed_erpm = msg.data
        self.publish_drive()

    def steer_callback(self, msg):
        self.current_servo_pos = msg.data
        self.publish_drive()

    def publish_drive(self):
        # 1. Convert ERPM to m/s
        # erpm = speed_ms * gain + offset
        # speed_ms = (erpm - offset) / gain
        speed_ms = (self.current_speed_erpm - self.VESC_SPEED_OFFSET) / self.VESC_SPEED_GAIN

        # 2. Convert Servo Position to Radians
        # pos = radians * gain + offset
        # radians = (pos - offset) / gain
        steering_rad = (self.current_servo_pos - self.VESC_STEER_OFFSET) / self.VESC_STEER_GAIN

        # 3. Publish
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.drive.speed = float(speed_ms)
        msg.drive.steering_angle = float(steering_rad)
        
        self.drive_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = VescSimBridge()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
