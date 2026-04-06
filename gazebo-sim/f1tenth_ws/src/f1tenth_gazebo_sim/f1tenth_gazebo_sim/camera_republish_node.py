#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Image, CameraInfo


class CameraRepublishNode(Node):
    """
    Republish the Gazebo camera stream to a stable topic name for tools.

    Why this exists:
    - Different Gazebo/ROS plugin setups often publish camera images under different namespaces.
    - Some tools are picky about QoS; we subscribe with sensor_data QoS (best effort)
      and publish with reliable QoS for maximum compatibility.
    """

    def __init__(self):
        super().__init__('camera_republish_node')

        self.declare_parameter('in_image', '/front_camera/image_raw')
        self.declare_parameter('in_info', '/front_camera/camera_info')
        self.declare_parameter('out_image', '/camera/image_raw')
        self.declare_parameter('out_info', '/camera/camera_info')

        in_image = self.get_parameter('in_image').value
        in_info = self.get_parameter('in_info').value
        out_image = self.get_parameter('out_image').value
        out_info = self.get_parameter('out_info').value

        reliable_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)

        self._image_pub = self.create_publisher(Image, out_image, reliable_qos)
        self._info_pub = self.create_publisher(CameraInfo, out_info, reliable_qos)

        self._image_sub = self.create_subscription(Image, in_image, self._on_image, qos_profile_sensor_data)
        self._info_sub = self.create_subscription(CameraInfo, in_info, self._on_info, qos_profile_sensor_data)

        self.get_logger().info(f'Republishing:')
        self.get_logger().info(f'  Image: {in_image}  ->  {out_image}')
        self.get_logger().info(f'  Info : {in_info}   ->  {out_info}')

    def _on_image(self, msg: Image) -> None:
        self._image_pub.publish(msg)

    def _on_info(self, msg: CameraInfo) -> None:
        self._info_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = CameraRepublishNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()


