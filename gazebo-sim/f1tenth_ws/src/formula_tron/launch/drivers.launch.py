"""
Hardware Drivers Launch File

Launches VESC, joystick, and TF.
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    # Get config paths from f1tenth_stack
    f1tenth_share = get_package_share_directory('f1tenth_stack')
    
    joy_config = os.path.join(f1tenth_share, 'config', 'joy_teleop.yaml')
    vesc_config = os.path.join(f1tenth_share, 'config', 'vesc.yaml')
    mux_config = os.path.join(f1tenth_share, 'config', 'mux.yaml')

    ld = LaunchDescription()

    # Joystick driver (reads USB input)
    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy',
        parameters=[joy_config]
    )

    # Joy Teleop (converts joystick to drive commands)
    # This allows driving even without the GUI open
    joy_teleop_node = Node(
        package='joy_teleop',
        executable='joy_teleop',
        name='joy_teleop',
        parameters=[joy_config]
    )

    # VESC driver (motor controller)
    vesc_driver_node = Node(
        package='vesc_driver',
        executable='vesc_driver_node',
        name='vesc_driver_node',
        parameters=[vesc_config]
    )

    # VESC to odom (calculates speed/position)
    vesc_to_odom_node = Node(
        package='vesc_ackermann',
        executable='vesc_to_odom_node',
        name='vesc_to_odom_node',
        parameters=[vesc_config]
    )
    
    # Ackermann to VESC (helper node)
    ackermann_to_vesc_node = Node(
        package='vesc_ackermann',
        executable='ackermann_to_vesc_node',
        name='ackermann_to_vesc_node',
        parameters=[vesc_config]
    )

    # Ackermann mux (safety multiplexer)
    ackermann_mux_node = Node(
        package='ackermann_mux',
        executable='ackermann_mux',
        name='ackermann_mux',
        parameters=[mux_config],
        remappings=[('ackermann_cmd_out', 'ackermann_drive')]
    )

    # Static transforms
    static_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_baselink_to_laser',
        arguments=['0.27', '0.0', '0.11', '0.0', '0.0', '0.0', 'base_link', 'laser']
    )

    # Add all nodes
    ld.add_action(joy_node)
    ld.add_action(joy_teleop_node)
    ld.add_action(vesc_driver_node)
    ld.add_action(vesc_to_odom_node)
    ld.add_action(ackermann_to_vesc_node)
    ld.add_action(ackermann_mux_node)
    ld.add_action(static_tf_node)

    return ld
