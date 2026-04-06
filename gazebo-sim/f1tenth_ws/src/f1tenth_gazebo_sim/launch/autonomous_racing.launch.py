"""
Formula-Tron Autonomous Racing Launch File

Launches:
1. Gazebo with oval racing track
2. F1TENTH car with camera
3. Vision PD controller with built-in camera display

Usage:
    ros2 launch f1tenth_gazebo_sim autonomous_racing.launch.py
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('f1tenth_gazebo_sim')
    
    # 1. Launch Simulation (Gazebo + robot)
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(pkg_share, 'launch', 'simulation.launch.py')
        ]),
        launch_arguments={
            'world': 'oval_track_simple.world',  # Oval track
            'rviz': 'false',
            'x_pose': '0.0',   # Middle of straight section
            'y_pose': '-1.8',  # ON the center line
            'yaw': '0.0'       # Facing +X direction
        }.items()
    )
    
    # 2. Vision PD Controller with built-in camera display (delayed 5s to let Gazebo start)
    # Camera window: 640x480, positioned to the right of Gazebo (1680px wide)
    controller = TimerAction(
        period=5.0,
        actions=[
            Node(
                package='f1tenth_gazebo_sim',
                executable='vision_pid_node.py',
                name='vision_lane_follower',
                output='screen',
                parameters=[{
                    # PD Control
                    'kp': 0.75,
                    'kd': 0.0,
                    'base_speed': 0.8,
                    # Camera Display Window
                    'show_camera': True,
                    'camera_window_width': 640,
                    'camera_window_height': 480,
                    'camera_window_x': 1700,  # Right side of 1680px Gazebo window
                    'camera_window_y': 50,    # Near top
                }]
            )
        ]
    )
    
    return LaunchDescription([
        simulation,
        # Ensures /camera/image_raw always exists for tools (republished from /front_camera/*)
        TimerAction(
            period=3.5,
            actions=[
                Node(
                    package='f1tenth_gazebo_sim',
                    executable='camera_republish_node.py',
                    name='camera_republish',
                    output='screen',
                )
            ]
        ),
        # Converts /drive steering-angle commands into /cmd_vel yaw-rate commands for the Gazebo diff-drive plugin
        TimerAction(
            period=3.5,
            actions=[
                Node(
                    package='f1tenth_gazebo_sim',
                    executable='ackermann_to_twist.py',
                    name='ackermann_to_twist',
                    output='screen',
                    parameters=[{
                        'in_topic': '/drive',
                        'out_topic': '/cmd_vel',
                        'wheelbase': 0.324,
                    }]
                )
            ]
        ),
        controller,
    ])
