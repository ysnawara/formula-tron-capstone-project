"""
Formula-Tron F1TENTH Gazebo Simulation Launch File

Launches:
- Gazebo with selected track world
- F1TENTH robot with camera
- Robot state publisher for TF
- (Optional) RViz for visualization

Usage:
    ros2 launch f1tenth_gazebo_sim simulation.launch.py
    ros2 launch f1tenth_gazebo_sim simulation.launch.py world:=oval_track.world
    ros2 launch f1tenth_gazebo_sim simulation.launch.py rviz:=true
"""

import os
import subprocess
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    # Get package directory
    pkg_share = get_package_share_directory('f1tenth_gazebo_sim')
    
    # Paths
    urdf_file = os.path.join(pkg_share, 'urdf', 'f1tenth_camera.urdf.xacro')
    worlds_dir = os.path.join(pkg_share, 'worlds')
    
    # Launch arguments
    world_arg = DeclareLaunchArgument(
        'world',
        default_value='oval_track_simple.world',
        description='World file to load'
    )
    
    rviz_arg = DeclareLaunchArgument(
        'rviz',
        default_value='false',
        description='Launch RViz visualization'
    )
    
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation time'
    )
    
    x_pose_arg = DeclareLaunchArgument(
        'x_pose',
        default_value='0.0',
        description='Initial X position of robot'
    )
    
    y_pose_arg = DeclareLaunchArgument(
        'y_pose',
        default_value='-1.8',
        description='Initial Y position of robot (center line)'
    )
    
    yaw_arg = DeclareLaunchArgument(
        'yaw',
        default_value='0.0',
        description='Initial yaw angle of robot (radians)'
    )
    
    # Process URDF with xacro (Foxy-compatible method)
    robot_description_content = subprocess.check_output(
        ['xacro', urdf_file]
    ).decode('utf-8')
    
    robot_description = {'robot_description': robot_description_content}
    
    # Launch Gazebo
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')
        ]),
        launch_arguments={
            'world': PathJoinSubstitution([worlds_dir, LaunchConfiguration('world')]),
            'verbose': 'true',
        }.items()
    )
    
    # Robot state publisher
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[
            robot_description,
            {'use_sim_time': LaunchConfiguration('use_sim_time')}
        ]
    )
    
    # Joint state publisher
    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}]
    )
    
    # Spawn robot in Gazebo
    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        name='spawn_f1tenth',
        arguments=[
            '-entity', 'f1tenth',
            '-topic', 'robot_description',
            '-x', '0.0',
            '-y', '-1.8',
            '-z', '0.1',  # Spawn slightly above ground, will settle
            '-Y', '0.0'
        ],
        output='screen'
    )
    
    # RViz (optional)
    rviz_config = os.path.join(pkg_share, 'config', 'simulation.rviz')
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config] if os.path.exists(rviz_config) else [],
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen'
    )
    
    return LaunchDescription([
        # Arguments
        world_arg,
        rviz_arg,
        use_sim_time_arg,
        x_pose_arg,
        y_pose_arg,
        yaw_arg,
        
        # Nodes
        gazebo,
        robot_state_publisher,
        joint_state_publisher,
        spawn_robot,
        rviz,
    ])

