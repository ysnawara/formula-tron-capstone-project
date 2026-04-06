import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    # Package Paths
    sim_pkg = get_package_share_directory('f1tenth_gazebo_sim')
    real_pkg = get_package_share_directory('formula_tron')
    
    # 1. Launch Simulation (Gazebo + Robot + World)
    # We reuse the existing simulation launch file
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(sim_pkg, 'launch', 'simulation.launch.py')
        ]),
        launch_arguments={
            'world': 'oval_track_simple.world',
            'rviz': 'false',
            'x_pose': '0.0',
            'y_pose': '-1.8',  # ON the center line
            'yaw': '0.0'
        }.items()
    )
    
    # 2. Infrastructure Nodes (Required for Sim)
    
    # Republish /front_camera/image_raw -> /camera/image_raw (if needed)
    # The real car code expects: config.CAMERA_TOPIC (usually /camera/color/image_raw)
    # We will remap in the vision controller instead.
    
    # Republish Sim Camera to Real Car Topic Name
    # Sim: /front_camera/image_raw
    # Real: /camera/color/image_raw (Standard RealSense topic)
    camera_bridge = Node(
        package='image_transport',
        executable='republish',
        name='camera_bridge',
        arguments=[
            'raw', # Input transport
            'in:=/front_camera/image_raw',
            'raw', # Output transport
            'out:=/camera/color/image_raw' 
        ],
        output='screen'
    )
    
    # Ackermann -> Twist (Required for Gazebo diff drive)
    ackermann_to_twist = Node(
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
    
    # 3. Real Car Nodes
    
    # VESC Bridge (Real commands -> Sim commands)
    vesc_bridge = Node(
        package='formula_tron',
        executable='vesc_sim_bridge',
        name='vesc_sim_bridge',
        output='screen'
    )
    
    # Vision Controller (The BRAINS)
    vision_controller = Node(
        package='formula_tron',
        executable='vision_controller',
        name='vision_controller',
        output='screen',
        # We can pass parameters here if we want to override defaults
        parameters=[{
            'kp': 0.75,
            'base_speed': 1.5,
            'camera_topic': '/camera/color/image_raw' # Ensure it matches bridge
        }]
    )

    # 4. GUI (Optional - usually run separately but we can launch it)
    # It's a PyQt app so it might be better to run manually, but we'll include it.
    control_gui = Node(
        package='formula_tron',
        executable='control_gui',
        name='control_gui',
        output='screen'
    )
    
    return LaunchDescription([
        simulation,
        
        # Wait for Gazebo to start
        TimerAction(
            period=5.0,
            actions=[
                camera_bridge,
                ackermann_to_twist,
                vesc_bridge,
                vision_controller,
                control_gui
            ]
        )
    ])
