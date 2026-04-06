# F1TENTH Gazebo Simulation

Formula-Tron simulation package for ROS 2 Foxy + Gazebo 11.

## Features

- F1TENTH 1/10 scale RC car model with differential drive
- Front-facing camera (640x480 @ 30fps)
- Vision-based lane following with PD control
- Green line detection for autonomous racing
- Compatible with physical F1TENTH hardware (same ROS 2 topics)

## Prerequisites

- Ubuntu 20.04 (in WSL2 or native)
- ROS 2 Foxy
- Gazebo 11

## Usage

### Launch Autonomous Racing (Recommended)

```bash
# Full autonomous simulation with vision control
ros2 launch f1tenth_gazebo_sim autonomous_racing.launch.py
```

### Launch Base Simulation Only

```bash
# Just the simulation (no controller) - for manual testing
ros2 launch f1tenth_gazebo_sim simulation.launch.py

# Custom spawn position
ros2 launch f1tenth_gazebo_sim simulation.launch.py x_pose:=1.0 y_pose:=-3.0 yaw:=1.57
```

### Manual Control (Testing)

```bash
# Send drive commands manually
ros2 topic pub /drive ackermann_msgs/msg/AckermannDriveStamped \
  "{drive: {speed: 1.0, steering_angle: 0.0}}"
```

## ROS 2 Topics

### Published (Simulation → Your Code)

| Topic | Message Type | Description |
|-------|--------------|-------------|
| `/front_camera/image_raw` | sensor_msgs/Image | Camera feed (640x480, RGB8) |
| `/front_camera/camera_info` | sensor_msgs/CameraInfo | Camera calibration |
| `/camera/image_raw` | sensor_msgs/Image | Republished camera (reliable QoS) |
| `/odom` | nav_msgs/Odometry | Wheel odometry |
| `/tf` | tf2_msgs/TFMessage | Transform tree |

### Subscribed (Your Code → Simulation)

| Topic | Message Type | Description |
|-------|--------------|-------------|
| `/drive` | ackermann_msgs/AckermannDriveStamped | Steering + speed command |
| `/cmd_vel` | geometry_msgs/Twist | Velocity command (used by diff-drive) |

## Drive Command Format

```python
from ackermann_msgs.msg import AckermannDriveStamped

msg = AckermannDriveStamped()
msg.header.stamp = self.get_clock().now().to_msg()
msg.drive.speed = 1.0              # m/s
msg.drive.steering_angle = 0.1     # radians (-0.6 to 0.6)

self.drive_publisher.publish(msg)
```

## File Structure

```
f1tenth_gazebo_sim/
├── CMakeLists.txt
├── package.xml
├── README.md
├── f1tenth_gazebo_sim/
│   ├── vision_pid_node.py        # Main vision controller
│   ├── ackermann_to_twist.py     # Steering to yaw-rate converter
│   └── camera_republish_node.py  # Camera QoS bridge
├── launch/
│   ├── autonomous_racing.launch.py  # Main autonomous launch
│   └── simulation.launch.py         # Base simulation launch
├── urdf/
│   └── f1tenth_camera.urdf.xacro    # Robot description
└── worlds/
    └── oval_track_simple.world      # Oval track with green lines
```

## Sim2Real Transfer

This simulation uses the same topic structure as physical F1TENTH hardware:

1. **Same Topics**: `/camera/image_raw`, `/drive`, `/odom`
2. **Same Messages**: `sensor_msgs/Image`, `ackermann_msgs/AckermannDriveStamped`
3. **Same Frame IDs**: `base_link`, `camera_link`

To switch from simulation to physical car:
1. Stop the Gazebo simulation
2. Launch the f1tenth_system drivers instead
3. Your vision/control nodes should work without modification

## Troubleshooting

### No camera image
```bash
# Check if topic exists
ros2 topic list | grep camera

# Check message rate
ros2 topic hz /front_camera/image_raw
```

### Gazebo crashes
```bash
# Kill any existing Gazebo processes
killall gzserver gzclient

# Clear Gazebo cache
rm -rf ~/.gazebo/
```

### WSL2 GUI not working
```bash
# For Windows 11 (WSLg built-in) - should work automatically

# For Windows 10 (need X server like VcXsrv)
export DISPLAY=$(cat /etc/resolv.conf | grep nameserver | awk '{print $2}'):0
```

## Team

Formula-Tron - McMaster Mechatronics Capstone 2025-2026 - Group 6
