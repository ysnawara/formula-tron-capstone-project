# Gazebo Simulation

Standalone Gazebo simulation of the Formula-Tron F1TENTH car. Reproduces the same ROS 2 topic structure as the physical car so vision and control algorithms can be developed and tested without hardware.

For a full project overview, see the [root README](../README.md).

## Requirements

| Requirement | Version |
|-------------|---------|
| OS | Ubuntu 20.04 (WSL2 or native) |
| ROS | ROS 2 Foxy |
| Simulator | Gazebo 11 |

## Setup

### First-time install

```bash
chmod +x scripts/setup_from_scratch.sh
./scripts/setup_from_scratch.sh
```

On Windows, double-click `SETUP_OneTime.bat` instead.

### Run the simulation

```bash
./scripts/run_simulation.sh
```

On Windows, double-click `RUN_Simulation.bat`.

You should see a Gazebo window with an oval track and a camera view showing the lane detection overlay. The car will begin driving autonomously.

## Key ROS Topics

| Topic | Type | Direction |
|-------|------|-----------|
| `/front_camera/image_raw` | sensor_msgs/Image | Sim → Code |
| `/drive` | ackermann_msgs/AckermannDriveStamped | Code → Sim |
| `/odom` | nav_msgs/Odometry | Sim → Code |
