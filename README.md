# Formula-Tron

**Autonomous F1TENTH Racing Using Computer Vision and Optimal Control**

McMaster Mechatronics Capstone 2025–2026 · Group 6

<p align="center">
  <img src="assets/gui-screenshot.png" alt="Formula-Tron Control GUI" width="700"/>
</p>

<p align="center">
  <img src="assets/vision-pipeline.gif" alt="Vision Pipeline in Action" width="500"/>
</p>

---

Formula-Tron is a real-time vision-based autonomous racing system built for the [F1TENTH](https://f1tenth.org/) 1/10th-scale platform. It uses an onboard Intel RealSense D435i camera to detect track boundaries via HSV filtering and polynomial fitting, then drives the car using either classical PD control or nonlinear Model Predictive Control (MPC). The system is built on ROS 2 and ships with a full-featured PyQt5 control GUI for live tuning, telemetry, and manual override.

A parallel [Gazebo simulation](#gazebo-simulation) allows full algorithm development and testing without hardware, and an [NVIDIA Omniverse digital twin](#nvidia-omniverse-digital-twin) mirrors live vehicle telemetry and replays logged runs in OpenUSD alongside CI requirement status.

## System Architecture

```
Camera (RealSense D435i)
        │
        ▼
┌──────────────────┐
│   Perception     │  HSV filtering → histogram peak detection
│   Pipeline       │  polynomial lookahead → waypoint extraction
│                  │  AprilTag detection → lap timing
└────────┬─────────┘
         │
         ▼
┌──────────────────┐
│   Controller     │  Poly LookAhead (PD)  ─── classical steering
│   Registry       │  MPC (CasADi/IPOPT)   ─── optimal trajectory
│                  │  Legacy (histogram)    ─── fallback mode
└────────┬─────────┘
         │
         ▼
┌──────────────────┐
│   Safety Layer   │  Watchdog timer (2s timeout)
│                  │  Obstacle detection (depth ROI)
│                  │  Rate limiting (3.2 rad/s, 2.0 m/s²)
│                  │  Steering/speed clamping
└────────┬─────────┘
         │
         ▼
    VESC Motor Controller → Drive
```

## Tech Stack

| Component | Technology |
|-----------|------------|
| Platform | F1TENTH (1/10 scale RC car) |
| Compute | NVIDIA Jetson Orin Nano |
| Camera | Intel RealSense D435i |
| Middleware | ROS 2 Foxy |
| Vision | OpenCV (HSV filtering, BEV transform, polynomial fitting) |
| MPC Solver | CasADi + IPOPT |
| Control GUI | PyQt5 + pyqtgraph |
| Digital Twin | NVIDIA Omniverse Kit, OpenUSD, FastAPI |
| Languages | Python 3, C++17 |

## Control Modes

| Mode | Description |
|------|-------------|
| **Poly LookAhead** | Bird's-eye-view polynomial fitting with PD steering control. Default mode. |
| **MPC** | Nonlinear Model Predictive Control using CasADi/IPOPT. Plans optimal trajectories over a receding horizon with speed-adaptive lookahead. |
| **Legacy** | Histogram-based lane detection with PD control. Lightweight fallback mode. |
| **Expo** | On-stand demonstration mode with choreographed motor/servo routines and battery monitoring. |

## Project Structure

```
formula-tron-capstone-project/
├── car-stack/                         # Production vehicle software
│   ├── formula_tron/
│   │   ├── formula_tron/
│   │   │   ├── vision_controller.py       # Main ROS 2 node — perception + control loop
│   │   │   ├── control_gui.py             # PyQt5 operator interface
│   │   │   ├── config.py                  # Global configuration & tunables
│   │   │   └── utils/
│   │   │       ├── track_detection.py         # HSV + histogram lane detection
│   │   │       ├── lane_detection.py          # BEV polynomial fitting
│   │   │       ├── mpc_controller.py          # CasADi MPC solver
│   │   │       ├── pd_controller.py           # Classical PD controller
│   │   │       ├── safety.py                  # Watchdog + obstacle detection
│   │   │       ├── lap_timer.py               # AprilTag-based lap timing
│   │   │       ├── telemetry.py               # Live telemetry recording
│   │   │       └── vehicle_model.py           # Bicycle dynamics model
│   │   ├── test/                          # 251 unit tests across 11 modules
│   │   ├── launch/                        # ROS 2 launch files
│   │   └── setup.py
│   ├── scripts/                           # Deployment & validation scripts
│   └── docs/                              # Additional documentation
│
├── gazebo-sim/                        # Gazebo simulation environment
│   └── f1tenth_ws/
│       └── src/
│           ├── f1tenth_gazebo_sim/         # Gazebo world, URDF, vision PD node
│           └── formula_tron/              # Sim-adapted package + VESC bridge
│
├── omniverse-digital-twin/            # NVIDIA Omniverse Kit extension & OpenUSD twin
│   ├── exts/formula_tron.digital_twin/    # URDF->OpenUSD loader, live mirror & omni.ui panel
│   ├── ros2_telemetry_ws/                 # C++17 ROS 2 compact UDP telemetry streamer
│   ├── ci_results_api/                    # FastAPI REST service (24 requirements / 282 tests)
│   └── tests/                             # pytest suite for USD stage, replay & CI API
│
└── README.md
```

## Build & Run

### On the car (Jetson Orin Nano)

```bash
cp -r formula_tron/ ~/your_ws/src/
cd ~/your_ws
colcon build --packages-select formula_tron
source install/setup.bash
ros2 launch formula_tron bringup.launch.py
```

### GUI only (no hardware)

The GUI runs standalone for layout testing and tuning. Without camera hardware, topic warnings will appear but the interface is fully functional.

```bash
ros2 run formula_tron control_gui
```

### Gazebo Simulation

A standalone Gazebo simulation in `gazebo-sim/` reproduces the same ROS topic structure so algorithms can be developed without hardware. Requires Ubuntu 20.04, ROS 2 Foxy, and Gazebo 11.

```bash
cd gazebo-sim
./scripts/run_simulation.sh
```

On Windows, double-click `gazebo-sim/RUN_Simulation.bat` to launch via WSL2.

See [`gazebo-sim/README.md`](gazebo-sim/README.md) for setup details.

### NVIDIA Omniverse Digital Twin

`omniverse-digital-twin/` provides an Omniverse Kit extension (`formula_tron.digital_twin`), a C++17 ROS 2 telemetry streamer (`formula_tron_telemetry_cpp`), and a FastAPI CI traceability service (`ci_results_api`). It loads `f1tenth_camera.urdf.xacro` onto an OpenUSD stage, mirrors live pose/steering/speed over 52-byte CRC-32 UDP packets, replays logged test runs with planned-vs-driven `BasisCurves` overlays, flags latency (`>33.3 ms`) and tracking (`>0.12 m`) violations, and displays `pytest` status across all 24 requirements.

```bash
cd omniverse-digital-twin
pip install -r requirements.txt
pytest
```

See [`omniverse-digital-twin/README.md`](omniverse-digital-twin/README.md) for Kit extension setup and C++ ROS 2 build instructions.

## Controls

### Keyboard (GUI)

| Key | Action |
|-----|--------|
| W / S | Forward / Reverse |
| A / D | Steer Left / Right |
| SPACE | Emergency Stop |

### Joystick

| Control | Action |
|---------|--------|
| **LB (Left Bumper)** | **Hold for manual override** (instantly disables autonomous) |
| Left Stick Y | Throttle |
| Right Stick X | Steering |

## Tuning

All parameters are adjustable live through the GUI:

- **Kp / Kd** — PD steering gains
- **HSV Thresholds** — Track color detection (auto-calibration available)
- **Auto Speed** — Target autonomous speed
- **MPC Horizon / Weights** — Trajectory optimization parameters (when in MPC mode)

Tuning presets can be saved/loaded as JSON files.

## Safety

The system includes multiple layers of safety:

- **Watchdog Timer** — Automatically stops the car if no control commands are received within 2 seconds
- **Obstacle Detection** — Depth-based ROI filtering detects obstacles and triggers emergency braking
- **Rate Limiting** — Steering rate capped at 3.2 rad/s, acceleration at 2.0 m/s²
- **Joystick Override** — Physical deadman switch (LB) instantly overrides autonomous mode

## Testing

282 total tests with 100% requirement coverage across all 24 requirements and 10 design modules:

| Tier | Tests | Scope | ROS Required |
|------|-------|-------|--------------|
| Unit | 223 | Safety, detection, control math, config | No |
| Integration | 21 | Node behavior, topic flow (mocked) | Yes |
| Launch | 26 | Environment, build, drivers, camera | Yes |
| System | 12 | Full hardware integration | Hardware |

```bash
# Run unit tests (works on any OS)
python -m pytest car-stack/formula_tron/test/unit/ -v

# Run with coverage
pytest --cov=formula_tron --cov-report=html
```

See [`car-stack/formula_tron/test/README.md`](car-stack/formula_tron/test/README.md) for the full testing guide.

## License

MIT
