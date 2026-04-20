# Formula-Tron — NVIDIA Omniverse Digital Twin

An NVIDIA Omniverse Kit extension, C++17 ROS 2 telemetry streamer, and CI traceability REST service that mirror the Formula-Tron 1/10-scale autonomous race car into an **OpenUSD** stage for live telemetry monitoring and post-run verification.

## Architecture

```
ROS 2 Vehicle / Gazebo Sim (/odom, /commands/motor/speed, /commands/servo/position)
        │
        ▼
┌──────────────────────────────────────────────────────────┐
│ C++17 ROS 2 Node (`formula_tron_telemetry_cpp`)          │
│  • 52-byte CRC-32 binary UDP frame ("FTDT") @ 30 Hz      │
│  • VESC ERPM / servo -> SI m/s & steering rad conversion │
└───────────────────────────┬──────────────────────────────┘
                            │ UDP (:9870)
                            ▼
┌──────────────────────────────────────────────────────────┐
│ Omniverse Kit Extension (`formula_tron.digital_twin`)    │
│  • Loads `f1tenth_camera.urdf.xacro` into OpenUSD stage  │
│  • Mirrors live pose (x, y, yaw), steering & wheel spin  │
│  • `omni.ui` Replay Panel: planned vs. driven BasisCurves│
│  • Flags runs violating <=33.3 ms latency or <=0.12 m CTE│
└───────────────────────────┬──────────────────────────────┘
                            │ REST (`/api/v1/runs/{id}`)
                            ▼
┌──────────────────────────────────────────────────────────┐
│ CI Traceability API (`ci_results_api`, FastAPI)          │
│  • Maps 282-test pytest runs across all 24 requirements  │
└──────────────────────────────────────────────────────────┘
```

## Directory Layout

- `exts/formula_tron.digital_twin/` — Omniverse Kit extension (`extension.toml`, URDF-to-OpenUSD stage loader, UDP telemetry receiver, replay analyzer, `omni.ui` panel, REST CI client)
- `ros2_telemetry_ws/src/formula_tron_telemetry_cpp/` — C++17 `ament_cmake` ROS 2 telemetry streamer node + standalone packet codec & unit tests
- `ci_results_api/` — FastAPI service mapping GitHub Actions `pytest` / JUnit XML results to Formula-Tron's 24 requirements
- `sample_runs/` — Logged oval-track runs (nominal pass + hairpin latency/tracking violation)
- `artifacts/formula_tron_scene.usda` — Pre-generated ASCII OpenUSD stage ready to open in Omniverse USD Composer
- `tests/` — `pytest` suite covering the C++/Python wire protocol, OpenUSD stage hierarchy, replay requirement flags, and CI REST API

## Quick Start

### 1. Run the `pytest` Suite (Standalone OpenUSD + FastAPI)

```bash
cd omniverse-digital-twin
pip install -r requirements.txt
pytest
```

### 2. Start the CI Traceability REST Server

```bash
uvicorn ci_results_api.app:app --port 8088
```

### 3. Build & Run the C++17 ROS 2 Telemetry Streamer

```bash
cd omniverse-digital-twin/ros2_telemetry_ws
colcon build --packages-select formula_tron_telemetry_cpp
source install/setup.bash
ros2 run formula_tron_telemetry_cpp telemetry_streamer_node --ros-args -p omniverse_host:=127.0.0.1 -p omniverse_port:=9870
```

### 4. Load the Extension in NVIDIA Omniverse Kit

1. Open **Window -> Extensions**, click the gear icon, and add `omniverse-digital-twin/exts` to **Extension Search Paths**.
2. Enable **`formula_tron.digital_twin`** (*Formula-Tron Digital Twin*) — the car URDF loads onto `/World/FormulaTron` and the **Formula-Tron Digital Twin** `omni.ui` panel opens automatically.
