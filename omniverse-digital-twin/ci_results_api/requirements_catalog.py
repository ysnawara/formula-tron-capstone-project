"""Canonical catalog of Formula-Tron's 24 system requirements across 10 design modules (282 tests)."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class RequirementSpec:
    req_id: str
    module: str
    title: str
    tests_total: int
    threshold: str


REQUIREMENTS_24: tuple[RequirementSpec, ...] = (
    # 1. Perception / HSV Filtering
    RequirementSpec("REQ-01", "Perception", "RGB and depth frame dimension/dtype validation", 12, "640x480 uint8/uint16"),
    RequirementSpec("REQ-02", "Perception", "HSV green boundary segmentation and morphology", 14, "H:[35,90], S>=50, V>=50"),
    RequirementSpec("REQ-03", "Perception", "Histogram peak finding and 3-lane hysteresis", 12, "0.85 m nominal lane width"),
    # 2. BEV & Polynomial Fitting
    RequirementSpec("REQ-04", "BEV & Curve Fit", "Bird's-eye-view perspective homography transform", 12, "Bottom 40% ROI warp"),
    RequirementSpec("REQ-05", "BEV & Curve Fit", "RANSAC quadratic centerline fitting", 14, "30 iters, >=75% consensus"),
    RequirementSpec("REQ-06", "BEV & Curve Fit", "Kalman coefficient smoothing and 5-frame holdover", 10, "<=5 dropout frames"),
    RequirementSpec("REQ-07", "BEV & Curve Fit", "End-to-end camera-to-actuator pipeline latency", 10, "<=33.3 ms at 30 Hz"),
    # 3. Classical PD Control
    RequirementSpec("REQ-08", "PD Control", "Curvature-adaptive lookahead target extraction", 12, "Lookahead ratio [0.2, 0.5]"),
    RequirementSpec("REQ-09", "PD Control", "PD steering law and turn-based speed slowdown", 12, "Kp=0.85, Kd=0.20"),
    # 4. Nonlinear MPC Control
    RequirementSpec("REQ-10", "MPC Control", "Kinematic bicycle dynamics rollout accuracy", 14, "Wheelbase L=0.324 m"),
    RequirementSpec("REQ-11", "MPC Control", "Receding-horizon centerline lateral tracking error", 14, "<=0.12 m cross-track error"),
    RequirementSpec("REQ-12", "MPC Control", "Friction-limited cornering speed and lateral-accel cost", 10, "v <= sqrt(mu*g/kappa)"),
    # 5. Safety Watchdog & Fault Handling
    RequirementSpec("REQ-13", "Safety Watchdog", "Command/vision watchdog automatic motor cutoff", 14, "<=2.0 s timeout"),
    RequirementSpec("REQ-14", "Safety Watchdog", "Consecutive-error trip and NaN/Inf command rejection", 12, "Max 10 consecutive errors"),
    # 6. Depth Obstacle Avoidance
    RequirementSpec("REQ-15", "Obstacle Safety", "RealSense depth ROI emergency braking", 12, "Stop at <=0.50 m obstacle"),
    RequirementSpec("REQ-16", "Obstacle Safety", "Deadman bumper (LB) instant manual override", 10, "Single-frame override"),
    # 7. VESC Actuation & Rate Limiting
    RequirementSpec("REQ-17", "VESC Actuation", "Steering angle clamp and slew-rate limiter", 12, "|delta|<=0.45 rad, <=3.2 rad/s"),
    RequirementSpec("REQ-18", "VESC Actuation", "Longitudinal accel limit and ERPM/servo calibration", 12, "<=2.0 m/s^2, 4614 ERPM/(m/s)"),
    # 8. AprilTag Lap Timing
    RequirementSpec("REQ-19", "Lap Timing", "AprilTag 36h11 finish-line detection and debounce", 12, ">=12.0 s min lap gate"),
    RequirementSpec("REQ-20", "Lap Timing", "Lap-time aggregation and CSV/JSON export", 10, "Millisecond resolution"),
    # 9. Operator GUI & Telemetry
    RequirementSpec("REQ-21", "GUI & Telemetry", "Live gain/HSV preset tuning and Expo safety interlock", 12, "JSON preset round-trip"),
    RequirementSpec("REQ-22", "GUI & Telemetry", "Thread-safe 30 Hz telemetry ring buffer and logger", 10, "1800-sample circular buffer"),
    # 10. Sim-to-Real & Launch Infrastructure
    RequirementSpec("REQ-23", "Sim-to-Real & CI", "ROS 2 package build, launch files, and topic contracts", 10, "Zero missing topics"),
    RequirementSpec("REQ-24", "Sim-to-Real & CI", "Gazebo bridge parity and pre-flight verification", 10, "Sim/hardware topic parity"),
)

TOTAL_SUITE_TESTS: int = sum(spec.tests_total for spec in REQUIREMENTS_24)
assert len(REQUIREMENTS_24) == 24
assert TOTAL_SUITE_TESTS == 282
