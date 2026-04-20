#!/usr/bin/env python3
"""Generate stadium-oval Formula-Tron logged runs and export an animated OpenUSD stage."""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

TWIN_ROOT = Path(__file__).resolve().parents[1]
EXT_PY_ROOT = TWIN_ROOT / "exts" / "formula_tron.digital_twin"
if str(EXT_PY_ROOT) not in sys.path:
    sys.path.insert(0, str(EXT_PY_ROOT))

from formula_tron.digital_twin.replay_analyzer import ReplayAnalyzer, load_logged_run
from formula_tron.digital_twin.telemetry_protocol import SAFETY_OK, TelemetrySample
from formula_tron.digital_twin.urdf_usd_loader import (
    StagePoseMirror,
    build_stadium_track_on_stage,
    build_usd_stage_from_urdf,
)

# Matches gazebo-sim/f1tenth_ws/src/f1tenth_gazebo_sim/worlds/generate_track.py:
#   STRAIGHT_LENGTH = 10.0 m, INNER_RADIUS = 1.0 m, MID_RADIUS = 1.8 m -> inner lane center R = 1.4 m
STRAIGHT_LEN_M = 10.0
HALF_STRAIGHT_M = STRAIGHT_LEN_M / 2.0
LANE_RADIUS_M = 1.4
WHEELBASE_M = 0.324


def _stadium_pose_at_arclength(s_m: float) -> tuple[float, float, float, float]:
    """
    Sample (x, y, yaw_rad, curvature) at arc-length s along the rounded-rectangle oval.

    Segments (counter-clockwise):
      1. Bottom straight: (-5, -R) -> (+5, -R), length L = 10.0 m
      2. Right semicircle: center (+5, 0), angle -pi/2 -> +pi/2, length pi * R
      3. Top straight:    (+5, +R) -> (-5, +R), length L = 10.0 m
      4. Left semicircle: center (-5, 0), angle +pi/2 -> +3*pi/2, length pi * R
    """
    arc_len = math.pi * LANE_RADIUS_M
    total_len = 2.0 * STRAIGHT_LEN_M + 2.0 * arc_len
    s = s_m % total_len

    if s < STRAIGHT_LEN_M:
        return (-HALF_STRAIGHT_M + s, -LANE_RADIUS_M, 0.0, 0.0)

    s -= STRAIGHT_LEN_M
    if s < arc_len:
        ang = -math.pi / 2.0 + (s / LANE_RADIUS_M)
        x = HALF_STRAIGHT_M + LANE_RADIUS_M * math.cos(ang)
        y = LANE_RADIUS_M * math.sin(ang)
        return (x, y, ang + math.pi / 2.0, 1.0 / LANE_RADIUS_M)

    s -= arc_len
    if s < STRAIGHT_LEN_M:
        return (HALF_STRAIGHT_M - s, LANE_RADIUS_M, math.pi, 0.0)

    s -= STRAIGHT_LEN_M
    ang = math.pi / 2.0 + (s / LANE_RADIUS_M)
    x = -HALF_STRAIGHT_M + LANE_RADIUS_M * math.cos(ang)
    y = LANE_RADIUS_M * math.sin(ang)
    return (x, y, ang + math.pi / 2.0, 1.0 / LANE_RADIUS_M)


def _stadium_centerline(num_points: int = 160) -> list[tuple[float, float]]:
    total_len = 2.0 * STRAIGHT_LEN_M + 2.0 * math.pi * LANE_RADIUS_M
    pts: list[tuple[float, float]] = []
    for i in range(num_points):
        s = (total_len * i) / (num_points - 1)
        x, y, _yaw, _k = _stadium_pose_at_arclength(s)
        pts.append((round(x, 4), round(y, 4)))
    return pts


def write_sample_runs(sample_dir: Path) -> tuple[Path, Path]:
    sample_dir.mkdir(parents=True, exist_ok=True)
    planned = _stadium_centerline(160)
    total_len = 2.0 * STRAIGHT_LEN_M + 2.0 * math.pi * LANE_RADIUS_M

    # Start at s0 = 3.2 m on bottom straight so frames 14..18 fall inside the right semicircle turn
    s0 = 3.2
    nominal_frames = []
    stress_frames = []

    for i in range(60):
        t_s = round(i / 30.0, 4)
        s = s0 + (total_len * i) / 59.0
        px, py, yaw, kappa = _stadium_pose_at_arclength(s)
        nx = -math.sin(yaw)
        ny = math.cos(yaw)
        steer_nom = math.atan(WHEELBASE_M * kappa)
        phase = (2.0 * math.pi * i) / 59.0

        # Nominal run: ~12.6 ms avg latency, <= 0.038 m lateral error around stadium oval
        nom_offset = 0.028 * math.sin(3.0 * phase)
        nom_lat = 12.6 + 1.6 * math.sin(3.0 * phase)
        nominal_frames.append(
            {
                "frame_index": i,
                "timestamp_s": t_s,
                "x_m": round(px + nx * nom_offset, 4),
                "y_m": round(py + ny * nom_offset, 4),
                "yaw_rad": round(yaw, 4),
                "speed_mps": round(1.55 if kappa > 0.0 else 2.15, 3),
                "steering_rad": round(steer_nom, 4),
                "latency_ms": round(nom_lat, 2),
                "safety_state": "OK",
            }
        )

        # Stress run: right-turn apex excursion (frames 14..18 exceed 0.12 m & 33.3 ms budget)
        in_spike = 14 <= i <= 18
        stress_offset = -0.172 if in_spike else 0.040 * math.sin(2.0 * phase)
        stress_lat = 39.4 if in_spike else 14.1 + 1.8 * math.cos(2.0 * phase)
        stress_frames.append(
            {
                "frame_index": i,
                "timestamp_s": t_s,
                "x_m": round(px + nx * stress_offset, 4),
                "y_m": round(py + ny * stress_offset, 4),
                "yaw_rad": round(yaw, 4),
                "speed_mps": round(2.65 if in_spike else (1.75 if kappa > 0.0 else 2.35), 3),
                "steering_rad": round(steer_nom * (0.78 if in_spike else 1.0), 4),
                "latency_ms": round(stress_lat, 2),
                "safety_state": "OK",
            }
        )

    nom_path = sample_dir / "run_nominal_oval_01.json"
    nom_path.write_text(
        json.dumps(
            {
                "run_id": "run_nominal_oval_01",
                "control_mode": "MPC",
                "ci_run_id": "ci-2026-04-02-main-282",
                "metadata": {
                    "track": "oval_track_simple (10m straights, R=1.4m turns)",
                    "target_hz": 30,
                },
                "planned_path": planned,
                "frames": nominal_frames,
            },
            indent=2,
        ),
        encoding="utf-8",
    )

    stress_path = sample_dir / "run_hairpin_stress_02.json"
    stress_path.write_text(
        json.dumps(
            {
                "run_id": "run_hairpin_stress_02",
                "control_mode": "MPC",
                "ci_run_id": "ci-2026-03-28-stress-279",
                "metadata": {
                    "track": "oval_track_simple (10m straights, R=1.4m turns)",
                    "target_hz": 30,
                },
                "planned_path": planned,
                "frames": stress_frames,
            },
            indent=2,
        ),
        encoding="utf-8",
    )
    return nom_path, stress_path


def export_sample_usda(usda_path: Path, run_path: Path) -> None:
    repo_root = TWIN_ROOT.parent
    urdf_path = (
        repo_root
        / "gazebo-sim"
        / "f1tenth_ws"
        / "src"
        / "f1tenth_gazebo_sim"
        / "urdf"
        / "f1tenth_camera.urdf.xacro"
    )
    stage, spec, link_paths = build_usd_stage_from_urdf(
        urdf_path=urdf_path,
        usd_output_path=usda_path,
    )
    build_stadium_track_on_stage(stage)

    mirror = StagePoseMirror(
        stage=stage,
        link_prim_paths=link_paths,
        wheel_radius_m=float(spec.properties.get("wheel_radius", 0.05)),
    )
    run = load_logged_run(run_path)
    analyzer = ReplayAnalyzer()
    report = analyzer.sync_run_to_stage(run=run, stage=stage, pose_mirror=mirror, frame_index=0)

    # Also author time-sampled keyframes (0..59) so Omniverse Timeline & Blender Spacebar animate a full lap
    stage.SetStartTimeCode(0.0)
    stage.SetEndTimeCode(float(max(0, len(run.frames) - 1)))
    for idx, fr in enumerate(run.frames):
        cte = report.frame_statuses[idx].cross_track_error_m
        mirror.apply_sample(
            TelemetrySample(
                sequence=fr.frame_index,
                timestamp_ns=int(fr.timestamp_s * 1e9),
                x_m=fr.x_m,
                y_m=fr.y_m,
                yaw_rad=fr.yaw_rad,
                speed_mps=fr.speed_mps,
                steering_rad=fr.steering_rad,
                latency_ms=fr.latency_ms,
                lateral_error_m=cte,
                safety_flags=SAFETY_OK,
            ),
            time_code=float(idx),
            dt_override_s=0.24,
        )

    stage.GetRootLayer().Save()


if __name__ == "__main__":
    nom_file, _stress_file = write_sample_runs(TWIN_ROOT / "sample_runs")
    export_sample_usda(TWIN_ROOT / "artifacts" / "formula_tron_scene.usda", nom_file)
    print("Generated stadium-oval sample_runs/ and animated artifacts/formula_tron_scene.usda")
