"""Tests for replay requirement evaluation, USD path overlays, UI panel controller, and Kit extension."""

from __future__ import annotations

import json
import socket
import time
from pathlib import Path

import pytest
from pxr import UsdGeom

from formula_tron.digital_twin.ci_client import CiResultsClient
from formula_tron.digital_twin.extension import FormulaTronDigitalTwinExtension
from formula_tron.digital_twin.replay_analyzer import ReplayAnalyzer, load_logged_run
from formula_tron.digital_twin.telemetry_protocol import TelemetrySample, encode_binary_packet
from formula_tron.digital_twin.ui_panel import OmniverseReplayPanel, ReplayPanelController
from formula_tron.digital_twin.urdf_usd_loader import StagePoseMirror, build_usd_stage_from_urdf


def test_nominal_run_passes_and_overlays_green_driven_path(
    urdf_xacro_path: Path, sample_runs_dir: Path, ci_client: CiResultsClient
) -> None:
    stage, spec, link_paths = build_usd_stage_from_urdf(urdf_xacro_path)
    mirror = StagePoseMirror(stage, link_paths, wheel_radius_m=spec.properties["wheel_radius"])
    controller = ReplayPanelController(stage=stage, pose_mirror=mirror, ci_client=ci_client)
    panel = OmniverseReplayPanel(controller)

    state = controller.load_run_file(sample_runs_dir / "run_nominal_oval_01.json")
    panel.refresh()

    assert not state.flagged
    assert state.flag_banner.startswith("PASS |")
    assert "282/282 pytest passed" in state.ci_summary
    assert "24/24 requirements passing" in state.ci_summary
    assert len(state.requirement_rows) == 24

    planned_prim = stage.GetPrimAtPath("/World/Paths/PlannedPath")
    driven_prim = stage.GetPrimAtPath("/World/Paths/DrivenPath")
    assert planned_prim.IsValid()
    assert driven_prim.IsValid()

    colors = UsdGeom.PrimvarsAPI(driven_prim).GetPrimvar("displayColor").Get()
    assert len(colors) == 60
    # Every vertex in the nominal run should be colored green
    assert all(c[1] > c[0] for c in colors)


def test_stress_run_flags_latency_and_tracking_violations_and_colors_red(
    urdf_xacro_path: Path, sample_runs_dir: Path, ci_client: CiResultsClient
) -> None:
    stage, spec, link_paths = build_usd_stage_from_urdf(urdf_xacro_path)
    mirror = StagePoseMirror(stage, link_paths, wheel_radius_m=spec.properties["wheel_radius"])
    controller = ReplayPanelController(stage=stage, pose_mirror=mirror, ci_client=ci_client)

    state = controller.load_run_file(sample_runs_dir / "run_hairpin_stress_02.json")
    assert state.flagged
    assert "LATENCY VIOLATION" in state.flag_banner
    assert "TRACKING VIOLATION" in state.flag_banner
    assert controller.current_report is not None
    assert controller.current_report.violated_requirement_ids == ["REQ-07", "REQ-11"]
    assert controller.current_report.latency_violation_frames == [14, 15, 16, 17, 18]
    assert controller.current_report.tracking_violation_frames == [14, 15, 16, 17, 18]
    assert "22/24 requirements passing" in state.ci_summary

    driven_prim = stage.GetPrimAtPath("/World/Paths/DrivenPath")
    colors = UsdGeom.PrimvarsAPI(driven_prim).GetPrimvar("displayColor").Get()
    assert colors[15][0] > 0.9  # Red on violating apex frame
    assert colors[2][1] > 0.8   # Green on nominal straight frame

    # Scrubbing updates the robot pose on the stage, and visibility toggle hides PlannedPath
    scrubbed = controller.scrub_to_frame(16)
    assert scrubbed.frame_index == 16
    robot_prim = stage.GetPrimAtPath("/World/FormulaTron")
    assert robot_prim.GetAttribute("formulaTron:latencyMs").Get() == pytest.approx(39.4, abs=1e-2)

    controller.set_overlay_visibility(show_planned=False, show_driven=True)
    planned_vis = UsdGeom.Imageable(stage.GetPrimAtPath("/World/Paths/PlannedPath")).GetVisibilityAttr().Get()
    assert planned_vis == UsdGeom.Tokens.invisible


def test_car_stack_telemetry_logger_json_and_csv_import(tmp_path: Path) -> None:
    car_stack_json = tmp_path / "telemetry.json"
    car_stack_json.write_text(
        json.dumps(
            {
                "session": {"name": "jetson_session_01", "total_frames": 3},
                "records": [
                    {
                        "timestamp": 100.0,
                        "control_mode": "VISION",
                        "speed_actual": 1.5,
                        "steering_cmd": 0.05,
                        "processing_time_ms": 12.1,
                        "safety_state": "OK",
                        "mode_data": {"track_error_px": 18.0},
                    },
                    {
                        "timestamp": 100.033,
                        "control_mode": "VISION",
                        "speed_actual": 1.5,
                        "steering_cmd": 0.06,
                        "processing_time_ms": 12.8,
                        "safety_state": "OK",
                        "mode_data": {"track_error_px": 20.0},
                    },
                ],
            }
        ),
        encoding="utf-8",
    )
    run = load_logged_run(car_stack_json)
    report = ReplayAnalyzer().evaluate_run(run)
    assert run.run_id == "jetson_session_01"
    assert report.passed_all_runtime_requirements

    csv_file = tmp_path / "telemetry.csv"
    csv_file.write_text(
        "timestamp,frame_number,control_mode,speed_cmd,steering_cmd,speed_actual,"
        "safety_state,processing_time_ms,mode_data\n"
        '1.000,1,MPC,1.8,0.1,1.8,OK,36.5,"{""contouring_error"": 0.16}"\n',
        encoding="utf-8",
    )
    csv_run = load_logged_run(csv_file)
    csv_report = ReplayAnalyzer().evaluate_run(csv_run)
    assert csv_report.missed_latency_requirement
    assert csv_report.missed_tracking_requirement


def test_extension_startup_live_udp_mirror_and_shutdown(
    urdf_xacro_path: Path, ci_client: CiResultsClient
) -> None:
    ext = FormulaTronDigitalTwinExtension(
        urdf_path=urdf_xacro_path,
        udp_host="127.0.0.1",
        udp_port=0,
        ci_client=ci_client,
    )
    ext.on_startup(start_udp=True)
    try:
        assert ext.stage is not None
        assert ext.receiver is not None
        port = ext.receiver.bound_port

        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            pkt = encode_binary_packet(
                TelemetrySample(7, 700_000_000, 2.75, 1.15, 0.25, 1.95, -0.14, 12.6, 0.02)
            )
            sock.sendto(pkt, ("127.0.0.1", port))
            deadline = time.time() + 1.5
            while ext.receiver.latest_sample is None and time.time() < deadline:
                time.sleep(0.02)
        finally:
            sock.close()

        robot_prim = ext.stage.GetPrimAtPath("/World/FormulaTron")
        pos = robot_prim.GetAttribute("xformOp:translate:livePose").Get()
        assert pos[0] == pytest.approx(2.75, abs=1e-4)
        assert pos[1] == pytest.approx(1.15, abs=1e-4)
    finally:
        ext.on_shutdown()


def test_replay_mode_pauses_live_telemetry_until_resumed(
    urdf_xacro_path: Path, ci_client: CiResultsClient
) -> None:
    ext = FormulaTronDigitalTwinExtension(urdf_path=urdf_xacro_path, ci_client=ci_client)
    ext.on_startup(start_udp=False)
    try:
        assert ext.panel_controller is not None

        def live_pose():
            prim = ext.stage.GetPrimAtPath("/World/FormulaTron")
            return prim.GetAttribute("xformOp:translate:livePose").Get()

        before = live_pose()

        ext.panel_controller.set_live_telemetry_enabled(False)
        ext._on_live_telemetry(TelemetrySample(1, 1_000_000, 2.0, -1.0, 0.0, 1.0, 0.0, 10.0))
        assert live_pose() == before

        state = ext.panel_controller.set_live_telemetry_enabled(True)
        assert state.live_telemetry_enabled
        ext._on_live_telemetry(TelemetrySample(2, 2_000_000, 2.0, -1.0, 0.0, 1.0, 0.0, 10.0))
        pos = live_pose()
        assert pos[0] == pytest.approx(2.0, abs=1e-4)
        assert pos[1] == pytest.approx(-1.0, abs=1e-4)
    finally:
        ext.on_shutdown()
