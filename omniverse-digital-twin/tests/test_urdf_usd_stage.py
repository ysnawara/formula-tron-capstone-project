"""Tests for loading Formula-Tron's URDF/Xacro into OpenUSD and mirroring live vehicle state."""

from __future__ import annotations

import math
from pathlib import Path

import pytest
from pxr import Gf, Usd, UsdGeom, UsdShade

from formula_tron.digital_twin.telemetry_protocol import TelemetrySample
from formula_tron.digital_twin.urdf_usd_loader import (
    DEFAULT_MAX_STEERING_RAD,
    StagePoseMirror,
    build_usd_stage_from_urdf,
    parse_urdf_xacro,
)


def test_parse_formula_tron_urdf_xacro_resolves_properties_and_links(
    urdf_xacro_path: Path,
) -> None:
    spec = parse_urdf_xacro(urdf_xacro_path)
    assert spec.name == "f1tenth"
    assert spec.root_link == "base_footprint"
    assert spec.properties["wheelbase"] == pytest.approx(0.324)
    assert spec.properties["track_width"] == pytest.approx(0.22)
    assert spec.properties["wheel_radius"] == pytest.approx(0.05)

    expected_links = {
        "base_footprint",
        "base_link",
        "rear_left_wheel",
        "rear_right_wheel",
        "front_left_wheel",
        "front_right_wheel",
        "camera_pole",
        "camera_link",
    }
    assert expected_links.issubset(spec.links.keys())
    assert len(spec.links["base_link"].visuals) == 14
    assert spec.links["base_link"].mass_kg == pytest.approx(3.5)
    assert "orange" in spec.materials


def test_build_openusd_stage_hierarchy_and_usda_export(
    urdf_xacro_path: Path, tmp_path: Path
) -> None:
    out_usda = tmp_path / "car.usda"
    stage, _spec, link_paths = build_usd_stage_from_urdf(
        urdf_path=urdf_xacro_path, usd_output_path=out_usda
    )
    assert out_usda.exists()
    assert UsdGeom.GetStageUpAxis(stage) == UsdGeom.Tokens.z
    assert UsdGeom.GetStageMetersPerUnit(stage) == pytest.approx(1.0)

    for link_name, prim_path in link_paths.items():
        prim = stage.GetPrimAtPath(prim_path)
        assert prim.IsValid(), f"Missing USD prim for link {link_name} at {prim_path}"

    chassis_vis = stage.GetPrimAtPath(f"{link_paths['base_link']}/visual_0")
    assert chassis_vis.IsValid()
    bound_mat, _ = UsdShade.MaterialBindingAPI(chassis_vis).ComputeBoundMaterial()
    assert bound_mat.GetPrim().GetName() == "orange"

    reopened = Usd.Stage.Open(str(out_usda))
    assert reopened.GetPrimAtPath("/World/FormulaTron").IsValid()


def test_stage_pose_mirror_updates_pose_clamps_steering_and_spins_wheels(
    urdf_xacro_path: Path,
) -> None:
    stage, spec, link_paths = build_usd_stage_from_urdf(urdf_path=urdf_xacro_path)
    mirror = StagePoseMirror(
        stage=stage,
        link_prim_paths=link_paths,
        wheel_radius_m=spec.properties["wheel_radius"],
    )

    # Steering 0.80 rad exceeds MAX_STEERING_ANGLE (0.45 rad) -> must clamp
    sample = TelemetrySample(
        sequence=10,
        timestamp_ns=1_000_000_000,
        x_m=4.2,
        y_m=-1.75,
        yaw_rad=math.pi / 4.0,
        speed_mps=2.0,
        steering_rad=0.80,
        latency_ms=12.6,
        lateral_error_m=0.03,
    )
    mirror.apply_sample(sample, dt_override_s=0.05)

    robot_prim = stage.GetPrimAtPath("/World/FormulaTron")
    assert robot_prim.GetAttribute("formulaTron:speedMps").Get() == pytest.approx(2.0)
    assert robot_prim.GetAttribute("formulaTron:steeringRad").Get() == pytest.approx(
        DEFAULT_MAX_STEERING_RAD
    )
    assert robot_prim.GetAttribute("xformOp:translate:livePose").Get() == Gf.Vec3d(
        4.2, -1.75, 0.0
    )
    rot = robot_prim.GetAttribute("xformOp:rotateXYZ:livePose").Get()
    assert rot[2] == pytest.approx(45.0, abs=1e-3)

    fl_prim = stage.GetPrimAtPath(link_paths["front_left_wheel"])
    assert fl_prim.GetAttribute("xformOp:rotateZ:steering").Get() == pytest.approx(
        math.degrees(DEFAULT_MAX_STEERING_RAD), abs=1e-3
    )
    expected_spin_deg = math.degrees((2.0 * 0.05) / 0.05)
    assert fl_prim.GetAttribute("xformOp:rotateY:wheelSpin").Get() == pytest.approx(
        expected_spin_deg, abs=1e-3
    )
