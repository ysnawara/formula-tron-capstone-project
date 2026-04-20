"""Logged test run loader, planned-vs-driven path overlay on OpenUSD, and requirement flagging."""

from __future__ import annotations

import csv
import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional

from pxr import Gf, Sdf, Usd, UsdGeom

from .telemetry_protocol import SAFETY_OK, TelemetrySample
from .urdf_usd_loader import StagePoseMirror

LATENCY_BUDGET_MS = 33.3  # 30 Hz camera-to-actuator budget (REQ-07)
TRACKING_ERROR_LIMIT_M = 0.12  # Centerline lateral tracking threshold (REQ-11)
DEFAULT_WHEELBASE_M = 0.324


@dataclass(frozen=True)
class LoggedFrame:
    frame_index: int
    timestamp_s: float
    x_m: float
    y_m: float
    yaw_rad: float
    speed_mps: float
    steering_rad: float
    latency_ms: float
    safety_state: str = "OK"
    lateral_error_m: Optional[float] = None


@dataclass
class LoggedRun:
    run_id: str
    control_mode: str
    planned_path_xy: list[tuple[float, float]]
    frames: list[LoggedFrame]
    ci_run_id: Optional[str] = None
    metadata: dict[str, object] = field(default_factory=dict)


@dataclass(frozen=True)
class FrameRequirementStatus:
    frame_index: int
    timestamp_s: float
    latency_ms: float
    cross_track_error_m: float
    missed_latency: bool
    missed_tracking: bool
    safety_fault: bool

    @property
    def passed(self) -> bool:
        return not (self.missed_latency or self.missed_tracking or self.safety_fault)


@dataclass
class RunEvaluationReport:
    run_id: str
    total_frames: int
    avg_latency_ms: float
    max_latency_ms: float
    rms_tracking_error_m: float
    max_tracking_error_m: float
    latency_violation_frames: list[int]
    tracking_violation_frames: list[int]
    safety_fault_frames: list[int]
    frame_statuses: list[FrameRequirementStatus]

    @property
    def missed_latency_requirement(self) -> bool:
        return len(self.latency_violation_frames) > 0

    @property
    def missed_tracking_requirement(self) -> bool:
        return len(self.tracking_violation_frames) > 0

    @property
    def passed_all_runtime_requirements(self) -> bool:
        return (
            not self.missed_latency_requirement
            and not self.missed_tracking_requirement
            and len(self.safety_fault_frames) == 0
        )

    @property
    def violated_requirement_ids(self) -> list[str]:
        violated: list[str] = []
        if self.missed_latency_requirement:
            violated.append("REQ-07")
        if self.missed_tracking_requirement:
            violated.append("REQ-11")
        if self.safety_fault_frames:
            violated.append("REQ-15")
        return violated


def _point_to_segment_distance_m(
    px: float, py: float, ax: float, ay: float, bx: float, by: float
) -> float:
    vx = bx - ax
    vy = by - ay
    wx = px - ax
    wy = py - ay
    seg_len_sq = vx * vx + vy * vy
    if seg_len_sq <= 1e-12:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, (wx * vx + wy * vy) / seg_len_sq))
    proj_x = ax + t * vx
    proj_y = ay + t * vy
    return math.hypot(px - proj_x, py - proj_y)


def compute_cross_track_error_m(
    point_xy: tuple[float, float], planned_path_xy: list[tuple[float, float]]
) -> float:
    """Minimum Euclidean distance in meters from a vehicle pose to the planned path polyline."""
    if not planned_path_xy:
        return 0.0
    px, py = point_xy
    if len(planned_path_xy) == 1:
        return math.hypot(px - planned_path_xy[0][0], py - planned_path_xy[0][1])
    best = float("inf")
    for idx in range(len(planned_path_xy) - 1):
        ax, ay = planned_path_xy[idx]
        bx, by = planned_path_xy[idx + 1]
        dist = _point_to_segment_distance_m(px, py, ax, ay, bx, by)
        if dist < best:
            best = dist
    return best


def load_logged_run(path: str | Path) -> LoggedRun:
    """
    Load either a digital-twin JSON run log or a car-stack TelemetryLogger JSON/CSV file.

    When loading a raw car-stack TelemetryLogger session that lacks world (x, y) pose,
    dead-reckoned poses are reconstructed using Formula-Tron's kinematic bicycle model.
    """
    file_path = Path(path)
    if file_path.suffix.lower() == ".csv":
        return _load_car_stack_csv(file_path)

    payload = json.loads(file_path.read_text(encoding="utf-8"))

    # Native digital-twin run format
    if "frames" in payload and "planned_path" in payload:
        planned = [(float(pt[0]), float(pt[1])) for pt in payload["planned_path"]]
        frames = [
            LoggedFrame(
                frame_index=int(fr.get("frame_index", i)),
                timestamp_s=float(fr["timestamp_s"]),
                x_m=float(fr["x_m"]),
                y_m=float(fr["y_m"]),
                yaw_rad=float(fr["yaw_rad"]),
                speed_mps=float(fr["speed_mps"]),
                steering_rad=float(fr["steering_rad"]),
                latency_ms=float(fr["latency_ms"]),
                safety_state=str(fr.get("safety_state", "OK")),
                lateral_error_m=(
                    float(fr["lateral_error_m"]) if "lateral_error_m" in fr else None
                ),
            )
            for i, fr in enumerate(payload["frames"])
        ]
        return LoggedRun(
            run_id=str(payload.get("run_id", file_path.stem)),
            control_mode=str(payload.get("control_mode", "MPC")),
            planned_path_xy=planned,
            frames=frames,
            ci_run_id=payload.get("ci_run_id"),
            metadata=dict(payload.get("metadata", {})),
        )

    # car-stack TelemetryLogger telemetry.json format
    if "records" in payload:
        return _reconstruct_from_telemetry_records(
            run_id=str(payload.get("session", {}).get("name", file_path.stem)),
            records=payload["records"],
        )

    raise ValueError(f"Unrecognized logged run JSON schema in {file_path}")


def _reconstruct_from_telemetry_records(
    run_id: str, records: list[dict[str, object]]
) -> LoggedRun:
    x_m, y_m, yaw_rad = 0.0, 0.0, 0.0
    frames: list[LoggedFrame] = []
    planned: list[tuple[float, float]] = []
    prev_t: Optional[float] = None
    control_mode = "VISION"

    for i, rec in enumerate(records):
        ts = float(rec.get("timestamp", i / 30.0))
        dt = (1.0 / 30.0) if prev_t is None else max(1e-3, min(0.2, ts - prev_t))
        prev_t = ts
        speed = float(rec.get("speed_actual") or rec.get("speed_cmd", 0.0))
        steer = float(rec.get("steering_cmd", 0.0))
        latency_ms = float(rec.get("processing_time_ms", 0.0))
        safety_state = str(rec.get("safety_state", "OK"))
        control_mode = str(rec.get("control_mode", control_mode))

        mode_data = rec.get("mode_data") or {}
        if isinstance(mode_data, str):
            try:
                mode_data = json.loads(mode_data)
            except ValueError:
                mode_data = {}

        # Convert pixel track error to meters using config.py (0.85 m / 450 px) when available
        cte_m: Optional[float] = None
        if isinstance(mode_data, dict):
            if "contouring_error" in mode_data:
                cte_m = abs(float(mode_data["contouring_error"]))
            elif "track_error_px" in mode_data:
                cte_m = abs(float(mode_data["track_error_px"])) * (0.85 / 450.0)

        planned.append((x_m, y_m))
        lateral_offset = cte_m if cte_m is not None else 0.0
        driven_x = x_m - lateral_offset * math.sin(yaw_rad)
        driven_y = y_m + lateral_offset * math.cos(yaw_rad)

        frames.append(
            LoggedFrame(
                frame_index=i,
                timestamp_s=ts,
                x_m=driven_x,
                y_m=driven_y,
                yaw_rad=yaw_rad,
                speed_mps=speed,
                steering_rad=steer,
                latency_ms=latency_ms,
                safety_state=safety_state,
                lateral_error_m=cte_m,
            )
        )

        x_m += speed * math.cos(yaw_rad) * dt
        y_m += speed * math.sin(yaw_rad) * dt
        yaw_rad += (speed / DEFAULT_WHEELBASE_M) * math.tan(steer) * dt

    return LoggedRun(
        run_id=run_id,
        control_mode=control_mode,
        planned_path_xy=planned,
        frames=frames,
    )


def _load_car_stack_csv(csv_path: Path) -> LoggedRun:
    with csv_path.open("r", encoding="utf-8", newline="") as handle:
        reader = csv.DictReader(handle)
        records = list(reader)
    return _reconstruct_from_telemetry_records(csv_path.stem, records)


def update_path_overlays_on_stage(
    stage: Usd.Stage,
    planned_path_xy: list[tuple[float, float]],
    driven_path_xy: list[tuple[float, float]],
    frame_violations: Optional[list[bool]] = None,
    z_offset_m: float = 0.012,
    paths_scope: str = "/World/Paths",
) -> tuple[UsdGeom.BasisCurves, UsdGeom.BasisCurves]:
    """Overlay the planned path and driven path onto the OpenUSD stage as BasisCurves."""
    UsdGeom.Scope.Define(stage, paths_scope)

    planned_curves = UsdGeom.BasisCurves.Define(stage, f"{paths_scope}/PlannedPath")
    planned_curves.CreateTypeAttr(UsdGeom.Tokens.linear)
    planned_pts = [Gf.Vec3f(x, y, z_offset_m) for x, y in planned_path_xy]
    planned_curves.CreatePointsAttr(planned_pts)
    planned_curves.CreateCurveVertexCountsAttr([len(planned_pts)] if planned_pts else [])
    planned_curves.CreateWidthsAttr([0.025] * len(planned_pts))
    planned_curves.CreateDisplayColorAttr([Gf.Vec3f(0.15, 0.75, 1.0)])

    driven_curves = UsdGeom.BasisCurves.Define(stage, f"{paths_scope}/DrivenPath")
    driven_curves.CreateTypeAttr(UsdGeom.Tokens.linear)
    driven_pts = [Gf.Vec3f(x, y, z_offset_m + 0.004) for x, y in driven_path_xy]
    driven_curves.CreatePointsAttr(driven_pts)
    driven_curves.CreateCurveVertexCountsAttr([len(driven_pts)] if driven_pts else [])
    driven_curves.CreateWidthsAttr([0.03] * len(driven_pts))

    if frame_violations and len(frame_violations) == len(driven_pts):
        colors = [
            Gf.Vec3f(0.95, 0.20, 0.20) if bad else Gf.Vec3f(0.15, 0.90, 0.35)
            for bad in frame_violations
        ]
        color_primvar = UsdGeom.PrimvarsAPI(driven_curves).CreatePrimvar(
            "displayColor", Sdf.ValueTypeNames.Color3fArray, UsdGeom.Tokens.vertex
        )
        color_primvar.Set(colors)
    else:
        driven_curves.CreateDisplayColorAttr([Gf.Vec3f(0.15, 0.90, 0.35)])

    return planned_curves, driven_curves


class ReplayAnalyzer:
    """Evaluates logged runs against latency/tracking requirements and drives OpenUSD replay."""

    def __init__(
        self,
        latency_budget_ms: float = LATENCY_BUDGET_MS,
        tracking_limit_m: float = TRACKING_ERROR_LIMIT_M,
    ) -> None:
        self.latency_budget_ms = latency_budget_ms
        self.tracking_limit_m = tracking_limit_m

    def evaluate_run(self, run: LoggedRun) -> RunEvaluationReport:
        statuses: list[FrameRequirementStatus] = []
        latency_bad: list[int] = []
        tracking_bad: list[int] = []
        safety_bad: list[int] = []

        latencies: list[float] = []
        ctes: list[float] = []

        for fr in run.frames:
            cte = (
                fr.lateral_error_m
                if fr.lateral_error_m is not None
                else compute_cross_track_error_m((fr.x_m, fr.y_m), run.planned_path_xy)
            )
            miss_lat = fr.latency_ms > self.latency_budget_ms
            miss_trk = cte > self.tracking_limit_m
            fault = fr.safety_state.upper() not in ("OK", "NOMINAL")

            if miss_lat:
                latency_bad.append(fr.frame_index)
            if miss_trk:
                tracking_bad.append(fr.frame_index)
            if fault:
                safety_bad.append(fr.frame_index)

            latencies.append(fr.latency_ms)
            ctes.append(cte)
            statuses.append(
                FrameRequirementStatus(
                    frame_index=fr.frame_index,
                    timestamp_s=fr.timestamp_s,
                    latency_ms=fr.latency_ms,
                    cross_track_error_m=cte,
                    missed_latency=miss_lat,
                    missed_tracking=miss_trk,
                    safety_fault=fault,
                )
            )

        n = len(run.frames)
        avg_lat = sum(latencies) / n if n else 0.0
        max_lat = max(latencies) if n else 0.0
        rms_cte = math.sqrt(sum(e * e for e in ctes) / n) if n else 0.0
        max_cte = max(ctes) if n else 0.0

        return RunEvaluationReport(
            run_id=run.run_id,
            total_frames=n,
            avg_latency_ms=avg_lat,
            max_latency_ms=max_lat,
            rms_tracking_error_m=rms_cte,
            max_tracking_error_m=max_cte,
            latency_violation_frames=latency_bad,
            tracking_violation_frames=tracking_bad,
            safety_fault_frames=safety_bad,
            frame_statuses=statuses,
        )

    def sync_run_to_stage(
        self,
        run: LoggedRun,
        stage: Usd.Stage,
        pose_mirror: StagePoseMirror,
        frame_index: int = 0,
    ) -> RunEvaluationReport:
        """Draw planned/driven path overlays on the USD stage and scrub the car to frame_index."""
        report = self.evaluate_run(run)
        driven_xy = [(fr.x_m, fr.y_m) for fr in run.frames]
        violations = [not st.passed for st in report.frame_statuses]
        update_path_overlays_on_stage(
            stage=stage,
            planned_path_xy=run.planned_path_xy,
            driven_path_xy=driven_xy,
            frame_violations=violations,
        )

        if run.frames:
            clamped_idx = max(0, min(len(run.frames) - 1, frame_index))
            fr = run.frames[clamped_idx]
            cte = report.frame_statuses[clamped_idx].cross_track_error_m
            sample = TelemetrySample(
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
            )
            pose_mirror.apply_sample(sample)

        return report
