"""Omniverse UI replay & CI inspection panel (omni.ui widget tree + headless controller)."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Optional

from pxr import Usd

from .ci_client import CiResultsClient, CiRunStatus
from .replay_analyzer import LoggedRun, ReplayAnalyzer, RunEvaluationReport, load_logged_run
from .telemetry_protocol import SAFETY_OK, TelemetrySample
from .urdf_usd_loader import StagePoseMirror

try:
    import omni.ui as ui  # type: ignore[import-not-found]

    OMNI_UI_AVAILABLE = True
except ImportError:
    ui = None
    OMNI_UI_AVAILABLE = False


@dataclass
class PanelViewState:
    run_id: str
    frame_index: int
    total_frames: int
    show_planned_path: bool
    show_driven_path: bool
    flag_banner: str
    flagged: bool
    ci_summary: str
    requirement_rows: list[dict[str, object]]
    live_telemetry_enabled: bool = True


class ReplayPanelController:
    """
    Headless view-model backing the Omniverse UI panel.

    Manages run loading, frame scrubbing, planned/driven path visibility on the OpenUSD stage,
    latency/tracking requirement flags, and 24-requirement pytest CI status lookup.
    """

    def __init__(
        self,
        stage: Usd.Stage,
        pose_mirror: StagePoseMirror,
        analyzer: Optional[ReplayAnalyzer] = None,
        ci_client: Optional[CiResultsClient] = None,
    ) -> None:
        self.stage = stage
        self.pose_mirror = pose_mirror
        self.analyzer = analyzer or ReplayAnalyzer()
        self.ci_client = ci_client

        self.current_run: Optional[LoggedRun] = None
        self.current_report: Optional[RunEvaluationReport] = None
        self.current_ci_status: Optional[CiRunStatus] = None
        self.frame_index: int = 0
        self.show_planned_path: bool = True
        self.show_driven_path: bool = True
        # Live telemetry and replay scrubbing both drive the same robot prim, so only one may at a time.
        self.live_telemetry_enabled: bool = True

    def set_live_telemetry_enabled(self, enabled: bool) -> PanelViewState:
        self.live_telemetry_enabled = enabled
        return self.view_state()

    def load_run_file(self, path: str | Path) -> PanelViewState:
        run = load_logged_run(path)
        return self.set_run(run)

    def set_run(self, run: LoggedRun) -> PanelViewState:
        self.current_run = run
        self.frame_index = 0
        self.current_report = self.analyzer.sync_run_to_stage(
            run=run,
            stage=self.stage,
            pose_mirror=self.pose_mirror,
            frame_index=0,
        )
        self._apply_curve_visibility()

        self.current_ci_status = None
        if self.ci_client is not None and run.ci_run_id:
            try:
                self.current_ci_status = self.ci_client.get_run_status(run.ci_run_id)
            except Exception:
                self.current_ci_status = None

        return self.view_state()

    def scrub_to_frame(self, frame_index: int) -> PanelViewState:
        if self.current_run is None or self.current_report is None:
            raise RuntimeError("No logged run loaded into ReplayPanelController")

        if not self.current_run.frames:
            return self.view_state()

        self.frame_index = max(0, min(len(self.current_run.frames) - 1, frame_index))
        fr = self.current_run.frames[self.frame_index]
        cte = self.current_report.frame_statuses[self.frame_index].cross_track_error_m
        self.pose_mirror.apply_sample(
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
            )
        )
        return self.view_state()

    def set_overlay_visibility(
        self, show_planned: Optional[bool] = None, show_driven: Optional[bool] = None
    ) -> PanelViewState:
        if show_planned is not None:
            self.show_planned_path = show_planned
        if show_driven is not None:
            self.show_driven_path = show_driven
        self._apply_curve_visibility()
        return self.view_state()

    def _apply_curve_visibility(self) -> None:
        from pxr import UsdGeom

        planned_prim = self.stage.GetPrimAtPath("/World/Paths/PlannedPath")
        if planned_prim.IsValid():
            UsdGeom.Imageable(planned_prim).GetVisibilityAttr().Set(
                UsdGeom.Tokens.inherited if self.show_planned_path else UsdGeom.Tokens.invisible
            )
        driven_prim = self.stage.GetPrimAtPath("/World/Paths/DrivenPath")
        if driven_prim.IsValid():
            UsdGeom.Imageable(driven_prim).GetVisibilityAttr().Set(
                UsdGeom.Tokens.inherited if self.show_driven_path else UsdGeom.Tokens.invisible
            )

    def view_state(self) -> PanelViewState:
        if self.current_run is None or self.current_report is None:
            return PanelViewState(
                run_id="none",
                frame_index=0,
                total_frames=0,
                show_planned_path=self.show_planned_path,
                show_driven_path=self.show_driven_path,
                flag_banner="No run loaded",
                flagged=False,
                ci_summary="CI: not queried",
                requirement_rows=[],
                live_telemetry_enabled=self.live_telemetry_enabled,
            )

        rep = self.current_report
        flagged = not rep.passed_all_runtime_requirements
        if not flagged:
            banner = (
                f"PASS | avg latency {rep.avg_latency_ms:.1f} ms (<= {self.analyzer.latency_budget_ms:.1f} ms), "
                f"max tracking error {rep.max_tracking_error_m:.3f} m (<= {self.analyzer.tracking_limit_m:.2f} m)"
            )
        else:
            reasons: list[str] = []
            if rep.missed_latency_requirement:
                reasons.append(
                    f"LATENCY VIOLATION ({len(rep.latency_violation_frames)} frames > "
                    f"{self.analyzer.latency_budget_ms:.1f} ms, max {rep.max_latency_ms:.1f} ms)"
                )
            if rep.missed_tracking_requirement:
                reasons.append(
                    f"TRACKING VIOLATION ({len(rep.tracking_violation_frames)} frames > "
                    f"{self.analyzer.tracking_limit_m:.2f} m, max {rep.max_tracking_error_m:.3f} m)"
                )
            if rep.safety_fault_frames:
                reasons.append(f"SAFETY FAULT ({len(rep.safety_fault_frames)} frames)")
            banner = "FLAGGED | " + " ; ".join(reasons)

        if self.current_ci_status is None:
            ci_summary = "CI: unavailable"
            rows: list[dict[str, object]] = []
        else:
            ci = self.current_ci_status
            ci_summary = (
                f"CI {ci.overall_status} ({ci.git_sha[:7]}) | "
                f"{ci.passed_tests}/{ci.total_tests} pytest passed | "
                f"{ci.passed_requirement_count}/{len(ci.requirements)} requirements passing"
            )
            rows = [
                {
                    "req_id": r.req_id,
                    "module": r.module,
                    "title": r.title,
                    "status": r.status,
                    "tests": f"{r.tests_passed}/{r.tests_total}",
                }
                for r in ci.requirements
            ]

        return PanelViewState(
            run_id=self.current_run.run_id,
            frame_index=self.frame_index,
            total_frames=rep.total_frames,
            show_planned_path=self.show_planned_path,
            show_driven_path=self.show_driven_path,
            flag_banner=banner,
            flagged=flagged,
            ci_summary=ci_summary,
            requirement_rows=rows,
            live_telemetry_enabled=self.live_telemetry_enabled,
        )


class OmniverseReplayPanel:
    """Dockable omni.ui Window inside NVIDIA Omniverse Kit wrapping ReplayPanelController."""

    def __init__(
        self,
        controller: ReplayPanelController,
        title: str = "Formula-Tron Digital Twin",
        sample_runs_dir: Optional[Path] = None,
    ) -> None:
        self.controller = controller
        self.title = title
        self.sample_runs_dir = sample_runs_dir or (
            Path(__file__).resolve().parents[4] / "sample_runs"
        )
        self._window = None
        self._mode_label = None
        self._banner_label = None
        self._ci_label = None
        self._slider = None
        self._req_container = None

        if OMNI_UI_AVAILABLE:
            self._build_omni_ui()

    def _build_omni_ui(self) -> None:
        self._window = ui.Window(self.title, width=480, height=620)
        with self._window.frame:
            with ui.VStack(spacing=6, height=0):
                ui.Label("Formula-Tron Telemetry Replay & CI Traceability", height=22)

                with ui.HStack(height=26, spacing=8):
                    self._mode_label = ui.Label("")
                    ui.Button(
                        "Resume Live",
                        width=110,
                        clicked_fn=lambda: self._on_resume_live(),
                    )

                with ui.HStack(height=26, spacing=8):
                    ui.Button(
                        "Load Nominal Run",
                        clicked_fn=lambda: self._on_load_sample("run_nominal_oval_01.json"),
                    )
                    ui.Button(
                        "Load Stress Run",
                        clicked_fn=lambda: self._on_load_sample("run_hairpin_stress_02.json"),
                    )

                self._banner_label = ui.Label("", word_wrap=True)
                self._ci_label = ui.Label("", word_wrap=True)

                with ui.HStack(height=26, spacing=8):
                    ui.Button(
                        "Toggle Planned Path",
                        clicked_fn=lambda: self._on_toggle_planned(),
                    )
                    ui.Button(
                        "Toggle Driven Path",
                        clicked_fn=lambda: self._on_toggle_driven(),
                    )

                with ui.HStack(height=26, spacing=8):
                    ui.Label("Frame:", width=55)
                    self._slider = ui.IntSlider(
                        min=0, max=max(1, self.controller.view_state().total_frames - 1)
                    )
                    self._slider.model.add_value_changed_fn(
                        lambda m: self._on_scrub(m.as_int)
                    )

                ui.Separator(height=6)
                ui.Label("24 System Requirements (pytest CI):", height=20)
                with ui.ScrollingFrame(height=340):
                    self._req_container = ui.VStack(spacing=3)

        self.refresh()

    def _on_load_sample(self, filename: str) -> None:
        candidate = self.sample_runs_dir / filename
        if candidate.exists():
            self.controller.set_live_telemetry_enabled(False)
            state = self.controller.load_run_file(candidate)
            if self._slider is not None:
                self._slider.max = max(1, state.total_frames - 1)
            self.refresh()

    def _on_toggle_planned(self) -> None:
        self.controller.set_overlay_visibility(
            show_planned=not self.controller.show_planned_path
        )
        self.refresh()

    def _on_toggle_driven(self) -> None:
        self.controller.set_overlay_visibility(
            show_driven=not self.controller.show_driven_path
        )
        self.refresh()

    def _on_scrub(self, idx: int) -> None:
        if self.controller.current_run is not None:
            self.controller.set_live_telemetry_enabled(False)
            self.controller.scrub_to_frame(idx)
            self.refresh()

    def _on_resume_live(self) -> None:
        self.controller.set_live_telemetry_enabled(True)
        self.refresh()

    def refresh(self) -> PanelViewState:
        state = self.controller.view_state()
        if OMNI_UI_AVAILABLE and self._banner_label is not None:
            self._mode_label.text = (
                "Mode: LIVE telemetry"
                if state.live_telemetry_enabled
                else "Mode: REPLAY (live telemetry paused)"
            )
            self._banner_label.text = state.flag_banner
            self._ci_label.text = state.ci_summary
            if self._req_container is not None:
                self._req_container.clear()
                with self._req_container:
                    for row in state.requirement_rows:
                        ui.Label(
                            f"[{row['status']}] {row['req_id']} ({row['tests']}) - {row['title']}"
                        )
        return state

    def destroy(self) -> None:
        if self._window is not None:
            self._window.destroy()
            self._window = None
