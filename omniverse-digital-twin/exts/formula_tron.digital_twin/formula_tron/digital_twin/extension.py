"""Omniverse Kit IExt entrypoint for the Formula-Tron Digital Twin."""

from __future__ import annotations

from pathlib import Path
from typing import Optional

from pxr import Gf, Usd, UsdGeom, UsdLux

from .ci_client import CiResultsClient
from .replay_analyzer import ReplayAnalyzer
from .telemetry_protocol import TelemetrySample, UdpTelemetryReceiver
from .ui_panel import OmniverseReplayPanel, ReplayPanelController
from .urdf_usd_loader import (
    StagePoseMirror,
    build_stadium_track_on_stage,
    build_usd_stage_from_urdf,
)

try:
    import carb.eventdispatcher  # type: ignore[import-not-found]
    import carb.settings  # type: ignore[import-not-found]
    import omni.ext  # type: ignore[import-not-found]
    import omni.kit.app  # type: ignore[import-not-found]
    import omni.usd  # type: ignore[import-not-found]

    _BaseExt = omni.ext.IExt
    OMNI_KIT_RUNTIME = True
except ImportError:
    _BaseExt = object
    omni = None
    OMNI_KIT_RUNTIME = False

EXT_SETTINGS_PREFIX = "/exts/formula_tron.digital_twin"


def _ext_setting(name: str, fallback):
    """Read a value from this extension's `extension.toml` settings when running inside Kit."""
    if OMNI_KIT_RUNTIME:
        value = carb.settings.get_settings().get(f"{EXT_SETTINGS_PREFIX}/{name}")
        if value is not None:
            return value
    return fallback


def default_urdf_path() -> Path:
    """Locate Formula-Tron's f1tenth_camera.urdf.xacro inside the repository."""
    repo_root = Path(__file__).resolve().parents[5]
    return (
        repo_root
        / "gazebo-sim"
        / "f1tenth_ws"
        / "src"
        / "f1tenth_gazebo_sim"
        / "urdf"
        / "f1tenth_camera.urdf.xacro"
    )


class FormulaTronDigitalTwinExtension(_BaseExt):  # type: ignore[misc]
    """
    Omniverse Kit extension lifecycle manager.

    On startup:
      1. Acquires the active omni.usd Stage (or creates an in-memory OpenUSD stage standalone).
      2. Loads the Formula-Tron F1TENTH URDF model onto `/World/FormulaTron`.
      3. Starts the UDP telemetry receiver fed by the C++ ROS 2 streamer node.
      4. Connects to the CI Results REST API and opens the Omniverse Replay & CI UI panel.
    """

    def __init__(
        self,
        urdf_path: Optional[str | Path] = None,
        udp_host: Optional[str] = None,
        udp_port: Optional[int] = None,
        ci_api_base_url: Optional[str] = None,
        ci_client: Optional[CiResultsClient] = None,
    ) -> None:
        super().__init__()
        if udp_host is None:
            udp_host = str(_ext_setting("udp_host", "127.0.0.1"))
        if udp_port is None:
            udp_port = int(_ext_setting("udp_port", 9870))
        if ci_api_base_url is None:
            ci_api_base_url = str(_ext_setting("ci_api_base_url", "http://127.0.0.1:8088"))
        self.urdf_path = Path(urdf_path) if urdf_path is not None else default_urdf_path()
        self.udp_host = udp_host
        self.udp_port = udp_port
        self.ci_api_base_url = ci_api_base_url

        self.stage: Optional[Usd.Stage] = None
        self.pose_mirror: Optional[StagePoseMirror] = None
        self.receiver: Optional[UdpTelemetryReceiver] = None
        self.ci_client: CiResultsClient = ci_client or CiResultsClient(base_url=ci_api_base_url)
        self.panel_controller: Optional[ReplayPanelController] = None
        self.panel: Optional[OmniverseReplayPanel] = None
        self._app_ready_observer = None
        self._update_observer = None
        self._last_applied_sample: Optional[TelemetrySample] = None

    def on_startup(self, ext_id: str = "formula_tron.digital_twin", start_udp: bool = True) -> None:
        # Touching USD before every schema extension has registered freezes the schema
        # registry without them, so inside Kit the stage is built once the app is ready.
        if OMNI_KIT_RUNTIME and not omni.kit.app.get_app().is_app_ready():
            self._app_ready_observer = carb.eventdispatcher.get_eventdispatcher().observe_event(
                observer_name="formula_tron.digital_twin startup",
                event_name=omni.kit.app.GLOBAL_EVENT_APP_READY,
                on_event=lambda _event: self._start(start_udp),
            )
            return
        self._start(start_udp)

    def _start(self, start_udp: bool) -> None:
        self._app_ready_observer = None
        active_stage: Optional[Usd.Stage] = None
        if OMNI_KIT_RUNTIME:
            ctx = omni.usd.get_context()
            active_stage = ctx.get_stage()
            if active_stage is None:
                ctx.new_stage()
                active_stage = ctx.get_stage()

        stage, spec, link_paths = build_usd_stage_from_urdf(
            urdf_path=self.urdf_path,
            stage=active_stage,
        )
        build_stadium_track_on_stage(stage)
        if OMNI_KIT_RUNTIME:
            self._ensure_scene_lighting(stage)
        self.stage = stage
        self.pose_mirror = StagePoseMirror(
            stage=stage,
            link_prim_paths=link_paths,
            wheel_radius_m=float(spec.properties.get("wheel_radius", 0.05)),
        )

        self.panel_controller = ReplayPanelController(
            stage=stage,
            pose_mirror=self.pose_mirror,
            analyzer=ReplayAnalyzer(),
            ci_client=self.ci_client,
        )
        default_sample = (
            Path(__file__).resolve().parents[4] / "sample_runs" / "run_hairpin_stress_02.json"
        )
        if OMNI_KIT_RUNTIME and default_sample.exists():
            self.panel_controller.load_run_file(default_sample)
        self.panel = OmniverseReplayPanel(self.panel_controller)
        if OMNI_KIT_RUNTIME:
            self._frame_viewport_on_track()

        if start_udp:
            # Kit renders from the main thread, so there the stage is only written from the
            # update loop rather than from the UDP receiver thread.
            self.receiver = UdpTelemetryReceiver(
                host=self.udp_host,
                port=self.udp_port,
                on_sample=None if OMNI_KIT_RUNTIME else self._on_live_telemetry,
            )
            self.receiver.start()
            if OMNI_KIT_RUNTIME:
                self._update_observer = carb.eventdispatcher.get_eventdispatcher().observe_event(
                    observer_name="formula_tron.digital_twin live telemetry",
                    event_name=omni.kit.app.GLOBAL_EVENT_UPDATE,
                    on_event=self._apply_latest_telemetry,
                )

    @staticmethod
    def _ensure_scene_lighting(stage: Usd.Stage) -> None:
        if any(prim.HasAPI(UsdLux.LightAPI) for prim in stage.Traverse()):
            return
        dome = UsdLux.DomeLight.Define(stage, "/World/Lights/DomeLight")
        dome.CreateIntensityAttr(1000.0)
        sun = UsdLux.DistantLight.Define(stage, "/World/Lights/SunLight")
        sun.CreateIntensityAttr(3000.0)
        sun.CreateAngleAttr(1.0)
        UsdGeom.Xformable(sun.GetPrim()).AddRotateXYZOp().Set(Gf.Vec3f(35.0, 0.0, 30.0))

    def _frame_viewport_on_track(self) -> None:
        try:
            from omni.kit.viewport.utility import frame_viewport_prims  # type: ignore[import-not-found]
        except ImportError:
            return
        frame_viewport_prims(prims=["/World/Track", "/World/FormulaTron"])

    def _apply_latest_telemetry(self, _event: object = None) -> None:
        sample = self.receiver.latest_sample if self.receiver is not None else None
        if sample is None or sample is self._last_applied_sample:
            return
        self._last_applied_sample = sample
        self._on_live_telemetry(sample)

    def _on_live_telemetry(self, sample: TelemetrySample) -> None:
        if self.panel_controller is not None and not self.panel_controller.live_telemetry_enabled:
            return
        if self.pose_mirror is not None:
            self.pose_mirror.apply_sample(sample)

    def on_shutdown(self) -> None:
        self._app_ready_observer = None
        self._update_observer = None
        if self.receiver is not None:
            self.receiver.stop()
            self.receiver = None
        if self.panel is not None:
            self.panel.destroy()
            self.panel = None
