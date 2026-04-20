"""URDF/Xacro parser and OpenUSD stage builder + live pose/steering/wheel-spin mirror."""

from __future__ import annotations

import ast
import math
import operator
import re
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Optional

from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade

from .telemetry_protocol import TelemetrySample

DEFAULT_MAX_STEERING_RAD = 0.45  # Matches config.MAX_STEERING_ANGLE in car-stack
DEFAULT_WHEEL_RADIUS_M = 0.05

_XACRO_EXPR_RE = re.compile(r"\$\{([^}]+)\}")

_SAFE_BIN_OPS: dict[type[ast.operator], Any] = {
    ast.Add: operator.add,
    ast.Sub: operator.sub,
    ast.Mult: operator.mul,
    ast.Div: operator.truediv,
}
_SAFE_UNARY_OPS: dict[type[ast.unaryop], Any] = {
    ast.UAdd: operator.pos,
    ast.USub: operator.neg,
}


@dataclass
class UrdfVisualSpec:
    shape_type: str  # "box" | "cylinder" | "sphere"
    origin_xyz: tuple[float, float, float] = (0.0, 0.0, 0.0)
    origin_rpy: tuple[float, float, float] = (0.0, 0.0, 0.0)
    size_xyz: tuple[float, float, float] = (0.1, 0.1, 0.1)
    radius: float = 0.05
    length: float = 0.04
    material_name: Optional[str] = None


@dataclass
class UrdfLinkSpec:
    name: str
    visuals: list[UrdfVisualSpec] = field(default_factory=list)
    mass_kg: Optional[float] = None


@dataclass
class UrdfJointSpec:
    name: str
    joint_type: str
    parent: str
    child: str
    origin_xyz: tuple[float, float, float] = (0.0, 0.0, 0.0)
    origin_rpy: tuple[float, float, float] = (0.0, 0.0, 0.0)
    axis_xyz: tuple[float, float, float] = (0.0, 0.0, 1.0)


@dataclass
class UrdfRobotSpec:
    name: str
    properties: dict[str, float]
    materials: dict[str, tuple[float, float, float, float]]
    links: dict[str, UrdfLinkSpec]
    joints: list[UrdfJointSpec]
    root_link: str


def _eval_math_node(node: ast.AST, variables: dict[str, float]) -> float:
    if isinstance(node, ast.Expression):
        return _eval_math_node(node.body, variables)
    if isinstance(node, ast.Constant) and isinstance(node.value, (int, float)):
        return float(node.value)
    if isinstance(node, ast.Name):
        if node.id not in variables:
            raise ValueError(f"Unknown xacro property '{node.id}'")
        return float(variables[node.id])
    if isinstance(node, ast.BinOp) and type(node.op) in _SAFE_BIN_OPS:
        left = _eval_math_node(node.left, variables)
        right = _eval_math_node(node.right, variables)
        return float(_SAFE_BIN_OPS[type(node.op)](left, right))
    if isinstance(node, ast.UnaryOp) and type(node.op) in _SAFE_UNARY_OPS:
        return float(_SAFE_UNARY_OPS[type(node.op)](_eval_math_node(node.operand, variables)))
    raise ValueError(f"Unsupported xacro expression AST node: {type(node).__name__}")


def _resolve_xacro_text(raw: str, properties: dict[str, float]) -> str:
    def _sub(match: re.Match[str]) -> str:
        expr = match.group(1).strip()
        tree = ast.parse(expr, mode="eval")
        return str(_eval_math_node(tree, properties))

    return _XACRO_EXPR_RE.sub(_sub, raw)


def _parse_vec3(raw: Optional[str], properties: dict[str, float], default: tuple[float, float, float] = (0.0, 0.0, 0.0)) -> tuple[float, float, float]:
    if not raw:
        return default
    resolved = _resolve_xacro_text(raw, properties)
    parts = [float(tok) for tok in resolved.split()]
    if len(parts) != 3:
        raise ValueError(f"Expected 3 floats in '{raw}', got {parts}")
    return (parts[0], parts[1], parts[2])


def _parse_rgba(raw: Optional[str]) -> tuple[float, float, float, float]:
    if not raw:
        return (0.7, 0.7, 0.7, 1.0)
    parts = [float(tok) for tok in raw.split()]
    if len(parts) == 3:
        return (parts[0], parts[1], parts[2], 1.0)
    return (parts[0], parts[1], parts[2], parts[3])


def parse_urdf_xacro(urdf_path: str | Path) -> UrdfRobotSpec:
    """Parse a Formula-Tron URDF or .urdf.xacro file into a resolved UrdfRobotSpec."""
    path = Path(urdf_path)
    root = ET.fromstring(path.read_text(encoding="utf-8"))
    robot_name = root.attrib.get("name", "formula_tron")

    properties: dict[str, float] = {}
    for elem in root:
        if elem.tag.endswith("property"):
            prop_name = elem.attrib.get("name")
            prop_val = elem.attrib.get("value")
            if prop_name and prop_val is not None:
                properties[prop_name] = float(_resolve_xacro_text(prop_val, properties))

    materials: dict[str, tuple[float, float, float, float]] = {}
    links: dict[str, UrdfLinkSpec] = {}
    joints: list[UrdfJointSpec] = []

    for link_elem in root.findall("link"):
        link_name = link_elem.attrib["name"]
        visuals: list[UrdfVisualSpec] = []

        for vis_elem in link_elem.findall("visual"):
            origin_elem = vis_elem.find("origin")
            xyz = _parse_vec3(
                origin_elem.attrib.get("xyz") if origin_elem is not None else None, properties
            )
            rpy = _parse_vec3(
                origin_elem.attrib.get("rpy") if origin_elem is not None else None, properties
            )

            mat_name: Optional[str] = None
            mat_elem = vis_elem.find("material")
            if mat_elem is not None:
                mat_name = mat_elem.attrib.get("name")
                color_elem = mat_elem.find("color")
                if mat_name and color_elem is not None and "rgba" in color_elem.attrib:
                    materials[mat_name] = _parse_rgba(color_elem.attrib["rgba"])

            geom_elem = vis_elem.find("geometry")
            if geom_elem is None:
                continue

            box_elem = geom_elem.find("box")
            cyl_elem = geom_elem.find("cylinder")
            sph_elem = geom_elem.find("sphere")

            if box_elem is not None:
                size_xyz = _parse_vec3(box_elem.attrib.get("size"), properties, (0.1, 0.1, 0.1))
                visuals.append(
                    UrdfVisualSpec(
                        shape_type="box",
                        origin_xyz=xyz,
                        origin_rpy=rpy,
                        size_xyz=size_xyz,
                        material_name=mat_name,
                    )
                )
            elif cyl_elem is not None:
                radius = float(_resolve_xacro_text(cyl_elem.attrib["radius"], properties))
                length = float(_resolve_xacro_text(cyl_elem.attrib["length"], properties))
                visuals.append(
                    UrdfVisualSpec(
                        shape_type="cylinder",
                        origin_xyz=xyz,
                        origin_rpy=rpy,
                        radius=radius,
                        length=length,
                        material_name=mat_name,
                    )
                )
            elif sph_elem is not None:
                radius = float(_resolve_xacro_text(sph_elem.attrib["radius"], properties))
                visuals.append(
                    UrdfVisualSpec(
                        shape_type="sphere",
                        origin_xyz=xyz,
                        origin_rpy=rpy,
                        radius=radius,
                        material_name=mat_name,
                    )
                )

        mass_kg: Optional[float] = None
        inertial_elem = link_elem.find("inertial")
        if inertial_elem is not None:
            mass_elem = inertial_elem.find("mass")
            if mass_elem is not None and "value" in mass_elem.attrib:
                mass_kg = float(_resolve_xacro_text(mass_elem.attrib["value"], properties))

        links[link_name] = UrdfLinkSpec(name=link_name, visuals=visuals, mass_kg=mass_kg)

    child_links: set[str] = set()
    for joint_elem in root.findall("joint"):
        j_name = joint_elem.attrib["name"]
        j_type = joint_elem.attrib.get("type", "fixed")
        parent_link = joint_elem.find("parent").attrib["link"]  # type: ignore[union-attr]
        child_link = joint_elem.find("child").attrib["link"]  # type: ignore[union-attr]
        origin_elem = joint_elem.find("origin")
        xyz = _parse_vec3(
            origin_elem.attrib.get("xyz") if origin_elem is not None else None, properties
        )
        rpy = _parse_vec3(
            origin_elem.attrib.get("rpy") if origin_elem is not None else None, properties
        )
        axis_elem = joint_elem.find("axis")
        axis_xyz = _parse_vec3(
            axis_elem.attrib.get("xyz") if axis_elem is not None else None,
            properties,
            (0.0, 0.0, 1.0),
        )
        joints.append(
            UrdfJointSpec(
                name=j_name,
                joint_type=j_type,
                parent=parent_link,
                child=child_link,
                origin_xyz=xyz,
                origin_rpy=rpy,
                axis_xyz=axis_xyz,
            )
        )
        child_links.add(child_link)

    root_candidates = [lnk for lnk in links if lnk not in child_links]
    root_link = root_candidates[0] if root_candidates else next(iter(links))

    return UrdfRobotSpec(
        name=robot_name,
        properties=properties,
        materials=materials,
        links=links,
        joints=joints,
        root_link=root_link,
    )


def _sanitize_prim_name(name: str) -> str:
    cleaned = re.sub(r"[^A-Za-z0-9_]", "_", name)
    if cleaned and cleaned[0].isdigit():
        cleaned = f"_{cleaned}"
    return cleaned or "prim"


def _apply_xyz_rpy(xformable: UsdGeom.Xformable, xyz: tuple[float, float, float], rpy: tuple[float, float, float]) -> None:
    xformable.AddTranslateOp().Set(Gf.Vec3d(xyz[0], xyz[1], xyz[2]))
    if any(abs(angle) > 1e-9 for angle in rpy):
        xformable.AddRotateXYZOp().Set(
            Gf.Vec3f(math.degrees(rpy[0]), math.degrees(rpy[1]), math.degrees(rpy[2]))
        )


def build_usd_stage_from_urdf(
    urdf_path: str | Path,
    stage: Optional[Usd.Stage] = None,
    usd_output_path: Optional[str | Path] = None,
    robot_prim_path: str = "/World/FormulaTron",
) -> tuple[Usd.Stage, UrdfRobotSpec, dict[str, str]]:
    """
    Load the Formula-Tron URDF/Xacro model into an OpenUSD stage.

    Returns:
        (stage, robot_spec, link_to_prim_path_map)
    """
    spec = parse_urdf_xacro(urdf_path)

    if stage is None:
        if usd_output_path is not None:
            out_path = Path(usd_output_path)
            out_path.parent.mkdir(parents=True, exist_ok=True)
            stage = Usd.Stage.CreateNew(str(out_path))
        else:
            stage = Usd.Stage.CreateInMemory()

    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.SetTimeCodesPerSecond(30.0)

    world_xform = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world_xform.GetPrim())

    robot_xform = UsdGeom.Xform.Define(stage, robot_prim_path)
    robot_prim = robot_xform.GetPrim()
    robot_prim.CreateAttribute("formulaTron:robotName", Sdf.ValueTypeNames.String).Set(spec.name)
    robot_prim.CreateAttribute("formulaTron:wheelbaseM", Sdf.ValueTypeNames.Double).Set(
        float(spec.properties.get("wheelbase", 0.324))
    )

    # Create UsdPreviewSurface materials from URDF <material> definitions
    looks_path = f"{robot_prim_path}/Looks"
    UsdGeom.Scope.Define(stage, looks_path)
    usd_materials: dict[str, UsdShade.Material] = {}
    for mat_name, rgba in spec.materials.items():
        mat_prim_path = f"{looks_path}/{_sanitize_prim_name(mat_name)}"
        material = UsdShade.Material.Define(stage, mat_prim_path)
        shader = UsdShade.Shader.Define(stage, f"{mat_prim_path}/PreviewSurface")
        shader.CreateIdAttr("UsdPreviewSurface")
        shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(
            Gf.Vec3f(rgba[0], rgba[1], rgba[2])
        )
        shader.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(float(rgba[3]))
        shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.35)
        material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
        usd_materials[mat_name] = material

    children_by_parent: dict[str, list[UrdfJointSpec]] = {}
    for joint in spec.joints:
        children_by_parent.setdefault(joint.parent, []).append(joint)

    link_prim_paths: dict[str, str] = {}

    def _populate_link(link_name: str, prim_path: str, joint: Optional[UrdfJointSpec]) -> None:
        link_prim_paths[link_name] = prim_path
        link_xform = UsdGeom.Xform.Define(stage, prim_path)
        if joint is not None:
            _apply_xyz_rpy(link_xform, joint.origin_xyz, joint.origin_rpy)
            link_xform.GetPrim().CreateAttribute(
                "formulaTron:jointName", Sdf.ValueTypeNames.String
            ).Set(joint.name)
            link_xform.GetPrim().CreateAttribute(
                "formulaTron:jointType", Sdf.ValueTypeNames.String
            ).Set(joint.joint_type)

        link_spec = spec.links[link_name]
        if link_spec.mass_kg is not None:
            link_xform.GetPrim().CreateAttribute(
                "formulaTron:massKg", Sdf.ValueTypeNames.Double
            ).Set(link_spec.mass_kg)

        for idx, vis in enumerate(link_spec.visuals):
            vis_path = f"{prim_path}/visual_{idx}"
            if vis.shape_type == "box":
                cube = UsdGeom.Cube.Define(stage, vis_path)
                cube.CreateSizeAttr(1.0)
                _apply_xyz_rpy(cube, vis.origin_xyz, vis.origin_rpy)
                cube.AddScaleOp().Set(
                    Gf.Vec3f(vis.size_xyz[0], vis.size_xyz[1], vis.size_xyz[2])
                )
                gprim = cube
            elif vis.shape_type == "cylinder":
                cyl = UsdGeom.Cylinder.Define(stage, vis_path)
                cyl.CreateRadiusAttr(vis.radius)
                cyl.CreateHeightAttr(vis.length)
                cyl.CreateAxisAttr(UsdGeom.Tokens.z)
                _apply_xyz_rpy(cyl, vis.origin_xyz, vis.origin_rpy)
                gprim = cyl
            else:
                sph = UsdGeom.Sphere.Define(stage, vis_path)
                sph.CreateRadiusAttr(vis.radius)
                _apply_xyz_rpy(sph, vis.origin_xyz, vis.origin_rpy)
                gprim = sph

            if vis.material_name and vis.material_name in usd_materials:
                UsdShade.MaterialBindingAPI.Apply(gprim.GetPrim()).Bind(
                    usd_materials[vis.material_name]
                )

        for child_joint in children_by_parent.get(link_name, []):
            child_prim_path = f"{prim_path}/{_sanitize_prim_name(child_joint.child)}"
            _populate_link(child_joint.child, child_prim_path, child_joint)

    root_link_path = f"{robot_prim_path}/{_sanitize_prim_name(spec.root_link)}"
    _populate_link(spec.root_link, root_link_path, None)

    if usd_output_path is not None:
        stage.GetRootLayer().Save()

    return stage, spec, link_prim_paths


def build_stadium_track_on_stage(
    stage: Usd.Stage,
    straight_length_m: float = 10.0,
    inner_radius_m: float = 1.0,
    mid_radius_m: float = 1.8,
    outer_radius_m: float = 2.6,
    track_scope: str = "/World/Track",
) -> None:
    """
    Build Formula-Tron's rounded-rectangle ('stadium') track from generate_track.py in OpenUSD.

    Matches gazebo-sim/f1tenth_ws/src/f1tenth_gazebo_sim/worlds/generate_track.py:
      - Two 10.0 m straightaways connected by 180-deg semicircular turns at x = +/-5.0 m
      - Black asphalt surface + green tape boundaries at R = 1.0 m, 1.8 m, and 2.6 m
    """
    UsdGeom.Scope.Define(stage, track_scope)
    looks_scope = f"{track_scope}/Looks"
    UsdGeom.Scope.Define(stage, looks_scope)

    def _make_mat(name: str, rgb: tuple[float, float, float], rough: float = 0.8) -> UsdShade.Material:
        m_path = f"{looks_scope}/{name}"
        mat = UsdShade.Material.Define(stage, m_path)
        sh = UsdShade.Shader.Define(stage, f"{m_path}/PreviewSurface")
        sh.CreateIdAttr("UsdPreviewSurface")
        sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
        sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(rough)
        mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
        return mat

    asphalt_mat = _make_mat("asphalt", (0.11, 0.12, 0.14), rough=0.9)
    tape_mat = _make_mat("green_tape", (0.08, 0.88, 0.25), rough=0.4)

    half_l = straight_length_m / 2.0

    def _stadium_ring_xy(radius: float, arc_steps: int = 48) -> list[tuple[float, float]]:
        pts: list[tuple[float, float]] = []
        # Right semicircle (-pi/2 -> +pi/2) + Left semicircle (+pi/2 -> +3*pi/2) forms a closed stadium
        for k in range(arc_steps + 1):
            ang = -math.pi / 2.0 + (math.pi * k) / arc_steps
            pts.append((half_l + radius * math.cos(ang), radius * math.sin(ang)))
        for k in range(arc_steps + 1):
            ang = math.pi / 2.0 + (math.pi * k) / arc_steps
            pts.append((-half_l + radius * math.cos(ang), radius * math.sin(ang)))
        return pts

    # Single seamless stadium asphalt mesh (no overlapping slabs or faceted cylinder seams)
    outer_ring = _stadium_ring_xy(outer_radius_m + 0.15, arc_steps=48)
    asphalt_mesh = UsdGeom.Mesh.Define(stage, f"{track_scope}/AsphaltSurface")
    asphalt_pts = [Gf.Vec3f(0.0, 0.0, 0.0)] + [Gf.Vec3f(x, y, 0.0) for x, y in outer_ring]
    n_ring = len(outer_ring)
    counts: list[int] = []
    indices: list[int] = []
    for i in range(n_ring):
        counts.append(3)
        indices.extend([0, 1 + i, 1 + ((i + 1) % n_ring)])
    asphalt_mesh.CreatePointsAttr(asphalt_pts)
    asphalt_mesh.CreateFaceVertexCountsAttr(counts)
    asphalt_mesh.CreateFaceVertexIndicesAttr(indices)
    asphalt_mesh.CreateDoubleSidedAttr(True)
    UsdShade.MaterialBindingAPI.Apply(asphalt_mesh.GetPrim()).Bind(asphalt_mat)

    # 10 cm-wide green tape boundary ribbons (Inner = 1.0 m, Mid = 1.8 m, Outer = 2.6 m)
    half_tape_w = 0.05
    for label, radius in (
        ("InnerTape", inner_radius_m),
        ("MidTape", mid_radius_m),
        ("OuterTape", outer_radius_m),
    ):
        in_ring = _stadium_ring_xy(radius - half_tape_w, arc_steps=48)
        out_ring = _stadium_ring_xy(radius + half_tape_w, arc_steps=48)
        m = len(in_ring)
        ribbon_pts = [Gf.Vec3f(x, y, 0.002) for x, y in in_ring] + [
            Gf.Vec3f(x, y, 0.002) for x, y in out_ring
        ]
        r_counts: list[int] = []
        r_indices: list[int] = []
        for i in range(m):
            nxt = (i + 1) % m
            r_counts.append(4)
            r_indices.extend([i, m + i, m + nxt, nxt])
        tape_mesh = UsdGeom.Mesh.Define(stage, f"{track_scope}/{label}")
        tape_mesh.CreatePointsAttr(ribbon_pts)
        tape_mesh.CreateFaceVertexCountsAttr(r_counts)
        tape_mesh.CreateFaceVertexIndicesAttr(r_indices)
        tape_mesh.CreateDoubleSidedAttr(True)
        UsdShade.MaterialBindingAPI.Apply(tape_mesh.GetPrim()).Bind(tape_mat)


class StagePoseMirror:
    """Mirrors live vehicle pose, front-wheel steering, and wheel rotation onto an OpenUSD stage."""

    def __init__(
        self,
        stage: Usd.Stage,
        link_prim_paths: dict[str, str],
        robot_prim_path: str = "/World/FormulaTron",
        wheel_radius_m: float = DEFAULT_WHEEL_RADIUS_M,
        max_steering_rad: float = DEFAULT_MAX_STEERING_RAD,
    ) -> None:
        self.stage = stage
        self.link_prim_paths = link_prim_paths
        self.robot_prim_path = robot_prim_path
        self.wheel_radius_m = max(1e-4, wheel_radius_m)
        self.max_steering_rad = max_steering_rad
        self._wheel_spin_deg = 0.0
        self._last_timestamp_ns: Optional[int] = None

        robot_prim = stage.GetPrimAtPath(robot_prim_path)
        if not robot_prim.IsValid():
            raise ValueError(f"Robot prim '{robot_prim_path}' does not exist on USD stage")

        robot_xform = UsdGeom.Xformable(robot_prim)
        robot_xform.ClearXformOpOrder()
        self._translate_op = robot_xform.AddTranslateOp(opSuffix="livePose")
        self._rotate_op = robot_xform.AddRotateXYZOp(opSuffix="livePose")

        self._speed_attr = robot_prim.CreateAttribute(
            "formulaTron:speedMps", Sdf.ValueTypeNames.Float
        )
        self._steer_attr = robot_prim.CreateAttribute(
            "formulaTron:steeringRad", Sdf.ValueTypeNames.Float
        )
        self._latency_attr = robot_prim.CreateAttribute(
            "formulaTron:latencyMs", Sdf.ValueTypeNames.Float
        )
        self._cte_attr = robot_prim.CreateAttribute(
            "formulaTron:lateralErrorM", Sdf.ValueTypeNames.Float
        )
        self._flags_attr = robot_prim.CreateAttribute(
            "formulaTron:safetyFlags", Sdf.ValueTypeNames.Int
        )

        self._steer_ops: dict[str, UsdGeom.XformOp] = {}
        self._spin_ops: dict[str, UsdGeom.XformOp] = {}

        for wheel_name in ("front_left_wheel", "front_right_wheel"):
            if wheel_name in link_prim_paths:
                prim = stage.GetPrimAtPath(link_prim_paths[wheel_name])
                xf = UsdGeom.Xformable(prim)
                self._steer_ops[wheel_name] = xf.AddRotateZOp(opSuffix="steering")
                self._spin_ops[wheel_name] = xf.AddRotateYOp(opSuffix="wheelSpin")

        for wheel_name in ("rear_left_wheel", "rear_right_wheel"):
            if wheel_name in link_prim_paths:
                prim = stage.GetPrimAtPath(link_prim_paths[wheel_name])
                xf = UsdGeom.Xformable(prim)
                self._spin_ops[wheel_name] = xf.AddRotateYOp(opSuffix="wheelSpin")

    def apply_sample(
        self,
        sample: TelemetrySample,
        time_code: Optional[float] = None,
        dt_override_s: Optional[float] = None,
    ) -> None:
        """Apply one TelemetrySample to the robot's root pose, wheel steering, and wheel spin."""
        tc = Usd.TimeCode.Default() if time_code is None else Usd.TimeCode(time_code)

        if dt_override_s is not None:
            dt_s = max(0.0, dt_override_s)
        elif self._last_timestamp_ns is not None and sample.timestamp_ns > self._last_timestamp_ns:
            dt_s = min(1.0, (sample.timestamp_ns - self._last_timestamp_ns) * 1e-9)
        else:
            dt_s = 1.0 / 30.0
        self._last_timestamp_ns = sample.timestamp_ns

        clamped_steer = max(
            -self.max_steering_rad, min(self.max_steering_rad, float(sample.steering_rad))
        )
        yaw_deg = math.degrees(sample.yaw_rad)
        steer_deg = math.degrees(clamped_steer)
        angular_travel_rad = (sample.speed_mps * dt_s) / self.wheel_radius_m
        self._wheel_spin_deg = (self._wheel_spin_deg + math.degrees(angular_travel_rad)) % 360.0

        self._translate_op.Set(Gf.Vec3d(sample.x_m, sample.y_m, 0.0), tc)
        self._rotate_op.Set(Gf.Vec3f(0.0, 0.0, yaw_deg), tc)

        for steer_op in self._steer_ops.values():
            steer_op.Set(float(steer_deg), tc)
        for spin_op in self._spin_ops.values():
            spin_op.Set(float(self._wheel_spin_deg), tc)

        self._speed_attr.Set(float(sample.speed_mps), tc)
        self._steer_attr.Set(float(clamped_steer), tc)
        self._latency_attr.Set(float(sample.latency_ms), tc)
        self._cte_attr.Set(float(sample.lateral_error_m), tc)
        self._flags_attr.Set(int(sample.safety_flags), tc)
