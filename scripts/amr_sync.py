#!/usr/bin/env python3
"""Deep in-process verification of AMR sim2real datums and artifact parity.

Owns the canonical part manifest, cross-checks sim2real datums across
cad/src/params.py, urdf/amr_base.urdf.xacro, urdf/amr_base.urdf, and both ROS 2
controller YAML adapters (ADR 0002), and verifies URDF/STL parity, SolidCraft
STEP + .sc parameter sync (ADR 0003), .3mf mesh parity, printability freshness,
and ADR/test-README link integrity.
"""
from __future__ import annotations

import hashlib
import importlib.util
import json
import re
import struct
import sys
import xml.etree.ElementTree as ET
import zipfile
from dataclasses import dataclass, field
from pathlib import Path
from typing import Iterable, Literal

import yaml

REPO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_SC_DIR = Path("/home/ubuntu/ws/3dprint/amr_v31")
DEFAULT_SC_STEP_DIR = DEFAULT_SC_DIR / "step"
DATUM_TOLERANCE_M = 1e-4  # 0.1 mm
SC_PARAM_TOLERANCE_MM = 1e-3

PartRole = Literal["active_production", "optional_mount", "obsolete_legacy"]


@dataclass(frozen=True)
class PartSpec:
    name: str
    role: PartRole
    solidcraft_native: bool = False
    printable: bool = True


PART_MANIFEST: tuple[PartSpec, ...] = (
    PartSpec("exo_lower_tub", role="active_production", solidcraft_native=True),
    PartSpec("exo_upper_deck", role="active_production", solidcraft_native=True),
    PartSpec("exo_lidar_crown", role="active_production", solidcraft_native=True),
    PartSpec("camera_v2_mount", role="active_production", solidcraft_native=True),
    PartSpec("realsense_d435i_mount", role="optional_mount", solidcraft_native=False),
    PartSpec("exo_rear_spacer_35mm", role="obsolete_legacy", solidcraft_native=False),
)

SOLIDCRAFT_ASSEMBLY_EXPORTS: tuple[str, ...] = ("full_amr_assembly",)
STOCK_URDF_MESHES: tuple[str, ...] = ("stock_metal_base_no1",)

# Curated sim2real-critical SolidCraft document.json parameters -> params.py attr
SOLIDCRAFT_PARAM_MAP: dict[str, tuple[tuple[str, str], ...]] = {
    "exo_lower_tub": (("floor_t", "EXO_FLOOR_T"), ("pillar_h", "EXO_LOWER_PILLAR_H")),
    "exo_upper_deck": (("floor_t", "EXO_FLOOR_T"), ("pillar_h", "EXO_UPPER_PILLAR_H")),
    "exo_lidar_crown": (("crown_t", "EXO_CROWN_T"), ("lidar_cx", "LIDAR_CX")),
    "camera_v2_mount": (("wall_x0", "PICAM_MOUNT_X_WALL"), ("gusset_z_top", "PICAM_GUSSET_Z_TOP")),
}

THREEMF_PATH_REL = Path("cad/3mf/amr_production_a1mini_r31_35mm.3mf")
THREEMF_OBJECT_MAP: dict[str, str] = {
    "01_Lower_Tub": "exo_lower_tub",
    "02_Upper_Deck": "exo_upper_deck",
    "03_LiDAR_Crown": "exo_lidar_crown",
    "04_PiCam_V2_Mount": "camera_v2_mount",
}

ADR_LINK_RE = re.compile(r"docs/adr/[0-9]{4}-[a-z0-9-]+\.md")
TEST_README_SCRIPT_RE = re.compile(r"^##\s+`([a-zA-Z0-9_]+\.py)`", re.MULTILINE)
ADR_SCAN_FILES = ("README.md", "learning/RESOURCES.md")
ADR_SCAN_DIRS = ("docs", "lessons", "reference")


def printable_parts(include_legacy: bool = False) -> list[str]:
    """Return printable part names from the canonical manifest."""
    allowed_roles = {"active_production", "optional_mount"}
    if include_legacy:
        allowed_roles.add("obsolete_legacy")
    return [p.name for p in PART_MANIFEST if p.printable and p.role in allowed_roles]


def solidcraft_sync_parts() -> list[str]:
    """Return part/assembly stems synced from SolidCraft STEP exports."""
    native_parts = [p.name for p in PART_MANIFEST if p.solidcraft_native]
    return native_parts + list(SOLIDCRAFT_ASSEMBLY_EXPORTS)


def md5_file(path: Path) -> str:
    """Compute hex MD5 digest of a file."""
    h = hashlib.md5()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def _parse_xyz(raw: str) -> tuple[float, float, float]:
    parts = [float(v) for v in raw.strip().split()]
    if len(parts) != 3:
        raise ValueError(f"Expected 3 xyz floats, got {raw!r}")
    return parts[0], parts[1], parts[2]


def _load_params_module(params_path: Path) -> object:
    spec = importlib.util.spec_from_file_location("amr_params_checked", params_path)
    if spec is None or spec.loader is None:
        raise ImportError(f"Could not load params module from {params_path}")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _extract_xacro_properties(root: ET.Element) -> dict[str, str]:
    props: dict[str, str] = {}
    for elem in root.iter():
        if elem.tag.endswith("property"):
            name = elem.attrib.get("name")
            value = elem.attrib.get("value")
            if name is not None and value is not None:
                props[name] = value
    return props


def _extract_joint_xyz(root: ET.Element, joint_name: str) -> tuple[float, float, float] | None:
    for joint in root.findall(".//joint"):
        if joint.attrib.get("name") == joint_name:
            origin = joint.find("origin")
            if origin is not None and "xyz" in origin.attrib:
                return _parse_xyz(origin.attrib["xyz"])
    return None


def _extract_camera_branch_xyz(xacro_root: ET.Element, branch_tag: str) -> tuple[float, float, float] | None:
    for joint in xacro_root.findall(".//joint"):
        if joint.attrib.get("name") == "camera_joint":
            for child in joint:
                if child.tag.endswith(branch_tag):
                    origin = child.find("origin")
                    if origin is not None and "xyz" in origin.attrib:
                        return _parse_xyz(origin.attrib["xyz"])
    return None


def _extract_base_link_mesh_origins(urdf_root: ET.Element) -> dict[str, tuple[float, float, float]]:
    origins: dict[str, tuple[float, float, float]] = {}
    for link in urdf_root.findall("./link"):
        if link.attrib.get("name") != "base_link":
            continue
        for visual in link.findall("visual"):
            mesh = visual.find("./geometry/mesh")
            origin = visual.find("origin")
            if mesh is not None and origin is not None and "xyz" in origin.attrib:
                filename = mesh.attrib.get("filename", "")
                stem = Path(filename).stem
                origins[stem] = _parse_xyz(origin.attrib["xyz"])
    return origins


def verify_urdf_stl_parity(repo_root: Path) -> list[str]:
    """Fail-closed check that required URDF STLs exist and match cad/stl/*.stl."""
    errors: list[str] = []
    urdf_meshes = repo_root / "urdf" / "meshes"
    cad_stl_dir = repo_root / "cad" / "stl"
    if not urdf_meshes.is_dir():
        return [f"Missing directory: {urdf_meshes}"]

    expected_stems = [
        *(p.name for p in PART_MANIFEST if p.role != "obsolete_legacy"),
        *STOCK_URDF_MESHES,
    ]
    for stem in expected_stems:
        urdf_stl = urdf_meshes / f"{stem}.stl"
        cad_stl = cad_stl_dir / f"{stem}.stl"
        if not urdf_stl.is_file():
            errors.append(f"Missing required URDF mesh: urdf/meshes/{stem}.stl")
            continue
        if not cad_stl.is_file():
            errors.append(f"Missing required CAD STL: cad/stl/{stem}.stl")
            continue
        h_urdf = md5_file(urdf_stl)
        h_cad = md5_file(cad_stl)
        if h_urdf != h_cad:
            errors.append(
                f"urdf/meshes/{stem}.stl ({h_urdf}) differs from cad/stl/{stem}.stl ({h_cad})"
            )
    return errors


def verify_3mf_parity(repo_root: Path) -> list[str]:
    """Verify production .3mf embeds the same triangle counts as cad/stl/*.stl."""
    threemf = repo_root / THREEMF_PATH_REL
    if not threemf.is_file():
        return [f"Missing production 3MF: {THREEMF_PATH_REL}"]
    errors: list[str] = []
    try:
        with zipfile.ZipFile(threemf, "r") as z:
            model_root = ET.fromstring(z.read("3D/3dmodel.model"))
            cfg_root = ET.fromstring(z.read("Metadata/model_settings.config"))
    except (zipfile.BadZipFile, KeyError, ET.ParseError) as exc:
        return [f"Invalid 3MF archive {THREEMF_PATH_REL}: {exc}"]

    name_by_id: dict[str, str] = {}
    for obj_cfg in cfg_root.findall("./object"):
        oid = obj_cfg.attrib.get("id")
        name = None
        for meta in obj_cfg.findall("./metadata"):
            if meta.attrib.get("key") == "name":
                name = meta.attrib.get("value")
                break
        if oid and name:
            name_by_id[oid] = name

    tris_by_name: dict[str, int] = {}
    for obj in model_root.findall(".//{*}object"):
        oid = obj.attrib.get("id", "")
        obj_name = name_by_id.get(oid, oid)
        tris_by_name[obj_name] = len(obj.findall(".//{*}triangle"))

    for obj_name, stl_stem in THREEMF_OBJECT_MAP.items():
        stl_path = repo_root / "cad" / "stl" / f"{stl_stem}.stl"
        if not stl_path.is_file():
            errors.append(f"Missing STL for 3MF check: cad/stl/{stl_stem}.stl")
            continue
        data = stl_path.read_bytes()
        if len(data) < 84:
            errors.append(f"Invalid STL (<84 bytes): cad/stl/{stl_stem}.stl")
            continue
        stl_tris = struct.unpack_from("<I", data, 80)[0]
        mf_tris = tris_by_name.get(obj_name)
        if mf_tris != stl_tris:
            errors.append(
                f"{THREEMF_PATH_REL} object {obj_name} has {mf_tris} tris, "
                f"expected {stl_tris} from cad/stl/{stl_stem}.stl (run python3 cad/src/build_production_plates.py)"
            )
    return errors


def verify_adr_links(repo_root: Path) -> list[str]:
    """Verify all docs/adr/NNNN-*.md references in docs/HTML resolve to files."""
    errors: list[str] = []
    referenced: set[str] = set()
    files_to_scan: list[Path] = []
    for rel in ADR_SCAN_FILES:
        p = repo_root / rel
        if p.is_file():
            files_to_scan.append(p)
    for rel_dir in ADR_SCAN_DIRS:
        d = repo_root / rel_dir
        if d.is_dir():
            files_to_scan.extend(p for p in d.rglob("*") if p.is_file())

    for path in files_to_scan:
        try:
            text = path.read_text(encoding="utf-8", errors="ignore")
        except OSError:
            continue
        referenced.update(ADR_LINK_RE.findall(text))

    for adr_rel in sorted(referenced):
        if not (repo_root / adr_rel).is_file():
            errors.append(f"broken ADR reference: {adr_rel}")
    return errors


def verify_test_readme_refs(repo_root: Path) -> list[str]:
    """Verify script headings in cad/tests/README.md resolve to existing files."""
    readme = repo_root / "cad" / "tests" / "README.md"
    if not readme.is_file():
        return []
    text = readme.read_text(encoding="utf-8", errors="ignore")
    errors: list[str] = []
    for name in TEST_README_SCRIPT_RE.findall(text):
        if not (repo_root / "cad" / "tests" / name).is_file():
            errors.append(f"cad/tests/README.md references missing script: cad/tests/{name}")
    return errors


def verify_solidcraft_step_sync(
    repo_root: Path, sc_step_dir: Path | None = DEFAULT_SC_STEP_DIR
) -> list[str]:
    """Fail-closed check for repo STEPs, and SolidCraft STEP parity when sc_step_dir exists."""
    sc_available = sc_step_dir is not None and sc_step_dir.is_dir()
    errors: list[str] = []
    for part in solidcraft_sync_parts():
        repo_step = repo_root / "cad" / "step" / f"{part}.step"
        if not repo_step.is_file():
            errors.append(f"Missing repo STEP for SolidCraft part: cad/step/{part}.step")
            continue
        if sc_available:
            assert sc_step_dir is not None
            sc_step = sc_step_dir / f"{part}.step"
            if not sc_step.is_file():
                errors.append(f"Missing SolidCraft STEP export: {sc_step}")
                continue
            h_sc = md5_file(sc_step)
            h_repo = md5_file(repo_step)
            if h_sc != h_repo:
                errors.append(
                    f"cad/step/{part}.step ({h_repo}) differs from SolidCraft export {sc_step} ({h_sc})"
                )
    return errors


def _parse_sc_param_mm(expr: str) -> float:
    cleaned = expr.strip()
    if cleaned.endswith("mm"):
        cleaned = cleaned[:-2].strip()
    return float(cleaned)


def verify_solidcraft_params(
    repo_root: Path,
    sc_dir: Path | None = DEFAULT_SC_DIR,
    tolerance_mm: float = SC_PARAM_TOLERANCE_MM,
) -> list[str]:
    """Verify curated SolidCraft .sc document.json parameters match cad/src/params.py."""
    if sc_dir is None or not sc_dir.is_dir():
        return []
    params_path = repo_root / "cad" / "src" / "params.py"
    if not params_path.is_file():
        return [f"Missing params file: {params_path}"]
    params = _load_params_module(params_path)
    errors: list[str] = []

    for part_name, mappings in SOLIDCRAFT_PARAM_MAP.items():
        sc_file = sc_dir / f"{part_name}.sc"
        if not sc_file.is_file():
            continue
        try:
            with zipfile.ZipFile(sc_file, "r") as z:
                doc = json.loads(z.read("document.json"))
        except (zipfile.BadZipFile, KeyError, json.JSONDecodeError) as exc:
            errors.append(f"Invalid SolidCraft archive {sc_file}: {exc}")
            continue
        sc_params = {
            item["name"]: item.get("expr", item.get("val", item.get("value")))
            for item in doc.get("params", [])
            if isinstance(item, dict) and "name" in item
        }
        for sc_key, py_attr in mappings:
            if sc_key not in sc_params:
                errors.append(f"{sc_file.name} missing parameter {sc_key!r}")
                continue
            try:
                sc_val = _parse_sc_param_mm(str(sc_params[sc_key]))
            except ValueError:
                errors.append(f"{sc_file.name} non-numeric parameter {sc_key}={sc_params[sc_key]!r}")
                continue
            py_val = float(getattr(params, py_attr))
            if abs(sc_val - py_val) > tolerance_mm:
                errors.append(
                    f"SolidCraft drift in {sc_file.name} {sc_key}: {sc_val:.3f} mm vs params.{py_attr}={py_val:.3f} mm"
                )
    return errors


def verify_printability_freshness(
    repo_root: Path,
    evidence_txt: Path | None = None,
    evidence_json: Path | None = None,
    parts: Iterable[str] | None = None,
) -> list[str]:
    """Verify printable STEPs match recorded MD5s in evidence JSON (falling back to mtime)."""
    check_parts = list(parts) if parts is not None else printable_parts(include_legacy=True)
    ev_json = evidence_json or (repo_root / "docs" / "evidence" / "mcp_printability_r31.json")
    errors: list[str] = []

    if ev_json.is_file():
        try:
            data = json.loads(ev_json.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError) as exc:
            return [f"Invalid printability evidence JSON {ev_json}: {exc}"]
        recorded_md5 = data.get("step_md5")
        if isinstance(recorded_md5, dict):
            ev_rel = ev_json.relative_to(repo_root) if ev_json.is_relative_to(repo_root) else ev_json
            for part in check_parts:
                step_file = repo_root / "cad" / "step" / f"{part}.step"
                if not step_file.is_file():
                    continue
                expected = recorded_md5.get(part)
                if not expected:
                    errors.append(
                        f"cad/step/{part}.step missing from step_md5 in {ev_rel}; "
                        f"refresh printability evidence from SolidCraft"
                    )
                    continue
                actual = md5_file(step_file)
                if actual != expected:
                    errors.append(
                        f"cad/step/{part}.step MD5 ({actual}) differs from {ev_rel} ({expected}); "
                        f"refresh printability evidence from SolidCraft"
                    )
            return errors

    ev_path = evidence_txt or (repo_root / "docs" / "evidence" / "mcp_printability_r31.txt")
    if not ev_path.is_file():
        return []
    ev_mtime = ev_path.stat().st_mtime
    for part in check_parts:
        step_file = repo_root / "cad" / "step" / f"{part}.step"
        if step_file.is_file() and step_file.stat().st_mtime > ev_mtime:
            errors.append(
                f"cad/step/{part}.step is newer than {ev_path.relative_to(repo_root)}; "
                f"refresh printability evidence from SolidCraft"
            )
    return errors


def _verify_controller_yaml(
    yaml_path: Path,
    params: object,
    key_map: dict[str, str],
    steering_names_key: str,
    traction_names_key: str,
    tolerance_m: float,
) -> list[str]:
    if not yaml_path.is_file():
        return [f"Missing controller config: {yaml_path}"]
    data = yaml.safe_load(yaml_path.read_text(encoding="utf-8")) or {}
    ctrl = (data.get("ackermann_steering_controller") or {}).get("ros__parameters") or {}
    errors: list[str] = []

    expected_values = {
        "wheelbase": float(getattr(params, "WHEELBASE")) / 1000.0,
        "kingpin_track": float(getattr(params, "KINGPIN_TRACK")) / 1000.0,
        "rear_track": float(getattr(params, "REAR_TRACK")) / 1000.0,
        "wheel_radius": float(getattr(params, "WHEEL_D")) / 2000.0,
    }
    for semantic_key, yaml_key in key_map.items():
        if yaml_key not in ctrl:
            errors.append(f"{yaml_path.name} missing key {yaml_key!r}")
            continue
        actual = float(ctrl[yaml_key])
        expected = expected_values[semantic_key]
        if abs(actual - expected) > tolerance_m:
            errors.append(
                f"sim2real drift in {yaml_path.name} {yaml_key}: got {actual:.5f} m, expected {expected:.5f} m"
            )

    expected_steer = ["front_right_steering_joint", "front_left_steering_joint"]
    expected_traction = ["rear_right_wheel_joint", "rear_left_wheel_joint"]
    if ctrl.get(steering_names_key) != expected_steer:
        errors.append(
            f"{yaml_path.name} {steering_names_key} must be {expected_steer}, got {ctrl.get(steering_names_key)}"
        )
    if ctrl.get(traction_names_key) != expected_traction:
        errors.append(
            f"{yaml_path.name} {traction_names_key} must be {expected_traction}, got {ctrl.get(traction_names_key)}"
        )
    if ctrl.get("base_frame_id") != "base_footprint":
        errors.append(f"{yaml_path.name} base_frame_id must be 'base_footprint', got {ctrl.get('base_frame_id')!r}")
    return errors


def verify_sim2real_datums(
    repo_root: Path,
    tolerance_m: float = DATUM_TOLERANCE_M,
) -> list[str]:
    """Cross-check sim2real datums across params.py, .xacro, .urdf, and ROS 2 controller YAMLs."""
    params_path = repo_root / "cad" / "src" / "params.py"
    xacro_path = repo_root / "urdf" / "amr_base.urdf.xacro"
    urdf_path = repo_root / "urdf" / "amr_base.urdf"

    for required in (params_path, xacro_path, urdf_path):
        if not required.is_file():
            return [f"Missing sim2real source file: {required}"]

    params = _load_params_module(params_path)
    xacro_root = ET.parse(xacro_path).getroot()
    urdf_root = ET.parse(urdf_path).getroot()

    errors: list[str] = []
    props = _extract_xacro_properties(xacro_root)

    expected_props = {
        "wheel_radius": float(getattr(params, "WHEEL_D")) / 2000.0,
        "wheel_width": float(getattr(params, "WHEEL_W")) / 1000.0,
        "wheelbase": float(getattr(params, "WHEELBASE")) / 1000.0,
        "rear_track": float(getattr(params, "REAR_TRACK")) / 1000.0,
        "front_kingpin_track": float(getattr(params, "KINGPIN_TRACK")) / 1000.0,
        "front_wheel_offset": (float(getattr(params, "FRONT_TRACK")) - float(getattr(params, "KINGPIN_TRACK"))) / 2000.0,
        "ground_clearance": float(getattr(params, "GROUND_CLEARANCE")) / 1000.0,
    }
    for prop_name, expected_val in expected_props.items():
        if prop_name not in props:
            errors.append(f"xacro missing property {prop_name!r}")
            continue
        actual_val = float(props[prop_name])
        if abs(actual_val - expected_val) > tolerance_m:
            errors.append(
                f"sim2real drift in xacro {prop_name}: got {actual_val:.5f} m, "
                f"expected {expected_val:.5f} m from params.py"
            )

    wheel_r_mm = float(getattr(params, "WHEEL_D")) / 2.0
    exo_lower_bot = float(getattr(params, "EXO_LOWER_Z_BOT"))
    exo_lower_top = float(getattr(params, "EXO_LOWER_Z_TOP"))
    exo_upper_bot = float(getattr(params, "EXO_UPPER_Z_BOT"))
    exo_upper_top = float(getattr(params, "EXO_UPPER_Z_TOP"))
    exo_crown_bot = float(getattr(params, "EXO_CROWN_Z_BOT"))
    exo_crown_top = float(getattr(params, "EXO_CROWN_Z_TOP"))
    lidar_scan_z = float(getattr(params, "LIDAR_SCAN_Z"))
    imu_x_mm, imu_y_mm = getattr(params, "IMU_CENTER")
    imu_standoff_h = float(getattr(params, "IMU_STANDOFF_H"))
    lidar_cx_mm = float(getattr(params, "LIDAR_CX"))

    joint_checks: dict[str, tuple[tuple[int, float], ...]] = {
        "deck1_mount_joint": ((2, (exo_lower_top - wheel_r_mm) / 1000.0),),
        "imu_joint": (
            (0, float(imu_x_mm) / 1000.0),
            (1, float(imu_y_mm) / 1000.0),
            (2, (imu_standoff_h + 0.8) / 1000.0),
        ),
        "deck2_mount_joint": ((2, (exo_upper_top - exo_lower_top) / 1000.0),),
        "deck3_mount_joint": ((2, (exo_crown_top - exo_upper_top) / 1000.0),),
        "laser_joint": (
            (0, lidar_cx_mm / 1000.0),
            (2, (lidar_scan_z - exo_crown_top) / 1000.0),
        ),
    }

    for joint_name, axis_expectations in joint_checks.items():
        xacro_xyz = _extract_joint_xyz(xacro_root, joint_name)
        urdf_xyz = _extract_joint_xyz(urdf_root, joint_name)
        if xacro_xyz is None:
            errors.append(f"xacro missing joint origin for {joint_name}")
            continue
        if urdf_xyz is None:
            errors.append(f"urdf missing joint origin for {joint_name}")
            continue
        for axis, expected_m in axis_expectations:
            if abs(xacro_xyz[axis] - expected_m) > tolerance_m:
                errors.append(
                    f"sim2real drift in xacro {joint_name}[{axis}]: "
                    f"got {xacro_xyz[axis]:.5f} m, expected {expected_m:.5f} m"
                )
            if abs(urdf_xyz[axis] - xacro_xyz[axis]) > tolerance_m:
                errors.append(
                    f"urdf/xacro mismatch in {joint_name}[{axis}]: "
                    f"urdf={urdf_xyz[axis]:.5f} m vs xacro={xacro_xyz[axis]:.5f} m"
                )

    # Camera branches in xacro + default urdf parity
    xacro_picam_xyz = _extract_camera_branch_xyz(xacro_root, "unless")
    xacro_d435_xyz = _extract_camera_branch_xyz(xacro_root, "if")
    urdf_cam_xyz = _extract_joint_xyz(urdf_root, "camera_joint")
    if xacro_picam_xyz is None or urdf_cam_xyz is None:
        errors.append("missing camera_joint origin in xacro or urdf")
    else:
        for axis in range(3):
            if abs(urdf_cam_xyz[axis] - xacro_picam_xyz[axis]) > tolerance_m:
                errors.append(
                    f"urdf/xacro mismatch in camera_joint[{axis}]: "
                    f"urdf={urdf_cam_xyz[axis]:.5f} m vs xacro={xacro_picam_xyz[axis]:.5f} m"
                )
    if xacro_d435_xyz is None:
        errors.append("xacro missing realsense_d435i camera_joint origin")
    else:
        exp_d435_x = (float(getattr(params, "D435_X_BACK")) + float(getattr(params, "D435_DEPTH_X"))) / 1000.0
        exp_d435_z = (float(getattr(params, "D435_HEIGHT_Z")) / 2.0) / 1000.0
        if abs(xacro_d435_xyz[0] - exp_d435_x) > tolerance_m or abs(xacro_d435_xyz[2] - exp_d435_z) > tolerance_m:
            errors.append(
                f"sim2real drift in xacro d435i camera_joint: got {xacro_d435_xyz}, "
                f"expected ({exp_d435_x:.5f}, 0.0, {exp_d435_z:.5f})"
            )

    # URDF base_link mesh Z offsets
    mesh_origins = _extract_base_link_mesh_origins(urdf_root)
    expected_mesh_z = {
        "stock_metal_base_no1": (float(getattr(params, "NO1_Z_BOT")) - wheel_r_mm) / 1000.0,
        "exo_lower_tub": (exo_lower_bot - wheel_r_mm) / 1000.0,
        "exo_upper_deck": (exo_upper_bot - wheel_r_mm) / 1000.0,
        "camera_v2_mount": (exo_upper_top - wheel_r_mm) / 1000.0,
        "exo_lidar_crown": (exo_crown_bot - wheel_r_mm) / 1000.0,
    }
    for stem, exp_z in expected_mesh_z.items():
        if stem not in mesh_origins:
            errors.append(f"urdf base_link missing visual mesh origin for {stem}")
        elif abs(mesh_origins[stem][2] - exp_z) > tolerance_m:
            errors.append(
                f"sim2real drift in urdf mesh {stem} Z: got {mesh_origins[stem][2]:.5f} m, expected {exp_z:.5f} m"
            )

    # ROS 2 controller YAML adapters (Jazzy+ and Humble)
    cfg_dir = repo_root / "urdf" / "config"
    errors.extend(
        _verify_controller_yaml(
            cfg_dir / "amr_controllers.yaml",
            params,
            {
                "wheelbase": "wheelbase",
                "kingpin_track": "steering_track_width",
                "rear_track": "traction_track_width",
                "wheel_radius": "traction_wheels_radius",
            },
            "steering_joints_names",
            "traction_joints_names",
            tolerance_m,
        )
    )
    errors.extend(
        _verify_controller_yaml(
            cfg_dir / "amr_controllers_humble.yaml",
            params,
            {
                "wheelbase": "wheelbase",
                "kingpin_track": "front_wheel_track",
                "rear_track": "rear_wheel_track",
                "wheel_radius": "rear_wheels_radius",
            },
            "front_wheels_names",
            "rear_wheels_names",
            tolerance_m,
        )
    )
    return errors


@dataclass
class SyncReport:
    errors: list[str] = field(default_factory=list)

    @property
    def ok(self) -> bool:
        return len(self.errors) == 0


def run_all_checks(
    repo_root: Path = REPO_ROOT,
    sc_step_dir: Path | None = DEFAULT_SC_STEP_DIR,
    sc_dir: Path | None = DEFAULT_SC_DIR,
) -> SyncReport:
    """Run all repo sync, 3MF parity, SolidCraft param, and sim2real datum checks."""
    errors: list[str] = []
    errors.extend(verify_urdf_stl_parity(repo_root))
    errors.extend(verify_3mf_parity(repo_root))
    errors.extend(verify_adr_links(repo_root))
    errors.extend(verify_test_readme_refs(repo_root))
    errors.extend(verify_solidcraft_step_sync(repo_root, sc_step_dir=sc_step_dir))
    errors.extend(verify_solidcraft_params(repo_root, sc_dir=sc_dir))
    errors.extend(verify_printability_freshness(repo_root))
    errors.extend(verify_sim2real_datums(repo_root))
    return SyncReport(errors=errors)


def main() -> int:
    report = run_all_checks()
    if not report.ok:
        for err in report.errors:
            print(f"ERROR: {err}", file=sys.stderr)
        return 1
    print(
        "OK: sim2real datums, controller YAMLs, URDF/STL/3MF parity, "
        "SolidCraft STEP/params, printability freshness, and ADR/README links verified."
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
