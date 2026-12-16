#!/usr/bin/env python3
"""Deep in-process verification of AMR sim2real datums and artifact parity.

Owns the canonical part manifest, cross-checks sim2real datums between
cad/src/params.py, urdf/amr_base.urdf.xacro, and urdf/amr_base.urdf (ADR 0002),
and verifies URDF/STL parity, SolidCraft STEP sync (ADR 0003), printability
evidence freshness, and ADR link integrity.
"""
from __future__ import annotations

import hashlib
import re
import sys
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path
from typing import Iterable, Literal

REPO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_SC_STEP_DIR = Path("/home/ubuntu/ws/3dprint/amr_v31/step")
DATUM_TOLERANCE_M = 1e-4  # 0.1 mm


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

ADR_LINK_RE = re.compile(r"docs/adr/[0-9]{4}-[a-z0-9-]+\.md")
TEST_README_SCRIPT_RE = re.compile(r"^##\s+`([a-zA-Z0-9_]+\.py)`", re.MULTILINE)
ADR_SCAN_FILES = ("README.md", "RESOURCES.md")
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


def _load_params_module(params_path: Path) -> dict[str, object]:
    ns: dict[str, object] = {}
    code = compile(params_path.read_text(encoding="utf-8"), str(params_path), "exec")
    exec(code, ns)
    return ns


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


def _extract_camera_default_xyz(xacro_root: ET.Element) -> tuple[float, float, float] | None:
    for joint in xacro_root.findall(".//joint"):
        if joint.attrib.get("name") == "camera_joint":
            for child in joint:
                if child.tag.endswith("unless"):
                    origin = child.find("origin")
                    if origin is not None and "xyz" in origin.attrib:
                        return _parse_xyz(origin.attrib["xyz"])
    return None


def verify_urdf_stl_parity(repo_root: Path) -> list[str]:
    """Verify every urdf/meshes/*.stl matches cad/stl/*.stl byte-for-byte."""
    errors: list[str] = []
    urdf_meshes = repo_root / "urdf" / "meshes"
    cad_stl_dir = repo_root / "cad" / "stl"
    if not urdf_meshes.is_dir():
        return [f"Missing directory: {urdf_meshes}"]
    for urdf_stl in sorted(urdf_meshes.glob("*.stl")):
        cad_stl = cad_stl_dir / urdf_stl.name
        if cad_stl.is_file():
            h_urdf = md5_file(urdf_stl)
            h_cad = md5_file(cad_stl)
            if h_urdf != h_cad:
                errors.append(
                    f"urdf/meshes/{urdf_stl.name} ({h_urdf}) differs from cad/stl/{urdf_stl.name} ({h_cad})"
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
    """Verify native SolidCraft STEP exports match repo cad/step/ when present."""
    if sc_step_dir is None or not sc_step_dir.is_dir():
        return []
    errors: list[str] = []
    for part in solidcraft_sync_parts():
        sc_step = sc_step_dir / f"{part}.step"
        repo_step = repo_root / "cad" / "step" / f"{part}.step"
        if sc_step.is_file() and repo_step.is_file():
            h_sc = md5_file(sc_step)
            h_repo = md5_file(repo_step)
            if h_sc != h_repo:
                errors.append(
                    f"cad/step/{part}.step ({h_repo}) differs from SolidCraft export {sc_step} ({h_sc})"
                )
    return errors


def verify_printability_freshness(
    repo_root: Path,
    evidence_txt: Path | None = None,
    parts: Iterable[str] | None = None,
) -> list[str]:
    """Verify printable STEPs are not newer than the r31 printability evidence."""
    ev_path = evidence_txt or (repo_root / "docs" / "evidence" / "mcp_printability_r31.txt")
    if not ev_path.is_file():
        return []
    ev_mtime = ev_path.stat().st_mtime
    check_parts = list(parts) if parts is not None else printable_parts(include_legacy=True)
    errors: list[str] = []
    for part in check_parts:
        step_file = repo_root / "cad" / "step" / f"{part}.step"
        if step_file.is_file() and step_file.stat().st_mtime > ev_mtime:
            errors.append(
                f"cad/step/{part}.step is newer than {ev_path.relative_to(repo_root)}; "
                f"run python3 cad/tests/rerun_printability.py --round r31 --no-sandbox"
            )
    return errors


def verify_sim2real_datums(
    repo_root: Path,
    tolerance_m: float = DATUM_TOLERANCE_M,
) -> list[str]:
    """Cross-check sim2real datums across params.py, .xacro, and .urdf."""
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
        "wheel_radius": float(params["WHEEL_D"]) / 2000.0,
        "wheel_width": float(params["WHEEL_W"]) / 1000.0,
        "wheelbase": float(params["WHEELBASE"]) / 1000.0,
        "rear_track": float(params["REAR_TRACK"]) / 1000.0,
        "front_kingpin_track": float(params["KINGPIN_TRACK"]) / 1000.0,
        "ground_clearance": float(params["GROUND_CLEARANCE"]) / 1000.0,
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

    wheel_r_mm = float(params["WHEEL_D"]) / 2.0
    exo_lower_top = float(params["EXO_LOWER_Z_TOP"])
    exo_upper_top = float(params["EXO_UPPER_Z_TOP"])
    exo_crown_top = float(params["EXO_CROWN_Z_TOP"])
    lidar_scan_z = float(params["LIDAR_SCAN_Z"])
    imu_x_mm, imu_y_mm = params["IMU_CENTER"]  # type: ignore[misc]
    lidar_cx_mm = float(params["LIDAR_CX"])

    joint_checks: dict[str, tuple[tuple[int, float], ...]] = {
        "deck1_mount_joint": ((2, (exo_lower_top - wheel_r_mm) / 1000.0),),
        "imu_joint": ((0, float(imu_x_mm) / 1000.0), (1, float(imu_y_mm) / 1000.0)),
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

    xacro_cam_xyz = _extract_camera_default_xyz(xacro_root)
    urdf_cam_xyz = _extract_joint_xyz(urdf_root, "camera_joint")
    if xacro_cam_xyz is None:
        errors.append("xacro missing default camera_joint origin")
    elif urdf_cam_xyz is None:
        errors.append("urdf missing camera_joint origin")
    else:
        for axis in range(3):
            if abs(urdf_cam_xyz[axis] - xacro_cam_xyz[axis]) > tolerance_m:
                errors.append(
                    f"urdf/xacro mismatch in camera_joint[{axis}]: "
                    f"urdf={urdf_cam_xyz[axis]:.5f} m vs xacro={xacro_cam_xyz[axis]:.5f} m"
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
) -> SyncReport:
    """Run all repo sync and sim2real datum checks in-process."""
    errors: list[str] = []
    errors.extend(verify_urdf_stl_parity(repo_root))
    errors.extend(verify_adr_links(repo_root))
    errors.extend(verify_test_readme_refs(repo_root))
    errors.extend(verify_solidcraft_step_sync(repo_root, sc_step_dir=sc_step_dir))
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
        "OK: sim2real datums, URDF/STL parity, STEP sync, "
        "printability freshness, and ADR links verified."
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
