#!/usr/bin/env python3
"""Generate ONE multi-plate Bambu Studio .3mf project file for the Bambu Lab A1 mini (180x180x180 mm).

Pure-Python implementation (zero third-party dependencies): parses binary STLs,
verifies watertightness, A1 mini bed margins, and pairwise XY gaps, writes the
multi-plate .3mf archive, and round-trip verifies the XML/ZIP structure.
"""
from __future__ import annotations

import json
import math
import struct
import sys
import xml.etree.ElementTree as ET
import zipfile
from dataclasses import dataclass, field
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
for _p in (str(REPO_ROOT), str(REPO_ROOT / "scripts")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import amr_sync  # noqa: E402

CAD_DIR = REPO_ROOT / "cad"
STL_DIR = CAD_DIR / "stl"
THREEMF_DIR = CAD_DIR / "3mf"
DEFAULT_OUT_PATH = THREEMF_DIR / "amr_production_a1mini_r31_35mm.3mf"

BED_SIZE = 180.0
BED_MARGIN = 6.0
# Bambu Studio plate spacing on canvas (1.2x bed width = 216 mm for A1 mini)
PLATE_STRIDE_X = 216.0
PETG_DENSITY_G_CM3 = 1.27

_MODEL_HEAD = (
    '<?xml version="1.0" encoding="UTF-8"?>\n'
    '<model unit="millimeter" xml:lang="en-US"\n'
    '  xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02"\n'
    '  xmlns:BambuStudio="http://schemas.bambulab.com/package/2021">\n'
    '  <metadata name="Application">{app}</metadata>\n'
    "  <resources>\n"
)

# Production structural PETG settings (3 walls, 20% gyroid, 4 top/4 bottom)
PROD_PROJECT_SETTINGS: dict = {
    "printer_model": "Bambu Lab A1 mini",
    "printer_variant": "0.4",
    "printer_settings_id": "Bambu Lab A1 mini 0.4 nozzle",
    "print_settings_id": "AMR production 0.20mm PETG",
    "filament_settings_id": ["Generic PETG @BBL A1M"],
    "print_compatible_printers": ["Bambu Lab A1 mini 0.4 nozzle"],
    "curr_bed_type": "Textured PEI Plate",
    "print_sequence": "by layer",
    "nozzle_diameter": ["0.4"],
    "layer_height": "0.2",
    "initial_layer_print_height": "0.2",
    "adaptive_layer_height": "0",
    "wall_loops": "3",
    "wall_generator": "arachne",
    "only_one_wall_top": "0",
    "only_one_wall_first_layer": "0",
    "detect_thin_wall": "1",
    "detect_overhang_wall": "1",
    "top_shell_layers": "4",
    "bottom_shell_layers": "4",
    "top_shell_thickness": "0.8",
    "bottom_shell_thickness": "0.8",
    "top_surface_pattern": "monotonic",
    "bottom_surface_pattern": "monotonic",
    "top_surface_density": "100%",
    "bottom_surface_density": "100%",
    "internal_solid_infill_pattern": "monotonic",
    "sparse_infill_density": "20%",
    "sparse_infill_pattern": "gyroid",
    "sparse_infill_anchor": "400%",
    "sparse_infill_anchor_max": "20",
    "infill_combination": "0",
    "infill_wall_overlap": "15%",
    "internal_bridge_density": "100%",
    "bridge_density": "100%",
    "seam_position": "aligned",
    "elefant_foot_compensation": "0",
    "xy_contour_compensation": "0",
    "xy_hole_compensation": "0",
    "arc_fitting": "0",
    "ironing_type": "no ironing",
    "enable_support": "0",
    "support_type": "normal(auto)",
    "support_threshold_angle": "30",
    "support_top_z_distance": "0.2",
    "support_bottom_z_distance": "0.2",
    "enable_raft": "0",
    "brim_type": "no_brim",
    "brim_width": "0",
    "skirt_loops": "1",
    "skirt_height": "1",
    "skirt_distance": "2",
    "outer_wall_speed": "50",
    "inner_wall_speed": "80",
    "sparse_infill_speed": "120",
    "internal_solid_infill_speed": "100",
    "top_surface_speed": "50",
    "initial_layer_speed": "30",
    "initial_layer_infill_speed": "50",
    "travel_speed": "200",
    "travel_speed_z": "12",
    "enable_overhang_speed": "1",
    "overhang_1_4_speed": "20",
    "overhang_2_4_speed": "15",
    "overhang_3_4_speed": "10",
    "overhang_4_4_speed": "10",
    "filament_type": ["PETG"],
    "filament_vendor": ["Generic"],
    "filament_colour": ["#808080"],
    "filament_density": ["1.27"],
    "filament_diameter": ["1.75"],
    "filament_flow_ratio": ["0.95"],
    "filament_max_volumetric_speed": ["8"],
    "filament_minimal_purge_on_wipe_tower": ["15"],
    "filament_retraction_length": ["0.8"],
    "filament_z_hop": ["0.4"],
    "filament_z_hop_types": ["Auto Lift"],
    "nozzle_temperature": ["250"],
    "nozzle_temperature_initial_layer": ["250"],
    "bed_temperature": ["70"],
    "first_layer_bed_temperature": ["70"],
    "textured_plate_temp": ["70"],
    "hot_plate_temp": ["70"],
    "cooling_fan_speed_min": ["30"],
    "cooling_fan_speed_max": ["80"],
    "close_fan_the_first_x_layers": ["2"],
    "full_fan_speed_layer": ["4"],
    "chamber_temperature": ["0"],
    "printable_area": ["0x0", "180x0", "180x180", "0x180"],
    "printable_height": "180",
}

PlateItem = tuple[str, str, float, float, float]
PlateSpec = tuple[str, list[PlateItem]]


@dataclass
class TriangleMesh:
    """Pure-Python indexed triangle mesh with watertightness and volume helpers."""

    vertices: list[tuple[float, float, float]]
    triangles: list[tuple[int, int, int]]

    @property
    def bounds(self) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
        xs = [v[0] for v in self.vertices]
        ys = [v[1] for v in self.vertices]
        zs = [v[2] for v in self.vertices]
        return (min(xs), min(ys), min(zs)), (max(xs), max(ys), max(zs))

    @property
    def is_watertight(self) -> bool:
        if not self.triangles:
            return False
        edges: dict[tuple[int, int], int] = {}
        for a, b, c in self.triangles:
            for u, v in ((a, b), (b, c), (c, a)):
                if u == v:
                    return False
                edges[(u, v)] = edges.get((u, v), 0) + 1
        return all(count == 1 and edges.get((v, u), 0) == 1 for (u, v), count in edges.items())

    @property
    def volume(self) -> float:
        verts = self.vertices
        total = 0.0
        for i0, i1, i2 in self.triangles:
            x0, y0, z0 = verts[i0]
            x1, y1, z1 = verts[i1]
            x2, y2, z2 = verts[i2]
            cx = y1 * z2 - z1 * y2
            cy = z1 * x2 - x1 * z2
            cz = x1 * y2 - y1 * x2
            total += x0 * cx + y0 * cy + z0 * cz
        return abs(total) / 6.0

    def rotate_z(self, deg: float) -> None:
        if abs(deg) <= 1e-6:
            return
        rad = math.radians(deg)
        c, s = math.cos(rad), math.sin(rad)
        self.vertices = [(x * c - y * s, x * s + y * c, z) for x, y, z in self.vertices]

    def translate(self, dx: float, dy: float, dz: float) -> None:
        self.vertices = [(x + dx, y + dy, z + dz) for x, y, z in self.vertices]


@dataclass
class PackReport:
    out_path: Path
    n_plates: int
    n_objects: int
    total_volume_cm3: float
    triangle_counts: dict[str, int] = field(default_factory=dict)


def _load_binary_stl(path: Path) -> TriangleMesh:
    data = path.read_bytes()
    if len(data) < 84:
        raise ValueError(f"STL too small (<84 bytes): {path}")
    n_tris = struct.unpack_from("<I", data, 80)[0]
    expected_len = 84 + n_tris * 50
    if len(data) != expected_len:
        raise ValueError(f"Only binary STL is supported ({path}: len={len(data)}, expected={expected_len})")

    vert_map: dict[tuple[float, float, float], int] = {}
    vertices: list[tuple[float, float, float]] = []
    triangles: list[tuple[int, int, int]] = []
    unpack = struct.Struct("<12fH").unpack_from

    for offset in range(84, expected_len, 50):
        vals = unpack(data, offset)
        tri: list[int] = []
        for base in (3, 6, 9):
            key = (round(vals[base], 5), round(vals[base + 1], 5), round(vals[base + 2], 5))
            idx = vert_map.get(key)
            if idx is None:
                idx = len(vertices)
                vert_map[key] = idx
                vertices.append((float(vals[base]), float(vals[base + 1]), float(vals[base + 2])))
            tri.append(idx)
        triangles.append((tri[0], tri[1], tri[2]))
    return TriangleMesh(vertices=vertices, triangles=triangles)


def _mesh_xml(obj_id: int, mesh: TriangleMesh) -> str:
    v = "".join(f'<vertex x="{x:.4f}" y="{y:.4f}" z="{z:.4f}"/>' for x, y, z in mesh.vertices)
    t = "".join(f'<triangle v1="{a}" v2="{b}" v3="{c}"/>' for a, b, c in mesh.triangles)
    return (
        f'<object id="{obj_id}" type="model"><mesh><vertices>{v}</vertices>'
        f"<triangles>{t}</triangles></mesh></object>"
    )


def _content_types() -> str:
    return (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">\n'
        '  <Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>\n'
        '  <Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>\n'
        '  <Default Extension="config" ContentType="application/xml"/>\n'
        '  <Default Extension="json" ContentType="application/json"/>\n'
        '  <Default Extension="xml" ContentType="application/xml"/>\n'
        "</Types>\n"
    )


def _rels() -> str:
    return (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">\n'
        '  <Relationship Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel" Target="/3D/3dmodel.model" Id="rel-1"/>\n'
        "</Relationships>\n"
    )


def _slice_info_xml() -> str:
    return (
        '<?xml version="1.0" encoding="UTF-8"?>\n<config>\n  <header>\n'
        '    <header_item key="X-BBL-Client-Type" value="slicer"/>\n'
        '    <header_item key="X-BBL-Client-Version" value="02.09.01.70"/>\n'
        "  </header>\n</config>\n"
    )


def _load_and_place_stl(
    stl_path: Path,
    target_cx: float,
    target_cy: float,
    rot_z_deg: float = 0.0,
) -> TriangleMesh:
    mesh = _load_binary_stl(stl_path)
    if not mesh.is_watertight:
        raise AssertionError(f"STL not watertight: {stl_path.name}")
    mesh.rotate_z(rot_z_deg)
    bmin, bmax = mesh.bounds
    cx = (bmin[0] + bmax[0]) / 2.0
    cy = (bmin[1] + bmax[1]) / 2.0
    mesh.translate(target_cx - cx, target_cy - cy, -bmin[2])
    return mesh


def default_production_plates() -> list[PlateSpec]:
    """Build the 3-plate A1 mini layout from amr_sync's active_production manifest."""
    active = {p.name: f"{p.name}.stl" for p in amr_sync.PART_MANIFEST if p.role == "active_production"}
    return [
        ("Plate 1 - Lower Tub", [("01_Lower_Tub", active["exo_lower_tub"], 90.0, 90.0, 0.0)]),
        ("Plate 2 - Upper Deck", [("02_Upper_Deck", active["exo_upper_deck"], 90.0, 90.0, 0.0)]),
        (
            "Plate 3 - Crown + Cam",
            [
                ("03_LiDAR_Crown", active["exo_lidar_crown"], 90.0, 110.0, 0.0),
                ("04_PiCam_V2_Mount", active["camera_v2_mount"], 48.0, 26.0, 90.0),
            ],
        ),
    ]


def _verify_3mf_roundtrip(out_path: Path, expected_objects: list[tuple[int, str, int]], n_plates: int) -> None:
    with zipfile.ZipFile(out_path, "r") as z:
        model_root = ET.fromstring(z.read("3D/3dmodel.model"))
        cfg_root = ET.fromstring(z.read("Metadata/model_settings.config"))
    objs = {
        int(elem.attrib["id"]): len(elem.findall(".//{*}triangle"))
        for elem in model_root.findall(".//{*}object")
    }
    plates = cfg_root.findall("./plate")
    if len(plates) != n_plates:
        raise AssertionError(f"3MF round-trip plate count {len(plates)} != {n_plates}")
    for oid, obj_name, expected_tris in expected_objects:
        if objs.get(oid) != expected_tris:
            raise AssertionError(
                f"3MF round-trip mismatch for {obj_name} (id={oid}): {objs.get(oid)} != {expected_tris}"
            )


def pack_production_plates(
    out_path: Path = DEFAULT_OUT_PATH,
    plates: list[PlateSpec] | None = None,
    stl_dir: Path = STL_DIR,
    brim_prefixes: tuple[str, ...] = (),
) -> PackReport:
    """Validate STLs, pack plates, write .3mf, and round-trip verify."""
    plate_list = plates if plates is not None else default_production_plates()
    all_objects: list[tuple[int, int, str, TriangleMesh]] = []
    next_id = 1

    for plate_idx, (plate_name, specs) in enumerate(plate_list, start=1):
        plate_meshes: dict[str, TriangleMesh] = {}
        for obj_name, stl_name, cx, cy, rot_z in specs:
            mesh = _load_and_place_stl(stl_dir / stl_name, cx, cy, rot_z)
            bmin, bmax = mesh.bounds
            pad = 4.0 if any(obj_name.startswith(p) for p in brim_prefixes) else 0.0
            if (
                bmin[0] - pad < BED_MARGIN
                or bmax[0] + pad > BED_SIZE - BED_MARGIN
                or bmin[1] - pad < BED_MARGIN
                or bmax[1] + pad > BED_SIZE - BED_MARGIN
            ):
                raise AssertionError(
                    f"Plate {plate_idx} ({plate_name}): {obj_name} exceeds A1 mini safe bed "
                    f"[{BED_MARGIN}, {BED_SIZE - BED_MARGIN}]: "
                    f"X=[{bmin[0]:.1f},{bmax[0]:.1f}] Y=[{bmin[1]:.1f},{bmax[1]:.1f}] (brim pad={pad})"
                )
            if abs(bmin[2]) > 1e-4:
                raise AssertionError(f"{obj_name} bottom Z = {bmin[2]:.4f} != 0.0")
            plate_meshes[obj_name] = mesh
            all_objects.append((next_id, plate_idx, obj_name, mesh))
            next_id += 1

        names = list(plate_meshes)
        for i in range(len(names)):
            for j in range(i + 1, len(names)):
                na, nb = names[i], names[j]
                ma, mb = plate_meshes[na], plate_meshes[nb]
                pa = 4.0 if any(na.startswith(p) for p in brim_prefixes) else 0.0
                pb = 4.0 if any(nb.startswith(p) for p in brim_prefixes) else 0.0
                ab0, ab1 = ma.bounds, mb.bounds
                dx = max(0.0, max((ab0[0][0] - pa) - (ab1[1][0] + pb), (ab1[0][0] - pb) - (ab0[1][0] + pa)))
                dy = max(0.0, max((ab0[0][1] - pa) - (ab1[1][1] + pb), (ab1[0][1] - pb) - (ab0[1][1] + pa)))
                gap = math.hypot(dx, dy)
                if gap < 2.0:
                    raise AssertionError(
                        f"Plate {plate_idx}: {na} and {nb} XY gap = {gap:.2f} mm < 2.0 mm"
                    )

        vol_cm3 = sum(m.volume for m in plate_meshes.values()) / 1000.0
        print(
            f"  [OK] Plate {plate_idx}: {plate_name:<34} parts={len(names):2d}  "
            f"solid={vol_cm3:5.1f} cm^3 (~{vol_cm3 * PETG_DENSITY_G_CM3:5.1f} g solid)"
        )

    objs_xml = "".join(_mesh_xml(oid, mesh) for oid, _, _, mesh in all_objects)
    items_xml = ""
    for oid, pidx, _, _ in all_objects:
        col = (pidx - 1) % 2
        row = (pidx - 1) // 2
        dx = col * PLATE_STRIDE_X
        dy = -row * PLATE_STRIDE_X
        if dx == 0.0 and dy == 0.0:
            items_xml += f'    <item objectid="{oid}" printable="1"/>\n'
        else:
            items_xml += (
                f'    <item objectid="{oid}" transform="1 0 0 0 1 0 0 0 1 {dx:.1f} {dy:.1f} 0" printable="1"/>\n'
            )
    model_xml = (
        _MODEL_HEAD.format(app="BambuStudio-02.09.01.70")
        + objs_xml
        + "  </resources>\n  <build>\n"
        + items_xml
        + "  </build>\n</model>\n"
    )

    cfg_objs = ""
    for oid, _, obj_name, _ in all_objects:
        needs_brim = any(obj_name.startswith(p) for p in brim_prefixes)
        brim_meta = (
            '      <metadata key="brim_type" value="outer_only"/>\n'
            '      <metadata key="brim_width" value="4"/>\n'
            if needs_brim
            else ""
        )
        cfg_objs += (
            f'  <object id="{oid}">\n'
            f'    <metadata key="name" value="{obj_name}"/>\n'
            '    <metadata key="extruder" value="1"/>\n'
            + brim_meta
            + f'    <part id="{oid}" subtype="normal_part">\n'
            f'      <metadata key="name" value="{obj_name}"/>\n'
            '      <metadata key="extruder" value="1"/>\n'
            "    </part>\n"
            "  </object>\n"
        )

    cfg_plates = ""
    identify_counter = 100
    for pidx, (plate_name, _) in enumerate(plate_list, start=1):
        inst_xml = ""
        for oid, obj_pidx, _, _ in all_objects:
            if obj_pidx != pidx:
                continue
            identify_counter += 1
            inst_xml += (
                "    <model_instance>\n"
                f'      <metadata key="object_id" value="{oid}"/>\n'
                '      <metadata key="instance_id" value="0"/>\n'
                f'      <metadata key="identify_id" value="{identify_counter}"/>\n'
                "    </model_instance>\n"
            )
        cfg_plates += (
            "  <plate>\n"
            f'    <metadata key="plater_id" value="{pidx}"/>\n'
            f'    <metadata key="plater_name" value="{plate_name}"/>\n'
            '    <metadata key="locked" value="false"/>\n'
            '    <metadata key="gcode_file" value=""/>\n'
            '    <metadata key="thumbnail_file" value=""/>\n'
            + inst_xml
            + "  </plate>\n"
        )

    model_settings_xml = (
        '<?xml version="1.0" encoding="UTF-8"?>\n<config>\n'
        + cfg_objs
        + cfg_plates
        + "</config>\n"
    )
    filament_seq = {f"plate_{i}": {"sequence": []} for i in range(1, len(plate_list) + 1)}

    out_path.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(out_path, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("[Content_Types].xml", _content_types())
        z.writestr("_rels/.rels", _rels())
        z.writestr("3D/3dmodel.model", model_xml)
        z.writestr(
            "Metadata/project_settings.config",
            json.dumps(PROD_PROJECT_SETTINGS, indent=2, ensure_ascii=False),
        )
        z.writestr("Metadata/model_settings.config", model_settings_xml)
        z.writestr("Metadata/slice_info.config", _slice_info_xml())
        z.writestr("Metadata/filament_sequence.json", json.dumps(filament_seq))

    _verify_3mf_roundtrip(
        out_path,
        [(oid, obj_name, len(mesh.triangles)) for oid, _, obj_name, mesh in all_objects],
        len(plate_list),
    )

    total_vol = sum(m.volume for _, _, _, m in all_objects) / 1000.0
    print(
        f"\n  [OK] {out_path.name} — {len(plate_list)} plates, {len(all_objects)} parts "
        f"(3MF geoms={len(all_objects)}), total={total_vol:.1f} cm^3 (~{total_vol * PETG_DENSITY_G_CM3:.1f} g solid), "
        f"size={out_path.stat().st_size // 1024} KB"
    )
    return PackReport(
        out_path=out_path,
        n_plates=len(plate_list),
        n_objects=len(all_objects),
        total_volume_cm3=total_vol,
        triangle_counts={obj_name: len(mesh.triangles) for _, _, obj_name, mesh in all_objects},
    )


def main() -> int:
    print("=== Building single multi-plate Bambu Studio 3MF (A1 mini 180x180 mm) ===")
    pack_production_plates()
    print("ALL-IN-ONE MULTI-PLATE 3MF VERIFIED.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
