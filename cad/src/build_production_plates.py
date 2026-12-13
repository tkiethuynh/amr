"""Generate ONE multi-plate Bambu Studio .3mf project file for the Bambu Lab A1 mini (180x180x180 mm).

Packs all 4 production PETG parts (Pi Cam V2 build — zero test kit, zero obsolete spacers,
round 30: the 6x printed NO. 23 shims are deleted, replaced by bought 35 mm standoffs;
round 31: IMU remodelled GY-521 -> GY-9250, tub holes moved, no other part changes)
into 3 plates inside a single .3mf project file with production structural settings baked in:
  - 0.20 mm layer height, Arachne walls, 3 wall loops, 4 top / 4 bottom shells
  - 20% gyroid infill, no supports, PETG 250 C nozzle / 70 C bed, no brim

Output:
  cad/3mf/amr_production_a1mini_r31_35mm.3mf
    Plate 1 ("Plate 1 - Lower Tub"):         01_Lower_Tub
    Plate 2 ("Plate 2 - Upper Deck"):        02_Upper_Deck
    Plate 3 ("Plate 3 - Crown + Cam"):       03_LiDAR_Crown, 04_PiCam_V2_Mount
"""

from __future__ import annotations

import io
import json
import math
import zipfile
from pathlib import Path

import trimesh

CAD_DIR = Path(__file__).resolve().parent.parent
STL_DIR = CAD_DIR / "stl"
THREEMF_DIR = CAD_DIR / "3mf"

BED_SIZE = 180.0
BED_MARGIN = 6.0
# Bambu Studio plate spacing on canvas (1.2x bed width = 216 mm for A1 mini)
PLATE_STRIDE_X = 216.0

_MODEL_HEAD = (
    '<?xml version="1.0" encoding="UTF-8"?>\n'
    '<model unit="millimeter" xml:lang="en-US"\n'
    '  xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02"\n'
    '  xmlns:BambuStudio="http://schemas.bambulab.com/package/2021">\n'
    '  <metadata name="Application">{app}</metadata>\n'
    "  <resources>\n"
)


def _mesh_xml(obj_id: int, vertices, triangles) -> str:
    v = "".join(f'<vertex x="{x:.4f}" y="{y:.4f}" z="{z:.4f}"/>' for x, y, z in vertices)
    t = "".join(f'<triangle v1="{a}" v2="{b}" v3="{c}"/>' for a, b, c in triangles)
    return (
        f'<object id="{obj_id}" type="model"><mesh><vertices>{v}</vertices>'
        f"<triangles>{t}</triangles></mesh></object>"
    )


def _content_types(extra: str = "") -> str:
    return (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">\n'
        '  <Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>\n'
        '  <Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>\n'
        '  <Default Extension="config" ContentType="application/xml"/>\n'
        '  <Default Extension="json" ContentType="application/json"/>\n'
        '  <Default Extension="xml" ContentType="application/xml"/>\n'
        "</Types>\n" + extra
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


# Production structural PETG settings (cad/README.md: 3 walls, 20% gyroid, 4 top/4 bottom)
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


def _load_and_place_stl(
    stl_name: str,
    target_cx: float,
    target_cy: float,
    rot_z_deg: float = 0.0,
) -> tuple[trimesh.Trimesh, tuple[list, list]]:
    mesh = trimesh.load(str(STL_DIR / stl_name), force="mesh")
    if not mesh.is_watertight:
        raise AssertionError(f"STL not watertight: {stl_name}")
    if abs(rot_z_deg) > 1e-6:
        mat = trimesh.transformations.rotation_matrix(math.radians(rot_z_deg), [0, 0, 1])
        mesh.apply_transform(mat)
    bmin, bmax = mesh.bounds
    cx = (bmin[0] + bmax[0]) / 2.0
    cy = (bmin[1] + bmax[1]) / 2.0
    z0 = bmin[2]
    mesh.apply_translation([target_cx - cx, target_cy - cy, -z0])
    verts = [(float(v[0]), float(v[1]), float(v[2])) for v in mesh.vertices]
    tris = [(int(f[0]), int(f[1]), int(f[2])) for f in mesh.faces]
    return mesh, (verts, tris)


def build_multiplate_3mf(
    out_path: Path,
    plates: list[tuple[str, list[tuple[str, str, float, float, float]]]],
    brim_prefixes: tuple[str, ...] = (),
) -> None:
    all_objects: list[tuple[int, int, str, tuple[list, list], trimesh.Trimesh]] = []
    next_id = 1

    for plate_idx, (plate_name, specs) in enumerate(plates, start=1):
        plate_meshes: dict[str, trimesh.Trimesh] = {}
        for obj_name, stl_name, cx, cy, rot_z in specs:
            m, vt = _load_and_place_stl(stl_name, cx, cy, rot_z)
            bmin, bmax = m.bounds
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
            plate_meshes[obj_name] = m
            all_objects.append((next_id, plate_idx, obj_name, vt, m))
            next_id += 1

        # Pairwise 2D XY clearance check within each plate (including 4 mm brim footprint)
        names = list(plate_meshes)
        for i in range(len(names)):
            for j in range(i + 1, len(names)):
                na, nb = names[i], names[j]
                ma, mb = plate_meshes[na], plate_meshes[nb]
                pa = 4.0 if any(na.startswith(p) for p in brim_prefixes) else 0.0
                pb = 4.0 if any(nb.startswith(p) for p in brim_prefixes) else 0.0
                ax0, ay0 = ma.bounds[0][0] - pa, ma.bounds[0][1] - pa
                ax1, ay1 = ma.bounds[1][0] + pa, ma.bounds[1][1] + pa
                bx0, by0 = mb.bounds[0][0] - pb, mb.bounds[0][1] - pb
                bx1, by1 = mb.bounds[1][0] + pb, mb.bounds[1][1] + pb
                dx = max(0.0, max(ax0 - bx1, bx0 - ax1))
                dy = max(0.0, max(ay0 - by1, by0 - ay1))
                gap = math.hypot(dx, dy)
                if gap < 2.0:
                    raise AssertionError(
                        f"Plate {plate_idx}: {na} and {nb} XY gap = {gap:.2f} mm < 2.0 mm"
                    )

        vol_cm3 = sum(m.volume for m in plate_meshes.values()) / 1000.0
        print(
            f"  [OK] Plate {plate_idx}: {plate_name:<34} parts={len(names):2d}  "
            f"solid={vol_cm3:5.1f} cm^3 (~{vol_cm3 * 1.27:5.1f} g solid)"
        )

    # 3D/3dmodel.model — Bambu Studio arranges plates in a 2-column grid:
    # Plate 1: (0, 0), Plate 2: (+216, 0), Plate 3: (0, -216), Plate 4: (+216, -216)
    objs_xml = "".join(_mesh_xml(oid, *vt) for oid, _, _, vt, _ in all_objects)
    items_xml = ""
    for oid, pidx, _, _, _ in all_objects:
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

    # Metadata/model_settings.config — object names, per-object brims, and multi-plate assignments
    cfg_objs = ""
    for oid, _, obj_name, _, _ in all_objects:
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
    for pidx, (plate_name, _) in enumerate(plates, start=1):
        inst_xml = ""
        for oid, obj_pidx, _, _, _ in all_objects:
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

    filament_seq = {f"plate_{i}": {"sequence": []} for i in range(1, len(plates) + 1)}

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

    scene = trimesh.load(io.BytesIO(out_path.read_bytes()), file_type="3mf")
    n_geoms = len(scene.geometry) if isinstance(scene, trimesh.Scene) else 1
    total_vol = sum(m.volume for _, _, _, _, m in all_objects) / 1000.0
    print(
        f"\n  [OK] {out_path.name} — {len(plates)} plates, {len(all_objects)} parts "
        f"(3MF geoms={n_geoms}), total={total_vol:.1f} cm^3 (~{total_vol * 1.27:.1f} g solid), "
        f"size={out_path.stat().st_size // 1024} KB"
    )


def main() -> int:
    THREEMF_DIR.mkdir(parents=True, exist_ok=True)
    print("=== Building single multi-plate Bambu Studio 3MF (A1 mini 180x180 mm) ===")

    plates = [
        (
            "Plate 1 - Lower Tub",
            [("01_Lower_Tub", "exo_lower_tub.stl", 90.0, 90.0, 0.0)],
        ),
        (
            "Plate 2 - Upper Deck",
            [("02_Upper_Deck", "exo_upper_deck.stl", 90.0, 90.0, 0.0)],
        ),
        (
            "Plate 3 - Crown + Cam",
            [
                ("03_LiDAR_Crown", "exo_lidar_crown.stl", 90.0, 110.0, 0.0),
                ("04_PiCam_V2_Mount", "camera_v2_mount.stl", 48.0, 26.0, 90.0),
            ],
        ),
    ]

    build_multiplate_3mf(THREEMF_DIR / "amr_production_a1mini_r31_35mm.3mf", plates)
    print("ALL-IN-ONE MULTI-PLATE 3MF VERIFIED.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
