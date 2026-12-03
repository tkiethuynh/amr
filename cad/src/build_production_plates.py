"""Generate 3 ready-to-slice Bambu Studio .3mf production plates for the Bambu Lab A1 mini (180x180x180 mm).

Packs all 10 production PETG parts (Pi Cam V2 build — zero test kit, zero obsolete spacers)
into the theoretical minimum of 3 plates with production structural settings baked in:
  - 0.20 mm layer height, Arachne walls, 3 wall loops, 4 top / 4 bottom shells
  - 20% gyroid infill, no supports, PETG 250 C nozzle / 70 C bed
  - 4 mm outer brim enabled ONLY on the 6x exo_no23_shim_8mm washers

Outputs:
  cad/3mf/amr_plate1_tub.3mf                (1 part:  exo_lower_tub)
  cad/3mf/amr_plate2_deck.3mf               (1 part:  exo_upper_deck)
  cad/3mf/amr_plate3_crown_cam_shims.3mf    (8 parts: exo_lidar_crown + camera_v2_mount + 6x exo_no23_shim_8mm)
"""

from __future__ import annotations

import copy
import io
import json
import math
import zipfile
from pathlib import Path

import numpy as np
import trimesh

from .fit_test import (
    PROJECT_SETTINGS as _FIT_SETTINGS,
    _content_types,
    _mesh_xml,
    _rels,
    _slice_info_xml,
    _MODEL_HEAD,
)

CAD_DIR = Path(__file__).resolve().parent.parent
STL_DIR = CAD_DIR / "stl"
THREEMF_DIR = CAD_DIR / "3mf"

BED_SIZE = 180.0
BED_MARGIN = 6.0

# Production structural PETG settings (cad/README.md: 3 walls, 20% gyroid, 4 top/4 bottom)
PROD_PROJECT_SETTINGS = copy.deepcopy(_FIT_SETTINGS)
PROD_PROJECT_SETTINGS.update(
    {
        "wall_loops": "3",
        "sparse_infill_density": "20%",
        "sparse_infill_pattern": "gyroid",
        "top_shell_layers": "4",
        "bottom_shell_layers": "4",
        "brim_type": "no_brim",
        "brim_width": "0",
    }
)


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


def _model_settings_xml(names: list[str], plate_name: str, brim_prefixes: tuple[str, ...]) -> str:
    objs = ""
    for i, name in enumerate(names, start=1):
        needs_brim = any(name.startswith(pref) for pref in brim_prefixes)
        brim_meta = (
            '      <metadata key="brim_type" value="outer_only"/>\n'
            '      <metadata key="brim_width" value="4"/>\n'
            if needs_brim
            else ""
        )
        objs += (
            f'    <object id="{i}">\n'
            f'      <metadata key="name" value="{name}"/>\n'
            '      <metadata key="extruder" value="1"/>\n'
            + brim_meta
            + f'      <part id="{i}" subtype="normal_part">\n'
            f'        <metadata key="name" value="{name}"/>\n'
            '        <metadata key="extruder" value="1"/>\n'
            "      </part>\n"
            "    </object>\n"
        )
    return (
        '<?xml version="1.0" encoding="UTF-8"?>\n<config>\n'
        + objs
        + "  <plate>\n"
        + '    <metadata key="plater_id" value="1"/>\n'
        + f'    <metadata key="plater_name" value="{plate_name}"/>\n'
        + '    <metadata key="gcode_file" value=""/>\n'
        + '    <metadata key="thumbnail_file" value=""/>\n'
        + "  </plate>\n</config>\n"
    )


def _verify_and_write_plate(
    out_path: Path,
    plate_name: str,
    specs: list[tuple[str, str, float, float, float]],
    brim_prefixes: tuple[str, ...] = ("exo_no23_shim_8mm",),
) -> None:
    placed_meshes: dict[str, trimesh.Trimesh] = {}
    mesh_data: dict[str, tuple[list, list]] = {}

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
                f"{out_path.name}: {obj_name} exceeds A1 mini safe bed [{BED_MARGIN}, {BED_SIZE - BED_MARGIN}]: "
                f"X=[{bmin[0]:.1f},{bmax[0]:.1f}] Y=[{bmin[1]:.1f},{bmax[1]:.1f}] (brim pad={pad})"
            )
        if abs(bmin[2]) > 1e-4:
            raise AssertionError(f"{obj_name} bottom Z = {bmin[2]:.4f} != 0.0")
        placed_meshes[obj_name] = m
        mesh_data[obj_name] = vt

    # Pairwise 2D XY clearance check (including 4 mm brim footprint on brimmed parts)
    names = list(placed_meshes)
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            na, nb = names[i], names[j]
            ma, mb = placed_meshes[na], placed_meshes[nb]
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
                    f"{out_path.name}: {na} and {nb} XY gap = {gap:.2f} mm < 2.0 mm"
                )

    objs = "".join(_mesh_xml(i + 1, *mesh_data[n]) for i, n in enumerate(names))
    items = "".join(f'<item objectid="{i + 1}"/>' for i in range(len(names)))
    model = (
        _MODEL_HEAD.format(app="BambuStudio-02.09.01.70")
        + objs
        + "  </resources>\n  <build>\n"
        + items
        + "\n  </build>\n</model>\n"
    )
    with zipfile.ZipFile(out_path, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("[Content_Types].xml", _content_types())
        z.writestr("_rels/.rels", _rels())
        z.writestr("3D/3dmodel.model", model)
        z.writestr(
            "Metadata/project_settings.config",
            json.dumps(PROD_PROJECT_SETTINGS, indent=2, ensure_ascii=False),
        )
        z.writestr(
            "Metadata/model_settings.config",
            _model_settings_xml(names, plate_name, brim_prefixes),
        )
        z.writestr("Metadata/slice_info.config", _slice_info_xml())
        z.writestr(
            "Metadata/filament_sequence.json",
            json.dumps({"plate_1": {"sequence": []}}),
        )

    # Re-import verification via trimesh
    scene = trimesh.load(io.BytesIO(out_path.read_bytes()), file_type="3mf")
    n_geoms = len(scene.geometry) if isinstance(scene, trimesh.Scene) else 1
    total_vol_cm3 = sum(m.volume for m in placed_meshes.values()) / 1000.0
    print(
        f"  [OK] {out_path.name:<36} parts={len(names):2d} (3MF geoms={n_geoms:2d})  "
        f"solid={total_vol_cm3:5.1f} cm^3 (~{total_vol_cm3 * 1.27:5.1f} g solid)  "
        f"size={out_path.stat().st_size // 1024} KB"
    )


def main() -> int:
    THREEMF_DIR.mkdir(parents=True, exist_ok=True)
    print("=== Building 3 Bambu Studio production plates (A1 mini 180x180 mm) ===")

    _verify_and_write_plate(
        THREEMF_DIR / "amr_plate1_tub.3mf",
        "AMR Plate 1 - Lower Tub",
        [("exo_lower_tub", "exo_lower_tub.stl", 90.0, 90.0, 0.0)],
    )

    _verify_and_write_plate(
        THREEMF_DIR / "amr_plate2_deck.3mf",
        "AMR Plate 2 - Upper Deck",
        [("exo_upper_deck", "exo_upper_deck.stl", 90.0, 90.0, 0.0)],
    )

    _verify_and_write_plate(
        THREEMF_DIR / "amr_plate3_crown_cam_shims.3mf",
        "AMR Plate 3 - Crown + Cam V2 + 6x Shims",
        [
            ("exo_lidar_crown", "exo_lidar_crown.stl", 90.0, 110.0, 0.0),
            ("camera_v2_mount", "camera_v2_mount.stl", 48.0, 26.0, 90.0),
            ("exo_no23_shim_8mm_1", "exo_no23_shim_8mm.stl", 98.0, 18.0, 0.0),
            ("exo_no23_shim_8mm_2", "exo_no23_shim_8mm.stl", 120.0, 18.0, 0.0),
            ("exo_no23_shim_8mm_3", "exo_no23_shim_8mm.stl", 142.0, 18.0, 0.0),
            ("exo_no23_shim_8mm_4", "exo_no23_shim_8mm.stl", 98.0, 36.0, 0.0),
            ("exo_no23_shim_8mm_5", "exo_no23_shim_8mm.stl", 120.0, 36.0, 0.0),
            ("exo_no23_shim_8mm_6", "exo_no23_shim_8mm.stl", 142.0, 36.0, 0.0),
        ],
    )
    print("ALL 3 PRODUCTION PLATES VERIFIED.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
