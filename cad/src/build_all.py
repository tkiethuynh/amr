#!/usr/bin/env python3
"""Build, B-Rep verify, export (STEP + STL), and headless-render all AMR CAD artifacts.

Run inside Docker (`amr-build123d-mcp:latest`):
  docker run --rm -u 1001:1001 -e HOME=/tmp \
    -v /home/ubuntu/ws:/home/ubuntu/ws -w /home/ubuntu/ws/amr \
    --entrypoint python3 amr-build123d-mcp:latest \
    -u cad/src/build_all.py
"""

from __future__ import annotations

import math
import sys
import tempfile
from pathlib import Path
from typing import Iterable

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

import build123d as b3d
import vtk
from build123d_mcp.tools.render import _ensure_display
from PIL import Image, ImageDraw

from cad.src import params as p
from cad.src.camera_mounts import make_camera_v2_mount, make_realsense_d435i_mount
from cad.src.stock_chassis import (
    make_stock_acrylic_plate_no2,
    make_stock_hardware_refs,
    make_stock_kit_assembly,
    make_stock_metal_base_no1,
)
from cad.src.upper_decks import (
    make_deck1_plate,
    make_deck2_plate,
    make_deck3_plate,
    make_full_amr_assembly,
    make_standoffs_and_electronics_refs,
)
from cad.src.wifi_mount import make_wifi_t2u_mount

CAD_DIR = REPO_ROOT / "cad"
STEP_DIR = CAD_DIR / "step"
STL_DIR = CAD_DIR / "stl"
RENDERS_DIR = CAD_DIR / "renders"

STEEL_DENSITY_G_CM3 = 7.85
PETG_DENSITY_G_CM3 = 1.27


def _overlap_volume(a: b3d.Shape, b: b3d.Shape, tol: float = 1e-4) -> float:
    bba = a.bounding_box()
    bbb = b.bounding_box()
    if (
        bba.max.X <= bbb.min.X + tol
        or bbb.max.X <= bba.min.X + tol
        or bba.max.Y <= bbb.min.Y + tol
        or bbb.max.Y <= bba.min.Y + tol
        or bba.max.Z <= bbb.min.Z + tol
        or bbb.max.Z <= bba.min.Z + tol
    ):
        return 0.0
    inter = a & b
    return float(sum(s.volume for s in inter.solids()))


def _assert_no_overlap(name_a: str, shape_a: b3d.Shape, name_b: str, shape_b: b3d.Shape, tol: float = 1e-3) -> None:
    vol = _overlap_volume(shape_a, shape_b)
    if vol > tol:
        raise AssertionError(f"B-Rep interference: {name_a} intersects {name_b} by {vol:.4f} mm^3 (tol={tol})")


def _assert_dist_at_least(desc: str, d_actual: float, d_min: float) -> None:
    if d_actual + 1e-6 < d_min:
        raise AssertionError(f"Clearance violation [{desc}]: {d_actual:.3f} mm < required {d_min:.3f} mm")


def verify_all_geometry() -> dict[str, b3d.Part]:
    """Run B-Rep validity, Bambu A1 mini bed-fit, dual-camera interference, and wall-margin checks."""
    print("=== 1. Building & validating individual B-Rep parts ===")
    parts = {
        "stock_metal_base_no1": make_stock_metal_base_no1(z_offset=0.0),
        "stock_acrylic_plate_no2": make_stock_acrylic_plate_no2(z_offset=0.0),
        "deck1_plate": make_deck1_plate(z_offset=0.0),
        "deck2_plate": make_deck2_plate(z_offset=0.0),
        "deck3_plate": make_deck3_plate(z_offset=0.0),
        "camera_v2_mount": make_camera_v2_mount(z_offset=0.0),
        "realsense_d435i_mount": make_realsense_d435i_mount(z_offset=0.0),
        "wifi_t2u_mount": make_wifi_t2u_mount(z_offset=0.0),
    }

    for name, part in parts.items():
        if not part.is_valid:
            raise AssertionError(f"Invalid B-Rep solid: {name}")
        bb = part.bounding_box()
        density = STEEL_DENSITY_G_CM3 if "metal" in name else (1.19 if "acrylic" in name else PETG_DENSITY_G_CM3)
        mass_g = (part.volume / 1000.0) * density
        print(
            f"  [OK] {name:<24} vol={part.volume:8.1f} mm^3  est_mass={mass_g:5.1f} g  "
            f"bbox=[{bb.min.X:6.1f}..{bb.max.X:6.1f}] x [{bb.min.Y:6.1f}..{bb.max.Y:6.1f}] x [{bb.min.Z:4.1f}..{bb.max.Z:4.1f}]"
        )
        if name.startswith("deck") or name.endswith("_mount"):
            if bb.size.X > 180.0 or bb.size.Y > 180.0 or bb.size.Z > 180.0:
                raise AssertionError(f"{name} exceeds Bambu Lab A1 mini 180x180x180 bed: {bb.size}")
        if name.startswith("deck") and abs(bb.size.Z - p.DECK_T) > 1e-4:
            raise AssertionError(f"{name} thickness {bb.size.Z:.3f} != {p.DECK_T}")

    bb_no1 = parts["stock_metal_base_no1"].bounding_box()
    if abs(bb_no1.size.Z - p.NO1_THICKNESS) > 1e-4:
        raise AssertionError(f"NO. 1 base thickness {bb_no1.size.Z:.3f} != flat {p.NO1_THICKNESS}")

    print("\n=== 2. Running 3D B-Rep interference checks (Pi Cam V2 + RealSense D435i, steer 0 / +/-25.2 deg) ===")
    no1_asm = make_stock_metal_base_no1(z_offset=p.NO1_Z_BOT)
    d1_asm = make_deck1_plate(z_offset=p.DECK1_Z_BOT)
    d2_asm = make_deck2_plate(z_offset=p.DECK2_Z_BOT)
    d3_asm = make_deck3_plate(z_offset=p.DECK3_Z_BOT)

    elec_picam = make_standoffs_and_electronics_refs(camera_mode="pi_cam_v2")
    elec_d435 = make_standoffs_and_electronics_refs(camera_mode="realsense_d435i")
    standoffs_d0_d1 = {k: v for k, v in elec_picam.items() if k.startswith("standoff_d0_d1_")}

    for steer_deg in (0.0, 25.2, -25.2):
        hw = make_stock_hardware_refs(steer_deg=steer_deg)
        for sk, st in standoffs_d0_d1.items():
            for hk, h_shape in hw.items():
                if hk in ("rear_axle", "kingpin_left", "kingpin_right", "bumper_carrier", "foam_bumper", "front_tie_rod"):
                    continue
                _assert_no_overlap(f"{sk}@steer{steer_deg}", st, hk, h_shape)

        for dk_name, dk_shape in (("Deck1", d1_asm), ("Deck2", d2_asm), ("Deck3", d3_asm)):
            for hk, h_shape in hw.items():
                _assert_no_overlap(f"{dk_name}@steer{steer_deg}", dk_shape, hk, h_shape)

        for hk in ("front_wheel_left", "front_wheel_right", "servo_body", "servo_horn", "battery_3s"):
            _assert_no_overlap(f"NO1@steer{steer_deg}", no1_asm, hk, hw[hk])

    # Pairwise checks across ALL Deck 1/2/3 electronics & standoffs for BOTH camera configurations
    for mode, elec in (("pi_cam_v2", elec_picam), ("realsense_d435i", elec_d435)):
        for dk_name, dk_shape in (("Deck1", d1_asm), ("Deck2", d2_asm), ("Deck3", d3_asm)):
            for ek, e_shape in elec.items():
                _assert_no_overlap(f"{mode}:{dk_name}", dk_shape, ek, e_shape)

        keys = list(elec.keys())
        for i, ka in enumerate(keys):
            for kb in keys[i + 1 :]:
                _assert_no_overlap(f"{mode}:{ka}", elec[ka], kb, elec[kb])

        jetson_bb = elec["jetson_nano_2gb"].bounding_box()
        lidar_bb = elec["rplidar_a1m8"].bounding_box()
        cam_bb = elec["camera"].bounding_box()
        z_gap_lidar_jetson = lidar_bb.min.Z - jetson_bb.max.Z
        z_gap_d3_jetson = d3_asm.bounding_box().min.Z - jetson_bb.max.Z
        z_gap_cam_scan = (p.DECK3_Z_BOT + p.DECK_T + p.LIDAR_RISER_H + 24.0) - cam_bb.max.Z
        _assert_dist_at_least(f"{mode}: RPLIDAR tail above Jetson heatsink", z_gap_lidar_jetson, 2.5)
        _assert_dist_at_least(f"{mode}: Deck 3 underside above Jetson heatsink", z_gap_d3_jetson, 5.0)
        _assert_dist_at_least(f"{mode}: Camera below LiDAR scan plane (Z=194)", z_gap_cam_scan, 45.0)

        wifi_bb = elec["wifi_t2u_plus"].bounding_box()
        _assert_dist_at_least(f"{mode}: Wi-Fi T2U Plus below LiDAR scan plane (Z=194)", 194.0 - wifi_bb.max.Z, 50.0)
        if wifi_bb.max.X > 132.0:
            raise AssertionError(f"{mode}: Wi-Fi T2U Plus front {wifi_bb.max.X:.2f} mm > 132.0 mm limit")
        if abs(wifi_bb.min.Y) > 85.0:
            raise AssertionError(f"{mode}: Wi-Fi T2U Plus outer Y {wifi_bb.min.Y:.2f} mm exceeds -85.0 mm envelope")

    print("  [OK] Zero 3D B-Rep interference in BOTH Pi Camera V2 & RealSense D435i builds (steer 0 / +/-25.2 deg)")
    print(f"  [OK] Pi Cam V2 below scan plane = {(194.0 - elec_picam['camera'].bounding_box().max.Z):.2f} mm")
    print(f"  [OK] RealSense D435i below scan plane = {(194.0 - elec_d435['camera'].bounding_box().max.Z):.2f} mm")
    print(f"  [OK] Wi-Fi T2U Plus below scan plane = {(194.0 - elec_picam['wifi_t2u_plus'].bounding_box().max.Z):.2f} mm")

    print("\n=== 3. Checking minimum hole/cutout wall margins (>= 2.0 mm) ===")
    no34_cx, no34_cy = p.NO34_DECK1_CENTER
    no34_x_min = no34_cx - p.NO34_CUTOUT_L / 2.0
    no34_x_max = no34_cx + p.NO34_CUTOUT_L / 2.0
    no34_y_min = no34_cy - p.NO34_CUTOUT_W / 2.0
    margins = {
        "Deck1_NO34_to_outer_Y_edge": p.PLATE_HALF_W - abs(no34_y_min),
        "Deck1_NO34_to_front_gearbox_standoff_OD": no34_x_min - (35.0 + p.STANDOFF_OD / 2.0),
        "Deck1_NO34_to_mid_standoff_OD": (73.9 - p.STANDOFF_OD / 2.0) - no34_x_max,
        "Deck1_NO34_to_LMD_right_Y": (p.LMD_RIGHT_CENTER[1] - p.LMD_WID_Y / 2.0) - (no34_cy + p.NO34_CUTOUT_W / 2.0),
        "Deck1_Pico_rear_X_wall": min(x for x, _ in p.PICO_MOUNT_HOLES) - p.M2_HOLE_D / 2.0 - p.PLATE_X_MIN,
        "Deck1_Pico_to_rear_slot": (p.DECK1_REAR_SLOT[0] - p.DECK1_REAR_SLOT[2] / 2.0) - (p.PICO_CENTER[0] + p.PICO_WID_X / 2.0),
        "Deck1_IMU_to_rear_slot_Y": abs(p.IMU_CENTER[1] + p.IMU_LEN_Y / 2.0) - p.DECK1_REAR_SLOT[3] / 2.0,
        "Deck1_LMD_slot_to_rear_slot_X": (p.LMD_SLOT_XS[0] - p.LMD_SLOT_LEN / 2.0) - (p.DECK1_REAR_SLOT[0] + p.DECK1_REAR_SLOT[2] / 2.0),
        "Deck1_LMD_slot_to_front_slot_X": (p.DECK1_FRONT_SLOT[0] - p.DECK1_FRONT_SLOT[2] / 2.0) - (p.LMD_SLOT_XS[1] + p.LMD_SLOT_LEN / 2.0),
        "Deck1_nose_110_hole_X_wall": 117.0 - (110.0 + p.M3_HOLE_D / 2.0),
        "Deck1_outer_44_hole_Y_wall": p.PLATE_HALF_W - (44.0 + p.M3_HOLE_D / 2.0),
        "Deck2_Jetson_slot_Y_wall": p.PLATE_HALF_W - (p.JETSON_SLOT_Y_MID + p.JETSON_SLOT_LEN / 2.0),
        "Deck2_Cam_tripod_to_front_edge": p.DECK2_X_MAX - (p.CAM_BAY_TRIPOD_HOLE[0] + p.TRIPOD_1_4_20_D / 2.0),
        "Deck2_Cam_tripod_to_front_M3": (p.CAM_BAY_FRONT_M3[1][1] - p.M3_HOLE_D / 2.0) - p.TRIPOD_1_4_20_D / 2.0,
        "Deck2_Cam_rear_M3_to_FFC_slot": (p.CAM_BAY_REAR_M3[0][0] - p.M3_HOLE_D / 2.0) - (p.CAM_FFC_SLOT[0] + p.CAM_FFC_SLOT[2] / 2.0),
        "Deck2_WiFi_M3_to_outer_Y_edge": p.PLATE_HALF_W - (abs(p.WIFI_MOUNT_HOLES[0][1]) + p.M3_HOLE_D / 2.0),
        "Deck2_WiFi_rear_M3_to_standoff_OD": (103.0 - p.STANDOFF_OD / 2.0) - (p.WIFI_MOUNT_HOLES[0][0] + p.M3_HOLE_D / 2.0),
        "Deck2_WiFi_front_M3_to_standoff_OD": (p.WIFI_MOUNT_HOLES[1][0] - p.M3_HOLE_D / 2.0) - (103.0 + p.STANDOFF_OD / 2.0),
        "Deck3_keyhole_rear_X_wall": (p.LIDAR_MOTOR_CX - p.LIDAR_MOTOR_D / 2.0) - p.PLATE_X_MIN,
        "Deck3_keyhole_to_rear_M25_web": math.hypot(1.0 - p.LIDAR_MOTOR_CX, 20.0) - (p.LIDAR_MOTOR_D / 2.0) - (p.M25_HOLE_D / 2.0),
    }
    for m_name, val in margins.items():
        _assert_dist_at_least(m_name, val, 2.0)
        print(f"  [OK] {m_name:<42} = {val:5.2f} mm (>= 2.00 mm)")

    return parts


def export_cad_files(
    parts: dict[str, b3d.Part],
    stock_asm: b3d.Compound,
    full_asm_picam: b3d.Compound,
    full_asm_d435: b3d.Compound,
) -> None:
    """Export STEP and binary STL deliverables."""
    print("\n=== 4. Exporting STEP and STL files ===")
    STEP_DIR.mkdir(parents=True, exist_ok=True)
    STL_DIR.mkdir(parents=True, exist_ok=True)

    for name, part in parts.items():
        step_path = STEP_DIR / f"{name}.step"
        b3d.export_step(part, str(step_path))
        print(f"  STEP -> {step_path.relative_to(REPO_ROOT)} ({step_path.stat().st_size // 1024} KB)")

        if name != "stock_acrylic_plate_no2":
            stl_path = STL_DIR / f"{name}.stl"
            b3d.export_stl(part, str(stl_path), tolerance=0.005, angular_tolerance=0.1, ascii_format=False)
            print(f"  STL  -> {stl_path.relative_to(REPO_ROOT)} ({stl_path.stat().st_size // 1024} KB)")

    for name, asm in (
        ("stock_kit_assembly", stock_asm),
        ("full_amr_assembly", full_asm_picam),
        ("full_amr_realsense_assembly", full_asm_d435),
    ):
        step_path = STEP_DIR / f"{name}.step"
        b3d.export_step(asm, str(step_path))
        print(f"  STEP -> {step_path.relative_to(REPO_ROOT)} ({step_path.stat().st_size // 1024} KB)")


def _flatten_colored_shapes(shape: b3d.Shape) -> list[tuple[b3d.Shape, tuple[float, float, float], float]]:
    """Flatten Compound hierarchy into world-transformed leaf shapes preserving color and alpha."""
    out: list[tuple[b3d.Shape, tuple[float, float, float], float]] = []
    default_rgb = (0.75, 0.78, 0.82)

    def walk(
        node: b3d.Shape,
        parent_loc: b3d.Location,
        inherited_rgb: tuple[float, float, float],
        inherited_alpha: float,
    ) -> None:
        rgb = inherited_rgb
        alpha = inherited_alpha
        if getattr(node, "color", None) is not None:
            tup = tuple(node.color)
            rgb = (float(tup[0]), float(tup[1]), float(tup[2]))
            if len(tup) >= 4:
                alpha = float(tup[3])
        children = getattr(node, "children", None)
        if children:
            node_loc = node.location if node.location is not None else b3d.Location()
            next_loc = parent_loc * node_loc
            for ch in children:
                walk(ch, next_loc, rgb, alpha)
        else:
            leaf_world = parent_loc * node
            out.append((leaf_world, rgb, alpha))

    walk(shape, b3d.Location(), default_rgb, 1.0)
    return out


def _render_vtk_scene(
    shapes: Iterable[tuple[b3d.Shape, tuple[float, float, float] | None, float]],
    out_png: Path,
    cam_dir: tuple[float, float, float],
    view_up: tuple[float, float, float],
    size: tuple[int, int] = (1200, 900),
    parallel: bool = False,
    zoom: float = 1.08,
) -> None:
    """Render B-Rep solids with VTK offscreen renderer + crisp feature edges."""
    _ensure_display()

    renderer = vtk.vtkRenderer()
    renderer.SetBackground(0.97, 0.97, 0.98)

    key_light = vtk.vtkLight()
    key_light.SetPosition(1.5, -1.2, 2.0)
    key_light.SetIntensity(0.85)
    renderer.AddLight(key_light)

    win = vtk.vtkRenderWindow()
    win.SetOffScreenRendering(1)
    win.SetSize(*size)
    win.AddRenderer(renderer)

    min_pts = [1e9, 1e9, 1e9]
    max_pts = [-1e9, -1e9, -1e9]

    for root_shape, override_rgb, override_alpha in shapes:
        for leaf, leaf_rgb, leaf_alpha in _flatten_colored_shapes(root_shape):
            rgb = override_rgb if override_rgb is not None else leaf_rgb
            alpha = override_alpha if override_rgb is not None else leaf_alpha
            verts, tris = leaf.tessellate(0.08, 0.2)
            if not verts or not tris:
                continue

            pts = vtk.vtkPoints()
            for v in verts:
                pts.InsertNextPoint(v.X, v.Y, v.Z)
                min_pts[0] = min(min_pts[0], v.X)
                min_pts[1] = min(min_pts[1], v.Y)
                min_pts[2] = min(min_pts[2], v.Z)
                max_pts[0] = max(max_pts[0], v.X)
                max_pts[1] = max(max_pts[1], v.Y)
                max_pts[2] = max(max_pts[2], v.Z)

            cells = vtk.vtkCellArray()
            for tri in tris:
                cells.InsertNextCell(3)
                cells.InsertCellPoint(tri[0])
                cells.InsertCellPoint(tri[1])
                cells.InsertCellPoint(tri[2])

            poly = vtk.vtkPolyData()
            poly.SetPoints(pts)
            poly.SetPolys(cells)

            normals = vtk.vtkPolyDataNormals()
            normals.SetInputData(poly)
            normals.ComputePointNormalsOn()
            normals.SplittingOn()
            normals.SetFeatureAngle(35.0)
            normals.ConsistencyOn()
            normals.AutoOrientNormalsOn()
            normals.Update()

            mapper = vtk.vtkPolyDataMapper()
            mapper.SetInputData(normals.GetOutput())

            actor = vtk.vtkActor()
            actor.SetMapper(mapper)
            prop = actor.GetProperty()
            prop.SetColor(*rgb)
            prop.SetOpacity(alpha)
            prop.SetAmbient(0.32)
            prop.SetDiffuse(0.68)
            prop.SetSpecular(0.18)
            prop.SetSpecularPower(20.0)
            renderer.AddActor(actor)

            fe = vtk.vtkFeatureEdges()
            fe.SetInputData(poly)
            fe.BoundaryEdgesOn()
            fe.FeatureEdgesOn()
            fe.SetFeatureAngle(35.0)
            fe.ManifoldEdgesOff()
            fe.NonManifoldEdgesOff()
            fe.ColoringOff()
            fe_mapper = vtk.vtkPolyDataMapper()
            fe_mapper.SetInputConnection(fe.GetOutputPort())
            fe_actor = vtk.vtkActor()
            fe_actor.SetMapper(fe_mapper)
            fe_actor.GetProperty().SetColor(0.12, 0.12, 0.14)
            fe_actor.GetProperty().SetLineWidth(1.0)
            fe_actor.GetProperty().SetOpacity(0.50)
            renderer.AddActor(fe_actor)

    cx = 0.5 * (min_pts[0] + max_pts[0])
    cy = 0.5 * (min_pts[1] + max_pts[1])
    cz = 0.5 * (min_pts[2] + max_pts[2])
    diag = math.sqrt((max_pts[0] - min_pts[0]) ** 2 + (max_pts[1] - min_pts[1]) ** 2 + (max_pts[2] - min_pts[2]) ** 2)

    cam = renderer.GetActiveCamera()
    cam.SetParallelProjection(1 if parallel else 0)
    cam.SetFocalPoint(cx, cy, cz)
    d = math.hypot(math.hypot(cam_dir[0], cam_dir[1]), cam_dir[2]) or 1.0
    dist = max(diag * 1.8, 120.0)
    cam.SetPosition(cx + dist * cam_dir[0] / d, cy + dist * cam_dir[1] / d, cz + dist * cam_dir[2] / d)
    cam.SetViewUp(*view_up)
    renderer.ResetCamera()
    cam.Zoom(zoom)
    renderer.ResetCameraClippingRange()

    win.Render()
    w2i = vtk.vtkWindowToImageFilter()
    w2i.SetInput(win)
    w2i.Update()

    out_png.parent.mkdir(parents=True, exist_ok=True)
    writer = vtk.vtkPNGWriter()
    writer.SetFileName(str(out_png))
    writer.SetInputConnection(w2i.GetOutputPort())
    writer.Write()


def render_views(
    parts: dict[str, b3d.Part],
    stock_asm: b3d.Compound,
    full_asm_picam: b3d.Compound,
    full_asm_d435: b3d.Compound,
) -> None:
    """Render stock kit, Pi Cam V2 & RealSense D435i assemblies, Deck 1 layout, and printable sheet."""
    print("\n=== 5. Rendering PNG views ===")
    RENDERS_DIR.mkdir(parents=True, exist_ok=True)

    _render_vtk_scene(
        [(stock_asm, None, 1.0)],
        RENDERS_DIR / "stock_kit_iso.png",
        cam_dir=(1.1, -1.25, 0.85),
        view_up=(0.0, 0.0, 1.0),
        zoom=1.18,
    )

    _render_vtk_scene(
        [(full_asm_picam, None, 1.0)],
        RENDERS_DIR / "full_amr_iso.png",
        cam_dir=(1.05, -1.20, 0.78),
        view_up=(0.0, 0.0, 1.0),
        zoom=1.15,
    )

    _render_vtk_scene(
        [(full_asm_d435, None, 1.0)],
        RENDERS_DIR / "full_amr_realsense_iso.png",
        cam_dir=(1.05, -1.20, 0.78),
        view_up=(0.0, 0.0, 1.0),
        zoom=1.15,
    )

    _render_vtk_scene(
        [(full_asm_picam, None, 1.0)],
        RENDERS_DIR / "full_amr_side.png",
        cam_dir=(0.0, -1.0, 0.08),
        view_up=(0.0, 0.0, 1.0),
        parallel=True,
        zoom=1.08,
    )

    _render_vtk_scene(
        [(full_asm_picam, None, 1.0)],
        RENDERS_DIR / "full_amr_top.png",
        cam_dir=(0.0, 0.0, 1.0),
        view_up=(0.0, 1.0, 0.0),
        parallel=True,
        zoom=1.10,
    )

    # Close-up Deck 1 electronics layout preview
    d1_plate = make_deck1_plate(z_offset=p.DECK1_Z_BOT)
    elec = make_standoffs_and_electronics_refs(camera_mode="pi_cam_v2")
    d1_items = [
        d1_plate,
        elec["pico"],
        elec["imu_mpu6050"],
        elec["lmd_left"],
        elec["lmd_right"],
        elec["buck1"],
        elec["buck2"],
        elec["switch_no34"],
    ]
    _render_vtk_scene(
        [(item, None, 1.0) for item in d1_items],
        RENDERS_DIR / "deck1_layout_top.png",
        cam_dir=(0.65, -0.75, 1.15),
        view_up=(0.0, 0.0, 1.0),
        zoom=1.20,
    )

    # Composite printable 3x2 sheet: Decks 1-3 + Camera/Wi-Fi mounts
    with tempfile.TemporaryDirectory() as tmp:
        specs = [
            ("Deck 1 (Drivers / Pico / IMU / NO.34)", "deck1_plate", (0.0, 0.0, 1.0), (0.0, 1.0, 0.0), 1.08),
            ("Deck 2 (Jetson 2GB / Cam / Wi-Fi)", "deck2_plate", (0.0, 0.0, 1.0), (0.0, 1.0, 0.0), 1.08),
            ("Deck 3 (RPLIDAR A1 Bridge)", "deck3_plate", (0.0, 0.0, 1.0), (0.0, 1.0, 0.0), 1.08),
            ("Pi Cam V2 Mount", "camera_v2_mount", (1.0, -1.0, 0.9), (0.0, 0.0, 1.0), 0.96),
            ("RealSense D435i Brace", "realsense_d435i_mount", (1.0, -1.0, 0.9), (0.0, 0.0, 1.0), 0.96),
            ("Wi-Fi T2U Plus Cradle", "wifi_t2u_mount", (1.0, -1.0, 0.9), (0.0, 0.0, 1.0), 0.96),
        ]
        panels: list[tuple[str, Path]] = []
        for idx, (label, part_key, cdir, vup, zm) in enumerate(specs):
            p_png = Path(tmp) / f"panel_{idx}.png"
            _render_vtk_scene(
                [(parts[part_key], None, 1.0)],
                p_png,
                cam_dir=cdir,
                view_up=vup,
                size=(600, 420),
                parallel=(cdir == (0.0, 0.0, 1.0)),
                zoom=zm,
            )
            panels.append((label, p_png))

        sheet = Image.new("RGB", (1800, 920), (247, 247, 250))
        draw = ImageDraw.Draw(sheet)
        for i, (label, p_png) in enumerate(panels):
            col = i % 3
            row = i // 3
            x0, y0 = col * 600, row * 460
            im = Image.open(p_png).convert("RGB")
            sheet.paste(im, (x0, y0 + 36))
            draw.text((x0 + 18, y0 + 10), label, fill=(25, 25, 30))
        sheet.save(RENDERS_DIR / "printable_decks_top.png")

    for png in sorted(RENDERS_DIR.glob("*.png")):
        im = Image.open(png)
        print(f"  PNG  -> {png.relative_to(REPO_ROOT)} ({im.size[0]}x{im.size[1]}, {png.stat().st_size // 1024} KB)")


def main() -> int:
    parts = verify_all_geometry()
    stock_asm = make_stock_kit_assembly(steer_deg=0.0)
    full_asm_picam = make_full_amr_assembly(steer_deg=0.0, camera_mode="pi_cam_v2")
    full_asm_d435 = make_full_amr_assembly(steer_deg=0.0, camera_mode="realsense_d435i")
    export_cad_files(parts, stock_asm, full_asm_picam, full_asm_d435)
    render_views(parts, stock_asm, full_asm_picam, full_asm_d435)
    print("\nALL CHECKS, EXPORTS & RENDERS SUCCEEDED.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
