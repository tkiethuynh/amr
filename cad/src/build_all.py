#!/usr/bin/env python3
"""Build, B-Rep verify, export (STEP + STL), and headless-render all v2 Exo-Cage AMR artifacts.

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
from cad.src.exo_chassis import (
    make_exo_electronics_refs,
    make_exo_lidar_crown,
    make_exo_lower_tub,
    make_exo_rear_spacer_27mm,
    make_exo_upper_deck,
    make_full_amr_assembly,
)
from cad.src.stock_chassis import (
    make_stock_acrylic_plate_no2,
    make_stock_hardware_refs,
    make_stock_kit_assembly,
    make_stock_metal_base_no1,
)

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
    """Run B-Rep validity, Bambu A1 mini bed-fit, dual-camera interference & wall-margin checks."""
    print("=== 1. Building & validating individual B-Rep parts ===")
    parts = {
        "stock_metal_base_no1": make_stock_metal_base_no1(z_offset=0.0),
        "stock_acrylic_plate_no2": make_stock_acrylic_plate_no2(z_offset=0.0),
        "exo_lower_tub": make_exo_lower_tub(z_offset=0.0),
        "exo_upper_deck": make_exo_upper_deck(z_offset=0.0),
        "exo_lidar_crown": make_exo_lidar_crown(z_offset=0.0),
        "exo_rear_spacer_27mm": make_exo_rear_spacer_27mm(z_offset=0.0),
        "camera_v2_mount": make_camera_v2_mount(z_offset=0.0),
        "realsense_d435i_mount": make_realsense_d435i_mount(z_offset=0.0),
    }

    printable_names = {
        "exo_lower_tub",
        "exo_upper_deck",
        "exo_lidar_crown",
        "exo_rear_spacer_27mm",
        "camera_v2_mount",
        "realsense_d435i_mount",
    }

    for name, part in parts.items():
        if not part.is_valid:
            raise AssertionError(f"Invalid B-Rep solid: {name}")
        bb = part.bounding_box()
        density = STEEL_DENSITY_G_CM3 if "metal" in name else (1.19 if "acrylic" in name else PETG_DENSITY_G_CM3)
        mass_g = (part.volume / 1000.0) * density
        print(
            f"  [OK] {name:<25} vol={part.volume:8.1f} mm^3  est_mass={mass_g:5.1f} g  "
            f"size=({bb.size.X:5.1f} x {bb.size.Y:5.1f} x {bb.size.Z:4.1f})"
        )
        if name in printable_names:
            if abs(bb.min.Z) > 1e-4:
                raise AssertionError(f"{name} bottom Z = {bb.min.Z:.3f} != 0.0 (not flat on build plate)")
            if bb.size.X > 180.0 or bb.size.Y > 180.0 or bb.size.Z > 180.0:
                raise AssertionError(f"{name} exceeds Bambu Lab A1 mini 180x180x180 bed: {bb.size}")

    bb_no1 = parts["stock_metal_base_no1"].bounding_box()
    if abs(bb_no1.size.Z - p.NO1_THICKNESS) > 1e-4:
        raise AssertionError(f"NO. 1 base thickness {bb_no1.size.Z:.3f} != flat {p.NO1_THICKNESS}")

    print("\n=== 2. Running 3D B-Rep interference checks (Pi Cam V2 + RealSense D435i, steer 0 / +/-25.2 deg) ===")
    no1_asm = make_stock_metal_base_no1(z_offset=p.NO1_Z_BOT)
    tub_asm = make_exo_lower_tub(z_offset=p.EXO_LOWER_Z_BOT)
    upper_asm = make_exo_upper_deck(z_offset=p.EXO_UPPER_Z_BOT)
    crown_asm = make_exo_lidar_crown(z_offset=p.EXO_CROWN_Z_BOT)

    elec_picam = make_exo_electronics_refs(camera_mode="pi_cam_v2")
    elec_d435 = make_exo_electronics_refs(camera_mode="realsense_d435i")
    anchors = {k: v for k, v in elec_picam.items() if k.startswith(("spacer_rear_", "standoff_no23_"))}

    for steer_deg in (0.0, 25.2, -25.2):
        hw = make_stock_hardware_refs(steer_deg=steer_deg)
        for ak, a_shape in anchors.items():
            for hk, h_shape in hw.items():
                if hk in ("rear_axle", "kingpin_left", "kingpin_right", "bumper_carrier", "foam_bumper", "front_tie_rod"):
                    continue
                _assert_no_overlap(f"{ak}@steer{steer_deg}", a_shape, hk, h_shape)

        for shell_name, shell_shape in (
            ("exo_lower_tub", tub_asm),
            ("exo_upper_deck", upper_asm),
            ("exo_lidar_crown", crown_asm),
            ("dc5521_charge_jack", elec_picam["dc5521_charge_jack"]),
        ):
            for hk, h_shape in hw.items():
                _assert_no_overlap(f"{shell_name}@steer{steer_deg}", shell_shape, hk, h_shape)

        for hk in (
            "rear_wheel_left",
            "rear_wheel_right",
            "front_wheel_left",
            "front_wheel_right",
            "motor_can_left",
            "motor_can_right",
            "servo_body",
            "servo_horn",
            "battery_3s",
            "sector_plate_left",
            "sector_plate_right",
        ):
            _assert_no_overlap(f"NO1@steer{steer_deg}", no1_asm, hk, hw[hk])

        for side in ("left", "right"):
            _assert_no_overlap(
                f"sector_{side}@steer{steer_deg}", hw[f"sector_plate_{side}"], f"front_wheel_{side}", hw[f"front_wheel_{side}"]
            )

    for mode, elec in (("pi_cam_v2", elec_picam), ("realsense_d435i", elec_d435)):
        for shell_name, shell_shape in (
            ("exo_lower_tub", tub_asm),
            ("exo_upper_deck", upper_asm),
            ("exo_lidar_crown", crown_asm),
        ):
            for ek, e_shape in elec.items():
                _assert_no_overlap(f"{mode}:{shell_name}", shell_shape, ek, e_shape)

        keys = list(elec.keys())
        for i, ka in enumerate(keys):
            for kb in keys[i + 1 :]:
                _assert_no_overlap(f"{mode}:{ka}", elec[ka], kb, elec[kb])

        jetson_bb = elec["jetson_nano_2gb"].bounding_box()
        lidar_bb = elec["rplidar_a1m8"].bounding_box()
        cam_bb = elec["camera"].bounding_box()
        wifi_bb = elec["wifi_t2u_plus"].bounding_box()
        stc_bb = elec["lidar_usb_adapter"].bounding_box()
        lmd_bb = elec["lmd_left"].bounding_box()

        _assert_dist_at_least(f"{mode}: LM18200 top below exo_upper_deck", p.EXO_UPPER_Z_BOT - lmd_bb.max.Z, 1.0)
        _assert_dist_at_least(f"{mode}: Jetson top below exo_lidar_crown", p.EXO_CROWN_Z_BOT - jetson_bb.max.Z, 2.5)
        _assert_dist_at_least(
            f"{mode}: Camera below LiDAR scan plane ({p.LIDAR_SCAN_Z:.1f})", p.LIDAR_SCAN_Z - cam_bb.max.Z, 30.0
        )
        _assert_dist_at_least(
            f"{mode}: Wi-Fi T2U rear inside tires (-32.5)", wifi_bb.min.X - (-p.WHEEL_D / 2.0), 3.0
        )
        _assert_dist_at_least(
            f"{mode}: Wi-Fi T2U antenna behind exo_lidar_crown",
            p.EXO_CROWN_X_MIN - (p.T2U_HINGE_CX + p.T2U_ANT_BASE_D / 2.0),
            5.0,
        )
        _assert_dist_at_least(f"{mode}: Wi-Fi T2U above exo_upper_deck", wifi_bb.min.Z - p.EXO_UPPER_Z_TOP, 5.0)
        if wifi_bb.min.Y < -3.0 or wifi_bb.max.Y > 18.5:
            raise AssertionError(f"{mode}: Wi-Fi T2U Y span [{wifi_bb.min.Y:.1f}..{wifi_bb.max.Y:.1f}] outside J10 clear lane")
        _assert_dist_at_least(
            f"{mode}: STC-A0317-R01 below RPLIDAR teardrop ({p.LIDAR_BASE_Z + p.LIDAR_LEG_H:.1f})",
            (p.LIDAR_BASE_Z + p.LIDAR_LEG_H) - stc_bb.max.Z,
            12.0,
        )
        _assert_dist_at_least(
            f"{mode}: STC-A0317-R01 below LiDAR scan plane ({p.LIDAR_SCAN_Z:.1f})",
            p.LIDAR_SCAN_Z - stc_bb.max.Z,
            35.0,
        )
        if lidar_bb.max.Z > 195.0:
            raise AssertionError(f"{mode}: Overall turret top Z = {lidar_bb.max.Z:.2f} mm > 195.0 mm")

    wifi_bb0 = elec_picam["wifi_t2u_plus"].bounding_box()
    stc_bb0 = elec_picam["lidar_usb_adapter"].bounding_box()
    ant_r_at_scan = p.T2U_ANT_BASE_D / 2.0 - (
        (p.T2U_ANT_BASE_D - p.T2U_ANT_TIP_D) / 2.0
    ) * ((p.LIDAR_SCAN_Z - (p.EXO_UPPER_Z_TOP + p.JETSON_STANDOFF_H + p.T2U_PORT_Z_OFFSET)) / p.T2U_ANT_TOTAL_H)
    ant_dist = math.hypot(p.LIDAR_CX - p.T2U_HINGE_CX, 0.0 - p.T2U_PORT_Y)
    ant_shadow_deg = math.degrees(2.0 * math.asin(ant_r_at_scan / ant_dist))

    print("  [OK] Zero 3D B-Rep interference in BOTH Pi Camera V2 & RealSense D435i builds (steer 0 / +/-25.2 deg)")
    print(f"  [OK] Overall turret top Z = {elec_picam['rplidar_a1m8'].bounding_box().max.Z:.2f} mm (scan Z = {p.LIDAR_SCAN_Z:.1f} mm)")
    print(f"  [OK] Pi Cam V2 below scan plane   = {(p.LIDAR_SCAN_Z - elec_picam['camera'].bounding_box().max.Z):.2f} mm")
    print(f"  [OK] RealSense D435i below scan   = {(p.LIDAR_SCAN_Z - elec_d435['camera'].bounding_box().max.Z):.2f} mm")
    print(
        f"  [OK] Wi-Fi T2U Plus behind crown  = {(p.EXO_CROWN_X_MIN - (p.T2U_HINGE_CX + p.T2U_ANT_BASE_D / 2.0)):.2f} mm "
        f"(tip Z = {wifi_bb0.max.Z:.1f} mm, rear shadow ~{ant_shadow_deg:.1f} deg)"
    )
    print(f"  [OK] STC-A0317-R01 below scan     = {(p.LIDAR_SCAN_Z - stc_bb0.max.Z):.2f} mm (top Z = {stc_bb0.max.Z:.1f} mm)")

    print("\n=== 3. Checking minimum hole/cutout wall margins (>= 2.0 mm) ===")
    no34_cx, no34_cy = p.NO34_TUB_CENTER
    lmd_diag_r = p.LMD_DIAG_SLOT_LEN / 2.0
    crown_mid_y_slope_d = (
        abs(11.5 * (-13.0) - (-14.5) * (-2.0)) / math.hypot(11.5, 14.5) - p.M3_HOLE_D / 2.0
    )
    margins = {
        "Tub_NO34_to_outer_Y_edge": p.EXO_LOWER_WING_HALF_Y - abs(no34_cy - p.NO34_CUTOUT_W / 2.0),
        "Tub_NO34_to_LM18200_right": (p.LMD_RIGHT_CENTER[1] - p.LMD_WID_Y / 2.0) - (no34_cy + p.NO34_CUTOUT_W / 2.0),
        "Tub_DC5521_slot_to_NO34": (p.DC5521_ZIP_SLOTS[0][0] - 1.1) - (no34_cx + p.NO34_CUTOUT_L / 2.0),
        "Tub_DC5521_slot_to_guard_rail": (p.EXO_LOWER_WING_HALF_Y - 2.2) - abs(p.DC5521_ZIP_SLOTS[0][1] - 2.25),
        "Tub_Pico_rear_to_X_min": min(x for x, _ in p.PICO_MOUNT_HOLES) - p.M2_HOLE_D / 2.0 - p.EXO_LOWER_X_MIN,
        "Tub_Pico_to_encoder_slot": (p.EXO_TUB_ENCODER_SLOT[0] - p.EXO_TUB_ENCODER_SLOT[2] / 2.0)
        - (p.PICO_CENTER[0] + p.PICO_WID_X / 2.0),
        "Tub_IMU_to_front_slot": (p.EXO_TUB_FRONT_SLOT[0] - p.EXO_TUB_FRONT_SLOT[2] / 2.0)
        - (p.IMU_CENTER[0] + p.IMU_WID_X / 2.0),
        "Tub_LMD_slot_to_rear_35_44": math.hypot(
            (p.LMD_LEFT_CENTER[0] - p.LMD_PITCH_X / 2.0) - 35.0,
            (p.LMD_LEFT_CENTER[1] + p.LMD_PITCH_Y / 2.0) - 44.0,
        )
        - lmd_diag_r
        - p.M3_HOLE_D / 2.0,
        "Tub_LMD_slot_to_front_95_29": math.hypot(
            95.5 - (p.LMD_LEFT_CENTER[0] + p.LMD_PITCH_X / 2.0),
            29.0 - (p.LMD_LEFT_CENTER[1] - p.LMD_PITCH_Y / 2.0),
        )
        - lmd_diag_r
        - p.M3_HOLE_D / 2.0,
        "Tub_front_120_hole_X_wall": p.EXO_LOWER_X_MAX - (120.5 + p.M3_HOLE_D / 2.0),
        "Upper_front_pillar_to_nose_slant": crown_mid_y_slope_d,
        "Upper_rear_bolt_to_X_min": (-2.0 - p.M3_HOLE_D / 2.0) - p.EXO_UPPER_X_MIN,
        "Upper_Jetson_slot_to_mid_Y": p.EXO_UPPER_MID_HALF_Y - (p.JETSON_SLOT_Y_MID + p.JETSON_SLOT_LEN / 2.0),
        "Upper_Cam_tripod_to_front": p.EXO_UPPER_X_MAX - (p.CAM_BAY_TRIPOD_HOLE[0] + p.TRIPOD_1_4_20_D / 2.0),
        "Upper_Cam_rear_M3_to_FFC": (p.CAM_BAY_REAR_M3[0][0] - p.M3_HOLE_D / 2.0)
        - (p.CAM_FFC_SLOT[0] + p.CAM_FFC_SLOT[2] / 2.0),
        "Crown_bolt_to_outer_Y_edge": p.EXO_CROWN_HALF_Y - (55.5 + p.M3_HOLE_D / 2.0),
        "Crown_rear_M25_to_cable_slot": math.hypot(
            p.LIDAR_RISER_HOLES[2][0] - (p.LIDAR_CABLE_SLOT[0] + p.LIDAR_CABLE_SLOT[2] / 2.0 - p.LIDAR_CABLE_SLOT[4]),
            abs(p.LIDAR_RISER_HOLES[2][1]) - (p.LIDAR_CABLE_SLOT[3] / 2.0 - p.LIDAR_CABLE_SLOT[4]),
        )
        - p.LIDAR_CABLE_SLOT[4]
        - p.M25_HOLE_D / 2.0,
        "Crown_cable_slot_to_X_min": (p.LIDAR_CABLE_SLOT[0] - p.LIDAR_CABLE_SLOT[2] / 2.0) - p.EXO_CROWN_X_MIN,
        "Crown_front_M25_to_X_max": p.EXO_CROWN_X_MAX - (p.LIDAR_RISER_HOLES[0][0] + p.M25_HOLE_D / 2.0),
        "Crown_STC_slot_to_rear_M25": math.hypot(
            p.LIDAR_RISER_HOLES[3][0] - (p.STC_ZIP_SLOTS[0][0] + 2.25 - 0.8),
            (p.STC_ZIP_SLOTS[0][1] - 1.1 + 0.8) - p.LIDAR_RISER_HOLES[3][1],
        )
        - 0.8
        - p.M25_HOLE_D / 2.0,
        "Crown_STC_slot_to_pillar_M3": math.hypot(
            (p.STC_ZIP_SLOTS[1][0] - 2.25 + 0.8) - p.EXO_UPPER_TO_CROWN_BOLTS[1][0],
            p.EXO_UPPER_TO_CROWN_BOLTS[1][1] - (p.STC_ZIP_SLOTS[1][1] + 1.1 - 0.8),
        )
        - 0.8
        - p.M3_HOLE_D / 2.0,
        "Crown_STC_wall_to_louver": (p.EXO_CROWN_LOUVER_CX - p.EXO_CROWN_LOUVER_LEN_X / 2.0)
        - (p.STC_ADAPTER_CX + p.STC_TRAY_INNER_X / 2.0 + p.STC_TRAY_WALL_T),
        "Crown_STC_outer_wall_to_X_min": (p.STC_ADAPTER_CX - p.STC_TRAY_INNER_X / 2.0 - p.STC_TRAY_WALL_T)
        - p.EXO_CROWN_X_MIN,
        "Crown_7pin_slot_to_front_M25": (p.LIDAR_RISER_HOLES[1][0] - p.M25_HOLE_D / 2.0)
        - (p.LIDAR_7PIN_SLOT[0] + p.LIDAR_7PIN_SLOT[2] / 2.0),
        "Crown_7pin_slot_to_louver": (45.0 - 8.5 / 2.0) - (p.LIDAR_7PIN_SLOT[1] + p.LIDAR_7PIN_SLOT[3] / 2.0),
        "Crown_7pin_slot_to_STC_wall": (p.LIDAR_7PIN_SLOT[0] - p.LIDAR_7PIN_SLOT[2] / 2.0)
        - (p.STC_ADAPTER_CX + p.STC_TRAY_INNER_X / 2.0 + p.STC_TRAY_WALL_T),
    }
    for m_name, val in margins.items():
        _assert_dist_at_least(m_name, val, 2.0)
        print(f"  [OK] {m_name:<40} = {val:5.2f} mm (>= 2.00 mm)")

    return parts


def export_cad_files(
    parts: dict[str, b3d.Part],
    stock_asm: b3d.Compound,
    full_asm_picam: b3d.Compound,
    full_asm_d435: b3d.Compound,
) -> None:
    """Export STEP and binary STL deliverables (served live by Online3DViewer)."""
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


_TESSELLATION_CACHE: dict[int, list[tuple[tuple[float, float, float], float, list, list]]] = {}


def _get_tessellated_leaves(root_shape: b3d.Shape) -> list[tuple[tuple[float, float, float], float, list, list]]:
    key = id(root_shape)
    if key not in _TESSELLATION_CACHE:
        entries = []
        for leaf, leaf_rgb, leaf_alpha in _flatten_colored_shapes(root_shape):
            verts, tris = leaf.tessellate(0.16, 0.35)
            if verts and tris:
                entries.append((leaf_rgb, leaf_alpha, verts, tris))
        _TESSELLATION_CACHE[key] = entries
    return _TESSELLATION_CACHE[key]


def _render_vtk_scene(
    shapes: Iterable[tuple[b3d.Shape, tuple[float, float, float] | None, float]],
    out_png: Path,
    cam_dir: tuple[float, float, float],
    view_up: tuple[float, float, float],
    size: tuple[int, int] = (1400, 1050),
    parallel: bool = False,
    zoom: float = 1.08,
) -> None:
    """Render B-Rep solids with VTK offscreen renderer + crisp feature edges."""
    _ensure_display()

    renderer = vtk.vtkRenderer()
    renderer.SetBackground(0.96, 0.97, 0.98)

    key_light = vtk.vtkLight()
    key_light.SetPosition(1.5, -1.2, 2.0)
    key_light.SetIntensity(0.88)
    renderer.AddLight(key_light)

    win = vtk.vtkRenderWindow()
    win.SetOffScreenRendering(1)
    win.SetSize(*size)
    win.AddRenderer(renderer)

    min_pts = [1e9, 1e9, 1e9]
    max_pts = [-1e9, -1e9, -1e9]

    for root_shape, override_rgb, override_alpha in shapes:
        for leaf_rgb, leaf_alpha, verts, tris in _get_tessellated_leaves(root_shape):
            rgb = override_rgb if override_rgb is not None else leaf_rgb
            alpha = override_alpha if override_rgb is not None else leaf_alpha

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
            fe_actor.GetProperty().SetColor(0.10, 0.11, 0.13)
            fe_actor.GetProperty().SetLineWidth(1.0)
            fe_actor.GetProperty().SetOpacity(0.55)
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
    """Render stock kit, front/rear 3/4 views, RealSense build, Level-1 tub layout & printable sheet."""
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
        cam_dir=(1.10, -1.20, 0.72),
        view_up=(0.0, 0.0, 1.0),
        zoom=1.16,
    )

    _render_vtk_scene(
        [(full_asm_picam, None, 1.0)],
        RENDERS_DIR / "full_amr_rear_iso.png",
        cam_dir=(-1.15, 1.10, 0.82),
        view_up=(0.0, 0.0, 1.0),
        zoom=1.15,
    )

    _render_vtk_scene(
        [(full_asm_d435, None, 1.0)],
        RENDERS_DIR / "full_amr_realsense_iso.png",
        cam_dir=(1.10, -1.20, 0.72),
        view_up=(0.0, 0.0, 1.0),
        zoom=1.16,
    )

    _render_vtk_scene(
        [(full_asm_picam, None, 1.0)],
        RENDERS_DIR / "full_amr_side.png",
        cam_dir=(0.0, -1.0, 0.06),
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

    # Close-up Level-1 exo_lower_tub layout preview (calibrated LM18200s, Pico, IMU, Bucks, NO. 34)
    tub = make_exo_lower_tub(z_offset=p.EXO_LOWER_Z_BOT)
    elec = make_exo_electronics_refs(camera_mode="pi_cam_v2")
    tub_items = [
        tub,
        elec["pico"],
        elec["imu_mpu6050"],
        elec["lmd_left"],
        elec["lmd_right"],
        elec["buck1"],
        elec["buck2"],
        elec["switch_no34"],
        elec["dc5521_charge_jack"],
    ]
    _render_vtk_scene(
        [(item, None, 1.0) for item in tub_items],
        RENDERS_DIR / "exo_lower_tub_layout.png",
        cam_dir=(0.60, -0.80, 1.15),
        view_up=(0.0, 0.0, 1.0),
        zoom=1.20,
    )

    # Composite printable 3x2 sheet for all 6 PETG parts
    with tempfile.TemporaryDirectory() as tmp:
        specs = [
            ("exo_lower_tub (Level 1 + 4 Pillars)", "exo_lower_tub", (0.8, -1.0, 0.9), (0.0, 0.0, 1.0), 1.05),
            ("exo_upper_deck (Compact + Nose)", "exo_upper_deck", (-0.85, -1.0, 0.9), (0.0, 0.0, 1.0), 1.05),
            ("exo_lidar_crown (A1M8-R5 + STC)", "exo_lidar_crown", (0.7, -0.9, 1.0), (0.0, 0.0, 1.0), 1.02),
            ("camera_v2_mount (45-deg Arch)", "camera_v2_mount", (1.0, -1.0, 0.9), (0.0, 0.0, 1.0), 0.98),
            ("realsense_d435i_mount (D435i)", "realsense_d435i_mount", (1.0, -1.0, 0.9), (0.0, 0.0, 1.0), 0.98),
            ("exo_rear_spacer_27mm (Print 4x)", "exo_rear_spacer_27mm", (1.0, -1.0, 0.7), (0.0, 0.0, 1.0), 0.90),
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
                parallel=False,
                zoom=zm,
            )
            panels.append((label, p_png))

        sheet = Image.new("RGB", (1800, 920), (245, 247, 250))
        draw = ImageDraw.Draw(sheet)
        for i, (label, p_png) in enumerate(panels):
            col = i % 3
            row = i // 3
            x0, y0 = col * 600, row * 460
            im = Image.open(p_png).convert("RGB")
            sheet.paste(im, (x0, y0 + 36))
            draw.text((x0 + 18, y0 + 10), label, fill=(25, 25, 30))
        sheet.save(RENDERS_DIR / "printable_parts_sheet.png")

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
