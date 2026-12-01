#!/usr/bin/env python3
"""Build, B-Rep verify, export (STEP + STL), and headless-render all v2 Exo-Cage AMR artifacts.

Checks actually performed by this script: part.is_valid, flat-Z / 180 mm bed fit,
pairwise B-Rep interference (tolerance 1e-3 mm^3, NOT 0.0 mm^3) across both camera
modes and steer angles, analytic wall margins (>= 2.20 mm, with documented
exceptions: STC wall 1.20 mm, buck gaps 1.0 mm, motor-can 0.25 mm, FFC and
harness gaps 0.5-0.6 mm, Jetson-nut / STC-wall / trunk-cable / wing-rib
gaps 0.5-0.75 mm - see MARGIN_MIN_OVERRIDES), and top-level assembly
interference checks (see verify_assemblies). build123d-mcp `validate` / `analyze_printability` are NOT run
by this script and no validation log is produced - do not claim those results
from a build_all.py run.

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
                _assert_no_overlap(f"{ak}@steer{steer_deg}", a_shape, hk, h_shape)

        for shell_name, shell_shape in (
            ("exo_lower_tub", tub_asm),
            ("exo_upper_deck", upper_asm),
            ("exo_lidar_crown", crown_asm),
            ("dc5521_charge_jack", elec_picam["dc5521_charge_jack"]),
        ):
            for hk, h_shape in hw.items():
                _assert_no_overlap(f"{shell_name}@steer{steer_deg}", shell_shape, hk, h_shape)

        # Stock hardware vs electronics (both camera modes) - previously unchecked.
        for mode, elec in (("pi_cam_v2", elec_picam), ("realsense_d435i", elec_d435)):
            for ek, e_shape in elec.items():
                for hk, h_shape in hw.items():
                    _assert_no_overlap(f"stock_hw_vs_elec:{mode}@steer{steer_deg}:{ek}", e_shape, hk, h_shape)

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
        if lidar_bb.max.Z > p.LIDAR_TOP_Z + 1e-6:  # 1e-6 tolerance: bbox max is 188.50 mm to float precision
            raise AssertionError(f"{mode}: Overall turret top Z = {lidar_bb.max.Z:.2f} mm > {p.LIDAR_TOP_Z:.1f} mm")

    # C5 (audit): RPLIDAR legs must not intersect the bottom PCB - the two are
    # separate solids inside one Compound, so check them explicitly here.
    rplidar_children = {getattr(c, "label", ""): c for c in elec_picam["rplidar_a1m8"].children}
    rplidar_pcb = rplidar_children["rplidar_a1m8_r5_bottom_pcb"]
    for _idx in range(4):
        _assert_no_overlap(
            f"rplidar_leg_{_idx}", rplidar_children[f"rplidar_a1m8_r5_leg_{_idx}"], "rplidar_bottom_pcb", rplidar_pcb
        )
    _optics_bb = rplidar_children["rplidar_a1m8_r5_optics"].bounding_box()
    _optics_cz = (_optics_bb.min.Z + _optics_bb.max.Z) / 2.0
    if abs(_optics_cz - p.LIDAR_SCAN_Z) > 1e-6:
        raise AssertionError(f"RPLIDAR optics centre Z = {_optics_cz:.2f} mm != scan plane {p.LIDAR_SCAN_Z:.1f} mm")
    _lidar_bb = elec_picam["rplidar_a1m8"].bounding_box()
    if abs(_lidar_bb.max.Z - p.LIDAR_TOP_Z) > 1e-6:
        raise AssertionError(f"RPLIDAR turret top Z = {_lidar_bb.max.Z:.2f} mm != {p.LIDAR_TOP_Z:.1f} mm")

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
    _gear_centre = math.hypot(p.MOTOR_X_CENTER, p.MOTOR_Z_CENTER - p.WHEEL_D / 2.0)
    _gear_module = 2.0 * _gear_centre / (p.MOTOR_PINION_TEETH + 54)
    print(
        f"  [WARN] Gear mesh UNVERIFIED (finding 6): 12T pinion / 54T gear, "
        f"centre distance {_gear_centre:.3f} mm -> module {_gear_module:.3f} mm "
        f"(non-standard; 0.35 -> 11.55 mm, 0.4 -> 13.20 mm); gear dia "
        f"{p.GEAR_54T_D:.1f} mm is an outside-dia ENVELOPE, not a pitch dia; "
        f"pinion unmodelled. Measure the 54T gear pitch/tip dia and the real "
        f"shaft-to-axle centre distance before trusting the mesh."
    )
    # Blind round 2, finding 3: rear tub anchor is M3 x 40 (standard stocked
    # length; there is no M3 x 38). Head bottom Z 54.5 - 40.0 = tip Z 14.5,
    # the lowest point on the robot (was 16.5 mm at M3 x 38).
    _rear_tip_z = p.EXO_LOWER_Z_TOP + p.TUB_ANCHOR_WASHER_T - p.TUB_ANCHOR_REAR_BOLT_L
    if abs(_rear_tip_z - p.TUB_ANCHOR_REAR_TIP_Z) > 1e-6 or abs(p.TUB_ANCHOR_REAR_BOLT_L - 40.0) > 1e-6:
        raise AssertionError(
            f"Rear tub anchor bolt must be M3 x 40 with tip Z 14.5 mm, got "
            f"M3 x {p.TUB_ANCHOR_REAR_BOLT_L:.1f} tip Z {_rear_tip_z:.1f} mm"
        )
    print(f"  [OK] Rear tub anchor M3 x 40 tip Z = {_rear_tip_z:.1f} mm (lowest point; ground clearance elsewhere 19.0 mm)")

    print("\n=== 3. Checking minimum hole/cutout wall margins (>= 2.20 mm) ===")
    no34_cx, no34_cy = p.NO34_TUB_CENTER
    lmd_diag_r = p.LMD_DIAG_SLOT_LEN / 2.0

    def _hull_tangent_segment(c0: tuple[float, float], r0: float,
                              c1: tuple[float, float], r1: float) -> tuple[tuple[float, float], tuple[float, float]]:
        """Outer tangent segment between two RPLIDAR-PCB hull circles, upper side.

        Used by the finding-23 STC margins: the LiDAR bottom-PCB hull is the
        convex hull of the head circle (LIDAR_CX, 0, r 34.7) and the leg
        circles (r 5.2 front / 4.2 rear) - radii from
        electronics.make_rplidar_a1m8 (pcb_face hull 34.7 / 5.2 / 4.2 /
        15.8). Returns the tangent points (on c0, on c1) of the upper
        (positive-Y-normal) external tangent.
        """
        dx, dy = c1[0] - c0[0], c1[1] - c0[1]
        d = math.hypot(dx, dy)
        ux, uy = dx / d, dy / d
        proj = (r0 - r1) / d
        s = math.sqrt(1.0 - proj * proj)
        n = max(
            ((proj * ux + s * (-uy), proj * uy + s * ux),
             (proj * ux - s * (-uy), proj * uy - s * ux)),
            key=lambda v: v[1],
        )
        return (
            (c0[0] + n[0] * r0, c0[1] + n[1] * r0),
            (c1[0] + n[0] * r1, c1[1] + n[1] * r1),
        )

    def _point_to_segment(px: float, py: float, a: tuple[float, float],
                         b: tuple[float, float]) -> float:
        vx, vy = b[0] - a[0], b[1] - a[1]
        ll = vx * vx + vy * vy
        t = 0.0 if ll == 0 else max(0.0, min(1.0, ((px - a[0]) * vx + (py - a[1]) * vy) / ll))
        return math.hypot(px - (a[0] + t * vx), py - (a[1] + t * vy))

    # Finding 23 (blind round 2): STC-to-LiDAR-PCB hull tangent segment
    # (head circle -> +Y rear-leg circle). The STC PCB corner (32.0, 29.2)
    # is 0.39 mm from it in plan; the JST near corner (31.05, 33.33) 4.62 mm.
    _stc_hull_seg = _hull_tangent_segment((p.LIDAR_CX, 0.0), 34.7, p.LIDAR_RISER_HOLES[3], 4.2)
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
        # Blind round 5, minor m1: front lower pillars (101.5, +/-45.7),
        # 9x9, to the tub outline segment (97.5, 54) -> (106.8, 52.5).
        # Sharp outer-top corner, conservative (the 2.0 mm rounded
        # corner gives ~0.3 mm more). Was 0.62 mm at +/-47.5.
        "Tub_front_pillar_to_outline": min(
            _point_to_segment(
                p.EXO_LOWER_TO_UPPER_BOLTS[2][0] + 4.5,
                abs(p.EXO_LOWER_TO_UPPER_BOLTS[2][1]) + 4.5,
                p.EXO_LOWER_OUTLINE_PTS[11],
                p.EXO_LOWER_OUTLINE_PTS[10],
            ),
            _point_to_segment(
                p.EXO_LOWER_TO_UPPER_BOLTS[2][0] + 4.5,
                -(abs(p.EXO_LOWER_TO_UPPER_BOLTS[2][1]) + 4.5),
                p.EXO_LOWER_OUTLINE_PTS[4],
                p.EXO_LOWER_OUTLINE_PTS[5],
            ),
        ),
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
        # Blind round 5, minor m3: STC tray wall top (138.0) 1.0 mm below
        # the RPLIDAR bottom PCB (139.0) - static wall vs static PCB.
        # Was 138.5 / 0.5 mm; the wall was lowered 5.0 -> 4.5 mm.
        "Crown_STC_wall_to_LiDAR_PCB_Z": 139.0
        - (p.EXO_CROWN_Z_BOT + p.EXO_CROWN_T + p.STC_TRAY_WALL_H),
        "Crown_7pin_slot_to_front_M25": (p.LIDAR_RISER_HOLES[1][0] - p.M25_HOLE_D / 2.0)
        - (p.LIDAR_7PIN_SLOT[0] + p.LIDAR_7PIN_SLOT[2] / 2.0),
        "Crown_7pin_slot_to_louver": (p.LIDAR_7PIN_SLOT[1] - p.LIDAR_7PIN_SLOT[3] / 2.0)
        - (p.EXO_CROWN_LOUVER_CY + p.EXO_CROWN_LOUVER_WID_Y / 2.0),
        # M12: XT30 zip-tie slots in the lower tub floor (half-diagonals: XT30 slot
        # 2.50 mm, mid slot 3.64 mm, LMD diag slot 3.78 mm).
        "Tub_XT30_slot_to_mid_slot": math.hypot(66.0 - p.EXO_TUB_MID_SLOT_X, -48.0 + 39.35) - 2.50 - 3.64,
        "Tub_XT30_slot_to_LMD_right": math.hypot(
            81.0 - (p.LMD_RIGHT_CENTER[0] + p.LMD_PITCH_X / 2.0),
            -48.0 - (p.LMD_RIGHT_CENTER[1] - p.LMD_PITCH_Y / 2.0),
        )
        - 2.50
        - 3.78,
        "Crown_7pin_slot_to_STC_wall": (p.LIDAR_7PIN_SLOT[0] - p.LIDAR_7PIN_SLOT[2] / 2.0)
        - (p.STC_ADAPTER_CX + p.STC_TRAY_INNER_X / 2.0 + p.STC_TRAY_WALL_T),
        # Blind round 4, Major 11: wing root ribs clear of the LM18200
        # PCBs (tightest side is -Y, 0.75 mm) and, on -Y, the KCD11
        # bezel north edge (Y -61.1 = NO34_TUB_CENTER[1] + BEZEL_W/2).
        "Tub_wing_rib_to_LMD_PCB": (p.LMD_RIGHT_CENTER[1] - p.LMD_WID_Y / 2.0)
        - (p.WING_RIB_Y_IN_NEG + p.WING_RIB_T),
        "Tub_wing_rib_neg_to_KCD11_bezel": p.WING_RIB_Y_IN_NEG
        - (p.NO34_TUB_CENTER[1] + p.NO34_BEZEL_W / 2.0),
        # A-C1: 10 A fuse-holder zip-tie slots on the -Y wing (4.5 x 2.2 mm,
        # at X = 41.0 / 51.0, Y = -63.0 / -69.0 - moved from 36.0/53.0,
        # finding 28). Tightest gaps: 4.88 mm to the KCD11 cutout
        # (X = 58.125), ~3.58 mm to the nearest LMD diagonal slot
        # (corner (36.25, -54.75), bottom edge Y ~= -58.32; fuse slot top edge
        # Y = -61.9).
        "Tub_fuse_slot_to_KCD11_cutout": (p.NO34_TUB_CENTER[0] - p.NO34_CUTOUT_L / 2.0)
        - (p.FUSE_ZIP_SLOTS[1][0] + 4.5 / 2.0),
        "Tub_fuse_slot_to_LMD_diag_slot": (
            (p.LMD_RIGHT_CENTER[1] - p.LMD_PITCH_Y / 2.0)
            - (p.LMD_DIAG_SLOT_LEN / 2.0 + p.LMD_DIAG_SLOT_W / 2.0) / math.sqrt(2.0)
        )
        - (p.FUSE_ZIP_SLOTS[0][1] + 2.2 / 2.0),
        # Buck component gaps (XL4015 54x23 / LM2596 45x20, approved 2026-11-30).
        # The 46.5 mm strip between the LM18200 PCBs cannot fit 23 + 20 mm of
        # bucks with 2.20 mm margins everywhere (23 + 20 + 3 x 2.20 = 49.6 >
        # 46.5), so 1.0 mm gaps are allowed here — see MARGIN_MIN_OVERRIDES.
        # Blind round 5, minor m2: the gaps are now 1.25 / 1.0 / 1.25
        # (outer gaps take the slack; the 1.0 mm inter-buck gap stays) and
        # the Buck #2 coil lane is 0.60 mm. The module sizes and the centred
        # 12x12 inductor are LISTING values, unverified on hardware — the
        # fit-test bucks piece is the gate for the real module sizes.
        "Tub_Buck1_to_LMD_left": (p.LMD_LEFT_CENTER[1] - p.LMD_WID_Y / 2.0)
        - (p.BUCK1_CENTER[1] + p.BUCK1_SIZE[1] / 2.0),
        "Tub_Buck1_to_IMU": (p.IMU_CENTER[0] - p.IMU_WID_X / 2.0)
        - (p.BUCK1_CENTER[0] + p.BUCK1_SIZE[0] / 2.0),
        "Tub_Buck1_to_Buck2": (p.BUCK1_CENTER[1] - p.BUCK1_SIZE[1] / 2.0)
        - (p.BUCK2_CENTER[1] + p.BUCK2_SIZE[1] / 2.0),
        "Tub_Buck2_to_LMD_right": (p.BUCK2_CENTER[1] - p.BUCK2_SIZE[1] / 2.0)
        - (p.LMD_RIGHT_CENTER[1] + p.LMD_WID_Y / 2.0),
        "Tub_Buck2_to_IMU": (p.IMU_CENTER[0] - p.IMU_WID_X / 2.0)
        - (p.BUCK2_CENTER[0] + p.BUCK2_SIZE[0] / 2.0),
        # Blind round 1 (2026-11-30): tight clearances now covered by checks.
        # Motor can to tub floor (finding 3): 0.25 mm, static steel can vs
        # PETG floor - guarded against regression; hardware check on assembly.
        # MOTOR_CAN_RELIEF_MM (blind round 2, finding 10) is included: a tub
        # reprint with relief 1.0 mm raises this to 1.25 mm.
        "Tub_motor_can_clearance": p.EXO_LOWER_Z_BOT
        + p.MOTOR_CAN_RELIEF_MM
        - (p.MOTOR_Z_CENTER + p.MOTOR_CAN_D / 2.0),
        # Encoder JST plug to Buck #1 PCB (finding 4): 2.25 mm in X.
        "Tub_JST_to_Buck1": (p.BUCK1_CENTER[0] - p.BUCK1_SIZE[0] / 2.0)
        - (p.MOTOR_X_CENTER + p.ENCODER_JST_HALF_X),
        # Fuse holder / DC5521 jack tops to tub floor (finding 5).
        "TubFloor_to_FuseHolder_top": p.EXO_LOWER_Z_BOT
        - (p.FUSE_HOLDER_Z_CENTER + p.FUSE_HOLDER_SIZE[2] / 2.0),
        "TubFloor_to_DC5521_top": p.DC5521_DROP_BELOW_FLOOR,
        # Tub anchor button-head tops to LM18200 PCB bottom (findings 1-2).
        "Tub_anchor_head_to_LMD_PCB": (p.EXO_LOWER_Z_TOP + p.LMD_STANDOFF_H)
        - (p.EXO_LOWER_Z_TOP + p.TUB_ANCHOR_WASHER_T + p.TUB_ANCHOR_HEAD_H),
        # PiCam FFC route (finding 11): under-carrier run to Jetson PCB
        # bottom, and over-mount-base run to the camera-mount base top.
        "FFC_to_Jetson_PCB_bottom": (p.EXO_UPPER_Z_TOP + p.JETSON_STANDOFF_H)
        - p.FFC_RUN_Z_TOP,
        "FFC_to_mount_base_top": p.FFC_ARCH_Z_BOT - (p.EXO_UPPER_Z_TOP + 3.0),
        # 7-pin LiDAR harness keepout (finding 12).
        "Harness_to_crown_bottom": p.EXO_CROWN_Z_BOT - p.HARNESS_Z_UNDER_TOP,
        "Harness_to_RPLIDAR_PCB": (p.LIDAR_BASE_Z + 5.5) - p.HARNESS_Z_TOP_TOP,
        "Harness_to_motor_bushing": (p.LIDAR_BASE_Z + p.LIDAR_LEG_H - 21.0 - 0.4)
        - p.HARNESS_Z_TOP_TOP,
        "Harness_to_Jetson_heatsink": (p.HARNESS_WEST_Y - p.HARNESS_HALF_W) - 20.0,
        # Finding 25: rear spacer (dia EXO_REAR_SPACER_D) flush on the 54.0 mm
        # NO.6 bracket foot (X -16..38 at spacer centres -13/35): edge-to-edge
        # 0.0 mm at both ends (was -0.8 mm overhang at dia 7.6). Compressive
        # load only; 0.0 is the designed flush value, not a clearance.
        "Rear_spacer_to_bracket_foot_edge_X": min(
            (-13.0 - p.EXO_REAR_SPACER_D / 2.0) - (-16.0),
            38.0 - (35.0 + p.EXO_REAR_SPACER_D / 2.0),
        ),
        # Blind round 4 minor: rear-spacer base pad (6.0 x 9.0) on the
        # 54.0 x 12.0 mm NO.6 foot (centres +/-44, Y 38..50): 1.5 mm inside
        # the foot Y faces, 0.5 mm clear of the bracket wall (Y 49..53).
        "Rear_spacer_pad_to_bracket_foot_edge_Y": 6.0 - p.EXO_REAR_SPACER_PAD_Y / 2.0,
        "Rear_spacer_pad_to_bracket_wall_Y": 49.0 - (44.0 + p.EXO_REAR_SPACER_PAD_Y / 2.0),
        # Finding 29: deck rear trunk slot clear width under the T2U dongle.
        # T2U body Y in [-1.0, +17.0]; slot Y in [-25.5, +8.5] after the -8.5
        # shift, so the clear-in-plan width is (-1.0) - (-25.5) = 24.5 mm.
        "Deck_rear_slot_clear_of_T2U_Y": (-1.0)
        - (p.EXO_UPPER_REAR_SLOT[1] - p.EXO_UPPER_REAR_SLOT[3] / 2.0),
        # Finding 29 (vertical): T2U body bottom Z 105.0 over the deck top
        # Z 95.0 - the 10 mm gap cables pass through under the dongle.
        "Deck_rear_slot_to_T2U_body_Z": (
            p.EXO_UPPER_Z_TOP + p.JETSON_STANDOFF_H + p.T2U_PORT_Z_OFFSET
            - p.T2U_BODY_THICK_Z / 2.0
        ) - p.EXO_UPPER_Z_TOP,
        # Finding 28: fuse-holder zip slots must lie inside the holder
        # footprint (X 38.0..54.0): min distance from a slot edge to a face.
        "Fuse_zip_slot_inside_holder_X": min(
            (p.FUSE_ZIP_SLOTS[0][0] - 4.5 / 2.0) - (p.FUSE_HOLDER_CENTER[0] - p.FUSE_HOLDER_SIZE[0] / 2.0),
            (p.FUSE_HOLDER_CENTER[0] + p.FUSE_HOLDER_SIZE[0] / 2.0) - (p.FUSE_ZIP_SLOTS[1][0] + 4.5 / 2.0),
        ),
        # Finding 28: holder outer face inside the wing edge (Y = -74.5).
        "Fuse_holder_to_wing_edge_Y": (p.FUSE_HOLDER_CENTER[1] - p.FUSE_HOLDER_SIZE[1] / 2.0) - (-p.EXO_LOWER_WING_HALF_Y),
        # Blind round 2, finding 4: STC right-angle adapter + cable under the T2U.
        "STC_adapter_to_T2U_body_Z": (p.EXO_UPPER_Z_TOP + p.JETSON_STANDOFF_H + p.T2U_PORT_Z_OFFSET - p.T2U_BODY_THICK_Z / 2.0)
        - p.STC_USB_ADAPTER[5],
        "STC_cable_run_to_T2U_body_Z": (p.EXO_UPPER_Z_TOP + p.JETSON_STANDOFF_H + p.T2U_PORT_Z_OFFSET - p.T2U_BODY_THICK_Z / 2.0)
        - p.STC_USB_RUN[5],
        "STC_cable_run_to_deck_top": p.STC_USB_RUN[4] - p.EXO_UPPER_Z_TOP,
        "STC_riser_to_RPLIDAR_bushing": (p.LIDAR_BASE_Z + p.LIDAR_LEG_H - 21.0 - 0.4) - p.STC_USB_RISER[5],
        # Blind round 4, Major 6: STC USB crown-top final leg clearances
        # (motor-disc PCB bottom 137.9 = LIDAR_BASE_Z + LEG_H - 21.0 + 0.4;
        # RPLIDAR bottom PCB 139.0 - see params.py LIDAR_MOTOR_CX comment
        # and the 7-pin harness comment).
        "STC_crown_leg_to_motor_disc_Z": (p.LIDAR_BASE_Z + p.LIDAR_LEG_H - 21.0 + 0.4)
        - p.STC_USB_CROWN_WEST[5],
        "STC_crown_leg_to_LiDAR_PCB_Z": 139.0 - p.STC_USB_CROWN_WEST[5],
        # Blind round 4, Major 10: trunk-cable clearances.
        "Trunk_J2_run_to_STC_run_Z": p.STC_USB_RUN[4] - p.J2_CABLE_NORTH_JOG[5],
        "Trunk_Pico_rise_to_STC_riser_X": p.STC_USB_RISER[0] - p.PICO_USB_RISE[1],
        # Blind round 4 patch B: trunk cables clear of the left encoder JST
        # plug (X 7.25..14.75, Y 5.85..15.35, Z 50.75..59.75) and of each
        # other (Pico jog south of the J2 rise).
        "Trunk_J2_to_motor_JST_Y": (p.MOTOR_Y_OUTER - p.MOTOR_CAN_LEN - 6.0 - p.ENCODER_JST_HALF_Y)
        - p.J2_CABLE_RISE[3],
        "Trunk_Pico_south_to_motor_JST_X": (p.MOTOR_X_CENTER - p.ENCODER_JST_HALF_X)
        - p.PICO_USB_SOUTH[1],
        "Trunk_Pico_jog_to_J2_rise_Y": p.J2_CABLE_RISE[2] - p.PICO_USB_JOG[3],
        # Blind round 4 patch E: servo under-tub run sits ON the motor-wire
        # jog top (Z 47) - face contact between two insulated leads, the
        # build's zero-overlap convention (same as cable plugs ending
        # exactly at connector faces).
        "Trunk_servo_under_to_motor_wire_Z": p.SERVO_CABLE_UNDER[4] - p.MOTOR_WIRE_Z_TOP,
        "Trunk_I2C_to_Buck1_top_Z": p.IMU_I2C_WEST[4] - (p.EXO_LOWER_Z_TOP + p.BUCK1_SIZE[2]),
        # Blind round 5, Major M5: 12 V power-distribution clearances.
        # Static cable-envelope gaps (dressed leads, no moving parts);
        # the hard 0.0 mm^3 interference check is the gate.
        "PWR_under_north_to_NO23_X": (95.5 - p.STANDOFF_HEX_R) - p.PWR_UNDER_NORTH[1],
        "PWR_under_north_to_servo_top_Z": p.PWR_UNDER_NORTH[4] - (p.SERVO_Z_BOT + p.SERVO_THICK_Z),
        "PWR_under_north_to_battery_top_Z": p.PWR_UNDER_NORTH[4] - (p.NO1_Z_TOP + p.BAT_HEIGHT_Z),
        "PWR_vcc_to_LMD_PCB_Z": p.PWR_LEFT_VCC[4] - (p.EXO_LOWER_Z_TOP + p.LMD_STANDOFF_H + 1.6),
        "PWR_spine_to_servo_cable_Z": p.PWR_SPINE[4] - p.SERVO_CABLE_EAST2[5],
        "PWR_buck2_drop_to_JST_X": p.PWR_BUCK2_DROP[0] - (p.MOTOR_X_CENTER + p.ENCODER_JST_HALF_X),
        "PWR_buck2_over_to_buck2_coil_Y": p.PWR_BUCK2_OVER[2] - (p.BUCK2_CENTER[1] + 6.0),
        "PWR_buck2_over_to_I2C_rise_Y": p.IMU_I2C_RISE[2] - p.PWR_BUCK2_OVER[3],
        "PWR_switch_east_to_DC5521_Z": (p.EXO_LOWER_Z_BOT - p.DC5521_DROP_BELOW_FLOOR - p.DC5521_JACK_D)
        - p.PWR_SWITCH_EAST[5],
        "PWR_buck1_in_to_IMU_Y": p.PWR_BUCK1_IN[2] - (p.IMU_CENTER[1] + p.IMU_LEN_Y / 2.0),
        "PWR_cap_to_deck_Z": p.EXO_UPPER_Z_BOT - (p.LMD_BULK_CAP_CZ + p.LMD_BULK_CAP_D / 2.0),
        # Blind round 5, minor m8: J6 UART fallback-cable clearances.
        "UART_drop_to_carrier_Y": (-50.0) - p.UART_J6_DROP[3],
        "UART_deck_jog_to_STC_run_Z": p.STC_USB_RUN[4] - p.UART_DECK_NORTH_JOG[5],
        "UART_tub_west_to_Pico_header_Z": p.UART_TUB_WEST[4] - (p.EXO_LOWER_Z_TOP + p.PICO_STANDOFF_H + 1.0 + 8.0),
        # Blind round 4 minor: Jetson under-deck M2.5 nuts 0.5 mm above the
        # LM18200 heatsink tops (89.5) - static fastener vs static heatsink
        # (LMD PCB 1.6 mm thick: Z_pcb_top 59.1 = 54 + 3.5 + 1.6).
        "Jetson_nut_to_LMD_heatsink_Z": (p.EXO_UPPER_Z_BOT - p.JETSON_NUT_T)
        - (p.EXO_LOWER_Z_TOP + p.LMD_STANDOFF_H + 1.6 + p.LMD_HEATSINK_H),
        # Blind round 2, finding 5: motor power-wire envelope clearances.
        "Motor_wire_to_LMD_PCB": (p.EXO_LOWER_Z_TOP + p.LMD_STANDOFF_H) - p.MOTOR_WIRE_Z_TOP_TOP,
        "Motor_wire_to_front_pillar": (abs(p.EXO_LOWER_TO_UPPER_BOLTS[2][1]) - 4.5) - p.MOTOR_WIRE_TOP_B[3],
        "Motor_wire_to_servo_top": p.MOTOR_WIRE_Z_BOT - (p.SERVO_Z_BOT + p.SERVO_THICK_Z),
        "Motor_wire_to_battery_top": p.MOTOR_WIRE_Z_BOT - (p.NO1_Z_TOP + p.BAT_HEIGHT_Z),
        "Motor_wire_to_Hall_PCB": (p.MOTOR_Y_OUTER - p.MOTOR_CAN_LEN - 1.0 - 1.0) - p.MOTOR_WIRE_FANOUT[3],
        "Motor_wire_to_JST_plug": (p.MOTOR_Z_CENTER + p.MOTOR_CAN_D / 2.0 + 4.5 - 4.5) - p.MOTOR_WIRE_Z_TOP,
        # Blind round 2, finding 23: STC-to-LiDAR-PCB clearance. The STC PCB
        # corner is only 0.39 mm from the LiDAR bottom-PCB hull in plan
        # (the old "~2.9 mm" was a wrong recomputation: it subtracted a
        # circle distance from a centre-segment distance), but the STC PCB
        # sits 2.4 mm below the LiDAR PCB (135.0..136.6 vs 139.0..140.6),
        # so the true 3D clearance is hypot(0.39, 2.4) = 2.43 mm. The
        # closest STC part that overlaps the LiDAR PCB in Z, the JST
        # (top 140.8), is 4.62 mm clear in plan. Tray position is frozen
        # (see params.py) - this check guards any move.
        "Crown_STC_PCB_to_LiDAR_PCB_3D": math.hypot(
            _point_to_segment(
                p.STC_ADAPTER_CX + p.STC_ADAPTER_LEN_X / 2.0,
                p.STC_ADAPTER_CY - p.STC_ADAPTER_WID_Y / 2.0,
                *_stc_hull_seg,
            ),
            (p.LIDAR_BASE_Z + 5.5)
            - (p.EXO_CROWN_Z_BOT + p.EXO_CROWN_T + p.STC_ADAPTER_STANDOFF_H + p.STC_ADAPTER_PCB_T),
        ),
        "Crown_STC_JST_to_LiDAR_PCB": _point_to_segment(
            p.STC_ADAPTER_CX + 15.8 + 4.5 / 2.0,
            p.STC_ADAPTER_CY - 11.75 / 2.0,
            *_stc_hull_seg,
        ),
    }
    MARGIN_MIN_MM = 2.20
    # Documented exceptions (not a silent lowering): Crown_STC_outer_wall_to_X_min
    # is a wall-to-plate-edge distance, not a hole-to-edge distance. Widening the
    # STC pocket to 40.0 mm (when the length was photo-derived) leaves 1.20 mm
    # there; the 38.0 mm caliper-measured board (Liam 2026-11-30) keeps the same
    # 1.20 mm — the margin is set by the tray wall, not the PCB length.
    # Blind round 5, minor m3 (STC stacked risk): the tray now carries THREE
    # floor-level exceptions at once - wall top 1.0 mm below the LiDAR PCB
    # (was 0.5, improved by lowering the wall 5.0 -> 4.5 mm), outer wall
    # 1.20 mm from the crown X-min edge, and the STC corner 0.39 mm in plan
    # from the LiDAR bottom-PCB hull (2.43 mm in 3D: the boards sit 2.4 mm
    # apart in Z, and the JST that overlaps the LiDAR PCB in Z is 4.62 mm
    # clear in plan). No one of them can be improved without moving the
    # tray, and the tray is frozen (moving it breaks the louver / 7-pin /
    # zip-slot clearances). They are static, non-moving parts, and the hard
    # 0.0 mm^3 interference check is the gate - but if the real STC board
    # or its connector measures larger than the 38.0 mm caliper value, the
    # tray must grow and this stack must be re-checked first. (Note, Liam
    # 2026-12-01: the board is 38.0 mm but a horizontal female connector
    # adds 2 mm, total 40 mm - the pocket needs widening to ~42 mm or a
    # connector cutout; that is a post-round-5 change, NOT done here.)
    # The buck gaps are 1.0 mm by design (see the margin comment above):
    # the bucks are static, screwed-down PCBs with no moving parts, and the
    # hard 0.0 mm^3 interference check is the gate for them. Buck1_to_IMU
    # joined them at 1.0 mm when Buck #1 moved +2.0 mm in X for the encoder
    # JST clearance (finding 4, 2026-11-30).
    # Tub_motor_can_clearance 0.25 mm (finding 3): static steel can vs PETG
    # floor, drawing-derived; hardware check on assembly (measure the real
    # can top). FFC_to_mount_base_top 0.5 mm (finding 11): flex ribbon over
    # a printed base, no moving parts. Harness_to_crown_bottom 0.5 mm and
    # Harness_to_motor_bushing 0.5 mm (finding 12): dressed-cable keepout,
    # 0.5 mm is enough for a cable that does not move. TubFloor_to_FuseHolder_top
    # 1.0 mm and TubFloor_to_DC5521_top 1.0 mm (finding 5): REFERENCE envelopes
    # zip-tied under the wing, static, 1.0+ mm below the floor is enough and
    # the hard 0.0 mm^3 interference check is the gate. Tub_anchor_head_to_LMD_PCB
    # 1.0 mm (findings 1-2): button heads under static LM18200 PCBs - 1.35 mm is
    # the designed clearance (head 1.65 + washer 0.5, <= 2.0 mm rule, cad/README.md).
    # No new allowlist pairs were added for these - the anchor bolts pass through modelled
    # dia-3.2 bores, and the FFC/harness are checked here, not allowlisted.
    # Blind round 2: STC adapter to T2U body 1.0 mm and motor-wire to LMD PCB /
    # front pillar 0.5 mm are static cable-envelope clearances (dressed cables,
    # no moving parts); the hard 0.0 mm^3 interference check is the gate.
    # Motor_wire_to_servo_top 1.5 mm and Motor_wire_to_Hall_PCB 1.1 mm are
    # likewise static-envelope clearances, held at a 1.0 mm minimum here.
    MARGIN_MIN_OVERRIDES = {
        "Crown_STC_outer_wall_to_X_min": 1.0,
        "Tub_Buck1_to_LMD_left": 1.0,
        "Tub_Buck1_to_Buck2": 1.0,
        "Tub_Buck2_to_LMD_right": 1.0,
        "Tub_Buck1_to_IMU": 1.0,
        "Tub_motor_can_clearance": 0.25,
        "TubFloor_to_FuseHolder_top": 1.0,
        "TubFloor_to_DC5521_top": 1.0,
        "Tub_anchor_head_to_LMD_PCB": 1.0,
        "FFC_to_mount_base_top": 0.5,
        "Harness_to_crown_bottom": 0.5,
        "Harness_to_motor_bushing": 0.5,
        "Rear_spacer_to_bracket_foot_edge_X": 0.0,
        "Deck_rear_slot_clear_of_T2U_Y": 2.2,
        "Deck_rear_slot_to_T2U_body_Z": 5.0,
        "Fuse_zip_slot_inside_holder_X": 0.0,
        "Fuse_holder_to_wing_edge_Y": 2.0,
        "STC_adapter_to_T2U_body_Z": 1.0,
        "Motor_wire_to_LMD_PCB": 0.5,
        "Motor_wire_to_front_pillar": 0.5,
        "Motor_wire_to_servo_top": 1.0,
        "Motor_wire_to_Hall_PCB": 1.0,
        "Crown_STC_wall_to_LiDAR_PCB_Z": 0.5,
        "STC_crown_leg_to_motor_disc_Z": 1.0,
        "Trunk_J2_run_to_STC_run_Z": 0.5,
        "Trunk_I2C_to_Buck1_top_Z": 0.5,
        "Trunk_J2_to_motor_JST_Y": 0.5,
        "Trunk_Pico_south_to_motor_JST_X": 1.0,
        "Trunk_Pico_jog_to_J2_rise_Y": 0.5,
        "Trunk_servo_under_to_motor_wire_Z": 0.0,
        "Jetson_nut_to_LMD_heatsink_Z": 0.5,
        "Rear_spacer_pad_to_bracket_foot_edge_Y": 1.0,
        "Rear_spacer_pad_to_bracket_wall_Y": 0.5,
        "Tub_wing_rib_to_LMD_PCB": 0.5,
        "Tub_wing_rib_neg_to_KCD11_bezel": 0.5,
        # Blind round 5 (M5/m8): static dressed-cable-envelope gaps, same
        # class as the trunk-cable 0.5 mm precedents above; the hard
        # 0.0 mm^3 interference check is the gate. The 0.20 mm UART/buck2
        # pinch is the lane between the Buck #2 coil (Y -6.0) and the
        # IMU I2C rise (Y -2.0): only 3.2 mm wide for two 20 AWG leads,
        # dress them flat side by side in Y through it.
        # Blind round 5, minor m4: the RPLIDAR leg studs (dia 2.5 mm, 5.0 mm,
        # p.LIDAR_LEG_STUD_L) pass through the dia-2.7 crown holes with 0.1 mm
        # radial clearance - no margin entry, the hard 0.0 mm^3 interference
        # check is the gate. If the real legs are female-female (no studs),
        # M2.5x8 screws from below the crown replace them (docs/ASSEMBLY.md).
        "PWR_under_north_to_NO23_X": 0.5,
        "PWR_under_north_to_servo_top_Z": 1.0,
        "PWR_vcc_to_LMD_PCB_Z": 0.4,
        "PWR_spine_to_servo_cable_Z": 0.5,
        "PWR_buck2_drop_to_JST_X": 0.5,
        "PWR_buck2_over_to_buck2_coil_Y": 0.35,
        "PWR_buck2_over_to_I2C_rise_Y": 0.2,
        "PWR_switch_east_to_DC5521_Z": 1.0,
        "PWR_buck1_in_to_IMU_Y": 0.5,
        "UART_drop_to_carrier_Y": 0.5,
        "UART_deck_jog_to_STC_run_Z": 0.5,
        "UART_tub_west_to_Pico_header_Z": 0.5,
    }
    for m_name, val in margins.items():
        _req = MARGIN_MIN_OVERRIDES.get(m_name, MARGIN_MIN_MM)
        _assert_dist_at_least(m_name, val, _req)
        print(f"  [OK] {m_name:<40} = {val:5.2f} mm (>= {_req:.2f} mm)")

    # Finding 27 (documented overhangs, regression-guarded, NOT fixed by
    # moving geometry - see params.py): tub rear cantilevers 12.5 mm past
    # NO.1 (X_min -30.5 vs -18.0); Pico rear mount holes sit 3.2 mm beyond
    # the NO.1 edge on 3.0 mm PETG only; wings overhang NO.1 by 19.5 mm/side.
    # Mitigation (blind round 2, finding 14): Pico flanking ribs added in
    # the tub (PICO_RIB_*); (blind round 4, Major 11) wing root ribs added
    # (WING_RIB_*, 2.0 x 8.0 mm at the wing roots, outboard of the LM18200
    # PCBs). Run the flex test in docs/ASSEMBLY.md on assembly.
    _rear_overhang = -18.0 - p.EXO_LOWER_X_MIN
    _pico_beyond_no1 = -18.0 - (min(x for x, _ in p.PICO_MOUNT_HOLES))
    _wing_overhang = p.EXO_LOWER_WING_HALF_Y - 55.0
    if abs(_rear_overhang - 12.5) > 1e-6 or abs(_pico_beyond_no1 - 3.2) > 1e-6 or abs(_wing_overhang - 19.5) > 1e-6:
        raise AssertionError(
            f"Finding 27 overhang changed: rear={_rear_overhang:.2f} (exp 12.5), "
            f"Pico beyond NO.1={_pico_beyond_no1:.2f} (exp 3.2), "
            f"wing={_wing_overhang:.2f} (exp 19.5)"
        )
    print(f"  [WARN] Finding 27 overhangs (documented, Pico + wing-root ribs added, run the ASSEMBLY.md flex test on assembly): "
          f"tub rear cantilever {_rear_overhang:.1f} mm, Pico rear mounts "
          f"{_pico_beyond_no1:.1f} mm beyond NO.1 edge, wings {_wing_overhang:.1f} mm/side")

    return parts


# Full-assembly interference allowlist: top-level child pairs whose overlap is a
# known stock-hardware reference-model contact, not a v2 design interference.
# Every pair below was found by running verify_assemblies (2026-11-30) and
# triaged individually. NO v2 printable part and NO electronics pair is listed:
# the exo shells and all electronics have zero assembly interference.
# Anything not listed here FAILS the build.
# Categories:
#  (a) no-bore: a shaft/standoff passes through a solid part that in reality has
#      a bore/clearance hole (axle through wheel hub / gear / bracket, standoff
#      through motor-bracket foot). The model has no bore; the overlap is the
#      shaft volume inside the solid.
#  (b) mounting contact: two parts that are bolted / seated together share a
#      small modelled volume at their joint (horn on servo spline, tie/drag
#      links at the knuckle arm ball, wheel hub against gear, motor can against
#      bracket foot, carrier plate front edge inside the foam bumper).
#  (c) FIXED 2026-11-30: the stock-kit KCD11 switch body used to overlap the
#      (35, -44) NO.23 standoff by 0.3 mm in plan (3.96 mm^3). Root cause was
#      two modelled dimensions, not the positions (both are from the user's 2D
#      CAD and are not moved): the switch body was 8.6 mm wide (vendor KCD11
#      body is 8.5 mm) and the standoff was a Ø6.0 mm round cylinder (real M3
#      brass standoffs are hex, 4.7 mm across flats — Liam measured 4.7 mm A/F
#      2026-11-30, not the standard 5.5 mm). Fix: body 13.3 x 8.5 mm,
#      hex standoffs with a flat normal to Y (2.35 mm extent toward the switch),
#      switch solid 0.1 mm toward +Y inside its cutout. Clearance is now
#      ~0.50 mm — still orientation-dependent: install the (35, -44)
#      standoff flat-toward-switch. KCD11 body ~8.5 mm confirmed by Liam
#      2026-11-30 (see params.py).
#  (d) FIXED 2026-11-30: the modelled RS365 can (centre (11, 37), radius 13.75)
#      is only 11.9 mm from the axle axis, so a single through-axle passed
#      through both cans (702.40 mm^3) and both Hall PCBs (5.50 mm^3). Root
#      cause was the axle, NOT the motor position: MOTOR_Z_CENTER = 32.5 + 4.5
#      is an offset, not the 1:4.5 gear ratio (the 4.5 coincidence is not a
#      mesh distance), and centre Z ~37.3 mm is confirmed by the chassis
#      rear-view drawing. The real kit has TWO independent Ø4.0 mm wheel shafts
#      (BOM NO. 8, x2; dual-motor independent drive), one per wheel, from the
#      motor-bracket bearing (Y = +/-49.0) to the wheel outer face (Y =
#      +/-91.0) — a through-axle would lock the wheels together. The motor
#      pinion is not modelled, so the pinion/54T gear mesh is unverified:
#      measure the pinion tooth count and module (or the 54T gear pitch
#      diameter) to check it.
#  (e) press-fit: brass M3 heat-set stack inserts (OD 4.2) in dia-4.0 pockets
#      (A-C2) — 0.1 mm radial interference by design (recommended printed hole
#      dia 4.0 for an OD-4.2 insert). ~6.4 mm^3 per insert. The insert is
#      retained by the press fit; the stack bolt clamping does not depend on it.
ASSEMBLY_OVERLAP_ALLOWLIST: set[frozenset] = {
    # (a) standoffs through motor-bracket feet (no bore modelled)
    frozenset({"NO23_brass_standoff_0", "NO6_motor_bracket_right"}),
    frozenset({"NO23_brass_standoff_1", "NO6_motor_bracket_left"}),
    # (a) each independent rear wheel shaft through its own wheel / gear /
    # bracket (no bore modelled); the shafts no longer reach the motor cans or
    # Hall PCBs, so those pairs are NOT allowlisted anymore.
    frozenset({"NO8_rear_axle_left", "NO3_rear_wheel_left"}),
    frozenset({"NO8_rear_axle_right", "NO3_rear_wheel_right"}),
    frozenset({"NO8_rear_axle_left", "NO7_gear_54T_left"}),
    frozenset({"NO8_rear_axle_right", "NO7_gear_54T_right"}),
    frozenset({"NO8_rear_axle_left", "NO6_motor_bracket_left"}),
    frozenset({"NO8_rear_axle_right", "NO6_motor_bracket_right"}),
    # (b) mounting contacts
    frozenset({"NO3_rear_wheel_left", "NO7_gear_54T_left"}),
    frozenset({"NO3_rear_wheel_right", "NO7_gear_54T_right"}),
    frozenset({"NO5_RS365_can_left", "NO6_motor_bracket_left"}),
    frozenset({"NO5_RS365_can_right", "NO6_motor_bracket_right"}),
    frozenset({"NO3_front_wheel_left", "NO16_knuckle_left"}),
    frozenset({"NO3_front_wheel_right", "NO16_knuckle_right"}),
    frozenset({"NO16_knuckle_left", "NO15_front_tie_rod_long"}),
    frozenset({"NO16_knuckle_right", "NO15_front_tie_rod_long"}),
    frozenset({"NO16_knuckle_right", "NO15_drag_link_short"}),
    frozenset({"NO15_front_tie_rod_long", "NO15_drag_link_short"}),
    frozenset({"NO11_MG996R_servo", "NO12_servo_horn_upward"}),
    frozenset({"NO12_servo_horn_upward", "NO15_drag_link_short"}),
    frozenset({"bumper_carrier_plate", "NO4_foam_bumper"}),
    # (e) press-fit: stack inserts vs the printed part they are pressed into.
    frozenset({"stack_insert_lower_0", "exo_lower_tub_petg"}),
    frozenset({"stack_insert_lower_1", "exo_lower_tub_petg"}),
    frozenset({"stack_insert_lower_2", "exo_lower_tub_petg"}),
    frozenset({"stack_insert_lower_3", "exo_lower_tub_petg"}),
    frozenset({"stack_insert_upper_0", "exo_upper_deck_petg"}),
    frozenset({"stack_insert_upper_1", "exo_upper_deck_petg"}),
    frozenset({"stack_insert_upper_2", "exo_upper_deck_petg"}),
    frozenset({"stack_insert_upper_3", "exo_upper_deck_petg"}),
}


def verify_assemblies(
    stock_asm: b3d.Compound,
    full_asm_picam: b3d.Compound,
    full_asm_d435: b3d.Compound,
) -> None:
    """Pairwise B-Rep interference between the top-level children of each assembly.

    This is a top-level check only: overlaps *inside* a single Compound child
    (e.g. inside the RPLIDAR model) are covered by the targeted checks in
    verify_all_geometry, not here. Pairs in ASSEMBLY_OVERLAP_ALLOWLIST are
    reported, not failed; every other overlap > 1e-3 mm^3 fails the build.
    """
    print("\n=== 2b. Checking full assemblies for B-Rep interference (top-level children) ===")
    for asm_name, asm in (
        ("stock_kit_assembly", stock_asm),
        ("full_amr_assembly", full_asm_picam),
        ("full_amr_realsense_assembly", full_asm_d435),
    ):
        children = list(asm.children)
        n_checked = 0
        for i, a in enumerate(children):
            for b in children[i + 1 :]:
                n_checked += 1
                vol = _overlap_volume(a, b)
                if vol > 1e-3:
                    pair = frozenset({getattr(a, "label", "") or "unlabeled", getattr(b, "label", "") or "unlabeled"})
                    if pair in ASSEMBLY_OVERLAP_ALLOWLIST:
                        print(f"  [ALLOWLIST] {asm_name}: {sorted(pair)} = {vol:.2f} mm^3")
                    else:
                        raise AssertionError(
                            f"Assembly interference: {asm_name}: {sorted(pair)} overlap {vol:.4f} mm^3 "
                            f"(not in ASSEMBLY_OVERLAP_ALLOWLIST - triage it: real interference, or a "
                            f"no-bore modelling simplification to document in the allowlist)"
                        )
        print(f"  [OK] {asm_name}: {len(children)} top-level children, {n_checked} pairwise checks")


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
        elec["fuse_holder_10a"],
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
    verify_assemblies(stock_asm, full_asm_picam, full_asm_d435)
    export_cad_files(parts, stock_asm, full_asm_picam, full_asm_d435)
    render_views(parts, stock_asm, full_asm_picam, full_asm_d435)
    print("\nALL CHECKS, EXPORTS & RENDERS SUCCEEDED.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
