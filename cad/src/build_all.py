#!/usr/bin/env python3
"""Build, B-Rep verify, export (STEP + STL), and headless-render all v2 Exo-Cage AMR artifacts.

Checks actually performed by this script: part.is_valid, flat-Z / 180 mm bed fit,
pairwise B-Rep interference (tolerance 1e-3 mm^3, NOT 0.0 mm^3) across both camera
modes and steer angles, analytic wall margins (a documented tripwire set,
NOT a blanket >= 2.20 mm rule: default threshold 2.20 mm, with per-entry
thresholds in MARGIN_MIN_OVERRIDES - e.g. STC wall 1.20 mm, buck gaps
0.5-1.0 mm, motor-can 0.25 mm, FFC and harness gaps 0.5-0.6 mm,
Jetson-nut / STC-wall / trunk-cable / wing-rib / IMU-to-LMD gaps
0.30-0.75 mm), and top-level assembly
interference checks (see verify_assemblies). build123d-mcp `validate` / `analyze_printability` are NOT run
by this script and no validation log is produced - do not claim those results
from a build_all.py run.

Run inside Docker (`amr-build123d-mcp:latest`):
  docker run --rm -u 1001:1001 -e HOME=/tmp \
    -v /home/ubuntu/ws:/home/ubuntu/ws -w /home/ubuntu/ws/amr \
    --entrypoint python3 amr-build123d-mcp:latest \
    -u cad/src/build_all.py

PNG renders are OFF by default: the render phase (phase 5) costs ~4-5 min on
arm64 (fixed in round 19 via identity-aware leaf flattening + VTK cleanup) and
is only a visual aid - the STEP exports + interference checks are what matter.
Render on demand with AMR_RENDER=1 (add `-e AMR_RENDER=1` to the
docker run above); the success line then reads
`ALL CHECKS, EXPORTS & RENDERS SUCCEEDED.` instead of
`ALL CHECKS & EXPORTS SUCCEEDED (renders skipped).`
"""

from __future__ import annotations

import gc
import math
import os
import sys
import tempfile
from pathlib import Path
from typing import Iterable

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

import build123d as b3d

from cad.src import params as p
from cad.src.analytic_margins import check_all_margins, check_finding27_overhangs
from cad.src.brep_verify import assert_no_overlap as _assert_no_overlap
from cad.src.brep_verify import overlap_volume as _overlap_volume
from cad.src.camera_mounts import make_camera_v2_mount, make_realsense_d435i_mount
from cad.src.exo_chassis import (
    make_exo_electronics_refs,
    make_exo_lidar_crown,
    make_exo_lower_tub,
    make_exo_rear_spacer_35mm,
    make_exo_upper_deck,
    make_full_amr_assembly,
)
from cad.src.stock_chassis import (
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


def _assert_dist_at_least(desc: str, d_actual: float, d_min: float) -> None:
    if d_actual + 1e-6 < d_min:
        raise AssertionError(f"Clearance violation [{desc}]: {d_actual:.3f} mm < required {d_min:.3f} mm")


def verify_all_geometry() -> dict[str, b3d.Part]:
    """Run B-Rep validity, Bambu A1 mini bed-fit, dual-camera interference & wall-margin checks."""
    print("=== 1. Building & validating individual B-Rep parts ===")
    parts = {
        "stock_metal_base_no1": make_stock_metal_base_no1(z_offset=0.0),
        "exo_lower_tub": make_exo_lower_tub(z_offset=0.0),
        "exo_upper_deck": make_exo_upper_deck(z_offset=0.0),
        "exo_lidar_crown": make_exo_lidar_crown(z_offset=0.0),
        "exo_rear_spacer_35mm": make_exo_rear_spacer_35mm(z_offset=0.0),
        "camera_v2_mount": make_camera_v2_mount(z_offset=0.0),
        "realsense_d435i_mount": make_realsense_d435i_mount(z_offset=0.0),
    }

    printable_names = {
        "exo_lower_tub",
        "exo_upper_deck",
        "exo_lidar_crown",
        "exo_rear_spacer_35mm",
        "camera_v2_mount",
        "realsense_d435i_mount",
    }

    for name, part in parts.items():
        if not part.is_valid:
            raise AssertionError(f"Invalid B-Rep solid: {name}")
        bb = part.bounding_box()
        # Round 17: the "acrylic" density branch is dead - no acrylic part
        # remains since the NO.2 plate was deleted in round 16.
        density = STEEL_DENSITY_G_CM3 if "metal" in name else PETG_DENSITY_G_CM3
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
        if lidar_bb.max.Z > p.LIDAR_TOP_Z + 1e-6:  # 1e-6 tolerance: bbox max is 195.50 mm to float precision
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

    print("  [OK] Zero 3D B-Rep interference (no overlap above 1e-3 mm^3) in BOTH Pi Camera V2 & RealSense D435i builds (steer 0 / +/-25.2 deg)")
    print(f"  [OK] Overall turret top Z = {elec_picam['rplidar_a1m8'].bounding_box().max.Z:.2f} mm (scan Z = {p.LIDAR_SCAN_Z:.1f} mm)")
    print(f"  [OK] Pi Cam V2 below scan plane   = {(p.LIDAR_SCAN_Z - elec_picam['camera'].bounding_box().max.Z):.2f} mm")
    print(f"  [OK] RealSense D435i below scan   = {(p.LIDAR_SCAN_Z - elec_d435['camera'].bounding_box().max.Z):.2f} mm")
    print(
        f"  [OK] Wi-Fi T2U Plus behind crown  = {(p.EXO_CROWN_X_MIN - (p.T2U_HINGE_CX + p.T2U_ANT_BASE_D / 2.0)):.2f} mm "
        f"(tip Z = {wifi_bb0.max.Z:.1f} mm, rear shadow ~{ant_shadow_deg:.1f} deg)"
    )
    print(f"  [OK] STC-A0317-R01 below scan     = {(p.LIDAR_SCAN_Z - stc_bb0.max.Z):.2f} mm (top Z = {stc_bb0.max.Z:.1f} mm)")
    _gear_module = 2.0 * p.GEAR_CENTRE_DIST / (p.MOTOR_PINION_TEETH + p.GEAR_54T_TEETH)
    if p.GEAR_MESH_VERIFIED:
        print(
            f"  [OK] Gear mesh VERIFIED (finding 6, blind round 6; re-measured round 18): 12T pinion / 54T gear, "
            f"centre distance {p.GEAR_CENTRE_DIST:.1f} mm (measured 2026-12-02: 33.8 mm caliper across the meshed pair), 54T tip dia "
            f"{p.GEAR_54T_D:.1f} mm, 12T tip dia {p.MOTOR_PINION_TIP_D:.1f} mm, "
            f"module {_gear_module:.3f} mm (standard m0.5 toy gearing - theoretical centre 16.5 mm, "
            f"measured 16.6 mm, 0.1 mm backlash)."
        )
    else:
        print(
            f"  [WARN] Gear mesh UNVERIFIED (finding 6, round 18): 12T pinion / 54T gear, "
            f"centre distance {p.GEAR_CENTRE_DIST:.3f} mm -> module {_gear_module:.3f} mm "
            f"(standard m0.5); gear tip dia {p.GEAR_54T_D:.1f} mm, pinion tip dia "
            f"{p.MOTOR_PINION_TIP_D:.1f} mm. Centre 16.6 mm is measured (33.8 mm caliper "
            f"across the meshed pair, 2026-12-02); the mesh stays UNVERIFIED until the "
            f"re-cut fit-test #9 gauge is hand-turned on hardware at 16.6 mm."
        )
    # Hardware-aligned 6-anchor check (r26+; round 30b: 35 mm standoffs, no shims,
    # MIXED stock — 2x MF brass front + 4x FF plastic rear/mid):
    # all 6 bought 35.0 mm standoffs ((-13, +/-44), (35, +/-44), (77.7, +/-39.35))
    # sit directly on NO. 1 and are clamped by 6x M3 x 10 button-head screws +
    # washers (6.5 mm thread engagement). Under NO. 1: 2x MF stud tips Z = 16.5 mm;
    # 4x FF M3 x 8 socket-head bottoms Z = 16.0 mm are the lowest point.
    _anchor_eng = p.TUB_ANCHOR_MIDFRONT_BOLT_L - (
        p.TUB_ANCHOR_WASHER_T + p.EXO_FLOOR_T
    )
    _no23_stud_tip_z = p.NO1_Z_TOP - p.TUB_ANCHOR_NO23_STUD_L
    _no23_ff_screw_bot_z = p.NO1_Z_BOT - p.STACK_BOLT_HEAD_H
    if abs(p.TUB_ANCHOR_MIDFRONT_BOLT_L - 10.0) > 1e-6 or _anchor_eng < 4.0:
        raise AssertionError(
            f"6x tub anchor bolts must be M3 x 10 with >= 4.0 mm engagement, got "
            f"M3 x {p.TUB_ANCHOR_MIDFRONT_BOLT_L:.1f} ({_anchor_eng:.1f} mm engagement)"
        )
    if p.NO23_FF_BOTTOM_SCREW_ENG < 4.0:
        raise AssertionError(
            f"4x FF bottom screws need >= 4.0 mm engagement into the standoff, got "
            f"{p.NO23_FF_BOTTOM_SCREW_ENG:.1f} mm (M3 x {p.NO23_FF_BOTTOM_SCREW_L:.1f} through {p.NO1_THICKNESS:.1f} mm NO.1)"
        )
    print(
        f"  [OK] 6x tub anchors M3 x 10 ({_anchor_eng:.1f} mm engagement); "
        f"2x MF stud tips Z = {_no23_stud_tip_z:.1f} mm; "
        f"4x FF M3 x 8 socket-head bottoms Z = {_no23_ff_screw_bot_z:.1f} mm (lowest point; ground clearance elsewhere 19.0 mm)"
    )

    print("\n=== 3. Checking wall margins (default >= 2.20 mm, per-entry tripwires in MARGIN_MIN_OVERRIDES) ===")
    for m_name, val, req in check_all_margins(p):
        print(f"  [OK] {m_name:<40} = {val:5.2f} mm (>= {req:.2f} mm)")

    _rear_overhang, _pico_beyond_no1, _wing_overhang = check_finding27_overhangs(p)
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
#  (a) no-bore: a shaft passes through a solid part that in reality has a
#      bore/clearance hole (axle through wheel hub / gear / bracket). The
#      model has no bore; the overlap is the shaft volume inside the solid.
#      (Blind round 8: the standoff-through-bracket-foot pairs were deleted
#      with the (-13, +/-44) NO.23 standoffs, which stood off-plate behind
#      NO.2 - see stock_chassis.py make_stock_kit_assembly.)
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
#  (d) FIXED 2026-11-30: the modelled RS365 can (centre (15.12, 39.35),
#      radius 13.75) is ~13.0 mm from the axle axis, so a single
#      through-axle passed through both cans (702.40 mm^3) and both Hall
#      PCBs (5.50 mm^3). Root cause was the axle, NOT the motor position:
#      the old MOTOR_Z_CENTER = 32.5 + 4.5 was an offset, not the 1:4.5
#      gear ratio (the 4.5 coincidence is not a mesh distance).
#      MOTOR_Z_CENTER is now 39.35 (Liam caliper 2026-12-01: can top
#      32.1 mm above the NO.1 top surface; the old ~37.0 mm from the
#      chassis rear-view drawing was 2.35 mm low — see params.py). The
#      real kit has TWO independent Ø4.0 mm wheel shafts (BOM NO. 8, x2;
#      dual-motor independent drive), one per wheel, from the
#      motor-bracket bearing (Y = +/-49.0) to the wheel outer face (Y =
#      +/-91.0) — a through-axle would lock the wheels together. The
#      motor pinion IS modelled now (blind round 6): pinion + shaft +
#      gear as one mesh compound per side in stock_chassis.py, using
#      Liam's measured geometry (centre 16.6 mm, 54T tip 27.7 / 12T tip
#      6.7 — standard m0.5 toy gearing, theoretical centre 16.5 mm;
#      the old 14.0 mm centre was a wrong measurement, disproven by the
#      failed fit-test #9 (round 18); GEAR_MESH_VERIFIED = False in
#      params.py until the re-cut #9 gauge is hand-turned at 16.6 mm).
#  (e) press-fit: brass M3 heat-set stack inserts (OD 4.2) in dia-4.0 pockets
#      (A-C2) — 0.1 mm radial interference by design (recommended printed hole
#      dia 4.0 for an OD-4.2 insert). ~10.3 mm^3 per insert (8.0 mm insert,
#      blind round 8; was ~6.4 mm^3 at 5.0 mm). The insert is
#      retained by the press fit; the stack bolt clamping does not depend on it.
ASSEMBLY_OVERLAP_ALLOWLIST: set[frozenset] = {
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


def verify_pulled_flush_underfloor() -> None:
    """Prove all pulled-flush under-tub parts clear each other, studs/nuts, cover & tub at the tub floor."""
    print("\n=== 2c. Checking pulled-flush under-tub parts ===")
    elec = make_exo_electronics_refs(camera_mode="pi_cam_v2")
    tub = make_exo_lower_tub(z_offset=p.EXO_LOWER_Z_BOT)
    pulled = ("dc5521_charge_jack", "fuse_holder_10a", "xt30_discharge")
    others = (
        "lmd_left",
        "lmd_right",
        "pico",
        "imu_mpu9250",
        "switch_eten1021",
        "buck1",
        "buck2",
    )
    moved_parts: dict[str, b3d.Shape] = {}
    for name in pulled:
        part = elec[name]
        top_z = part.bounding_box().max.Z
        dz = p.EXO_LOWER_Z_BOT - top_z
        print(f"  [OK] {name}: top Z = {top_z:.2f} mm, pull distance to floor = {dz:.2f} mm")
        moved_parts[name] = b3d.Pos(0.0, 0.0, dz) * part if abs(dz) > 1e-9 else part
    for name in pulled:
        moved = moved_parts[name]
        for other_name in others:
            vol = _overlap_volume(moved, elec[other_name])
            if vol > 1e-3:
                raise AssertionError(
                    f"Pulled-flush interference: {name} (pulled to Z {p.EXO_LOWER_Z_BOT:.1f}) vs "
                    f"{other_name} overlap {vol:.4f} mm^3"
                )
        vol_tub = _overlap_volume(moved, tub)
        if vol_tub > 1e-3:
            raise AssertionError(
                f"Pulled-flush interference: {name} (pulled to Z {p.EXO_LOWER_Z_BOT:.1f}) vs "
                f"exo_lower_tub overlap {vol_tub:.4f} mm^3"
            )
        for other_name in pulled:
            if other_name <= name:
                continue
            vol = _overlap_volume(moved, moved_parts[other_name])
            if vol > 1e-3:
                raise AssertionError(
                    f"Pulled-flush interference: {name} (pulled to Z {p.EXO_LOWER_Z_BOT:.1f}) vs "
                    f"{other_name} overlap {vol:.4f} mm^3"
                )
    print("  [OK] pulled-flush under-tub parts: 0.00 mm^3 overlap on every pair")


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


def _is_identity_loc(loc: b3d.Location | None) -> bool:
    if loc is None:
        return True
    pos = loc.position
    ori = loc.orientation
    return (
        abs(pos.X) < 1e-12
        and abs(pos.Y) < 1e-12
        and abs(pos.Z) < 1e-12
        and abs(ori.X) < 1e-12
        and abs(ori.Y) < 1e-12
        and abs(ori.Z) < 1e-12
    )


def _flatten_colored_shapes(shape: b3d.Shape) -> list[tuple[b3d.Shape, tuple[float, float, float], float]]:
    """Flatten Compound hierarchy into world-transformed leaf shapes preserving color and alpha."""
    out: list[tuple[b3d.Shape, tuple[float, float, float], float]] = []
    default_rgb = (0.75, 0.78, 0.82)
    ident = b3d.Location()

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
            node_loc = getattr(node, "location", None)
            if _is_identity_loc(node_loc):
                next_loc = parent_loc
            elif _is_identity_loc(parent_loc):
                next_loc = node_loc
            else:
                next_loc = parent_loc * node_loc
            for ch in children:
                walk(ch, next_loc, rgb, alpha)
        else:
            leaf_world = node if _is_identity_loc(parent_loc) else (parent_loc * node)
            out.append((leaf_world, rgb, alpha))

    walk(shape, ident, default_rgb, 1.0)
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
    import vtk
    from build123d_mcp.tools.render import _ensure_display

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

    renderer.RemoveAllViewProps()
    win.Finalize()
    del w2i, writer, win, renderer
    gc.collect()


def render_views(
    parts: dict[str, b3d.Part],
    stock_asm: b3d.Compound,
    full_asm_picam: b3d.Compound,
    full_asm_d435: b3d.Compound,
) -> None:
    """Render stock kit, front/rear 3/4 views, RealSense build, Level-1 tub layout & printable sheet."""
    from PIL import Image, ImageDraw

    print("\n=== 5. Rendering PNG views ===")
    RENDERS_DIR.mkdir(parents=True, exist_ok=True)
    _TESSELLATION_CACHE.clear()

    _render_vtk_scene(
        [(stock_asm, None, 1.0)],
        RENDERS_DIR / "stock_kit_iso.png",
        cam_dir=(1.1, -1.25, 0.85),
        view_up=(0.0, 0.0, 1.0),
        zoom=1.18,
    )
    _TESSELLATION_CACHE.clear()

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
    _TESSELLATION_CACHE.clear()

    _render_vtk_scene(
        [(full_asm_d435, None, 1.0)],
        RENDERS_DIR / "full_amr_realsense_iso.png",
        cam_dir=(1.10, -1.20, 0.72),
        view_up=(0.0, 0.0, 1.0),
        zoom=1.16,
    )
    _TESSELLATION_CACHE.clear()

    # Close-up Level-1 exo_lower_tub layout preview
    tub = make_exo_lower_tub(z_offset=p.EXO_LOWER_Z_BOT)
    elec = make_exo_electronics_refs(camera_mode="pi_cam_v2")
    tub_items = [
        tub,
        elec["pico"],
        elec["imu_mpu9250"],
        elec["lmd_left"],
        elec["lmd_right"],
        elec["buck1"],
        elec["buck2"],
        elec["switch_eten1021"],
        elec["dc5521_charge_jack"],
        elec["xt30_discharge"],
        elec["fuse_holder_10a"],
    ]
    _render_vtk_scene(
        [(item, None, 1.0) for item in tub_items],
        RENDERS_DIR / "exo_lower_tub_layout.png",
        cam_dir=(0.60, -0.80, 1.15),
        view_up=(0.0, 0.0, 1.0),
        zoom=1.20,
    )
    _TESSELLATION_CACHE.clear()

    # Composite printable 4x2 sheet for all 6 PETG parts
    with tempfile.TemporaryDirectory() as tmp:
        specs = [
            ("exo_lower_tub (Level 1 + 4 Pillars)", "exo_lower_tub", (0.8, -1.0, 0.9), (0.0, 0.0, 1.0), 1.05),
            ("exo_upper_deck (Compact + Nose)", "exo_upper_deck", (-0.85, -1.0, 0.9), (0.0, 0.0, 1.0), 1.05),
            ("exo_lidar_crown (A1M8-R5 + STC)", "exo_lidar_crown", (0.7, -0.9, 1.0), (0.0, 0.0, 1.0), 1.02),
            ("camera_v2_mount (45-deg Arch)", "camera_v2_mount", (1.0, -1.0, 0.9), (0.0, 0.0, 1.0), 0.98),
            ("realsense_d435i_mount (D435i)", "realsense_d435i_mount", (1.0, -1.0, 0.9), (0.0, 0.0, 1.0), 0.98),
            ("exo_rear_spacer_35mm (Obsolete 0x)", "exo_rear_spacer_35mm", (1.0, -1.0, 0.7), (0.0, 0.0, 1.0), 0.90),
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
        _TESSELLATION_CACHE.clear()

        sheet = Image.new("RGB", (2400, 920), (245, 247, 250))
        draw = ImageDraw.Draw(sheet)
        for i, (label, p_png) in enumerate(panels):
            col = i % 4
            row = i // 4
            x0, y0 = col * 600, row * 460
            im = Image.open(p_png).convert("RGB")
            sheet.paste(im, (x0, y0 + 36))
            draw.text((x0 + 18, y0 + 10), label, fill=(25, 25, 30))
        sheet.save(RENDERS_DIR / "printable_parts_sheet.png")

    for png in sorted(RENDERS_DIR.glob("*.png")):
        im = Image.open(png)
        print(f"  PNG  -> {png.relative_to(REPO_ROOT)} ({im.size[0]}x{im.size[1]}, {png.stat().st_size // 1024} KB)")


def main() -> int:
    check_only = "--check-only" in sys.argv[1:] or os.environ.get("AMR_CHECK_ONLY", "").strip().lower() in (
        "1",
        "true",
        "yes",
    )
    parts = verify_all_geometry()
    stock_asm = make_stock_kit_assembly(steer_deg=0.0)
    full_asm_picam = make_full_amr_assembly(steer_deg=0.0, camera_mode="pi_cam_v2")
    full_asm_d435 = make_full_amr_assembly(steer_deg=0.0, camera_mode="realsense_d435i")
    verify_assemblies(stock_asm, full_asm_picam, full_asm_d435)
    verify_pulled_flush_underfloor()
    if check_only:
        print("\nALL CHECKS SUCCEEDED (--check-only; STEP/STL exports and renders skipped).")
        return 0
    # Export & render clean assemblies without chunky wire/zip-tie keepout boxes
    show_routing = os.environ.get("AMR_SHOW_ROUTING", "").strip().lower() in ("1", "true", "yes")
    if not show_routing:
        full_asm_picam = make_full_amr_assembly(steer_deg=0.0, camera_mode="pi_cam_v2", include_routing=False)
        full_asm_d435 = make_full_amr_assembly(steer_deg=0.0, camera_mode="realsense_d435i", include_routing=False)
    export_cad_files(parts, stock_asm, full_asm_picam, full_asm_d435)
    # PNG renders are OFF by default (AMR_RENDER=1 to render): phase 5
    # costs ~4-5 min on arm64 (fixed in round 19).
    if os.environ.get("AMR_RENDER", "").strip().lower() in ("1", "true", "yes"):
        render_views(parts, stock_asm, full_asm_picam, full_asm_d435)
        print("\nALL CHECKS, EXPORTS & RENDERS SUCCEEDED.")
    else:
        print("\nPNG renders skipped (set AMR_RENDER=1 to render).")
        print("ALL CHECKS & EXPORTS SUCCEEDED (renders skipped).")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
