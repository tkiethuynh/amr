"""Custom printable PETG upper decks (Decks 1-3) and full AMR assembly in build123d.

Decks bolt directly onto the stock NO. 1 flat 2.0 mm metal chassis holes without drilling steel.
All plates fit comfortably inside a Bambu Lab A1 mini (180 x 180 mm) build volume.
"""

from __future__ import annotations

from typing import Dict

import build123d as b3d

from . import params as p
from .stock_chassis import (
    _color_part,
    make_rocker_switch_no34,
    make_stock_hardware_refs,
    make_stock_metal_base_no1,
)


def _rounded_rect_plate_sketch(outline_pts=None, fillet_r: float = p.PLATE_CORNER_R) -> None:
    """Create shared 140 x 104 mm (or custom polygon) outer perimeter with outer standoff holes."""
    if outline_pts is None:
        with b3d.Locations(((p.PLATE_X_MIN + p.PLATE_X_MAX) / 2.0, 0.0)):
            b3d.RectangleRounded(p.PLATE_X_MAX - p.PLATE_X_MIN, 2.0 * p.PLATE_HALF_W, fillet_r)
    else:
        b3d.Polygon(outline_pts, align=None)
        b3d.fillet(b3d.vertices(), radius=fillet_r)
    with b3d.Locations(*p.OUTER_STANDOFF_HOLES):
        b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)


def _subtract_slot(cx: float, cy: float, sx: float, sy: float, r: float) -> None:
    with b3d.Locations((cx, cy)):
        b3d.RectangleRounded(sx, sy, r, mode=b3d.Mode.SUBTRACT)


def make_deck1_plate(z_offset: float = 0.0) -> b3d.Part:
    """Deck 1 (Power & Real-Time Control): bolts onto stock NO. 1 holes, includes NO. 34 switch cutout."""
    with b3d.BuildPart() as bp:
        with b3d.BuildSketch():
            _rounded_rect_plate_sketch(p.DECK1_OUTLINE_PTS, p.PLATE_CORNER_R)
            # Remaining stock NO. 1 mounting holes (coaxial (-13, +/-44) already in OUTER_STANDOFF_HOLES)
            extra_holes = [pt for pt in p.DECK1_STOCK_MOUNT_HOLES if pt not in p.OUTER_STANDOFF_HOLES]
            with b3d.Locations(*extra_holes):
                b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
            # Dual wire pass-through slots
            _subtract_slot(*p.DECK1_REAR_SLOT)
            _subtract_slot(*p.DECK1_FRONT_SLOT)
            # Included NO. 34 snap-in rocker power switch cutout on -Y margin
            with b3d.Locations(p.NO34_DECK1_CENTER):
                b3d.RectangleRounded(p.NO34_CUTOUT_L, p.NO34_CUTOUT_W, p.NO34_CUTOUT_R, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=p.DECK_T)
    part = bp.part
    if z_offset != 0.0:
        part = b3d.Pos(0.0, 0.0, z_offset) * part
    return _color_part(part, "deck1_power_control_plate", (0.92, 0.44, 0.14))


def make_deck2_plate(z_offset: float = 0.0) -> b3d.Part:
    """Deck 2 (Compute & Forward Vision): NVIDIA Jetson Nano 2GB M2.5 slots + Camera V2 mount."""
    with b3d.BuildPart() as bp:
        with b3d.BuildSketch():
            _rounded_rect_plate_sketch()
            # Jetson Nano 2GB (P3542) M2.5 Y-adjustment slots
            slot_pts = [(jx, sy * p.JETSON_SLOT_Y_MID) for jx in p.JETSON_SLOT_XS for sy in (-1.0, 1.0)]
            with b3d.Locations(*slot_pts):
                b3d.SlotOverall(width=p.JETSON_SLOT_LEN, height=p.JETSON_SLOT_W, rotation=90.0, mode=b3d.Mode.SUBTRACT)
            # Underside cooling cutout & rear USB/power pass-through slot
            _subtract_slot(*p.DECK2_COOLING_SLOT)
            _subtract_slot(*p.DECK2_REAR_SLOT)
            # Forward Raspberry Pi Camera V2 mount holes & CSI2 FFC ribbon slot
            with b3d.Locations(*p.CAM_MOUNT_HOLES):
                b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
            _subtract_slot(*p.CAM_FFC_SLOT)
        b3d.extrude(amount=p.DECK_T)
    part = bp.part
    if z_offset != 0.0:
        part = b3d.Pos(0.0, 0.0, z_offset) * part
    return _color_part(part, "deck2_compute_camera_plate", (0.94, 0.50, 0.18))


def make_deck3_plate(z_offset: float = 0.0) -> b3d.Part:
    """Deck 3 (360-deg LiDAR Bridge): SLAMTEC RPLIDAR A1M8 risers + Phi33.6 mm motor/cable keyhole."""
    with b3d.BuildPart() as bp:
        with b3d.BuildSketch():
            _rounded_rect_plate_sketch()
            # 4x M2.5 riser holes
            with b3d.Locations(*p.LIDAR_RISER_HOLES):
                b3d.Circle(radius=p.M25_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
            # Merged underside motor + GH1.25/PH2.54-7P connector keyhole cutout
            with b3d.Locations((p.LIDAR_MOTOR_CX, 0.0)):
                b3d.Circle(radius=p.LIDAR_MOTOR_D / 2.0, mode=b3d.Mode.SUBTRACT)
            neck_len = p.LIDAR_KEYHOLE_X_MAX - p.LIDAR_MOTOR_CX
            neck_cx = (p.LIDAR_MOTOR_CX + p.LIDAR_KEYHOLE_X_MAX) / 2.0
            _subtract_slot(neck_cx, 0.0, neck_len, p.LIDAR_KEYHOLE_W, 3.0)
        b3d.extrude(amount=p.DECK_T)
    part = bp.part
    if z_offset != 0.0:
        part = b3d.Pos(0.0, 0.0, z_offset) * part
    return _color_part(part, "deck3_lidar_bridge_plate", (0.96, 0.58, 0.24))


def make_standoffs_and_electronics_refs() -> Dict[str, b3d.Shape]:
    """Build standoffs and reference upper electronics volumes at assembly Z (ground = 0)."""
    refs: Dict[str, b3d.Shape] = {}

    # 1. Deck 0 (NO. 1) -> Deck 1 standoffs (on stock NO. 1 holes; motor bracket holes start above 3 mm flange)
    for idx, (sx, sy) in enumerate(p.DECK1_STOCK_MOUNT_HOLES):
        on_motor_flange = (abs(sx - (-13.0)) < 0.1 or abs(sx - 35.0) < 0.1) and abs(abs(sy) - 44.0) < 0.1
        z_bot = p.NO1_Z_TOP + (p.MOTOR_BRACKET_FLANGE_H if on_motor_flange else 0.0)
        h = p.DECK1_Z_BOT - z_bot
        st = b3d.Pos(sx, sy, z_bot + h / 2.0) * b3d.Cylinder(radius=p.STANDOFF_OD / 2.0, height=h)
        refs[f"standoff_d0_d1_{idx}"] = _color_part(st, f"standoff_d0_d1_{idx}", (0.82, 0.68, 0.26))

    # 2. Coaxial Deck 1->2 and Deck 2->3 M3 x 40 mm standoffs
    for tier, z_base in (("d1_d2", p.DECK1_Z_BOT + p.DECK_T), ("d2_d3", p.DECK2_Z_BOT + p.DECK_T)):
        for idx, (sx, sy) in enumerate(p.OUTER_STANDOFF_HOLES):
            st = b3d.Pos(sx, sy, z_base + p.DECK_TO_DECK_H / 2.0) * b3d.Cylinder(
                radius=p.STANDOFF_OD / 2.0, height=p.DECK_TO_DECK_H
            )
            refs[f"standoff_{tier}_{idx}"] = _color_part(st, f"standoff_{tier}_{idx}", (0.82, 0.68, 0.26))

    # 3. Deck 1 reference electronics (2x LMD18200, 2x Bucks, Pico, NO. 34 Switch)
    d1_top = p.DECK1_Z_BOT + p.DECK_T
    pico = b3d.Pos(54.0, 22.0, d1_top + 4.0) * b3d.Box(51.0, 21.0, 8.0)
    refs["pico"] = _color_part(pico, "RPi_Pico_RP2040", (0.10, 0.55, 0.28))

    lmd_l = b3d.Pos(24.0, 30.0, d1_top + 11.0) * b3d.Box(32.0, 24.0, 22.0)
    lmd_r = b3d.Pos(24.0, -24.0, d1_top + 11.0) * b3d.Box(32.0, 24.0, 22.0)
    refs["lmd_left"] = _color_part(lmd_l, "LMD18200_left", (0.20, 0.24, 0.72))
    refs["lmd_right"] = _color_part(lmd_r, "LMD18200_right", (0.20, 0.24, 0.72))

    buck1 = b3d.Pos(90.0, 18.0, d1_top + 7.5) * b3d.Box(38.0, 26.0, 15.0)
    buck2 = b3d.Pos(90.0, -18.0, d1_top + 7.0) * b3d.Box(32.0, 22.0, 14.0)
    refs["buck1"] = _color_part(buck1, "Buck1_5V_5A", (0.12, 0.45, 0.48))
    refs["buck2"] = _color_part(buck2, "Buck2_Servo_5V", (0.12, 0.45, 0.48))

    refs["switch_no34"] = make_rocker_switch_no34(p.NO34_DECK1_CENTER[0], p.NO34_DECK1_CENTER[1], d1_top)

    # 4. Deck 2 reference compute & camera (Jetson Nano 2GB: 80 x 100 x 29 mm on 5 mm risers)
    d2_top = p.DECK2_Z_BOT + p.DECK_T
    jetson_z0 = d2_top + p.JETSON_STANDOFF_H         # 117.0 mm -> top = 146.0 mm
    jetson = b3d.Pos(43.0, 0.0, jetson_z0 + 14.5) * b3d.Box(80.0, 100.0, 29.0)
    refs["jetson_nano_2gb"] = _color_part(jetson, "Jetson_Nano_2GB_P3542", (0.10, 0.45, 0.18), alpha=0.88)

    cam_bracket = b3d.Pos(107.0, 0.0, d2_top + 12.0) * b3d.Box(12.0, 30.0, 24.0)
    refs["camera_v2"] = _color_part(cam_bracket, "RPi_Camera_V2_IMX219", (0.15, 0.55, 0.35))

    # 5. Deck 3 RPLIDAR A1M8 on 15 mm risers (Z = 155 + 15 = 170 base -> scan Z = 194, motor bot Z = 149)
    d3_top = p.DECK3_Z_BOT + p.DECK_T
    lidar_base_z = d3_top + p.LIDAR_RISER_H        # 170.0 mm
    for idx, (rx, ry) in enumerate(p.LIDAR_RISER_HOLES):
        riser = b3d.Pos(rx, ry, d3_top + p.LIDAR_RISER_H / 2.0) * b3d.Cylinder(
            radius=2.5, height=p.LIDAR_RISER_H
        )
        refs[f"lidar_riser_{idx}"] = _color_part(riser, f"lidar_m25_riser_{idx}", (0.82, 0.68, 0.26))

    # RPLIDAR body (34 mm above base -> Z 170..204, scan plane Z=194) + motor tail (21 mm below -> Z 149..170)
    lidar_plate = b3d.Pos(p.LIDAR_CX - 9.0, 0.0, lidar_base_z + 3.0) * b3d.Box(96.7, 70.3, 6.0)
    lidar_turret = b3d.Pos(p.LIDAR_CX, 0.0, lidar_base_z + 20.0) * b3d.Cylinder(radius=27.8, height=28.0)
    lidar_motor_tail = b3d.Pos(p.LIDAR_MOTOR_CX, 0.0, lidar_base_z - 10.5) * b3d.Cylinder(radius=15.0, height=21.0)
    refs["rplidar_a1m8"] = _color_part(
        b3d.Compound(children=[lidar_plate, lidar_turret, lidar_motor_tail]),
        "SLAMTEC_RPLIDAR_A1M8",
        (0.18, 0.20, 0.24),
    )

    return refs


def make_full_amr_assembly(steer_deg: float = 0.0) -> b3d.Compound:
    """Full 4-tier AMR CAD assembly atop the stock 2.0 mm flat stamped metal base (NO. 1)."""
    children: list[b3d.Shape] = [
        make_stock_metal_base_no1(z_offset=p.NO1_Z_BOT),
        make_deck1_plate(z_offset=p.DECK1_Z_BOT),
        make_deck2_plate(z_offset=p.DECK2_Z_BOT),
        make_deck3_plate(z_offset=p.DECK3_Z_BOT),
    ]
    children.extend(make_stock_hardware_refs(steer_deg=steer_deg).values())
    children.extend(make_standoffs_and_electronics_refs().values())
    return b3d.Compound(label="full_amr_assembly", children=children)
