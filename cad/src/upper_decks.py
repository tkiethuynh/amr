"""Custom printable PETG upper decks (Decks 1-3) and full AMR assembly in build123d.

Decks bolt directly onto the stock NO. 1 flat 2.0 mm metal chassis holes without drilling steel.
All plates and camera mounts fit comfortably inside a Bambu Lab A1 mini (180 x 180 mm) build volume.
"""

from __future__ import annotations

from typing import Dict

import build123d as b3d

from . import params as p
from .camera_mounts import make_camera_v2_mount, make_realsense_d435i_mount
from .electronics import (
    make_buck_converter,
    make_jetson_nano_2gb,
    make_lmd18200_driver,
    make_mpu6050_gy521,
    make_realsense_d435i,
    make_rplidar_a1m8,
    make_rpi_camera_v2,
    make_rpi_pico,
    make_wifi_archer_t2u_plus,
)
from .stock_chassis import (
    _color_part,
    make_rocker_switch_no34,
    make_stock_hardware_refs,
    make_stock_metal_base_no1,
)
from .wifi_mount import make_wifi_t2u_mount


def _rounded_rect_plate_sketch(
    outline_pts=None,
    x_max: float = p.PLATE_X_MAX,
    fillet_r: float = p.PLATE_CORNER_R,
) -> None:
    """Create shared plate perimeter (140 x 104 or extended Deck 2 162 x 104) with outer standoff holes."""
    if outline_pts is None:
        with b3d.Locations(((p.PLATE_X_MIN + x_max) / 2.0, 0.0)):
            b3d.RectangleRounded(x_max - p.PLATE_X_MIN, 2.0 * p.PLATE_HALF_W, fillet_r)
    else:
        b3d.Polygon(outline_pts, align=None)
        b3d.fillet(b3d.vertices(), radius=fillet_r)
    with b3d.Locations(*p.OUTER_STANDOFF_HOLES):
        b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)


def _subtract_slot(cx: float, cy: float, sx: float, sy: float, r: float) -> None:
    with b3d.Locations((cx, cy)):
        b3d.RectangleRounded(sx, sy, r, mode=b3d.Mode.SUBTRACT)


def make_deck1_plate(z_offset: float = 0.0) -> b3d.Part:
    """Deck 1: stock NO. 1 mounts, dual LMD18200 slots, Pico M2, MPU6050 M3, Buck slots & NO. 34 switch."""
    with b3d.BuildPart() as bp:
        with b3d.BuildSketch():
            _rounded_rect_plate_sketch(p.DECK1_OUTLINE_PTS)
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
            # Raspberry Pi Pico 4x M2 holes (47.0 x 11.4 mm pitch)
            with b3d.Locations(*p.PICO_MOUNT_HOLES):
                b3d.Circle(radius=p.M2_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
            # MPU6050 (GY-521) 2x M3 holes (15.5 mm pitch)
            with b3d.Locations(*p.IMU_MOUNT_HOLES):
                b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
            # Dual LMD18200 X-adjustment M2.5 slots
            lmd_slots = [
                (lx, cy + sy * p.LMD_SLOT_Y_OFF)
                for (_, cy) in (p.LMD_LEFT_CENTER, p.LMD_RIGHT_CENTER)
                for lx in p.LMD_SLOT_XS
                for sy in (-1.0, 1.0)
            ]
            with b3d.Locations(*lmd_slots):
                b3d.SlotOverall(width=p.LMD_SLOT_LEN, height=p.LMD_SLOT_W, rotation=0.0, mode=b3d.Mode.SUBTRACT)
            # Dual Buck M3 / zip-tie mounting slots
            with b3d.Locations(*p.BUCK_SLOT_HOLES):
                b3d.SlotOverall(width=p.BUCK_SLOT_LEN, height=p.BUCK_SLOT_W, rotation=0.0, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=p.DECK_T)
    part = bp.part
    if z_offset != 0.0:
        part = b3d.Pos(0.0, 0.0, z_offset) * part
    return _color_part(part, "deck1_power_control_plate", (0.92, 0.44, 0.14))


def make_deck2_plate(z_offset: float = 0.0) -> b3d.Part:
    """Deck 2 (162 x 104 mm): Jetson Nano 2GB + Universal Modular Camera Bay (Pi Cam V2 / RealSense D435i)."""
    with b3d.BuildPart() as bp:
        with b3d.BuildSketch():
            _rounded_rect_plate_sketch(x_max=p.DECK2_X_MAX)
            # Jetson Nano 2GB (P3542) M2.5 Y-adjustment slots
            slot_pts = [(jx, sy * p.JETSON_SLOT_Y_MID) for jx in p.JETSON_SLOT_XS for sy in (-1.0, 1.0)]
            with b3d.Locations(*slot_pts):
                b3d.SlotOverall(width=p.JETSON_SLOT_LEN, height=p.JETSON_SLOT_W, rotation=90.0, mode=b3d.Mode.SUBTRACT)
            # Underside cooling cutout & rear USB/power pass-through slot
            _subtract_slot(*p.DECK2_COOLING_SLOT)
            _subtract_slot(*p.DECK2_REAR_SLOT)
            # Universal Forward Camera Bay (Pi Cam V2 L-bracket today, RealSense D435i brace later)
            with b3d.Locations(*p.CAM_BAY_REAR_M3, *p.CAM_BAY_FRONT_M3):
                b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
            with b3d.Locations(p.CAM_BAY_TRIPOD_HOLE):
                b3d.Circle(radius=p.TRIPOD_1_4_20_D / 2.0, mode=b3d.Mode.SUBTRACT)
            _subtract_slot(*p.CAM_FFC_SLOT)
            # TP-Link Archer T2U Plus AC600 Wi-Fi side cradle (-Y flank)
            with b3d.Locations(*p.WIFI_MOUNT_HOLES):
                b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=p.DECK_T)
    part = bp.part
    if z_offset != 0.0:
        part = b3d.Pos(0.0, 0.0, z_offset) * part
    return _color_part(part, "deck2_compute_camera_plate", (0.94, 0.50, 0.18))


def make_deck3_plate(z_offset: float = 0.0) -> b3d.Part:
    """Deck 3 (360-deg LiDAR Bridge): SLAMTEC RPLIDAR A1M8 risers + Phi33.6 mm motor/cable keyhole."""
    with b3d.BuildPart() as bp:
        with b3d.BuildSketch():
            _rounded_rect_plate_sketch(x_max=p.PLATE_X_MAX)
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


def make_standoffs_and_electronics_refs(camera_mode: str = "pi_cam_v2") -> Dict[str, b3d.Shape]:
    """Build standoffs, electronics modules, and selected camera assembly at assembly Z (ground = 0)."""
    if camera_mode not in ("pi_cam_v2", "realsense_d435i"):
        raise ValueError(f"Unsupported camera_mode={camera_mode!r}")

    refs: Dict[str, b3d.Shape] = {}

    # 1. Deck 0 (NO. 1) -> Deck 1 standoffs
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

    # 3. Deck 1 electronics (Pico, MPU6050, Dual LMD18200, Dual Bucks, NO. 34 Rocker Switch)
    d1_top = p.DECK1_Z_BOT + p.DECK_T
    refs["pico"] = make_rpi_pico(p.PICO_CENTER, d1_top)
    refs["imu_mpu6050"] = make_mpu6050_gy521(p.IMU_CENTER, d1_top)
    refs["lmd_left"] = make_lmd18200_driver(p.LMD_LEFT_CENTER, d1_top, "LMD18200_left")
    refs["lmd_right"] = make_lmd18200_driver(p.LMD_RIGHT_CENTER, d1_top, "LMD18200_right")
    refs["buck1"] = make_buck_converter(p.BUCK1_CENTER, p.BUCK1_SIZE, d1_top, "Buck1_5V_5A")
    refs["buck2"] = make_buck_converter(p.BUCK2_CENTER, p.BUCK2_SIZE, d1_top, "Buck2_Servo_5V")
    refs["switch_no34"] = make_rocker_switch_no34(p.NO34_DECK1_CENTER[0], p.NO34_DECK1_CENTER[1], d1_top)

    # 4. Deck 2 compute, modular forward camera bay & -Y USB Wi-Fi cradle
    d2_top = p.DECK2_Z_BOT + p.DECK_T
    refs["jetson_nano_2gb"] = make_jetson_nano_2gb(d2_top)
    refs["wifi_mount"] = make_wifi_t2u_mount(z_offset=d2_top)
    refs["wifi_t2u_plus"] = make_wifi_archer_t2u_plus(d2_top)

    if camera_mode == "pi_cam_v2":
        refs["camera_mount"] = make_camera_v2_mount(z_offset=d2_top)
        refs["camera"] = make_rpi_camera_v2(p.PICAM_PCB_BACK_X, d2_top + p.PICAM_PCB_Z_BOT_LOCAL)
    else:
        refs["camera_mount"] = make_realsense_d435i_mount(z_offset=d2_top)
        refs["camera"] = make_realsense_d435i(p.D435_X_BACK, d2_top)

    # 5. Deck 3 RPLIDAR A1M8 on 15 mm M2.5 risers
    d3_top = p.DECK3_Z_BOT + p.DECK_T
    refs["rplidar_a1m8"] = make_rplidar_a1m8(d3_top)

    return refs


def make_full_amr_assembly(steer_deg: float = 0.0, camera_mode: str = "pi_cam_v2") -> b3d.Compound:
    """Full 4-tier AMR CAD assembly atop the stock 2.0 mm flat stamped metal base (NO. 1)."""
    children: list[b3d.Shape] = [
        make_stock_metal_base_no1(z_offset=p.NO1_Z_BOT),
        make_deck1_plate(z_offset=p.DECK1_Z_BOT),
        make_deck2_plate(z_offset=p.DECK2_Z_BOT),
        make_deck3_plate(z_offset=p.DECK3_Z_BOT),
    ]
    children.extend(make_stock_hardware_refs(steer_deg=steer_deg).values())
    children.extend(make_standoffs_and_electronics_refs(camera_mode=camera_mode).values())
    lbl = "full_amr_assembly" if camera_mode == "pi_cam_v2" else "full_amr_realsense_assembly"
    return b3d.Compound(label=lbl, children=children)
