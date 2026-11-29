"""Sculpted Open Exo-Cage v2 Chassis (exo_lower_tub, exo_upper_deck, exo_lidar_crown, spacers).

All printable parts sit flat at Z = 0.0 for zero-support PETG printing on a Bambu Lab A1 mini
(180 x 180 x 180 mm), bolt onto the stock 2.0 mm flat stamped metal base (NO. 1) without drilling steel,
and drop overall AMR turret height from 204.0 mm to 158.5 mm (-45.5 mm).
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


def _subtract_slot(cx: float, cy: float, sx: float, sy: float, r: float) -> None:
    with b3d.Locations((cx, cy)):
        b3d.RectangleRounded(sx, sy, r, mode=b3d.Mode.SUBTRACT)


def _x_gusset(y_center: float, thickness_y: float, x_base_at_floor: float, x_wall: float, z0: float, height: float) -> b3d.Part:
    """Support-free triangular gusset sloping up at <= 45 deg toward the pillar wall."""
    plane = b3d.Plane(origin=(0.0, y_center + thickness_y / 2.0, 0.0), x_dir=(1, 0, 0), z_dir=(0, -1, 0))
    with b3d.BuildPart() as bp:
        with b3d.BuildSketch(plane):
            b3d.Polygon(
                [(x_base_at_floor, z0), (x_wall, z0), (x_wall, z0 + height)],
                align=None,
            )
        b3d.extrude(amount=thickness_y)
    return bp.part


def make_exo_rear_spacer_27mm(z_offset: float = 0.0) -> b3d.Part:
    """Support-free 27.0 mm PETG standoff compensating 3.0 mm NO. 6 motor bracket flange (print 4x)."""
    with b3d.BuildPart() as bp:
        with b3d.BuildSketch():
            b3d.Circle(radius=3.8)
            b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=p.EXO_REAR_SPACER_H)
    part = bp.part
    if z_offset != 0.0:
        part = b3d.Pos(0.0, 0.0, z_offset) * part
    return _color_part(part, "exo_rear_spacer_27mm_petg", (0.94, 0.46, 0.12))


def make_exo_lower_tub(z_offset: float = 0.0) -> b3d.Part:
    """Level 1 sculpted exo-tub (replaces acrylic NO. 2): LM18200s, Pico, Bucks, IMU, NO. 34 & 4 pillars."""
    t = p.EXO_FLOOR_T
    h_pillar = p.EXO_LOWER_PILLAR_H
    with b3d.BuildPart() as bp:
        # 1. Flat 3.0 mm structural base plate with flared side wings
        with b3d.BuildSketch():
            b3d.Polygon(p.EXO_LOWER_OUTLINE_PTS, align=None)
            b3d.fillet(b3d.vertices(), radius=2.5)

            # Stock NO. 1 anchors (4x rear bulkhead + 4x front bulkhead; mid uses X-adjustment slots)
            with b3d.Locations(*p.REAR_BULKHEAD_HOLES, *p.FRONT_BULKHEAD_HOLES):
                b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
            for sy in (-1.0, 1.0):
                with b3d.Locations((p.EXO_TUB_MID_SLOT_X, sy * 39.35)):
                    b3d.SlotOverall(
                        width=p.EXO_TUB_MID_SLOT_LEN, height=p.EXO_TUB_MID_SLOT_W, rotation=0.0, mode=b3d.Mode.SUBTRACT
                    )

            # Wire pass-through slots (upward PA2.0-6P encoder plugs & front servo/buck trunk)
            _subtract_slot(*p.EXO_TUB_ENCODER_SLOT)
            _subtract_slot(*p.EXO_TUB_FRONT_SLOT)

            # Included KCD11 mini rocker switch NO. 34 cutout (13.75 x 9.0 mm) on right (-Y) wing
            with b3d.Locations(p.NO34_TUB_CENTER):
                b3d.RectangleRounded(p.NO34_CUTOUT_L, p.NO34_CUTOUT_W, p.NO34_CUTOUT_R, mode=b3d.Mode.SUBTRACT)
            # Matching symmetric left (+Y) wing ventilation / wiring slot
            _subtract_slot(p.NO34_TUB_CENTER[0], -p.NO34_TUB_CENTER[1], 24.0, 7.0, 2.0)

            # Raspberry Pi Pico 4x M2 & MPU6050 2x M3
            with b3d.Locations(*p.PICO_MOUNT_HOLES):
                b3d.Circle(radius=p.M2_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
            with b3d.Locations(*p.IMU_MOUNT_HOLES):
                b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)

            # Dual 5V Buck mounting slots
            with b3d.Locations(*p.BUCK_SLOT_HOLES):
                b3d.SlotOverall(width=p.BUCK_SLOT_LEN, height=p.BUCK_SLOT_W, rotation=0.0, mode=b3d.Mode.SUBTRACT)

            # Dual LM18200 / LMD18200 45-deg diagonal M3 corner slots (50..55 x 26..31 mm multi-batch fit)
            for cx, cy in (p.LMD_LEFT_CENTER, p.LMD_RIGHT_CENTER):
                for sx in (-1.0, 1.0):
                    for sy in (-1.0, 1.0):
                        px = cx + sx * (p.LMD_PITCH_X / 2.0)
                        py = cy + sy * (p.LMD_PITCH_Y / 2.0)
                        ang = 45.0 if (sx * sy > 0.0) else -45.0
                        with b3d.Locations((px, py)):
                            b3d.SlotOverall(
                                width=p.LMD_DIAG_SLOT_LEN,
                                height=p.LMD_DIAG_SLOT_W,
                                rotation=ang,
                                mode=b3d.Mode.SUBTRACT,
                            )
        b3d.extrude(amount=t)

        # 2. Raised 4.0 mm exo-wing guard rails along flared +/-Y edges (outside NO. 34 bezel)
        with b3d.BuildSketch(b3d.Plane.XY.offset(t)):
            for sy in (-1.0, 1.0):
                with b3d.Locations((64.0, sy * (p.EXO_LOWER_WING_HALF_Y - 1.1))):
                    b3d.RectangleRounded(56.0, 2.2, 0.8)
        b3d.extrude(amount=4.0)

        # 3. 4x Integral 30.0 mm corner exo-pillars (Z = 3..33 mm)
        with b3d.BuildSketch(b3d.Plane.XY.offset(t)):
            for bx, by in p.EXO_LOWER_TO_UPPER_BOLTS:
                with b3d.Locations((bx, by)):
                    b3d.RectangleRounded(9.0, 9.0, 2.0)
        b3d.extrude(amount=h_pillar)

        # 4. 45-deg longitudinal exo-truss buttresses sloping into each corner pillar (0 deg overhang)
        for sy in (-1.0, 1.0):
            b3d.add(_x_gusset(sy * 48.0, 3.6, 22.5, 2.5, t, 20.0))      # Rear pillar (+X slope)
            b3d.add(_x_gusset(sy * 47.5, 3.6, 92.5, 97.0, t, 4.5))      # Front pillar (-X slope, clear of 92 mm PCB)

        # 5. Drill M3 bolt bores cleanly through all 4 corner exo-pillars
        with b3d.BuildSketch():
            with b3d.Locations(*p.EXO_LOWER_TO_UPPER_BOLTS):
                b3d.Circle(radius=p.M3_HOLE_D / 2.0)
        b3d.extrude(amount=t + h_pillar + 1.0, mode=b3d.Mode.SUBTRACT)

    part = bp.part
    if z_offset != 0.0:
        part = b3d.Pos(0.0, 0.0, z_offset) * part
    return _color_part(part, "exo_lower_tub_petg", (0.18, 0.20, 0.23))


def make_exo_upper_deck(z_offset: float = 0.0) -> b3d.Part:
    """Level 2 wide-body exo-deck: Jetson Nano 2GB, flush transverse Wi-Fi spoiler & camera nose."""
    t = p.EXO_FLOOR_T
    h_pillar = p.EXO_UPPER_PILLAR_H
    with b3d.BuildPart() as bp:
        # 1. Flat 3.0 mm wide rover base deck
        with b3d.BuildSketch():
            b3d.Polygon(p.EXO_UPPER_OUTLINE_PTS, align=None)
            b3d.fillet(b3d.vertices(), radius=3.0)

            # 4x M3 lower-pillar mount holes
            with b3d.Locations(*p.EXO_LOWER_TO_UPPER_BOLTS):
                b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)

            # Jetson Nano 2GB (P3542) M2.5 Y-adjustment slots
            j_slots = [(jx, sy * p.JETSON_SLOT_Y_MID) for jx in p.JETSON_SLOT_XS for sy in (-1.0, 1.0)]
            with b3d.Locations(*j_slots):
                b3d.SlotOverall(width=p.JETSON_SLOT_LEN, height=p.JETSON_SLOT_W, rotation=90.0, mode=b3d.Mode.SUBTRACT)

            # Dual underside cooling vents & rear cable trunk slot
            for slot in p.EXO_UPPER_COOLING_SLOTS:
                _subtract_slot(*slot)
            _subtract_slot(*p.EXO_UPPER_REAR_SLOT)

            # Universal forward camera bay (Pi Camera V2 today -> RealSense D435i later)
            with b3d.Locations(*p.CAM_BAY_REAR_M3, *p.CAM_BAY_FRONT_M3):
                b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
            with b3d.Locations(p.CAM_BAY_TRIPOD_HOLE):
                b3d.Circle(radius=p.TRIPOD_1_4_20_D / 2.0, mode=b3d.Mode.SUBTRACT)
            _subtract_slot(*p.CAM_FFC_SLOT)

            # Floor zip-tie slots in rear transverse Wi-Fi spoiler pocket (dongle & -Y paddle tip)
            for zx in (-25.5, -16.1):
                for zy in (54.5, -69.5):
                    _subtract_slot(zx, zy, 2.5, 4.5, 0.5)
        b3d.extrude(amount=t)

        # 2. Integrated Flush Rear Transverse TP-Link Archer T2U Plus Spoiler Pocket (Z = 3..12.5 mm)
        # Share exact 3.0 mm filleted tail perimeter so walls never overhang corners at Z = 3.0
        with b3d.BuildSketch(b3d.Plane.XY.offset(t)):
            b3d.Polygon(p.EXO_UPPER_OUTLINE_PTS, align=None)
            b3d.fillet(b3d.vertices(), radius=3.0)
            # Keep strictly tail zone X in [-32.5, -9.0]
            with b3d.Locations((70.0, 0.0)):
                b3d.Rectangle(158.0, 170.0, mode=b3d.Mode.SUBTRACT)
            # Subtract inner channel [-30.3, -11.3], leaving rear wall & +/-77.8 end caps
            with b3d.Locations((-20.8, 0.0)):
                b3d.Rectangle(19.0, 155.6, mode=b3d.Mode.SUBTRACT)
            # Subtract open front clearance across Y in [-62.0, +31.5] (Plug + pigtail zone)
            with b3d.Locations((-10.15, (-62.0 + 31.5) / 2.0)):
                b3d.Rectangle(3.0, 31.5 - (-62.0), mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=9.5)

        # -Y Paddle-tip support block matching wall height 9.5 mm (Z_world 99.5 -> 0.5 mm below paddle)
        with b3d.BuildSketch(b3d.Plane.XY.offset(t)):
            with b3d.Locations((p.T2U_CX, -70.0)):
                b3d.Rectangle(18.6, 15.0)
        b3d.extrude(amount=9.5)

        # 3. 4x Sculpted Roof Exo-Pillars (Z = 3.0..38.5 mm -> Z_world = 122.5 mm)
        with b3d.BuildSketch(b3d.Plane.XY.offset(t)):
            for rx, ry in p.EXO_UPPER_TO_CROWN_BOLTS:
                with b3d.Locations((rx, ry)):
                    b3d.RectangleRounded(8.0, 8.0, 1.5)
        b3d.extrude(amount=h_pillar)

        # 4. 45-deg longitudinal exo-roof gussets outboard of Jetson (|Y| = 55.5, open side bay X = 22..77)
        for sy in (-1.0, 1.0):
            b3d.add(_x_gusset(sy * 55.5, 3.6, 22.0, 8.0, t, 14.0))
            b3d.add(_x_gusset(sy * 55.5, 3.6, 77.0, 91.0, t, 14.0))

        # 5. Re-cut roof pillar M3 bolt bores and -Y Wi-Fi zip-tie slots cleanly
        with b3d.BuildSketch():
            with b3d.Locations(*p.EXO_UPPER_TO_CROWN_BOLTS):
                b3d.Circle(radius=p.M3_HOLE_D / 2.0)
            for zx in (-25.5, -16.1):
                with b3d.Locations((zx, -69.5)):
                    b3d.RectangleRounded(2.5, 4.5, 0.5)
        b3d.extrude(amount=t + h_pillar + 1.0, mode=b3d.Mode.SUBTRACT)

    part = bp.part
    if z_offset != 0.0:
        part = b3d.Pos(0.0, 0.0, z_offset) * part
    return _color_part(part, "exo_upper_deck_petg", (0.18, 0.20, 0.23))


def make_exo_lidar_crown(z_offset: float = 0.0) -> b3d.Part:
    """Level 3 cyber-orange RPLIDAR A1M8 Exo-Crown with 3.0 mm integral bosses & motor keyhole."""
    t = p.EXO_CROWN_T
    cx = (p.EXO_CROWN_X_MIN + p.EXO_CROWN_X_MAX) / 2.0
    len_x = p.EXO_CROWN_X_MAX - p.EXO_CROWN_X_MIN
    with b3d.BuildPart() as bp:
        # 1. Flat 3.0 mm crown plate
        with b3d.BuildSketch():
            with b3d.Locations((cx, 0.0)):
                b3d.RectangleRounded(len_x, 2.0 * p.EXO_CROWN_HALF_Y, 4.5)

            # 4x M3 roof pillar anchor holes
            with b3d.Locations(*p.EXO_UPPER_TO_CROWN_BOLTS):
                b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)

            # RPLIDAR A1M8 motor & connector keyhole (motor CX = 2.5 -> strictly behind Jetson X = 20!)
            with b3d.Locations((p.LIDAR_MOTOR_CX, 0.0)):
                b3d.Circle(radius=p.LIDAR_MOTOR_D / 2.0, mode=b3d.Mode.SUBTRACT)
            neck_len = p.LIDAR_KEYHOLE_X_MAX - p.LIDAR_MOTOR_CX
            neck_cx = (p.LIDAR_MOTOR_CX + p.LIDAR_KEYHOLE_X_MAX) / 2.0
            _subtract_slot(neck_cx, 0.0, neck_len, p.LIDAR_KEYHOLE_W, 3.0)

            # Outer Jetson heatsink convection louvers (outside RPLIDAR 70.3 mm base)
            for sy in (-1.0, 1.0):
                _subtract_slot(49.5, sy * 45.0, 54.0, 8.5, 2.5)
        b3d.extrude(amount=t)

        # 2. Longitudinal top stiffening ribs + 4x integral 3.0 mm M2.5 mounting bosses (0 mm metal risers!)
        with b3d.BuildSketch(b3d.Plane.XY.offset(t)):
            for sy in (-1.0, 1.0):
                with b3d.Locations((49.5, sy * 53.0)):
                    b3d.RectangleRounded(68.0, 3.0, 1.0)
            with b3d.Locations(*p.LIDAR_RISER_HOLES):
                b3d.Circle(radius=3.3)
        b3d.extrude(amount=p.LIDAR_BOSS_H)

        # 3. Drill 4x M2.5 RPLIDAR mounting through-holes
        with b3d.BuildSketch():
            with b3d.Locations(*p.LIDAR_RISER_HOLES):
                b3d.Circle(radius=p.M25_HOLE_D / 2.0)
        b3d.extrude(amount=t + p.LIDAR_BOSS_H + 1.0, mode=b3d.Mode.SUBTRACT)

    part = bp.part
    if z_offset != 0.0:
        part = b3d.Pos(0.0, 0.0, z_offset) * part
    return _color_part(part, "exo_lidar_crown_petg", (0.94, 0.46, 0.12))


def make_exo_electronics_refs(camera_mode: str = "pi_cam_v2") -> Dict[str, b3d.Shape]:
    """Build hardware spacers, electronics modules, Wi-Fi dongle, camera & RPLIDAR at assembly Z."""
    if camera_mode not in ("pi_cam_v2", "realsense_d435i"):
        raise ValueError(f"Unsupported camera_mode={camera_mode!r}")

    refs: Dict[str, b3d.Shape] = {}

    # 1. Chassis anchors: 4x printable 27 mm spacers on rear motor brackets + 6x stock NO. 23 30 mm standoffs
    for idx, (sx, sy) in enumerate(p.REAR_BULKHEAD_HOLES):
        refs[f"spacer_rear_{idx}"] = b3d.Pos(sx, sy, p.NO1_Z_TOP + p.MOTOR_BRACKET_FLANGE_H) * make_exo_rear_spacer_27mm()
    for idx, (sx, sy) in enumerate(p.MID_OUTBOARD_HOLES + p.FRONT_BULKHEAD_HOLES):
        h = p.EXO_LOWER_Z_BOT - p.NO1_Z_TOP
        st = b3d.Pos(sx, sy, p.NO1_Z_TOP + h / 2.0) * b3d.Cylinder(radius=p.STANDOFF_OD / 2.0, height=h)
        refs[f"standoff_no23_{idx}"] = _color_part(st, f"NO23_brass_standoff_{idx}", (0.82, 0.68, 0.26))

    # 2. Level-1 Electronics on exo_lower_tub (Z_top = 54.0 mm)
    l1_top = p.EXO_LOWER_Z_TOP
    refs["pico"] = make_rpi_pico(p.PICO_CENTER, l1_top)
    refs["imu_mpu6050"] = make_mpu6050_gy521(p.IMU_CENTER, l1_top)
    refs["lmd_left"] = make_lmd18200_driver(p.LMD_LEFT_CENTER, l1_top, "LM18200_left")
    refs["lmd_right"] = make_lmd18200_driver(p.LMD_RIGHT_CENTER, l1_top, "LM18200_right")
    refs["buck1"] = make_buck_converter(p.BUCK1_CENTER, p.BUCK1_SIZE, l1_top, "Buck1_5V_5A")
    refs["buck2"] = make_buck_converter(p.BUCK2_CENTER, p.BUCK2_SIZE, l1_top, "Buck2_Servo_5V")
    refs["switch_no34"] = make_rocker_switch_no34(p.NO34_TUB_CENTER[0], p.NO34_TUB_CENTER[1], l1_top)

    # 3. Level-2 Compute, Rear Wi-Fi Spoiler & Forward Camera Nose on exo_upper_deck (Z_top = 87.0 mm)
    l2_top = p.EXO_UPPER_Z_TOP
    refs["jetson_nano_2gb"] = make_jetson_nano_2gb(l2_top)
    refs["wifi_t2u_plus"] = make_wifi_archer_t2u_plus(l2_top)

    if camera_mode == "pi_cam_v2":
        refs["camera_mount"] = make_camera_v2_mount(z_offset=l2_top)
        refs["camera"] = make_rpi_camera_v2(p.PICAM_PCB_BACK_X, l2_top + p.PICAM_PCB_Z_BOT_LOCAL)
    else:
        refs["camera_mount"] = make_realsense_d435i_mount(z_offset=l2_top)
        refs["camera"] = make_realsense_d435i(p.D435_X_BACK, l2_top)

    # 4. Level-3 RPLIDAR A1M8 directly atop exo_lidar_crown bosses (Z_base = 128.5, scan Z = 152.5, top = 158.5 mm)
    refs["rplidar_a1m8"] = make_rplidar_a1m8(p.LIDAR_BASE_Z)

    return refs


def make_full_amr_assembly(steer_deg: float = 0.0, camera_mode: str = "pi_cam_v2") -> b3d.Compound:
    """Assemble v2 Low-Profile Sculpted Exo-Cage AMR on stock 2.0 mm flat metal base NO. 1."""
    children: list[b3d.Shape] = [
        make_stock_metal_base_no1(z_offset=p.NO1_Z_BOT),
        make_exo_lower_tub(z_offset=p.EXO_LOWER_Z_BOT),
        make_exo_upper_deck(z_offset=p.EXO_UPPER_Z_BOT),
        make_exo_lidar_crown(z_offset=p.EXO_CROWN_Z_BOT),
    ]
    children.extend(make_stock_hardware_refs(steer_deg=steer_deg).values())
    children.extend(make_exo_electronics_refs(camera_mode=camera_mode).values())
    lbl = "full_amr_assembly" if camera_mode == "pi_cam_v2" else "full_amr_realsense_assembly"
    return b3d.Compound(label=lbl, children=children)
