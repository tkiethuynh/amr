"""Sculpted Open Exo-Cage v2 Chassis (exo_lower_tub, exo_upper_deck, exo_lidar_crown, spacers).

All printable parts sit flat at Z = 0.0 for zero-support PETG printing on a Bambu Lab A1 mini
(180 x 180 x 180 mm), bolt onto the stock 2.0 mm flat stamped metal base (NO. 1) without drilling steel,
and drop overall AMR turret height from 204.0 mm to 188.5 mm (-15.5 mm).
"""

from __future__ import annotations

import math
from typing import Dict

import build123d as b3d

from . import params as p
from .camera_mounts import make_camera_v2_mount, make_realsense_d435i_mount
from .electronics import (
    make_buck_converter,
    make_dc5521_charge_jack,
    make_fuse_holder_10a,
    make_jetson_nano_2gb,
    make_lidar_harness,
    make_lmd18200_driver,
    make_mpu6050_gy521,
    make_realsense_d435i,
    make_rplidar_a1m8,
    make_rpi_camera_v2,
    make_motor_wire_routing,
    make_rpi_pico,
    make_slamtec_usb_adapter,
    make_stc_usb_adapter_cable,
    make_j6_uart_cable,
    make_power_distribution_12v,
    make_trunk_cables,
    make_wifi_archer_t2u_plus,
    make_xt30,
)
from .stock_chassis import (
    _color_part,
    make_hex_standoff_no23,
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
    """Support-free 27.0 mm PETG standoff compensating 3.0 mm NO. 6 motor bracket flange (print 4x).

    Dia 6.0 mm (finding 25): sits flush on the 54.0 mm NO.6 bracket foot
    (X -16..38); the old dia 7.6 mm overhung the foot by 0.8 mm each side.
    Wall around the dia-3.2 bore is 1.4 mm; load is compressive only.
    Blind round 4 minor: a 6.0 x 9.0 x 1.0 mm base pad (EXO_REAR_SPACER_PAD_*)
    doubles the bearing area (28.3 -> 54.0 mm^2) and the Y-wall (1.4 -> 2.9 mm).
    Pad Y faces sit 1.5 mm inside the foot Y faces (38..50); pad X faces are
    flush with the foot X faces (the foot ends 3.0 mm from the spacer centres,
    so the pad cannot be wider in X).
    """
    with b3d.BuildPart() as bp:
        with b3d.BuildSketch():
            b3d.Circle(radius=p.EXO_REAR_SPACER_D / 2.0)
            b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=p.EXO_REAR_SPACER_H)
        with b3d.BuildSketch(b3d.Plane.XY.offset(0.0)):
            b3d.Rectangle(p.EXO_REAR_SPACER_PAD_X, p.EXO_REAR_SPACER_PAD_Y)
            b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=p.EXO_REAR_SPACER_PAD_H)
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
            # External female DC5521 charging-jack zip-tie slots ahead of NO. 34 on -Y wing
            for zx, zy in p.DC5521_ZIP_SLOTS:
                _subtract_slot(zx, zy, 2.2, 4.5, 0.8)
            # XT30 discharge-connector zip-tie anchor slots (XT30 at (73.5, -48.0), Z 28.4..33.6 under this floor)
            for zx, zy in p.XT30_ZIP_SLOTS:
                _subtract_slot(zx, zy, 2.2, 4.5, 0.8)
            # 10 A fuse-holder zip-tie slots on the -Y wing (FUSE_HOLDER at
            # (46.0, -60.0), outer face 2.0 mm inside the wing edge); two ties
            # across the holder, at Y = -63.0 and -69.0, X = 41.0/51.0 inside
            # the holder footprint (finding 28).
            for fx, fy in p.FUSE_ZIP_SLOTS:
                _subtract_slot(fx, fy, 4.5, 2.2, 0.8)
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

        # 1b. Optional motor-can relief (blind round 2, finding 10): shallow
        # recesses in the tub-floor bottom above the RS365 cans (can top
        # 50.75 vs floor bottom 51.0 = 0.25 mm). MOTOR_CAN_RELIEF_MM = 0.0
        # by default (no cut). Set it to 1.0 ONLY for a tub reprint if the
        # 0.25 mm check fails on hardware - the recess ceiling bridges
        # 30 mm, so enable support (build-plate-only) for that reprint.
        # The relief variant must pass a build run before printing.
        if p.MOTOR_CAN_RELIEF_MM > 0:
            with b3d.BuildSketch():
                for sy in (-1.0, 1.0):
                    with b3d.Locations((11.0, sy * 32.5)):
                        b3d.Rectangle(30.0, 35.0)
            b3d.extrude(amount=p.MOTOR_CAN_RELIEF_MM, mode=b3d.Mode.SUBTRACT)

        # 2. Raised 4.0 mm exo-wing guard rails along flared +/-Y edges (outside NO. 34 bezel)
        with b3d.BuildSketch(b3d.Plane.XY.offset(t)):
            for sy in (-1.0, 1.0):
                with b3d.Locations((64.0, sy * (p.EXO_LOWER_WING_HALF_Y - 1.1))):
                    b3d.RectangleRounded(56.0, 2.2, 0.8)
        b3d.extrude(amount=4.0)

        # 2b. Pico flanking ribs (blind round 2, finding 14): the tub rear
        # overhangs NO.1 by 12.5 mm and the Pico rear mounts sit 3.2 mm past
        # the NO.1 edge on 3.0 mm PETG only. Two support-free vertical ribs
        # on the floor top flank the Pico (X -29.0..-16.0) and tie the
        # overhang 2.0 mm back past the NO.1 edge (X = -18.0). The -Y rib
        # (Y -30.0..-27.5) clears the Pico PCB (Y +/-25.5) by 2.0 mm and the
        # pin headers (Y +/-24.5) by 3.0 mm; the +Y rib moved to Y 36.0..38.5
        # (blind round 4, Major 10) - the old rib at Y 27.5..30.0 blocked
        # any Micro-USB plug into the Pico. (Checked by the build's
        # shell-vs-electronics interference check.)
        with b3d.BuildSketch(b3d.Plane.XY.offset(t)):
            with b3d.Locations(((p.PICO_RIB_X0 + p.PICO_RIB_X1) / 2.0, p.PICO_RIB_Y_IN_POS + p.PICO_RIB_T / 2.0)):
                b3d.Rectangle(p.PICO_RIB_X1 - p.PICO_RIB_X0, p.PICO_RIB_T)
            with b3d.Locations(((p.PICO_RIB_X0 + p.PICO_RIB_X1) / 2.0, -(p.PICO_RIB_Y_IN_NEG + p.PICO_RIB_T / 2.0))):
                b3d.Rectangle(p.PICO_RIB_X1 - p.PICO_RIB_X0, p.PICO_RIB_T)
        b3d.extrude(amount=p.PICO_RIB_H)

        # 2b. Wing root ribs (blind round 4, Major 11): the wings overhang
        # NO.1 by 19.5 mm/side on 3.0 mm PETG with no rib (finding 27).
        # Two support-free ribs on the floor top at the wing roots, just
        # outboard of the LM18200 PCBs, deepen the section from 3.0 to
        # 11.0 mm where the cantilever moment is highest. +Y rib
        # Y 59.0..61.0 (1.25 mm clear of the left LMD PCB edge, 2.0 mm
        # clear of the +Y vent slot); -Y rib Y -60.5..-58.5 (0.75 mm clear
        # of the right LMD PCB edge, 0.6 mm clear of the KCD11 bezel
        # north edge, 1.4 mm clear of the fuse zip slots). X 40..90, clear
        # of the pillars (97..106) and the front slot (90.75).
        with b3d.BuildSketch(b3d.Plane.XY.offset(t)):
            with b3d.Locations(((p.WING_RIB_X0 + p.WING_RIB_X1) / 2.0, p.WING_RIB_Y_IN_POS + p.WING_RIB_T / 2.0)):
                b3d.Rectangle(p.WING_RIB_X1 - p.WING_RIB_X0, p.WING_RIB_T)
            with b3d.Locations(((p.WING_RIB_X0 + p.WING_RIB_X1) / 2.0, p.WING_RIB_Y_IN_NEG + p.WING_RIB_T / 2.0)):
                b3d.Rectangle(p.WING_RIB_X1 - p.WING_RIB_X0, p.WING_RIB_T)
        b3d.extrude(amount=p.WING_RIB_H)

        # 3. 4x Integral 38.0 mm corner exo-pillars (Z = 3..41 mm)
        with b3d.BuildSketch(b3d.Plane.XY.offset(t)):
            for bx, by in p.EXO_LOWER_TO_UPPER_BOLTS:
                with b3d.Locations((bx, by)):
                    b3d.RectangleRounded(9.0, 9.0, 2.0)
        b3d.extrude(amount=h_pillar)

        # 4. 45-deg longitudinal exo-truss buttresses sloping into each corner pillar (0 deg overhang)
        for sy in (-1.0, 1.0):
            b3d.add(_x_gusset(sy * 48.0, 3.6, 22.5, 2.5, t, 20.0))      # Rear pillar (+X slope)
            b3d.add(_x_gusset(sy * 45.7, 3.6, 92.5, 97.0, t, 4.5))      # Front pillar (-X slope, clear of 92 mm PCB; centred on the moved (101.5, +/-45.7) pillars, blind round 5 m1)

        # 5. Drill M3 bolt bores cleanly through all 4 corner exo-pillars
        with b3d.BuildSketch():
            with b3d.Locations(*p.EXO_LOWER_TO_UPPER_BOLTS):
                b3d.Circle(radius=p.M3_HOLE_D / 2.0)
        b3d.extrude(amount=t + h_pillar + 1.0, mode=b3d.Mode.SUBTRACT)

        # 5b. Brass M3 heat-set insert pockets (A-C2): dia 4.0 mm counterbore,
        # 8.0 mm deep from the tub-floor bottom (Z = 51..59 world) — through the
        # 3.0 mm floor and 5.0 mm into the pillar base, where the insert sits
        # (Z = 54..59). The insert solid (OD 4.2) intentionally overlaps the
        # pocket wall by 0.1 mm radial (press fit, allowlisted in build_all.py
        # category (e)).
        with b3d.BuildSketch():
            with b3d.Locations(*p.EXO_LOWER_TO_UPPER_BOLTS):
                b3d.Circle(radius=p.STACK_INSERT_BORE_D / 2.0)
        b3d.extrude(amount=8.0, mode=b3d.Mode.SUBTRACT)

    part = bp.part
    if z_offset != 0.0:
        part = b3d.Pos(0.0, 0.0, z_offset) * part
    return _color_part(part, "exo_lower_tub_petg", (0.18, 0.20, 0.23))


def make_exo_upper_deck(z_offset: float = 0.0) -> b3d.Part:
    """Level 2 compact exo-deck (149.0 x 121.0 x 38.5 mm): Jetson Nano 2GB, camera nose & Pico top access."""
    t = p.EXO_FLOOR_T
    h_pillar = p.EXO_UPPER_PILLAR_H
    with b3d.BuildPart() as bp:
        # 1. Flat 3.0 mm compact Jetson & camera base deck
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
        b3d.extrude(amount=t)

        # 2. 4x Sculpted Roof Exo-Pillars (Z_local = 3.0..38.5 mm -> Z_world = 95.0..130.5 mm)
        with b3d.BuildSketch(b3d.Plane.XY.offset(t)):
            for rx, ry in p.EXO_UPPER_TO_CROWN_BOLTS:
                with b3d.Locations((rx, ry)):
                    b3d.RectangleRounded(8.0, 8.0, 1.5)
        b3d.extrude(amount=h_pillar)

        # 3. 45-deg longitudinal exo-roof gussets outboard of Jetson (|Y| = 55.5, open side bay X = 22..77)
        for sy in (-1.0, 1.0):
            b3d.add(_x_gusset(sy * 55.5, 3.6, 22.0, 8.0, t, 14.0))
            b3d.add(_x_gusset(sy * 55.5, 3.6, 77.0, 91.0, t, 14.0))

        # 4. Re-cut roof pillar M3 bolt bores cleanly
        with b3d.BuildSketch():
            with b3d.Locations(*p.EXO_UPPER_TO_CROWN_BOLTS):
                b3d.Circle(radius=p.M3_HOLE_D / 2.0)
        b3d.extrude(amount=t + h_pillar + 1.0, mode=b3d.Mode.SUBTRACT)

        # 4b. Brass M3 heat-set insert pockets (A-C2): dia 4.0 mm counterbore,
        # 8.0 mm deep from the deck-floor bottom (Z = 92..100 world) — through
        # the 3.0 mm floor and 5.0 mm into the roof-pillar base, where the
        # insert sits (Z = 95..100). Press fit as in 5b above.
        with b3d.BuildSketch():
            with b3d.Locations(*p.EXO_UPPER_TO_CROWN_BOLTS):
                b3d.Circle(radius=p.STACK_INSERT_BORE_D / 2.0)
        b3d.extrude(amount=8.0, mode=b3d.Mode.SUBTRACT)

    part = bp.part
    if z_offset != 0.0:
        part = b3d.Pos(0.0, 0.0, z_offset) * part
    return _color_part(part, "exo_upper_deck_petg", (0.18, 0.20, 0.23))


def make_exo_lidar_crown(z_offset: float = 0.0) -> b3d.Part:
    """Level 3 cyber-orange insulating Exo-Crown for RPLIDAR A1M8-R5 + Slamtec STC-A0317-R01 USB adapter."""
    t = p.EXO_CROWN_T
    cx = (p.EXO_CROWN_X_MIN + p.EXO_CROWN_X_MAX) / 2.0
    len_x = p.EXO_CROWN_X_MAX - p.EXO_CROWN_X_MIN
    stc_cx, stc_cy = p.STC_ADAPTER_CX, p.STC_ADAPTER_CY
    with b3d.BuildPart() as bp:
        # 1. Flat 3.0 mm solid insulating crown plate
        with b3d.BuildSketch():
            with b3d.Locations((cx, 0.0)):
                b3d.RectangleRounded(len_x, 2.0 * p.EXO_CROWN_HALF_Y, 4.5)

            # 4x M3 roof pillar anchor holes
            with b3d.Locations(*p.EXO_UPPER_TO_CROWN_BOLTS):
                b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)

            # 4x M2.5 RPLIDAR A1M8-R5 factory leg mounting holes ((86, +/-28) & (16, +/-20))
            with b3d.Locations(*p.LIDAR_RISER_HOLES):
                b3d.Circle(radius=p.M25_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)

            # Compact rear cable slot for Micro-USB harness down from STC-A0317-R01 to Jetson J10
            _subtract_slot(*p.LIDAR_CABLE_SLOT)

            # Downward 7-pin 5267-7A header & plug pass-through slot under RPLIDAR A1M8-R5 bottom PCB
            _subtract_slot(*p.LIDAR_7PIN_SLOT)

            # Jetson heatsink exhaust louvers directly above the heatsink (X in [40.0, 81.0],
            # Y = +/-13.0, 8.5 mm wide -> Y in [8.75, 17.25] / [-17.25, -8.75], inside heatsink Y [-20, +20]).
            # Was Y = +/-45.0 mm, 20.75 mm outboard of the heatsink edge.
            for sy in (-1.0, 1.0):
                _subtract_slot(p.EXO_CROWN_LOUVER_CX, sy * p.EXO_CROWN_LOUVER_CY, p.EXO_CROWN_LOUVER_LEN_X, p.EXO_CROWN_LOUVER_WID_Y, 2.5)

            # Zip-tie retention slots flanking Slamtec STC-A0317-R01 (+Y rear shoulder)
            for zx, zy in p.STC_ZIP_SLOTS:
                _subtract_slot(zx, zy, 4.5, 2.2, 0.8)
        b3d.extrude(amount=t)

        # 2. Longitudinal top stiffening ribs (Z = 3.0..5.0 mm, strictly outside A1M8-R5 & 20 mm STC cradle)
        with b3d.BuildSketch(b3d.Plane.XY.offset(t)):
            for sy in (-1.0, 1.0):
                with b3d.Locations((50.0, sy * 55.5)):
                    b3d.RectangleRounded(67.0, 3.0, 1.0)
        b3d.extrude(amount=2.0)

        # 3a. 4x PCB standoff rails for Slamtec STC-A0317-R01 (1.5 mm high -> Z_pcb = 135.0 mm)
        with b3d.BuildSketch(b3d.Plane.XY.offset(t)):
            for sx in (-1.0, 1.0):
                for sy in (-1.0, 1.0):
                    with b3d.Locations((stc_cx + sx * 11.5, stc_cy + sy * 8.5)):
                        b3d.Rectangle(13.5, 2.0)
        b3d.extrude(amount=p.STC_ADAPTER_STANDOFF_H)

        # 3b. 4x Corner L-shaped retention walls around STC-A0317-R01 (open connector ends & central zip-tie gap)
        with b3d.BuildSketch(b3d.Plane.XY.offset(t)):
            with b3d.Locations((stc_cx, stc_cy)):
                b3d.Rectangle(
                    p.STC_TRAY_INNER_X + 2.0 * p.STC_TRAY_WALL_T,
                    p.STC_TRAY_INNER_Y + 2.0 * p.STC_TRAY_WALL_T,
                )
                b3d.Rectangle(p.STC_TRAY_INNER_X, p.STC_TRAY_INNER_Y, mode=b3d.Mode.SUBTRACT)
                b3d.Rectangle(45.0, 15.0, mode=b3d.Mode.SUBTRACT)
                b3d.Rectangle(8.0, 28.0, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=p.STC_TRAY_WALL_H)

    part = bp.part
    if z_offset != 0.0:
        part = b3d.Pos(0.0, 0.0, z_offset) * part
    return _color_part(part, "exo_lidar_crown_petg", (0.94, 0.46, 0.12))


def _make_brass_insert(cx: float, cy: float, z_bot: float, label: str) -> b3d.Shape:
    """Brass M3 heat-set stack insert: OD 4.2 mm tube, 3.0 mm bore, 5.0 mm long.

    Modelled as a tube (the threaded bore is the 3.0 mm hole). The insert OD
    (4.2) is 0.1 mm radial larger than the dia-4.0 pocket it sits in — a
    designed press fit, allowlisted in build_all.py category (e).
    """
    with b3d.BuildPart() as bp:
        with b3d.BuildSketch(b3d.Plane.XY.offset(z_bot)):
            with b3d.Locations((cx, cy)):
                b3d.Circle(radius=p.STACK_INSERT_OD / 2.0)
                b3d.Circle(radius=1.5, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=p.STACK_INSERT_LEN)
    return _color_part(bp.part, label, (0.82, 0.68, 0.26))


def make_stack_fastener_refs() -> Dict[str, b3d.Shape]:
    """8x brass M3 heat-set inserts for the two exo-cage stacks (A-C2).

    Lower inserts sit in the lower-pillar bases (Z = 54..59, world); upper
    inserts in the roof-pillar bases (Z = 95..100, world). Bolts are not
    modelled as solids (no fastener is modelled anywhere in this repo): M3 x 45
    lower (head on deck top Z = 95.0) and M3 x 40 upper (head on crown top
    Z = 133.5); see params.py for the full arithmetic.
    """
    refs: Dict[str, b3d.Shape] = {}
    for idx, (bx, by) in enumerate(p.EXO_LOWER_TO_UPPER_BOLTS):
        refs[f"stack_insert_lower_{idx}"] = _make_brass_insert(
            bx, by, p.EXO_LOWER_Z_BOT + p.EXO_FLOOR_T, f"stack_insert_lower_{idx}"
        )
    for idx, (bx, by) in enumerate(p.EXO_UPPER_TO_CROWN_BOLTS):
        refs[f"stack_insert_upper_{idx}"] = _make_brass_insert(
            bx, by, p.EXO_UPPER_Z_BOT + p.EXO_FLOOR_T, f"stack_insert_upper_{idx}"
        )
    return refs


def _make_tub_anchor_bolt(cx: float, cy: float, shank_len: float, label: str) -> b3d.Compound:
    """M3 button-head tub anchor bolt + washer (finding 1).

    Washer Z 54.0..54.5, button head Z 54.5..56.15 (dia 5.7 x 1.65), shank
    dia 3.0 from Z 54.5 down shank_len. Rear bolts (40.0, standard stocked
    length - there is no M3 x 38) reach Z 14.5 (2.1 mm below the under-NO.1
    nut; lowest point on the robot); mid/front bolts (8.0) reach Z 46.5
    (4.5 mm into the NO. 23 standoff top). Head top 56.15 is 1.35 mm below
    the LM18200 PCB bottom (57.5) - drive all 10 before fitting the LM18200s.
    """
    z_head_bot = p.EXO_LOWER_Z_TOP + p.TUB_ANCHOR_WASHER_T   # 54.5 mm
    parts: list[b3d.Shape] = []
    washer = b3d.Pos(cx, cy, p.EXO_LOWER_Z_TOP + p.TUB_ANCHOR_WASHER_T / 2.0) * b3d.Cylinder(
        radius=p.TUB_ANCHOR_WASHER_D / 2.0, height=p.TUB_ANCHOR_WASHER_T
    )
    parts.append(_color_part(washer, f"{label}_washer", (0.78, 0.80, 0.84)))
    head = b3d.Pos(cx, cy, z_head_bot + p.TUB_ANCHOR_HEAD_H / 2.0) * b3d.Cylinder(
        radius=p.TUB_ANCHOR_HEAD_D / 2.0, height=p.TUB_ANCHOR_HEAD_H
    )
    parts.append(_color_part(head, f"{label}_head", (0.78, 0.80, 0.84)))
    shank = b3d.Pos(cx, cy, z_head_bot - shank_len / 2.0) * b3d.Cylinder(
        radius=1.5, height=shank_len
    )
    parts.append(_color_part(shank, f"{label}_shank", (0.78, 0.80, 0.84)))
    return b3d.Compound(label=label, children=parts)


def _make_tub_anchor_nut(cx: float, cy: float, label: str) -> b3d.Shape:
    """M3 hex nut under NO. 1 (rear through-bolts only): 5.5 mm A/F, 2.4 mm thick, Z 16.6..19.0."""
    with b3d.BuildPart() as bp:
        with b3d.BuildSketch(b3d.Plane.XY.offset(p.NO1_Z_BOT - p.TUB_ANCHOR_NUT_T)):
            with b3d.Locations((cx, cy)):
                b3d.RegularPolygon(radius=p.TUB_ANCHOR_NUT_AF / math.sqrt(3.0), side_count=6)
                b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=p.TUB_ANCHOR_NUT_T)
    return _color_part(bp.part, label, (0.78, 0.80, 0.84))


def _make_no23_stud(cx: float, cy: float, label: str) -> b3d.Shape:
    """Male M3 stud of a NO. 23 male-female brass standoff (blind round 2, finding 2).

    Dia 3.0, Z 16.5..21.0: through the NO. 1 dia-3.2 hole (2.0 mm) into the
    under-NO.1 nut (Z 16.6..19.0), tip 0.1 mm below the nut. The stud is the
    standoff's own male end, modelled as its own ref (the standoff solid
    keeps its dia-3.2 through-bore as the clearance representation).
    """
    z_top = p.NO1_Z_TOP
    stud = b3d.Pos(cx, cy, z_top - p.TUB_ANCHOR_NO23_STUD_L / 2.0) * b3d.Cylinder(
        radius=1.5, height=p.TUB_ANCHOR_NO23_STUD_L
    )
    return _color_part(stud, label, (0.82, 0.68, 0.26))


def make_tub_anchor_fastener_refs() -> Dict[str, b3d.Shape]:
    """10x M3 button-head tub anchor bolts + 10x under-NO.1 hex nuts (finding 1, blind round 2 finding 2).

    Rear 4 (REAR_BULKHEAD_HOLES): M3 x 40 through-bolts + nuts under NO. 1.
    Mid/front 6 (MID_OUTBOARD + FRONT_BULKHEAD): M3 x 8 into the NO. 23
    standoff tops + each standoff's male M3 stud down through NO. 1 into
    its own nut under NO. 1, locking the standoff to NO. 1. All shanks /
    studs pass through modelled dia-3.2 bores (tub floor, spacer, NO. 6
    foot, NO. 1, NO. 23 standoff) - no allowlist pairs needed.
    """
    refs: Dict[str, b3d.Shape] = {}
    for idx, (bx, by) in enumerate(p.REAR_BULKHEAD_HOLES):
        refs[f"tub_anchor_bolt_rear_{idx}"] = _make_tub_anchor_bolt(
            bx, by, p.TUB_ANCHOR_REAR_BOLT_L, f"tub_anchor_bolt_rear_{idx}"
        )
        refs[f"tub_anchor_nut_rear_{idx}"] = _make_tub_anchor_nut(bx, by, f"tub_anchor_nut_rear_{idx}")
    for idx, (bx, by) in enumerate(p.MID_OUTBOARD_HOLES + p.FRONT_BULKHEAD_HOLES):
        refs[f"tub_anchor_bolt_midfront_{idx}"] = _make_tub_anchor_bolt(
            bx, by, p.TUB_ANCHOR_MIDFRONT_BOLT_L, f"tub_anchor_bolt_midfront_{idx}"
        )
        refs[f"tub_anchor_stud_no23_{idx}"] = _make_no23_stud(bx, by, f"tub_anchor_stud_no23_{idx}")
        refs[f"tub_anchor_nut_no23_{idx}"] = _make_tub_anchor_nut(bx, by, f"tub_anchor_nut_no23_{idx}")
    return refs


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
        refs[f"standoff_no23_{idx}"] = make_hex_standoff_no23(sx, sy, p.NO1_Z_TOP, h, f"NO23_brass_standoff_{idx}")

    # Tub anchor fasteners (finding 1) + 7-pin LiDAR harness keepout (finding 12)
    refs.update(make_tub_anchor_fastener_refs())
    refs["lidar_harness_7pin"] = make_lidar_harness()
    # STC USB right-angle adapter + cable (finding 4) and motor power-wire
    # routing envelope (finding 5), both blind round 2.
    refs["stc_usb_adapter_cable"] = make_stc_usb_adapter_cable()
    refs["motor_wire_routing"] = make_motor_wire_routing()
    # Inter-level trunk cables (blind round 4, Major 10): Buck #1 -> J2,
    # Buck #2 -> servo, Pico -> J9, IMU I2C -> Pico GP16/GP17.
    refs["trunk_cables"] = make_trunk_cables()
    # 12 V power distribution (blind round 5, Major M5) + J6 UART fallback
    # cable (blind round 5, minor m8): modelled keepout envelopes, see
    # params.py PWR_* / UART_* and electronics.make_power_distribution_12v
    # / make_j6_uart_cable.
    refs["power_12v"] = make_power_distribution_12v()
    refs["j6_uart_cable"] = make_j6_uart_cable()

    # 2. Level-1 Electronics on exo_lower_tub (Z_top = 54.0 mm)
    l1_top = p.EXO_LOWER_Z_TOP
    refs["pico"] = make_rpi_pico(p.PICO_CENTER, l1_top)
    refs["imu_mpu6050"] = make_mpu6050_gy521(p.IMU_CENTER, l1_top)
    refs["lmd_left"] = make_lmd18200_driver(p.LMD_LEFT_CENTER, l1_top, "LM18200_left")
    refs["lmd_right"] = make_lmd18200_driver(p.LMD_RIGHT_CENTER, l1_top, "LM18200_right")
    refs["buck1"] = make_buck_converter(p.BUCK1_CENTER, p.BUCK1_SIZE, l1_top, "Buck1_5V_5A")
    refs["buck2"] = make_buck_converter(p.BUCK2_CENTER, p.BUCK2_SIZE, l1_top, "Buck2_Servo_5V")
    refs["switch_no34"] = make_rocker_switch_no34(p.NO34_TUB_CENTER[0], p.NO34_TUB_CENTER[1], l1_top)
    refs["dc5521_charge_jack"] = make_dc5521_charge_jack(p.EXO_LOWER_Z_BOT)
    refs["xt30_discharge"] = make_xt30()  # REFERENCE model under exo_lower_tub, Z 28.4..33.6 (see electronics.make_xt30)
    refs["fuse_holder_10a"] = make_fuse_holder_10a()

    # 3. Level-2 Compute, Rear Wi-Fi Spoiler & Forward Camera Nose on exo_upper_deck (Z_top = 95.0 mm)
    l2_top = p.EXO_UPPER_Z_TOP
    refs["jetson_nano_2gb"] = make_jetson_nano_2gb(l2_top)
    refs["wifi_t2u_plus"] = make_wifi_archer_t2u_plus(l2_top)

    if camera_mode == "pi_cam_v2":
        refs["camera_mount"] = make_camera_v2_mount(z_offset=l2_top)
        refs["camera"] = make_rpi_camera_v2(p.PICAM_PCB_BACK_X, l2_top + p.PICAM_PCB_Z_BOT_LOCAL)
    else:
        refs["camera_mount"] = make_realsense_d435i_mount(z_offset=l2_top)
        refs["camera"] = make_realsense_d435i(p.D435_X_BACK, l2_top)

    # 4. Level-3 RPLIDAR A1M8-R5 & Slamtec STC-A0317-R01 USB adapter on flat exo_lidar_crown (Z_base = 133.5)
    refs["rplidar_a1m8"] = make_rplidar_a1m8(p.LIDAR_BASE_Z)
    refs["lidar_usb_adapter"] = make_slamtec_usb_adapter(p.LIDAR_BASE_Z)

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
    children.extend(make_stack_fastener_refs().values())
    children.extend(make_exo_electronics_refs(camera_mode=camera_mode).values())
    lbl = "full_amr_assembly" if camera_mode == "pi_cam_v2" else "full_amr_realsense_assembly"
    return b3d.Compound(label=lbl, children=children)
