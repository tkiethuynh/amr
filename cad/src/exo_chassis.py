"""Sculpted Open Exo-Cage v2 Chassis (exo_lower_tub, exo_upper_deck, exo_lidar_crown, spacers).

All printable parts sit flat at Z = 0.0 for zero-support PETG printing on a Bambu Lab A1 mini
(180 x 180 x 180 mm), bolt onto the stock 2.0 mm flat stamped metal base (NO. 1) without drilling steel,
and drop overall AMR turret height from 204.0 mm to 193.0 mm (OPT-A: turret 195.5 -> 193.0, scan 189.5 -> 187.0; round 30: tub floor -3.0 mm on 35 mm standoffs; was 198.5 mm; blind round 6 raised the tub floor +3.0 mm for the measured motor-can clash).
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
    make_mpu9250_gy9250,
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
    make_ziptie_keepouts_dict,
)
from .stock_chassis import (
    _color_part,
    make_hex_standoff_no23,
    make_toggle_switch_eten1021,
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


def make_exo_rear_spacer_35mm(z_offset: float = 0.0) -> b3d.Part:
    """Support-free 35.0 mm PETG standoff compensating 3.0 mm NO. 6 motor bracket flange (print 4x).

    6.0 x 8.0 mm (R = 2.8 mm) rounded-stadium column on a 6.0 x 9.0 x 1.0 mm base
    pad, sitting flush on the 54.0 x 12.0 mm NO. 6 bracket foot while increasing
    Y-wall thickness around the dia-3.2 bore from 1.4 to 2.4 mm (+45% bearing area).
    """
    with b3d.BuildPart() as bp:
        with b3d.BuildSketch():
            b3d.RectangleRounded(p.EXO_REAR_SPACER_D, p.EXO_REAR_SPACER_COL_Y, p.EXO_REAR_SPACER_COL_R)
            b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=p.EXO_REAR_SPACER_H)
        with b3d.BuildSketch(b3d.Plane.XY.offset(0.0)):
            b3d.Rectangle(p.EXO_REAR_SPACER_PAD_X, p.EXO_REAR_SPACER_PAD_Y)
            b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=p.EXO_REAR_SPACER_PAD_H)
    part = bp.part
    if z_offset != 0.0:
        part = b3d.Pos(0.0, 0.0, z_offset) * part
    return _color_part(part, "exo_rear_spacer_35mm_petg", (0.92, 0.26, 0.28))



def make_exo_lower_tub(z_offset: float = 0.0) -> b3d.Part:
    """Level 1 sculpted exo-tub (replaces acrylic NO. 2): LM18200s, Pico, Bucks, IMU, E-TEN1021 & 4 pillars."""
    t = p.EXO_FLOOR_T
    h_pillar = p.EXO_LOWER_PILLAR_H
    with b3d.BuildPart() as bp:
        # 1. Flat 3.0 mm structural base plate with flared side wings
        with b3d.BuildSketch():
            b3d.Polygon(p.EXO_LOWER_OUTLINE_PTS, align=None)
            b3d.fillet(b3d.vertices(), radius=2.5)

            # Stock NO. 1 anchors: 6x real NO. 23 standoff positions (4x rear + 2x mid X-adjustment slots; zero front standoffs)
            with b3d.Locations(*p.REAR_BULKHEAD_HOLES):
                b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
            for sy in (-1.0, 1.0):
                with b3d.Locations((p.EXO_TUB_MID_SLOT_X, sy * 39.35)):
                    b3d.SlotOverall(
                        width=p.EXO_TUB_MID_SLOT_LEN, height=p.EXO_TUB_MID_SLOT_W, rotation=0.0, mode=b3d.Mode.SUBTRACT
                    )

            # Wire pass-through slots (upward PA2.0-6P encoder plugs & front servo/buck trunk)
            _subtract_slot(*p.EXO_TUB_ENCODER_SLOT)
            _subtract_slot(*p.EXO_TUB_FRONT_SLOT)

            # External female DC5521 charging-jack zip-tie slots on -Y wing
            for zx, zy in p.DC5521_ZIP_SLOTS:
                _subtract_slot(zx, zy, 2.2, 4.5, 0.8)
            # XT30 discharge-connector zip-tie anchor slots (XT30 at (76.0, -48.0), Z 50.8..56.0, top flush with floor)
            for zx, zy in p.XT30_ZIP_SLOTS:
                _subtract_slot(zx, zy, 2.2, 4.5, 0.8)
            # 10 A fuse-holder zip-tie slots on the -Y wing (FUSE_HOLDER at (50.2, -59.5))
            for fx, fy in p.FUSE_ZIP_SLOTS:
                _subtract_slot(fx, fy, 4.5, 2.2, 0.8)
            # Heavy-duty 15 A E-TEN1021 toggle switch Ø12.2 mm M12 bushing bore on +Y wing
            with b3d.Locations(p.SW_ETEN_CENTER):
                b3d.Circle(radius=p.SW_ETEN_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)

            # Raspberry Pi Pico 4x M2 & MPU9250 2x M3
            with b3d.Locations(*p.PICO_MOUNT_HOLES):
                b3d.Circle(radius=p.M2_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
            with b3d.Locations(*p.IMU_MOUNT_HOLES):
                b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)

            # Buck #1 crosswise Y zip-tie slots at X = 30.0 mm (Buck #2 crosswise tie drops through existing EXO_TUB_FRONT_SLOT)
            with b3d.Locations(*p.BUCK1_ZIP_SLOTS):
                b3d.SlotOverall(width=p.BUCK_SLOT_LEN, height=p.BUCK_SLOT_W, rotation=p.BUCK_SLOT_ROTATION, mode=b3d.Mode.SUBTRACT)

            # Under-buck cooling & weight-relief windows (safe margins inside 4-sided rails)
            _subtract_slot(56.0, 8.15, 34.0, 14.0, 3.0)
            _subtract_slot(113.5, 6.0, 11.0, 20.0, 3.0)

            # OPT-A extra weight-relief pockets (params.EXO_TUB_RELIEF_EXTRA).
            for _slot in p.EXO_TUB_RELIEF_EXTRA:
                _subtract_slot(*_slot)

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

        # 1a. Rear counterbores removed: all 6 bought 35.0 mm M3 male-female brass standoffs (4x rear + 2x mid)
        # sit directly on bare NO. 1 with 6x M3 x 10 button-head screws (round 30: no shims),
        # keeping full 3.0 mm solid tub floor at all 6 anchor points.

        # 1b. Motor-can relief (blind round 2, finding 10): DISABLED
        # (round 13, AGY audit #2 C11). A 1.0 mm recess over the cans
        # (X [-4, 26], Y +/- [15, 50]) carves 6.5 x 6.5 mm off the bottom
        # of both 9 x 9 mm rear lower pillars and exposes 100% of the
        # bottom 1.0 mm of both rear heat-set inserts, and thins the
        # encoder-slot rim (Y +/-15..19). The supported fix for a failed
        # 2.90 mm can-to-floor check is the 1.0 mm tub shim-up (see
        # params.py MOTOR_CAN_RELIEF_MM and docs/ASSEMBLY.md) - fail
        # loudly here instead of silently carving the pillars.
        if p.MOTOR_CAN_RELIEF_MM > 0:
            raise ValueError(
                "MOTOR_CAN_RELIEF_MM is DISABLED (round 13, AGY C11): the "
                "1.0 mm relief footprint carves the rear pillars and "
                "exposes the rear heat-set inserts. Use the 1.0 mm tub "
                "shim-up instead (docs/ASSEMBLY.md motor-can check)."
            )

        # 2. Raised 4.0 mm exo-wing guard rails along flared +/-Y edges (+Y boxed with transverse stiffening ribs around E-TEN1021 wrench bay)
        wb0, wb1 = p.SW_ETEN_WRENCH_BAY_X
        with b3d.BuildSketch(b3d.Plane.XY.offset(t)):
            with b3d.Locations((64.0, -(p.EXO_LOWER_WING_HALF_Y - 1.1))):
                b3d.RectangleRounded(56.0, 2.2, 0.8)
            for gx0, gx1 in ((36.0, wb0), (wb1, 92.0)):
                with b3d.Locations(((gx0 + gx1) / 2.0, p.EXO_LOWER_WING_HALF_Y - 1.1)):
                    b3d.RectangleRounded(gx1 - gx0, 2.2, 0.8)
            for tx in (wb0 - 1.0, wb1 + 1.0):
                with b3d.Locations((tx, (p.WING_RIB_Y_IN_POS + p.EXO_LOWER_WING_HALF_Y) / 2.0)):
                    b3d.Rectangle(2.0, p.EXO_LOWER_WING_HALF_Y - p.WING_RIB_Y_IN_POS)
        b3d.extrude(amount=4.0)

        # 2b. Pico flanking ribs (finding 14): two support-free vertical ribs on
        # the tub-floor top bridging the 12.5 mm rear cantilever (-30.5..-18.0)
        # back onto the supported tub body:
        #   -Y rib: X -29.0..-10.0, Y -30.0..-27.5 (extends 8.0 mm past NO.1 edge)
        #   +Y rib: X -29.0..-6.5, Y +52.0..+54.5 (ties directly into (-2, +48)
        #           rear pillar, north of a 26 mm Pico Micro-USB plug <= Y 51.5)
        with b3d.BuildSketch(b3d.Plane.XY.offset(t)):
            with b3d.Locations(((p.PICO_RIB_X0 + p.PICO_RIB_X1_POS) / 2.0, p.PICO_RIB_Y_IN_POS + p.PICO_RIB_T / 2.0)):
                b3d.Rectangle(p.PICO_RIB_X1_POS - p.PICO_RIB_X0, p.PICO_RIB_T)
            with b3d.Locations(((p.PICO_RIB_X0 + p.PICO_RIB_X1) / 2.0, -(p.PICO_RIB_Y_IN_NEG + p.PICO_RIB_T / 2.0))):
                b3d.Rectangle(p.PICO_RIB_X1 - p.PICO_RIB_X0, p.PICO_RIB_T)
        b3d.extrude(amount=p.PICO_RIB_H)

        # 2b. Wing root ribs (blind round 4, Major 11): the wings overhang
        # NO.1 by 19.5 mm/side on 3.0 mm PETG with no rib (finding 27).
        # Two support-free ribs on the floor top at the wing roots, just
        # outboard of the LM18200 PCBs, deepen the section from 3.0 to
        # 11.0 mm where the cantilever moment is highest. +Y rib
        # Y 59.0..61.0 (0.80 mm clear of the left LMD PCB edge, 2.0 mm
        # clear of the +Y vent slot); -Y rib Y -60.5..-58.5 (0.30 mm clear
        # of the right LMD PCB edge, 0.6 mm clear of the KCD11 bezel
        # north edge, 1.4 mm clear of the fuse zip slots). X 40..90, clear
        # of the pillars (97..106) and the front slot (90.75).
        with b3d.BuildSketch(b3d.Plane.XY.offset(t)):
            for rx0, rx1 in ((p.WING_RIB_X0, wb0), (wb1, p.WING_RIB_X1)):
                with b3d.Locations(((rx0 + rx1) / 2.0, p.WING_RIB_Y_IN_POS + p.WING_RIB_T / 2.0)):
                    b3d.Rectangle(rx1 - rx0, p.WING_RIB_T)
            with b3d.Locations(((p.WING_RIB_X0 + p.WING_RIB_X1) / 2.0, p.WING_RIB_Y_IN_NEG + p.WING_RIB_T / 2.0)):
                b3d.Rectangle(p.WING_RIB_X1 - p.WING_RIB_X0, p.WING_RIB_T)
        b3d.extrude(amount=p.WING_RIB_H)

        # 2c. Buck #1 (XH-M249) & Buck #2 (VOKTTA LM2596S) 3.5 mm 4-sided drop-in locator rails
        with b3d.BuildSketch(b3d.Plane.XY.offset(t)):
            for (_x0, _x1, _y0, _y1, _z0, _z1) in (
                p.BUCK1_CRADLE_WEST_WALL,
                p.BUCK1_CRADLE_NORTH_WALL,
                p.BUCK1_CRADLE_SOUTH_WALL,
                p.BUCK1_CRADLE_EAST_WALL,
                p.BUCK2_CRADLE_WEST_WALL,
                p.BUCK2_CRADLE_SOUTH_WALL,
                p.BUCK2_CRADLE_NW_WALL,
                p.BUCK2_CRADLE_NE_WALL,
                p.BUCK2_CRADLE_EAST_WALL,
            ):
                with b3d.Locations(((_x0 + _x1) / 2.0, (_y0 + _y1) / 2.0)):
                    b3d.Rectangle(_x1 - _x0, _y1 - _y0)
        b3d.extrude(amount=p.BUCK1_RAIL_H)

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
        # 8.0 mm deep from the tub-floor bottom (Z = 56..64 world) — through the
        # 3.0 mm floor and 5.0 mm into the pillar base, where the 8.0 mm insert
        # sits (Z = 56..64, face flush with the pillar-base face). The insert
        # solid (OD 4.2) intentionally overlaps the pocket wall by 0.1 mm radial
        # (press fit, allowlisted in build_all.py category (e), ~10.3 mm^3).
        with b3d.BuildSketch():
            with b3d.Locations(*p.EXO_LOWER_TO_UPPER_BOLTS):
                b3d.Circle(radius=p.STACK_INSERT_BORE_D / 2.0)
        b3d.extrude(amount=8.0, mode=b3d.Mode.SUBTRACT)

        # 5c. 45-deg chamfer rings over the four insert-pocket ceilings
        # (blind round 8): the flat dia-4.0 mm ceiling at local Z 8.0 was a
        # 4.5 mm^2 downward overhang (analyze_printability warning). The
        # Cone subtract below (dia 4.0 at Z 8.0 to a point at Z 10.0, 45 deg)
        # realises only a 0.4 mm 45-deg chamfer ring: its apex lies inside
        # the existing dia-3.2 bore void, so the cut surface runs from
        # r 2.0 / Z 8.0 to r 1.6 / Z 8.4 and no flat 0-deg ceiling remains.
        # The cone void sits entirely above the 8.0 mm insert (Z 56..64
        # world), so no modelled dimension changes and the insert fit is
        # untouched. Pocket total depth 10.0 mm into the 38.0 mm pillar.
        with b3d.Locations(*[(bx, by, 8.0) for bx, by in p.EXO_LOWER_TO_UPPER_BOLTS]):
            b3d.Cone(
                bottom_radius=p.STACK_INSERT_BORE_D / 2.0,
                top_radius=0.0,
                height=2.0,
                # Cone defaults to CENTER align in Z (would span Z 7..9,
                # entirely inside the pocket + bore void - a no-op); MIN
                # puts the base on the pocket ceiling, apex at Z 10.0.
                align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.MIN),
                mode=b3d.Mode.SUBTRACT,
            )

    part = bp.part
    if z_offset != 0.0:
        part = b3d.Pos(0.0, 0.0, z_offset) * part
    return _color_part(part, "exo_lower_tub_petg", (0.76, 0.80, 0.84))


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

            # Dual underside cooling vents, rear cable trunk slot & weight-relief windows
            for slot in p.EXO_UPPER_COOLING_SLOTS:
                _subtract_slot(*slot)
            _subtract_slot(*p.EXO_UPPER_REAR_SLOT)
            for sy in (-1.0, 1.0):
                _subtract_slot(51.0, sy * 48.0, 38.0, 10.0, 3.0)
            _subtract_slot(91.0, 0.0, 10.0, 56.0, 3.0)
            _subtract_slot(119.0, 0.0, 10.0, 28.0, 3.0)

            # OPT-A extra weight-relief pockets (params.EXO_UPPER_RELIEF_EXTRA).
            for _slot in p.EXO_UPPER_RELIEF_EXTRA:
                _subtract_slot(*_slot)

            # Universal forward camera bay (Pi Camera V2 today -> RealSense D435i later)
            with b3d.Locations(*p.CAM_BAY_REAR_M3, *p.CAM_BAY_FRONT_M3):
                b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
            with b3d.Locations(p.CAM_BAY_TRIPOD_HOLE):
                b3d.Circle(radius=p.TRIPOD_1_4_20_D / 2.0, mode=b3d.Mode.SUBTRACT)
            _subtract_slot(*p.CAM_FFC_SLOT)
        b3d.extrude(amount=t)

        # 2. 4x Sculpted Roof Exo-Pillars (Z_local = 3.0..36.5 mm -> Z_world = 102.0..135.5 mm, OPT-A)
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
        # 8.0 mm deep from the deck-floor bottom (Z = 99..107 world) — through
        # the 3.0 mm floor and 5.0 mm into the roof-pillar base, where the
        # 8.0 mm insert sits (Z = 99..107, face flush with the pillar-base
        # face). Press fit as in 5b above.
        with b3d.BuildSketch():
            with b3d.Locations(*p.EXO_UPPER_TO_CROWN_BOLTS):
                b3d.Circle(radius=p.STACK_INSERT_BORE_D / 2.0)
        b3d.extrude(amount=8.0, mode=b3d.Mode.SUBTRACT)

        # 4c. 45-deg chamfer rings over the four insert-pocket ceilings
        # (blind round 8): as 5c in the tub - flat dia-4.0 mm ceiling at
        # local Z 8.0 replaced by the same Cone subtract, realised as a
        # 0.4 mm 45-deg chamfer ring (r 2.0 / Z 8.0 to r 1.6 / Z 8.4),
        # not a cone to a point - the apex lies inside the dia-3.2 bore.
        # The cone void sits entirely above the 8.0 mm insert (Z 99..107
        # world), so no modelled dimension changes and the insert fit is
        # untouched. Pocket total depth 10.0 mm into the 33.5 mm pillar (OPT-A).
        with b3d.Locations(*[(bx, by, 8.0) for bx, by in p.EXO_UPPER_TO_CROWN_BOLTS]):
            b3d.Cone(
                bottom_radius=p.STACK_INSERT_BORE_D / 2.0,
                top_radius=0.0,
                height=2.0,
                # As 5c above: explicit MIN align in Z (Cone defaults
                # to CENTER, which would span Z 7..9 - a no-op).
                align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.MIN),
                mode=b3d.Mode.SUBTRACT,
            )

    part = bp.part
    if z_offset != 0.0:
        part = b3d.Pos(0.0, 0.0, z_offset) * part
    return _color_part(part, "exo_upper_deck_petg", (0.06, 0.68, 0.66))


def make_exo_lidar_crown(z_offset: float = 0.0) -> b3d.Part:
    """Level 3 cyber-orange insulating Exo-Crown for RPLIDAR A1M8-R5 + Slamtec STC-A0317-R01 USB adapter."""
    t = p.EXO_CROWN_T
    cx = (p.EXO_CROWN_X_MIN + p.EXO_CROWN_X_MAX) / 2.0
    len_x = p.EXO_CROWN_X_MAX - p.EXO_CROWN_X_MIN
    stc_cx, stc_cy = p.STC_ADAPTER_CX, p.STC_ADAPTER_CY
    with b3d.BuildPart() as bp:
        # 1. Flat 2.5 mm solid insulating crown plate (OPT-A)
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
            # Y = +/-10.75, 7.5 mm wide -> Y in [7.0, 14.5] / [-14.5, -7.0], inside heatsink Y [-20, +20]).
            # Was Y = +/-45.0 mm, 20.75 mm outboard of the heatsink edge.
            for sy in (-1.0, 1.0):
                _subtract_slot(p.EXO_CROWN_LOUVER_CX, sy * p.EXO_CROWN_LOUVER_CY, p.EXO_CROWN_LOUVER_LEN_X, p.EXO_CROWN_LOUVER_WID_Y, 2.5)

            # Zip-tie retention slots flanking Slamtec STC-A0317-R01 (+Y rear shoulder)
            for zx, zy in p.STC_ZIP_SLOTS:
                _subtract_slot(zx, zy, 4.5, 2.2, 0.8)

            # Weight-relief & convection pockets (lowers top-deck CG; >= 6.0 mm from all bolts, slots, ribs & edges)
            _subtract_slot(44.0, -38.0, 68.0, 20.0, 4.0)  # OPT-A: widened 60 -> 68 (still >= 6.0 from the (86, -28) leg hole and the (4, -55.5) bolt hole; but the widening cuts the web to the (3, -35) pocket to 2.00 mm — X 8.0..10.0, the true crown minimum, see params.py)
            _subtract_slot(84.0, 42.0, 24.0, 12.0, 3.0)
            _subtract_slot(93.0, 0.0, 10.0, 40.0, 3.0)
            _subtract_slot(28.0, 0.0, 12.0, 28.0, 3.0)
            _subtract_slot(3.0, -35.0, 10.0, 22.0, 3.0)

            # OPT-A extra weight-relief pockets (params.EXO_CROWN_RELIEF_EXTRA).
            for _slot in p.EXO_CROWN_RELIEF_EXTRA:
                _subtract_slot(*_slot)
        b3d.extrude(amount=t)

        # 2. Longitudinal top stiffening ribs (Z = 2.5..4.5 mm, strictly outside A1M8-R5 & 20 mm STC cradle)
        with b3d.BuildSketch(b3d.Plane.XY.offset(t)):
            for sy in (-1.0, 1.0):
                with b3d.Locations((50.0, sy * 55.5)):
                    b3d.RectangleRounded(67.0, 3.0, 1.0)
        b3d.extrude(amount=2.0)

        # 3a. 4x PCB standoff rails for Slamtec STC-A0317-R01 (1.5 mm high -> Z_pcb = 139.5 mm, OPT-A; was 142.0)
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
    return _color_part(part, "exo_lidar_crown_petg", (0.96, 0.44, 0.10))


def _make_brass_insert(cx: float, cy: float, z_bot: float, label: str) -> b3d.Shape:
    """Brass M3 heat-set stack insert: OD 4.2 mm tube, 3.0 mm bore, 8.0 mm long.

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

    Lower inserts fill the lower-pillar pockets (Z = 56..64, world, face
    flush with the pillar-base face); upper inserts fill the roof-pillar
    pockets (Z = 99..107, world). Bolts are not modelled as solids (no
    fastener is modelled anywhere in this repo): M3 x 45 lower (head on deck
    top Z = 102.0, 7.0 mm engagement) and M3 x 35 upper (OPT-A; head on crown top
    Z = 138.0, 4.0 mm engagement); see params.py for the full arithmetic.
    """
    refs: Dict[str, b3d.Shape] = {}
    for idx, (bx, by) in enumerate(p.EXO_LOWER_TO_UPPER_BOLTS):
        refs[f"stack_insert_lower_{idx}"] = _make_brass_insert(
            bx, by, p.EXO_LOWER_Z_BOT, f"stack_insert_lower_{idx}"
        )
    for idx, (bx, by) in enumerate(p.EXO_UPPER_TO_CROWN_BOLTS):
        refs[f"stack_insert_upper_{idx}"] = _make_brass_insert(
            bx, by, p.EXO_UPPER_Z_BOT, f"stack_insert_upper_{idx}"
        )
    return refs


def _make_tub_anchor_bolt(cx: float, cy: float, shank_len: float, label: str, head_drop: float = 0.0) -> b3d.Compound:
    """M3 button-head tub anchor bolt + washer (finding 1; round 30: M3 x 10 into the
    bought 35.0 mm standoffs, no shims).

    Washer Z 59.0..59.5, button head Z 59.5..61.15 (dia 5.7 x 1.65), shank
    dia 3.0 from Z 59.5 down shank_len; head_drop lowers the whole bolt
    (unused in the 6-anchor layout — kept for call-site compatibility).
    M3 x 10 bolts reach Z 49.5 (6.5 mm into the 35.0 mm standoff top;
    standoff top Z = 56.0). Head top 61.15 (1.35 mm below the LM18200 PCB
    bottom 62.5) - drive all 6 before fitting the LM18200s.
    """
    z_head_bot = p.EXO_LOWER_Z_TOP + p.TUB_ANCHOR_WASHER_T - head_drop   # 57.5 mm (56.0 mm rear)
    parts: list[b3d.Shape] = []
    washer = b3d.Pos(cx, cy, p.EXO_LOWER_Z_TOP + p.TUB_ANCHOR_WASHER_T / 2.0 - head_drop) * b3d.Cylinder(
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
    """M3 hex nut under NO. 1 (2x front MF brass standoffs only, round 30b): 5.5 mm A/F, 2.4 mm thick, Z 16.6..19.0."""
    with b3d.BuildPart() as bp:
        with b3d.BuildSketch(b3d.Plane.XY.offset(p.NO1_Z_BOT - p.TUB_ANCHOR_NUT_T)):
            with b3d.Locations((cx, cy)):
                b3d.RegularPolygon(radius=p.TUB_ANCHOR_NUT_AF / math.sqrt(3.0), side_count=6)
                b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=p.TUB_ANCHOR_NUT_T)
    return _color_part(bp.part, label, (0.78, 0.80, 0.84))


def _make_no23_stud(cx: float, cy: float, label: str) -> b3d.Shape:
    """Male M3 stud of a NO. 23 male-female brass standoff (blind round 2, finding 2).

    Dia 3.0, Z 16.5..21.0: starts at the standoff base (Z 21.0, seated
    directly on NO. 1 since round 13, AGY C1) through the NO. 1 dia-3.2
    hole (2.0 mm) into the under-NO.1 nut (Z 16.6..19.0), tip 0.1 mm
    below the nut. The stud is the standoff's own male end, modelled as
    its own ref (the standoff solid keeps its dia-3.2 through-bore as
    the clearance representation). Blind round 8 put a 3.0 mm shim UNDER
    the standoff (base Z 24.0), leaving this stud detached by a 3.0 mm
    air gap with zero nut engagement - fixed round 13 by moving the shim
    ABOVE the standoff; round 30 deletes the shim entirely (35.0 mm
    standoff seats directly on NO. 1, base Z 21.0).
    """
    z_top = p.NO1_Z_TOP
    stud = b3d.Pos(cx, cy, z_top - p.TUB_ANCHOR_NO23_STUD_L / 2.0) * b3d.Cylinder(
        radius=1.5, height=p.TUB_ANCHOR_NO23_STUD_L
    )
    return _color_part(stud, label, (0.82, 0.68, 0.26))


def _make_no23_ff_bottom_screw(cx: float, cy: float, label: str) -> b3d.Compound:
    """M3 x 8 socket-head screw from below through NO. 1 into a female-female
    plastic standoff bottom thread (round 30b, on-hand stock).

    ISO 4762 socket head dia 5.5 x 3.0, Z 16.0..19.0 (head bottom Z = 16.0 mm
    = lowest point on the robot, 0.5 mm below the MF stud tips); shank dia 3.0
    x 8.0 from the under-head face (Z 19.0, flush under NO. 1) up through the
    NO. 1 dia-3.2 hole (2.0 mm) into the standoff bottom thread, tip Z = 27.0
    (6.0 mm engagement). No hex nut: the screw threads directly into the
    standoff. If the socket-head clearance below NO. 1 is tight, swap the head
    for a button head (dia 5.7 x 1.65, bottom Z = 17.35 mm).
    """
    parts: list[b3d.Shape] = []
    head = b3d.Pos(cx, cy, p.NO1_Z_BOT - p.STACK_BOLT_HEAD_H / 2.0) * b3d.Cylinder(
        radius=p.STACK_BOLT_HEAD_D / 2.0, height=p.STACK_BOLT_HEAD_H
    )
    parts.append(_color_part(head, f"{label}_head", (0.78, 0.80, 0.84)))
    shank = b3d.Pos(cx, cy, p.NO1_Z_BOT + p.NO23_FF_BOTTOM_SCREW_L / 2.0) * b3d.Cylinder(
        radius=1.5, height=p.NO23_FF_BOTTOM_SCREW_L
    )
    parts.append(_color_part(shank, f"{label}_shank", (0.78, 0.80, 0.84)))
    return b3d.Compound(label=label, children=parts)


def make_tub_anchor_fastener_refs() -> Dict[str, b3d.Shape]:
    """6x M3 x 10 button-head tub anchor bolts + mixed under-NO.1 fastening
    (round 30b: 35 mm standoffs, no shims, on-hand mixed stock).

    All 6 bought 35.0 mm M3 hex standoffs ((-13, +/-44), (35, +/-44),
    (77.7, +/-39.35)) sit directly on bare NO. 1, clamped from above by
    6x M3 x 10 button-head screws + M3 washers (6.5 mm thread engagement;
    head top Z = 61.15 mm). Under NO. 1 the fastening is MIXED: the 2 front
    male-female brass standoffs (77.7, +/-39.35) lock with their own male M3
    studs down through NO. 1 into M3 hex nuts (tip Z = 16.5 mm); the other 4
    female-female plastic standoffs are clamped by M3 x 8 socket-head screws
    from below through NO. 1 (6.0 mm engagement, head bottom Z = 16.0 mm =
    lowest point). All shanks / studs pass through modelled dia-3.2
    bores (tub floor, NO. 1, standoff) - no allowlist pairs needed.
    """
    refs: Dict[str, b3d.Shape] = {}
    for idx, (bx, by) in enumerate(p.NO23_FF_HOLES + p.NO23_MF_HOLES):
        refs[f"tub_anchor_bolt_no23_{idx}"] = _make_tub_anchor_bolt(
            bx, by, p.TUB_ANCHOR_MIDFRONT_BOLT_L, f"tub_anchor_bolt_no23_{idx}"
        )
        if (bx, by) in p.NO23_MF_HOLES:
            refs[f"tub_anchor_stud_no23_{idx}"] = _make_no23_stud(bx, by, f"tub_anchor_stud_no23_{idx}")
            refs[f"tub_anchor_nut_no23_{idx}"] = _make_tub_anchor_nut(bx, by, f"tub_anchor_nut_no23_{idx}")
        else:
            refs[f"tub_anchor_ff_screw_no23_{idx}"] = _make_no23_ff_bottom_screw(
                bx, by, f"tub_anchor_ff_screw_no23_{idx}"
            )
    return refs


def make_camera_mount_fastener_refs(camera_mode: str) -> b3d.Compound:
    """M3 x 10 ISO 4762 socket-head bolts + under-deck M3 hex nuts clamping camera mounts to exo_upper_deck."""
    pts = list(p.CAM_BAY_REAR_M3) + (list(p.CAM_BAY_FRONT_M3) if camera_mode == "pi_cam_v2" else [])
    parts: list[b3d.Shape] = []
    z_head_bot = p.EXO_UPPER_Z_TOP + 3.0
    z_nut_bot = p.EXO_UPPER_Z_BOT - p.TUB_ANCHOR_NUT_T
    for idx, (cx, cy) in enumerate(pts):
        head = b3d.Pos(cx, cy, z_head_bot + p.STACK_BOLT_HEAD_H / 2.0) * b3d.Cylinder(
            radius=p.STACK_BOLT_HEAD_D / 2.0, height=p.STACK_BOLT_HEAD_H
        )
        shank = b3d.Pos(cx, cy, z_head_bot - p.CAM_BAY_BOLT_L / 2.0) * b3d.Cylinder(
            radius=1.5, height=p.CAM_BAY_BOLT_L
        )
        with b3d.BuildPart() as bp_nut:
            with b3d.BuildSketch(b3d.Plane.XY.offset(z_nut_bot)):
                with b3d.Locations((cx, cy)):
                    b3d.RegularPolygon(radius=p.TUB_ANCHOR_NUT_AF / math.sqrt(3.0), side_count=6)
                    b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
            b3d.extrude(amount=p.TUB_ANCHOR_NUT_T)
        parts.append(_color_part(head, f"cam_m3_head_{idx}", (0.78, 0.80, 0.84)))
        parts.append(_color_part(shank, f"cam_m3_shank_{idx}", (0.78, 0.80, 0.84)))
        parts.append(_color_part(bp_nut.part, f"cam_m3_nut_{idx}", (0.78, 0.80, 0.84)))
    return b3d.Compound(label="camera_mount_fasteners", children=parts)


def make_exo_electronics_refs(camera_mode: str = "pi_cam_v2", include_routing: bool = True) -> Dict[str, b3d.Shape]:
    """Build hardware spacers, electronics modules, Wi-Fi dongle, camera & RPLIDAR at assembly Z."""
    if camera_mode not in ("pi_cam_v2", "realsense_d435i"):
        raise ValueError(f"Unsupported camera_mode={camera_mode!r}")

    refs: Dict[str, b3d.Shape] = {}

    # 1. Chassis anchors: 6x bought 35.0 mm M3 hex standoffs (5.5 mm A/F)
    # seated DIRECTLY on bare NO.1 at the 6 real standoff holes (4x rear + 2x mid).
    # No shims (round 30). MIXED stock (round 30b): 4x female-female plastic
    # (nylon) at the rear bulkhead holes, 2x male-female brass at the
    # mid-outboard (front) holes. Zero front standoffs (front 4 NO. 1 holes
    # belong to the MG996R servo mount only).
    for idx, (sx, sy) in enumerate(p.NO23_FF_HOLES + p.NO23_MF_HOLES):
        _is_mf = (sx, sy) in p.NO23_MF_HOLES
        refs[f"standoff_no23_{idx}"] = make_hex_standoff_no23(
            sx, sy, p.NO1_Z_TOP, p.NO23_STANDOFF_H,
            f"NO23_{'brass' if _is_mf else 'plastic'}_standoff_{idx}",
            af=p.NO23_STANDOFF_AF,
            color=(0.82, 0.68, 0.26) if _is_mf else (0.92, 0.92, 0.90),
        )

    # Tub anchor fasteners (finding 1) + optional wire/zip-tie routing keepouts
    refs.update(make_tub_anchor_fastener_refs())
    if include_routing:
        refs["lidar_harness_7pin"] = make_lidar_harness()
        refs["stc_usb_adapter_cable"] = make_stc_usb_adapter_cable()
        refs["motor_wire_routing"] = make_motor_wire_routing()
        refs["trunk_cables"] = make_trunk_cables()
        refs["power_12v"] = make_power_distribution_12v()
        refs["j6_uart_cable"] = make_j6_uart_cable()
        refs.update(make_ziptie_keepouts_dict())
    refs["camera_mount_fasteners"] = make_camera_mount_fastener_refs(camera_mode)

    # 2. Level-1 Electronics on exo_lower_tub (Z_top = 59.0 mm)
    l1_top = p.EXO_LOWER_Z_TOP
    refs["pico"] = make_rpi_pico(p.PICO_CENTER, l1_top)
    refs["imu_mpu9250"] = make_mpu9250_gy9250(p.IMU_CENTER, l1_top)
    refs["lmd_left"] = make_lmd18200_driver(p.LMD_LEFT_CENTER, l1_top, "LM18200_left")
    refs["lmd_right"] = make_lmd18200_driver(p.LMD_RIGHT_CENTER, l1_top, "LM18200_right")
    refs["buck1"] = make_buck_converter(p.BUCK1_CENTER, p.BUCK1_SIZE, l1_top, "Buck1_5V_5A")
    refs["buck2"] = make_buck_converter(p.BUCK2_CENTER, p.BUCK2_SIZE, l1_top, "Buck2_Servo_5V")
    # E-TEN1021 15 A SPST toggle switch on +Y flared wing (replaces KCD11 + rear-bay MOSFET).
    refs["switch_eten1021"] = make_toggle_switch_eten1021(p.SW_ETEN_CENTER[0], p.SW_ETEN_CENTER[1], l1_top)
    refs["dc5521_charge_jack"] = make_dc5521_charge_jack(p.EXO_LOWER_Z_BOT)
    refs["xt30_discharge"] = make_xt30()
    refs["fuse_holder_10a"] = make_fuse_holder_10a()

    # 3. Level-2 Compute, Rear Wi-Fi Spoiler & Forward Camera Nose on exo_upper_deck (Z_top = 102.0 mm)
    l2_top = p.EXO_UPPER_Z_TOP
    refs["jetson_nano_2gb"] = make_jetson_nano_2gb(l2_top)
    refs["wifi_t2u_plus"] = make_wifi_archer_t2u_plus(l2_top)

    if camera_mode == "pi_cam_v2":
        refs["camera_mount"] = make_camera_v2_mount(z_offset=l2_top)
        refs["camera"] = make_rpi_camera_v2(p.PICAM_PCB_BACK_X, l2_top + p.PICAM_PCB_Z_BOT_LOCAL)
    else:
        refs["camera_mount"] = make_realsense_d435i_mount(z_offset=l2_top)
        refs["camera"] = make_realsense_d435i(p.D435_X_BACK, l2_top)

    # 4. Level-3 RPLIDAR A1M8-R5 & Slamtec STC-A0317-R01 USB adapter on flat exo_lidar_crown (Z_base = 138.0)
    refs["rplidar_a1m8"] = make_rplidar_a1m8(p.LIDAR_BASE_Z)
    refs["lidar_usb_adapter"] = make_slamtec_usb_adapter(p.LIDAR_BASE_Z)

    return refs


def make_full_amr_assembly(
    steer_deg: float = 0.0,
    camera_mode: str = "pi_cam_v2",
    include_routing: bool = True,
) -> b3d.Compound:
    """Assemble v2 Low-Profile Sculpted Exo-Cage AMR on stock 2.0 mm flat metal base NO. 1."""
    children: list[b3d.Shape] = [
        make_stock_metal_base_no1(z_offset=p.NO1_Z_BOT),
        make_exo_lower_tub(z_offset=p.EXO_LOWER_Z_BOT),
        make_exo_upper_deck(z_offset=p.EXO_UPPER_Z_BOT),
        make_exo_lidar_crown(z_offset=p.EXO_CROWN_Z_BOT),
    ]
    children.extend(make_stock_hardware_refs(steer_deg=steer_deg).values())
    children.extend(make_stack_fastener_refs().values())
    children.extend(make_exo_electronics_refs(camera_mode=camera_mode, include_routing=include_routing).values())
    lbl = "full_amr_assembly" if camera_mode == "pi_cam_v2" else "full_amr_realsense_assembly"
    return b3d.Compound(label=lbl, children=children)
