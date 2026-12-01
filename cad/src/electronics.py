"""Calibrated color-coded build123d reference models for AMR electronics & sensors (units: mm)."""

from __future__ import annotations

import math

import build123d as b3d

from . import params as p
from .stock_chassis import _color_part


def make_lmd18200_driver(center_xy: tuple[float, float], z_deck_top: float, label: str) -> b3d.Compound:
    """Black QSK3786 LMD18200T module from user's photos: 59.0 x 34.5 mm PCB (footprint NOT caliper-verified for the QSK3786 — measure on hardware), 7-fin heatsink, 5-pin IN header + 4-way OUT screw terminal."""
    cx, cy = center_xy
    z_pcb = z_deck_top + p.LMD_STANDOFF_H           # 57.5 mm on exo_lower_tub
    z_pcb_top = z_pcb + 1.6                         # 59.1 mm
    parts: list[b3d.Shape] = []

    for dx in (-p.LMD_PITCH_X / 2.0, p.LMD_PITCH_X / 2.0):
        for dy in (-p.LMD_PITCH_Y / 2.0, p.LMD_PITCH_Y / 2.0):
            st = b3d.Pos(cx + dx, cy + dy, z_deck_top + p.LMD_STANDOFF_H / 2.0) * b3d.Cylinder(
                radius=2.3, height=p.LMD_STANDOFF_H
            )
            parts.append(_color_part(st, f"{label}_standoff", (0.82, 0.68, 0.26)))

    pcb = b3d.Pos(cx, cy, z_pcb + 0.8) * b3d.Box(p.LMD_LEN_X, p.LMD_WID_Y, 1.6)
    parts.append(_color_part(pcb, f"{label}_pcb", (0.05, 0.05, 0.06)))

    # QSK3786 IN header (left) + OUT screw terminal (right) — supersedes the
    # green 4-terminal board (provisional GND/PWM/DIR/BRAKE pinout, 2026-11-30).
    # IN header, 5 pins, 2.54 mm pitch, order along Y from Liam's photos
    # (QSK3786 silkscreen; +5V at the +Y end, PWM at the -Y end — orientation
    # derived from the LED/heatsink positions in the photos, verify on
    # hardware): +5V / GND / DIR (方向) / BRAKE (刹车) / PWM.
    # OUT terminal, 4-way 5.08 mm green screw terminal: VCC / GND / OUT1 / OUT2
    # (red/black motor wires in the photos; 4th label not legible).
    # +5V pin: UNVERIFIED — no QSK3786 module datasheet or listing was found
    # online (web search 2026-12-01: only the TI LMD18200 IC datasheet
    # SNVS091F - no QSK3786 module source exists in the results), and
    # the LMD18200 IC itself has no 5 V supply pin (logic pins 3/4/5 draw
    # <=10 uA; VIH min 2.0 V, so Pico 3.3 V logic is compatible at the IC).
    # The +5V pin is therefore either a 5 V logic-supply INPUT (feed it from
    # Buck #1 5 V, NOT from the Pico) or an onboard-regulated 5 V OUTPUT
    # (leave it unconnected — never tie another 5 V source to it).
    # SAFE TEST before wiring it: power the driver from VCC only (motor
    # disconnected), measure the +5V pin to GND with a multimeter. ~0 V =
    # input: feed it Buck #1 5 V. ~5 V = output: leave it unconnected.
    # Do NOT connect +5V to the Pico (no 5 V output on the Pico except VBUS).
    # Also verify the photo-derived header order by continuity before
    # powering: header DIR/BRAKE/PWM pins to LMD18200 IC pins 3/4/5
    # (DIR -> 3, BRAKE -> 4, PWM -> 5). The order is unverified against
    # the silkscreen/datasheet - see docs/ASSEMBLY.md pre-power gate.
    hdr_x = cx - 26.0
    hdr = b3d.Pos(hdr_x, cy, z_pcb_top + 1.25) * b3d.Box(2.54, 12.7, 2.5)
    parts.append(_color_part(hdr, f"{label}_in_header", (0.10, 0.10, 0.12)))
    for pin_name, py_off in (("PWM", -5.08), ("BRAKE", -2.54), ("DIR", 0.0),
                              ("GND", 2.54), ("P5V", 5.08)):
        pin = b3d.Pos(hdr_x, cy + py_off, z_pcb_top + 2.5 + 3.0) * b3d.Cylinder(radius=0.32, height=6.0)
        parts.append(_color_part(pin, f"{label}_in_pin_{pin_name}", (0.80, 0.80, 0.82)))
    term = b3d.Pos(cx + 23.0, cy, z_pcb_top + 5.25) * b3d.Box(8.5, 20.5, 10.5)
    parts.append(_color_part(term, f"{label}_term_right", (0.14, 0.62, 0.30)))
    for idx_s, sy_off in enumerate((-7.62, -2.54, 2.54, 7.62)):
        screw = b3d.Pos(cx + 23.0, cy + sy_off, z_pcb_top + 10.65) * b3d.Cylinder(radius=1.8, height=0.4)
        parts.append(_color_part(screw, f"{label}_term_right_s{idx_s}", (0.84, 0.66, 0.22)))

    # Upright TI LMD18200T IC + black 7-fin extruded aluminum heatsink (top at z_pcb_top + 30.4 = 89.5 mm)
    ic_body = b3d.Pos(cx, cy + 2.0, z_pcb_top + 6.5) * b3d.Box(20.0, 5.0, 13.0)
    parts.append(_color_part(ic_body, f"{label}_lmd18200t", (0.12, 0.12, 0.14)))

    hs_h = p.LMD_HEATSINK_H
    hs_base = b3d.Pos(cx, cy + 6.5, z_pcb_top + hs_h / 2.0) * b3d.Box(35.0, 3.0, hs_h)
    hs_fins = [
        b3d.Pos(cx + fx, cy + 10.5, z_pcb_top + hs_h / 2.0) * b3d.Box(1.8, 7.0, hs_h)
        for fx in (-16.6, -11.0, -5.5, 0.0, 5.5, 11.0, 16.6)
    ]
    hs = hs_base.fuse(*hs_fins)
    parts.append(_color_part(hs, f"{label}_heatsink_7fin", (0.13, 0.14, 0.16)))

    # Front electrolytic filter cap, DS1 red LED & 5x bias/pull-up resistors
    cap = b3d.Pos(cx + 8.5, cy - 9.5, z_pcb_top + 6.0) * b3d.Cylinder(radius=4.0, height=12.0)
    led = b3d.Pos(cx - 11.5, cy - 10.0, z_pcb_top + 2.2) * b3d.Cylinder(radius=1.5, height=4.4)
    parts.append(_color_part(cap, f"{label}_cap", (0.14, 0.15, 0.18)))
    parts.append(_color_part(led, f"{label}_led_ds1", (0.85, 0.12, 0.12)))
    for rx_off in (-8.5, -5.5, -2.5, 0.5, 3.5):
        res = b3d.Pos(cx + rx_off, cy - 9.5, z_pcb_top + 1.5) * b3d.Box(2.0, 6.0, 2.2)
        parts.append(_color_part(res, f"{label}_res", (0.20, 0.45, 0.78)))

    # Add-on bulk decoupling (blind round 5, minor m8; ARCHITECTURE.md
    # already required it, it was unmodelled): 1000 uF / 25 V low-ESR
    # electrolytic, dia 10 x 20 mm, lying on the OUT terminal block with
    # its axis along X (centre (cx + 23, cy, 74.95): rests on the terminal
    # screw heads, top Z 79.95, 12.05 mm clear of the upper deck) + 1 uF
    # ceramic bypass on the PCB just west of the terminal (3.2 x 1.6 x
    # 1.6 mm, base on the PCB top Z 59.1). Leads to the VCC/GND screws
    # are not modelled (short, < 10 mm). See params.py LMD_BULK_CAP_*.
    bulk = b3d.Pos(cx + 23.0, cy, p.LMD_BULK_CAP_CZ) * b3d.Cylinder(
        radius=p.LMD_BULK_CAP_D / 2.0, height=p.LMD_BULK_CAP_L, rotation=(0, 90, 0)
    )
    parts.append(_color_part(bulk, f"{label}_bulk_cap_1000uf", (0.10, 0.10, 0.35)))
    bx, by, bz = p.LMD_BULK_CAP_CERAMIC
    cer = b3d.Pos(cx + 15.5, cy, z_pcb_top + bz / 2.0) * b3d.Box(bx, by, bz)
    parts.append(_color_part(cer, f"{label}_bypass_cap_1uf", (0.75, 0.55, 0.10)))

    return b3d.Compound(label=label, children=parts)


def make_rpi_pico(center_xy: tuple[float, float], z_deck_top: float) -> b3d.Compound:
    """Raspberry Pi Pico (RP2040): 21 x 51 x 1.0 mm PCB on 4 mm M2 standoffs (+Y Micro-USB)."""
    cx, cy = center_xy
    z_pcb = z_deck_top + p.PICO_STANDOFF_H
    parts: list[b3d.Shape] = []

    for sx, sy in p.PICO_MOUNT_HOLES:
        st = b3d.Pos(sx, sy, z_deck_top + p.PICO_STANDOFF_H / 2.0) * b3d.Cylinder(
            radius=1.9, height=p.PICO_STANDOFF_H
        )
        parts.append(_color_part(st, "pico_standoff", (0.82, 0.68, 0.26)))

    pcb = b3d.Pos(cx, cy, z_pcb + 0.5) * b3d.Box(p.PICO_WID_X, p.PICO_LEN_Y, 1.0)
    parts.append(_color_part(pcb, "pico_pcb", (0.10, 0.52, 0.24)))

    mcu = b3d.Pos(cx, cy, z_pcb + 1.5) * b3d.Box(7.0, 7.0, 1.0)
    parts.append(_color_part(mcu, "pico_rp2040", (0.12, 0.12, 0.14)))

    usb = b3d.Pos(cx, cy + p.PICO_LEN_Y / 2.0 - 1.5, z_pcb + 2.5) * b3d.Box(7.6, 5.6, 3.0)
    parts.append(_color_part(usb, "pico_micro_usb", (0.78, 0.80, 0.84)))

    for dx in (-8.89, 8.89):
        pin_hdr = b3d.Pos(cx + dx, cy, z_pcb + 5.0) * b3d.Box(2.5, 49.0, 8.0)
        parts.append(_color_part(pin_hdr, "pico_headers", (0.15, 0.15, 0.17)))

    return b3d.Compound(label="RPi_Pico_RP2040", children=parts)


def make_mpu6050_gy521(center_xy: tuple[float, float], z_deck_top: float) -> b3d.Compound:
    """MPU6050 (GY-521) IMU breakout: 16 x 21 x 1.6 mm on 4 mm M3 standoffs."""
    cx, cy = center_xy
    z_pcb = z_deck_top + p.IMU_STANDOFF_H
    parts: list[b3d.Shape] = []

    for sx, sy in p.IMU_MOUNT_HOLES:
        st = b3d.Pos(sx, sy, z_deck_top + p.IMU_STANDOFF_H / 2.0) * b3d.Cylinder(
            radius=2.2, height=p.IMU_STANDOFF_H
        )
        parts.append(_color_part(st, "imu_standoff", (0.82, 0.68, 0.26)))

    pcb = b3d.Pos(cx, cy, z_pcb + 0.8) * b3d.Box(p.IMU_WID_X, p.IMU_LEN_Y, 1.6)
    parts.append(_color_part(pcb, "imu_pcb", (0.10, 0.30, 0.72)))

    ic = b3d.Pos(cx, cy, z_pcb + 2.1) * b3d.Box(4.0, 4.0, 1.0)
    parts.append(_color_part(ic, "imu_mpu6050_qfn", (0.14, 0.14, 0.16)))

    pins = b3d.Pos(cx - 5.5, cy, z_pcb + 5.6) * b3d.Box(2.6, 19.0, 8.0)
    parts.append(_color_part(pins, "imu_header", (0.15, 0.15, 0.17)))

    return b3d.Compound(label="MPU6050_GY521", children=parts)


def make_buck_converter(
    center_xy: tuple[float, float],
    size_xyz: tuple[float, float, float],
    z_deck_top: float,
    label: str,
) -> b3d.Compound:
    """Reference DC-DC 5V buck converter module on a 2 mm VHB foam pad.

    Retention (finding 10): the pad is the primary retention (2.0 mm foam
    tape under the full PCB footprint); secondary is 1 zip-tie per buck
    through both floor slots, over the module. The floor slots are zip-tie
    slots, NOT mounting-hole positions (real module hole positions are
    unverified) - the pad has the tie slots cut through it so the tie passes.
    Tie lane (blind round 2, finding 22): the tie slots sit 8.0 mm off the
    module centreline toward the inter-buck gap (p.BUCK_TIE_Y_OFFSET), so
    the tie runs in the clear lane beside the modelled 12 x 12 mm centre
    inductor, NOT over it (0.75 mm clear of the inductor, 0.75 mm inside
    the Buck #2 PCB edge). Verify the real modules' inductor position on
    hardware - if the real inductor is wider than 12 mm or off-centre,
    re-route the tie into the clear lane beside it.
    """
    cx, cy = center_xy
    sx, sy, sz = size_xyz
    z_pcb = z_deck_top + 2.0
    parts: list[b3d.Shape] = []
    tie_y = cy - math.copysign(p.BUCK_TIE_Y_OFFSET, cy)  # toward the gap (Y = 0)

    with b3d.BuildPart() as bp_pad:
        with b3d.BuildSketch(b3d.Plane.XY.offset(z_deck_top)):
            with b3d.Locations((cx, cy)):
                b3d.Rectangle(sx, sy)
            for _dx in (-13.0, 13.0):
                with b3d.Locations((cx + _dx, tie_y)):
                    b3d.SlotOverall(
                        width=p.BUCK_SLOT_LEN, height=p.BUCK_SLOT_W, rotation=0.0, mode=b3d.Mode.SUBTRACT
                    )
        b3d.extrude(amount=2.0)
    parts.append(_color_part(bp_pad.part, f"{label}_vhb_pad", (0.85, 0.85, 0.80)))

    pcb = b3d.Pos(cx, cy, z_pcb + 0.8) * b3d.Box(sx, sy, 1.6)
    parts.append(_color_part(pcb, f"{label}_pcb", (0.12, 0.45, 0.48)))

    coil = b3d.Pos(cx, cy, z_pcb + 1.6 + (sz - 4.0) / 2.0) * b3d.Box(12.0, 12.0, sz - 4.0)
    parts.append(_color_part(coil, f"{label}_inductor", (0.24, 0.24, 0.28)))

    cap_h = max(sz - 4.5, 6.0)
    cap1 = b3d.Pos(cx - sx * 0.28, cy, z_pcb + 1.6 + cap_h / 2.0) * b3d.Cylinder(radius=4.0, height=cap_h)
    cap2 = b3d.Pos(cx + sx * 0.28, cy, z_pcb + 1.6 + cap_h / 2.0) * b3d.Cylinder(radius=4.0, height=cap_h)
    parts.append(_color_part(cap1, f"{label}_cap_in", (0.12, 0.20, 0.35)))
    parts.append(_color_part(cap2, f"{label}_cap_out", (0.12, 0.20, 0.35)))

    return b3d.Compound(label=label, children=parts)


def make_jetson_nano_2gb(z_deck_top: float) -> b3d.Compound:
    """NVIDIA Jetson Nano 2GB (P3542 carrier + P3448 module + heatsink + ports) on 4 mm M2.5 standoffs."""
    x0 = p.JETSON_X_MIN                               # 18.0 mm
    z_pcb = z_deck_top + p.JETSON_STANDOFF_H          # 99.0 mm (95.0 deck top + 4.0 standoff)
    parts: list[b3d.Shape] = []

    for jx in p.JETSON_SLOT_XS:
        for sy in (-1.0, 1.0):
            st = b3d.Pos(jx, sy * p.JETSON_SLOT_Y_MID, z_deck_top + p.JETSON_STANDOFF_H / 2.0) * b3d.Cylinder(
                radius=2.5, height=p.JETSON_STANDOFF_H
            )
            parts.append(_color_part(st, "jetson_standoff", (0.82, 0.68, 0.26)))

    # 4x M2.5 hex nuts under the deck (blind round 4 minor): the studs pass
    # through the 3.0 mm deck floor; the nuts (5.0 mm A/F, 2.0 mm thick,
    # Z 90..92) sit 0.5 mm above the LM18200 heatsink tops (89.5) at the
    # (80, +/-43) positions - static fastener vs static heatsink, guarded
    # as Jetson_nut_to_LMD_heatsink_Z in build_all.py. Bore is modelled
    # (dia 2.7, M25_HOLE_D) like the NO.1 anchor nuts in exo_chassis.py.
    for jx in p.JETSON_SLOT_XS:
        for sy in (-1.0, 1.0):
            with b3d.BuildPart() as bp_nut:
                # Nut top at the deck-floor BOTTOM (z_deck_top - FLOOR_T =
                # 92.0), not the deck top: Z 90..92. (The first round-4
                # build put them at Z 93..95, inside the floor: 61.21 mm^3.)
                with b3d.BuildSketch(b3d.Plane.XY.offset(z_deck_top - p.EXO_FLOOR_T - p.JETSON_NUT_T)):
                    with b3d.Locations((jx, sy * p.JETSON_SLOT_Y_MID)):
                        b3d.RegularPolygon(radius=p.JETSON_NUT_AF / math.sqrt(3.0), side_count=6)
                        b3d.Circle(radius=p.M25_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
                b3d.extrude(amount=p.JETSON_NUT_T)
            parts.append(_color_part(bp_nut.part, "jetson_m25_nut", (0.82, 0.68, 0.26)))

    # 80 x 100 x 1.6 mm carrier board (X in [18, 98], Y in [-50, +50])
    carrier = b3d.Pos(x0 + 40.0, 0.0, z_pcb + 0.8) * b3d.Box(80.0, 100.0, 1.6)
    parts.append(_color_part(carrier, "jetson_p3542_pcb", (0.08, 0.38, 0.16)))

    # P3448 SO-DIMM module PCB + black finned heatsink (top at Z = 127.5 mm; 3.0 mm clear of crown at 130.5 mm)
    mod_pcb = b3d.Pos(x0 + 45.0, 0.0, z_pcb + 6.0) * b3d.Box(45.0, 69.6, 1.6)
    parts.append(_color_part(mod_pcb, "jetson_p3448_module", (0.10, 0.42, 0.18)))

    heatsink = b3d.Pos(x0 + 49.0, 0.0, z_pcb + 17.75) * b3d.Box(58.0, 40.0, 21.5)
    parts.append(_color_part(heatsink, "jetson_heatsink", (0.12, 0.12, 0.14)))

    # Rear -X I/O edge ports along X = x0..x0+21
    rj45 = b3d.Pos(x0 + 10.5, -14.0, z_pcb + 8.6) * b3d.Box(21.0, 16.0, 14.0)
    usb2_stack = b3d.Pos(x0 + 8.0, 8.0, z_pcb + 8.6) * b3d.Box(16.0, 14.0, 14.0)
    usb3 = b3d.Pos(x0 + 8.0, 26.0, z_pcb + 5.6) * b3d.Box(16.0, 13.5, 8.0)
    hdmi = b3d.Pos(x0 + 6.0, 40.0, z_pcb + 4.8) * b3d.Box(12.0, 15.0, 6.4)
    usbc = b3d.Pos(x0 + 4.5, -36.0, z_pcb + 3.4) * b3d.Box(9.0, 9.0, 3.6)
    for shape, lbl, rgb in (
        (rj45, "jetson_J3_ethernet", (0.76, 0.78, 0.82)),
        (usb2_stack, "jetson_J10_usb2", (0.74, 0.76, 0.80)),
        (usb3, "jetson_J9_usb3", (0.18, 0.42, 0.82)),
        (hdmi, "jetson_J4_hdmi", (0.72, 0.74, 0.78)),
        (usbc, "jetson_J2_usbc", (0.76, 0.78, 0.82)),
    ):
        parts.append(_color_part(shape, lbl, rgb))

    # J5 MIPI-CSI2 (+Y edge) & J6 40-pin GPIO (-Y edge)
    csi = b3d.Pos(x0 + 45.0, 46.5, z_pcb + 4.1) * b3d.Box(22.0, 5.0, 5.0)
    gpio = b3d.Pos(x0 + 39.0, -46.5, z_pcb + 5.8) * b3d.Box(51.0, 5.5, 8.4)
    parts.append(_color_part(csi, "jetson_J5_csi", (0.92, 0.92, 0.94)))
    parts.append(_color_part(gpio, "jetson_J6_gpio40", (0.14, 0.14, 0.16)))

    return b3d.Compound(label="Jetson_Nano_2GB_P3542", children=parts)


def _make_rplidar_hull(r_head: float, r_front: float, r_rear: float, r_tail: float) -> b3d.Face:
    """Build exact smooth 2D convex hull of the RPLIDAR A1M8-R5 teardrop footprint."""
    with b3d.BuildSketch() as sk:
        with b3d.Locations((p.LIDAR_CX, 0.0)):
            b3d.Circle(radius=r_head)
        with b3d.Locations(p.LIDAR_RISER_HOLES[0], p.LIDAR_RISER_HOLES[1]):
            b3d.Circle(radius=r_front)
        with b3d.Locations(p.LIDAR_RISER_HOLES[2], p.LIDAR_RISER_HOLES[3]):
            b3d.Circle(radius=r_rear)
        with b3d.Locations((p.LIDAR_MOTOR_CX, 0.0)):
            b3d.Circle(radius=r_tail)
        b3d.make_hull()
    return sk.sketch.face()


def make_rplidar_a1m8(z_mount: float) -> b3d.Compound:
    """Open-frame SLAMTEC RPLIDAR A1M8-R5 Dev Kit (96.74 x 70.28 x 55.0 mm per Figure 5-2 & user photos).

    Features 4x black hex M2.5 standoffs (25.0 mm, assumed male-female: M2.5x5
    stud below each leg, modelled here - blind round 5, minor m4), smooth teardrop
    fixed platform, full-width black RoboPeak underside PCB with downward 7-pin
    5267-7A header, brushed silver DC motor + black disc PCB, exposed drive pulley
    + black O-ring belt, and Ø70 mm spinning drum with dual optical windows.
    """
    z_plat_bot = z_mount + p.LIDAR_LEG_H            # 158.5 mm (133.5 + 25.0)
    z_plat_top = z_plat_bot + 5.5                   # 164.0 mm
    z_pcb_bot = z_mount + 5.5                       # 139.0 mm
    z_pcb_top = z_pcb_bot + 1.6                     # 140.6 mm
    z_turret_top = z_mount + 55.0                   # 188.5 mm (scan center = 182.5 mm = LIDAR_SCAN_Z)
    parts: list[b3d.Shape] = []

    # 1. 4x Black hex M2.5 standoff legs (Z = 133.5..158.5 mm) + assumed
    # male M2.5 studs (blind round 5, minor m4): dia 2.5 mm, 5.0 mm long
    # (p.LIDAR_LEG_STUD_L) below each leg, through the 3.0 mm crown floor
    # (dia-2.7 crown holes: 0.1 mm radial clearance, no overlap) + a 2.0 mm
    # nut under the crown. ASSUMED male-female legs - the factory legs'
    # thread ends are unconfirmed; if the real legs are female-female,
    # the studs do not exist and M2.5x8 screws go up from below the crown
    # instead (see docs/ASSEMBLY.md). Stud bottoms (Z = 128.5) sit 1.0 mm
    # above the Jetson heatsink top plane (127.5) and clear it in plan
    # (legs at (86, +/-28) / (16, +/-20), heatsink X 38..96, Y +/-20).
    for idx, (lx, ly) in enumerate(p.LIDAR_RISER_HOLES):
        with b3d.BuildPart() as bp_leg:
            with b3d.BuildSketch(b3d.Plane.XY.offset(z_mount)):
                with b3d.Locations((lx, ly)):
                    b3d.RegularPolygon(radius=2.9, side_count=6)
            b3d.extrude(amount=p.LIDAR_LEG_H)
            with b3d.BuildSketch(b3d.Plane.XY.offset(z_mount - p.LIDAR_LEG_STUD_L)):
                with b3d.Locations((lx, ly)):
                    b3d.Circle(radius=2.5 / 2.0)
            b3d.extrude(amount=p.LIDAR_LEG_STUD_L)
        parts.append(_color_part(bp_leg.part, f"rplidar_a1m8_r5_leg_{idx}", (0.14, 0.15, 0.17)))

    # 2. Exact smooth teardrop fixed platform (96.74 x 70.28 mm, Z = 158.5..164.0 mm) + 4x top screw heads
    plat_face = _make_rplidar_hull(35.14, 5.5, 4.5, 16.10)
    with b3d.BuildPart() as bp_plat:
        with b3d.BuildSketch(b3d.Plane.XY.offset(z_plat_bot)):
            b3d.add(plat_face)
        b3d.extrude(amount=5.5)
    parts.append(_color_part(bp_plat.part, "rplidar_a1m8_r5_teardrop", (0.17, 0.19, 0.22)))

    for idx, (lx, ly) in enumerate(p.LIDAR_RISER_HOLES):
        scr = b3d.Pos(lx, ly, z_plat_top + 0.3) * b3d.Cylinder(radius=2.0, height=0.6)
        parts.append(_color_part(scr, f"rplidar_a1m8_r5_screw_{idx}", (0.10, 0.11, 0.13)))

    # 3. Full-width black RoboPeak underside main PCB (Z = 139.0..140.6 mm) with motor cutout, 4x leg holes & downward 7-pin.
    # Leg holes: hex leg circumradius 2.9 mm, hole radius 3.2 mm (0.3 mm radial
    # clearance); rear hull circle radius 4.2 mm leaves 1.0 mm wall at the rear legs.
    pcb_face = _make_rplidar_hull(34.7, 5.2, 4.2, 15.8)
    with b3d.BuildPart() as bp_pcb:
        with b3d.BuildSketch(b3d.Plane.XY.offset(z_pcb_bot)):
            b3d.add(pcb_face)
            with b3d.Locations((p.LIDAR_MOTOR_CX, 0.0)):
                b3d.Circle(radius=17.5, mode=b3d.Mode.SUBTRACT)
            with b3d.Locations(*p.LIDAR_RISER_HOLES):
                b3d.Circle(radius=3.2, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=1.6)
    parts.append(_color_part(bp_pcb.part, "rplidar_a1m8_r5_bottom_pcb", (0.10, 0.11, 0.13)))

    hdr7 = b3d.Pos(p.LIDAR_7PIN_SLOT[0], p.LIDAR_7PIN_SLOT[1], z_pcb_bot - 3.25) * b3d.Box(20.0, 6.5, 6.5)
    label_qr = b3d.Pos(p.LIDAR_CX + 6.0, -5.0, z_pcb_bot - 0.1) * b3d.Box(24.0, 24.0, 0.2)
    p2_hdr = b3d.Pos(p.LIDAR_MOTOR_CX + 14.5, 0.0, z_pcb_bot - 1.25) * b3d.Box(3.5, 6.5, 2.5)
    p3_hdr = b3d.Pos(p.LIDAR_MOTOR_CX + 19.0, 0.0, z_pcb_bot - 1.25) * b3d.Box(3.5, 6.5, 2.5)
    parts.append(_color_part(hdr7, "rplidar_a1m8_r5_hdr7", (0.94, 0.94, 0.92)))
    parts.append(_color_part(label_qr, "rplidar_a1m8_r5_label", (0.95, 0.95, 0.96)))
    parts.append(_color_part(p2_hdr, "rplidar_a1m8_r5_p2", (0.94, 0.94, 0.92)))
    parts.append(_color_part(p3_hdr, "rplidar_a1m8_r5_p3", (0.94, 0.94, 0.92)))

    # 4. Silver brushed DC motor + black RoboPeak motor disc PCB + white bushing + lower optical hub
    motor = b3d.Pos(p.LIDAR_MOTOR_CX, 0.0, z_plat_bot - 9.5) * b3d.Cylinder(radius=16.0, height=19.0)
    motor_pcb = b3d.Pos(p.LIDAR_MOTOR_CX, 0.0, z_plat_bot - 19.8) * b3d.Cylinder(radius=16.0, height=1.6)
    motor_bushing = b3d.Pos(p.LIDAR_MOTOR_CX, 0.0, z_plat_bot - 21.0) * b3d.Cylinder(radius=4.0, height=0.8)
    lower_hub = b3d.Pos(p.LIDAR_CX, 0.0, z_pcb_top) * b3d.Cone(
        bottom_radius=20.0,
        top_radius=28.0,
        height=z_plat_bot - z_pcb_top,
        align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.MIN),
    )
    parts.append(_color_part(motor, "rplidar_a1m8_r5_motor", (0.76, 0.78, 0.82)))
    parts.append(_color_part(motor_pcb, "rplidar_a1m8_r5_motor_pcb", (0.10, 0.11, 0.13)))
    parts.append(_color_part(motor_bushing, "rplidar_a1m8_r5_motor_bushing", (0.90, 0.90, 0.88)))
    parts.append(_color_part(lower_hub, "rplidar_a1m8_r5_lower_hub", (0.15, 0.16, 0.18)))

    # 5. Exposed top drive pulley (with belt groove) & black O-ring drive belt
    pulley = b3d.Pos(p.LIDAR_MOTOR_CX, 0.0, z_plat_top + 2.5) * b3d.Cylinder(radius=8.0, height=5.0)
    pulley = pulley - (
        b3d.Pos(p.LIDAR_MOTOR_CX, 0.0, z_plat_top + 2.9)
        * (b3d.Cylinder(radius=8.2, height=2.2) - b3d.Cylinder(radius=6.2, height=2.2))
    )
    pulley = pulley - (b3d.Pos(p.LIDAR_MOTOR_CX, 0.0, z_plat_top + 4.35) * b3d.Cylinder(radius=3.0, height=1.5))
    parts.append(_color_part(pulley, "rplidar_a1m8_r5_pulley", (0.20, 0.22, 0.25)))

    with b3d.BuildSketch() as sk_belt_out:
        with b3d.Locations((p.LIDAR_CX, 0.0)):
            b3d.Circle(radius=34.0)
        with b3d.Locations((p.LIDAR_MOTOR_CX, 0.0)):
            b3d.Circle(radius=7.9)
        b3d.make_hull()
    with b3d.BuildSketch() as sk_belt_in:
        with b3d.Locations((p.LIDAR_CX, 0.0)):
            b3d.Circle(radius=32.3)
        with b3d.Locations((p.LIDAR_MOTOR_CX, 0.0)):
            b3d.Circle(radius=6.2)
        b3d.make_hull()
    with b3d.BuildPart() as bp_belt:
        with b3d.BuildSketch(b3d.Plane.XY.offset(z_plat_top + 2.0)):
            b3d.add(sk_belt_out.sketch.face())
            b3d.add(sk_belt_in.sketch.face(), mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=1.8)
    parts.append(_color_part(bp_belt.part, "rplidar_a1m8_r5_belt", (0.06, 0.07, 0.08)))

    # 6. Wide Ø70.0 mm spinning optical turret with lower belt skirt, 3x top screws, badge groove & dual windows
    skirt_h = 4.5
    drum_h = z_turret_top - (z_plat_top + skirt_h)
    z_win = z_mount + 49.0                          # 182.5 mm window center = LIDAR_SCAN_Z (133.5 + 49.0); window Z in [177.5, 187.5]
    turret = (
        b3d.Pos(p.LIDAR_CX, 0.0, z_plat_top)
        * b3d.Cylinder(radius=32.2, height=skirt_h, align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.MIN))
    ) + (
        b3d.Pos(p.LIDAR_CX, 0.0, z_plat_top + skirt_h)
        * b3d.Cylinder(radius=35.0, height=drum_h, align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.MIN))
    )
    # Inner optical cavity (top at 188.0 mm, leaving only 0.5 mm top shell - reference model only, not printed; do not thin further)
    turret = turret - (b3d.Pos(p.LIDAR_CX, 0.0, z_win) * b3d.Cylinder(radius=27.8, height=11.0))
    # 3x top countersunk screw pockets (30, 150, 270 deg) & center RPLIDAR badge groove
    for deg in (30.0, 150.0, 270.0):
        rad = math.radians(deg)
        sx = p.LIDAR_CX + 23.5 * math.cos(rad)
        sy = 23.5 * math.sin(rad)
        turret = turret - (b3d.Pos(sx, sy, z_turret_top - 1.25) * b3d.Cylinder(radius=3.0, height=2.5))
    turret = turret - (
        b3d.Pos(p.LIDAR_CX, 0.0, z_turret_top - 0.4)
        * (b3d.Cylinder(radius=14.4, height=0.8) - b3d.Cylinder(radius=13.6, height=0.8))
    )
    # Wide receiver optical window (-25 deg) & circular laser emitter bore (+35 deg)
    for az_deg, is_slot in ((-25.0, True), (35.0, False)):
        az = math.radians(az_deg)
        ca, sa = math.cos(az), math.sin(az)
        r_start = 37.0
        win_plane = b3d.Plane(
            origin=(p.LIDAR_CX + r_start * ca, r_start * sa, z_win),
            x_dir=(-sa, ca, 0.0),
            z_dir=(-ca, -sa, 0.0),
        )
        with b3d.BuildPart() as bp_win:
            with b3d.BuildSketch(win_plane):
                if is_slot:
                    b3d.SlotOverall(width=18.0, height=10.0, rotation=0.0)
                else:
                    b3d.Circle(radius=5.0)
            b3d.extrude(amount=11.0)
        turret = turret - bp_win.part

    optics = b3d.Pos(p.LIDAR_CX, 0.0, z_win) * b3d.Cylinder(radius=27.5, height=10.2)
    parts.append(_color_part(turret, "rplidar_a1m8_r5_turret", (0.14, 0.15, 0.18)))
    parts.append(_color_part(optics, "rplidar_a1m8_r5_optics", (0.04, 0.06, 0.11)))

    return b3d.Compound(label="SLAMTEC_RPLIDAR_A1M8_R5", children=parts)


def make_rpi_camera_v2(x_pcb_back: float, z_pcb_bot: float) -> b3d.Compound:
    """Raspberry Pi Camera Module V2 (IMX219): 25.0 x 23.86 x 1.2 mm facing +X on 3 mm M2 standoffs (M2 holes 3.68 mm above the PCB centre - real, see params.py PICAM_M2_*)."""
    parts: list[b3d.Shape] = []
    pcb_cx = x_pcb_back + p.PICAM_PCB_T / 2.0
    pcb_cz = z_pcb_bot + p.PICAM_PCB_H / 2.0
    standoff_len = x_pcb_back - (p.PICAM_MOUNT_X_WALL + 3.0)

    if standoff_len > 0.2:
        # M2 holes (blind round 3 minor): Y +/-PICAM_M2_Y, Z PICAM_M2_Z_LOW /
        # PICAM_M2_Z_HIGH above the PCB bottom - the 3.68 mm offset from the
        # PCB centre is real (holes are referenced to the top edge, see
        # params.py PICAM_M2_*).
        for sy in (-p.PICAM_M2_Y, p.PICAM_M2_Y):
            for dz in (p.PICAM_M2_Z_LOW, p.PICAM_M2_Z_HIGH):
                st = b3d.Pos(x_pcb_back - standoff_len / 2.0, sy, z_pcb_bot + dz) * b3d.Cylinder(
                    radius=1.8, height=standoff_len, rotation=(0, 90, 0)
                )
                parts.append(_color_part(st, "picam_m2_standoff", (0.85, 0.85, 0.88)))

    pcb = b3d.Pos(pcb_cx, 0.0, pcb_cz) * b3d.Box(p.PICAM_PCB_T, p.PICAM_PCB_W, p.PICAM_PCB_H)
    parts.append(_color_part(pcb, "picam_v2_pcb", (0.10, 0.56, 0.24)))

    lens_z = z_pcb_bot + 14.40
    sensor_box = b3d.Pos(pcb_cx + 2.6, 0.0, lens_z) * b3d.Box(4.0, 8.5, 8.5)
    lens_barrel = b3d.Pos(pcb_cx + 5.3, 0.0, lens_z) * b3d.Cylinder(radius=3.25, height=3.0, rotation=(0, 90, 0))
    parts.append(_color_part(sensor_box, "picam_v2_housing", (0.12, 0.12, 0.14)))
    parts.append(_color_part(lens_barrel, "picam_v2_lens", (0.22, 0.24, 0.28)))

    # Bottom white CSI connector + FFC ribbon to Jetson J5 (finding 11):
    # drop from the camera CSI connector, west over the camera-mount base
    # through its CSI arch (Z 98.5..98.9), down to Z 96.0..96.4, west under
    # the Jetson carrier (2.6 mm below its PCB bottom), north at X = 68.0,
    # up outboard of the carrier +Y edge, into J5 from its +Y face (ribbon
    # modelled to the connector face Y = 49.0). CAM_FFC_SLOT is no longer
    # on the FFC route - it is a spare deck pass-through.
    csi_conn = b3d.Pos(x_pcb_back - 1.2, 0.0, z_pcb_bot + 1.8) * b3d.Box(2.4, 21.0, 3.6)
    ffc_drop = b3d.Pos(x_pcb_back - 1.2, 0.0, (p.FFC_ARCH_Z_BOT + z_pcb_bot) / 2.0) * b3d.Box(
        0.4, 15.0, z_pcb_bot - p.FFC_ARCH_Z_BOT
    )
    _fw = 2.0 * p.FFC_RIBBON_HALF_W                       # 15.0 mm ribbon width
    _ft = p.FFC_RIBBON_T                                  # 0.4 mm ribbon thickness
    _nx0 = p.FFC_NORTH_X - p.FFC_RIBBON_HALF_W            # 60.5 mm
    _nx1 = p.FFC_NORTH_X + p.FFC_RIBBON_HALF_W            # 75.5 mm
    # A: over the camera-mount base, through its CSI arch (X 108..137.5)
    ffc_arch_run = b3d.Pos(
        (108.0 + x_pcb_back - 1.0) / 2.0, 0.0, (p.FFC_ARCH_Z_BOT + p.FFC_ARCH_Z_TOP) / 2.0
    ) * b3d.Box(x_pcb_back - 1.0 - 108.0, _fw, _ft)
    # B: west run under the Jetson carrier (X 74..108, Z 96.0..96.4)
    ffc_west_run = b3d.Pos(
        (74.0 + 108.0) / 2.0, 0.0, (p.FFC_RUN_Z_BOT + p.FFC_RUN_Z_TOP) / 2.0
    ) * b3d.Box(108.0 - 74.0, _fw, _ft)
    # B2: step down from the arch run to the west run (X 104..108)
    ffc_step = b3d.Pos(106.0, 0.0, (p.FFC_RUN_Z_BOT + p.FFC_ARCH_Z_TOP) / 2.0) * b3d.Box(
        4.0, _fw, p.FFC_ARCH_Z_TOP - p.FFC_RUN_Z_BOT
    )
    # C: north run under the carrier to its +Y edge (Y 0..53)
    ffc_north_run = b3d.Pos(
        p.FFC_NORTH_X, 26.5, (p.FFC_RUN_Z_BOT + p.FFC_RUN_Z_TOP) / 2.0
    ) * b3d.Box(_nx1 - _nx0, 53.0, _ft)
    # D: rise outboard of the carrier +Y edge (Y 50.5..54.0, Z 96.4..103.2)
    ffc_rise = b3d.Pos(
        p.FFC_NORTH_X, 52.25, (p.FFC_RUN_Z_TOP + p.FFC_J5_Z_TOP) / 2.0
    ) * b3d.Box(_nx1 - _nx0, 3.5, p.FFC_J5_Z_TOP - p.FFC_RUN_Z_TOP)
    # E: into J5 from its +Y face (Y 49.0..54.0, Z 102.8..103.2)
    ffc_j5_in = b3d.Pos(
        p.FFC_NORTH_X, 51.5, (p.FFC_J5_Z_BOT + p.FFC_J5_Z_TOP) / 2.0
    ) * b3d.Box(_nx1 - _nx0, 5.0, p.FFC_J5_Z_TOP - p.FFC_J5_Z_BOT)
    parts.append(_color_part(csi_conn, "picam_v2_csi_conn", (0.94, 0.94, 0.96)))
    parts.append(_color_part(ffc_drop, "picam_v2_ffc_drop", (0.90, 0.85, 0.72)))
    parts.append(_color_part(ffc_arch_run, "picam_v2_ffc_arch", (0.90, 0.85, 0.72)))
    parts.append(_color_part(ffc_west_run, "picam_v2_ffc_west", (0.90, 0.85, 0.72)))
    parts.append(_color_part(ffc_step, "picam_v2_ffc_step", (0.90, 0.85, 0.72)))
    parts.append(_color_part(ffc_north_run, "picam_v2_ffc_north", (0.90, 0.85, 0.72)))
    parts.append(_color_part(ffc_rise, "picam_v2_ffc_rise", (0.90, 0.85, 0.72)))
    parts.append(_color_part(ffc_j5_in, "picam_v2_ffc_j5", (0.90, 0.85, 0.72)))

    return b3d.Compound(label="RPi_Camera_V2_IMX219", children=parts)


def make_realsense_d435i(x_back: float, z_bottom: float) -> b3d.Compound:
    """Intel RealSense D435i (90 x 25 x 25 mm): forward lenses (+X), +Y USB-C port, bottom 1/4-20."""
    parts: list[b3d.Shape] = []
    z_mid = z_bottom + p.D435_HEIGHT_Z / 2.0

    yz_plane = b3d.Plane(origin=(x_back, 0.0, z_mid), x_dir=(0, 1, 0), z_dir=(1, 0, 0))
    with b3d.BuildPart() as bp_body:
        with b3d.BuildSketch(yz_plane):
            b3d.SlotOverall(width=p.D435_WIDTH_Y, height=p.D435_HEIGHT_Z, rotation=0.0)
        b3d.extrude(amount=p.D435_DEPTH_X)
    parts.append(_color_part(bp_body.part, "d435i_housing", (0.76, 0.78, 0.82)))

    glass = b3d.Pos(x_back + p.D435_DEPTH_X + 0.3, 0.0, z_mid) * b3d.Box(0.6, 78.0, 18.0)
    parts.append(_color_part(glass, "d435i_front_glass", (0.08, 0.09, 0.11)))

    for name, dy, rad in (("ir_left", 25.0, 3.0), ("ir_proj", 0.0, 2.5), ("rgb", -12.0, 2.5), ("ir_right", -25.0, 3.0)):
        lens = b3d.Pos(x_back + p.D435_DEPTH_X + 0.7, dy, z_mid) * b3d.Cylinder(
            radius=rad, height=0.8, rotation=(0, 90, 0)
        )
        parts.append(_color_part(lens, f"d435i_{name}", (0.16, 0.28, 0.48)))

    usbc_plug = b3d.Pos(x_back + p.D435_DEPTH_X / 2.0, p.D435_WIDTH_Y / 2.0 + 7.5, z_mid) * b3d.Box(
        11.0, 15.0, 11.0
    )
    parts.append(_color_part(usbc_plug, "d435i_usbc_plug_keepout", (0.28, 0.30, 0.34), alpha=0.82))

    return b3d.Compound(label="Intel_RealSense_D435i", children=parts)


def make_wifi_archer_t2u_plus(z_deck_top: float) -> b3d.Compound:
    """TP-Link Archer T2U Plus AC600 (57.8 x 18.0 x 173.4 mm) plugged directly into Jetson J10 upper USB 2.0.

    Pointing rearward (-X) from J10 (Z_port = 111.0 mm) with its 5 dBi whip tilted 90 deg vertically (+Z):
    hinge sits at X = -22.5 mm (12.5 mm behind exo_lidar_crown X_min -10.0 mm, 10.0 mm inside
    -32.5 mm rear tires; dongle body rear at -17.0 mm is 7.0 mm behind the crown).
    Rear LiDAR shadow ~6.4 deg: ant_dist = hypot(58.0 - (-22.5), 0 - 8.0) = 80.9 mm,
    antenna radius at scan plane ~4.5 mm, 2*asin(4.5/80.9) = 6.4 deg.
    """
    parts: list[b3d.Shape] = []
    z_port = z_deck_top + p.JETSON_STANDOFF_H + p.T2U_PORT_Z_OFFSET   # 111.0 mm
    x_front = p.JETSON_X_MIN - p.T2U_PORT_GAP_X                       # 17.8 mm (0.2 mm off J10)
    x_body_rear = x_front - p.T2U_BODY_LEN_X                          # -17.0 mm

    # 1. Faceted black dongle housing extruded +X from x_body_rear to x_front
    yz_plane = b3d.Plane(origin=(x_body_rear, p.T2U_PORT_Y, z_port), x_dir=(0, 1, 0), z_dir=(1, 0, 0))
    hw = p.T2U_BODY_WID_Y / 2.0
    ht = p.T2U_BODY_THICK_Z / 2.0
    bev = 2.5
    with b3d.BuildPart() as bp_body:
        with b3d.BuildSketch(yz_plane):
            b3d.Polygon(
                [
                    (-hw, -(ht - bev)),
                    (-(hw - bev), -ht),
                    (hw - bev, -ht),
                    (hw, -(ht - bev)),
                    (hw, ht - bev),
                    (hw - bev, ht),
                    (-(hw - bev), ht),
                    (-hw, ht - bev),
                ],
                align=None,
            )
        b3d.extrude(amount=p.T2U_BODY_LEN_X)
    parts.append(_color_part(bp_body.part, "t2u_plus_body", (0.12, 0.13, 0.15)))

    # 2. 180-deg swivel collar + 90-deg hinge knuckle
    collar = b3d.Pos(x_body_rear - 1.25, p.T2U_PORT_Y, z_port) * b3d.Cylinder(
        radius=4.8, height=2.5, rotation=(0, 90, 0)
    )
    hinge = b3d.Pos(p.T2U_HINGE_CX, p.T2U_PORT_Y, z_port) * b3d.Sphere(radius=p.T2U_ANT_BASE_D / 2.0)
    parts.append(_color_part(collar, "t2u_plus_swivel_collar", (0.16, 0.17, 0.20)))
    parts.append(_color_part(hinge, "t2u_plus_hinge", (0.15, 0.16, 0.19)))

    # 3. Tapered vertical 5 dBi antenna whip + rounded cap (top at Z = 278.4 mm)
    z_tip = (z_port - ht) + p.T2U_ANT_TOTAL_H
    r_base = p.T2U_ANT_BASE_D / 2.0
    r_tip = p.T2U_ANT_TIP_D / 2.0
    h_cone = (z_tip - r_tip) - z_port
    cone = b3d.Pos(p.T2U_HINGE_CX, p.T2U_PORT_Y, z_port) * b3d.Cone(
        bottom_radius=r_base,
        top_radius=r_tip,
        height=h_cone,
        align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.MIN),
    )
    cap = b3d.Pos(p.T2U_HINGE_CX, p.T2U_PORT_Y, z_tip - r_tip) * b3d.Sphere(radius=r_tip)
    parts.append(_color_part(cone, "t2u_plus_antenna_5dbi", (0.10, 0.11, 0.13)))
    parts.append(_color_part(cap, "t2u_plus_antenna_tip", (0.10, 0.11, 0.13)))

    return b3d.Compound(label="TPLink_Archer_T2U_Plus", children=parts)


def make_slamtec_usb_adapter(z_crown_top: float) -> b3d.Compound:
    """Slamtec STC-A0317-R01 (CP2102 RPLIDAR A1M8 USB-UART bridge): 38.0 x 20.0 x 1.6 mm PCB on 1.5 mm rails.
    NOTE: 38.0 mm length caliper-measured by Liam 2026-11-30; 40.0 mm tray gives 1.0 mm clearance per end.

    7-pin 1.25 mm Molex PicoBlade socket faces +X toward RPLIDAR; Micro-USB faces -X toward Jetson J10
    LOWER via the right-angle adapter + cable envelope (make_stc_usb_adapter_cable, blind round 2 finding 4).
    """
    cx, cy = p.STC_ADAPTER_CX, p.STC_ADAPTER_CY
    z_pcb = z_crown_top + p.STC_ADAPTER_STANDOFF_H       # 135.0 mm
    z_pcb_top = z_pcb + p.STC_ADAPTER_PCB_T              # 136.6 mm
    parts: list[b3d.Shape] = []

    with b3d.BuildPart() as bp_pcb:
        with b3d.BuildSketch(b3d.Plane.XY.offset(z_pcb)):
            with b3d.Locations((cx, cy)):
                b3d.RectangleRounded(p.STC_ADAPTER_LEN_X, p.STC_ADAPTER_WID_Y, 1.5)
            with b3d.Locations(
                (cx - 12.7, cy - 7.0),
                (cx - 12.7, cy + 7.0),
                (cx + 6.8, cy - 7.0),
                (cx + 6.8, cy + 7.0),
            ):
                b3d.Circle(radius=0.9, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=p.STC_ADAPTER_PCB_T)
    parts.append(_color_part(bp_pcb.part, "stc_a0317_pcb", (0.09, 0.56, 0.25)))

    cp2102 = b3d.Pos(cx + 2.5, cy, z_pcb_top + 0.45) * b3d.Box(5.0, 5.0, 0.9)
    jst7 = b3d.Pos(cx + 15.8, cy, z_pcb_top + 2.1) * b3d.Box(4.5, 11.75, 4.2)
    microusb = b3d.Pos(cx - 15.8, cy, z_pcb_top + 1.4) * b3d.Box(5.5, 7.5, 2.8)
    led1 = b3d.Pos(cx + 4.0, cy + 6.5, z_pcb_top + 0.4) * b3d.Box(2.0, 1.2, 0.8)
    parts.append(_color_part(cp2102, "stc_a0317_cp2102", (0.14, 0.14, 0.16)))
    parts.append(_color_part(jst7, "stc_a0317_jst7", (0.93, 0.92, 0.88)))
    parts.append(_color_part(microusb, "stc_a0317_microusb", (0.80, 0.82, 0.85)))
    parts.append(_color_part(led1, "stc_a0317_led", (0.95, 0.65, 0.10)))

    return b3d.Compound(label="Slamtec_STC_A0317_R01", children=parts)


def make_lidar_harness() -> b3d.Compound:
    """7-pin LiDAR harness cable keepout (finding 12, route in params.py).

    Plug mates to the downward 5267-7A header from BELOW with the LiDAR off
    the crown; the cable then runs under the crown (Z 127.5..130.0) west at
    Y = 26.5, south at X = 6.0, up through the rear crown slot (6.0, 0.0),
    east on the crown top (Z 134.0..136.5) to X = 38.0, north to Y = 39.2,
    then west into the STC JST +X face (ribbon modelled to the JST face
    X = 31.05). The cable does NOT return through the 7-pin slot (the header
    takes 20 of its 28 mm). 4.0 mm wide x 2.5 mm thick keepout throughout.
    """
    hw = p.HARNESS_HALF_W
    zt_under = (p.HARNESS_Z_UNDER_BOT + p.HARNESS_Z_UNDER_TOP) / 2.0
    ht_under = p.HARNESS_Z_UNDER_TOP - p.HARNESS_Z_UNDER_BOT
    zt_top = (p.HARNESS_Z_TOP_BOT + p.HARNESS_Z_TOP_TOP) / 2.0
    ht_top = p.HARNESS_Z_TOP_TOP - p.HARNESS_Z_TOP_BOT
    parts: list[b3d.Shape] = []
    # Plug housing mating the header from below (Z 125.5..132.5)
    plug = b3d.Pos(p.LIDAR_7PIN_SLOT[0], p.LIDAR_7PIN_SLOT[1],
                   (p.LIDAR_PLUG_Z_BOT + 132.5) / 2.0) * b3d.Box(
        p.LIDAR_PLUG_SIZE[0], p.LIDAR_PLUG_SIZE[1], 132.5 - p.LIDAR_PLUG_Z_BOT
    )
    parts.append(_color_part(plug, "lidar_harness_plug_7pin", (0.94, 0.94, 0.92)))
    # Under-crown west run (X 6.0..51.5, Y 24.5..28.5)
    west = b3d.Pos((6.0 + p.LIDAR_7PIN_SLOT[0]) / 2.0, p.HARNESS_WEST_Y, zt_under) * b3d.Box(
        p.LIDAR_7PIN_SLOT[0] - 6.0, 2.0 * hw, ht_under
    )
    parts.append(_color_part(west, "lidar_harness_west", (0.20, 0.20, 0.22)))
    # Under-crown south run (X 4.0..8.0, Y 0..26.5)
    south = b3d.Pos(6.0, p.HARNESS_WEST_Y / 2.0, zt_under) * b3d.Box(
        2.0 * hw, p.HARNESS_WEST_Y, ht_under
    )
    parts.append(_color_part(south, "lidar_harness_south", (0.20, 0.20, 0.22)))
    # Rise through the rear crown slot (X 4.0..8.0, Y -2.0..2.0, Z 127.5..136.5)
    rise = b3d.Pos(6.0, 0.0, (p.HARNESS_Z_UNDER_BOT + p.HARNESS_Z_TOP_TOP) / 2.0) * b3d.Box(
        2.0 * hw, 2.0 * hw, p.HARNESS_Z_TOP_TOP - p.HARNESS_Z_UNDER_BOT
    )
    parts.append(_color_part(rise, "lidar_harness_rise", (0.20, 0.20, 0.22)))
    # On-crown east run (X 6.0..38.0, Y -2.0..2.0, Z 134.0..136.5)
    east = b3d.Pos((6.0 + p.HARNESS_NORTH_X) / 2.0, 0.0, zt_top) * b3d.Box(
        p.HARNESS_NORTH_X - 6.0, 2.0 * hw, ht_top
    )
    parts.append(_color_part(east, "lidar_harness_east", (0.20, 0.20, 0.22)))
    # On-crown north run (X 36.0..40.0, Y 0..39.2, Z 134.0..136.5)
    north = b3d.Pos(p.HARNESS_NORTH_X, p.HARNESS_JST_Y / 2.0, zt_top) * b3d.Box(
        2.0 * hw, p.HARNESS_JST_Y, ht_top
    )
    parts.append(_color_part(north, "lidar_harness_north", (0.20, 0.20, 0.22)))
    # Rise + stub into the STC JST +X face (Y 39.2; JST face X = 31.05)
    jst_rise = b3d.Pos(34.45, p.HARNESS_JST_Y, (p.HARNESS_Z_TOP_BOT + 139.5) / 2.0) * b3d.Box(
        3.1, 2.0 * hw, 139.5 - p.HARNESS_Z_TOP_BOT
    )
    parts.append(_color_part(jst_rise, "lidar_harness_jst_rise", (0.20, 0.20, 0.22)))
    jst_stub = b3d.Pos((31.05 + 32.9) / 2.0, p.HARNESS_JST_Y, (138.7 + 139.5) / 2.0) * b3d.Box(
        32.9 - 31.05, 2.0 * hw, 139.5 - 138.7
    )
    parts.append(_color_part(jst_stub, "lidar_harness_jst_stub", (0.20, 0.20, 0.22)))
    return b3d.Compound(label="RPLIDAR_7pin_harness", children=parts)


def _box(x0: float, x1: float, y0: float, y1: float, z0: float, z1: float, label: str, rgb: tuple[float, float, float]) -> b3d.Shape:
    """Axis-aligned keepout box from corner ranges (cable-envelope helper)."""
    return _color_part(
        b3d.Pos((x0 + x1) / 2.0, (y0 + y1) / 2.0, (z0 + z1) / 2.0) * b3d.Box(x1 - x0, y1 - y0, z1 - z0),
        label,
        rgb,
    )


def make_stc_usb_adapter_cable() -> b3d.Compound:
    """Right-angle USB-A adapter in Jetson J10 LOWER + STC Micro-USB cable envelope (blind round 2, finding 4).

    A straight USB-A plug in J10 lower collides ~0.6 mm with the T2U body
    above it, so the STC lead uses a right-angle adapter: cable exits
    rearward (-X) at Z ~100, runs west under the T2U (Z 98..102, 3.0 mm
    below the dongle body, 3.0 mm above the deck), then rises through the
    deck rear slot (7.5, -8.5) and the crown cable slot (6.0, 0.0) to the
    crown top (Z 134). The final crown-top leg to the STC Micro-USB is
    modelled (blind round 4, Major 6 - was "dressed by hand and NOT
    modelled"): west under the LiDAR motor-disc PCB, north west of the
    7-pin harness rise, east jog south of the STC tray wall, up through
    the tray south-wall zip-tie gap to Z 141..143.5, west over the STC PCB
    and down west of the PCB into the Micro-USB face (see params.py
    STC_USB_CROWN_*).
    """
    ax0, ax1, ay0, ay1, az0, az1 = p.STC_USB_ADAPTER
    rx0, rx1, ry0, ry1, rz0, rz1 = p.STC_USB_RUN
    sx0, sx1, sy0, sy1, sz0, sz1 = p.STC_USB_RISER
    parts: list[b3d.Shape] = [
        _box(ax0, ax1, ay0, ay1, az0, az1, "stc_usb_right_angle_adapter", (0.55, 0.58, 0.62)),
        _box(rx0, rx1, ry0, ry1, rz0, rz1, "stc_usb_cable_under_t2u", (0.20, 0.20, 0.22)),
        _box(sx0, sx1, sy0, sy1, sz0, sz1, "stc_usb_cable_riser", (0.20, 0.20, 0.22)),
    ]
    # Crown-top final leg (blind round 4, Major 6): riser top Z 134 to the
    # STC Micro-USB face at X -5.55. Segments face-touch / overlap at the
    # joints (the build's intra-compound convention - same as the adapter
    # and cable run above, which overlap); the plug stub ends exactly at
    # the Micro-USB face.
    for name, t in (
        ("stc_usb_crown_west", p.STC_USB_CROWN_WEST),
        ("stc_usb_crown_north", p.STC_USB_CROWN_NORTH),
        ("stc_usb_crown_jog", p.STC_USB_CROWN_JOG),
        ("stc_usb_crown_rise", p.STC_USB_CROWN_RISE),
        ("stc_usb_crown_high_north", p.STC_USB_CROWN_HIGH_NORTH),
        ("stc_usb_crown_high_west", p.STC_USB_CROWN_HIGH_WEST),
        ("stc_usb_crown_drop", p.STC_USB_CROWN_DROP),
        ("stc_usb_crown_plug", p.STC_USB_CROWN_PLUG),
    ):
        parts.append(_box(*t, name, (0.20, 0.20, 0.22)))
    return b3d.Compound(label="STC_USB_adapter_cable", children=parts)


def make_trunk_cables() -> b3d.Compound:
    """Inter-level trunk-cable keepout envelopes (blind round 4, Major 10).

    Buck #1 -> Jetson J2 USB-C power in; Buck #2 -> MG996R servo; Pico
    Micro-USB -> Jetson J9 USB 3.0; MPU6050 I2C (SDA/SCL + VCC/GND) ->
    Pico GP16/GP17. All four were unrouted before this round. Segments
    face-touch at the joints (the build's zero-overlap convention) and
    end exactly at their connector faces; the last 50 mm of the servo
    lead and the last 25 mm of the I2C lead are dressed by hand down the
    servo west face / onto the Pico header (see params.py TRUNK_* /
    J2_CABLE_* / SERVO_CABLE_* / PICO_USB_* / IMU_I2C_*).
    """
    parts: list[b3d.Shape] = []
    for name, t in (
        ("trunk_j2_below", p.J2_CABLE_BELOW),
        ("trunk_j2_rise", p.J2_CABLE_RISE),
        ("trunk_j2_north_jog", p.J2_CABLE_NORTH_JOG),
        ("trunk_j2_jog", p.J2_CABLE_JOG),
        ("trunk_j2_south", p.J2_CABLE_SOUTH),
        ("trunk_j2_east", p.J2_CABLE_EAST),
        ("trunk_j2_up", p.J2_CABLE_UP),
        ("trunk_j2_plug", p.J2_CABLE_PLUG),
        ("trunk_servo_east", p.SERVO_CABLE_EAST),
        ("trunk_servo_jog", p.SERVO_CABLE_JOG),
        ("trunk_servo_east2", p.SERVO_CABLE_EAST2),
        ("trunk_servo_drop", p.SERVO_CABLE_DROP),
        ("trunk_servo_under", p.SERVO_CABLE_UNDER),
        ("trunk_servo_to_servo", p.SERVO_CABLE_TO_SERVO),
        ("trunk_pico_usb_plug", p.PICO_USB_PLUG),
        ("trunk_pico_usb_east", p.PICO_USB_EAST),
        ("trunk_pico_usb_south", p.PICO_USB_SOUTH),
        ("trunk_pico_usb_jog", p.PICO_USB_JOG),
        ("trunk_pico_usb_rise", p.PICO_USB_RISE),
        ("trunk_pico_usb_deck_north", p.PICO_USB_DECK_NORTH),
        ("trunk_pico_usb_deck_east", p.PICO_USB_DECK_EAST),
        ("trunk_pico_usb_up", p.PICO_USB_UP),
        ("trunk_pico_usb_j9_plug", p.PICO_USB_J9_PLUG),
        ("trunk_imu_i2c_rise", p.IMU_I2C_RISE),
        ("trunk_imu_i2c_west", p.IMU_I2C_WEST),
        ("trunk_imu_i2c_north", p.IMU_I2C_NORTH),
        ("trunk_imu_i2c_drop", p.IMU_I2C_DROP),
    ):
        parts.append(_box(*t, name, (0.20, 0.20, 0.22)))
    return b3d.Compound(label="trunk_cables", children=parts)


def make_motor_wire_routing() -> b3d.Compound:
    """Motor power-wire envelope, LMD OUT1/OUT2 -> RS365 motors (blind round 2, finding 5).

    Assigned to the front tub slot (95.5, 0.0): on the tub top from each
    LMD OUT terminal (85.5, +/-40.5) east to X 99..103 and inboard to the
    slot, down through it, then west under the tub on the centreline
    (Y +/-3, Z 44..47 - 1.5 mm above the servo top, 3.0 mm above the
    battery top) to X = 11, fanning out to the motor end-cap terminals
    (stops 1.1 mm short of the Hall PCB faces, 3.75 mm below the encoder
    JST plugs). 4 wires total, 2 per side. See params.py MOTOR_WIRE_*.
    """
    parts: list[b3d.Shape] = []
    for sy in (1.0, -1.0):
        side = "left" if sy > 0 else "right"

        def _my(y0: float, y1: float) -> tuple[float, float]:
            return (min(sy * y0, sy * y1), max(sy * y0, sy * y1))

        ax0, ax1, ay0, ay1 = p.MOTOR_WIRE_TOP_A
        my0, my1 = _my(ay0, ay1)
        parts.append(_box(ax0, ax1, my0, my1, p.MOTOR_WIRE_Z_TOP_BOT, p.MOTOR_WIRE_Z_TOP_TOP,
                          f"motor_wire_top_a_{side}", (0.85, 0.55, 0.10)))
        bx0, bx1, by0, by1 = p.MOTOR_WIRE_TOP_B
        my0, my1 = _my(by0, by1)
        parts.append(_box(bx0, bx1, my0, my1, p.MOTOR_WIRE_Z_TOP_BOT, p.MOTOR_WIRE_Z_TOP_TOP,
                          f"motor_wire_top_b_{side}", (0.85, 0.55, 0.10)))
        cx0, cx1, cy0, cy1 = p.MOTOR_WIRE_TOP_C
        my0, my1 = _my(cy0, cy1)
        parts.append(_box(cx0, cx1, my0, my1, p.MOTOR_WIRE_Z_TOP_BOT, p.MOTOR_WIRE_Z_TOP_TOP,
                          f"motor_wire_top_c_{side}", (0.85, 0.55, 0.10)))
        dx0, dx1, dy0, dy1 = p.MOTOR_WIRE_DROP
        my0, my1 = _my(dy0, dy1)
        parts.append(_box(dx0, dx1, my0, my1, p.MOTOR_WIRE_Z_BOT, p.MOTOR_WIRE_Z_TOP_TOP,
                          f"motor_wire_drop_{side}", (0.85, 0.55, 0.10)))
        jx0, jx1, jy0, jy1 = p.MOTOR_WIRE_JOG
        my0, my1 = _my(jy0, jy1)
        parts.append(_box(jx0, jx1, my0, my1, p.MOTOR_WIRE_Z_BOT, p.MOTOR_WIRE_Z_TOP,
                          f"motor_wire_jog_{side}", (0.85, 0.55, 0.10)))
        fx0, fx1, fy0, fy1 = p.MOTOR_WIRE_FANOUT
        my0, my1 = _my(fy0, fy1)
        parts.append(_box(fx0, fx1, my0, my1, p.MOTOR_WIRE_Z_BOT, p.MOTOR_WIRE_Z_TOP,
                          f"motor_wire_fanout_{side}", (0.85, 0.55, 0.10)))
    cx0, cx1, cy0, cy1 = p.MOTOR_WIRE_CENTER
    parts.append(_box(cx0, cx1, cy0, cy1, p.MOTOR_WIRE_Z_BOT, p.MOTOR_WIRE_Z_TOP,
                      "motor_wire_centreline", (0.85, 0.55, 0.10)))
    return b3d.Compound(label="Motor_wire_routing", children=parts)


def make_power_distribution_12v() -> b3d.Compound:
    """12 V power-distribution keepout envelopes (blind round 5, Major M5).

    Battery -> XT30 -> fuse -> switch -> both QSK3786 VCC terminals +
    both buck inputs. See params.py PWR_* for the route, the per-run
    gauges and why this is the only real path (bucks/IMU spine and the
    servo body block the direct crossings). Segments face-touch at the
    joints (the build's zero-overlap convention, same as the trunk
    cables) and end exactly at their connector faces; each envelope
    carries the + lead and its GND return as a pair.
    """
    parts: list[b3d.Shape] = []
    for name, t in (
        ("pwr_batt_to_xt30", p.PWR_BATT_XT30),
        ("pwr_xt30_fuse_rise", p.PWR_XT30_FUSE_RISE),
        ("pwr_xt30_fuse_west", p.PWR_XT30_FUSE_WEST),
        ("pwr_fuse_to_switch", p.PWR_FUSE_SWITCH),
        ("pwr_switch_riser", p.PWR_SWITCH_RISER),
        ("pwr_switch_east_under_dc5521", p.PWR_SWITCH_EAST),
        ("pwr_switch_rise_east", p.PWR_SWITCH_RISE),
        ("pwr_under_tub_north", p.PWR_UNDER_NORTH),
        ("pwr_under_tub_east_jog", p.PWR_UNDER_EAST_JOG),
        ("pwr_front_slot_rise", p.PWR_FRONT_SLOT_RISE),
        ("pwr_tub_top_east_jog", p.PWR_DECK_EAST_JOG),
        ("pwr_spine", p.PWR_SPINE),
        ("pwr_left_vcc", p.PWR_LEFT_VCC),
        ("pwr_right_vcc", p.PWR_RIGHT_VCC),
        ("pwr_buck1_in", p.PWR_BUCK1_IN),
        ("pwr_buck2_riser", p.PWR_BUCK2_RISER),
        ("pwr_buck2_over", p.PWR_BUCK2_OVER),
        ("pwr_buck2_drop", p.PWR_BUCK2_DROP),
    ):
        parts.append(_box(*t, name, (0.85, 0.10, 0.10)))
    return b3d.Compound(label="Power_distribution_12V", children=parts)


def make_j6_uart_cable() -> b3d.Compound:
    """J6 UART fallback cable keepout (blind round 5, minor m8).

    Jetson J6 pins 8 TX / 10 RX / 6 GND (/dev/ttyTHS1) to Pico UART0
    GP0/GP1. See params.py UART_* for the route and the pin-1-end
    assumption (verify on the carrier silkscreen before crimping).
    Segments face-touch at the joints and end exactly at their
    connector faces (J6 header top, Pico west-header top).
    """
    parts: list[b3d.Shape] = []
    for name, t in (
        ("uart_j6_plug", p.UART_J6_PLUG),
        ("uart_j6_south_jog", p.UART_J6_SOUTH_JOG),
        ("uart_j6_drop", p.UART_J6_DROP),
        ("uart_deck_west", p.UART_DECK_WEST),
        ("uart_deck_north_jog", p.UART_DECK_NORTH_JOG),
        ("uart_slot_drop", p.UART_SLOT_DROP),
        ("uart_tub_west", p.UART_TUB_WEST),
        ("uart_pico_north", p.UART_PICO_NORTH),
        ("uart_pico_top_jog", p.UART_PICO_TOP_JOG),
        ("uart_pico_drop", p.UART_PICO_DROP),
    ):
        parts.append(_box(*t, name, (0.20, 0.20, 0.22)))
    return b3d.Compound(label="J6_UART_fallback_cable", children=parts)


def make_dc5521_charge_jack(z_tub_bot: float) -> b3d.Compound:
    """Outward-facing female DC5521 charging barrel jack zip-tied under exo_lower_tub -Y wing."""
    z_ctr = z_tub_bot - p.DC5521_JACK_D / 2.0 - p.DC5521_DROP_BELOW_FLOOR  # 44.25 mm (top 49.5, 1.5 below the tub floor)
    cx = p.DC5521_JACK_CX                           # 83.0 mm
    y0 = p.DC5521_JACK_Y_OUTER                      # -74.0 mm
    parts: list[b3d.Shape] = []

    body = b3d.Pos(cx, y0 + 10.0, z_ctr) * b3d.Cylinder(
        radius=p.DC5521_JACK_D / 2.0, height=p.DC5521_JACK_LEN_Y - 10.0, rotation=(90, 0, 0)
    )  # body 20.0 mm + boot 10.0 mm = DC5521_JACK_LEN_Y 30.0 mm (Y in [-74.0, -44.0])
    boot = b3d.Pos(cx, y0 + 25.0, z_ctr) * b3d.Cylinder(
        radius=3.6, height=10.0, rotation=(90, 0, 0)
    )
    ring = b3d.Pos(cx, y0 - 0.3, z_ctr) * b3d.Cylinder(
        radius=3.2, height=0.6, rotation=(90, 0, 0)
    )
    parts.append(_color_part(body, "dc5521_body", (0.14, 0.15, 0.18)))
    parts.append(_color_part(boot, "dc5521_boot", (0.18, 0.19, 0.22)))
    parts.append(_color_part(ring, "dc5521_ring", (0.80, 0.82, 0.85)))

    return b3d.Compound(label="DC5521_Charge_Jack", children=parts)


def make_xt30() -> b3d.Compound:
    """Amass XT30 discharge connector, mated pair (REFERENCE model, not caliper-verified).

    Dimensions from Amass XT30U manual (Rotorama PDF): female 10.2 x 5.2 x 12.4 mm,
    male 10.2 x 5.2 x 13.7 mm, contact pitch 5.0 mm, 15 A cont. (18 AWG) /
    20 A cont. (16 AWG) / 30 A momentary. Modelled as a mated-pair envelope
    10.2 (X) x 20.0 (Y) x 5.2 (Z) mm at XT30_CENTER (73.5, -48.0), Z centre 31.0:
    X in [68.4, 78.6], Y in [-58.0, -38.0] (4.0 mm clear of the battery -Y face),
    Z in [28.4, 33.6] (under exo_lower_tub floor Z 51.0). Zip-tied through the
    XT30_ZIP_SLOTS in the tub floor. Battery leads are not modelled.
    """
    cx, cy = p.XT30_CENTER
    cz = p.XT30_Z_CENTER
    housing = b3d.Pos(cx, cy, cz) * b3d.Box(p.XT30_SIZE_X, p.XT30_SIZE_Y, p.XT30_SIZE_Z)
    parts: list[b3d.Shape] = [_color_part(housing, "xt30_mated_pair", (0.95, 0.80, 0.10))]
    # Mating seam + two contact positions (5.0 mm pitch) as surface detail only.
    seam = b3d.Pos(cx, cy, cz) * b3d.Box(p.XT30_SIZE_X + 0.2, 0.6, p.XT30_SIZE_Z + 0.2)
    parts.append(_color_part(seam, "xt30_mating_seam", (0.75, 0.60, 0.05)))
    return b3d.Compound(label="XT30_Discharge_Connector_REFERENCE", children=parts)


def make_fuse_holder_10a() -> b3d.Compound:
    """10 A inline automotive blade fuse (ATO) holder on the -Y wing (A-C1).

    REFERENCE envelope, not caliper-measured: typical inline ATO holder body
    ~25 x 16 x 14 mm (the ATO fuse itself is 19.1 x 5.1 x 18.5 mm). Long axis
    along Y, centre (46.0, -60.0), Z 35.9..49.9 (1.1 mm below the tub floor;
    was 36.9..50.9, 0.1 mm - lowered 1.0 mm 2026-11-30, finding 5),
    zip-tied through FUSE_ZIP_SLOTS in the wing. Cap faces down (-Z): open
    the holder from below without lifting the tub. Battery leads are not
    modelled; the holder sits on the battery + lead between the XT30 and the
    KCD11 switch.
    """
    cx, cy = p.FUSE_HOLDER_CENTER
    cz = p.FUSE_HOLDER_Z_CENTER
    sx, sy, sz = p.FUSE_HOLDER_SIZE
    parts: list[b3d.Shape] = []
    body = b3d.Pos(cx, cy, cz + 1.0) * b3d.Box(sx, sy, sz - 2.0)
    parts.append(_color_part(body, "fuse_holder_10a_body", (0.85, 0.15, 0.15)))
    cap = b3d.Pos(cx, cy, cz - sz / 2.0 + 1.0) * b3d.Box(sx, sy, 2.0)
    parts.append(_color_part(cap, "fuse_holder_10a_cap", (0.65, 0.10, 0.10)))
    return b3d.Compound(label="Fuse_Holder_10A_ATO_REFERENCE", children=parts)
