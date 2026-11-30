"""Calibrated color-coded build123d reference models for AMR electronics & sensors (units: mm)."""

from __future__ import annotations

import math

import build123d as b3d

from . import params as p
from .stock_chassis import _color_part


def make_lmd18200_driver(center_xy: tuple[float, float], z_deck_top: float, label: str) -> b3d.Compound:
    """Calibrated green LM18200 / LMD18200 module from user's photo: 59.0 x 34.5 mm, 7-fin heatsink."""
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
    parts.append(_color_part(pcb, f"{label}_pcb", (0.09, 0.56, 0.24)))

    # Dual 4-pin 5.08 mm green screw terminals (left: motor/PWM; right: VCC/GND/control)
    for t_side, tx in (("term_left", cx - 23.0), ("term_right", cx + 23.0)):
        term = b3d.Pos(tx, cy, z_pcb_top + 5.25) * b3d.Box(8.5, 20.5, 10.5)
        parts.append(_color_part(term, f"{label}_{t_side}", (0.14, 0.62, 0.30)))
        for idx_s, sy_off in enumerate((-7.62, -2.54, 2.54, 7.62)):
            screw = b3d.Pos(tx, cy + sy_off, z_pcb_top + 10.65) * b3d.Cylinder(radius=1.8, height=0.4)
            parts.append(_color_part(screw, f"{label}_{t_side}_s{idx_s}", (0.84, 0.66, 0.22)))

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
    """Reference DC-DC 5V buck converter module on 2 mm spacer pad."""
    cx, cy = center_xy
    sx, sy, sz = size_xyz
    z_pcb = z_deck_top + 2.0
    parts: list[b3d.Shape] = []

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
    x0 = p.JETSON_X_MIN                               # 20.0 mm
    z_pcb = z_deck_top + p.JETSON_STANDOFF_H          # 91.0 mm
    parts: list[b3d.Shape] = []

    for jx in p.JETSON_SLOT_XS:
        for sy in (-1.0, 1.0):
            st = b3d.Pos(jx, sy * p.JETSON_SLOT_Y_MID, z_deck_top + p.JETSON_STANDOFF_H / 2.0) * b3d.Cylinder(
                radius=2.5, height=p.JETSON_STANDOFF_H
            )
            parts.append(_color_part(st, "jetson_standoff", (0.82, 0.68, 0.26)))

    # 80 x 100 x 1.6 mm carrier board (X in [20, 100], Y in [-50, +50])
    carrier = b3d.Pos(x0 + 40.0, 0.0, z_pcb + 0.8) * b3d.Box(80.0, 100.0, 1.6)
    parts.append(_color_part(carrier, "jetson_p3542_pcb", (0.08, 0.38, 0.16)))

    # P3448 SO-DIMM module PCB + black finned heatsink (top at Z = 119.5 mm)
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

    Features 4x black hex M2.5 standoffs (25.0 mm), smooth teardrop fixed platform, full-width black
    RoboPeak underside PCB with downward 7-pin 5267-7A header, brushed silver DC motor + black disc PCB,
    exposed drive pulley + black O-ring belt, and Ø70 mm spinning drum with dual optical windows.
    """
    z_plat_bot = z_mount + p.LIDAR_LEG_H            # 150.5 mm
    z_plat_top = z_plat_bot + 5.5                   # 156.0 mm
    z_pcb_bot = z_mount + 5.5                       # 131.0 mm
    z_pcb_top = z_pcb_bot + 1.6                     # 132.6 mm
    z_turret_top = z_mount + 55.0                   # 180.5 mm (scan center = 174.5 mm)
    parts: list[b3d.Shape] = []

    # 1. 4x Black hex M2.5 standoff legs (Z = 125.5..150.5 mm)
    for idx, (lx, ly) in enumerate(p.LIDAR_RISER_HOLES):
        with b3d.BuildPart() as bp_leg:
            with b3d.BuildSketch(b3d.Plane.XY.offset(z_mount)):
                with b3d.Locations((lx, ly)):
                    b3d.RegularPolygon(radius=2.9, side_count=6)
            b3d.extrude(amount=p.LIDAR_LEG_H)
        parts.append(_color_part(bp_leg.part, f"rplidar_a1m8_r5_leg_{idx}", (0.14, 0.15, 0.17)))

    # 2. Exact smooth teardrop fixed platform (96.74 x 70.28 mm, Z = 150.5..156.0 mm) + 4x top screw heads
    plat_face = _make_rplidar_hull(35.14, 5.5, 4.5, 16.10)
    with b3d.BuildPart() as bp_plat:
        with b3d.BuildSketch(b3d.Plane.XY.offset(z_plat_bot)):
            b3d.add(plat_face)
        b3d.extrude(amount=5.5)
    parts.append(_color_part(bp_plat.part, "rplidar_a1m8_r5_teardrop", (0.17, 0.19, 0.22)))

    for idx, (lx, ly) in enumerate(p.LIDAR_RISER_HOLES):
        scr = b3d.Pos(lx, ly, z_plat_top + 0.3) * b3d.Cylinder(radius=2.0, height=0.6)
        parts.append(_color_part(scr, f"rplidar_a1m8_r5_screw_{idx}", (0.10, 0.11, 0.13)))

    # 3. Full-width black RoboPeak underside main PCB (Z = 131.0..132.6 mm) with motor cutout & downward 7-pin
    pcb_face = _make_rplidar_hull(34.7, 5.2, 4.2, 15.8)
    with b3d.BuildPart() as bp_pcb:
        with b3d.BuildSketch(b3d.Plane.XY.offset(z_pcb_bot)):
            b3d.add(pcb_face)
            with b3d.Locations((p.LIDAR_MOTOR_CX, 0.0)):
                b3d.Circle(radius=17.5, mode=b3d.Mode.SUBTRACT)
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
    z_win = z_mount + 46.5                          # 172.0 mm window center (depth = 10.0 mm tall)
    turret = (
        b3d.Pos(p.LIDAR_CX, 0.0, z_plat_top)
        * b3d.Cylinder(radius=32.2, height=skirt_h, align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.MIN))
    ) + (
        b3d.Pos(p.LIDAR_CX, 0.0, z_plat_top + skirt_h)
        * b3d.Cylinder(radius=35.0, height=drum_h, align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.MIN))
    )
    # Inner optical cavity leaving top >= 177.5 mm solid for 2.5 mm top screw pockets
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
    """Raspberry Pi Camera Module V2 (IMX219): 25.0 x 23.86 x 1.2 mm facing +X on 3 mm M2 standoffs."""
    parts: list[b3d.Shape] = []
    pcb_cx = x_pcb_back + p.PICAM_PCB_T / 2.0
    pcb_cz = z_pcb_bot + p.PICAM_PCB_H / 2.0
    standoff_len = x_pcb_back - (p.PICAM_MOUNT_X_WALL + 3.0)

    if standoff_len > 0.2:
        for sy in (-10.5, 10.5):
            for dz in (9.362, 21.862):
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

    # Bottom white CSI connector + thin FFC ribbon loop routing cleanly through CAM_FFC_SLOT (X = 104.5)
    csi_conn = b3d.Pos(x_pcb_back - 1.2, 0.0, z_pcb_bot + 1.8) * b3d.Box(2.4, 21.0, 3.6)
    ffc_drop = b3d.Pos(x_pcb_back - 1.2, 0.0, z_pcb_bot - 1.0) * b3d.Box(0.4, 15.0, 2.0)
    ffc_ribbon = b3d.Pos((p.CAM_FFC_SLOT[0] + x_pcb_back) / 2.0, 0.0, z_pcb_bot - 2.2) * b3d.Box(
        x_pcb_back - p.CAM_FFC_SLOT[0] - 1.0, 15.0, 0.4
    )
    parts.append(_color_part(csi_conn, "picam_v2_csi_conn", (0.94, 0.94, 0.96)))
    parts.append(_color_part(ffc_drop, "picam_v2_ffc_drop", (0.90, 0.85, 0.72)))
    parts.append(_color_part(ffc_ribbon, "picam_v2_ffc", (0.90, 0.85, 0.72)))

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

    Pointing rearward (-X) from J10 (Z_port = 103.0 mm) with its 5 dBi whip tilted 90 deg vertically (+Z):
    hinge sits at X = -22.5 mm (7.5 mm behind exo_lidar_crown, 5.0 mm inside -32.5 mm rear tires).
    """
    parts: list[b3d.Shape] = []
    z_port = z_deck_top + p.JETSON_STANDOFF_H + p.T2U_PORT_Z_OFFSET   # 103.0 mm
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

    # 3. Tapered vertical 5 dBi antenna whip + rounded cap (top at Z = 270.4 mm)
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
    """Slamtec STC-A0317-R01 (CP2102 RPLIDAR A1M8 USB-UART bridge): 36.5 x 20.0 x 1.6 mm PCB on 1.5 mm rails.

    7-pin 1.25 mm Molex PicoBlade socket faces +X toward RPLIDAR; Micro-USB faces -X toward Jetson J10.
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


def make_dc5521_charge_jack(z_tub_bot: float) -> b3d.Compound:
    """Outward-facing female DC5521 charging barrel jack zip-tied under exo_lower_tub -Y wing."""
    z_ctr = z_tub_bot - p.DC5521_JACK_D / 2.0       # 45.75 mm (top flush at 51.0 mm)
    cx = p.DC5521_JACK_CX                           # 83.0 mm
    y0 = p.DC5521_JACK_Y_OUTER                      # -74.0 mm
    parts: list[b3d.Shape] = []

    body = b3d.Pos(cx, y0 + 10.0, z_ctr) * b3d.Cylinder(
        radius=p.DC5521_JACK_D / 2.0, height=20.0, rotation=(90, 0, 0)
    )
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
