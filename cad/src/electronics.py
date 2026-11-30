"""Calibrated color-coded build123d reference models for AMR electronics & sensors (units: mm)."""

from __future__ import annotations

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

    # Upright TI LMD18200T IC + black 7-fin extruded aluminum heatsink (top at z_pcb_top + 23.4 = 82.5 mm)
    ic_body = b3d.Pos(cx, cy + 2.0, z_pcb_top + 6.5) * b3d.Box(20.0, 5.0, 13.0)
    parts.append(_color_part(ic_body, f"{label}_lmd18200t", (0.12, 0.12, 0.14)))

    hs_base = b3d.Pos(cx, cy + 6.5, z_pcb_top + 11.7) * b3d.Box(35.0, 3.0, 23.4)
    hs_fins = [
        b3d.Pos(cx + fx, cy + 10.5, z_pcb_top + 11.7) * b3d.Box(1.8, 7.0, 23.4)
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


def make_rplidar_a1m8(z_mount: float) -> b3d.Compound:
    """SLAMTEC RPLIDAR A1M8-R5 Development Kit (96.74 x 70.28 x 55.0 mm teardrop + 4 factory 24.5 mm legs)."""
    z_plat_bot = z_mount + p.LIDAR_LEG_H            # 150.0 mm
    z_plat_top = z_plat_bot + 5.5                   # 155.5 mm
    parts: list[b3d.Shape] = []

    # 1. 4x Factory integral 24.5 mm standoff legs resting at z_mount = 125.5 mm
    for idx, (lx, ly) in enumerate(p.LIDAR_RISER_HOLES):
        leg = b3d.Pos(lx, ly, z_mount + p.LIDAR_LEG_H / 2.0) * b3d.Cylinder(
            radius=3.2, height=p.LIDAR_LEG_H
        )
        parts.append(_color_part(leg, f"rplidar_a1m8_r5_leg_{idx}", (0.14, 0.15, 0.18)))

    # 2. Teardrop fixed platform (Z = 150.0..155.5 mm)
    with b3d.BuildPart() as bp_plat:
        with b3d.BuildSketch():
            with b3d.Locations((p.LIDAR_CX, 0.0)):
                b3d.Circle(radius=35.14)
            with b3d.Locations((p.LIDAR_MOTOR_CX, 0.0)):
                b3d.Circle(radius=16.10)
            with b3d.Locations(*p.LIDAR_RISER_HOLES):
                b3d.Circle(radius=4.5)
            b3d.Polygon(
                [
                    (p.LIDAR_CX, -35.14),
                    (p.LIDAR_CX, 35.14),
                    (p.LIDAR_MOTOR_CX, 16.10),
                    (p.LIDAR_MOTOR_CX, -16.10),
                ],
                align=None,
            )
            for sy in (-1.0, 1.0):
                b3d.Polygon(
                    [
                        (p.LIDAR_CX, sy * 15.0),
                        (p.LIDAR_CX + 28.0, sy * 23.5),
                        (p.LIDAR_CX + 31.5, sy * 27.5),
                        (p.LIDAR_CX + 14.0, sy * 32.0),
                    ],
                    align=None,
                )
                b3d.Polygon(
                    [
                        (p.LIDAR_MOTOR_CX + 3.5, sy * 14.0),
                        (p.LIDAR_MOTOR_CX + 3.5, sy * 24.5),
                        (p.LIDAR_MOTOR_CX + 18.0, sy * 22.0),
                        (p.LIDAR_MOTOR_CX + 14.0, sy * 14.0),
                    ],
                    align=None,
                )
        b3d.extrude(amount=5.5)
    parts.append(_color_part(b3d.Pos(0.0, 0.0, z_plat_bot) * bp_plat.part, "rplidar_a1m8_r5_teardrop", (0.17, 0.19, 0.22)))

    # 3. Suspended drive motor (Z = 129.0..150.0, +3.5 mm above crown!) & exposed green underside PCB
    motor = b3d.Pos(p.LIDAR_MOTOR_CX, 0.0, z_mount + 14.0) * b3d.Cylinder(radius=16.0, height=21.0)
    motor_cap = b3d.Pos(p.LIDAR_MOTOR_CX, 0.0, z_mount + 3.5 + 0.5) * b3d.Cylinder(radius=13.0, height=1.0)
    pcb = b3d.Pos(p.LIDAR_CX - 8.0, 0.0, z_mount + 20.8) * b3d.Box(44.0, 36.0, 1.6)
    plug = b3d.Pos(p.LIDAR_CX - 22.0, 0.0, z_mount + 17.5) * b3d.Box(8.0, 12.0, 5.0)
    parts.append(_color_part(motor, "rplidar_a1m8_r5_motor", (0.24, 0.26, 0.30)))
    parts.append(_color_part(motor_cap, "rplidar_a1m8_r5_motor_cap", (0.86, 0.86, 0.88)))
    parts.append(_color_part(pcb, "rplidar_a1m8_r5_pcb", (0.09, 0.54, 0.24)))
    parts.append(_color_part(plug, "rplidar_a1m8_r5_gh125_plug", (0.92, 0.92, 0.94)))

    # 4. Top drive pulley, spinning optical turret & 360-deg red scan window (scan Z = 174.5, top Z = 180.5)
    pulley = b3d.Pos(p.LIDAR_MOTOR_CX, 0.0, z_plat_top + 2.0) * b3d.Cylinder(radius=7.5, height=4.0)
    turret = b3d.Pos(p.LIDAR_CX, 0.0, z_plat_top + 12.5) * b3d.Cylinder(radius=27.8, height=25.0)
    scan_ring = (
        b3d.Pos(p.LIDAR_CX, 0.0, z_mount + 49.0)
        * (b3d.Cylinder(radius=28.2, height=4.0) - b3d.Cylinder(radius=27.85, height=4.2))
    )
    parts.append(_color_part(pulley, "rplidar_a1m8_r5_pulley", (0.22, 0.24, 0.28)))
    parts.append(_color_part(turret, "rplidar_a1m8_r5_turret", (0.14, 0.15, 0.18)))
    parts.append(_color_part(scan_ring, "rplidar_a1m8_r5_scan_ring", (0.74, 0.14, 0.16)))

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
    """TP-Link Archer T2U Plus AC600 seated flush transversely in rear spoiler pocket of exo_upper_deck.

    Dongle body occupies Y in [+31.5, +77.5], X in [-29.8, -11.8], Z in [87.0, 99.0].
    The 155 mm 5 dBi paddle folds across -Y (Y in [-77.5, +77.5], Z in [100.0, 105.0]), staying
    13.5 mm inside the rear tires (+/-91 mm) and 47.5 mm below the Z = 152.5 mm LiDAR scan plane.
    """
    parts: list[b3d.Shape] = []
    cy_body = p.T2U_BODY_Y0 + p.T2U_BODY_LEN / 2.0      # +54.5 mm
    cz_body = z_deck_top + p.T2U_THICK_Z / 2.0          # 93.0 mm

    body = b3d.Pos(p.T2U_CX, cy_body, cz_body) * b3d.Box(p.T2U_WID_X, p.T2U_BODY_LEN, p.T2U_THICK_Z)
    parts.append(_color_part(body, "t2u_plus_body", (0.12, 0.13, 0.15)))

    plug = b3d.Pos(p.T2U_CX, p.T2U_BODY_Y0 - p.T2U_PLUG_LEN / 2.0, cz_body) * b3d.Box(
        12.0, p.T2U_PLUG_LEN, 4.5
    )
    boot = b3d.Pos(p.T2U_CX + 6.5, p.T2U_BODY_Y0 - p.T2U_PLUG_LEN - 6.0, cz_body) * b3d.Box(
        14.0, 12.0, 8.5
    )
    parts.append(_color_part(plug, "t2u_plus_usb_plug", (0.78, 0.80, 0.84)))
    parts.append(_color_part(boot, "t2u_plus_pigtail_boot", (0.20, 0.21, 0.24)))

    # Articulating hinge barrel at +Y end + 155 mm 5 dBi flat paddle spanning Y in [-77.5, +77.5]
    z_ant_ctr = z_deck_top + p.T2U_THICK_Z + 1.0 + p.T2U_ANT_THICK_Z / 2.0   # 102.5 mm
    hinge = b3d.Pos(p.T2U_CX, p.T2U_BODY_Y0 + p.T2U_BODY_LEN - 2.0, z_ant_ctr - 1.0) * b3d.Cylinder(
        radius=3.0, height=p.T2U_ANT_WID_X, rotation=(0, 90, 0)
    )
    paddle = b3d.Pos(p.T2U_CX, 0.0, z_ant_ctr) * b3d.Box(p.T2U_ANT_WID_X, p.T2U_ANT_LEN, p.T2U_ANT_THICK_Z)
    parts.append(_color_part(hinge, "t2u_plus_hinge", (0.16, 0.17, 0.20)))
    parts.append(_color_part(paddle, "t2u_plus_antenna_5dbi", (0.10, 0.11, 0.13)))

    return b3d.Compound(label="TPLink_Archer_T2U_Plus", children=parts)
