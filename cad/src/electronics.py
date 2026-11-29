"""Detailed color-coded build123d reference models for AMR electronics & sensors (units: mm)."""

from __future__ import annotations

import build123d as b3d

from . import params as p
from .stock_chassis import _color_part


def make_lmd18200_driver(center_xy: tuple[float, float], z_deck_top: float, label: str) -> b3d.Compound:
    """GYJ-0101 (TI LMD18200) 44 x 25 mm driver module on 3 mm standoffs with heatsink & 1000 uF cap."""
    cx, cy = center_xy
    z_pcb = z_deck_top + p.LMD_STANDOFF_H
    parts: list[b3d.Shape] = []

    for dx in (-18.0, 18.0):
        for dy in (-9.5, 9.5):
            st = b3d.Pos(cx + dx, cy + dy, z_deck_top + p.LMD_STANDOFF_H / 2.0) * b3d.Cylinder(
                radius=2.2, height=p.LMD_STANDOFF_H
            )
            parts.append(_color_part(st, f"{label}_standoff", (0.82, 0.68, 0.26)))

    pcb = b3d.Pos(cx, cy, z_pcb + 0.8) * b3d.Box(p.LMD_LEN_X, p.LMD_WID_Y, 1.6)
    parts.append(_color_part(pcb, f"{label}_pcb", (0.14, 0.24, 0.68)))

    # LMD18200 TO-220-11 IC + aluminum heatsink (vertical block facing inward edge)
    ic_body = b3d.Pos(cx + 1.0, cy + 5.0, z_pcb + 9.0) * b3d.Box(20.0, 5.0, 15.0)
    parts.append(_color_part(ic_body, f"{label}_ic", (0.12, 0.12, 0.14)))
    hs = b3d.Pos(cx + 1.0, cy + 8.5, z_pcb + 12.6) * b3d.Box(22.0, 6.0, 22.0)
    parts.append(_color_part(hs, f"{label}_heatsink", (0.76, 0.78, 0.82)))

    # 4-pin power/motor screw terminal block
    term = b3d.Pos(cx + 16.0, cy - 3.0, z_pcb + 6.6) * b3d.Box(8.0, 16.0, 10.0)
    parts.append(_color_part(term, f"{label}_terminal", (0.12, 0.56, 0.26)))

    # 1000 uF / 25V low-ESR electrolytic capacitor (Phi10 x 16 mm)
    cap = b3d.Pos(cx - 8.0, cy - 4.5, z_pcb + 9.6) * b3d.Cylinder(radius=5.0, height=16.0)
    parts.append(_color_part(cap, f"{label}_cap_1000uF", (0.12, 0.30, 0.62)))

    # 6-pin logic header
    hdr = b3d.Pos(cx - 17.5, cy - 2.0, z_pcb + 5.6) * b3d.Box(5.0, 15.0, 8.0)
    parts.append(_color_part(hdr, f"{label}_header", (0.14, 0.14, 0.16)))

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
    cap1 = b3d.Pos(cx, cy - sy * 0.28, z_pcb + 1.6 + cap_h / 2.0) * b3d.Cylinder(radius=4.0, height=cap_h)
    cap2 = b3d.Pos(cx, cy + sy * 0.28, z_pcb + 1.6 + cap_h / 2.0) * b3d.Cylinder(radius=4.0, height=cap_h)
    parts.append(_color_part(cap1, f"{label}_cap_in", (0.12, 0.20, 0.35)))
    parts.append(_color_part(cap2, f"{label}_cap_out", (0.12, 0.20, 0.35)))

    return b3d.Compound(label=label, children=parts)


def make_jetson_nano_2gb(z_deck2_top: float) -> b3d.Compound:
    """NVIDIA Jetson Nano 2GB (P3542 carrier + P3448 module + heatsink + ports) on 5 mm M2.5 standoffs."""
    z_pcb = z_deck2_top + p.JETSON_STANDOFF_H         # 117.0 mm
    parts: list[b3d.Shape] = []

    for jx in p.JETSON_SLOT_XS:
        for sy in (-1.0, 1.0):
            st = b3d.Pos(jx, sy * p.JETSON_SLOT_Y_MID, z_deck2_top + p.JETSON_STANDOFF_H / 2.0) * b3d.Cylinder(
                radius=2.5, height=p.JETSON_STANDOFF_H
            )
            parts.append(_color_part(st, "jetson_standoff", (0.82, 0.68, 0.26)))

    # 80 x 100 x 1.6 mm carrier board (X in [3, 83], Y in [-50, +50])
    carrier = b3d.Pos(43.0, 0.0, z_pcb + 0.8) * b3d.Box(80.0, 100.0, 1.6)
    parts.append(_color_part(carrier, "jetson_p3542_pcb", (0.08, 0.38, 0.16)))

    # P3448 SO-DIMM module PCB + black finned heatsink (top at Z = 146.0 mm)
    mod_pcb = b3d.Pos(48.0, 0.0, z_pcb + 6.0) * b3d.Box(45.0, 69.6, 1.6)
    parts.append(_color_part(mod_pcb, "jetson_p3448_module", (0.10, 0.42, 0.18)))

    heatsink = b3d.Pos(52.0, 0.0, z_pcb + 18.0) * b3d.Box(58.0, 40.0, 22.0)
    parts.append(_color_part(heatsink, "jetson_heatsink", (0.12, 0.12, 0.14)))

    # Rear -X I/O edge ports along X = 3..21 (leaving X = -10 mm standoffs > 12 mm behind)
    rj45 = b3d.Pos(13.5, -14.0, z_pcb + 8.6) * b3d.Box(21.0, 16.0, 14.0)
    usb2_stack = b3d.Pos(11.0, 8.0, z_pcb + 8.6) * b3d.Box(16.0, 14.0, 14.0)
    usb3 = b3d.Pos(11.0, 26.0, z_pcb + 5.6) * b3d.Box(16.0, 13.5, 8.0)
    hdmi = b3d.Pos(9.0, 40.0, z_pcb + 4.8) * b3d.Box(12.0, 15.0, 6.4)
    usbc = b3d.Pos(7.5, -36.0, z_pcb + 3.4) * b3d.Box(9.0, 9.0, 3.6)
    for shape, lbl, rgb in (
        (rj45, "jetson_J3_ethernet", (0.76, 0.78, 0.82)),
        (usb2_stack, "jetson_J10_usb2", (0.74, 0.76, 0.80)),
        (usb3, "jetson_J9_usb3", (0.18, 0.42, 0.82)),
        (hdmi, "jetson_J4_hdmi", (0.72, 0.74, 0.78)),
        (usbc, "jetson_J2_usbc", (0.76, 0.78, 0.82)),
    ):
        parts.append(_color_part(shape, lbl, rgb))

    # J5 MIPI-CSI2 (+Y edge) & J6 40-pin GPIO (-Y edge)
    csi = b3d.Pos(48.0, 46.5, z_pcb + 4.1) * b3d.Box(22.0, 5.0, 5.0)
    gpio = b3d.Pos(42.0, -46.5, z_pcb + 5.8) * b3d.Box(51.0, 5.5, 8.4)
    parts.append(_color_part(csi, "jetson_J5_csi", (0.92, 0.92, 0.94)))
    parts.append(_color_part(gpio, "jetson_J6_gpio40", (0.14, 0.14, 0.16)))

    return b3d.Compound(label="Jetson_Nano_2GB_P3542", children=parts)


def make_rplidar_a1m8(z_deck3_top: float) -> b3d.Compound:
    """SLAMTEC RPLIDAR A1M8 on 15 mm risers: scan plane Z = 194 mm, underside motor Z = 149..170 mm."""
    lidar_base_z = z_deck3_top + p.LIDAR_RISER_H     # 170.0 mm
    parts: list[b3d.Shape] = []

    for idx, (rx, ry) in enumerate(p.LIDAR_RISER_HOLES):
        riser = b3d.Pos(rx, ry, z_deck3_top + p.LIDAR_RISER_H / 2.0) * b3d.Cylinder(
            radius=2.5, height=p.LIDAR_RISER_H
        )
        parts.append(_color_part(riser, f"lidar_m25_riser_{idx}", (0.82, 0.68, 0.26)))

    base_plate = b3d.Pos(p.LIDAR_CX - 9.0, 0.0, lidar_base_z + 3.0) * b3d.Box(96.7, 70.3, 6.0)
    turret = b3d.Pos(p.LIDAR_CX, 0.0, lidar_base_z + 20.0) * b3d.Cylinder(radius=27.8, height=28.0)
    scan_ring = b3d.Pos(p.LIDAR_CX, 0.0, lidar_base_z + 24.0) * b3d.Cylinder(radius=28.1, height=3.0)
    motor_tail = b3d.Pos(p.LIDAR_MOTOR_CX, 0.0, lidar_base_z - 10.5) * b3d.Cylinder(radius=15.0, height=21.0)
    cable_plug = b3d.Pos(p.LIDAR_CABLE_CX, 0.0, lidar_base_z - 5.5) * b3d.Box(12.0, 14.0, 11.0)

    parts.append(_color_part(base_plate, "rplidar_base", (0.18, 0.20, 0.24)))
    parts.append(_color_part(turret, "rplidar_turret", (0.14, 0.15, 0.18)))
    parts.append(_color_part(scan_ring, "rplidar_scan_ring", (0.68, 0.14, 0.16)))
    parts.append(_color_part(motor_tail, "rplidar_motor_tail", (0.24, 0.26, 0.30)))
    parts.append(_color_part(cable_plug, "rplidar_plug", (0.90, 0.90, 0.92)))

    return b3d.Compound(label="SLAMTEC_RPLIDAR_A1M8", children=parts)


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

    # IMX219 lens centered horizontally and 14.40 mm above PCB bottom (9.46 mm below top)
    lens_z = z_pcb_bot + 14.40
    sensor_box = b3d.Pos(pcb_cx + 2.6, 0.0, lens_z) * b3d.Box(4.0, 8.5, 8.5)
    lens_barrel = b3d.Pos(pcb_cx + 5.3, 0.0, lens_z) * b3d.Cylinder(radius=3.25, height=3.0, rotation=(0, 90, 0))
    parts.append(_color_part(sensor_box, "picam_v2_housing", (0.12, 0.12, 0.14)))
    parts.append(_color_part(lens_barrel, "picam_v2_lens", (0.22, 0.24, 0.28)))

    # Bottom white CSI connector + thin FFC ribbon loop routing cleanly under arch (Z_local ~ 4.4)
    csi_conn = b3d.Pos(x_pcb_back - 1.2, 0.0, z_pcb_bot + 1.8) * b3d.Box(2.4, 21.0, 3.6)
    ffc_drop = b3d.Pos(x_pcb_back - 1.2, 0.0, z_pcb_bot - 1.8) * b3d.Box(0.4, 15.0, 3.6)
    ffc_ribbon = b3d.Pos(112.0, 0.0, z_pcb_bot - 3.6) * b3d.Box(40.0, 15.0, 0.4)
    parts.append(_color_part(csi_conn, "picam_v2_csi_conn", (0.94, 0.94, 0.96)))
    parts.append(_color_part(ffc_drop, "picam_v2_ffc_drop", (0.90, 0.85, 0.72)))
    parts.append(_color_part(ffc_ribbon, "picam_v2_ffc", (0.90, 0.85, 0.72)))

    return b3d.Compound(label="RPi_Camera_V2_IMX219", children=parts)


def make_realsense_d435i(x_back: float, z_bottom: float) -> b3d.Compound:
    """Intel RealSense D435i (90 x 25 x 25 mm): forward lenses (+X), +Y USB-C port, bottom 1/4-20."""
    parts: list[b3d.Shape] = []
    z_mid = z_bottom + p.D435_HEIGHT_Z / 2.0

    # 90 mm wide (Y) x 25 mm tall (Z) x 25 mm deep (X) anodized pill housing
    yz_plane = b3d.Plane(origin=(x_back, 0.0, z_mid), x_dir=(0, 1, 0), z_dir=(1, 0, 0))
    with b3d.BuildPart() as bp_body:
        with b3d.BuildSketch(yz_plane):
            b3d.SlotOverall(width=p.D435_WIDTH_Y, height=p.D435_HEIGHT_Z, rotation=0.0)
        b3d.extrude(amount=p.D435_DEPTH_X)
    parts.append(_color_part(bp_body.part, "d435i_housing", (0.76, 0.78, 0.82)))

    # Black front optical glass bezel + lenses (+X)
    glass = b3d.Pos(x_back + p.D435_DEPTH_X + 0.3, 0.0, z_mid) * b3d.Box(0.6, 78.0, 18.0)
    parts.append(_color_part(glass, "d435i_front_glass", (0.08, 0.09, 0.11)))

    for name, dy, rad in (("ir_left", 25.0, 3.0), ("ir_proj", 0.0, 2.5), ("rgb", -12.0, 2.5), ("ir_right", -25.0, 3.0)):
        lens = b3d.Pos(x_back + p.D435_DEPTH_X + 0.7, dy, z_mid) * b3d.Cylinder(
            radius=rad, height=0.8, rotation=(0, 90, 0)
        )
        parts.append(_color_part(lens, f"d435i_{name}", (0.16, 0.28, 0.48)))

    # +Y (robot left) USB-C port + translucent right-angle plug keepout envelope
    usbc_plug = b3d.Pos(x_back + p.D435_DEPTH_X / 2.0, p.D435_WIDTH_Y / 2.0 + 7.5, z_mid) * b3d.Box(
        11.0, 15.0, 11.0
    )
    parts.append(_color_part(usbc_plug, "d435i_usbc_plug_keepout", (0.28, 0.30, 0.34), alpha=0.82))

    return b3d.Compound(label="Intel_RealSense_D435i", children=parts)


def make_wifi_archer_t2u_plus(z_deck2_top: float) -> b3d.Compound:
    """TP-Link Archer T2U Plus AC600 USB Wi-Fi (RTL8821AU) seated in -Y cradle, antenna folded -X.

    Folded 180-deg rearward (-X), the 155 mm paddle sits at Z = 129..134 mm (60 mm below Z = 194 mm
    RPLIDAR scan plane) and stays inside the rear tire track (-72.2 vs -91.0 mm) and camera FOV.
    """
    parts: list[b3d.Shape] = []
    cx_body = p.T2U_BODY_X0 + p.T2U_BODY_LEN_X / 2.0   # 105.0 mm
    cz_body = z_deck2_top + 3.0 + p.T2U_THICK_Z / 2.0  # 121.0 mm (rests on 3 mm cradle floor)

    # Matte-black USB dongle housing (46 x 18 x 12 mm)
    body = b3d.Pos(cx_body, p.T2U_CY, cz_body) * b3d.Box(p.T2U_BODY_LEN_X, p.T2U_WID_Y, p.T2U_THICK_Z)
    parts.append(_color_part(body, "t2u_plus_body", (0.12, 0.13, 0.15)))

    # Silver USB-A male plug (-X) + short extension pigtail boot facing Jetson J10
    plug = b3d.Pos(p.T2U_BODY_X0 - p.T2U_PLUG_LEN_X / 2.0, p.T2U_CY, cz_body) * b3d.Box(
        p.T2U_PLUG_LEN_X, 12.0, 4.5
    )
    boot = b3d.Pos(p.T2U_BODY_X0 - p.T2U_PLUG_LEN_X - 8.0, p.T2U_CY, cz_body) * b3d.Box(16.0, 15.0, 8.5)
    parts.append(_color_part(plug, "t2u_plus_usb_plug", (0.78, 0.80, 0.84)))
    parts.append(_color_part(boot, "t2u_plus_pigtail_boot", (0.20, 0.21, 0.24)))

    # Articulating front hinge barrel (X = 127.0) + 155 mm 5 dBi flat paddle folded 180 deg rearward (-X)
    z_ant_ctr = z_deck2_top + 3.0 + p.T2U_THICK_Z + 2.0 + p.T2U_ANT_THICK / 2.0  # 131.5 mm
    hinge = b3d.Pos(p.T2U_BODY_X0 + p.T2U_BODY_LEN_X - 1.0, p.T2U_CY, z_ant_ctr) * b3d.Cylinder(
        radius=4.5, height=p.T2U_ANT_WID, rotation=(90, 0, 0)
    )
    ant_x_end = p.T2U_BODY_X0 + p.T2U_BODY_LEN_X         # 128.0 mm
    paddle = b3d.Pos(ant_x_end - p.T2U_ANT_LEN / 2.0, p.T2U_CY, z_ant_ctr) * b3d.Box(
        p.T2U_ANT_LEN, p.T2U_ANT_WID, p.T2U_ANT_THICK
    )
    parts.append(_color_part(hinge, "t2u_plus_hinge", (0.16, 0.17, 0.20)))
    parts.append(_color_part(paddle, "t2u_plus_antenna_5dbi", (0.10, 0.11, 0.13)))

    return b3d.Compound(label="TPLink_Archer_T2U_Plus", children=parts)
