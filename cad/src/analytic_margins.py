#!/usr/bin/env python3
"""Pure-Python analytic clearance and overhang tripwires (zero OCCT/VTK deps).

Computes all documented wall, PCB, fastener, and harness clearance margins
directly from ``cad.src.params`` so they can be unit-tested and run on the
host in milliseconds without Docker or build123d.
"""
from __future__ import annotations

import math
import sys
from dataclasses import dataclass, field
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from cad.src import params as default_params  # noqa: E402

MARGIN_MIN_MM = 2.20

MARGIN_MIN_OVERRIDES: dict[str, float] = {
    "Crown_STC_outer_wall_to_X_min": 1.0,
    "Crown_STC_PCB_to_LiDAR_PCB_3D": 1.80,
    "Tub_Buck1_to_LMD_left": 0.80,
    "Tub_Buck1_to_Buck2": 1.0,
    "Tub_Buck2_to_LMD_right": 0.80,
    "Tub_Buck2_to_motor_wire_X": 0.5,
    "Tub_Buck2_to_outline_east_X": 0.5,
    "Tub_ETEN_body_to_outer_Y_edge": 0.25,
    "Tub_ETEN_nut_to_LMD_PCB_Z": 0.80,
    "Tub_Buck1_to_IMU": 0.80,
    "Tub_motor_can_clearance": 0.25,
    "Battery_west_to_motor_can": 0.25,
    "Battery_east_to_servo": 0.25,
    "Battery_west_to_JST_plug": 0.25,
    "Tub_JST_to_floor_Z": 1.50,
    "TubFloor_to_FuseHolder_top": 0.0,
    "TubFloor_to_DC5521_top": 0.0,
    "Fuse_west_to_LMD_rear_nut": 1.00,
    "Tub_PicoUSB_26mm_plug_to_rib_Y": 0.50,
    "Tub_anchor_head_to_LMD_PCB": 1.0,
    "FFC_to_mount_base_top": 0.5,
    "Harness_to_crown_bottom": 0.5,
    "Harness_to_motor_bushing": 0.5,
    "Deck_rear_slot_clear_of_T2U_Y": 2.2,
    "Deck_rear_slot_to_T2U_body_Z": 5.0,
    "Fuse_zip_slot_inside_holder_X": 0.0,
    "Fuse_holder_to_wing_edge_Y": 2.0,
    "STC_adapter_to_T2U_body_Z": 1.0,
    "Motor_wire_to_LMD_PCB": 0.5,
    "Motor_wire_to_front_pillar": 0.5,
    "Motor_wire_to_servo_top": 1.0,
    "Motor_wire_to_Hall_PCB": 1.0,
    "Motor_wire_to_JST_plug": 0.50,
    "Motor_wire_above_enc_disc_Z": 0.50,
    "Buck1_slot_outside_PCB_Y": 1.00,
    "Tub_Buck1_west_rail_to_encoder_slot_Y": 1.20,
    "Tub_Buck2_west_rail_to_front_slot_X": 0.50,
    "Crown_7pin_slot_around_plug_XY": 1.50,
    "Picam_M2_nut_driver_to_gusset_Z": 0.50,
    "Crown_STC_wall_to_LiDAR_PCB_Z": 0.5,
    "STC_crown_leg_to_motor_disc_Z": 1.0,
    "Trunk_J2_run_to_STC_run_Z": 0.5,
    "Trunk_I2C_to_Buck1_top_Z": 0.5,
    "Trunk_J2_to_motor_JST_Z": 1.0,
    "Trunk_Pico_south_to_motor_JST_X": 1.0,
    "Trunk_Pico_jog_to_J2_rise_Y": 0.5,
    "Trunk_servo_under_to_motor_wire_Z": 0.0,
    "Jetson_nut_to_LMD_heatsink_Z": 0.5,
    "Jetson_stud_to_LMD_heatsink_Z": 0.5,
    "Tub_wing_rib_to_LMD_PCB": 0.30,
    "Tub_LMD_right_slide_to_wing_rib_Y": 0.30,
    "Tub_IMU_to_LMD_PCB": 0.30,
    "PWR_above_batt_to_battery_top_Z": 0.80,
    "PWR_above_batt_to_servo_top_Z": 1.0,
    "PWR_xt30_fuse_to_DC5521_Z": 1.0,
    "PWR_fuse_north_to_motor_wire_Z": 0.80,
    "PWR_vcc_to_LMD_PCB_Z": 0.4,
    "PWR_spine_to_servo_cable_X": 0.0,
    "PWR_buck2_drop_to_JST_X": 0.5,
    "PWR_buck2_over_to_buck2_top_Z": 0.35,
    "PWR_buck2_over_to_I2C_rise_Y": 0.2,
    "PWR_buck1_in_to_IMU_Y": 0.5,
    "UART_drop_to_carrier_Y": 0.5,
    "UART_deck_jog_to_STC_run_Z": 0.5,
    "UART_tub_west_to_Pico_header_Z": 0.5,
}


def _hull_tangent_segment(
    c0: tuple[float, float], r0: float, c1: tuple[float, float], r1: float
) -> tuple[tuple[float, float], tuple[float, float]]:
    """Outer tangent segment between two RPLIDAR-PCB hull circles, upper side."""
    dx, dy = c1[0] - c0[0], c1[1] - c0[1]
    d = math.hypot(dx, dy)
    ux, uy = dx / d, dy / d
    proj = (r0 - r1) / d
    s = math.sqrt(1.0 - proj * proj)
    n = max(
        ((proj * ux + s * (-uy), proj * uy + s * ux), (proj * ux - s * (-uy), proj * uy - s * ux)),
        key=lambda v: v[1],
    )
    return (
        (c0[0] + n[0] * r0, c0[1] + n[1] * r0),
        (c1[0] + n[0] * r1, c1[1] + n[1] * r1),
    )


def _point_to_segment(
    px: float, py: float, a: tuple[float, float], b: tuple[float, float]
) -> float:
    vx, vy = b[0] - a[0], b[1] - a[1]
    ll = vx * vx + vy * vy
    t = 0.0 if ll == 0 else max(0.0, min(1.0, ((px - a[0]) * vx + (py - a[1]) * vy) / ll))
    return math.hypot(px - (a[0] + t * vx), py - (a[1] + t * vy))


def compute_margins(p=default_params) -> dict[str, float]:
    """Compute all analytic clearance margins (mm) from a params module."""
    sw_cx, sw_cy = p.SW_ETEN_CENTER
    lmd_diag_r = p.LMD_DIAG_SLOT_LEN / 2.0
    _stc_hull_seg = _hull_tangent_segment((p.LIDAR_CX, 0.0), 34.7, p.LIDAR_RISER_HOLES[3], 4.2)
    crown_mid_y_slope_d = (
        abs(11.5 * (-13.0) - (-14.5) * (-2.0)) / math.hypot(11.5, 14.5) - p.M3_HOLE_D / 2.0
    )
    _wing_rib_to_lmd_right = (p.LMD_RIGHT_CENTER[1] - p.LMD_WID_Y / 2.0) - (
        p.WING_RIB_Y_IN_NEG + p.WING_RIB_T
    )
    t2u_body_z_bot = (
        p.EXO_UPPER_Z_TOP + p.JETSON_STANDOFF_H + p.T2U_PORT_Z_OFFSET - p.T2U_BODY_THICK_Z / 2.0
    )

    return {
        "Tub_ETEN_hole_to_outer_Y_edge": p.EXO_LOWER_WING_HALF_Y - (sw_cy + p.SW_ETEN_HOLE_D / 2.0),
        "Tub_ETEN_body_to_outer_Y_edge": p.EXO_LOWER_WING_HALF_Y - (sw_cy + p.SW_ETEN_BODY_SIZE[1] / 2.0),
        "Tub_ETEN_nut_to_LMD_PCB_Z": (p.EXO_LOWER_Z_TOP + p.LMD_STANDOFF_H) - (p.EXO_LOWER_Z_TOP + p.SW_ETEN_NUT_T),
        "Tub_ETEN_nut_to_wrench_bay_X": min(
            (sw_cx - p.SW_ETEN_NUT_AF / math.sqrt(3.0)) - p.SW_ETEN_WRENCH_BAY_X[0],
            p.SW_ETEN_WRENCH_BAY_X[1] - (sw_cx + p.SW_ETEN_NUT_AF / math.sqrt(3.0)),
        ),
        "Tub_DC5521_slot_to_guard_rail": (p.EXO_LOWER_WING_HALF_Y - 2.2) - abs(p.DC5521_ZIP_SLOTS[0][1] - 2.25),
        "Tub_Pico_rear_to_X_min": min(x for x, _ in p.PICO_MOUNT_HOLES) - p.M2_HOLE_D / 2.0 - p.EXO_LOWER_X_MIN,
        "Tub_Pico_to_encoder_slot": (p.EXO_TUB_ENCODER_SLOT[0] - p.EXO_TUB_ENCODER_SLOT[2] / 2.0)
        - (p.PICO_CENTER[0] + p.PICO_WID_X / 2.0),
        "Tub_IMU_to_front_slot": (p.EXO_TUB_FRONT_SLOT[0] - p.EXO_TUB_FRONT_SLOT[2] / 2.0)
        - (p.IMU_CENTER[0] + p.IMU_WID_X / 2.0),
        "Tub_LMD_slot_to_rear_35_44": math.hypot(
            (p.LMD_LEFT_CENTER[0] - p.LMD_PITCH_X / 2.0) - 35.0,
            (p.LMD_LEFT_CENTER[1] + p.LMD_PITCH_Y / 2.0) - 44.0,
        )
        - lmd_diag_r
        - p.M3_HOLE_D / 2.0,
        "Tub_front_pillar_to_outline": min(
            _point_to_segment(
                p.EXO_LOWER_TO_UPPER_BOLTS[2][0] + 4.5,
                abs(p.EXO_LOWER_TO_UPPER_BOLTS[2][1]) + 4.5,
                p.EXO_LOWER_OUTLINE_PTS[11],
                p.EXO_LOWER_OUTLINE_PTS[10],
            ),
            _point_to_segment(
                p.EXO_LOWER_TO_UPPER_BOLTS[2][0] + 4.5,
                -(abs(p.EXO_LOWER_TO_UPPER_BOLTS[2][1]) + 4.5),
                p.EXO_LOWER_OUTLINE_PTS[4],
                p.EXO_LOWER_OUTLINE_PTS[5],
            ),
        ),
        "Upper_front_pillar_to_nose_slant": crown_mid_y_slope_d,
        "Upper_rear_bolt_to_X_min": (-2.0 - p.M3_HOLE_D / 2.0) - p.EXO_UPPER_X_MIN,
        "Upper_Jetson_slot_to_mid_Y": p.EXO_UPPER_MID_HALF_Y - (p.JETSON_SLOT_Y_MID + p.JETSON_SLOT_LEN / 2.0),
        "Upper_Cam_tripod_to_front": p.EXO_UPPER_X_MAX - (p.CAM_BAY_TRIPOD_HOLE[0] + p.TRIPOD_1_4_20_D / 2.0),
        "Upper_Cam_rear_M3_to_FFC": (p.CAM_BAY_REAR_M3[0][0] - p.M3_HOLE_D / 2.0)
        - (p.CAM_FFC_SLOT[0] + p.CAM_FFC_SLOT[2] / 2.0),
        "Crown_bolt_to_outer_Y_edge": p.EXO_CROWN_HALF_Y - (55.5 + p.M3_HOLE_D / 2.0),
        "Crown_rear_M25_to_cable_slot": math.hypot(
            p.LIDAR_RISER_HOLES[2][0] - (p.LIDAR_CABLE_SLOT[0] + p.LIDAR_CABLE_SLOT[2] / 2.0 - p.LIDAR_CABLE_SLOT[4]),
            abs(p.LIDAR_RISER_HOLES[2][1]) - (p.LIDAR_CABLE_SLOT[3] / 2.0 - p.LIDAR_CABLE_SLOT[4]),
        )
        - p.LIDAR_CABLE_SLOT[4]
        - p.M25_HOLE_D / 2.0,
        "Crown_cable_slot_to_X_min": (p.LIDAR_CABLE_SLOT[0] - p.LIDAR_CABLE_SLOT[2] / 2.0) - p.EXO_CROWN_X_MIN,
        "Crown_front_M25_to_X_max": p.EXO_CROWN_X_MAX - (p.LIDAR_RISER_HOLES[0][0] + p.M25_HOLE_D / 2.0),
        "Crown_STC_slot_to_rear_M25": math.hypot(
            p.LIDAR_RISER_HOLES[3][0] - (p.STC_ZIP_SLOTS[0][0] + 2.25 - 0.8),
            (p.STC_ZIP_SLOTS[0][1] - 1.1 + 0.8) - p.LIDAR_RISER_HOLES[3][1],
        )
        - 0.8
        - p.M25_HOLE_D / 2.0,
        "Crown_STC_slot_to_pillar_M3": math.hypot(
            (p.STC_ZIP_SLOTS[1][0] - 2.25 + 0.8) - p.EXO_UPPER_TO_CROWN_BOLTS[1][0],
            p.EXO_UPPER_TO_CROWN_BOLTS[1][1] - (p.STC_ZIP_SLOTS[1][1] + 1.1 - 0.8),
        )
        - 0.8
        - p.M3_HOLE_D / 2.0,
        "Crown_STC_wall_to_louver": (p.EXO_CROWN_LOUVER_CX - p.EXO_CROWN_LOUVER_LEN_X / 2.0)
        - (p.STC_ADAPTER_CX + p.STC_TRAY_INNER_X / 2.0 + p.STC_TRAY_WALL_T),
        "Crown_STC_outer_wall_to_X_min": (p.STC_ADAPTER_CX - p.STC_TRAY_INNER_X / 2.0 - p.STC_TRAY_WALL_T)
        - p.EXO_CROWN_X_MIN,
        "Crown_STC_wall_to_LiDAR_PCB_Z": (p.LIDAR_BASE_Z + 5.5)
        - (p.EXO_CROWN_Z_BOT + p.EXO_CROWN_T + p.STC_TRAY_WALL_H),
        "Crown_7pin_slot_to_front_M25": (p.LIDAR_RISER_HOLES[1][0] - p.M25_HOLE_D / 2.0)
        - (p.LIDAR_7PIN_SLOT[0] + p.LIDAR_7PIN_SLOT[2] / 2.0),
        "Crown_7pin_slot_to_louver": (p.LIDAR_7PIN_SLOT[1] - p.LIDAR_7PIN_SLOT[3] / 2.0)
        - (p.EXO_CROWN_LOUVER_CY + p.EXO_CROWN_LOUVER_WID_Y / 2.0),
        "Tub_XT30_slot_to_mid_slot": math.hypot(p.XT30_ZIP_SLOTS[0][0] - p.EXO_TUB_MID_SLOT_X, p.XT30_ZIP_SLOTS[0][1] + 39.35)
        - 2.50
        - 3.64,
        "Tub_XT30_slot_to_LMD_right": math.hypot(
            p.XT30_ZIP_SLOTS[1][0] - (p.LMD_RIGHT_CENTER[0] + p.LMD_PITCH_X / 2.0),
            p.XT30_ZIP_SLOTS[1][1] - (p.LMD_RIGHT_CENTER[1] - p.LMD_PITCH_Y / 2.0),
        )
        - 2.50
        - 3.78,
        "Fuse_west_to_LMD_rear_nut": (p.FUSE_HOLDER_CENTER[0] - p.FUSE_HOLDER_SIZE[0] / 2.0)
        - (p.LMD_RIGHT_CENTER[0] - p.LMD_PITCH_X / 2.0 + p.M3_NUT_AF / math.sqrt(3.0)),
        "XT30_east_to_LMD_front_nut": (p.LMD_RIGHT_CENTER[0] + p.LMD_PITCH_X / 2.0 - p.M3_NUT_AF / math.sqrt(3.0))
        - (p.XT30_CENTER[0] + p.XT30_SIZE_X / 2.0),
        "Crown_7pin_slot_to_STC_wall": (p.LIDAR_7PIN_SLOT[0] - p.LIDAR_7PIN_SLOT[2] / 2.0)
        - (p.STC_ADAPTER_CX + p.STC_TRAY_INNER_X / 2.0 + p.STC_TRAY_WALL_T),
        "Tub_wing_rib_to_LMD_PCB": _wing_rib_to_lmd_right,
        "Tub_LMD_right_slide_to_wing_rib_Y": _wing_rib_to_lmd_right,
        "Tub_fuse_slot_to_DC5521_slot": (p.DC5521_ZIP_SLOTS[0][0] - 1.1) - (p.FUSE_ZIP_SLOTS[1][0] + 4.5 / 2.0),
        "Tub_fuse_slot_to_LMD_diag_slot": (
            (p.LMD_RIGHT_CENTER[1] - p.LMD_PITCH_Y / 2.0)
            - (p.LMD_DIAG_SLOT_LEN / 2.0 + p.LMD_DIAG_SLOT_W / 2.0) / math.sqrt(2.0)
        )
        - (p.FUSE_ZIP_SLOTS[0][1] + 2.2 / 2.0),
        "Tub_Buck1_to_LMD_left": (p.LMD_LEFT_CENTER[1] - p.LMD_WID_Y / 2.0)
        - (p.BUCK1_CENTER[1] + p.BUCK1_SIZE[1] / 2.0),
        "Tub_Buck1_to_IMU": (p.BUCK1_CENTER[1] - p.BUCK1_SIZE[1] / 2.0) - (p.IMU_CENTER[1] + p.IMU_LEN_Y / 2.0),
        "Tub_IMU_to_LMD_PCB": (p.IMU_CENTER[1] - p.IMU_LEN_Y / 2.0) - (p.LMD_RIGHT_CENTER[1] + p.LMD_WID_Y / 2.0),
        "Tub_Buck1_to_Buck2": (p.BUCK2_CENTER[0] - p.BUCK2_SIZE[0] / 2.0) - (p.BUCK1_CENTER[0] + p.BUCK1_SIZE[0] / 2.0),
        "Tub_Buck2_to_LMD_right": (p.BUCK2_CENTER[0] - p.BUCK2_SIZE[0] / 2.0) - (p.LMD_RIGHT_CENTER[0] + p.LMD_LEN_X / 2.0),
        "Tub_Buck2_to_IMU": (p.BUCK2_CENTER[0] - p.BUCK2_SIZE[0] / 2.0) - (p.IMU_CENTER[0] + p.IMU_WID_X / 2.0),
        "Tub_Buck2_to_motor_wire_X": (p.BUCK2_CENTER[0] - p.BUCK2_SIZE[0] / 2.0) - p.MOTOR_WIRE_TOP_B[1],
        "Tub_Buck2_to_front_slot_X": (p.BUCK2_CENTER[0] - p.BUCK2_SIZE[0] / 2.0)
        - (p.EXO_TUB_FRONT_SLOT[0] + p.EXO_TUB_FRONT_SLOT[2] / 2.0),
        "Tub_Buck2_to_outline_east_X": p.EXO_LOWER_X_MAX - (p.BUCK2_CENTER[0] + p.BUCK2_SIZE[0] / 2.0),
        "Tub_motor_can_clearance": p.EXO_LOWER_Z_BOT + p.MOTOR_CAN_RELIEF_MM - (p.MOTOR_Z_CENTER + p.MOTOR_CAN_D / 2.0),
        "Battery_west_to_motor_can": (p.BAT_CX - p.BAT_LEN_X / 2.0) - (p.MOTOR_X_CENTER + p.MOTOR_CAN_D / 2.0),
        "Battery_east_to_servo": p.SERVO_X_REAR - (p.BAT_CX + p.BAT_LEN_X / 2.0),
        "Battery_west_to_JST_plug": (p.BAT_CX - p.BAT_LEN_X / 2.0) - p.ENCODER_JST_X_MAX,
        "Tub_JST_to_floor_Z": p.EXO_LOWER_Z_BOT - p.ENCODER_JST_Z_TOP,
        "Tub_encoder_slot_to_JST_plug_X": (p.EXO_TUB_ENCODER_SLOT[0] + p.EXO_TUB_ENCODER_SLOT[2] / 2.0) - p.ENCODER_JST_X_MIN,
        "Tub_PicoUSB_26mm_plug_to_rib_Y": p.PICO_RIB_Y_IN_POS - (p.PICO_CENTER[1] + p.PICO_LEN_Y / 2.0 + 26.0),
        "TubFloor_to_FuseHolder_top": p.EXO_LOWER_Z_BOT - (p.FUSE_HOLDER_Z_CENTER + p.FUSE_HOLDER_SIZE[2] / 2.0),
        "TubFloor_to_DC5521_top": p.DC5521_DROP_BELOW_FLOOR,
        "Tub_anchor_head_to_LMD_PCB": (p.EXO_LOWER_Z_TOP + p.LMD_STANDOFF_H)
        - (p.EXO_LOWER_Z_TOP + p.TUB_ANCHOR_WASHER_T + p.TUB_ANCHOR_HEAD_H),
        "FFC_to_Jetson_PCB_bottom": (p.EXO_UPPER_Z_TOP + p.JETSON_STANDOFF_H) - p.FFC_RUN_Z_TOP,
        "FFC_to_mount_base_top": p.FFC_ARCH_Z_BOT - (p.EXO_UPPER_Z_TOP + 3.0),
        "Harness_to_crown_bottom": p.EXO_CROWN_Z_BOT - p.HARNESS_Z_UNDER_TOP,
        "Harness_to_RPLIDAR_PCB": (p.LIDAR_BASE_Z + 5.5) - p.HARNESS_Z_TOP_TOP,
        "Harness_to_motor_bushing": (p.LIDAR_BASE_Z + p.LIDAR_LEG_H - 21.0 - 0.4) - p.HARNESS_Z_TOP_TOP,
        "Harness_to_Jetson_heatsink": (p.HARNESS_WEST_Y - p.HARNESS_HALF_W) - 20.0,
        "Deck_rear_slot_clear_of_T2U_Y": (-1.0) - (p.EXO_UPPER_REAR_SLOT[1] - p.EXO_UPPER_REAR_SLOT[3] / 2.0),
        "Deck_rear_slot_to_T2U_body_Z": t2u_body_z_bot - p.EXO_UPPER_Z_TOP,
        "Fuse_zip_slot_inside_holder_X": min(
            (p.FUSE_ZIP_SLOTS[0][0] - 4.5 / 2.0) - (p.FUSE_HOLDER_CENTER[0] - p.FUSE_HOLDER_SIZE[0] / 2.0),
            (p.FUSE_HOLDER_CENTER[0] + p.FUSE_HOLDER_SIZE[0] / 2.0) - (p.FUSE_ZIP_SLOTS[1][0] + 4.5 / 2.0),
        ),
        "Fuse_holder_to_wing_edge_Y": (p.FUSE_HOLDER_CENTER[1] - p.FUSE_HOLDER_SIZE[1] / 2.0) - (-p.EXO_LOWER_WING_HALF_Y),
        "STC_adapter_to_T2U_body_Z": t2u_body_z_bot - p.STC_USB_ADAPTER[5],
        "STC_cable_run_to_T2U_body_Z": t2u_body_z_bot - p.STC_USB_RUN[5],
        "STC_cable_run_to_deck_top": p.STC_USB_RUN[4] - p.EXO_UPPER_Z_TOP,
        "STC_riser_to_RPLIDAR_bushing": (p.LIDAR_BASE_Z + p.LIDAR_LEG_H - 21.0 - 0.4) - p.STC_USB_RISER[5],
        "STC_crown_leg_to_motor_disc_Z": (p.LIDAR_BASE_Z + p.LIDAR_LEG_H - 21.0 + 0.4) - p.STC_USB_CROWN_WEST[5],
        "STC_crown_leg_to_LiDAR_PCB_Z": (p.LIDAR_BASE_Z + 5.5) - p.STC_USB_CROWN_WEST[5],
        "Trunk_J2_run_to_STC_run_Z": p.STC_USB_RUN[4] - p.J2_CABLE_NORTH_JOG[5],
        "Trunk_Pico_rise_to_STC_riser_X": p.STC_USB_RISER[0] - p.PICO_USB_RISE[1],
        "Trunk_J2_to_motor_JST_Z": p.J2_CABLE_BELOW[4] - p.ENCODER_JST_Z_TOP,
        "Trunk_Pico_south_to_motor_JST_X": p.ENCODER_JST_X_MIN - p.PICO_USB_SOUTH[1],
        "Trunk_Pico_jog_to_J2_rise_Y": p.J2_CABLE_RISE[2] - p.PICO_USB_JOG[3],
        "Trunk_servo_under_to_motor_wire_Z": p.SERVO_CABLE_UNDER[4] - p.MOTOR_WIRE_Z_TOP,
        "Trunk_I2C_to_Buck1_top_Z": p.IMU_I2C_WEST[4] - (p.EXO_LOWER_Z_TOP + p.BUCK1_SIZE[2]),
        "PWR_above_batt_to_battery_top_Z": p.PWR_ABOVE_BATT[4] - (p.NO1_Z_TOP + p.BAT_HEIGHT_Z),
        "PWR_above_batt_to_servo_top_Z": p.PWR_ABOVE_BATT[4] - (p.SERVO_Z_BOT + p.SERVO_THICK_Z),
        "PWR_xt30_fuse_to_DC5521_Z": (p.EXO_LOWER_Z_BOT - p.DC5521_DROP_BELOW_FLOOR - p.DC5521_JACK_D)
        - p.PWR_XT30_FUSE_WEST[5],
        "PWR_fuse_north_to_motor_wire_Z": p.MOTOR_WIRE_Z_BOT - p.PWR_FUSE_NORTH[5],
        "PWR_vcc_to_LMD_PCB_Z": p.PWR_LEFT_VCC[4] - (p.EXO_LOWER_Z_TOP + p.LMD_STANDOFF_H + 1.6),
        "PWR_spine_to_servo_cable_X": p.SERVO_CABLE_JOG[0] - p.PWR_SPINE[1],
        "PWR_buck2_drop_to_JST_X": p.PWR_BUCK2_DROP[0] - p.ENCODER_JST_X_MAX,
        "PWR_buck2_over_to_buck2_top_Z": p.PWR_BUCK2_OVER[4] - (p.EXO_LOWER_Z_TOP + p.BUCK2_COIL_Z_TOP_OFFSET),
        "PWR_buck2_jog_to_cap_in_Z": p.PWR_BUCK2_JOG[4] - (p.EXO_LOWER_Z_TOP + p.BUCK2_CAP_IN_Z_TOP_OFFSET),
        "PWR_buck2_over_to_I2C_rise_Y": p.PWR_BUCK2_OVER[2] - p.IMU_I2C_RISE[3],
        "PWR_buck1_in_to_IMU_Y": p.PWR_BUCK1_IN[2] - (p.IMU_CENTER[1] + p.IMU_LEN_Y / 2.0),
        "PWR_cap_to_deck_Z": p.EXO_UPPER_Z_BOT - (p.LMD_BULK_CAP_CZ + p.LMD_BULK_CAP_L / 2.0),
        "UART_drop_to_carrier_Y": (-50.0) - p.UART_J6_DROP[3],
        "UART_deck_jog_to_STC_run_Z": p.STC_USB_RUN[4] - p.UART_DECK_NORTH_JOG[5],
        "UART_tub_west_to_Pico_header_Z": p.UART_TUB_WEST[4] - (p.EXO_LOWER_Z_TOP + p.PICO_STANDOFF_H + 1.0 + 8.0),
        "Jetson_nut_to_LMD_heatsink_Z": (p.EXO_UPPER_Z_BOT - p.JETSON_NUT_T)
        - (p.EXO_LOWER_Z_TOP + p.LMD_STANDOFF_H + 1.6 + p.LMD_HEATSINK_H),
        "Jetson_stud_to_LMD_heatsink_Z": (p.EXO_UPPER_Z_BOT + p.EXO_FLOOR_T - p.JETSON_STUD_L)
        - (p.EXO_LOWER_Z_TOP + p.LMD_STANDOFF_H + 1.6 + p.LMD_HEATSINK_H),
        "Motor_wire_to_LMD_PCB": (p.EXO_LOWER_Z_TOP + p.LMD_STANDOFF_H) - p.MOTOR_WIRE_Z_TOP_TOP,
        "Motor_wire_to_front_pillar": (abs(p.EXO_LOWER_TO_UPPER_BOLTS[2][1]) - 4.5) - p.MOTOR_WIRE_TOP_B[3],
        "Motor_wire_to_servo_top": p.MOTOR_WIRE_Z_BOT - (p.SERVO_Z_BOT + p.SERVO_THICK_Z),
        "Motor_wire_to_battery_top": p.MOTOR_WIRE_Z_BOT - (p.NO1_Z_TOP + p.BAT_HEIGHT_Z),
        "Motor_wire_to_Hall_PCB": (p.MOTOR_Y_OUTER - p.MOTOR_CAN_LEN - p.MOTOR_PCB_GAP_Y - p.MOTOR_PCB_THICK)
        - p.MOTOR_WIRE_FANOUT[3],
        "Motor_wire_to_JST_plug": p.ENCODER_JST_X_MIN - p.MOTOR_WIRE_FANOUT[1],
        "Motor_wire_above_enc_disc_Z": p.MOTOR_WIRE_FANOUT_Z_BOT - (p.MOTOR_Z_CENTER + p.MOTOR_ENC_DISC_D / 2.0),
        "Buck1_slot_outside_PCB_Y": min(
            (p.BUCK1_CENTER[1] - p.BUCK1_SIZE[1] / 2.0) - (p.BUCK1_ZIP_SLOTS[0][1] + p.BUCK_SLOT_W / 2.0),
            (p.BUCK1_ZIP_SLOTS[1][1] - p.BUCK_SLOT_W / 2.0) - (p.BUCK1_CENTER[1] + p.BUCK1_SIZE[1] / 2.0),
        ),
        "Tub_Buck1_slot_to_encoder_slot_X": (p.BUCK1_ZIP_X - p.BUCK_SLOT_LEN / 2.0)
        - (p.EXO_TUB_ENCODER_SLOT[0] + p.EXO_TUB_ENCODER_SLOT[2] / 2.0),
        "Tub_Buck1_slot_to_LMD_left_X": (p.LMD_LEFT_CENTER[0] - p.LMD_LEN_X / 2.0)
        - (p.BUCK1_ZIP_X + p.BUCK_SLOT_LEN / 2.0),
        "Tub_Buck1_west_rail_to_encoder_slot_Y": p.BUCK1_CRADLE_WEST_WALL[2]
        - (p.EXO_TUB_ENCODER_SLOT[1] + p.EXO_TUB_ENCODER_SLOT[3] / 2.0),
        "Tub_Buck2_west_rail_to_front_slot_X": p.BUCK2_CRADLE_WEST_WALL[0]
        - (p.EXO_TUB_FRONT_SLOT[0] + p.EXO_TUB_FRONT_SLOT[2] / 2.0),
        "Crown_7pin_slot_around_plug_XY": min(
            (p.LIDAR_HDR7_CENTER[0] - p.LIDAR_PLUG_SIZE[0] / 2.0) - (p.LIDAR_7PIN_SLOT[0] - p.LIDAR_7PIN_SLOT[2] / 2.0),
            (p.LIDAR_7PIN_SLOT[0] + p.LIDAR_7PIN_SLOT[2] / 2.0) - (p.LIDAR_HDR7_CENTER[0] + p.LIDAR_PLUG_SIZE[0] / 2.0),
            (p.LIDAR_PLUG_CENTER_Y - p.LIDAR_PLUG_SIZE[1] / 2.0) - (p.LIDAR_7PIN_SLOT[1] - p.LIDAR_7PIN_SLOT[3] / 2.0),
            (p.LIDAR_7PIN_SLOT[1] + p.LIDAR_7PIN_SLOT[3] / 2.0) - (p.LIDAR_PLUG_CENTER_Y + p.LIDAR_PLUG_SIZE[1] / 2.0),
        ),
        "Picam_M2_nut_driver_to_gusset_Z": (p.PICAM_PCB_Z_BOT_LOCAL + p.PICAM_M2_Z_LOW - 3.5) - p.PICAM_GUSSET_Z_TOP,
        "Crown_STC_PCB_to_LiDAR_PCB_3D": math.hypot(
            _point_to_segment(
                p.STC_ADAPTER_CX + p.STC_ADAPTER_LEN_X / 2.0,
                p.STC_ADAPTER_CY - p.STC_ADAPTER_WID_Y / 2.0,
                *_stc_hull_seg,
            ),
            (p.LIDAR_BASE_Z + 5.5)
            - (p.EXO_CROWN_Z_BOT + p.EXO_CROWN_T + p.STC_ADAPTER_STANDOFF_H + p.STC_ADAPTER_PCB_T),
        ),
        "Crown_STC_JST_to_LiDAR_PCB": _point_to_segment(
            p.STC_ADAPTER_CX + 15.8 + 4.5 / 2.0,
            p.STC_ADAPTER_CY - 11.75 / 2.0,
            *_stc_hull_seg,
        ),
    }


@dataclass
class MarginReport:
    results: list[tuple[str, float, float]] = field(default_factory=list)
    violations: list[str] = field(default_factory=list)
    overhangs: tuple[float, float, float] = (0.0, 0.0, 0.0)

    @property
    def ok(self) -> bool:
        return len(self.violations) == 0


def evaluate_margins(p=default_params) -> MarginReport:
    """Evaluate all analytic margins and Finding 27 overhangs, collecting all violations."""
    margins = compute_margins(p)
    orphaned = sorted(set(MARGIN_MIN_OVERRIDES) - set(margins))
    violations: list[str] = []
    if orphaned:
        violations.append(f"Orphaned MARGIN_MIN_OVERRIDES keys: {orphaned}")

    results: list[tuple[str, float, float]] = []
    for name, actual in margins.items():
        req = MARGIN_MIN_OVERRIDES.get(name, MARGIN_MIN_MM)
        results.append((name, actual, req))
        if actual + 1e-6 < req:
            violations.append(f"Clearance violation [{name}]: {actual:.3f} mm < required {req:.3f} mm")

    rear_overhang = -18.0 - p.EXO_LOWER_X_MIN
    pico_beyond_no1 = -18.0 - min(x for x, _ in p.PICO_MOUNT_HOLES)
    wing_overhang = p.EXO_LOWER_WING_HALF_Y - 55.0
    if (
        abs(rear_overhang - 12.5) > 1e-6
        or abs(pico_beyond_no1 - 3.2) > 1e-6
        or abs(wing_overhang - 19.5) > 1e-6
    ):
        violations.append(
            f"Finding 27 overhang changed: rear={rear_overhang:.2f} (exp 12.5), "
            f"Pico beyond NO.1={pico_beyond_no1:.2f} (exp 3.2), "
            f"wing={wing_overhang:.2f} (exp 19.5)"
        )
    return MarginReport(
        results=results,
        violations=violations,
        overhangs=(rear_overhang, pico_beyond_no1, wing_overhang),
    )


def check_all_margins(p=default_params) -> list[tuple[str, float, float]]:
    """Validate all margins against MARGIN_MIN_OVERRIDES / MARGIN_MIN_MM."""
    report = evaluate_margins(p)
    if not report.ok:
        raise AssertionError("\n".join(report.violations))
    return report.results


def check_finding27_overhangs(p=default_params) -> tuple[float, float, float]:
    """Regression-guard the documented Finding 27 tub overhangs."""
    report = evaluate_margins(p)
    if not report.ok:
        raise AssertionError("\n".join(report.violations))
    return report.overhangs


def main() -> int:
    report = evaluate_margins()
    if not report.ok:
        for msg in report.violations:
            print(f"ERROR: {msg}", file=sys.stderr)
        return 1
    rear, pico, wing = report.overhangs
    print(f"OK: {len(report.results)} analytic margins passed; Finding 27 overhangs=({rear:.1f}, {pico:.1f}, {wing:.1f}) mm")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
