"""Stock NO. 1-NO. 34 chassis kit geometry & calibrated reference hardware in build123d."""

from __future__ import annotations

import functools
import math
from typing import Dict

import build123d as b3d

from . import params as p


def _color_part(shape: b3d.Shape, label: str, rgb: tuple[float, float, float], alpha: float = 1.0) -> b3d.Shape:
    shape.label = label
    shape.color = b3d.Color(*rgb, alpha)
    return shape


def make_hex_standoff_no23(sx: float, sy: float, z0: float, h: float, label: str, af: float | None = None, color: tuple[float, float, float] = (0.82, 0.68, 0.26)) -> b3d.Shape:
    """M3 hex standoff, flat normal to Y. Default 4.7 mm across flats
    (stock NO.23 — Liam measured 4.7 mm A/F on hardware 2026-11-30, not the
    standard 5.5 mm); pass af=NO23_STANDOFF_AF (5.5 mm) for the bought 35 mm
    round-30 standoffs. Round 30b: the 6 standoffs are MIXED — 2x male-female
    brass at the front anchors, 4x female-female plastic (nylon) at the other
    4; pass color=(0.92, 0.92, 0.90) for the plastic ones (the body geometry
    is identical; only the male stud differs, modelled separately in
    exo_chassis.make_tub_anchor_fastener_refs).

    Hex prism, circumradius STANDOFF_HEX_R (2.71 mm) at the 4.7 mm default.
    build123d's default RegularPolygon orientation puts vertices on the X
    axis and flats normal to
    +/-Y, so the extent toward a neighbour in Y is 2.35 mm (not the 2.71 mm
    corner radius). The standoff must be installed with a flat facing any
    neighbour it nearly touches — see the KCD11 note in params.py.
    The standoff is modelled with a dia-3.2 mm through-bore (finding 1):
    the real NO. 23 is threaded, and the tub anchor bolts (M3 x 10, round
    13 C1: was M3 x 8) thread into its top; the bore is the clearance
    representation, as in the rear spacers (the fit-test standoff already
    had this bore).
    """
    _af = p.STANDOFF_HEX_AF if af is None else af
    with b3d.BuildPart() as bp:
        with b3d.BuildSketch():
            b3d.RegularPolygon(radius=_af / math.sqrt(3.0), side_count=6)
            b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=h)
    part = b3d.Pos(sx, sy, z0) * bp.part
    return _color_part(part, label, color)


def make_stock_metal_base_no1(z_offset: float = 0.0) -> b3d.Part:
    """Stock 2.0 mm flat stamped metal lower chassis plate (NO. 1) — holes only, no steps/ribs."""
    with b3d.BuildPart() as bp:
        with b3d.BuildSketch():
            b3d.Polygon(p.NO1_OUTLINE_PTS, align=None)
            b3d.fillet(b3d.vertices(), radius=p.NO1_CORNER_R)
            with b3d.Locations(*p.NO1_ALL_HOLES):
                b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=p.NO1_THICKNESS)
    part = bp.part
    if z_offset != 0.0:
        part = b3d.Pos(0.0, 0.0, z_offset) * part
    return _color_part(part, "NO1_stock_metal_base_2mm", (0.20, 0.22, 0.25))


@functools.lru_cache(maxsize=1)
def _make_wheel() -> b3d.Compound:
    """Detailed 65 x 27.15 mm wheel with chamfered tire tread, 10-spoke anodized blue rim & hex hub."""
    r_outer = p.WHEEL_D / 2.0
    r_rim = 20.5
    tire = (
        b3d.Cylinder(radius=r_outer, height=p.WHEEL_W, rotation=(90, 0, 0))
        - b3d.Cylinder(radius=r_rim - 1.5, height=p.WHEEL_W + 1.0, rotation=(90, 0, 0))
    )
    # 10-spoke concave aluminum-style rim with radial air slots
    rim_solid = b3d.Cylinder(radius=r_rim, height=p.WHEEL_W - 4.0, rotation=(90, 0, 0))
    inner_dish = b3d.Pos(0.0, 4.0, 0.0) * b3d.Cylinder(radius=r_rim - 3.5, height=p.WHEEL_W - 6.0, rotation=(90, 0, 0))
    rim = rim_solid - inner_dish
    for k in range(10):
        ang = k * 36.0
        spoke_cut = (
            b3d.Rot(0, ang, 0)
            * b3d.Pos(13.0, 0.0, 0.0)
            * b3d.Cylinder(radius=3.2, height=p.WHEEL_W + 2.0, rotation=(90, 0, 0))
        )
        rim = rim - spoke_cut
    hub = b3d.Cylinder(radius=5.2, height=p.WHEEL_W + 1.2, rotation=(90, 0, 0))
    _color_part(tire, "rubber_tire", (0.13, 0.13, 0.15))
    _color_part(rim, "peach_spoked_rim", (0.88, 0.72, 0.56))
    _color_part(hub, "hex_hub", (0.48, 0.50, 0.54))
    return b3d.Compound(children=[tire, rim, hub])


def _cylinder_between(p1: b3d.Vector, p2: b3d.Vector, radius: float) -> b3d.Shape:
    vec = p2 - p1
    mid = (p1 + p2) * 0.5
    loc = b3d.Plane(origin=mid, z_dir=vec.normalized()).location
    return loc * b3d.Cylinder(radius=radius, height=vec.length)


def _ackermann_wheel_angles(center_deg: float) -> tuple[float, float]:
    """Return (delta_left_deg, delta_right_deg) following bicycle Ackermann kinematics."""
    if abs(center_deg) < 1e-4:
        return 0.0, 0.0
    tan_c = math.tan(math.radians(center_deg))
    half_k = p.KINGPIN_TRACK / (2.0 * p.WHEELBASE)
    dl = math.degrees(math.atan(tan_c / (1.0 - half_k * tan_c)))
    dr = math.degrees(math.atan(tan_c / (1.0 + half_k * tan_c)))
    return dl, dr


def make_stock_hardware_refs(steer_deg: float = 0.0) -> Dict[str, b3d.Shape]:
    """Build non-printed stock kit hardware & reference volumes at assembly Z (ground = 0)."""
    refs: Dict[str, b3d.Shape] = {}
    wheel_r = p.WHEEL_D / 2.0

    # 1. Rear wheels + rear wheel shafts + 54T gears (NO. 3, NO. 7, NO. 8)
    # NO. 8 is TWO independent Ø4.0 mm shafts (one per wheel), NOT a single
    # through-axle: the kit is dual-motor independent drive ("active
    # differential"), so a through-axle would lock the wheels together and does
    # not exist in the kit. Each shaft runs from the motor-bracket bearing
    # (Y = +/-49.0) out to the wheel outer face (Y = +/-91.0). The previous
    # single through-axle (radius 2.8, full width) passed through both RS365
    # motor cans (702.40 mm^3) and both Hall PCBs (5.50 mm^3).
    for _side, _sy in (("left", 1.0), ("right", -1.0)):
        _shaft = b3d.Pos(0.0, _sy * (p.REAR_AXLE_Y_IN + p.REAR_AXLE_Y_OUT) / 2.0, wheel_r) * b3d.Cylinder(
            radius=p.REAR_AXLE_D / 2.0, height=p.REAR_AXLE_Y_OUT - p.REAR_AXLE_Y_IN, rotation=(90, 0, 0)
        )
        refs[f"rear_axle_{_side}"] = _color_part(_shaft, f"NO8_rear_axle_{_side}", (0.58, 0.60, 0.64))

    for side, sy in (("left", 1.0), ("right", -1.0)):
        rw_shape = _make_wheel() if sy < 0 else b3d.Rot(0, 0, 180) * _make_wheel()
        rw = b3d.Pos(0.0, sy * (p.REAR_TRACK / 2.0), wheel_r) * rw_shape
        rw.label = f"NO3_rear_wheel_{side}"
        refs[f"rear_wheel_{side}"] = rw

        # 54T gear + 12T brass pinion + motor shaft, MEASURED geometry
        # (blind round 6, closes old Critical C1; round 13, AGY C12):
        # gear tip dia 27.7 mm, pinion tip dia 6.7 mm, centre distance
        # 16.6 mm (pinion centre (15.12, 39.35) = the can centre -
        # concentric Ø2.3 mm shaft per motor_dimensions.png, no gearbox
        # output offset). Standard m0.5 toy gearing (tips imply m ~ 0.5,
        # theoretical centre 16.5 mm; measured 16.6 mm, 0.1 mm backlash).
        # Round 18: the old 14.0 mm centre was a wrong measurement -
        # fit-test #9 failed on it. Modelled as ONE mesh compound per side: the
        # solid-cylinder overlap is tooth interleaving, NOT a clash
        # (the build checks pairs of top-level children only). The shaft
        # stub runs from the bracket outer face (Y 53.0) to the pinion
        # inner face (Y 58.25); the through-bracket portion is inside
        # the bracket wall (bore simplification, as for the axle).
        # Outboard check: wheel inner face Y 63.85 - bracket outer face
        # Y 49.0 = 14.85 mm, matching Liam's measured 14.9 mm (2026-12-01).
        gear = b3d.Pos(0.0, sy * p.GEAR_54T_Y, wheel_r) * b3d.Cylinder(
            radius=p.GEAR_54T_D / 2.0, height=5.5, rotation=(90, 0, 0)
        )
        pinion = b3d.Pos(p.MOTOR_X_CENTER, sy * p.GEAR_54T_Y, p.MOTOR_PINION_Z) * b3d.Cylinder(
            radius=p.MOTOR_PINION_TIP_D / 2.0, height=p.MOTOR_PINION_THICK, rotation=(90, 0, 0)
        )
        shaft = b3d.Pos(p.MOTOR_X_CENTER, sy * (53.0 + 58.25) / 2.0, p.MOTOR_PINION_Z) * b3d.Cylinder(
            radius=p.MOTOR_SHAFT_D / 2.0, height=58.25 - 53.0, rotation=(90, 0, 0)
        )
        mesh = b3d.Compound(children=[gear, pinion, shaft])
        refs[f"gear_{side}"] = _color_part(mesh, f"NO7_gear_54T_{side}", (0.88, 0.86, 0.80))

        # RS365 motor (NO. 5): can extends inward from Y = +/-49 to Y = +/-16.6
        can = b3d.Pos(p.MOTOR_X_CENTER, sy * (p.MOTOR_Y_OUTER - p.MOTOR_CAN_LEN / 2.0), p.MOTOR_Z_CENTER) * b3d.Cylinder(
            radius=p.MOTOR_CAN_D / 2.0, height=p.MOTOR_CAN_LEN, rotation=(90, 0, 0)
        )
        refs[f"motor_can_{side}"] = _color_part(can, f"NO5_RS365_can_{side}", (0.72, 0.74, 0.78))

        pcb_y = sy * (p.MOTOR_Y_OUTER - p.MOTOR_CAN_LEN - p.MOTOR_PCB_GAP_Y - p.MOTOR_PCB_THICK / 2.0)
        pcb_disc = b3d.Pos(p.MOTOR_X_CENTER, pcb_y, p.MOTOR_Z_CENTER) * b3d.Cylinder(
            radius=p.MOTOR_PCB_D / 2.0, height=p.MOTOR_PCB_THICK, rotation=(90, 0, 0)
        )
        # Forward PCB extension tab supporting the forward-facing PA2.0-6P socket (X = 15.12..26.0, Z = 49.6..54.4)
        pcb_tab = b3d.Pos(20.56, pcb_y, 52.0) * b3d.Box(10.88, p.MOTOR_PCB_THICK, 4.8)
        pcb = b3d.Compound(children=[pcb_disc, pcb_tab])
        refs[f"motor_pcb_{side}"] = _color_part(pcb, f"NO5_Hall_PCB_{side}", (0.12, 0.50, 0.25))

        # Spinning Ø20.2 x 3.2 mm ferrite encoder disc (|Y| = 9.2..12.4, Z = 29.25..49.45) + Ø8.0 x 7.2 mm hub (|Y| = 6.6..13.8)
        disc = b3d.Pos(p.MOTOR_X_CENTER, sy * p.MOTOR_ENC_DISC_Y_CENTER, p.MOTOR_Z_CENTER) * b3d.Cylinder(
            radius=p.MOTOR_ENC_DISC_D / 2.0, height=p.MOTOR_ENC_DISC_THICK, rotation=(90, 0, 0)
        )
        hub = b3d.Pos(p.MOTOR_X_CENTER, sy * p.MOTOR_ENC_HUB_Y_CENTER, p.MOTOR_Z_CENTER) * b3d.Cylinder(
            radius=p.MOTOR_ENC_HUB_D / 2.0, height=p.MOTOR_ENC_HUB_LEN, rotation=(90, 0, 0)
        )
        refs[f"motor_enc_disc_{side}"] = _color_part(
            b3d.Compound(children=[disc, hub]), f"NO5_enc_disc_{side}", (0.28, 0.20, 0.16)
        )

        # White PA2.0-6P Dupont socket pointing FORWARD (+X) on inboard Hall PCB tab:
        # Caliper-verified: top Z = 54.4 mm (33.4 mm above NO. 1 -> 1.60 mm below tub floor 56.0),
        # front face X = 28.7 mm (55.8 mm to servo 84.5 -> 0.50 mm clear of 55.0 mm battery at X = 29.2).
        jst = b3d.Pos(
            (p.ENCODER_JST_X_MIN + p.ENCODER_JST_X_MAX) / 2.0,
            sy * ((p.ENCODER_JST_Y_IN + p.ENCODER_JST_Y_OUT) / 2.0),
            (p.ENCODER_JST_Z_BOT + p.ENCODER_JST_Z_TOP) / 2.0,
        ) * b3d.Box(
            p.ENCODER_JST_X_MAX - p.ENCODER_JST_X_MIN,
            p.ENCODER_JST_Y_OUT - p.ENCODER_JST_Y_IN,
            p.ENCODER_JST_Z_TOP - p.ENCODER_JST_Z_BOT,
        )
        refs[f"motor_jst_{side}"] = _color_part(jst, f"NO5_PA2_6P_{side}", (0.94, 0.94, 0.96))

        # Motor mounting bracket NO. 6 side base flange (Z = 21..24 mm)
        # Bracket foot bores sit on NO. 1 bulkhead holes (-13/+35); the stock
        # NO. 6 bracket itself holds the RS365 motor at its factory 16.6 mm mesh
        # (~15.12 mm motor axis in CAD).
        # NO. 6 bracket foot sits between the rear NO. 23 standoffs (-13/+35) matching real hardware
        bracket_wall = b3d.Pos(p.MOTOR_BRACKET_X, sy * (p.MOTOR_Y_OUTER + 2.0), p.NO1_Z_TOP + 12.0) * b3d.Box(34.0, 4.0, 24.0)
        with b3d.BuildPart() as bp_foot:
            with b3d.BuildSketch():
                b3d.Rectangle(34.0, 12.0)
            b3d.extrude(amount=p.MOTOR_BRACKET_FLANGE_H)
        bracket_foot = b3d.Pos(p.MOTOR_BRACKET_X, sy * 44.0, p.NO1_Z_TOP) * bp_foot.part
        refs[f"motor_bracket_{side}"] = _color_part(
            b3d.Compound(children=[bracket_wall, bracket_foot]),
            f"NO6_motor_bracket_{side}",
            (0.16, 0.16, 0.18),
        )

    # 2. Front Ackermann Knuckles (NO. 16), Sector Plates (NO. 14) on NO. 22 standoffs, & Steered Wheels
    dl, dr = _ackermann_wheel_angles(steer_deg)
    knuckle_arm_pts: dict[str, b3d.Vector] = {}
    for side, sy, ang in (("left", 1.0, dl), ("right", -1.0, dr)):
        # Steered wheel
        pivot = b3d.Pos(p.WHEELBASE, sy * (p.KINGPIN_TRACK / 2.0), wheel_r) * b3d.Rot(0, 0, ang)
        fw_shape = _make_wheel() if sy < 0 else b3d.Rot(0, 0, 180) * _make_wheel()
        fw = pivot * b3d.Pos(0.0, sy * ((p.FRONT_TRACK - p.KINGPIN_TRACK) / 2.0), 0.0) * fw_shape
        fw.label = f"NO3_front_wheel_{side}"
        refs[f"front_wheel_{side}"] = fw

        # Steering knuckle body + forward-inward steering arm (NO. 16)
        kp_hub = b3d.Pos(p.WHEELBASE, sy * (p.KINGPIN_TRACK / 2.0 - 3.5), wheel_r) * b3d.Cylinder(radius=4.0, height=22.0)
        arm_dx = 16.0
        arm_dy = -sy * 8.0
        rad = math.radians(ang)
        ax_tip = p.WHEELBASE + arm_dx * math.cos(rad) - arm_dy * math.sin(rad)
        ay_tip = sy * (p.KINGPIN_TRACK / 2.0 - 3.5) + arm_dx * math.sin(rad) + arm_dy * math.cos(rad)
        arm_tip = b3d.Vector(ax_tip, ay_tip, wheel_r - 2.0)
        knuckle_arm_pts[side] = arm_tip
        arm_link = _cylinder_between(b3d.Vector(p.WHEELBASE, sy * (p.KINGPIN_TRACK / 2.0 - 3.5), wheel_r - 2.0), arm_tip, 2.2)
        refs[f"kingpin_{side}"] = _color_part(
            b3d.Compound(children=[kp_hub, arm_link]),
            f"NO16_knuckle_{side}",
            (0.24, 0.26, 0.29),
        )

        # NO. 14 black fan sector upper arm plate (Z = 44.5..47.5) + 2x NO. 22 brass standoffs
        for k_idx, sx_st in enumerate((126.0, 137.0)):
            h_st = p.SECTOR_Z_BOT - p.NO1_Z_TOP
            st_no22 = b3d.Pos(sx_st, sy * 43.5, p.NO1_Z_TOP + h_st / 2.0) * b3d.Cylinder(radius=2.8, height=h_st)
            refs[f"sector_standoff_{side}_{k_idx}"] = _color_part(
                st_no22, f"NO22_sector_standoff_{side}_{k_idx}", (0.82, 0.68, 0.26)
            )
        sector_pts = [
            (122.0, sy * 39.5),
            (141.0, sy * 39.5),
            (140.0, sy * 54.0),
            (132.5, sy * 54.0),
        ]
        if sy < 0:
            sector_pts = list(reversed(sector_pts))
        with b3d.BuildPart() as bp_sec:
            with b3d.BuildSketch():
                b3d.Polygon(sector_pts, align=None)
                b3d.fillet(b3d.vertices(), radius=2.0)
            b3d.extrude(amount=p.SECTOR_THICKNESS)
        sec_part = b3d.Pos(0.0, 0.0, p.SECTOR_Z_BOT) * bp_sec.part
        refs[f"sector_plate_{side}"] = _color_part(sec_part, f"NO14_sector_plate_{side}", (0.16, 0.17, 0.19))

    # Long Ackermann front tie rod connecting left and right NO. 16 knuckle arms
    tie_rod = _cylinder_between(knuckle_arm_pts["left"], knuckle_arm_pts["right"], 1.8)
    refs["front_tie_rod"] = _color_part(tie_rod, "NO15_front_tie_rod_long", (0.76, 0.78, 0.82))

    # 3. MG996R servo (NO. 11) mounted FLAT on NO. 1 + side bracket flanges (NO. 13) + -Y horn (NO. 12)
    servo_cx = p.SERVO_X_REAR + p.SERVO_LEN_X / 2.0
    servo_cz = p.SERVO_Z_BOT + p.SERVO_THICK_Z / 2.0
    servo_body = b3d.Pos(servo_cx, 0.0, servo_cz) * b3d.Box(p.SERVO_LEN_X, p.SERVO_WIDTH_Y, p.SERVO_THICK_Z)
    servo_spline = b3d.Pos(p.SERVO_SPLINE_X, p.SERVO_SPLINE_Y, p.SERVO_SPLINE_Z) * b3d.Cylinder(
        radius=3.0, height=5.0, rotation=(0, 90, 0)
    )
    refs["servo_body"] = _color_part(
        b3d.Compound(children=[servo_body, servo_spline]),
        "NO11_MG996R_servo",
        (0.15, 0.15, 0.18),
    )

    for side, sy in (("left", 1.0), ("right", -1.0)):
        with b3d.BuildPart() as bp_flange:
            with b3d.BuildSketch():
                b3d.Rectangle(32.0, 12.0)
                for _hx in (-12.5, 12.5):
                    with b3d.Locations((_hx, 0.0)):
                        b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
            b3d.extrude(amount=p.SERVO_FLANGE_T)
        l_flange = b3d.Pos(p.SERVO_FLANGE_X, sy * 29.0, p.NO1_Z_TOP) * bp_flange.part
        refs[f"servo_l_bracket_{side}"] = _color_part(
            l_flange,
            f"NO13_L_bracket_{side}",
            (0.22, 0.22, 0.25),
        )

    horn = (
        b3d.Pos(p.SERVO_SPLINE_X, p.SERVO_SPLINE_Y, p.SERVO_SPLINE_Z)
        * b3d.Rot(steer_deg, 0, 0)
        * b3d.Pos(0.0, 0.0, 6.5)
        * b3d.Box(2.5, 6.5, 19.0)
    )
    refs["servo_horn"] = _color_part(horn, "NO12_servo_horn_upward", (0.85, 0.85, 0.88))

    s_rad = math.radians(steer_deg)
    hx = p.SERVO_SPLINE_X
    hy = p.SERVO_SPLINE_Y - p.SERVO_HORN_BALL_R * math.sin(s_rad)
    hz = p.SERVO_SPLINE_Z + p.SERVO_HORN_BALL_R * math.cos(s_rad)
    drag_link = _cylinder_between(b3d.Vector(hx, hy, hz), knuckle_arm_pts["right"] + b3d.Vector(0.0, 0.0, 2.0), 1.7)
    refs["drag_link"] = _color_part(drag_link, "NO15_drag_link_short", (0.76, 0.78, 0.82))

    # 4. Front bumper carrier + NO. 4 foam bumper (carrier bolts atop NO. 1 Z = 21..24)
    carrier = b3d.Pos(162.0, 0.0, p.NO1_Z_TOP + 1.5) * b3d.Box(44.0, 48.0, 3.0)
    refs["bumper_carrier"] = _color_part(carrier, "bumper_carrier_plate", (0.24, 0.26, 0.28))

    bumper_pts = [
        (178.0, -26.0),
        (184.0, -75.0),
        (208.0, -68.0),
        (p.BUMPER_TIP_X, -28.0),
        (p.BUMPER_TIP_X, 28.0),
        (208.0, 68.0),
        (184.0, 75.0),
        (178.0, 26.0),
    ]
    with b3d.BuildPart() as bp_foam:
        with b3d.BuildSketch():
            b3d.Polygon(bumper_pts, align=None)
            b3d.fillet(b3d.vertices(), radius=4.5)
        b3d.extrude(amount=14.0)
    foam = b3d.Pos(0.0, 0.0, p.GROUND_CLEARANCE + 2.0) * bp_foam.part
    refs["foam_bumper"] = _color_part(foam, "NO4_foam_bumper", (0.18, 0.19, 0.21))

    # 5. 3S 18650 Battery Pack sitting flat on NO. 1 plate behind steering servo
    bat = b3d.Pos(p.BAT_CX, 0.0, p.NO1_Z_TOP + p.BAT_HEIGHT_Z / 2.0) * b3d.Box(
        p.BAT_LEN_X, p.BAT_LEN_Y, p.BAT_HEIGHT_Z
    )
    refs["battery_3s"] = _color_part(bat, "battery_3s_18650", (0.10, 0.38, 0.82), alpha=0.90)

    return refs


def make_toggle_switch_eten1021(cx: float, cy: float, z_plate_top: float) -> b3d.Shape:
    """Heavy-duty 15 A SPST 2-pin screw-terminal toggle switch (E-TEN1021 / KN3C-101).

    Mounted through Ø12.2 mm bore at SW_ETEN_CENTER (65.0, +66.0) on +Y wing:
      - M12x0.75 threaded bushing (Ø12.0 mm, Z = z_bot..z_top + 4.5)
      - Top 14.0 mm A/F hex nut (Z = z_top..z_top + 2.5, flat normal to Y) + bat lever (to z_top + 20.0)
      - Under-floor 1.5 mm backing nut/washer + 29.0 x 15.8 x 19.0 mm body + 2x M3/M4 screw terminals
    """
    z_bot = z_plate_top - p.EXO_FLOOR_T
    bx, by, bz = p.SW_ETEN_BODY_SIZE
    lx, ly, lz = p.SW_ETEN_LUG_SIZE
    parts: list[b3d.Shape] = []

    bushing = b3d.Pos(cx, cy, (z_bot - p.SW_ETEN_BACKNUT_T + z_plate_top + 4.5) / 2.0) * b3d.Cylinder(
        radius=p.SW_ETEN_BUSHING_D / 2.0,
        height=(z_plate_top + 4.5) - (z_bot - p.SW_ETEN_BACKNUT_T),
    )
    parts.append(_color_part(bushing, "eten1021_bushing_m12", (0.78, 0.80, 0.84)))

    with b3d.BuildPart() as bp_nut_top:
        with b3d.BuildSketch(b3d.Plane.XY.offset(z_plate_top)):
            with b3d.Locations((cx, cy)):
                b3d.RegularPolygon(radius=p.SW_ETEN_NUT_AF / math.sqrt(3.0), side_count=6)
                b3d.Circle(radius=p.SW_ETEN_BUSHING_D / 2.0, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=p.SW_ETEN_NUT_T)
    parts.append(_color_part(bp_nut_top.part, "eten1021_hex_nut_top", (0.80, 0.82, 0.86)))

    with b3d.BuildPart() as bp_nut_bot:
        with b3d.BuildSketch(b3d.Plane.XY.offset(z_bot - p.SW_ETEN_BACKNUT_T)):
            with b3d.Locations((cx, cy)):
                b3d.RegularPolygon(radius=p.SW_ETEN_NUT_AF / math.sqrt(3.0), side_count=6)
                b3d.Circle(radius=p.SW_ETEN_BUSHING_D / 2.0, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=p.SW_ETEN_BACKNUT_T)
    parts.append(_color_part(bp_nut_bot.part, "eten1021_locknut_bot", (0.80, 0.82, 0.86)))

    lever = b3d.Pos(cx, cy, z_plate_top + p.SW_ETEN_NUT_T + p.SW_ETEN_LEVER_H / 2.0) * b3d.Cylinder(
        radius=p.SW_ETEN_LEVER_D / 2.0, height=p.SW_ETEN_LEVER_H
    )
    parts.append(_color_part(lever, "eten1021_bat_lever", (0.84, 0.86, 0.90)))

    z_body_top = z_bot - p.SW_ETEN_BACKNUT_T
    body = b3d.Pos(cx, cy, z_body_top - bz / 2.0) * b3d.Box(bx, by, bz)
    parts.append(_color_part(body, "eten1021_body", (0.68, 0.22, 0.16)))

    z_lug_ctr = z_body_top - bz - lz / 2.0
    for sx in (-1.0, 1.0):
        lug = b3d.Pos(cx + sx * p.SW_ETEN_LUG_DX, cy, z_lug_ctr) * b3d.Box(lx, ly, lz)
        parts.append(_color_part(lug, f"eten1021_screw_lug_{'in' if sx < 0 else 'out'}", (0.82, 0.68, 0.26)))

    return _color_part(b3d.Compound(children=parts), "ETEN1021_toggle_switch_15A", (0.68, 0.22, 0.16))


def make_stock_kit_assembly(steer_deg: float = 0.0) -> b3d.Compound:
    """Assemble calibrated stock NO. 1 kit reference (flat metal NO. 1 + stock hardware).

    Stock NO. 2 acrylic plate was discarded (2026-12-02) and is omitted.
    v2 uses 6x bought 35.0 mm M3 hex standoffs (5.5 mm A/F, round 30b, MIXED
    on-hand stock: 2x male-female brass at the front anchors + 4x
    female-female plastic/nylon at the other 4) under the tub — no shims, no
    printed spacers (the 6x standoffs live in make_full_amr_assembly via
    make_exo_electronics_refs).
    """
    children: list[b3d.Shape] = [
        make_stock_metal_base_no1(z_offset=p.NO1_Z_BOT),
    ]
    # 6x bought 35.0 mm M3 hex standoffs (5.5 mm A/F; round 30b, replaces stock NO.23 + printed shims), all seated directly on bare NO. 1 (Z = 21..56).
    # MIXED: 4x female-female plastic (nylon) at the rear bulkhead holes, 2x male-female brass at the mid-outboard (front) holes.
    for i, (sx, sy) in enumerate(p.NO23_FF_HOLES + p.NO23_MF_HOLES):
        _is_mf = (sx, sy) in p.NO23_MF_HOLES
        children.append(
            make_hex_standoff_no23(
                sx, sy, p.NO1_Z_TOP, p.NO23_STANDOFF_H,
                f"NO23_{'brass' if _is_mf else 'plastic'}_standoff_{i}",
                af=p.NO23_STANDOFF_AF,
                color=(0.82, 0.68, 0.26) if _is_mf else (0.92, 0.92, 0.90),
            )
        )

    children.extend(make_stock_hardware_refs(steer_deg=steer_deg).values())
    return b3d.Compound(label="stock_kit_assembly", children=children)
