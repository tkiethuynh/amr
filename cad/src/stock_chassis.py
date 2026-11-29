"""Stock NO. 1-NO. 34 chassis kit geometry & reference hardware in build123d."""

from __future__ import annotations

import math
from typing import Dict

import build123d as b3d

from . import params as p


def _color_part(shape: b3d.Shape, label: str, rgb: tuple[float, float, float], alpha: float = 1.0) -> b3d.Shape:
    shape.label = label
    shape.color = b3d.Color(*rgb, alpha)
    return shape


def make_stock_metal_base_no1(z_offset: float = 0.0) -> b3d.Part:
    """Stock 2.0 mm flat stamped metal lower chassis plate (NO. 1) — holes only, no steps/ribs.

    When z_offset == 0.0, bottom rests at Z = 0.0 (exportable standalone STEP/STL).
    In assembly mode, pass z_offset = p.NO1_Z_BOT (19.0 mm ground clearance).
    """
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


def make_stock_acrylic_plate_no2(z_offset: float = 0.0) -> b3d.Part:
    """Reference model of stock acrylic upper plate (NO. 2) with rear Hall cutout and NO. 34 switch cutout.

    Note: Stock plate shape/hole pitch shown for visual kit reference; verify with calipers.
    """
    outline = [
        (5.0, -52.0),
        (80.0, -52.0),
        (102.0, -35.0),
        (117.0, -35.0),
        (117.0, 35.0),
        (102.0, 35.0),
        (80.0, 52.0),
        (5.0, 52.0),
    ]
    mount_holes = [
        (35.0, -44.0),
        (35.0, 44.0),
        (73.9, -39.35),
        (73.9, 39.35),
        (110.0, -29.0),
        (110.0, 29.0),
    ]
    with b3d.BuildPart() as bp:
        with b3d.BuildSketch():
            b3d.Polygon(outline, align=None)
            b3d.fillet(b3d.vertices(), radius=4.0)
            # Rear U-notch clearing upward PA2.0-6P motor/encoder connectors
            with b3d.Locations((14.0, 0.0)):
                b3d.Rectangle(24.0, 46.0, mode=b3d.Mode.SUBTRACT)
            # Snap-in rocker switch NO. 34 cutout in rear-right corner
            with b3d.Locations(p.NO2_SWITCH_CENTER):
                b3d.RectangleRounded(p.NO34_CUTOUT_L, p.NO34_CUTOUT_W, p.NO34_CUTOUT_R, mode=b3d.Mode.SUBTRACT)
            with b3d.Locations(*mount_holes):
                b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=p.NO2_THICKNESS)
    part = bp.part
    if z_offset != 0.0:
        part = b3d.Pos(0.0, 0.0, z_offset) * part
    return _color_part(part, "NO2_stock_acrylic_plate", (0.14, 0.15, 0.17), alpha=0.88)


def _make_wheel() -> b3d.Compound:
    """Single 65 x 27.15 mm wheel aligned with spin axis along Y."""
    r_outer = p.WHEEL_D / 2.0
    r_rim = 19.0
    tire = (
        b3d.Cylinder(radius=r_outer, height=p.WHEEL_W, rotation=(90, 0, 0))
        - b3d.Cylinder(radius=r_rim, height=p.WHEEL_W + 1.0, rotation=(90, 0, 0))
    )
    rim = b3d.Cylinder(radius=r_rim, height=p.WHEEL_W - 4.0, rotation=(90, 0, 0))
    hub = b3d.Cylinder(radius=5.0, height=p.WHEEL_W + 1.5, rotation=(90, 0, 0))
    _color_part(tire, "rubber_tire", (0.14, 0.14, 0.16))
    _color_part(rim, "blue_rim", (0.20, 0.48, 0.85))
    _color_part(hub, "hex_hub", (0.45, 0.45, 0.48))
    return b3d.Compound(children=[tire, rim, hub])


def make_stock_hardware_refs(steer_deg: float = 0.0) -> Dict[str, b3d.Shape]:
    """Build non-printed stock kit hardware & reference volumes at assembly Z (ground = 0)."""
    refs: Dict[str, b3d.Shape] = {}
    wheel_r = p.WHEEL_D / 2.0

    # 1. Rear wheels + rear axle + 54T gears (NO. 3, NO. 7, NO. 8)
    rear_axle = b3d.Pos(0.0, 0.0, wheel_r) * b3d.Cylinder(
        radius=3.0, height=p.REAR_TRACK, rotation=(90, 0, 0)
    )
    refs["rear_axle"] = _color_part(rear_axle, "NO8_rear_axle", (0.58, 0.60, 0.64))

    for side, sy in (("left", 1.0), ("right", -1.0)):
        rw = b3d.Pos(0.0, sy * (p.REAR_TRACK / 2.0), wheel_r) * _make_wheel()
        rw.label = f"NO3_rear_wheel_{side}"
        refs[f"rear_wheel_{side}"] = rw

        gear = b3d.Pos(0.0, sy * p.GEAR_54T_Y, wheel_r) * b3d.Cylinder(
            radius=p.GEAR_54T_D / 2.0, height=5.5, rotation=(90, 0, 0)
        )
        refs[f"gear_{side}"] = _color_part(gear, f"NO7_gear_54T_{side}", (0.88, 0.86, 0.80))

        # RS365 motor (NO. 5): can extends inward from Y = +/-49 to Y = +/-16.6
        can = b3d.Pos(p.MOTOR_X_CENTER, sy * (p.MOTOR_Y_OUTER - p.MOTOR_CAN_LEN / 2.0), p.MOTOR_Z_CENTER) * b3d.Cylinder(
            radius=p.MOTOR_CAN_D / 2.0, height=p.MOTOR_CAN_LEN, rotation=(90, 0, 0)
        )
        refs[f"motor_can_{side}"] = _color_part(can, f"NO5_RS365_can_{side}", (0.72, 0.74, 0.78))

        pcb = b3d.Pos(p.MOTOR_X_CENTER, sy * (p.MOTOR_Y_OUTER - p.MOTOR_CAN_LEN - 1.0), p.MOTOR_Z_CENTER) * b3d.Cylinder(
            radius=p.MOTOR_PCB_D / 2.0, height=2.0, rotation=(90, 0, 0)
        )
        refs[f"motor_pcb_{side}"] = _color_part(pcb, f"NO5_Hall_PCB_{side}", (0.12, 0.50, 0.25))

        # White PA2.0-6P Dupont socket pointing UPWARD (+Z) on inner PCB face
        jst_y = sy * (p.MOTOR_Y_OUTER - p.MOTOR_CAN_LEN - 6.0)
        jst = b3d.Pos(p.MOTOR_X_CENTER, jst_y, p.MOTOR_Z_CENTER + p.MOTOR_CAN_D / 2.0 + 5.15) * b3d.Box(8.0, 10.0, 10.3)
        refs[f"motor_jst_{side}"] = _color_part(jst, f"NO5_PA2_6P_{side}", (0.94, 0.94, 0.96))

        # Motor mounting bracket NO. 6 side base flange (Z = 21..24 mm)
        bracket_wall = b3d.Pos(p.MOTOR_X_CENTER, sy * (p.MOTOR_Y_OUTER + 2.0), p.NO1_Z_TOP + 12.0) * b3d.Box(54.0, 4.0, 24.0)
        bracket_foot = b3d.Pos(p.MOTOR_X_CENTER, sy * 44.0, p.NO1_Z_TOP + p.MOTOR_BRACKET_FLANGE_H / 2.0) * b3d.Box(54.0, 12.0, p.MOTOR_BRACKET_FLANGE_H)
        refs[f"motor_bracket_{side}"] = _color_part(
            b3d.Compound(children=[bracket_wall, bracket_foot]),
            f"NO6_motor_bracket_{side}",
            (0.16, 0.16, 0.18),
        )

        # Front steering kingpins + steered front wheels (NO. 3, NO. 16)
        kp = b3d.Pos(p.WHEELBASE, sy * (p.KINGPIN_TRACK / 2.0), wheel_r) * b3d.Cylinder(radius=6.0, height=24.0)
        refs[f"kingpin_{side}"] = _color_part(kp, f"NO16_knuckle_{side}", (0.25, 0.27, 0.30))

        pivot = b3d.Pos(p.WHEELBASE, sy * (p.KINGPIN_TRACK / 2.0), wheel_r) * b3d.Rot(0, 0, steer_deg)
        fw = pivot * b3d.Pos(0.0, sy * ((p.FRONT_TRACK - p.KINGPIN_TRACK) / 2.0), 0.0) * _make_wheel()
        fw.label = f"NO3_front_wheel_{side}"
        refs[f"front_wheel_{side}"] = fw

    # Front Ackermann tie rod ahead of front axle
    tie_rod = b3d.Pos(p.WHEELBASE + 18.0, 0.0, wheel_r - 5.5) * b3d.Cylinder(
        radius=2.0, height=p.KINGPIN_TRACK - 16.0, rotation=(90, 0, 0)
    )
    refs["front_tie_rod"] = _color_part(tie_rod, "NO15_front_tie_rod", (0.76, 0.78, 0.82))

    # 2. Front MG996R servo (NO. 11) + L-brackets (NO. 13) + UPWARD (+Z) horn (NO. 12) + drag link
    servo_cx = p.SERVO_X_REAR + p.SERVO_LEN_X / 2.0
    servo_cz = p.SERVO_Z_BOT + p.SERVO_THICK_Z / 2.0
    servo_body = b3d.Pos(servo_cx, 0.0, servo_cz) * b3d.Box(p.SERVO_LEN_X, p.SERVO_WIDTH_Y, p.SERVO_THICK_Z)
    servo_flange = b3d.Pos(p.SERVO_FLANGE_X + 1.25, 0.0, servo_cz) * b3d.Box(2.5, 55.0, p.SERVO_THICK_Z)
    servo_spline = b3d.Pos(p.SERVO_X_REAR + p.SERVO_LEN_X + 2.25, p.SERVO_SPLINE_Y, p.SERVO_SPLINE_Z) * b3d.Cylinder(
        radius=3.0, height=4.5, rotation=(0, 90, 0)
    )
    refs["servo_body"] = _color_part(
        b3d.Compound(children=[servo_body, servo_flange, servo_spline]),
        "NO11_MG996R_servo",
        (0.15, 0.15, 0.18),
    )

    # 2x NO. 13 L-brackets holding flange vertically at X = SERVO_FLANGE_X - 2..SERVO_FLANGE_X, foot rearward to X = 114.5
    for side, sy in (("left", 1.0), ("right", -1.0)):
        l_vert = b3d.Pos(p.SERVO_FLANGE_X - 1.0, sy * 24.25, p.NO1_Z_TOP + 12.0) * b3d.Box(2.0, 8.0, 24.0)
        l_foot = b3d.Pos(p.SERVO_FLANGE_X - 4.5, sy * 24.25, p.NO1_Z_TOP + 1.0) * b3d.Box(9.0, 8.0, 2.0)
        refs[f"servo_l_bracket_{side}"] = _color_part(
            b3d.Compound(children=[l_vert, l_foot]),
            f"NO13_L_bracket_{side}",
            (0.22, 0.22, 0.25),
        )

    # Plastic horn (NO. 12) pointing UPWARD (+Z) from +X spline
    horn_x = p.SERVO_X_REAR + p.SERVO_LEN_X + 2.25
    horn = (
        b3d.Pos(horn_x, p.SERVO_SPLINE_Y, p.SERVO_SPLINE_Z)
        * b3d.Rot(steer_deg, 0, 0)
        * b3d.Pos(0.0, 0.0, 6.5)
        * b3d.Box(2.5, 6.5, 19.0)
    )
    refs["servo_horn"] = _color_part(horn, "NO12_servo_horn_upward", (0.85, 0.85, 0.88))

    # Drag link from upward horn ball (+Z = 46.0 mm) to right fan plate / steering arm
    rad = math.radians(steer_deg)
    hx = horn_x
    hy = p.SERVO_SPLINE_Y - p.SERVO_HORN_BALL_R * math.sin(rad)
    hz = p.SERVO_SPLINE_Z + p.SERVO_HORN_BALL_R * math.cos(rad)
    p1 = b3d.Vector(hx, hy, hz)
    p2 = b3d.Vector(149.0, -42.0, 32.5)
    vec = p2 - p1
    mid = (p1 + p2) * 0.5
    rod_loc = b3d.Plane(origin=mid, z_dir=vec.normalized()).location
    drag_link = rod_loc * b3d.Cylinder(radius=1.8, height=vec.length)
    refs["drag_link"] = _color_part(drag_link, "NO15_drag_link", (0.76, 0.78, 0.82))

    # 3. Front bumper carrier + NO. 4 foam bumper
    carrier = b3d.Pos(162.0, 0.0, p.GROUND_CLEARANCE + 1.5) * b3d.Box(44.0, 52.0, 3.0)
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

    # 4. 3S 18650 Battery Pack sitting flat on NO. 1 plate
    bat = b3d.Pos(p.BAT_CX, 0.0, p.NO1_Z_TOP + p.BAT_HEIGHT_Z / 2.0) * b3d.Box(
        p.BAT_LEN_X, p.BAT_LEN_Y, p.BAT_HEIGHT_Z
    )
    refs["battery_3s"] = _color_part(bat, "battery_3s_18650", (0.10, 0.38, 0.82), alpha=0.90)

    return refs


def make_rocker_switch_no34(cx: float, cy: float, z_plate_top: float) -> b3d.Shape:
    """Reference KCD1-11 snap-in rocker switch (NO. 34) mounted flush in a top plate."""
    bezel = b3d.Pos(cx, cy, z_plate_top + 2.0) * b3d.Box(21.0, 15.0, 4.0)
    body = b3d.Pos(cx, cy, z_plate_top - 6.0) * b3d.Box(18.6, 12.6, 12.0)
    return _color_part(b3d.Compound(children=[bezel, body]), "NO34_rocker_switch", (0.85, 0.15, 0.15))


def make_stock_kit_assembly(steer_deg: float = 0.0) -> b3d.Compound:
    """Assemble stock NO. 1-NO. 34 kit reference (flat metal NO. 1 + acrylic NO. 2 + stock hardware)."""
    children: list[b3d.Shape] = [
        make_stock_metal_base_no1(z_offset=p.NO1_Z_BOT),
        make_stock_acrylic_plate_no2(z_offset=p.NO2_Z_BOT),
        make_rocker_switch_no34(p.NO2_SWITCH_CENTER[0], p.NO2_SWITCH_CENTER[1], p.NO2_Z_BOT + p.NO2_THICKNESS),
    ]
    # 6x stock brass standoffs (NO. 22/23) supporting NO. 2
    for i, (sx, sy) in enumerate([(35.0, -44.0), (35.0, 44.0), (73.9, -39.35), (73.9, 39.35), (110.0, -29.0), (110.0, 29.0)]):
        z0 = p.NO1_Z_TOP + (p.MOTOR_BRACKET_FLANGE_H if abs(sx - 35.0) < 0.1 else 0.0)
        h = p.NO2_Z_BOT - z0
        st = b3d.Pos(sx, sy, z0 + h / 2.0) * b3d.Cylinder(radius=p.STANDOFF_OD / 2.0, height=h)
        children.append(_color_part(st, f"NO22_brass_standoff_{i}", (0.82, 0.68, 0.26)))

    refs = make_stock_hardware_refs(steer_deg=steer_deg)
    children.extend(refs.values())
    return b3d.Compound(label="stock_kit_assembly", children=children)
