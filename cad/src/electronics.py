"""Calibrated color-coded build123d reference models for AMR electronics & sensors (units: mm)."""

from __future__ import annotations

import math

import build123d as b3d

from . import params as p
from .stock_chassis import _color_part


def _underfloor_stud_nut(
    sx: float, sy: float, z_floor_top: float,
    stud_d: float, stud_len: float, nut_af: float, nut_t: float,
    label: str,
) -> list[b3d.Shape]:
    """Male stud + hex nut under a printed floor (blind round 8, C2).

    The stud is a plain cylinder whose top face is flush with the floor
    TOP (it hangs from the standoff body sitting on the floor top) and
    which extends stud_len down from there: the 3.0 mm through the floor
    sits in the floor hole/slot void (dia-3.2 holes for IMU, 6.8 x 3.3 mm
    45-deg slots for LMD, Pico holes) and only the remainder protrudes
    below the floor bottom - M3x6 -> Z 53.0..59.0 (3.0 mm protrusion),
    M2x5 -> Z 54.0..59.0 (2.0 mm). CORRECTED blind round 8: AGY's audit
    hung the full stud length below the floor bottom (M3x6 Z 48.0..54.0),
    which contradicts the fastener scheme in params.py (stud length =
    3.0 mm floor + nut thickness, i.e. the 6 mm INCLUDES the floor).
    The nut is a hex prism, top face flush with the floor bottom, with a
    clearance bore (stud dia) so the stud passes through it with no
    overlap - the same convention as the Jetson M2.5 nuts in
    make_jetson_nano_2gb. build123d's RegularPolygon default puts
    vertices on the X axis and flats normal to +/-Y (see
    stock_chassis.make_hex_standoff_no23), so an M3 nut (5.5 mm A/F)
    spans X +/-3.175 mm, Y +/-2.75 mm.
    """
    parts: list[b3d.Shape] = []
    stud = b3d.Pos(sx, sy, z_floor_top - stud_len / 2.0) * b3d.Cylinder(
        radius=stud_d / 2.0, height=stud_len
    )
    parts.append(_color_part(stud, f"{label}_stud", (0.82, 0.68, 0.26)))
    with b3d.BuildPart() as bp_nut:
        with b3d.BuildSketch(b3d.Plane.XY.offset(z_floor_top - p.EXO_FLOOR_T - nut_t)):
            with b3d.Locations((sx, sy)):
                b3d.RegularPolygon(radius=nut_af / math.sqrt(3.0), side_count=6)
                b3d.Circle(radius=stud_d / 2.0, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=nut_t)
    parts.append(_color_part(bp_nut.part, f"{label}_nut", (0.82, 0.68, 0.26)))
    return parts


def make_lmd18200_driver(center_xy: tuple[float, float], z_deck_top: float, label: str) -> b3d.Compound:
    """Black QSK3786 LMD18200T module: 55.6 x 35.4 mm PCB, 49.4 x 29.1 mm M3 pitch, 7-fin heatsink, 5-pin IN header + 4-way OUT screw terminal.

    Both left and right drivers use identical M3 x 3.5 mm male-female brass standoffs
    with M3 x 6 studs and M3 hex nuts under the tub floor (Z 53.6..56.0).
    """
    cx, cy = center_xy
    z_pcb = z_deck_top + p.LMD_STANDOFF_H           # 60.5 mm on exo_lower_tub
    z_pcb_top = z_pcb + 1.6                         # 62.1 mm
    parts: list[b3d.Shape] = []

    for dx in (-p.LMD_PITCH_X / 2.0, p.LMD_PITCH_X / 2.0):
        for dy in (-p.LMD_PITCH_Y / 2.0, p.LMD_PITCH_Y / 2.0):
            st = b3d.Pos(cx + dx, cy + dy, z_deck_top + p.LMD_STANDOFF_H / 2.0) * b3d.Cylinder(
                radius=2.3, height=p.LMD_STANDOFF_H
            )
            parts.append(_color_part(st, f"{label}_standoff", (0.82, 0.68, 0.26)))

    for dx in (-p.LMD_PITCH_X / 2.0, p.LMD_PITCH_X / 2.0):
        for dy in (-p.LMD_PITCH_Y / 2.0, p.LMD_PITCH_Y / 2.0):
            parts.extend(_underfloor_stud_nut(
                cx + dx, cy + dy, z_deck_top,
                p.M3_STUD_D, p.M3_STUD_L, p.M3_NUT_AF, p.M3_NUT_T, f"{label}_m3",
            ))

    pcb = b3d.Pos(cx, cy, z_pcb + 0.8) * b3d.Box(p.LMD_LEN_X, p.LMD_WID_Y, 1.6)
    parts.append(_color_part(pcb, f"{label}_pcb", (0.05, 0.05, 0.06)))

    # QSK3786 IN header (west, -X) + OUT screw terminal (east, +X) — supersedes
    # the green 4-terminal board (provisional GND/PWM/DIR/BRAKE pinout, 2026-11-30).
    # IN header, 5 pins, 2.54 mm pitch, order along Y CONFIRMED 2026-12-01
    # (top view, heatsink end -> capacitor end): +5V / GND / DIR (方向) /
    # BRAKE (刹车) / PWM. +5V at the +Y end, PWM at the -Y end.
    # OUT terminal, 4-way 5.08 mm green screw terminal, same direction
    # (heatsink end -> capacitor end): VCC / GND / M1- / M1+ (motor to
    # M1-/M1+ only — never across VCC/GND). Pico mapping (unchanged):
    # PWM -> GP2/GP6, DIR -> GP3/GP7, BRAKE -> GP4/GP8, GND -> Pico GND.
    # +5V pin: INPUT fed from Buck #1 5 V, never from the Pico.
    # Meter-confirmed 2026-12-01 by Liam (VCC-only, motor disconnected:
    # ~0 V on the +5V pin = input), confirming the photo evidence (the
    # controller board feeds it via ribbon cable). The LMD18200T IC itself
    # has no 5 V supply pin (logic pins 3/4/5 draw <=10 uA; VIH min 2.0 V,
    # so Pico 3.3 V logic is compatible at the IC). No QSK3786 module
    # datasheet or listing was found online (web search 2026-12-01: only
    # the TI LMD18200 IC datasheet SNVS091F).
    # Do NOT connect +5V to the Pico (no 5 V output on the Pico except VBUS).
    # The Hall encoders are powered from the Buck #1 5 V rail, NOT from a
    # driver +5V pin. Verify the header order by continuity before powering:
    # header DIR/BRAKE/PWM pins to LMD18200 IC pins 3/4/5 (DIR -> 3,
    # BRAKE -> 4, PWM -> 5), header GND -> IC pin 7 — see docs/ASSEMBLY.md
    # pre-power gate.
    hdr_x = cx - 26.0
    hdr = b3d.Pos(hdr_x, cy, z_pcb_top + 1.25) * b3d.Box(2.54, 12.7, 2.5)
    parts.append(_color_part(hdr, f"{label}_in_header", (0.10, 0.10, 0.12)))
    for pin_name, py_off in (("PWM", -5.08), ("BRAKE", -2.54), ("DIR", 0.0),
                              ("GND", 2.54), ("P5V", 5.08)):
        pin = b3d.Pos(hdr_x, cy + py_off, z_pcb_top + 2.5 + 3.0) * b3d.Cylinder(radius=0.32, height=6.0)
        parts.append(_color_part(pin, f"{label}_in_pin_{pin_name}", (0.80, 0.80, 0.82)))
    term = b3d.Pos(cx + 23.0, cy, z_pcb_top + 5.25) * b3d.Box(8.5, 20.5, 10.5)
    parts.append(_color_part(term, f"{label}_term_right", (0.14, 0.62, 0.30)))
    # Terminal screws, +Y -> -Y (heatsink end -> capacitor end): VCC / GND / M1- / M1+.
    for term_name, sy_off in (("VCC", 7.62), ("GND", 2.54), ("M1M", -2.54), ("M1P", -7.62)):
        screw = b3d.Pos(cx + 23.0, cy + sy_off, z_pcb_top + 10.65) * b3d.Cylinder(radius=1.8, height=0.4)
        parts.append(_color_part(screw, f"{label}_term_right_s{term_name}", (0.84, 0.66, 0.22)))

    # Upright TI LMD18200T IC + black 7-fin extruded aluminum heatsink (top at z_pcb_top + 30.4 = 94.5 mm)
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
    # electrolytic, dia 10 x 20 mm. Round 13, AGY C8: it NO LONGER lies
    # on the OUT terminal block (it rested on the live screw heads,
    # blocked screwdriver access and risked a sleeve rub-through short).
    # It now stands UPRIGHT on the PCB top between the IN header and the
    # IC (centre (cx - 17, cy - 0.5, 72.1): base on the PCB top Z 62.1,
    # top Z 82.1, 12.9 mm clear of the upper deck), heatshrink-sleeved,
    # with short 18 AWG flyleads to the VCC/GND screws - all 4 OUT screws
    # stay screwdriver-accessible. Flyleads are not modelled (dress them
    # flat along the PCB top, south of the IC, north of the onboard
    # electrolytic/resistors). + 1 uF ceramic bypass on the PCB just west
    # of the terminal (3.2 x 1.6 x 1.6 mm, base on the PCB top Z 62.1).
    # See params.py LMD_BULK_CAP_*.
    bulk = b3d.Pos(cx + p.LMD_BULK_CAP_DX, cy + p.LMD_BULK_CAP_DY, p.LMD_BULK_CAP_CZ) * b3d.Cylinder(
        radius=p.LMD_BULK_CAP_D / 2.0, height=p.LMD_BULK_CAP_L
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

    # Blind round 8, C2: M2x5 male studs + M2 hex nuts under the tub floor.
    for sx, sy in p.PICO_MOUNT_HOLES:
        parts.extend(_underfloor_stud_nut(
            sx, sy, z_deck_top,
            p.M2_STUD_D, p.M2_STUD_L, p.M2_NUT_AF, p.M2_NUT_T, "pico_m2",
        ))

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


def make_mpu9250_gy9250(center_xy: tuple[float, float], z_deck_top: float) -> b3d.Compound:
    """MPU9250 (GY-9250) IMU breakout: 25.5 x 15.4 x 1.6 mm on 6 mm M3 standoffs
    (blind round 6: rotated 90 deg, header on the north edge; blind round 8:
    standoff 4.0 -> 6.0 mm, PCB Z 65.0..66.6, header top 74.6, 24.4 mm clear
    of the upper deck floor bottom 99.0; round 31: remodelled from GY-521
    to Liam's actual GY-9250 — 10-pin header, mount holes 20.0 mm apart,
    2.3 mm from the south edge, photo-derived averages, NOT caliper-verified)."""
    cx, cy = center_xy
    z_pcb = z_deck_top + p.IMU_STANDOFF_H
    parts: list[b3d.Shape] = []

    for sx, sy in p.IMU_MOUNT_HOLES:
        st = b3d.Pos(sx, sy, z_deck_top + p.IMU_STANDOFF_H / 2.0) * b3d.Cylinder(
            radius=2.2, height=p.IMU_STANDOFF_H
        )
        parts.append(_color_part(st, "imu_standoff", (0.82, 0.68, 0.26)))

    # Blind round 8, C2: M3x6 male studs + M3 hex nuts under the tub floor.
    for sx, sy in p.IMU_MOUNT_HOLES:
        parts.extend(_underfloor_stud_nut(
            sx, sy, z_deck_top,
            p.M3_STUD_D, p.M3_STUD_L, p.M3_NUT_AF, p.M3_NUT_T, "imu_m3",
        ))

    pcb = b3d.Pos(cx, cy, z_pcb + 0.8) * b3d.Box(p.IMU_WID_X, p.IMU_LEN_Y, 1.6)
    parts.append(_color_part(pcb, "imu_pcb", (0.10, 0.30, 0.72)))

    ic = b3d.Pos(cx, cy, z_pcb + 2.1) * b3d.Box(3.0, 3.0, 1.0)
    parts.append(_color_part(ic, "imu_mpu9250_qfn", (0.14, 0.14, 0.16)))

    # Round 31: C106 decoupling capacitor, approx. position per Liam's
    # GY-9250 board photo (south of the MPU9250 chip, ~4 mm below centre).
    cap = b3d.Pos(cx, cy - 4.0, z_pcb + 2.1) * b3d.Box(2.0, 1.25, 1.0)
    parts.append(_color_part(cap, "imu_c106_cap", (0.80, 0.60, 0.20)))

    # Blind round 6: the IMU is rotated 90 deg (25.5 x 15.4 mm, long axis along
    # X), so the 10-pin header sits on the NORTH edge: 5.5 mm north of centre,
    # 25.4 mm long in X (was: 5.5 mm west of centre, 25.4 mm long in Y).
    # Round 31: 10 pins at 2.54 mm pitch (VCC, GND, SCL, SDA, EDA, ECL, AD0,
    # INT, NCS, FSYNC); header Y/Z unchanged, so the IMU_I2C_* route is untouched.
    pins = b3d.Pos(cx, cy + 5.5, z_pcb + 5.6) * b3d.Box(25.4, 2.6, 8.0)
    parts.append(_color_part(pins, "imu_header", (0.15, 0.15, 0.17)))

    return b3d.Compound(label="MPU9250_GY9250", children=parts)


def make_buck_converter(
    center_xy: tuple[float, float],
    size_xyz: tuple[float, float, float],
    z_deck_top: float,
    label: str,
) -> b3d.Compound:
    """Reference DC-DC 5V buck converter module on a 2 mm pad — VHB foam for Buck #1 (XH-M249), silicone thermal pad for Buck #2 (LM2596, blind round 13, AGY C10c).

    Retention (finding 10): the pad is the primary retention (2.0 mm pad under the full PCB footprint — VHB foam tape for Buck #1, silicone thermal pad for Buck #2); secondary is 1 zip-tie per buck
    through both floor slots, over the module — EXCEPT Buck #1 (XH-M249,
    blind round 6), which has NO tie slots: the module has no mounting
    holes, so its secondary retention is the printed cradle
    (p.BUCK1_CRADLE_*: north/south wall segments + east end wall; no lip is
    modeled). Blind round 7 (Major M1): the cradle walls
    are part of exo_lower_tub (cad/src/exo_chassis.py) — they are NOT built
    in this reference compound any more, so the tub walls and this compound
    can never duplicate each other. This compound keeps only the pad,
    PCB, inductor and caps, for the interference check. Which buck this is comes
    from `label` ("Buck1_*" = XH-M249 with cradle, no tie slots) — the call
    site is exo_chassis.py, out of scope for the round-6 Buck #1 worker.
    The floor slots are zip-tie slots, NOT mounting-hole positions (real
    module hole positions are unverified). Because Buck #2's north/south
    zip-tie slots sit 2.5 mm OUTSIDE the PCB ends (Y = -22.5 and +27.5),
    its 2.0 mm silicone thermal pad stays a solid uncut 20 x 45 mm rectangle.
    Tie lane: the strap runs along Y at X = 105.5 (8.0 mm west of Buck #2
    centre), staying in the clear lane beside the modelled 12 x 12 mm
    centre inductor and Ø8 mm caps (0.75 mm clear of the inductor). Verify
    the real module's inductor position on hardware - if wider or off-centre,
    adjust the slot X coordinate.
    """
    cx, cy = center_xy
    sx, sy, sz = size_xyz
    z_pcb = z_deck_top + 2.0
    parts: list[b3d.Shape] = []
    is_buck1 = label.startswith("Buck1")  # XH-M249: cradle, no tie slots

    with b3d.BuildPart() as bp_pad:
        with b3d.BuildSketch(b3d.Plane.XY.offset(z_deck_top)):
            with b3d.Locations((cx, cy)):
                b3d.Rectangle(sx, sy)
        b3d.extrude(amount=2.0)
    pad_name = f"{label}_silicone_thermal_pad" if not is_buck1 else f"{label}_silicone_pad"
    parts.append(_color_part(bp_pad.part, pad_name, (0.85, 0.85, 0.80)))

    pcb = b3d.Pos(cx, cy, z_pcb + 0.8) * b3d.Box(sx, sy, 1.6)
    parts.append(_color_part(pcb, f"{label}_pcb", (0.12, 0.45, 0.48) if is_buck1 else (0.08, 0.32, 0.58)))
    z_top = z_pcb + 1.6

    if is_buck1:
        # XH-M249 (65.0 x 27.7 mm at (52.5, 8.15), output WEST X=20.0, input EAST X=85.0):
        # 2-pin 5V output screw terminal on -Y side (Y = -5.35..+4.65 -> exits straight west through the
        # 11.7 mm clear corridor between left/right PA2.0-6P encoder plugs at Y = +/-5.85!); USB-A port
        # on +Y side (unused; do NOT plug a straight USB-A plug into the encoder-plug zone).
        term_out = b3d.Pos(cx - sx / 2.0 + 3.75, cy - 8.5, z_top + 4.25) * b3d.Box(7.5, 10.0, 8.5)
        usb_out = b3d.Pos(cx - sx / 2.0 + 7.0, cy + 5.5, z_top + 3.5) * b3d.Box(14.0, 14.4, 7.0)
        cap_out = b3d.Pos(cx - 13.5, cy, z_top + 4.25) * b3d.Cylinder(radius=4.0, height=8.5)
        coil = b3d.Pos(cx + 1.5, cy, z_top + 4.5) * b3d.Box(12.0, 12.0, 9.0)
        cap_in = b3d.Pos(cx + 15.5, cy, z_top + 4.25) * b3d.Cylinder(radius=4.0, height=8.5)
        term_in = b3d.Pos(cx + sx / 2.0 - 5.0, cy, z_top + 4.5) * b3d.Box(10.0, 22.0, 9.0)
        parts.extend([
            _color_part(usb_out, f"{label}_usb_a", (0.76, 0.78, 0.80)),
            _color_part(term_out, f"{label}_term_out", (0.14, 0.55, 0.24)),
            _color_part(cap_out, f"{label}_cap_out", (0.12, 0.20, 0.35)),
            _color_part(coil, f"{label}_inductor", (0.24, 0.24, 0.28)),
            _color_part(cap_in, f"{label}_cap_in", (0.12, 0.20, 0.35)),
            _color_part(term_in, f"{label}_term_in", (0.18, 0.19, 0.22)),
        ])
    else:
        # True asymmetric VOKTTA LM2596S 3A Adjustable (21.0 x 43.5 mm rotated 90 deg CW at (113.5, 2.5):
        # IN at +Y north, OUT at -Y south; crosswise waist at Y = +8.5 has only flat SS34 + LM2596S IC <= 4.5 mm):
        cap_in = b3d.Pos(cx - 5.5, cy + 15.3, z_top + 5.1) * b3d.Cylinder(radius=4.15, height=10.2)
        ss34 = b3d.Pos(cx - 6.0, cy + 6.0, z_top + 1.25) * b3d.Box(3.5, 5.2, 2.5)
        ic = b3d.Pos(cx + 3.5, cy + 7.0, z_top + 2.25) * b3d.Box(9.5, 10.2, 4.5)
        coil = b3d.Pos(cx - 3.5, cy - 6.0, z_top + 3.6) * b3d.Box(12.0, 12.0, 7.2)
        trimpot = b3d.Pos(cx + 7.8, cy - 3.0, z_top + 5.6) * b3d.Box(5.0, 9.6, 11.2)
        cap_out = b3d.Pos(cx + 5.3, cy - 16.0, z_top + 5.1) * b3d.Cylinder(radius=4.15, height=10.2)
        parts.extend([
            _color_part(cap_in, f"{label}_cap_in_100uF", (0.72, 0.74, 0.78)),
            _color_part(ss34, f"{label}_ss34_diode", (0.16, 0.16, 0.18)),
            _color_part(ic, f"{label}_lm2596s_ic", (0.16, 0.16, 0.18)),
            _color_part(coil, f"{label}_inductor_470", (0.24, 0.24, 0.28)),
            _color_part(trimpot, f"{label}_trimpot_3296w", (0.10, 0.42, 0.78)),
            _color_part(cap_out, f"{label}_cap_out_220uF", (0.72, 0.74, 0.78)),
        ])

    return b3d.Compound(label=label, children=parts)


def make_jetson_nano_2gb(z_deck_top: float) -> b3d.Compound:
    """NVIDIA Jetson Nano 2GB (P3542 carrier + P3448 module + heatsink + ports) on 3 mm M2.5 standoffs."""
    x0 = p.JETSON_X_MIN                               # 18.0 mm
    z_pcb = z_deck_top + p.JETSON_STANDOFF_H          # 105.0 mm (102.0 deck top + 3.0 standoff)
    parts: list[b3d.Shape] = []

    for jx in p.JETSON_SLOT_XS:
        for sy in (-1.0, 1.0):
            st = b3d.Pos(jx, sy * p.JETSON_SLOT_Y_MID, z_deck_top + p.JETSON_STANDOFF_H / 2.0) * b3d.Cylinder(
                radius=2.5, height=p.JETSON_STANDOFF_H
            )
            parts.append(_color_part(st, "jetson_standoff", (0.82, 0.68, 0.26)))

    # 4x M2.5 hex nuts under the deck (blind round 4 minor): the studs pass
    # through the 3.0 mm deck floor; the nuts (5.0 mm A/F, 2.0 mm thick,
    # Z 97..99) sit 2.5 mm above the LM18200 heatsink tops (94.5) at the
    # (80, +/-43) positions - static fastener vs static heatsink, guarded
    # as Jetson_nut_to_LMD_heatsink_Z in build_all.py. Bore is modelled
    # (dia 2.7, M25_HOLE_D) like the NO.1 anchor nuts in exo_chassis.py.
    for jx in p.JETSON_SLOT_XS:
        for sy in (-1.0, 1.0):
            with b3d.BuildPart() as bp_nut:
                # Nut top at the deck-floor BOTTOM (z_deck_top - FLOOR_T =
                # 99.0), not the deck top: Z 97..99. (The first round-4
                # build put them at Z 93..95 with the old 92.0 deck-floor
                # bottom, inside the floor: 61.21 mm^3.)
                with b3d.BuildSketch(b3d.Plane.XY.offset(z_deck_top - p.EXO_FLOOR_T - p.JETSON_NUT_T)):
                    with b3d.Locations((jx, sy * p.JETSON_SLOT_Y_MID)):
                        b3d.RegularPolygon(radius=p.JETSON_NUT_AF / math.sqrt(3.0), side_count=6)
                        b3d.Circle(radius=p.M25_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
                b3d.extrude(amount=p.JETSON_NUT_T)
            parts.append(_color_part(bp_nut.part, "jetson_m25_nut", (0.82, 0.68, 0.26)))

    # 4x M2.5 male studs under the standoffs (blind round 13, AGY C10b):
    # dia 2.5 mm, JETSON_STUD_L = 5.0 mm, hanging from the standoff body
    # at the deck top (Z 102.0) down through the 3.0 mm deck floor and the
    # nut bore (dia 2.7, 0.1 mm radial clearance, no overlap) to Z 97.0 -
    # 2.50 mm above the LM18200 heatsink tops (94.5), same clearance as
    # the nuts. A standard 6.0 mm stud would reach Z 96.0, 1.5 mm above the
    # heatsinks — it fits now (round 30 dropped the deck 3.0 mm), but 5.0 mm
    # stays the modelled length and the buy spec. Guarded as
    # Jetson_stud_to_LMD_heatsink_Z in build_all.py.
    for jx in p.JETSON_SLOT_XS:
        for sy in (-1.0, 1.0):
            stud = b3d.Pos(jx, sy * p.JETSON_SLOT_Y_MID, z_deck_top - p.JETSON_STUD_L / 2.0) * b3d.Cylinder(
                radius=2.5 / 2.0, height=p.JETSON_STUD_L
            )
            parts.append(_color_part(stud, "jetson_m25_stud", (0.82, 0.68, 0.26)))

    # 80 x 100 x 1.6 mm carrier board (X in [18, 98], Y in [-50, +50])
    carrier = b3d.Pos(x0 + 40.0, 0.0, z_pcb + 0.8) * b3d.Box(80.0, 100.0, 1.6)
    parts.append(_color_part(carrier, "jetson_p3542_pcb", (0.08, 0.38, 0.16)))

    # P3448 SO-DIMM module PCB + black finned heatsink (top at Z = 133.5 mm; 2.0 mm clear of crown floor at 135.5 mm — OPT-A spec §2.4, thermal provisional)
    mod_pcb = b3d.Pos(x0 + 45.0, 0.0, z_pcb + 6.0) * b3d.Box(45.0, 69.6, 1.6)
    parts.append(_color_part(mod_pcb, "jetson_p3448_module", (0.10, 0.42, 0.18)))

    # Round 14, R13 m1: heatsink moved 0.5 mm east (X 39.5..97.5, was
    # 39..97 in round 13) - the round-13 position face-touched the RJ45
    # jack (X ..39.0) with 0.0 mm margin and no measurement backs it, so
    # a 0.5 mm larger / offset real heatsink would clash again. Now 0.5 mm
    # clear of the RJ45 east face (39.0) and 0.5 mm inside the carrier
    # east edge (98.0). Margin, not face-touch.
    heatsink = b3d.Pos(x0 + 50.5, 0.0, z_pcb + 17.75) * b3d.Box(58.0, 40.0, 21.5)
    parts.append(_color_part(heatsink, "jetson_heatsink", (0.12, 0.12, 0.14)))

    # Rear -X I/O edge ports along X = x0..x0+21
    rj45 = b3d.Pos(x0 + 10.5, -14.0, z_pcb + 8.6) * b3d.Box(21.0, 16.0, 14.0)
    usb2_stack = b3d.Pos(x0 + 8.0, 8.0, z_pcb + 8.6) * b3d.Box(16.0, 14.0, 14.0)
    usb3 = b3d.Pos(x0 + 8.0, 26.0, z_pcb + 5.6) * b3d.Box(16.0, 13.5, 8.0)
    # Round 14, R13 m1: HDMI moved 0.5 mm north (Y 33.5..48.5, was
    # 33..48 in round 13) - the round-13 position was only 0.25 mm clear
    # of the J9 USB 3.0 jack (Y ..32.75) with no measurement backing it.
    # Now 0.75 mm clear of the J9 jack and 1.5 mm inside the carrier
    # north edge (Y 50.0). Margin, not face-touch.
    hdmi = b3d.Pos(x0 + 6.0, 41.0, z_pcb + 4.8) * b3d.Box(12.0, 15.0, 6.4)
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
    z_plat_bot = z_mount + p.LIDAR_LEG_H            # 163.0 mm (138.0 + 25.0)
    z_plat_top = z_plat_bot + 5.5                   # 168.5 mm
    z_pcb_bot = z_mount + 5.5                       # 143.5 mm
    z_pcb_top = z_pcb_bot + 1.6                     # 145.1 mm
    z_turret_top = z_mount + 55.0                   # 193.0 mm (scan center = 187.0 mm = LIDAR_SCAN_Z)
    parts: list[b3d.Shape] = []

    # 1. 4x Black hex M2.5 standoff legs (Z = 138.0..163.0 mm, OPT-A) + assumed
    # male M2.5 studs (blind round 5, minor m4): dia 2.5 mm, 5.0 mm long
    # (p.LIDAR_LEG_STUD_L) below each leg, through the 2.5 mm crown floor (OPT-A)
    # (dia-2.7 crown holes: 0.1 mm radial clearance, no overlap) + a 2.0 mm
    # nut under the crown. ASSUMED male-female legs - the factory legs'
    # thread ends are unconfirmed; if the real legs are female-female,
    # the studs do not exist and M2.5x8 screws go up from below the crown
    # instead (see docs/ASSEMBLY.md). OPT-A: stud bottoms (Z = 133.0 =
    # LIDAR_BASE_Z - 5.0) sit 0.5 mm BELOW the Jetson heatsink top plane
    # (133.5) and clear it in plan (legs at (86, +/-28) / (16, +/-20),
    # heatsink X 39.5..97.5, Y +/-20; min plan gap 6.75 mm) — guarded as
    # plan+Z in build_all.py (OPT-A spec §3; the spec's "130.5" used the
    # crown bottom as the datum, the stud hangs from the crown top).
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

    # 2. Exact smooth teardrop fixed platform (96.74 x 70.28 mm, Z = 163.0..168.5 mm) + 4x top screw heads
    plat_face = _make_rplidar_hull(35.14, 5.5, 4.5, 16.10)
    with b3d.BuildPart() as bp_plat:
        with b3d.BuildSketch(b3d.Plane.XY.offset(z_plat_bot)):
            b3d.add(plat_face)
        b3d.extrude(amount=5.5)
    parts.append(_color_part(bp_plat.part, "rplidar_a1m8_r5_teardrop", (0.17, 0.19, 0.22)))

    for idx, (lx, ly) in enumerate(p.LIDAR_RISER_HOLES):
        scr = b3d.Pos(lx, ly, z_plat_top + 0.3) * b3d.Cylinder(radius=2.0, height=0.6)
        parts.append(_color_part(scr, f"rplidar_a1m8_r5_screw_{idx}", (0.10, 0.11, 0.13)))

    # 3. Full-width black RoboPeak underside main PCB (Z = 143.5..145.1 mm) with motor cutout, 4x leg holes & downward 7-pin.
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

    _hx, _hy = p.LIDAR_HDR7_CENTER
    _hsx, _hsy, _hsz = p.LIDAR_HDR7_SIZE
    hdr7 = b3d.Pos(_hx, _hy, z_pcb_bot - _hsz / 2.0) * b3d.Box(_hsx, _hsy, _hsz)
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
    z_win = z_mount + 49.0                          # 187.0 mm window center = LIDAR_SCAN_Z (138.0 + 49.0); window Z in [182.0, 192.0]
    turret = (
        b3d.Pos(p.LIDAR_CX, 0.0, z_plat_top)
        * b3d.Cylinder(radius=32.2, height=skirt_h, align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.MIN))
    ) + (
        b3d.Pos(p.LIDAR_CX, 0.0, z_plat_top + skirt_h)
        * b3d.Cylinder(radius=35.0, height=drum_h, align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.MIN))
    )
    # Inner optical cavity (top at 195.0 mm, leaving only 0.5 mm top shell - reference model only, not printed; do not thin further)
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
    # through its CSI arch (Z 105.5..105.9), down to Z 103.0..103.4, west under
    # the Jetson carrier (1.6 mm below its PCB bottom), north at X = 68.0,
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
    # B: west run under the Jetson carrier (X 74..108, Z 103.0..103.4)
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
    # D: rise outboard of the carrier +Y edge (Y 50.5..54.0, Z 103.4..110.2)
    ffc_rise = b3d.Pos(
        p.FFC_NORTH_X, 52.25, (p.FFC_RUN_Z_TOP + p.FFC_J5_Z_TOP) / 2.0
    ) * b3d.Box(_nx1 - _nx0, 3.5, p.FFC_J5_Z_TOP - p.FFC_RUN_Z_TOP)
    # E: into J5 from its +Y face (Y 49.0..54.0, Z 109.8..110.2)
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

    Pointing rearward (-X) from J10 (Z_port = 118.0 mm) with its 5 dBi whip tilted 90 deg vertically (+Z):
    hinge sits at X = -22.5 mm (12.5 mm behind exo_lidar_crown X_min -10.0 mm, 10.0 mm inside
    -32.5 mm rear tires; dongle body rear at -17.0 mm is 7.0 mm behind the crown).
    Rear LiDAR shadow ~6.4 deg: ant_dist = hypot(58.0 - (-22.5), 0 - 8.0) = 80.9 mm,
    antenna radius at scan plane ~4.5 mm, 2*asin(4.5/80.9) = 6.4 deg.
    """
    parts: list[b3d.Shape] = []
    z_port = z_deck_top + p.JETSON_STANDOFF_H + p.T2U_PORT_Z_OFFSET   # 118.0 mm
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

    # 3. Tapered vertical 5 dBi antenna whip + rounded cap (top at Z = 284.4 mm)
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
    NOTE: 38.0 mm PCB length caliper-measured by Liam 2026-11-30; total length with the +X JST connector
    protrusion is 40.1 mm (caliper 2026-12-01, blind round 6), so the 40.0 mm tray gives 0.0 mm
    total-length clearance — the 2.1 mm protrusion passes through the tray's already-open east end
    (Y 31.7..46.7 band), pocket NOT widened. The black 40.1 x 35.4 mm RoboPeak board is NOT used.

    7-pin 1.25 mm Molex PicoBlade socket faces +X toward RPLIDAR; Micro-USB faces -X toward Jetson J10
    LOWER via the right-angle adapter + cable envelope (make_stc_usb_adapter_cable, blind round 2 finding 4).
    """
    cx, cy = p.STC_ADAPTER_CX, p.STC_ADAPTER_CY
    z_pcb = z_crown_top + p.STC_ADAPTER_STANDOFF_H       # 139.5 mm
    z_pcb_top = z_pcb + p.STC_ADAPTER_PCB_T              # 141.1 mm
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
    # +X JST connector protrusion past the PCB edge (blind round 6): the 7-pin JST
    # socket overhangs the PCB +X edge by 2.1 mm (total board length 40.1 mm),
    # X 31.05..34.1 — it passes through the tray's open east end, no pocket
    # widening. See params.py STC_CONNECTOR_CUTOUT_*.
    jst_over = b3d.Pos(cx + 19.575, cy, z_pcb_top + 2.1) * b3d.Box(3.05, 11.75, 4.2)
    parts.append(_color_part(jst_over, "stc_a0317_jst_overhang", (0.93, 0.92, 0.88)))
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
    the crown (plug Z 130.0..137.0, OPT-A); the cable then runs under the
    crown (Z 132.5..135.0) west at Y = 26.5, south at X = 6.0, up through
    the rear crown slot (6.0, 0.0), east on the crown top (Z 138.5..141.0)
    to X = 38.0, north to Y = 39.2,
    then west into the STC JST +X face (ribbon modelled to the JST face
    X = 34.1). The cable does NOT return through the 7-pin slot (the header
    takes 20 of its 28 mm). 4.0 mm wide x 2.5 mm thick keepout throughout.
    """
    hw = p.HARNESS_HALF_W
    zt_under = (p.HARNESS_Z_UNDER_BOT + p.HARNESS_Z_UNDER_TOP) / 2.0
    ht_under = p.HARNESS_Z_UNDER_TOP - p.HARNESS_Z_UNDER_BOT
    zt_top = (p.HARNESS_Z_TOP_BOT + p.HARNESS_Z_TOP_TOP) / 2.0
    ht_top = p.HARNESS_Z_TOP_TOP - p.HARNESS_Z_TOP_BOT
    parts: list[b3d.Shape] = []
    # Plug housing mating the header from below (Z 130.0..137.0, OPT-A; was 132.5..139.5)
    plug = b3d.Pos(
        p.LIDAR_HDR7_CENTER[0],
        p.LIDAR_PLUG_CENTER_Y,
        (p.LIDAR_PLUG_Z_BOT + p.LIDAR_PLUG_Z_BOT + p.LIDAR_PLUG_SIZE[2]) / 2.0,
    ) * b3d.Box(p.LIDAR_PLUG_SIZE[0], p.LIDAR_PLUG_SIZE[1], p.LIDAR_PLUG_SIZE[2])
    parts.append(_color_part(plug, "lidar_harness_plug_7pin", (0.94, 0.94, 0.92)))
    # Under-crown west run (X 6.0..50.8, Y 24.5..28.5)
    west = b3d.Pos((6.0 + p.LIDAR_HDR7_CENTER[0]) / 2.0, p.HARNESS_WEST_Y, zt_under) * b3d.Box(
        p.LIDAR_HDR7_CENTER[0] - 6.0, 2.0 * hw, ht_under
    )
    parts.append(_color_part(west, "lidar_harness_west", (0.20, 0.20, 0.22)))
    # Under-crown south run (X 4.0..8.0, Y 0..26.5)
    south = b3d.Pos(6.0, p.HARNESS_WEST_Y / 2.0, zt_under) * b3d.Box(
        2.0 * hw, p.HARNESS_WEST_Y, ht_under
    )
    parts.append(_color_part(south, "lidar_harness_south", (0.20, 0.20, 0.22)))
    # Rise through the rear crown slot (X 4.0..8.0, Y -2.0..2.0, Z 132.5..141.0, OPT-A)
    rise = b3d.Pos(6.0, 0.0, (p.HARNESS_Z_UNDER_BOT + p.HARNESS_Z_TOP_TOP) / 2.0) * b3d.Box(
        2.0 * hw, 2.0 * hw, p.HARNESS_Z_TOP_TOP - p.HARNESS_Z_UNDER_BOT
    )
    parts.append(_color_part(rise, "lidar_harness_rise", (0.20, 0.20, 0.22)))
    # On-crown east run (X 6.0..38.0, Y -2.0..2.0, Z 138.5..141.0, OPT-A)
    east = b3d.Pos((6.0 + p.HARNESS_NORTH_X) / 2.0, 0.0, zt_top) * b3d.Box(
        p.HARNESS_NORTH_X - 6.0, 2.0 * hw, ht_top
    )
    parts.append(_color_part(east, "lidar_harness_east", (0.20, 0.20, 0.22)))
    # On-crown north run (X 36.0..40.0, Y 0..39.2, Z 138.5..141.0, OPT-A)
    north = b3d.Pos(p.HARNESS_NORTH_X, p.HARNESS_JST_Y / 2.0, zt_top) * b3d.Box(
        2.0 * hw, p.HARNESS_JST_Y, ht_top
    )
    parts.append(_color_part(north, "lidar_harness_north", (0.20, 0.20, 0.22)))
    # Rise into the STC JST +X face (Y 39.2; JST face X = 34.1)
    _jst_z_top = p.LIDAR_BASE_Z + 6.0
    jst_rise = b3d.Pos(35.65, p.HARNESS_JST_Y, (p.HARNESS_Z_TOP_BOT + _jst_z_top) / 2.0) * b3d.Box(
        3.1, 2.0 * hw, _jst_z_top - p.HARNESS_Z_TOP_BOT
    )
    parts.append(_color_part(jst_rise, "lidar_harness_jst_rise", (0.20, 0.20, 0.22)))
    return b3d.Compound(label="RPLIDAR_7pin_harness", children=parts)


def _box(x0: float, x1: float, y0: float, y1: float, z0: float, z1: float, label: str, rgb: tuple[float, float, float]) -> b3d.Shape:
    """Axis-aligned keepout box from corner ranges (cable-envelope helper)."""
    return _color_part(
        b3d.Pos((x0 + x1) / 2.0, (y0 + y1) / 2.0, (z0 + z1) / 2.0) * b3d.Box(x1 - x0, y1 - y0, z1 - z0),
        label,
        rgb,
    )


def make_stc_usb_adapter_cable() -> b3d.Compound:
    """Slim down-angle USB-A M/F adapter in Jetson J10 LOWER + STC Micro-USB cable envelope (blind round 2, finding 4; round 13, AGY C4).

    A straight USB-A plug in J10 lower collides ~1.2 mm with the T2U body
    above it, and a centred right-angle plug (overmold Z ~106..114)
    collides ~3.0 mm, so the STC lead uses a slim DOWN-ANGLE adapter whose
    7.8 x 12.0 x 6.0 mm housing sits down-offset at Z 104..110 (OPT-A: 1.0 mm
    below the T2U body, resting on the J2 cable top at 104.0 — provisional,
    spec §5.1): cable exits rearward (-X) from the socket on the
    adapter's -X face at Z ~104, runs west under the T2U (Z 105..109,
    2.0 mm below the dongle body, 3.0 mm above the deck), then rises
    through the deck rear slot (7.5, -8.5) and the crown cable slot
    (6.0, 0.0) to the crown top (Z 138.0). The final crown-top leg to
    the STC Micro-USB is
    modelled (blind round 4, Major 6 - was "dressed by hand and NOT
    modelled"): west under the LiDAR motor-disc PCB, north west of the
    7-pin harness rise, east jog south of the STC tray wall, up through
    the tray south-wall zip-tie gap to Z 145.5..148.0, west over the STC PCB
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
    # Crown-top final leg (blind round 4, Major 6): riser top Z 138.5 to the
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
    Micro-USB -> Jetson J9 USB 3.0; MPU9250 I2C (SDA/SCL + VCC/GND) ->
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
        ("trunk_servo_south_out", p.SERVO_CABLE_SOUTH_OUT),
        ("trunk_servo_east", p.SERVO_CABLE_EAST),
        ("trunk_servo_jog", p.SERVO_CABLE_JOG),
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
    """Motor power-wire envelope, LMD M1-/M1+ -> RS365 motors (blind round 2, finding 5).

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
        parts.append(_box(fx0, fx1, my0, my1, p.MOTOR_WIRE_FANOUT_Z_BOT, p.MOTOR_WIRE_FANOUT_Z_TOP,
                          f"motor_wire_fanout_{side}", (0.85, 0.55, 0.10)))
    cx0, cx1, cy0, cy1 = p.MOTOR_WIRE_CENTER
    parts.append(_box(cx0, cx1, cy0, cy1, p.MOTOR_WIRE_Z_BOT, p.MOTOR_WIRE_Z_TOP,
                      "motor_wire_centreline", (0.85, 0.55, 0.10)))
    parts.append(_box(*p.MOTOR_WIRE_RISE, "motor_wire_rise", (0.85, 0.55, 0.10)))
    return b3d.Compound(label="Motor_wire_routing", children=parts)


def make_power_distribution_12v() -> b3d.Compound:
    """12 V power-distribution keepout envelopes (direct 15 A E-TEN1021 toggle-switch route)."""
    parts: list[b3d.Shape] = []
    for name, t in (
        ("pwr_batt_to_xt30", p.PWR_BATT_XT30),
        ("pwr_xt30_drop", p.PWR_XT30_DROP),
        ("pwr_xt30_fuse_west", p.PWR_XT30_FUSE_WEST),
        ("pwr_fuse_north", p.PWR_FUSE_NORTH),
        ("pwr_switch_in", p.PWR_SWITCH_IN),
        ("pwr_switch_in_lug", p.PWR_SWITCH_IN_LUG),
        ("pwr_switch_out", p.PWR_SWITCH_OUT),
        ("pwr_switch_out_lug", p.PWR_SWITCH_OUT_LUG),
        ("pwr_switch_south", p.PWR_SWITCH_SOUTH),
        ("pwr_above_batt_corridor", p.PWR_ABOVE_BATT),
        ("pwr_front_slot_rise", p.PWR_FRONT_SLOT_RISE),
        ("pwr_tub_top_east_jog", p.PWR_DECK_EAST_JOG),
        ("pwr_spine", p.PWR_SPINE),
        ("pwr_left_vcc", p.PWR_LEFT_VCC),
        ("pwr_right_vcc", p.PWR_RIGHT_VCC),
        ("pwr_buck1_in", p.PWR_BUCK1_IN),
        ("pwr_buck2_riser", p.PWR_BUCK2_RISER),
        ("pwr_buck2_over", p.PWR_BUCK2_OVER),
        ("pwr_buck2_jog", p.PWR_BUCK2_JOG),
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
    z_ctr = z_tub_bot - p.DC5521_JACK_D / 2.0 - p.DC5521_DROP_BELOW_FLOOR  # 50.75 mm (top 56.0, flush with tub floor)
    cx = p.DC5521_JACK_CX                           # 64.5 mm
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
    """Amass XT30 discharge connector, mated pair (REFERENCE model, 10.2 x 20.0 x 5.2 mm at (76.0, -48.0), Z 50.8..56.0)."""
    cx, cy = p.XT30_CENTER
    cz = p.XT30_Z_CENTER
    housing = b3d.Pos(cx, cy, cz) * b3d.Box(p.XT30_SIZE_X, p.XT30_SIZE_Y, p.XT30_SIZE_Z)
    parts: list[b3d.Shape] = [_color_part(housing, "xt30_mated_pair", (0.95, 0.80, 0.10))]
    # Mating seam + two contact positions (5.0 mm pitch) as surface detail only.
    seam = b3d.Pos(cx, cy, cz) * b3d.Box(p.XT30_SIZE_X + 0.2, 0.6, p.XT30_SIZE_Z)  # Round 13, C2: Z flush with the housing (was SIZE_Z + 0.2, which would poke 0.1 mm into the tub floor now the top is flush at 56.0)
    parts.append(_color_part(seam, "xt30_mating_seam", (0.75, 0.60, 0.05)))
    return b3d.Compound(label="XT30_Discharge_Connector_REFERENCE", children=parts)


def make_fuse_holder_10a() -> b3d.Compound:
    """10 A inline MINI blade fuse holder on the -Y wing at (50.2, -59.5), Z 42.0..56.0."""
    cx, cy = p.FUSE_HOLDER_CENTER
    cz = p.FUSE_HOLDER_Z_CENTER
    sx, sy, sz = p.FUSE_HOLDER_SIZE
    parts: list[b3d.Shape] = []
    body = b3d.Pos(cx, cy, cz + 1.0) * b3d.Box(sx, sy, sz - 2.0)
    parts.append(_color_part(body, "fuse_holder_10a_body", (0.85, 0.15, 0.15)))
    cap = b3d.Pos(cx, cy, cz - sz / 2.0 + 1.0) * b3d.Box(sx, sy, 2.0)
    parts.append(_color_part(cap, "fuse_holder_10a_cap", (0.65, 0.10, 0.10)))
    return b3d.Compound(label="Fuse_Holder_10A_MINI_REFERENCE", children=parts)


def make_ziptie_keepouts_dict() -> dict[str, b3d.Compound]:
    """Localized nylon zip-tie strap & locking-head keepout envelopes (4.4 x 4.4 x 4.5 mm heads).

    Parameterized from EXO_LOWER_Z_BOT/TOP & EXO_CROWN_Z_BOT/TOP so Z-stack
    updates stay synchronized automatically.
    """
    rgb = (0.16, 0.17, 0.19)
    l_bot = p.EXO_LOWER_Z_BOT
    l_top = p.EXO_LOWER_Z_TOP
    c_bot = p.EXO_CROWN_Z_BOT
    c_top = p.EXO_CROWN_Z_TOP
    return {
        "ziptie_wing": b3d.Compound(
            label="ziptie_wing",
            children=[
                _box(59.8, 69.2, -67.7, -65.3, l_top + 0.05, l_top + 1.25, "zt_dc5521_top", rgb),
                _box(62.3, 66.7, -68.7, -64.3, l_bot - 15.2, l_bot - 10.7, "zt_dc5521_head_bot", rgb),
                _box(43.3, 45.7, -68.2, -63.8, l_top + 0.05, l_top + 1.25, "zt_fuse_w_top", rgb),
                _box(42.3, 46.7, -68.2, -63.8, l_bot - 18.7, l_bot - 14.2, "zt_fuse_w_head_bot", rgb),
                _box(52.2, 54.6, -68.2, -63.8, l_top + 0.05, l_top + 1.25, "zt_fuse_e_top", rgb),
                _box(51.2, 55.6, -68.2, -63.8, l_bot - 18.7, l_bot - 14.2, "zt_fuse_e_head_bot", rgb),
                _box(70.2, 80.7, -49.2, -46.8, l_top + 0.05, l_top + 1.25, "zt_xt30_top", rgb),
                _box(70.2, 80.7, -49.2, -46.8, l_bot - 6.6, l_bot - 5.4, "zt_xt30_bot", rgb),
                _box(73.3, 77.7, -50.2, -45.8, l_bot - 10.0, l_bot - 5.5, "zt_xt30_head_bot", rgb),
            ],
        ),
        "ziptie_buck1": b3d.Compound(
            label="ziptie_buck1",
            children=[
                _box(28.8, 31.2, -6.8, 23.1, l_top + 10.65, l_top + 11.85, "zt_buck1_top", rgb),
                _box(27.8, 32.2, 22.1, 26.5, l_bot - 5.0, l_bot - 0.5, "zt_buck1_head_under", rgb),
            ],
        ),
        "ziptie_buck2": b3d.Compound(
            label="ziptie_buck2",
            children=[
                # Crosswise X-axis strap across cool encapsulated CD127 470 inductor (Y = -8.4..-6.0, near COM):
                # 10.4 mm south of hot LM2596S IC (heatsink-ready), 0.70 mm south of 3296W trimpot, 0.95 mm north of
                # cap_out, >28 mm from IN+/IN- solder pads; drops via EXO_TUB_FRONT_SLOT (X = 99.0..100.2) & wraps X = 126.5.
                _box(99.0, 127.75, -8.4, -6.0, l_top + 10.85, l_top + 12.05, "zt_buck2_top", rgb),
                _box(126.55, 127.75, -8.4, -6.0, l_bot - 1.2, l_top + 12.05, "zt_buck2_east_wrap", rgb),
                _box(99.0, 100.2, -8.4, -6.0, l_bot - 1.2, l_top + 12.05, "zt_buck2_slot_drop", rgb),
                _box(99.0, 127.75, -8.4, -6.0, l_bot - 1.2, l_bot - 0.05, "zt_buck2_bot", rgb),
                _box(112.0, 116.4, -9.4, -5.0, l_bot - 5.0, l_bot - 0.5, "zt_buck2_head_under", rgb),
            ],
        ),
        "ziptie_stc": b3d.Compound(
            label="ziptie_stc",
            children=[
                _box(11.8, 14.2, 28.7, 49.7, c_top + 4.05, c_top + 5.25, "zt_stc_top", rgb),
                _box(10.8, 15.2, 48.7, 53.1, c_bot - 4.7, c_bot - 0.2, "zt_stc_head_under_crown", rgb),
            ],
        ),
    }
