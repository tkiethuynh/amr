"""Raspberry Pi 2 Model B reference model for the AMR v2 Pi 2 variant.

Parallel variant — the Jetson model in ``cad/src/electronics.py`` is NOT
modified. This module mirrors ``make_jetson_nano_2gb`` in structure (PCB +
standoffs + under-deck nuts/studs + port envelopes) so the variant build
can run the same interference / clearance checks against it.

Verified: board 85 x 56 x 1.6 mm, holes 58 x 49 mm M2.5, centre (52, 0),
PCB bottom Z 106.0 (4.0 mm standoffs on the 102.0 deck top — same Z as
the Jetson PCB bottom, so the whole Z-stack above the deck is unchanged).
PROVISIONAL: every port/chip envelope (see params_pi2.py).
"""

from __future__ import annotations

import math

import build123d as b3d

from cad.src import params as p
from cad.src.stock_chassis import _color_part

from params_pi2 import PI2_CENTER, PI2_MOUNT_HOLES, PI2_STANDOFF_H
import params_pi2 as pp


def _box(env: tuple[float, float, float, float, float, float]) -> b3d.Solid:
    """Axis-aligned box from an (x0, x1, y0, y1, z0, z1) envelope."""
    x0, x1, y0, y1, z0, z1 = env
    return b3d.Pos((x0 + x1) / 2.0, (y0 + y1) / 2.0, (z0 + z1) / 2.0) * b3d.Box(
        x1 - x0, y1 - y0, z1 - z0
    )


def make_raspberry_pi2(z_deck_top: float = 102.0) -> b3d.Compound:
    """Raspberry Pi 2 Model B (85 x 56 mm) on 4 mm M2.5 standoffs.

    X-long, centre (52, 0): PCB X 9.5..94.5, Y -28..+28, Z 106.0..107.6.
    """
    z_pcb = z_deck_top + PI2_STANDOFF_H  # 106.0
    parts: list[b3d.Shape] = []

    # 4x M2.5 brass standoffs (r 2.5, H 4.0 — same buy spec as Jetson).
    for hx, hy in PI2_MOUNT_HOLES:
        st = b3d.Pos(hx, hy, z_deck_top + PI2_STANDOFF_H / 2.0) * b3d.Cylinder(
            radius=2.5, height=PI2_STANDOFF_H
        )
        parts.append(_color_part(st, "pi2_standoff", (0.82, 0.68, 0.26)))

    # 4x M2.5 hex nuts under the deck (5.0 mm A/F, 2.0 mm thick, Z 97..99)
    # + 4x M2.5 male studs (dia 2.5, L 5.0, Z 97..102) — same scheme as
    # make_jetson_nano_2gb, same clearances to the tub contents below.
    for hx, hy in PI2_MOUNT_HOLES:
        with b3d.BuildPart() as bp_nut:
            with b3d.BuildSketch(
                b3d.Plane.XY.offset(z_deck_top - p.EXO_FLOOR_T - pp.PI2_NUT_T)
            ):
                with b3d.Locations((hx, hy)):
                    b3d.RegularPolygon(
                        radius=pp.PI2_NUT_AF / math.sqrt(3.0), side_count=6
                    )
                    b3d.Circle(radius=p.M25_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
            b3d.extrude(amount=pp.PI2_NUT_T)
        parts.append(_color_part(bp_nut.part, "pi2_m25_nut", (0.82, 0.68, 0.26)))
        stud = b3d.Pos(hx, hy, z_deck_top - pp.PI2_STUD_L / 2.0) * b3d.Cylinder(
            radius=2.5 / 2.0, height=pp.PI2_STUD_L
        )
        parts.append(_color_part(stud, "pi2_m25_stud", (0.82, 0.68, 0.26)))

    # 85 x 56 x 1.6 mm PCB, centre (52, 0).
    cx, cy = PI2_CENTER
    pcb = b3d.Pos(cx, cy, z_pcb + pp.PI2_PCB_T / 2.0) * b3d.Box(
        pp.PI2_BOARD_L_X, pp.PI2_BOARD_W_Y, pp.PI2_PCB_T
    )
    parts.append(_color_part(pcb, "pi2_pcb", (0.08, 0.38, 0.16)))

    # Chips + ports (ALL PROVISIONAL envelopes — see params_pi2.py).
    # Blind review R1: east/north edges are single merged keepout
    # envelopes (per-connector X splits are unverified); RAM is on the
    # UNDERSIDE of the PCB, in the 4 mm standoff gap.
    for env, lbl, rgb in (
        (pp.PI2_SOC_ENV, "pi2_bcm2836_soc", (0.12, 0.12, 0.14)),
        (pp.PI2_RAM_ENV, "pi2_lpddr2_1gb_underside", (0.20, 0.20, 0.22)),
        (pp.PI2_EAST_EDGE_ENV, "pi2_east_usb_eth_keepout", (0.74, 0.76, 0.80)),
        (pp.PI2_MICROUSB_ENV, "pi2_microusb_power", (0.76, 0.78, 0.82)),
        (pp.PI2_HDMI_ENV, "pi2_hdmi", (0.72, 0.74, 0.78)),
        (pp.PI2_AUDIO_ENV, "pi2_audio_35mm", (0.72, 0.74, 0.78)),
        (pp.PI2_NORTH_EDGE_ENV, "pi2_north_gpio_csi_dsi_keepout", (0.14, 0.14, 0.16)),
    ):
        parts.append(_color_part(_box(env), lbl, rgb))

    return b3d.Compound(label="Raspberry_Pi2_Model_B", children=parts)


def make_pi2_wifi_dongle_nano() -> b3d.Compound:
    """PROVISIONAL generic nano WiFi dongle in the upper east USB port.

    19 x 12 x 7 mm, X 94.5..113.5, Y +8..+20, Z 107..114. Model NOT
    confirmed on hand — envelope only, for clearance checking against the
    camera-mount base (top Z 105.0, 2.0 mm below) and its wall (X >= 132.5).
    The Jetson T2U Plus is explicitly NOT used here.
    NOTE (blind review R1 m5): the dongle envelope overlaps the east-edge
    keepout envelope by design — it plugs INTO a USB port. That overlap
    is intentional and is NOT checked as an interference.
    """
    part = _box(pp.PI2_WIFI_ENV)
    return b3d.Compound(
        label="pi2_wifi_nano_dongle_PROVISIONAL",
        children=[_color_part(part, "pi2_wifi_dongle", (0.18, 0.42, 0.82))],
    )


def make_pi2_power_plug() -> b3d.Compound:
    """PROVISIONAL micro-USB power plug at the Pi 2 west face.

    X 2..9.5, Y -21..-15, Z 106.5..109. Cable drops to Buck #1 via the
    deck rear cable-trunk slot (X 2..13, Y -25.5..+8.5).
    """
    part = _box(pp.PI2_POWER_PLUG_ENV)
    return b3d.Compound(
        label="pi2_microusb_plug_PROVISIONAL",
        children=[_color_part(part, "pi2_power_plug", (0.76, 0.78, 0.82))],
    )


"""NOTE (blind review R1 m1): the LMD heatsink keepouts used to live here
as a dead function (imported but never called). They are gone: the build
derives the heatsink rectangles from base params instead, so there is
exactly one source for those numbers.
"""
