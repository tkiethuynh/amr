"""Pi 2 variant upper deck for the AMR v2 exo-cage.

Parallel variant — ``cad/src/exo_chassis.py`` is NOT modified. This is a
copy of ``make_exo_upper_deck`` (same outline, pillars, gussets, insert
pockets, cooling slots, rear slot, relief windows, camera bay) with ONE
change: the Jetson Nano M2.5 Y-adjustment slots are replaced by 4x dia-2.7
M2.5 clearance holes at the Pi 2 mounting positions (23/81, +/-24.5).

Everything else is identical by construction, so the deck still prints
flat at Z = 0 on a Bambu Lab A1 mini (149 x 121 x 38.5 mm) and the tub /
crown / LiDAR stack above and below it is unchanged: turret top 195.5,
scan plane 189.5.
"""

from __future__ import annotations

import build123d as b3d

from cad.src import params as p
from cad.src.exo_chassis import _subtract_slot, _x_gusset
from cad.src.stock_chassis import _color_part

import params_pi2 as pp


def make_exo_upper_deck_pi2(z_offset: float = 0.0) -> b3d.Part:
    """Level 2 compact exo-deck, Pi 2 variant (149.0 x 121.0 x 38.5 mm)."""
    t = p.EXO_FLOOR_T
    h_pillar = p.EXO_UPPER_PILLAR_H
    with b3d.BuildPart() as bp:
        # 1. Flat 3.0 mm compact Pi 2 & camera base deck
        with b3d.BuildSketch():
            b3d.Polygon(p.EXO_UPPER_OUTLINE_PTS, align=None)
            b3d.fillet(b3d.vertices(), radius=3.0)

            # 4x M3 lower-pillar mount holes (unchanged from Jetson deck)
            with b3d.Locations(*p.EXO_LOWER_TO_UPPER_BOLTS):
                b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)

            # Pi 2 Model B M2.5 mounting holes (REPLACES the Jetson slots):
            # (23, +/-24.5) and (81, +/-24.5), dia 2.7 mm. Centre (52, 0)
            # keeps the east holes 3.65 mm clear of the (91, 0) relief slot
            # and the west holes 8.65 mm clear of the rear trunk slot; all
            # four holes clear the cooling slots (X 40..76).
            with b3d.Locations(*pp.PI2_MOUNT_HOLES):
                b3d.Circle(radius=pp.PI2_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)

            # Dual underside cooling vents, rear cable trunk slot & weight-relief windows
            # (unchanged from Jetson deck)
            for slot in p.EXO_UPPER_COOLING_SLOTS:
                _subtract_slot(*slot)
            _subtract_slot(*p.EXO_UPPER_REAR_SLOT)
            for sy in (-1.0, 1.0):
                _subtract_slot(51.0, sy * 48.0, 38.0, 10.0, 3.0)
            _subtract_slot(91.0, 0.0, 10.0, 56.0, 3.0)
            _subtract_slot(119.0, 0.0, 10.0, 28.0, 3.0)

            # Universal forward camera bay (Pi Camera V2 today -> RealSense D435i later)
            # (unchanged from Jetson deck)
            with b3d.Locations(*p.CAM_BAY_REAR_M3, *p.CAM_BAY_FRONT_M3):
                b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
            with b3d.Locations(p.CAM_BAY_TRIPOD_HOLE):
                b3d.Circle(radius=p.TRIPOD_1_4_20_D / 2.0, mode=b3d.Mode.SUBTRACT)
            _subtract_slot(*p.CAM_FFC_SLOT)
        b3d.extrude(amount=t)

        # 2. 4x Sculpted Roof Exo-Pillars (Z_local = 3.0..38.5 mm -> Z_world = 102.0..137.5 mm)
        # (unchanged from Jetson deck)
        with b3d.BuildSketch(b3d.Plane.XY.offset(t)):
            for rx, ry in p.EXO_UPPER_TO_CROWN_BOLTS:
                with b3d.Locations((rx, ry)):
                    b3d.RectangleRounded(8.0, 8.0, 1.5)
        b3d.extrude(amount=h_pillar)

        # 3. 45-deg longitudinal exo-roof gussets outboard of the compute board
        # (|Y| = 55.5, open side bay X = 22..77) (unchanged from Jetson deck)
        for sy in (-1.0, 1.0):
            b3d.add(_x_gusset(sy * 55.5, 3.6, 22.0, 8.0, t, 14.0))
            b3d.add(_x_gusset(sy * 55.5, 3.6, 77.0, 91.0, t, 14.0))

        # 4. Re-cut roof pillar M3 bolt bores cleanly (unchanged)
        with b3d.BuildSketch():
            with b3d.Locations(*p.EXO_UPPER_TO_CROWN_BOLTS):
                b3d.Circle(radius=p.M3_HOLE_D / 2.0)
        b3d.extrude(amount=t + h_pillar + 1.0, mode=b3d.Mode.SUBTRACT)

        # 4b. Brass M3 heat-set insert pockets (unchanged)
        with b3d.BuildSketch():
            with b3d.Locations(*p.EXO_UPPER_TO_CROWN_BOLTS):
                b3d.Circle(radius=p.STACK_INSERT_BORE_D / 2.0)
        b3d.extrude(amount=8.0, mode=b3d.Mode.SUBTRACT)

        # 4c. 45-deg chamfer rings over the four insert-pocket ceilings (unchanged)
        with b3d.Locations(*[(bx, by, 8.0) for bx, by in p.EXO_UPPER_TO_CROWN_BOLTS]):
            b3d.Cone(
                bottom_radius=p.STACK_INSERT_BORE_D / 2.0,
                top_radius=0.0,
                height=2.0,
                align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.MIN),
                mode=b3d.Mode.SUBTRACT,
            )

    part = bp.part
    if z_offset != 0.0:
        part = b3d.Pos(0.0, 0.0, z_offset) * part
    return _color_part(part, "exo_upper_deck_pi2_petg", (0.06, 0.68, 0.66))
