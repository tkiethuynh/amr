"""3D-printable PETG side cradle for TP-Link Archer T2U Plus AC600 Wi-Fi USB adapter.

Bolts onto Deck 2's right (-Y) margin at WIFI_MOUNT_HOLES [(91, -46.5), (117, -46.5)] with a
clearance notch around the (+103, -44) Deck 2 -> Deck 3 M3 standoff. Prints flat at Z = 0
with zero supports on a Bambu Lab A1 mini (180 x 180 mm) bed.
"""

from __future__ import annotations

import build123d as b3d

from . import params as p
from .stock_chassis import _color_part


def make_wifi_t2u_mount(z_offset: float = 0.0) -> b3d.Part:
    """Support-free PETG Deck 2 side cradle holding TP-Link Archer T2U Plus horizontally (-Y)."""
    x0 = 84.0
    x1 = p.T2U_BODY_X0 + p.T2U_BODY_LEN_X + 2.7   # 130.7 mm (leaves 0.2 mm slip ahead of body + 2.5 mm stop)
    y_in_base = -42.5
    y_wall_in_outer = -52.5                       # Inner cradle wall: Y in [-55.0, -52.5] (clear of Deck 2 -52)
    y_wall_in_inner = -55.0
    y_wall_out_inner = -73.4                      # Outer cradle wall: Y in [-75.9, -73.4] (18.4 mm pocket)
    y_wall_out_outer = -75.9
    base_t = 3.0
    side_wall_h = 12.5                            # Total height Z = 15.5 mm
    stop_wall_h = 6.0                             # Front stop low enough to clear top antenna hinge (Z = 17)

    with b3d.BuildPart() as bp:
        # 1. Flat 3.0 mm mounting flange + cradle floor (prints flat at Z = 0)
        with b3d.BuildSketch():
            with b3d.Locations(((x0 + x1) / 2.0, (y_in_base + y_wall_out_outer) / 2.0)):
                b3d.RectangleRounded(x1 - x0, y_in_base - y_wall_out_outer, 2.0)
            # Clear (+103, -44) Deck 2->3 M3 standoff (OD 6 mm -> R=4.5 relief opening to +Y edge)
            with b3d.Locations((103.0, -45.0)):
                b3d.RectangleRounded(9.0, 7.0, 2.0, mode=b3d.Mode.SUBTRACT)
            # 2x M3 Deck 2 mounting holes
            with b3d.Locations(*p.WIFI_MOUNT_HOLES):
                b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
            # 2x internal floor zip-tie retention slots (>= 1.5 mm clear of cradle walls)
            for zx in (96.0, 116.0):
                for zy in (-57.75, -70.65):
                    with b3d.Locations((zx, zy)):
                        b3d.RectangleRounded(4.5, 2.5, 0.5, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=base_t)

        # 2. Inner & outer U-cradle side walls (Z = 3.0..15.5 mm)
        with b3d.BuildSketch(b3d.Plane.XY.offset(base_t)):
            with b3d.Locations(((x0 + x1) / 2.0, (y_wall_in_inner + y_wall_in_outer) / 2.0)):
                b3d.Rectangle(x1 - x0, y_wall_in_outer - y_wall_in_inner)
            with b3d.Locations(((x0 + x1) / 2.0, (y_wall_out_outer + y_wall_out_inner) / 2.0)):
                b3d.Rectangle(x1 - x0, y_wall_out_inner - y_wall_out_outer)
        b3d.extrude(amount=side_wall_h)

        # 3. Front retention stop tab (X in [128.2, 130.7], Z = 3.0..9.0 mm, below top hinge)
        with b3d.BuildSketch(b3d.Plane.XY.offset(base_t)):
            with b3d.Locations(((x1 - 2.5 + x1) / 2.0, (y_wall_out_inner + y_wall_in_inner) / 2.0)):
                b3d.Rectangle(2.5, y_wall_in_inner - y_wall_out_inner)
        b3d.extrude(amount=stop_wall_h)

    part = bp.part
    if z_offset != 0.0:
        part = b3d.Pos(0.0, 0.0, z_offset) * part
    return _color_part(part, "wifi_t2u_mount_petg", (0.24, 0.58, 0.42))
