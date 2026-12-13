"""3D-printable PETG camera brackets for exo_upper_deck nose (Pi Cam V2 & RealSense D435i).

Both brackets bolt onto the same universal exo_upper_deck forward camera bay without reprinting the deck,
and both print flat at Z = 0.0 without supports via 45-deg self-supporting arches and teardrops.
"""

from __future__ import annotations

import math

import build123d as b3d

from . import params as p
from .stock_chassis import _color_part


def _horizontal_teardrop_x(cx_min: float, length_x: float, cy: float, cz: float, radius: float) -> b3d.Part:
    """Build a self-supporting 45-deg teardrop cylinder along +X (apex pointing +Z)."""
    yz_plane = b3d.Plane(origin=(cx_min, cy, cz), x_dir=(0, 1, 0), z_dir=(1, 0, 0))
    sq2 = math.sqrt(2.0)
    with b3d.BuildPart() as bp:
        with b3d.BuildSketch(yz_plane):
            b3d.Circle(radius=radius)
            b3d.Polygon(
                [
                    (0.0, radius * sq2),
                    (-radius / sq2, radius / sq2),
                    (radius / sq2, radius / sq2),
                ],
                align=None,
            )
        b3d.extrude(amount=length_x)
    return bp.part


def make_camera_v2_mount(z_offset: float = 0.0) -> b3d.Part:
    """Support-free cyber-orange PETG L-bracket mounting RPi Camera V2 onto exo_upper_deck nose."""
    wall_x0 = p.PICAM_MOUNT_X_WALL                      # 132.5 mm
    wall_t = 3.0                                        # X in [132.5, 135.5]
    base_x0 = 108.0
    base_x1 = wall_x0 + wall_t                          # 135.5 mm
    base_half_y = 28.0
    wall_half_y = p.PICAM_WALL_HALF_Y
    wall_h = p.PICAM_PCB_Z_BOT_LOCAL + p.PICAM_PCB_H + 1.64   # 31.5 mm -> Z_world = 133.5 mm (102.0 + 31.5, < 137.5 crown)

    with b3d.BuildPart() as bp:
        # 1. Flat 3.0 mm base flange bolted to CAM_BAY_REAR_M3 & CAM_BAY_FRONT_M3
        with b3d.BuildSketch():
            with b3d.Locations(((base_x0 + base_x1) / 2.0, 0.0)):
                b3d.RectangleRounded(base_x1 - base_x0, 2.0 * base_half_y, 2.5)
            with b3d.Locations(*p.CAM_BAY_REAR_M3, *p.CAM_BAY_FRONT_M3):
                b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
            with b3d.Locations(p.CAM_BAY_TRIPOD_HOLE):
                b3d.Circle(radius=p.TRIPOD_1_4_20_D / 2.0, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=3.0)

        # 2. Upright camera faceplate at X in [132.5, 135.5]
        with b3d.BuildSketch(b3d.Plane.XY.offset(3.0)):
            with b3d.Locations((wall_x0 + wall_t / 2.0, 0.0)):
                b3d.Rectangle(wall_t, 2.0 * wall_half_y)
        b3d.extrude(amount=wall_h - 3.0)

        # 3. 2x 45-deg triangular side gussets (inside +/-14.2 faceplate, lowered for M2 nut-driver clearance)
        for sy in (-1.0, 1.0):
            y_hi = p.PICAM_WALL_HALF_Y if sy > 0 else -(p.PICAM_WALL_HALF_Y - 2.7)
            gus_plane = b3d.Plane(origin=(0.0, y_hi, 0.0), x_dir=(1, 0, 0), z_dir=(0, -1, 0))
            with b3d.BuildSketch(gus_plane):
                b3d.Polygon(
                    [
                        (wall_x0 - (p.PICAM_GUSSET_Z_TOP - 3.0), 3.0),
                        (wall_x0, 3.0),
                        (wall_x0, p.PICAM_GUSSET_Z_TOP),
                    ],
                    align=None,
                )
            b3d.extrude(amount=2.7)

    part = bp.part

    # 4x M2 Pi Camera V2 horizontal teardrop bores (blind round 3 minor):
    # Y +/-PICAM_M2_Y, Z PICAM_M2_Z_LOW / PICAM_M2_Z_HIGH above the PCB
    # bottom - the 3.68 mm offset from the PCB centre is real (holes are
    # referenced to the top edge, see params.py PICAM_M2_*).
    z_m2_low = p.PICAM_PCB_Z_BOT_LOCAL + p.PICAM_M2_Z_LOW
    z_m2_high = p.PICAM_PCB_Z_BOT_LOCAL + p.PICAM_M2_Z_HIGH
    for sy in (-p.PICAM_M2_Y, p.PICAM_M2_Y):
        for hz in (z_m2_low, z_m2_high):
            part = part - _horizontal_teardrop_x(wall_x0 - 0.5, wall_t + 1.0, sy, hz, p.M2_HOLE_D / 2.0)

    # Phi 10.5 mm teardrop lens relief window behind sensor center
    z_lens = p.PICAM_PCB_Z_BOT_LOCAL + 14.40
    part = part - _horizontal_teardrop_x(wall_x0 - 0.5, wall_t + 1.0, 0.0, z_lens, 5.25)

    # Self-supporting 45-deg gabled CSI ribbon arch (2.65 mm web below Phi10.5 lens window)
    yz_plane = b3d.Plane(origin=(wall_x0 - 0.5, 0.0, 0.0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))
    with b3d.BuildPart() as bp_arch:
        with b3d.BuildSketch(yz_plane):
            b3d.Polygon(
                [(-9.5, 2.5), (9.5, 2.5), (9.5, 5.0), (2.0, 12.5), (-2.0, 12.5), (-9.5, 5.0)],
                align=None,
            )
        b3d.extrude(amount=wall_t + 1.0)
    part = part - bp_arch.part

    if z_offset != 0.0:
        part = b3d.Pos(0.0, 0.0, z_offset) * part
    return _color_part(part, "camera_v2_mount_petg", (0.26, 0.78, 0.26))


def make_realsense_d435i_mount(z_offset: float = 0.0) -> b3d.Part:
    """Support-free PETG rear anti-rotation brace for Intel RealSense D435i on exo_upper_deck nose.

    Rear M3 holes (blind round 3 minor): 2x M3 at Y +/-22.5, Z_local 12.5,
    M3 x 5 through the 3.0 mm wall = 2.0 mm engagement - matches the Intel
    RealSense D400 Series datasheet (Fig. 10-9): two M3 threaded holes,
    45.0 mm apart, max screw insertion 3.0 mm. Do NOT use a longer screw.
    The 1/4"-20 tripod hole at X 131.0 sits 12.5 mm east of this base
    (X 108.0..118.5), so the tripod stack is the 3.0 mm deck floor ONLY
    (blind round 3, Major 5) - see params.py D435_TRIPOD_*.
    """
    base_x0 = 108.0
    wall_x0 = p.D435_X_BACK - 3.0                       # 115.5 mm
    wall_x1 = p.D435_X_BACK                             # 118.5 mm
    half_y = 28.5
    wall_h = 19.5                                       # Z_world = 102.0..121.5 (rear M3 at Z_local = 12.5)

    with b3d.BuildPart() as bp:
        with b3d.BuildSketch():
            with b3d.Locations(((base_x0 + wall_x1) / 2.0, 0.0)):
                b3d.RectangleRounded(wall_x1 - base_x0, 2.0 * half_y, 2.0)
            with b3d.Locations(*p.CAM_BAY_REAR_M3):
                b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=3.0)

        with b3d.BuildSketch(b3d.Plane.XY.offset(3.0)):
            with b3d.Locations(((wall_x0 + wall_x1) / 2.0, 0.0)):
                b3d.Rectangle(3.0, 2.0 * half_y)
        b3d.extrude(amount=wall_h - 3.0)

        for yc in (-14.5, 0.0, 14.5):
            gus_plane = b3d.Plane(origin=(0.0, yc + 1.5, 0.0), x_dir=(1, 0, 0), z_dir=(0, -1, 0))
            with b3d.BuildSketch(gus_plane):
                b3d.Polygon(
                    [(wall_x0 - 6.0, 3.0), (wall_x0, 3.0), (wall_x0, 9.0)],
                    align=None,
                )
            b3d.extrude(amount=3.0)

    part = bp.part
    for sy in (-22.5, 22.5):
        part = part - _horizontal_teardrop_x(wall_x0 - 0.5, 4.0, sy, 12.5, p.M3_HOLE_D / 2.0)

    if z_offset != 0.0:
        part = b3d.Pos(0.0, 0.0, z_offset) * part
    return _color_part(part, "realsense_d435i_mount_petg", (0.68, 0.24, 0.84))
