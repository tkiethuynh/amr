"""3D-printable PETG camera brackets for Deck 2 (current Pi Cam V2 & future RealSense D435i).

Both brackets bolt onto the same universal Deck 2 camera bay without reprinting Deck 2, and
both are designed with 45-deg self-supporting arches/gussets to print flat at Z = 0 without supports.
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
    """Support-free PETG L-bracket mounting Raspberry Pi Camera V2 onto Deck 2 universal camera bay."""
    wall_x0 = p.PICAM_MOUNT_X_WALL                # 127.5 mm
    wall_t = 3.0                                  # X in [127.5, 130.5]
    base_x0 = 98.0
    base_x1 = wall_x0 + wall_t                    # 130.5 mm
    base_half_y = 28.0
    wall_half_y = 16.0
    wall_h = p.PICAM_PCB_Z_BOT_LOCAL + p.PICAM_PCB_H + 2.14   # 33.0 mm -> world Z_max = 145.0 mm (< 152 Deck 3)

    with b3d.BuildPart() as bp:
        # 1. Flat 3.0 mm base flange bolted to CAM_BAY_REAR_M3 & CAM_BAY_FRONT_M3
        with b3d.BuildSketch():
            with b3d.Locations(((base_x0 + base_x1) / 2.0, 0.0)):
                b3d.RectangleRounded(base_x1 - base_x0, 2.0 * base_half_y, 2.5)
            with b3d.Locations(*p.CAM_BAY_REAR_M3, *p.CAM_BAY_FRONT_M3):
                b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
            with b3d.Locations(p.CAM_BAY_TRIPOD_HOLE):
                b3d.Circle(radius=5.0, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=3.0)

        # 2. Upright camera faceplate at X in [127.5, 130.5]
        with b3d.BuildSketch(b3d.Plane.XY.offset(3.0)):
            with b3d.Locations((wall_x0 + wall_t / 2.0, 0.0)):
                b3d.Rectangle(wall_t, 2.0 * wall_half_y)
        b3d.extrude(amount=wall_h - 3.0)

        # 3. 2x 45-deg triangular side gussets (Y in [+/-11.5, +/-14.2], clear of M2 nuts & front M3 heads)
        for sy in (-1.0, 1.0):
            y_hi = 14.2 if sy > 0 else -11.5
            gus_plane = b3d.Plane(origin=(0.0, y_hi, 0.0), x_dir=(1, 0, 0), z_dir=(0, -1, 0))
            with b3d.BuildSketch(gus_plane):
                b3d.Polygon(
                    [(wall_x0 - 10.0, 3.0), (wall_x0, 3.0), (wall_x0, 13.0)],
                    align=None,
                )
            b3d.extrude(amount=2.7)

    part = bp.part

    # Subtract 4x M2 Pi Camera V2 horizontal holes (45-deg teardrops for crisp droop-free bores)
    z_m2_low = p.PICAM_PCB_Z_BOT_LOCAL + 9.362
    z_m2_high = p.PICAM_PCB_Z_BOT_LOCAL + 21.862
    for sy in (-10.5, 10.5):
        for hz in (z_m2_low, z_m2_high):
            part = part - _horizontal_teardrop_x(wall_x0 - 0.5, wall_t + 1.0, sy, hz, p.M2_HOLE_D / 2.0)

    # Subtract Phi10.5 mm teardrop lens relief window behind sensor center
    z_lens = p.PICAM_PCB_Z_BOT_LOCAL + 14.40
    part = part - _horizontal_teardrop_x(wall_x0 - 0.5, wall_t + 1.0, 0.0, z_lens, 5.25)

    # Subtract self-supporting 45-deg gabled CSI ribbon pass-through arch (min roof angle = 45 deg)
    yz_plane = b3d.Plane(origin=(wall_x0 - 0.5, 0.0, 0.0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))
    with b3d.BuildPart() as bp_arch:
        with b3d.BuildSketch(yz_plane):
            b3d.Polygon(
                [(-9.5, 2.5), (9.5, 2.5), (9.5, 5.0), (0.0, 14.5), (-9.5, 5.0)],
                align=None,
            )
        b3d.extrude(amount=wall_t + 1.0)
    part = part - bp_arch.part

    if z_offset != 0.0:
        part = b3d.Pos(0.0, 0.0, z_offset) * part
    return _color_part(part, "camera_v2_mount_petg", (0.95, 0.62, 0.22))


def make_realsense_d435i_mount(z_offset: float = 0.0) -> b3d.Part:
    """Support-free PETG rear anti-rotation brace for Intel RealSense D435i on Deck 2.

    Mounts onto Deck 2 CAM_BAY_REAR_M3 (103, +/-22.5) and pins the D435i rear M3 inserts
    (45.0 mm pitch) with 2x M3 x 5 mm screws while a 1/4"-20 bolt anchors the bottom socket.
    """
    base_x0 = 98.0
    wall_x0 = p.D435_X_BACK - 3.0                 # 107.0 mm
    wall_x1 = p.D435_X_BACK                       # 110.0 mm
    half_y = 28.5
    wall_h = 19.5                                 # World Z = 112..131.5 (rear M3 bosses at Z_local = 12.5)

    with b3d.BuildPart() as bp:
        # 1. Flat 3.0 mm rearward base foot bolted to CAM_BAY_REAR_M3
        with b3d.BuildSketch():
            with b3d.Locations(((base_x0 + wall_x1) / 2.0, 0.0)):
                b3d.RectangleRounded(wall_x1 - base_x0, 2.0 * half_y, 2.0)
            with b3d.Locations(*p.CAM_BAY_REAR_M3):
                b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=3.0)

        # 2. Upright rear brace flange at X in [107.0, 110.0]
        with b3d.BuildSketch(b3d.Plane.XY.offset(3.0)):
            with b3d.Locations(((wall_x0 + wall_x1) / 2.0, 0.0)):
                b3d.Rectangle(3.0, 2.0 * half_y)
        b3d.extrude(amount=wall_h - 3.0)

        # 3. 3x 45-deg rear stiffening gussets (clear of +/-22.5 M3 screw heads & rear bores)
        for yc in (-14.5, 0.0, 14.5):
            gus_plane = b3d.Plane(origin=(0.0, yc + 1.5, 0.0), x_dir=(1, 0, 0), z_dir=(0, -1, 0))
            with b3d.BuildSketch(gus_plane):
                b3d.Polygon(
                    [(wall_x0 - 8.0, 3.0), (wall_x0, 3.0), (wall_x0, 11.0)],
                    align=None,
                )
            b3d.extrude(amount=3.0)

    part = bp.part
    # Subtract 2x horizontal M3 teardrop bores at (Y = +/-22.5, Z_local = 12.5) matching D435i rear pitch
    for sy in (-22.5, 22.5):
        part = part - _horizontal_teardrop_x(wall_x0 - 0.5, 4.0, sy, 12.5, p.M3_HOLE_D / 2.0)

    if z_offset != 0.0:
        part = b3d.Pos(0.0, 0.0, z_offset) * part
    return _color_part(part, "realsense_d435i_mount_petg", (0.28, 0.64, 0.88))
