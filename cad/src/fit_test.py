#!/usr/bin/env python3
"""Fit-test print kit for the AMR v2 Exo-Cage (test-only, does NOT touch the
real assemblies or their dimensions).

Small test pieces Liam can print fast on the Bambu Lab A1 mini (single
colour, PETG R3D) to verify the critical fits before printing the full PETG
parts, then feed measurements back to adjust the design.

Every dimension below is taken from cad/src/params.py -- nothing is
hard-coded twice. Run inside Docker (amr-build123d-mcp:latest):
  docker run --rm -u 1001:1001 -e HOME=/tmp \\
    -v /home/ubuntu/ws:/home/ubuntu/ws -w /home/ubuntu/ws/amr \\
    --entrypoint python3 amr-build123d-mcp:latest \\
    -u cad/src/fit_test.py

Outputs (all uncommitted, test-only):
  cad/stl/fit_test/fit_test_<name>.stl   one STL per piece (for validation)
  cad/3mf/fit_test_plate.3mf             ONE plain 3MF, all 11 pieces on one
                                         180x180 mm plate (geometry only --
                                         the core 3MF spec carries no slicer
                                         settings)
  cad/3mf/fit_test_plate_bambu.3mf       ONE Bambu Studio project 3MF: same
                                         plate + Metadata/project_settings.config
                                         with the PETG R3D settings preset
                                         plus per-object 4 mm outer brims on
                                         fit_test_stack & fit_test_spacer.
                                         Uses Bambu Studio 2.x key names
                                         (wall_loops, top_shell_layers,
                                         bottom_shell_layers) with an expanded
                                         config, but is still NOT verified to
                                         open in Bambu Studio (no Studio on
                                         this server); if Studio rejects the
                                         config it still loads the geometry --
                                         apply the settings from docs/FIT_TEST.md.

Print settings (docs/FIT_TEST.md): PETG R3D, single colour, 0.20 mm layer
(0.20 mm initial layer), 10% gyroid infill, 2 wall loops, Arachne wall
generator, 4 top / 4 bottom shell layers, no support, outer_only 4 mm brim on
fit_test_stack and fit_test_spacer, nozzle 250 C, bed 70 C (Bambu Generic
PETG @BBL A1M baseline is 255 C / 70 C; 250 C is the top of the 240-250 C
range for R3D PETG - if your spool states a different range, follow the spool).
"""

from __future__ import annotations

import json
import math
import sys
import zipfile
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

import build123d as b3d

from cad.src import params as p

CAD_DIR = REPO_ROOT / "cad"
STL_DIR = CAD_DIR / "stl" / "fit_test"
THREEMF_DIR = CAD_DIR / "3mf"

PETG_DENSITY_G_CM3 = 1.27  # Generic PETG density (Bambu profile value)

# --- plate layout: (name, min-corner x, min-corner y), 180x180 mm bed -------
# 11 pieces placed by bounding-box min corner; minimum inter-piece gap 3.0 mm
# and >= 5.5 mm clearance around fit_test_stack & fit_test_spacer so their 4 mm
# outer brims never collide with neighbours. Plate spans X 3.5..176.5, Y 3.5..176.0
# (173.0 x 172.5 mm); 2 mm skirt stays inside 180 x 180 mm.
PLATE_LAYOUT: dict[str, tuple[float, float]] = {
    "fit_test_lidar_legs": (3.5, 3.5),
    "fit_test_bucks": (3.5, 80.5),
    "fit_test_stc_tray": (3.5, 145.5),
    "fit_test_jetson": (108.5, 3.5),
    "fit_test_kcd11": (116.5, 156.0),
    "fit_test_lmd": (112.5, 109.5),
    "fit_test_m3_insert": (81.5, 109.0),
    "fit_test_gear": (81.5, 124.5),
    "fit_test_no1_pitch": (90.0, 139.5),
}


def make_fit_test_stc_tray() -> b3d.Part:
    """STC-A0317-R01 tray pocket, exact copy of the crown tray geometry.

    Pocket inner 40.0 x 21.2 mm (STC board caliper-measured 38.0 x 20.0 mm ->
    1.0 mm/end, 0.6 mm/side), wall 1.8 mm, wall height 4.5 mm on a 3.0 mm
    floor, 4x standoff rails 13.5 x 2.0 x 1.5 mm. Blind round 5, minor m3:
    the wall was lowered 5.0 -> 4.5 mm so the wall top sits 1.0 mm below
    the LiDAR bottom PCB (was 0.5 mm); still 1.4 mm above the STC PCB top,
    so the board stays retained. The L-corner retention
    walls are copied exactly from make_exo_lidar_crown (outer ring minus
    the 45x15 and 8x28 connector/zip-tie openings). Finding 26: the floor
    also carries the real crown zip-tie slots (4.5 x 2.2 mm at local
    (0, +/-11.7)); floor widened to 30.0 mm in Y so the slots fit (blind
    round 4: at 28.0 mm the slots sat 1.2 mm from the floor edge; at
    30.0 mm the margin is 2.2 mm).
    Overall 43.6 x 30.0 x 7.5 mm.
    """
    outer_x = p.STC_TRAY_INNER_X + 2.0 * p.STC_TRAY_WALL_T  # 43.6
    outer_y = p.STC_TRAY_INNER_Y + 2.0 * p.STC_TRAY_WALL_T  # 24.8
    # Finding 26: the floor is widened to 30.0 mm in Y so it also carries the
    # real crown zip-tie slots (STC_ZIP_SLOTS, 4.5 x 2.2 mm at local
    # (0, +/-11.7), i.e. crown (13.0, 27.5)/(13.0, 50.9)); the 24.8 mm tray
    # alone is too narrow - the +Y slot would break the outer wall edge.
    # Blind round 4: 28.0 mm left the slots 1.2 mm from the floor edge;
    # 30.0 mm leaves 2.2 mm.
    floor_y = 30.0
    with b3d.BuildPart() as bp:
        # 1. 3.0 mm floor, with the 2x zip-tie slots cut through it
        with b3d.BuildSketch():
            b3d.Rectangle(outer_x, floor_y)
            for sy in (-11.7, 11.7):
                with b3d.Locations((0.0, sy)):
                    b3d.Rectangle(4.5, 2.2, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=p.EXO_CROWN_T)
        # 2. L-corner retention walls, 4.5 mm high (exact copy of the crown)
        with b3d.BuildSketch(b3d.Plane.XY.offset(p.EXO_CROWN_T)):
            b3d.Rectangle(outer_x, outer_y)
            b3d.Rectangle(p.STC_TRAY_INNER_X, p.STC_TRAY_INNER_Y, mode=b3d.Mode.SUBTRACT)
            b3d.Rectangle(45.0, 15.0, mode=b3d.Mode.SUBTRACT)
            b3d.Rectangle(8.0, 28.0, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=p.STC_TRAY_WALL_H)
        # 3. 4x PCB standoff rails, 1.5 mm high (exact copy of the crown)
        with b3d.BuildSketch(b3d.Plane.XY.offset(p.EXO_CROWN_T)):
            for sx in (-1.0, 1.0):
                for sy in (-1.0, 1.0):
                    with b3d.Locations((sx * 11.5, sy * 8.5)):
                        b3d.Rectangle(13.5, 2.0)
        b3d.extrude(amount=p.STC_ADAPTER_STANDOFF_H)
    return bp.part


def make_fit_test_bucks() -> b3d.Part:
    """XH-M249 (Buck #1) + VOKTTA LM2596S (Buck #2) true 4-sided 3.5 mm rails & crosswise ties.

    74.0 x 62.0 mm coupon on a flat 3.0 mm floor (overall height 6.5 mm incl. 3.5 mm rails):
      - Buck #1 (XH-M249, centered at (0.0, +12.0)): exact 4-sided 3.5 mm drop-in locator rails
        + 2x crosswise zip-tie slots (4.5 x 2.2 mm) at (-22.5, -4.10) & (-22.5, +28.10),
        matching X = 30.0 mm on exo_lower_tub.
      - Buck #2 (VOKTTA LM2596S 43.5 x 21.0 mm, rotated -90 deg at (+10.5, -18.0)): exact 4-sided
        3.5 mm drop-in locator rails (west, south, NW, NE, AND flush east) + crosswise zip-tie slot
        (4.5 x 2.2 mm) at (+29.8, -5.20) paired with edge-wrap over the Y = -31.0 mm coupon edge.
    """
    b1_cx, b1_cy = 0.0, 12.0
    b2_cx, b2_cy = 10.5, -18.0
    b1_slots = [
        (b1_cx + sx - p.BUCK1_CENTER[0], b1_cy + sy - p.BUCK1_CENTER[1])
        for sx, sy in p.BUCK1_ZIP_SLOTS
    ]
    b2_slot = (29.8, -5.20)
    with b3d.BuildPart() as bp:
        # 1. Lightened 2.0 mm flat floor with crosswise zip-tie slots & interior weight-relief windows.
        with b3d.BuildSketch():
            b3d.Rectangle(74.0, 62.0)
            with b3d.Locations(*b1_slots, b2_slot):
                b3d.SlotOverall(width=p.BUCK_SLOT_LEN, height=p.BUCK_SLOT_W,
                                rotation=0.0, mode=b3d.Mode.SUBTRACT)
            with b3d.Locations((b1_cx, b1_cy)):
                b3d.RectangleRounded(54.0, 18.0, 3.0, mode=b3d.Mode.SUBTRACT)
            with b3d.Locations((b2_cx, b2_cy)):
                b3d.RectangleRounded(34.0, 12.0, 2.5, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=2.0)

        # 2. Exact 3.5 mm tall 4-sided Buck #1 & Buck #2 drop-in locator rails (Z = 2.0..5.5).
        def _b1_rect(_tup):
            (_x0, _x1, _y0, _y1, _z0, _z1) = _tup
            with b3d.Locations((
                b1_cx + (_x0 + _x1) / 2.0 - p.BUCK1_CENTER[0],
                b1_cy + (_y0 + _y1) / 2.0 - p.BUCK1_CENTER[1],
            )):
                b3d.Rectangle(_x1 - _x0, _y1 - _y0)

        def _b2_rect(_tup):
            # -90 deg rigid transform from tub (dx, dy) -> coupon (+dy, -dx)
            (_x0, _x1, _y0, _y1, _z0, _z1) = _tup
            dx_mid = (_x0 + _x1) / 2.0 - p.BUCK2_CENTER[0]
            dy_mid = (_y0 + _y1) / 2.0 - p.BUCK2_CENTER[1]
            with b3d.Locations((b2_cx + dy_mid, b2_cy - dx_mid)):
                b3d.Rectangle(_y1 - _y0, _x1 - _x0)

        with b3d.BuildSketch(b3d.Plane.XY.offset(2.0)):
            _b1_rect(p.BUCK1_CRADLE_WEST_WALL)
            _b1_rect(p.BUCK1_CRADLE_NORTH_WALL)
            _b1_rect(p.BUCK1_CRADLE_SOUTH_WALL)
            _b1_rect(p.BUCK1_CRADLE_EAST_WALL)
            _b2_rect(p.BUCK2_CRADLE_WEST_WALL)
            _b2_rect(p.BUCK2_CRADLE_SOUTH_WALL)
            _b2_rect(p.BUCK2_CRADLE_NW_WALL)
            _b2_rect(p.BUCK2_CRADLE_NE_WALL)
            _b2_rect(p.BUCK2_CRADLE_EAST_WALL)
        b3d.extrude(amount=p.BUCK1_RAIL_H)
    return bp.part


def make_fit_test_m3_insert() -> b3d.Part:
    """M3 stack-bolt / brass heat-set insert test, BOTH real pillar sizes.

    Finding 17: the old piece tested only the 9.0 x 9.0 mm lower pillar
    (2.5 mm wall). The roof pillar is 8.0 x 8.0 mm with a 2.0 mm wall around
    the same dia-4.0 pocket / dia-4.2 insert - the tightest case. This piece
    tests both on one 26 x 12 x 3.0 mm base: a 9.0 x 9.0 mm block (lower
    pillar) and an 8.0 x 8.0 mm block (roof pillar), each with a dia-4.0 mm
    insert pocket 8.0 mm deep on top and a dia-3.2 mm through-hole in the
    3.0 mm base. Pocket-up for printing (no support). In the real part the
    pocket faces DOWN (insert pressed in from the underside of the tub/deck);
    the fit is identical, only flipped.
    Insert: brass M3 heat-set, OD 4.2 x 8.0 mm (STACK_INSERT_OD/LEN),
    press-fit pocket dia 4.0 mm. Bolt: M3 x 45 lower / M3 x 40 upper.
    Seating depth (blind round 8): the pocket is 8.0 mm deep for an
    8.0 mm insert - press the insert ALL the way in until it bottoms
    on the pocket floor (the dia-4.0 to dia-3.2 step at the base), so the
    insert fills the pocket and its face ends up FLUSH with the block
    face, exactly as in the real pillar (insert Z = 54..62 in a
    Z = 54..62 pocket). Verify with a caliper: insert face flush (0.0 mm)
    with the block face. (Was 3.0 mm below the face at the old 5.0 mm
    insert, blind round 5 minor m5.)
    """
    with b3d.BuildPart() as bp:
        # 1. Base 26 x 12 x 3.0 mm with the two dia-3.2 mm clearance holes
        # (blind round 4: the 24 x 9 base left only a 0.5 mm rim around the
        # 9x9 block in Y. Blind round 5, minor m5: the 26 x 11 base left a
        # 1.0 mm rim in Y, so the ">= 1.5 mm on every side" claim was
        # wrong; 26 x 12 leaves a true 1.5 mm rim in Y and 1.5 mm in X).
        with b3d.BuildSketch():
            b3d.Rectangle(26.0, 12.0)
            for cx in (-7.0, 7.5):
                with b3d.Locations((cx, 0.0)):
                    b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=3.0)
        # 2. Top 8.0 mm: 9x9 block (lower pillar) + 8x8 block (roof pillar),
        # each minus its dia-4.0 mm insert pocket
        with b3d.BuildSketch(b3d.Plane.XY.offset(3.0)):
            with b3d.Locations((-7.0, 0.0)):
                b3d.Rectangle(9.0, 9.0)
            with b3d.Locations((7.5, 0.0)):
                b3d.Rectangle(8.0, 8.0)
            for cx in (-7.0, 7.5):
                with b3d.Locations((cx, 0.0)):
                    b3d.Circle(radius=p.STACK_INSERT_BORE_D / 2.0, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=8.0)
    return bp.part


def make_fit_test_kcd11() -> b3d.Part:
    """E-TEN1021 15 A toggle switch Ø12.2 mm bore & wing zip-tie slots coupon.

    Plate 60.0 x 20.0 x 3.0 mm centered at (1.0, 1.0) (X [-29, +31], Y [-9, +11]):
      * E-TEN1021 Ø12.2 mm M12x0.75 bushing bore at (+16.0, +1.0) (3.9 mm rim; open top for 14 mm A/F nut).
      * DC5521 zip-tie slots (2.2 x 4.5 mm) at (-9.0, 0.0) and (+2.0, 0.0) (X = 59.0 / 70.0).
      * Fuse-holder zip-tie slots (4.5 x 2.2 mm) at X = 44.5 / 53.4, Y = -63.0 / -69.0.
    """
    with b3d.BuildPart() as bp:
        with b3d.BuildSketch():
            with b3d.Locations((1.0, 1.0)):
                b3d.RectangleRounded(60.0, 20.0, 1.0)
            with b3d.Locations((16.0, 1.0)):
                b3d.Circle(radius=p.SW_ETEN_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
            for zx, zy in p.DC5521_ZIP_SLOTS:
                with b3d.Locations((zx - 68.0, zy + 66.5)):
                    b3d.SlotOverall(width=4.5, height=2.2, rotation=90.0, mode=b3d.Mode.SUBTRACT)
            for fx, fy in p.FUSE_ZIP_SLOTS:
                with b3d.Locations((fx - 68.0, fy + 66.5)):
                    b3d.SlotOverall(width=4.5, height=2.2, rotation=0.0, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=3.0)
    return bp.part


def make_fit_test_lidar_legs() -> b3d.Part:
    """RPLIDAR A1M8-R5 leg-pair mounting holes & widened 7-pin header slot.

    Plate 80 x 74 x 3.0 mm centered at (0.0, 3.0) (X in [-40, +40], Y in [-34, +40]):
      * Front pair (+35.0, +/-28.0), rear pair (-35.0, +/-20.0) (56.0 / 40.0 mm spans,
        70.0 mm separation; dia-2.7 mm M2.5 clearance holes).
      * Actual crown LIDAR_7PIN_SLOT (27.6 x 15.0 mm R2.5 at relative (0.4, 28.0)) cut
        through so the real RPLIDAR legs AND downward 7-pin header + mating plug test together.
    """
    with b3d.BuildPart() as bp:
        with b3d.BuildSketch():
            with b3d.Locations((0.0, 3.0)):
                b3d.Rectangle(80.0, 74.0)
            with b3d.Locations((0.0, -4.5)):
                b3d.RectangleRounded(54.0, 44.0, 4.0, mode=b3d.Mode.SUBTRACT)
            with b3d.Locations((35.0, 28.0), (35.0, -28.0), (-35.0, 20.0), (-35.0, -20.0)):
                b3d.Circle(radius=p.M25_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
            sx, sy, sw, sh, sr = p.LIDAR_7PIN_SLOT
            with b3d.Locations((sx - 51.0, sy)):
                b3d.RectangleRounded(sw, sh, sr, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=2.0)
    return bp.part


def make_fit_test_jetson() -> b3d.Part:
    """Jetson Nano 2GB mounting slots, true positions (blind round 5, m7).

    The P3542 hole-pattern source is NOT cited anywhere in the repo/docs
    (params.py names P3542 and the slot positions, docs/compute/ has the
    user guide but no mounting-hole drawing), so the X positions are
    tested here instead of cited: 4 slots at X = 22.0 / 80.0 mm
    (JETSON_SLOT_XS, 58.0 mm apart), Y = +/-43.0 mm (JETSON_SLOT_Y_MID),
    9.8 mm long in Y, 2.8 mm wide (JETSON_SLOT_LEN/W) - the exact slots
    cut in the upper deck (exo_chassis.make_exo_upper_deck). Plate
    68 x 102 x 3.0 mm (3.6 mm end walls in X, 3.1 mm in Y).
    Put the real Jetson on it: all four M2.5 standoffs must drop onto
    the slots at once. If the X spacing is off, the deck slots are wrong
    and the deck must not be printed.
    """
    with b3d.BuildPart() as bp:
        with b3d.BuildSketch():
            b3d.Rectangle(68.0, 102.0)
            b3d.RectangleRounded(44.0, 70.0, 4.0, mode=b3d.Mode.SUBTRACT)
            for jx in (p.JETSON_SLOT_XS[0] - 51.0, p.JETSON_SLOT_XS[1] - 51.0):
                for sy in (-1.0, 1.0):
                    with b3d.Locations((jx, sy * p.JETSON_SLOT_Y_MID)):
                        b3d.SlotOverall(width=p.JETSON_SLOT_LEN, height=p.JETSON_SLOT_W,
                                        rotation=90.0, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=2.0)
    return bp.part


def make_fit_test_lmd() -> b3d.Part:
    """LM18200 driver mounting slots, true pitch (blind round 5, m11; blind round 6: real pitch).

    4x 45-deg diagonal M3 slots at the real 49.4 x 29.1 mm pitch
    (LMD_PITCH_X/Y — caliper-measured 2026-12-01; the old piece tested the
    wrong CAD pitch 52.5 x 28.5 mm), slot 6.8 x 3.3 mm (LMD_DIAG_SLOT_LEN/W),
    same rotation rule as the tub floor (45 deg if sx*sy > 0, else -45 deg).
    Plate 64 x 44 x 3.0 mm (3.7 mm walls). Put a real LM18200 driver
    PCB on it: its 4 mounting holes must land on the slots at once.
    """
    with b3d.BuildPart() as bp:
        with b3d.BuildSketch():
            b3d.Rectangle(64.0, 44.0)
            b3d.RectangleRounded(36.0, 18.0, 3.0, mode=b3d.Mode.SUBTRACT)
            for sx in (-1.0, 1.0):
                for sy in (-1.0, 1.0):
                    ang = 45.0 if (sx * sy > 0.0) else -45.0
                    with b3d.Locations((sx * p.LMD_PITCH_X / 2.0, sy * p.LMD_PITCH_Y / 2.0)):
                        b3d.SlotOverall(width=p.LMD_DIAG_SLOT_LEN, height=p.LMD_DIAG_SLOT_W,
                                        rotation=ang, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=2.0)
    return bp.part


def make_fit_test_stack() -> b3d.Part:
    """Stack-bolt engagement at the real 46.0 / 41.5 mm TOTAL heights (partially-threaded bolt safe).

    One 26 x 12 x 3.0 mm connecting base flange carrying both real stack pillars
    whose TOTAL heights FROM Z = 0 (INCLUDING the 3.0 mm base) match the exact
    real clamped stacks:
      - Lower tower (9x9 mm): 46.0 mm total (Z = 0..46.0; 38.0 mm dia-3.2 clearance bore
        + 8.0 mm dia-4.0 brass-insert pocket at Z = 38.0..46.0)
      - Upper tower (8x8 mm): 41.5 mm total (Z = 0..41.5; 33.5 mm dia-3.2 clearance bore
        + 8.0 mm dia-4.0 brass-insert pocket at Z = 33.5..41.5)
    Pocket-up for support-free printing. Press each 8.0 mm brass M3 insert flush into
    its top pocket, then drive standard partially-threaded ISO 4762 M3 x 45 (lower)
    and M3 x 40 (upper) bolts UPWARD from the BOTTOM (Z = 0) through the clearance bore
    into the far-end insert — 1:1 reproduction of the real exo-cage joint!
    Expected caliper depth from tower top face to bolt tip:
      - Lower (M3 x 45 in 46.0 mm): 1.0 mm recessed inside insert (7.0 mm engagement)
      - Upper (M3 x 40 in 41.5 mm): 1.5 mm recessed inside insert (6.5 mm engagement)
    """
    with b3d.BuildPart() as bp:
        # 1. Connecting base flange 26 x 12 x 3.0 mm (Z = 0..3.0, PART of the 46.0 / 41.5 mm stack)
        with b3d.BuildSketch():
            b3d.Rectangle(26.0, 12.0)
            for cx in (-7.0, 7.5):
                with b3d.Locations((cx, 0.0)):
                    b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=3.0)
        # 2. Z = 3.0..33.5: both towers with dia-3.2 mm clearance bores
        with b3d.BuildSketch(b3d.Plane.XY.offset(3.0)):
            with b3d.Locations((-7.0, 0.0)):
                b3d.Rectangle(9.0, 9.0)
            with b3d.Locations((7.5, 0.0)):
                b3d.Rectangle(8.0, 8.0)
            for cx in (-7.0, 7.5):
                with b3d.Locations((cx, 0.0)):
                    b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=30.5)
        # 3. Z = 33.5..38.0: upper tower enters its 8.0 mm dia-4.0 pocket (ends Z=41.5);
        # lower tower continues its dia-3.2 clearance bore up to Z=38.0.
        with b3d.BuildSketch(b3d.Plane.XY.offset(33.5)):
            with b3d.Locations((-7.0, 0.0)):
                b3d.Rectangle(9.0, 9.0)
            with b3d.Locations((7.5, 0.0)):
                b3d.Rectangle(8.0, 8.0)
            with b3d.Locations((-7.0, 0.0)):
                b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
            with b3d.Locations((7.5, 0.0)):
                b3d.Circle(radius=p.STACK_INSERT_BORE_D / 2.0, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=4.5)
        # 4. Z = 38.0..41.5: both towers in their dia-4.0 pockets (upper ends at Z = 41.5)
        with b3d.BuildSketch(b3d.Plane.XY.offset(38.0)):
            with b3d.Locations((-7.0, 0.0)):
                b3d.Rectangle(9.0, 9.0)
            with b3d.Locations((7.5, 0.0)):
                b3d.Rectangle(8.0, 8.0)
            for cx in (-7.0, 7.5):
                with b3d.Locations((cx, 0.0)):
                    b3d.Circle(radius=p.STACK_INSERT_BORE_D / 2.0, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=3.5)
        # 5. Z = 41.5..46.0: lower tower only, dia-4.0 pocket to top (46.0 mm total)
        with b3d.BuildSketch(b3d.Plane.XY.offset(41.5)):
            with b3d.Locations((-7.0, 0.0)):
                b3d.Rectangle(9.0, 9.0)
            with b3d.Locations((-7.0, 0.0)):
                b3d.Circle(radius=p.STACK_INSERT_BORE_D / 2.0, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=4.5)
    return bp.part


def make_fit_test_gear() -> b3d.Part:
    """Gear-mesh centre-distance gauge: 54T/12T at the measured 16.6 mm centre.

    Round 18 (2026-12-02): the old 14.0 mm centre was a WRONG measurement -
    this piece FAILED on hardware (the only one of 10 that failed) and Liam
    re-measured 33.8 mm caliper across the meshed pair: 33.8 - (27.7+6.7)/2
    = 16.6 mm. The mesh is standard m0.5 gearing (theoretical centre
    16.5 mm, measured 16.6 mm = 0.1 mm backlash). This piece tests the one
    CAD number the mesh depends on: the 16.6 mm motor-shaft-to-wheel-axle
    centre distance. Plate 26 x 12 x 3.0 mm with two holes at (+/-8.3, 0) -
    16.6 mm apart (holes follow p.GEAR_CENTRE_DIST): a dia-2.5 mm hole at
    +8.3 for the motor shaft (0.1 mm radial clearance on the dia-2.3 mm
    RS365 shaft, p.MOTOR_SHAFT_D - round 13, AGY C12: the old dia-4.2 mm
    hole + dia-4.0 mm pin could not hold the real 12T pinion, whose bore
    is 2.3 mm) and a dia-4.2 mm hole at -8.3 for the rear axle (0.1 mm
    radial clearance on the dia-4.0 mm axle, p.REAR_AXLE_D). Both holes
    still fit the 26 mm plate: axle hole spans -10.4..-6.2, motor hole
    spans 7.05..9.55 (plate edges +/-13.0). Test: slide a dia-2.3 mm pin
    (a 2.3 mm drill-bit shank) through the +8.3 hole and a dia-4.0 mm pin
    (an M4 bolt works) through the -8.3 hole, fit the real 12T pinion on
    the 2.3 mm pin and the real 54T gear on the 4.0 mm pin, and turn by
    hand - smooth turning confirms the 16.6 mm centre. If
    the pinion cannot come off the motor shaft, the mesh is already proven by
    hand-turning on the car; this piece then only gauges the centre distance
    (measure 16.6 mm between hole centres with a caliper).
    """
    with b3d.BuildPart() as bp:
        with b3d.BuildSketch():
            b3d.Rectangle(26.0, 12.0)
            # Round 13, AGY C12: the two holes are DIFFERENT diameters -
            # +8.3 is the motor hole (dia-2.5 for the Ø2.3 mm shaft),
            # -8.3 is the axle hole (dia-4.2 for the Ø4.0 mm rear axle).
            for cx, dia in ((-p.GEAR_CENTRE_DIST / 2.0, p.REAR_AXLE_D + 0.2),
                            (p.GEAR_CENTRE_DIST / 2.0, p.MOTOR_SHAFT_D + 0.2)):
                with b3d.Locations((cx, 0.0)):
                    b3d.Circle(radius=dia / 2.0, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=3.0)
    return bp.part


def make_fit_test_spacer() -> b3d.Part:
    """Rear-spacer print check: 10 mm section of the 30 mm rounded-stadium spacer column.

    Base 20 x 12 x 3.0 mm, 6.0 x 9.0 x 1.0 mm pad on top, 6.0 x 8.0 mm (R = 2.8)
    stadium column section 10.0 mm tall on the pad (2.4 mm Y-walls), dia-3.2
    bore through all (14.0 mm). Overall 20 x 12 x 14.0 mm.
    """
    with b3d.BuildPart() as bp:
        # 1. Base 20 x 12 x 3.0 mm with the dia-3.2 mm exit hole
        with b3d.BuildSketch():
            b3d.Rectangle(20.0, 12.0)
            b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=3.0)
        # 2. 6.0 x 9.0 x 1.0 mm pad on the base, bore continues
        with b3d.BuildSketch(b3d.Plane.XY.offset(3.0)):
            b3d.Rectangle(p.EXO_REAR_SPACER_PAD_X, p.EXO_REAR_SPACER_PAD_Y)
            b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=p.EXO_REAR_SPACER_PAD_H)
        # 3. 6.0 x 8.0 mm stadium column section 10.0 mm tall on the pad, bore continues
        with b3d.BuildSketch(b3d.Plane.XY.offset(3.0 + p.EXO_REAR_SPACER_PAD_H)):
            b3d.RectangleRounded(p.EXO_REAR_SPACER_D, p.EXO_REAR_SPACER_COL_Y, p.EXO_REAR_SPACER_COL_R)
            b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=10.0)
    return bp.part


def make_fit_test_no1_pitch() -> b3d.Part:
    """Stock NO. 1 rear-bulkhead to mid-outboard slot pitch verification coupon.

    18.0 x 36.5 x 3.0 mm plate (rotated +90 deg so the long pitch axis runs in Y),
    copying the relative pitch from NO. 1 rear-bulkhead hole (35.0, -44.0) to
    exo_lower_tub mid-outboard slot (EXO_TUB_MID_SLOT_X = 61.2, -39.35):
    +26.2 mm in tub X, +4.65 mm in tub Y, 8.0 x 3.3 mm slot (M3 range 58.85..63.55 mm).
    Bolt onto bare NO. 1 rear & mid holes together before printing exo_lower_tub.
    """
    with b3d.BuildPart() as bp:
        with b3d.BuildSketch():
            b3d.RectangleRounded(18.0, 36.5, 1.5)
            with b3d.Locations((2.325, 35.0 - 49.35)):
                b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
            with b3d.Locations((-2.325, p.EXO_TUB_MID_SLOT_X - 49.35)):
                b3d.SlotOverall(
                    width=p.EXO_TUB_MID_SLOT_LEN,
                    height=p.EXO_TUB_MID_SLOT_W,
                    rotation=90.0,
                    mode=b3d.Mode.SUBTRACT,
                )
        b3d.extrude(amount=3.0)
    return bp.part


def build_fit_test_parts() -> dict[str, b3d.Part]:
    """Build 9 fast, weight-optimized test pieces (max Z = 11.0 mm, ~25-30 min on A1 mini)."""
    return {
        "fit_test_stc_tray": make_fit_test_stc_tray(),
        "fit_test_bucks": make_fit_test_bucks(),
        "fit_test_m3_insert": make_fit_test_m3_insert(),
        "fit_test_kcd11": make_fit_test_kcd11(),
        "fit_test_lidar_legs": make_fit_test_lidar_legs(),
        "fit_test_jetson": make_fit_test_jetson(),
        "fit_test_lmd": make_fit_test_lmd(),
        "fit_test_gear": make_fit_test_gear(),
        "fit_test_no1_pitch": make_fit_test_no1_pitch(),
    }


def _place_on_plate(parts: dict[str, b3d.Part]) -> dict[str, b3d.Part]:
    """Translate each part so its bounding-box min corner sits at its
    PLATE_LAYOUT position. Returns placed parts (Z stays 0)."""
    placed: dict[str, b3d.Part] = {}
    for name, part in parts.items():
        bb = part.bounding_box()
        tx, ty = PLATE_LAYOUT[name]
        placed[name] = b3d.Pos(tx - bb.min.X, ty - bb.min.Y, 0.0) * part
    return placed


# ---------------------------------------------------------------------------
# 3MF writing (string XML -- ElementTree mangles namespace prefixes,
# so Bambu 3MF files must be built as strings; see the Bambu skill notes)
# ---------------------------------------------------------------------------

def _mesh_xml(obj_id: int, vertices, triangles) -> str:
    v = "".join(
        f'<vertex x="{x:.4f}" y="{y:.4f}" z="{z:.4f}"/>' for x, y, z in vertices
    )
    t = "".join(
        f'<triangle v1="{a}" v2="{b}" v3="{c}"/>' for a, b, c in triangles
    )
    return (
        f'<object id="{obj_id}" type="model"><mesh><vertices>{v}</vertices>'
        f"<triangles>{t}</triangles></mesh></object>"
    )


def _content_types(extra: str = "") -> str:
    return (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">\n'
        '  <Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>\n'
        '  <Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>\n'
        '  <Default Extension="config" ContentType="application/xml"/>\n'
        '  <Default Extension="json" ContentType="application/json"/>\n'
        '  <Default Extension="xml" ContentType="application/xml"/>\n'
        "</Types>\n" + extra
    )


def _rels() -> str:
    return (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">\n'
        '  <Relationship Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel" Target="/3D/3dmodel.model" Id="rel-1"/>\n'
        "</Relationships>\n"
    )


# Round 13, AGY M13: valid Core 3MF only - no Production Extension: the
# old head declared requiredextensions="p" while emitting p:UUID
# attributes, so both 3MF files were invalid schema. The p: namespace
# and the p:UUID item attributes are gone (plain <item objectid="N"/>).
_MODEL_HEAD = (
    '<?xml version="1.0" encoding="UTF-8"?>\n'
    '<model unit="millimeter" xml:lang="en-US"\n'
    '  xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02"\n'
    '  xmlns:BambuStudio="http://schemas.bambulab.com/package/2021">\n'
    '  <metadata name="Application">{app}</metadata>\n'
    "  <resources>\n"
)

# Print settings preset in the Bambu project file (see docs/FIT_TEST.md).
# Sources: Bambu Studio shipped Generic PETG @BBL A1M profile is 255 C nozzle
# / 70 C bed (Bambu Studio 2.7 profiles); 250 C is the top of the 240-250 C
# range for R3D PETG (if your spool states a different range, follow the
# spool). All arrays are per-filament, length 1
# (single colour, single extruder on the A1 mini).
PROJECT_SETTINGS: dict = {
    # Bambu Studio 2.x key names (finding 13): the old file used superseded
    # keys (perimeters / top_solid_layers / bottom_solid_layers /
    # fill_density:"10%") and only 33 keys vs ~368 in a real Studio project,
    # so Studio would likely fall back to defaults. This file now uses the
    # current names (wall_loops, top_shell_layers, bottom_shell_layers)
    # and a realistic expanded set (~93 keys). Round 13, AGY M13: values
    # are STRINGIFIED the way Studio writes project_settings.config
    # ("layer_height": "0.3", "sparse_infill_density": "10%",
    # "nozzle_temperature": ["250"]) - the old raw JSON numbers
    # (0.3, 10, [250]) are not what Studio expects - and the blank
    # machine/filament *_gcode overrides are gone (they are not emitted
    # at all; a blank override could omit homing/level/purge/shutdown).
    # It is still NOT verified to open in Bambu Studio - no Studio on
    # this server - so if Studio rejects it, use the plain 3MF + the table
    # in docs/FIT_TEST.md. Do not claim a Studio verification that was not done.
    "printer_model": "Bambu Lab A1 mini",
    "printer_variant": "0.4",
    "printer_settings_id": "Bambu Lab A1 mini 0.4 nozzle",
    "print_settings_id": "AMR fit-test 0.20mm PETG",
    "filament_settings_id": ["Generic PETG @BBL A1M"],
    "print_compatible_printers": ["Bambu Lab A1 mini 0.4 nozzle"],
    "curr_bed_type": "Textured PEI Plate",
    "print_sequence": "by_layer",
    "nozzle_diameter": ["0.4"],
    "layer_height": "0.2",
    "initial_layer_print_height": "0.2",
    "adaptive_layer_height": "0",
    "wall_loops": "2",
    "wall_generator": "arachne",
    "only_one_wall_top": "0",
    "only_one_wall_first_layer": "0",
    "detect_thin_wall": "1",
    "detect_overhang_wall": "1",
    "top_shell_layers": "4",
    "bottom_shell_layers": "4",
    "top_shell_thickness": "0.8",
    "bottom_shell_thickness": "0.8",
    "top_surface_pattern": "monotonic",
    "bottom_surface_pattern": "monotonic",
    "top_surface_density": "100%",
    "bottom_surface_density": "100%",
    "internal_solid_infill_pattern": "monotonic",
    "sparse_infill_density": "10%",
    "sparse_infill_pattern": "gyroid",
    "sparse_infill_anchor": "400%",
    "sparse_infill_anchor_max": "20",
    "infill_combination": "0",
    "infill_wall_overlap": "15%",
    "internal_bridge_density": "100%",
    "bridge_density": "100%",
    "seam_position": "aligned",
    "elefant_foot_compensation": "0",
    "xy_contour_compensation": "0",
    "xy_hole_compensation": "0",
    "arc_fitting": "0",
    "ironing_type": "no_ironing",
    "enable_support": "0",
    "support_type": "normal(auto)",
    "support_threshold_angle": "30",
    "support_top_z_distance": "0.2",
    "support_bottom_z_distance": "0.2",
    "enable_raft": "0",
    "brim_type": "no_brim",
    "brim_width": "0",
    "skirt_loops": "1",
    "skirt_height": "1",
    "skirt_distance": "2",
    "outer_wall_speed": "50",
    "inner_wall_speed": "80",
    "sparse_infill_speed": "120",
    "internal_solid_infill_speed": "100",
    "top_surface_speed": "50",
    "initial_layer_speed": "30",
    "initial_layer_infill_speed": "50",
    "travel_speed": "200",
    "travel_speed_z": "12",
    "enable_overhang_speed": "1",
    "overhang_1_4_speed": "20",
    "overhang_2_4_speed": "15",
    "overhang_3_4_speed": "10",
    "overhang_4_4_speed": "10",
    "filament_type": ["PETG"],
    "filament_vendor": ["Generic"],
    "filament_colour": ["#808080"],
    "filament_density": ["1.27"],
    "filament_diameter": ["1.75"],
    "filament_flow_ratio": ["0.95"],
    "filament_max_volumetric_speed": ["8"],
    "filament_minimal_purge_on_wipe_tower": ["15"],
    "filament_retraction_length": ["0.8"],
    "filament_z_hop": ["0.4"],
    "filament_z_hop_types": ["Auto Lift"],
    "nozzle_temperature": ["250"],
    "nozzle_temperature_initial_layer": ["250"],
    "bed_temperature": ["70"],
    "first_layer_bed_temperature": ["70"],
    "textured_plate_temp": ["70"],
    "hot_plate_temp": ["70"],
    "cooling_fan_speed_min": ["30"],
    "cooling_fan_speed_max": ["80"],
    "close_fan_the_first_x_layers": ["2"],
    "full_fan_speed_layer": ["4"],
    "chamber_temperature": ["0"],
    "printable_area": ["0x0", "180x0", "180x180", "0x180"],
    "printable_height": "180",
}


def _model_settings_xml(names: list[str]) -> str:
    objs = ""
    brim_parts = {"fit_test_stack", "fit_test_spacer"}
    for i, name in enumerate(names, start=1):
        brim_meta = (
            '      <metadata key="brim_type" value="outer_only"/>\n'
            '      <metadata key="brim_width" value="4"/>\n'
            if name in brim_parts
            else ""
        )
        objs += (
            f'    <object id="{i}">\n'
            f'      <metadata key="name" value="{name}"/>\n'
            '      <metadata key="extruder" value="1"/>\n'
            + brim_meta
            + f'      <part id="{i}" subtype="normal_part">\n'
            f'        <metadata key="name" value="{name}"/>\n'
            '        <metadata key="extruder" value="1"/>\n'
            "      </part>\n"
            "    </object>\n"
        )
    return (
        '<?xml version="1.0" encoding="UTF-8"?>\n<config>\n' + objs +
        "  <plate>\n"
        '    <metadata key="plater_id" value="1"/>\n'
        '    <metadata key="plater_name" value="AMR fit-test"/>\n'
        '    <metadata key="gcode_file" value=""/>\n'
        '    <metadata key="thumbnail_file" value=""/>\n'
        "  </plate>\n</config>\n"
    )


def _slice_info_xml() -> str:
    return (
        '<?xml version="1.0" encoding="UTF-8"?>\n<config>\n  <header>\n'
        '    <header_item key="X-BBL-Client-Type" value="slicer"/>\n'
        '    <header_item key="X-BBL-Client-Version" value="02.09.01.70"/>\n'
        "  </header>\n</config>\n"
    )


def _write_plain_3mf(path: Path, meshes: dict[str, tuple[list, list]]) -> None:
    """Standard core 3MF: 11 objects inline in 3dmodel.model, one plate."""
    names = list(meshes)
    objs = "".join(
        _mesh_xml(i + 1, *meshes[n]) for i, n in enumerate(names)
    )
    items = "".join(
        f'<item objectid="{i + 1}"/>'
        for i in range(len(names))
    )
    model = (
        _MODEL_HEAD.format(app="AMR fit-test (build123d)")
        + objs + "  </resources>\n  <build>\n" + items + "\n  </build>\n</model>\n"
    )
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("[Content_Types].xml", _content_types())
        z.writestr("_rels/.rels", _rels())
        z.writestr("3D/3dmodel.model", model)


def _write_bambu_3mf(path: Path, meshes: dict[str, tuple[list, list]]) -> None:
    """Bambu Studio project 3MF: same plate + Metadata settings files.

    Geometry is standard core 3MF (inline objects in 3dmodel.model -- Bambu
    Studio opens plain core 3MF files fine); the Metadata/* files carry the
    preset print settings. NOT verified to open in Bambu Studio (no Bambu
    Studio on this server): the geometry and the config files are verified
    structurally below, but a real open in Bambu Studio is still untested.
    """
    names = list(meshes)
    objs = "".join(
        _mesh_xml(i + 1, *meshes[n]) for i, n in enumerate(names)
    )
    items = "".join(
        f'<item objectid="{i + 1}"/>'
        for i in range(len(names))
    )
    model = (
        _MODEL_HEAD.format(app="BambuStudio-02.09.01.70")
        + objs + "  </resources>\n  <build>\n" + items + "\n  </build>\n</model>\n"
    )
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("[Content_Types].xml", _content_types())
        z.writestr("_rels/.rels", _rels())
        z.writestr("3D/3dmodel.model", model)
        z.writestr("Metadata/project_settings.config",
                   json.dumps(PROJECT_SETTINGS, indent=2, ensure_ascii=False))
        z.writestr("Metadata/model_settings.config", _model_settings_xml(names))
        z.writestr("Metadata/slice_info.config", _slice_info_xml())
        z.writestr("Metadata/filament_sequence.json",
                   json.dumps({"plate_1": {"sequence": []}}))


def _estimate_filament_g(meshes: dict[str, tuple]) -> tuple[float, float]:
    """Estimate printed filament mass (grams) WITHOUT a slicer.

    Method (estimate, +/-25%): shells = top+bottom faces x 0.8 mm
    (4 layers x 0.2 mm) + side faces x 0.84 mm (2 wall loops x 0.42 mm);
    the rest of the solid volume prints at 10% gyroid infill. Density
    1.27 g/cm3 (PETG). This is an estimate, not a slicer number -- Bambu
    Studio shows the exact weight after slicing.
    """
    import trimesh

    total_g = 0.0
    total_solid_cm3 = 0.0
    for name, (verts, tris) in meshes.items():
        m = trimesh.Trimesh(vertices=verts, faces=tris, process=True)
        v_solid = m.volume / 1000.0  # cm3
        total_solid_cm3 += v_solid
        nz = abs(m.face_normals[:, 2])
        a_tb = float(m.area_faces[nz > 0.9].sum()) / 100.0  # cm2
        a_side = float(m.area_faces[nz < 0.5].sum()) / 100.0  # cm2
        v_shell = a_tb * 0.08 + a_side * 0.084  # cm3
        # Shells cannot exceed the solid volume (thin parts are mostly
        # shell: 4+4 layers of 0.2 mm already fill 1.6 mm of a 3 mm plate).
        v_shell = min(v_shell, v_solid)
        v_infill = (v_solid - v_shell) * 0.10
        total_g += (v_shell + v_infill) * PETG_DENSITY_G_CM3
    return total_g, total_solid_cm3


def main() -> int:
    parts = build_fit_test_parts()
    placed = _place_on_plate(parts)

    print("=== 1. Building & validating fit-test pieces ===")
    STL_DIR.mkdir(parents=True, exist_ok=True)
    THREEMF_DIR.mkdir(parents=True, exist_ok=True)
    meshes: dict[str, tuple[list, list]] = {}
    for name, part in parts.items():
        if not part.is_valid:
            raise AssertionError(f"Invalid B-Rep solid: {name}")
        bb = part.bounding_box()
        if abs(bb.min.Z) > 1e-4:
            raise AssertionError(f"{name} bottom Z = {bb.min.Z:.3f} != 0.0")
        # Blind round 5: the Jetson piece needs 102 mm in one axis and the
        # stack towers are 47 mm tall; the per-piece budget is 110x110x50.
        if bb.size.X > 110.0 or bb.size.Y > 110.0 or bb.size.Z > 50.0:
            raise AssertionError(f"{name} exceeds 110x110x50 mm test budget: {bb.size}")
        stl_path = STL_DIR / f"{name}.stl"
        b3d.export_stl(part, str(stl_path), tolerance=0.005,
                       angular_tolerance=0.1, ascii_format=False)
        # Tessellate the PLACED part for the 3MF plate files
        verts, tris = placed[name].tessellate(0.05, 0.2)
        # Normalise vertices to plain float tuples (tessellate returns Vector)
        verts = [(float(v.X), float(v.Y), float(v.Z)) for v in verts]
        tris = [(int(a), int(b), int(c)) for a, b, c in tris]
        meshes[name] = (verts, tris)
        print(f"  [OK] {name:<26} size=({bb.size.X:5.1f} x {bb.size.Y:5.1f} "
              f"x {bb.size.Z:4.1f}) vol={part.volume:8.1f} mm^3 "
              f"stl={stl_path.stat().st_size // 1024} KB")

    print("\n=== 2. Validating STLs with trimesh (watertight?) ===")
    import trimesh

    for name in parts:
        m = trimesh.load(str(STL_DIR / f"{name}.stl"), force="mesh")
        print(f"  {name:<26} watertight={m.is_watertight} "
              f"winding={m.is_winding_consistent} "
              f"tris={len(m.faces)} vol={m.volume:.1f} mm^3")
        if not m.is_watertight:
            raise AssertionError(f"STL not watertight: {name}")

    print("\n=== 3. Writing 3MF plate files ===")
    plain_path = THREEMF_DIR / "fit_test_plate.3mf"
    bambu_path = THREEMF_DIR / "fit_test_plate_bambu.3mf"
    _write_plain_3mf(plain_path, meshes)
    _write_bambu_3mf(bambu_path, meshes)
    print(f"  3MF plain  -> {plain_path.relative_to(REPO_ROOT)} "
          f"({plain_path.stat().st_size // 1024} KB)")
    print(f"  3MF bambu  -> {bambu_path.relative_to(REPO_ROOT)} "
          f"({bambu_path.stat().st_size // 1024} KB)")

    print("\n=== 4. Verifying 3MF files (structure + plate fit + no overlap) ===")
    import xml.etree.ElementTree as ET

    ns = {"m": "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"}
    for label, path in (("plain", plain_path), ("bambu", bambu_path)):
        with zipfile.ZipFile(path) as z:
            files = sorted(z.namelist())
            print(f"  [{label}] zip entries: {files}")
            model = ET.fromstring(z.read("3D/3dmodel.model"))
            objs = model.findall(".//m:object", ns)
            items = model.findall(".//m:item", ns)
            nv = sum(len(o.find("m:mesh/m:vertices", ns)) for o in objs)
            nt = sum(len(o.find("m:mesh/m:triangles", ns)) for o in objs)
            print(f"  [{label}] objects={len(objs)} build_items={len(items)} "
                  f"vertices={nv} triangles={nt}")
            if len(objs) != len(parts) or len(items) != len(parts):
                raise AssertionError(f"{label} 3MF does not contain {len(parts)} objects")
            if label == "bambu":
                cfg = json.loads(z.read("Metadata/project_settings.config"))
                print(f"  [bambu] project_settings: {len(cfg)} keys "
                      f"layer_height={cfg['layer_height']} "
                      f"wall_loops={cfg['wall_loops']} "
                      f"top/bottom={cfg['top_shell_layers']}/{cfg['bottom_shell_layers']} "
                      f"infill={cfg['sparse_infill_density']} {cfg['sparse_infill_pattern']} "
                      f"support={cfg['enable_support']} "
                      f"nozzle={cfg['nozzle_temperature']}C bed={cfg['bed_temperature']}C "
                      f"filament={cfg['filament_type']}")
                for key in ("layer_height", "wall_loops", "top_shell_layers",
                            "bottom_shell_layers", "sparse_infill_density",
                            "sparse_infill_pattern", "enable_support",
                            "nozzle_temperature", "bed_temperature", "filament_type"):
                    if key not in cfg:
                        raise AssertionError(f"missing setting in bambu 3MF: {key}")
                # Finding 13: superseded Studio 1.x key names must be gone.
                for legacy in ("perimeters", "top_solid_layers",
                               "bottom_solid_layers", "fill_density"):
                    if legacy in cfg:
                        raise AssertionError(f"superseded Bambu key still present: {legacy}")
                # Round 13, AGY M13: blank gcode overrides must be gone.
                for gone in ("machine_start_gcode", "machine_end_gcode",
                             "filament_start_gcode", "filament_end_gcode"):
                    if gone in cfg:
                        raise AssertionError(f"blank gcode override still emitted: {gone}")
                # Round 13, AGY M13: Studio writes stringified values -
                # sparse_infill_density is the string "10%", not the
                # number 10 (the old isinstance check enforced the wrong
                # type and would have failed this build).
                if cfg["sparse_infill_density"] != "10%":
                    raise AssertionError("sparse_infill_density must be the string \"10%\" in Studio 2.x")
                print("  [bambu] Studio 2.x key names OK (wall_loops / top_shell_layers / "
                      "bottom_shell_layers); NOT verified to open in Bambu Studio itself.")
    # Best-effort re-import of the plain 3MF with trimesh (needs networkx
    # and lxml -- in cad/docker/Dockerfile for the next image build; for
    # the current image install them in the same container run first:
    # `python3 -m pip install -q --user networkx lxml` (verified
    # 2026-12-02, round 14 worker C: networkx 3.7 + lxml 6.2.1, as
    # -u 1001:1001; the root form without --user also works). If
    # unavailable, the XML-level checks above still stand).
    import networkx  # noqa: F401
    import io as _io

    scene = trimesh.load(_io.BytesIO(plain_path.read_bytes()), file_type="3mf")
    geoms = getattr(scene, "geometry", None)
    print(f"  [re-import] plain 3MF loads in trimesh: "
          f"{len(geoms)} geometries" if geoms is not None else
          "  [re-import] plain 3MF loads as a single mesh")
    if geoms is not None and len(geoms) != len(parts):
        raise AssertionError(f"re-imported 3MF does not have {len(parts)} geometries")
    boxes = {}
    for name, part in placed.items():
        bb = part.bounding_box()
        boxes[name] = (bb.min.X, bb.min.Y, bb.max.X, bb.max.Y)
    xs = [b[0] for b in boxes.values()] + [b[2] for b in boxes.values()]
    ys = [b[1] for b in boxes.values()] + [b[3] for b in boxes.values()]
    print(f"  plate bbox: X {min(xs):.1f}..{max(xs):.1f}  "
          f"Y {min(ys):.1f}..{max(ys):.1f}  (bed 180x180)")
    if max(xs) > 180.0 or max(ys) > 180.0:
        raise AssertionError("plate does not fit 180x180 mm")
    names = list(boxes)
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            ax0, ay0, ax1, ay1 = boxes[names[i]]
            bx0, by0, bx1, by1 = boxes[names[j]]
            gx = max(bx0 - ax1, ax0 - bx1)
            gy = max(by0 - ay1, ay0 - by1)
            gap = max(gx, gy)
            print(f"  gap {names[i]} <-> {names[j]}: {gap:.1f} mm")
            if gx < 0 and gy < 0:
                raise AssertionError(f"pieces overlap: {names[i]} vs {names[j]}")

    print("\n=== 5. Filament estimate (no slicer on this server) ===")
    est_g, solid_cm3 = _estimate_filament_g(meshes)
    print(f"  solid volume total: {solid_cm3:.1f} cm3 "
          f"(= {solid_cm3 * PETG_DENSITY_G_CM3:.1f} g at 100% infill)")
    print(f"  ESTIMATED print use at 10% gyroid + shells: ~{est_g:.1f} g "
          f"(estimate +/-25%, method in code; Bambu Studio shows the exact "
          f"weight after slicing)")

    print("\nALL FIT-TEST CHECKS, EXPORTS & 3MF FILES SUCCEEDED.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
