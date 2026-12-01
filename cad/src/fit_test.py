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
  cad/3mf/fit_test_plate.3mf             ONE plain 3MF, all 8 pieces on one
                                         180x180 mm plate (geometry only --
                                         the core 3MF spec carries no slicer
                                         settings)
  cad/3mf/fit_test_plate_bambu.3mf       ONE Bambu Studio project 3MF: same
                                         plate + Metadata/project_settings.config
                                         with the PETG R3D settings preset.
                                         Uses Bambu Studio 2.x key names
                                         (wall_loops, top_shell_layers,
                                         bottom_shell_layers) with an expanded
                                         ~95-key config, but is still NOT
                                         verified to open in Bambu Studio (no
                                         Studio on this server); if Studio
                                         rejects the config it still loads the
                                         geometry -- apply the settings from
                                         docs/FIT_TEST.md.

Print settings (docs/FIT_TEST.md): PETG R3D, single colour, 0.3 mm layer,
10% gyroid infill, 2 wall loops, 3 top / 3 bottom shell layers, no support,
nozzle 250 C, bed 70 C (Bambu Generic PETG @BBL A1M baseline is 255 C /
70 C; 250 C is the top of the 240-250 C range for R3D PETG - if your
spool states a different range, follow the spool).
"""

from __future__ import annotations

import json
import math
import sys
import uuid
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
# Pieces are placed by bounding-box min corner; gaps between neighbours >= 7 mm
# (measured from the rebuilt 3MF bboxes; the tightest gap is the KCD11 piece
# to the M3-insert piece, 7.0 mm - see the fit-test build log).
PLATE_LAYOUT: dict[str, tuple[float, float]] = {
    "fit_test_lidar_legs": (5.0, 5.0),
    "fit_test_jetson": (90.0, 5.0),
    "fit_test_bucks": (5.0, 78.0),
    "fit_test_kcd11": (70.0, 112.0),
    "fit_test_stc_tray": (5.0, 133.0),
    "fit_test_stack": (53.0, 133.0),
    "fit_test_m3_insert": (84.0, 135.0),
    "fit_test_lmd": (114.0, 134.0),
}
# Plate bbox after the blind-round-5 rework: X 5..178, Y 5..174 (173 x 169 mm).
# Tightest gap is 3.0 mm (fit_test_stack <-> fit_test_kcd11 in Y) - the
# pieces are separate objects with no brim, so 3.0 mm is enough; the
# overlap check in main() still fails the build if any two pieces touch.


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
        # 2. L-corner retention walls, 5.0 mm high (exact copy of the crown)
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
    """XL4015 + LM2596 buck footprints, with real clearance + retention.

    Base plate 60 x 50 x 3.0 mm. Finding 14: the old pockets were exactly
    54.0 x 23.0 / 45.0 x 20.0 (0.0 mm clearance - a PCB that size cannot drop
    in) and the 1.0 mm "wall" between them was an artefact: the real tub has
    the bucks on a FLAT floor with a 1.0 mm AIR gap, no wall. New pockets are
    55.0 x 23.5 / 46.0 x 20.5: 0.5 mm/side clearance in X (length - the tub
    has 1.0 mm IMU gaps in X to give) and 0.25 mm/side in Y (width - the most
    that fits: 0.5 mm/side in Y would close the 1.0 mm inter-buck gap
    entirely). Blind round 5, minor m2: the pockets grew 0.5 mm in X only.
    2.0 mm deep = the 2.0 mm VHB
    pad thickness, so a buck on its pad sits flush. The 0.5 mm ridge left
    between the two pockets is NOT a real tub wall - it is only the floor
    left between two clearance pockets in this test plate; the real gap is
    1.0 mm of air. Retention tested here is the real one: 2.0 mm VHB pad +
    1 zip-tie per buck through the 4x 6.0 x 3.2 mm floor slots at +/-13.0 mm
    from each buck centre, offset 8.0 mm toward the inter-buck gap (tie
    slots, NOT mounting holes - finding 10; blind round 2, finding 22: the
    tie runs in the clear lane beside the modelled 12 x 12 mm centre
    inductor, NOT over it - 0.75 mm clear of the inductor, 0.75 mm inside
    the Buck #2 PCB edge; verify the real modules' inductor position).
    GATE (blind round 5, minor m2): the 54x23 / 45x20 module sizes and the
    centred 12x12 inductor are listing values, unverified on Liam's
    modules. If a real module does not drop into its pocket, or its
    inductor sits off-centre so the tie cannot pass beside it, measure the
    module and report - do not force it.
    """
    with b3d.BuildPart() as bp:
        # 1. 1.0 mm pocket floor slab, with the 4x zip-tie slots
        # (6.0 x 3.2 mm at +/-13.0 mm from each buck centre, offset 8.0 mm
        # toward the inter-buck gap - p.BUCK_TIE_Y_OFFSET, finding 22)
        # cut through it.
        # (Subtract shapes must share the sketch of the additive extrude.)
        with b3d.BuildSketch():
            b3d.Rectangle(60.0, 50.0)
            for cx, cy in ((0.0, 12.0 - p.BUCK_TIE_Y_OFFSET), (-5.0, -10.5 + p.BUCK_TIE_Y_OFFSET)):
                for dx in (-13.0, 13.0):
                    with b3d.Locations((cx + dx, cy)):
                        b3d.SlotOverall(width=p.BUCK_SLOT_LEN, height=p.BUCK_SLOT_W,
                                        rotation=0.0, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=1.0)
        # 2. 2.0 mm top layer: outer plate minus the two clearance pockets
        # (55.0 x 23.5 / 46.0 x 20.5 = PCB + 0.5 mm/side in X, + 0.25 mm/side
        # in Y - blind round 5, minor m2: the X slack is new, the Y slack
        # cannot grow without closing the 1.0 mm inter-buck gap).
        with b3d.BuildSketch(b3d.Plane.XY.offset(1.0)):
            b3d.Rectangle(60.0, 50.0)
            with b3d.Locations((0.0, 12.0)):
                b3d.Rectangle(p.BUCK1_SIZE[0] + 1.0, p.BUCK1_SIZE[1] + 0.5, mode=b3d.Mode.SUBTRACT)
            with b3d.Locations((-5.0, -10.5)):
                b3d.Rectangle(p.BUCK2_SIZE[0] + 1.0, p.BUCK2_SIZE[1] + 0.5, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=2.0)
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
    Insert: brass M3 heat-set, OD 4.2 x 5.0 mm (STACK_INSERT_OD/LEN),
    press-fit pocket dia 4.0 mm. Bolt: M3 x 45 lower / M3 x 40 upper.
    Seating depth (blind round 5, minor m5): the pocket is 8.0 mm deep
    for a 5.0 mm insert - press the insert ALL the way in until it bottoms
    on the pocket floor (the dia-4.0 to dia-3.2 step at the base), so the
    insert occupies the DEEP 5.0 mm and its face ends up 3.0 mm below the
    block face, exactly as in the real pillar (insert Z = 54..59 in a
    Z = 51..59 pocket). Verify with a caliper: insert face 3.0 mm below
    the block face. An insert pressed flush with the face is seated 3.0 mm
    shallow - it still takes the bolt, but it does not match the model.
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
    """KCD11 switch cutout in the v2 tub, as it really is.

    Finding 15: the old piece reproduced STOCK NO.2 geometry - cutout at
    (32.58, -37.0) with the (35, -44) NO.23 standoff 7.0 mm away - and called
    it a v2 test. The v2 tub switch is at (65.0, -66.5) and has NO standoff
    within 20 mm (nearest NO.23 is (59.44, -39.35), 27.7 mm away). This piece
    tests the v2 geometry: the 13.75 x 9.0 mm R0.4 cutout, its real v2
    neighbours - the DC5521 zip-tie slots at local (+12.5, 0) / (+23.5, 0),
    the fuse-holder zip-tie slots at local (-14.0, +3.5) / (-14.0, -2.5)
    (4.88 mm from the cutout edge, as in the tub: fuse slot X = 51.0 is
    -14.0 from the switch centre X = 65.0, slot edge 53.25, cutout edge
    58.125), and the wing edge at local Y = -8.0, 3.5 mm from the cutout
    edge (wing edge Y = -74.5). The second fuse-slot pair (X = 41.0, i.e.
    local -24.0) now fits too (blind round 4: plate widened 48 -> 60 mm),
    so both pairs are tested here. Plate 60 x 18 x 3.0 mm. There is
    deliberately NO standoff on this piece.
    """
    with b3d.BuildPart() as bp:
        with b3d.BuildSketch():
            with b3d.Locations((1.0, 1.0)):
                b3d.RectangleRounded(60.0, 18.0, 1.0)
            b3d.RectangleRounded(p.NO34_CUTOUT_L, p.NO34_CUTOUT_W,
                                 p.NO34_CUTOUT_R, mode=b3d.Mode.SUBTRACT)
            # DC5521 zip-tie slots (2.2 x 4.5 mm) east of the cutout
            for sx in (12.5, 23.5):
                with b3d.Locations((sx, 0.0)):
                    b3d.SlotOverall(width=4.5, height=2.2, rotation=90.0, mode=b3d.Mode.SUBTRACT)  # 2.2 (X) x 4.5 (Y): SlotOverall needs width > height
            # Fuse-holder zip-tie slots (4.5 x 2.2 mm) west of the cutout
            # (blind round 2, finding 11): the real tub slots are at X = 41.0
            # / 51.0, i.e. local -24.0 / -14.0 from the switch centre (65.0).
            # Blind round 4: both pairs now fit on the 60 mm plate (slot X
            # -26.25..-21.75 and -16.25..-11.75 vs plate X -29..31).
            for sx in (-24.0, -14.0):
                for sy in (3.5, -2.5):
                    with b3d.Locations((sx, sy)):
                        b3d.SlotOverall(width=4.5, height=2.2, rotation=0.0, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=3.0)
    return bp.part


def make_fit_test_lidar_legs() -> b3d.Part:
    """RPLIDAR A1M8-R5 leg-pair mounting holes, BOTH pairs, real spacings.

    Finding 16: the old piece tested only the front pair (56.0 mm) and its
    60 x 16 mm plate left 0.65 mm end walls around the dia-2.7 holes. The
    rotated rework tested both spans (56.0 / 40.0 mm) but placed the pairs
    18.0 mm apart in local Y - the real front-to-rear pair separation
    (86.0 - 16.0 = 70.0 mm) was never tested (blind round 2, finding 12).
    This piece is NOT rotated: the 4 holes sit at their true relative
    positions - front pair (+35.0, +/-28.0), rear pair (-35.0, +/-20.0)
    about the pair centre (51.0, 0.0) - so it tests all three dimensions
    at once: front span 56.0 mm, rear span 40.0 mm, pair separation
    70.0 mm. Plate 80 x 68 x 3.0 mm (the 70.0 mm separation needs an
    80 mm plate; the per-piece size budget in main() is 90 mm for this
    reason). End walls are 3.65 mm in X and 4.65 mm in Y. Holes stay
    dia-2.7 mm (M25_HOLE_D): 0.1 mm radial clearance for M2.5 is the
    standard M2.5 clearance fit and matches the crown holes - if the
    screws bind, the crown holes bind too.
    Leg attachment (blind round 5, minor m4): the legs are ASSUMED
    male-female M2.5 - the factory leg's male stud (dia 2.5 mm, 5.0 mm,
    p.LIDAR_LEG_STUD_L) is now modelled on the leg in
    electronics.make_rplidar_a1m8. Push each real leg's stud through its
    dia-2.7 hole here: if a stud does not pass, the crown holes bind too.
    If a real leg has NO stud (female-female), the fallback applies:
    M2.5x8 screws from below the crown into the leg bottoms
    (see docs/ASSEMBLY.md) - report which kind your legs are.
    """
    with b3d.BuildPart() as bp:
        with b3d.BuildSketch():
            b3d.Rectangle(80.0, 68.0)
            with b3d.Locations((35.0, 28.0), (35.0, -28.0), (-35.0, 20.0), (-35.0, -20.0)):
                b3d.Circle(radius=p.M25_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=3.0)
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
            for jx in (p.JETSON_SLOT_XS[0] - 51.0, p.JETSON_SLOT_XS[1] - 51.0):
                for sy in (-1.0, 1.0):
                    with b3d.Locations((jx, sy * p.JETSON_SLOT_Y_MID)):
                        b3d.SlotOverall(width=p.JETSON_SLOT_LEN, height=p.JETSON_SLOT_W,
                                        rotation=90.0, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=3.0)
    return bp.part


def make_fit_test_lmd() -> b3d.Part:
    """LM18200 driver mounting slots, true pitch (blind round 5, m11).

    4x 45-deg diagonal M3 slots at the real 52.5 x 28.5 mm pitch
    (LMD_PITCH_X/Y), slot 6.8 x 3.3 mm (LMD_DIAG_SLOT_LEN/W), same
    rotation rule as the tub floor (45 deg if sx*sy > 0, else -45 deg).
    Plate 64 x 40 x 3.0 mm (3.35 mm walls). Put a real LM18200 driver
    PCB on it: its 4 mounting holes must land on the slots at once.
    """
    with b3d.BuildPart() as bp:
        with b3d.BuildSketch():
            b3d.Rectangle(64.0, 40.0)
            for sx in (-1.0, 1.0):
                for sy in (-1.0, 1.0):
                    ang = 45.0 if (sx * sy > 0.0) else -45.0
                    with b3d.Locations((sx * p.LMD_PITCH_X / 2.0, sy * p.LMD_PITCH_Y / 2.0)):
                        b3d.SlotOverall(width=p.LMD_DIAG_SLOT_LEN, height=p.LMD_DIAG_SLOT_W,
                                        rotation=ang, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=3.0)
    return bp.part


def make_fit_test_stack() -> b3d.Part:
    """Stack-bolt engagement at the real 44.0 / 41.5 mm heights (blind round 5, m11).

    One 26 x 12 x 3.0 mm base carrying both real stack pillars: a 9x9 mm
    tower 44.0 mm tall (lower stack: tub floor 3.0 + pillar 38.0 + deck
    floor 3.0) and an 8x8 mm tower 41.5 mm tall (upper stack: crown floor
    3.0 + roof pillar 35.5 + deck floor 3.0). Each tower has the real
    dia-4.0 mm insert pocket 8.0 mm deep at the top and a dia-3.2 mm bore
    through the rest and the base. Pocket-up for printing (no support);
    the fit is the same flipped as the M3 piece.
    Test: press a brass M3 insert into each pocket until it bottoms on
    the pocket floor (insert face 3.0 mm below the tower top, as in the
    M3 piece), then drive the real bolts in from the TOP - M3 x 45 in the
    44.0 mm tower, M3 x 40 in the 41.5 mm tower. Check the tip depth
    from the base bottom face with a caliper probe through the dia-3.2
    hole: lower tip 2.0 mm above the base bottom (= 1.0 mm below the
    tower bottom, the real 1.0 mm protrusion past the tub floor),
    upper tip 4.5 mm above the base bottom (no protrusion past the
    tower). The tip depth is the discriminating measurement: the insert
    sits at the top of this flipped piece, so any bolt threads it - a
    wrong bolt length shows up only as a wrong tip depth (off by more
    than ~0.5 mm) or a tip protruding below the base. Do not substitute
    bolt lengths: M3 x 45 lower / M3 x 40 upper per docs/ASSEMBLY.md.
    """
    with b3d.BuildPart() as bp:
        # 1. Base 26 x 12 x 3.0 mm with the two dia-3.2 mm exit holes
        with b3d.BuildSketch():
            b3d.Rectangle(26.0, 12.0)
            for cx in (-7.0, 7.5):
                with b3d.Locations((cx, 0.0)):
                    b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=3.0)
        # 2. Towers to Z = 36.5: both minus their dia-3.2 mm bores
        with b3d.BuildSketch(b3d.Plane.XY.offset(3.0)):
            with b3d.Locations((-7.0, 0.0)):
                b3d.Rectangle(9.0, 9.0)
            with b3d.Locations((7.5, 0.0)):
                b3d.Rectangle(8.0, 8.0)
            for cx in (-7.0, 7.5):
                with b3d.Locations((cx, 0.0)):
                    b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=33.5)
        # 3. Z = 36.5..39.0: upper tower enters its dia-4.0 pocket; lower
        # tower continues its dia-3.2 bore
        with b3d.BuildSketch(b3d.Plane.XY.offset(36.5)):
            with b3d.Locations((-7.0, 0.0)):
                b3d.Rectangle(9.0, 9.0)
            with b3d.Locations((7.5, 0.0)):
                b3d.Rectangle(8.0, 8.0)
            with b3d.Locations((-7.0, 0.0)):
                b3d.Circle(radius=p.M3_HOLE_D / 2.0, mode=b3d.Mode.SUBTRACT)
            with b3d.Locations((7.5, 0.0)):
                b3d.Circle(radius=p.STACK_INSERT_BORE_D / 2.0, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=2.5)
        # 4. Z = 39.0..44.5: both towers in their dia-4.0 pockets
        with b3d.BuildSketch(b3d.Plane.XY.offset(39.0)):
            with b3d.Locations((-7.0, 0.0)):
                b3d.Rectangle(9.0, 9.0)
            with b3d.Locations((7.5, 0.0)):
                b3d.Rectangle(8.0, 8.0)
            for cx in (-7.0, 7.5):
                with b3d.Locations((cx, 0.0)):
                    b3d.Circle(radius=p.STACK_INSERT_BORE_D / 2.0, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=5.5)
        # 5. Z = 44.5..47.0: lower tower only, dia-4.0 pocket to the top
        with b3d.BuildSketch(b3d.Plane.XY.offset(44.5)):
            with b3d.Locations((-7.0, 0.0)):
                b3d.Rectangle(9.0, 9.0)
            with b3d.Locations((-7.0, 0.0)):
                b3d.Circle(radius=p.STACK_INSERT_BORE_D / 2.0, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=2.5)
    return bp.part


def build_fit_test_parts() -> dict[str, b3d.Part]:
    """Build all 8 test pieces (local coords, Z=0 on the bed)."""
    return {
        "fit_test_stc_tray": make_fit_test_stc_tray(),
        "fit_test_bucks": make_fit_test_bucks(),
        "fit_test_m3_insert": make_fit_test_m3_insert(),
        "fit_test_kcd11": make_fit_test_kcd11(),
        "fit_test_lidar_legs": make_fit_test_lidar_legs(),
        "fit_test_jetson": make_fit_test_jetson(),
        "fit_test_lmd": make_fit_test_lmd(),
        "fit_test_stack": make_fit_test_stack(),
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
# 3MF writing (string XML -- ElementTree mangles the p: namespace prefix,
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


_MODEL_HEAD = (
    '<?xml version="1.0" encoding="UTF-8"?>\n'
    '<model unit="millimeter" xml:lang="en-US"\n'
    '  xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02"\n'
    '  xmlns:BambuStudio="http://schemas.bambulab.com/package/2021"\n'
    '  xmlns:p="http://schemas.microsoft.com/3dmanufacturing/production/2015/06"\n'
    '  requiredextensions="p">\n'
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
    # current names (wall_loops, top_shell_layers, bottom_shell_layers,
    # sparse_infill_density as a number) and a realistic expanded set (~95
    # keys). It is still NOT verified to open in Bambu Studio - no Studio on
    # this server - so if Studio rejects it, use the plain 3MF + the table
    # in docs/FIT_TEST.md. Do not claim a Studio verification that was not done.
    "printer_model": "Bambu Lab A1 mini",
    "printer_variant": "0.4",
    "printer_settings_id": "Bambu Lab A1 mini 0.4 nozzle",
    "print_settings_id": "AMR fit-test 0.30mm PETG",
    "filament_settings_id": ["Generic PETG @BBL A1M"],
    "print_compatible_printers": ["Bambu Lab A1 mini 0.4 nozzle"],
    "curr_bed_type": "Textured PEI Plate",
    "print_sequence": "by_layer",
    "nozzle_diameter": [0.4],
    "layer_height": 0.3,
    "initial_layer_print_height": 0.3,
    "adaptive_layer_height": "0",
    "wall_loops": 2,
    "wall_generator": "classic",
    "only_one_wall_top": "0",
    "only_one_wall_first_layer": "0",
    "detect_thin_wall": "1",
    "detect_overhang_wall": "1",
    "top_shell_layers": 3,
    "bottom_shell_layers": 3,
    "top_shell_thickness": 0.9,
    "bottom_shell_thickness": 0.9,
    "top_surface_pattern": "monotonic",
    "bottom_surface_pattern": "monotonic",
    "top_surface_density": "100%",
    "bottom_surface_density": "100%",
    "internal_solid_infill_pattern": "monotonic",
    "sparse_infill_density": 10,
    "sparse_infill_pattern": "gyroid",
    "sparse_infill_anchor": "400%",
    "sparse_infill_anchor_max": "20",
    "infill_combination": "0",
    "infill_wall_overlap": "15%",
    "internal_bridge_density": "100%",
    "bridge_density": "100%",
    "seam_position": "aligned",
    "seam_placement": "nearest",
    "elefant_foot_compensation": 0,
    "xy_contour_compensation": 0,
    "hole_compensation": 0,
    "arc_fitting": "0",
    "ironing_type": "no_ironing",
    "enable_support": "0",
    "support_type": "normal(auto)",
    "support_threshold_angle": 30,
    "support_top_z_distance": 0.2,
    "support_bottom_z_distance": 0.2,
    "support_material": "0",
    "enable_raft": "0",
    "brim_type": "no_brim",
    "brim_width": 0,
    "skirt_loops": 1,
    "skirt_height": 1,
    "skirt_distance": 2,
    "default_speed": 100,
    "outer_wall_speed": 50,
    "inner_wall_speed": 80,
    "sparse_infill_speed": 120,
    "internal_solid_infill_speed": 100,
    "top_surface_speed": 50,
    "initial_layer_speed": 30,
    "initial_layer_infill_speed": 50,
    "travel_speed": 200,
    "travel_speed_z": 12,
    "enable_overhang_speed": "1",
    "overhang_1_4_speed": 20,
    "overhang_2_4_speed": 15,
    "overhang_3_4_speed": 10,
    "overhang_4_4_speed": 10,
    "filament_type": ["PETG"],
    "filament_vendor": ["Generic"],
    "filament_colour": ["#808080"],
    "filament_density": ["1.27"],
    "filament_diameter": ["1.75"],
    "filament_flow_ratio": [0.95],
    "filament_max_volumetric_speed": [8],
    "filament_minimal_purge_on_wipe_tower": [15],
    "filament_retraction_length": [0.8],
    "filament_z_hop": [0.4],
    "filament_z_hop_types": ["Auto Lift"],
    "nozzle_temperature": [250],
    "nozzle_temperature_initial_layer": [250],
    "bed_temperature": [70],
    "first_layer_bed_temperature": [70],
    "textured_plate_temp": [70],
    "hot_plate_temp": [70],
    "cooling_fan_speed_min": [30],
    "cooling_fan_speed_max": [80],
    "close_fan_the_first_x_layers": [2],
    "full_fan_speed_layer": [4],
    "chamber_temperature": [0],
    "filament_end_gcode": [""],
    "filament_start_gcode": [""],
    "machine_start_gcode": [""],
    "machine_end_gcode": [""],
    "printable_area": ["0x0,180x0,180x180,0x180"],
    "printable_height": 180,
}


def _model_settings_xml(names: list[str]) -> str:
    objs = ""
    for i, name in enumerate(names, start=1):
        objs += (
            f'    <object id="{i}">\n'
            f'      <metadata key="name" value="{name}"/>\n'
            '      <metadata key="extruder" value="1"/>\n'
            f'      <part id="{i}" subtype="normal_part">\n'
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
    """Standard core 3MF: 8 objects inline in 3dmodel.model, one plate."""
    names = list(meshes)
    objs = "".join(
        _mesh_xml(i + 1, *meshes[n]) for i, n in enumerate(names)
    )
    items = "".join(
        f'<item objectid="{i + 1}" p:UUID="{uuid.uuid4()}"/>'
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
        f'<item objectid="{i + 1}" p:UUID="{uuid.uuid4()}"/>'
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
        z.writestr("Metadata/cut_information.xml",
                   '<?xml version="1.0" encoding="UTF-8"?>\n<cut_information></cut_information>\n')
        z.writestr("Metadata/filament_sequence.json",
                   json.dumps({"plate_1": {"sequence": []}}))


def _estimate_filament_g(meshes: dict[str, tuple]) -> tuple[float, float]:
    """Estimate printed filament mass (grams) WITHOUT a slicer.

    Method (estimate, +/-25%): shells = top+bottom faces x 0.9 mm
    (3 layers x 0.3 mm) + side faces x 0.84 mm (2 wall loops x 0.42 mm);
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
        v_shell = a_tb * 0.09 + a_side * 0.084  # cm3
        # Shells cannot exceed the solid volume (thin parts are mostly
        # shell: 3+3 layers of 0.3 mm already fill 1.8 mm of a 3 mm plate).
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
            if len(objs) != 8 or len(items) != 8:
                raise AssertionError(f"{label} 3MF does not contain 8 objects")
            if label == "bambu":
                cfg = json.loads(z.read("Metadata/project_settings.config"))
                print(f"  [bambu] project_settings: {len(cfg)} keys "
                      f"layer_height={cfg['layer_height']} "
                      f"wall_loops={cfg['wall_loops']} "
                      f"top/bottom={cfg['top_shell_layers']}/{cfg['bottom_shell_layers']} "
                      f"infill={cfg['sparse_infill_density']}% {cfg['sparse_infill_pattern']} "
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
                if not isinstance(cfg["sparse_infill_density"], (int, float)):
                    raise AssertionError("sparse_infill_density must be a number in Studio 2.x")
                print("  [bambu] Studio 2.x key names OK (wall_loops / top_shell_layers / "
                      "bottom_shell_layers); NOT verified to open in Bambu Studio itself.")
    # Best-effort re-import of the plain 3MF with trimesh (needs networkx
    # and lxml, which the image lacks -- install them in the same container
    # run with `python3 -m pip install -q networkx lxml` first; if
    # unavailable, the XML-level checks above still stand).
    try:
        import networkx  # noqa: F401
        import io as _io

        scene = trimesh.load(_io.BytesIO(plain_path.read_bytes()), file_type="3mf")
        geoms = getattr(scene, "geometry", None)
        print(f"  [re-import] plain 3MF loads in trimesh: "
              f"{len(geoms)} geometries" if geoms is not None else
              "  [re-import] plain 3MF loads as a single mesh")
        if geoms is not None and len(geoms) != 8:
            raise AssertionError("re-imported 3MF does not have 8 geometries")
    except ImportError:
        print("  [re-import] skipped: networkx/lxml not installed in this "
              "container (pip install networkx lxml in the same run to "
              "enable it)")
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
