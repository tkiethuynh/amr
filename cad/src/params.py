"""Shared mechanical parameters for the AMR v2 Low-Profile Sculpted Exo-Cage (units: mm).

Coordinate convention (ROS REP-103):
  +X : Forward (rear axle = 0.0, front Ackermann kingpin axle = +137.0)
  +Y : Left
  +Z : Up (Z = 0.0 is ground in assemblies; Z = 0.0 is part bed bottom in flat exports)

Hardware baseline (calibrated from user's NO. 1-NO. 34 kit, 2D drawings, and PCB photos):
  - NO. 1: Stock 2.0 mm flat stamped metal lower base plate (holes only; zero steel drilling)
  - exo_lower_tub: Replaces stock acrylic NO. 2 (Z = 51..54 mm floor + 38 mm sculpted corner pillars)
  - exo_upper_deck: Compact rover compute/camera deck (Z = 92..95 mm floor + 35.5 mm roof pillars)
  - exo_lidar_crown: Flat insulating RPLIDAR A1M8-R5 + STC-A0317-R01 bridge (Z = 130.5..133.5 mm; scan Z = 182.5 mm, top = 188.5 mm)
  - All 6 printable PETG parts print flat at Z = 0 without supports on a Bambu Lab A1 mini (<= 180 x 180 mm)
"""

import math

# ---------------------------------------------------------------------------
# Vehicle Envelope & Kinematics
# ---------------------------------------------------------------------------
WHEEL_D = 65.0
WHEEL_W = 27.15            # Calibrated inner-to-outer tire span: (182.0 - 127.7) / 2
WHEELBASE = 137.0          # Rear axle (X = 0.0) to front Ackermann kingpin axle (X = +137.0)
REAR_TRACK = 154.85        # Center-to-center rear tires: (182.0 + 127.7) / 2
FRONT_TRACK = 143.6        # Center-to-center front tires
KINGPIN_TRACK = 116.0      # Steering kingpin pivots at Y = +/-58.0
GROUND_CLEARANCE = 19.0    # Underside of stock 2.0 mm stamped steel base NO. 1
BUMPER_TIP_X = 218.5       # Rear tire back (-32.5) to bumper tip (+218.5) = 251.0 mm

# ---------------------------------------------------------------------------
# Fasteners & Clearance Tolerances
# ---------------------------------------------------------------------------
M3_HOLE_D = 3.2
M25_HOLE_D = 2.7
M2_HOLE_D = 2.2
TRIPOD_1_4_20_D = 6.6      # 1/4"-20 UNC clearance bore for Intel RealSense D435i
STANDOFF_HEX_AF = 4.7          # M3 brass HEX standoff across flats — Liam measured
                               # 4.7 mm A/F on hardware 2026-11-30 (NOT the standard
                               # 5.5 mm A/F). The previous Ø6.0 mm round cylinder
                               # overstated the extent toward neighbouring parts; a
                               # hex flat is 2.35 mm from the axis, a corner 2.71 mm.
                               # Switch-to-standoff Y gap is now ~0.50 mm (was 0.10 mm
                               # at 5.5 mm A/F) — see the KCD11 note in
                               # docs/chassis/README.md.
STANDOFF_HEX_R = STANDOFF_HEX_AF / math.sqrt(3.0)  # 2.71 mm circumradius

# ---------------------------------------------------------------------------
# Exo-Cage Stack Fasteners (A-C2 / A-M8, assembly audit 2026-11-30)
# ---------------------------------------------------------------------------
# Both stacks are clamped by M3 socket-head cap screws (ISO 4762, A2 stainless,
# 2.5 mm Allen key) threading into brass M3 heat-set inserts pressed into the
# pillar bases from the underside of the tub / deck before assembly.
#   Lower stack: upper-deck floor 3.0 + lower pillar 38.0 + tub floor 3.0 = 44.0 mm.
#     Bolt M3 x 45: head on upper-deck top Z = 95.0, tip Z = 50.0, 5.0 mm thread
#     engagement in the insert (Z = 54..59), 1.0 mm tip protrusion below the tub
#     floor (Z = 51.0). Protrusion is clear: at the bolt XY the nearest parts
#     below the floor are the battery top (Z = 41.0, Y in [-34, +34]) and the
#     motor brackets (Z = 21..24) — the bolts are at Y = +/-47.5..48.0, outside
#     both footprints.
#   Upper stack: crown floor 3.0 + roof pillar 35.5 + upper-deck floor 3.0 = 41.5 mm.
#     Bolt M3 x 40: head on crown top Z = 133.5, tip Z = 93.5, 5.0 mm engagement
#     in the insert (Z = 95..100); the tip stops 1.5 mm below the insert bottom
#     inside the deck-floor bore (Z = 92..95), with no protrusion below the deck.
#   Head: dia 5.5 mm, height 3.0 mm. Head clearance on the deck top: the Jetson
#     PCB starts at X = 18.0 (rear bolts at X = -2.0 are clear) and ends at
#     X = 98.0 (front bolt heads reach X = 98.75, 0.75 mm clear in plan, head top
#     Z = 98.0 is 1.0 mm below the Jetson PCB bottom Z = 99.0). 8 bolts total.
#   Inserts: brass M3 heat-set, OD 4.2 mm, length 5.0 mm (e.g. M3 x 5.0 mm,
#     Ruthex-style; recommended printed hole dia 4.0 mm for a press fit). The
#     modelled pocket is dia 4.0 mm and the insert solid is OD 4.2 mm, so the
#     insert intentionally overlaps the pocket wall by 0.1 mm radial — a designed
#     press fit, allowlisted in build_all.py category (e) (~6.4 mm^3 per insert).
#   Insert wall thickness: lower pillar 9.0 x 9.0 mm -> (9.0 - 4.0) / 2 = 2.5 mm;
#   roof pillar 8.0 x 8.0 mm -> (8.0 - 4.0) / 2 = 2.0 mm. Both fit; no
#   nut-pocket fallback is needed. Install the inserts from the underside of
#   the tub / deck (press into the pocket from below) before assembly.
STACK_INSERT_OD = 4.2
STACK_INSERT_LEN = 5.0
STACK_INSERT_BORE_D = 4.0  # counterbore dia in the printed parts (press-fit hole)
STACK_BOLT_LOWER_L = 45.0
STACK_BOLT_UPPER_L = 40.0
STACK_BOLT_HEAD_D = 5.5
STACK_BOLT_HEAD_H = 3.0
STACK_BOLT_TYPE = "M3 ISO 4762 socket-head cap, A2 stainless, 2.5 mm Allen key"

# ---------------------------------------------------------------------------
# Tub-to-Base Anchor Fasteners (finding 1: rear tub anchoring, 2026-11-30)
# ---------------------------------------------------------------------------
# The tub is clamped to NO. 1 at all 10 stock anchor points with M3
# BUTTON-HEAD screws (ISO 7380-1, A2, 2 mm Allen key) + M3 washers
# (OD 7.0 x 0.5 mm). Head + washer stand 2.15 mm above the tub floor
# (head top Z = 56.15); the LM18200 PCB bottom is 57.5, so 1.35 mm clear.
#   Rear 4 (REAR_BULKHEAD_HOLES): M3 x 40 through-bolts - tub floor, 27 mm
#     spacer (dia-3.2 bore), NO. 6 bracket foot (dia-3.2 bore), NO. 1
#     (dia-3.2 hole) - into an M3 hex nut under NO. 1 (nut Z 16.6..19.0,
#     bolt tip Z 14.5, 2.1 mm below the nut; lowest point on the robot).
#     M3 x 40 is the standard ISO 4762/7380 stocked length (series
#     35 -> 40 -> 45); there is no M3 x 38 - the old 38 mm was a
#     non-standard length, and M3 x 35 gives zero nut engagement
#     (tip Z 19.5 vs nut top 19.0). New lowest point Z = 14.5 mm
#     (was 16.5 mm); ground clearance elsewhere is still 19.0 mm.
#   Mid/front 6 (MID_OUTBOARD + FRONT_BULKHEAD): M3 x 8 into the threaded
#     tops of the NO. 23 standoffs (3.0 floor + 0.5 washer + 4.5 engagement).
#     The NO. 23 standoffs are male-female brass standoffs: the male M3
#     stud (dia 3.0, 4.5 mm long: 2.0 through NO. 1 + 2.4 nut + 0.1
#     protrusion, tip Z 16.5) goes down through the NO. 1 dia-3.2 hole
#     into a second M3 hex nut under NO. 1 (same 5.5 mm A/F, 2.4 mm nut
#     as the rear anchors), so the standoff is locked to NO. 1 and cannot
#     spin when the M3 x 8 top bolt is driven. If the stock NO. 23
#     standoffs turn out to be female-female (no male stud), use an
#     M3 x 8 screw from below instead (2.0 NO. 1 + 6.0 engagement into
#     the standoff bottom; socket-head top Z 16.0 is still above the
#     14.5 mm lowest point). Stud + 6 nuts are modelled in exo_chassis.py
#     (make_tub_anchor_fastener_refs) and covered by the interference
#     checks. The NO. 23 standoffs are modelled with a dia-3.2
#     through-bore (they are threaded in reality; the bore is the
#     clearance representation, as in the rear spacers).
TUB_ANCHOR_HEAD_D = 5.7                         # ISO 7380-1 M3 button head dia
TUB_ANCHOR_HEAD_H = 1.65                        # Button-head height (<= 2.0 mm rule, cad/README.md)
TUB_ANCHOR_WASHER_D = 7.0
TUB_ANCHOR_WASHER_T = 0.5
TUB_ANCHOR_REAR_BOLT_L = 40.0                       # Standard stocked length (see comment above); NOT 38 mm
TUB_ANCHOR_NO23_STUD_L = 4.5                       # NO.23 male M3 stud below NO.1 (2.0 NO.1 + 2.4 nut + 0.1 protrusion)
TUB_ANCHOR_REAR_TIP_Z = 14.5                       # 54.5 - 40.0: lowest point on the robot
TUB_ANCHOR_MIDFRONT_BOLT_L = 8.0
TUB_ANCHOR_NUT_AF = 5.5                         # M3 hex nut across flats
TUB_ANCHOR_NUT_T = 2.4

# ---------------------------------------------------------------------------
# Stock NO. 1 Flat Stamped Metal Base Plate (2.0 mm, holes only)
# Front NO. 2/NO. 1 datum X_NO2_FRONT = 124.5 mm (calibrated from user 2D CAD)
# ---------------------------------------------------------------------------
NO1_THICKNESS = 2.0
NO1_Z_BOT = GROUND_CLEARANCE                  # 19.0 mm
NO1_Z_TOP = NO1_Z_BOT + NO1_THICKNESS         # 21.0 mm
X_NO2_FRONT = 124.5

NO1_OUTLINE_PTS = [
    (-18.0, -52.0),
    (80.0, -52.0),
    (102.0, -36.3),
    (120.5, -36.3),
    (121.0, -47.0),
    (132.5, -55.0),
    (142.0, -55.0),
    (143.5, -24.0),
    (160.0, -24.0),
    (160.0, 24.0),
    (143.5, 24.0),
    (142.0, 55.0),
    (132.5, 55.0),
    (121.0, 47.0),
    (120.5, 36.3),
    (102.0, 36.3),
    (80.0, 52.0),
    (-18.0, 52.0),
]
NO1_CORNER_R = 2.5

# Stock hole patterns on NO. 1 (reused directly without drilling steel):
# 1) Rear motor/gearbox bulkhead (48.0 x 88.0 mm; mounts NO. 6 brackets & exo_rear_spacer_27mm)
REAR_BULKHEAD_HOLES = [
    (-13.0, -44.0),
    (-13.0, 44.0),
    (35.0, -44.0),
    (35.0, 44.0),
]
# 2) Mid-chassis outboard pattern (78.7 mm span, 65.06 mm behind X_NO2_FRONT = 124.5)
MID_OUTBOARD_HOLES = [
    (59.44, -39.35),
    (59.44, 39.35),
]
# 3) Front bulkhead holes (58.0 mm span, 29.0 & 4.0 mm behind X_NO2_FRONT = 124.5)
FRONT_BULKHEAD_HOLES = [
    (95.5, -29.0),
    (95.5, 29.0),
    (120.5, -29.0),
    (120.5, 29.0),
]
# 4) Stock L-bracket (NO. 13) servo mounting holes
NO1_SERVO_L_HOLES = [
    (111.0, -24.25),
    (111.0, 24.25),
]
# 5) Front NO. 14 fan sector arm standoff holes (87.0 mm span per user 2D CAD)
NO1_SECTOR_STANDOFF_HOLES = [
    (126.0, -43.5),
    (126.0, 43.5),
    (137.0, -43.5),
    (137.0, 43.5),
]
# 6) Front lower kingpin pivot reference
NO1_KINGPIN_HOLES = [
    (137.0, -58.0),
    (137.0, 58.0),
]

NO1_ALL_HOLES = (
    REAR_BULKHEAD_HOLES
    + MID_OUTBOARD_HOLES
    + FRONT_BULKHEAD_HOLES
    + NO1_SERVO_L_HOLES
    + NO1_SECTOR_STANDOFF_HOLES
)

# ---------------------------------------------------------------------------
# Stock Reference Hardware Envelopes (Motors, Servo, NO. 14 Sectors, Battery, Switch)
# ---------------------------------------------------------------------------
MOTOR_X_CENTER = 11.0
MOTOR_Z_CENTER = WHEEL_D / 2.0 + 4.5          # 37.0 mm: axle Z 32.5 + 4.5 mm offset.
                                              # NOT the 1:4.5 gear ratio (the 4.5 coincidence is
                                              # not a mesh distance). Centre Z ~37.3 mm is
                                              # confirmed by the chassis rear-view drawing, and
                                              # the can fits Z 23.25..50.75 between NO.1 top
                                              # (21.0) and NO.2 bottom (51.0). Do not move the
                                              # motor to 'fix' a gear mesh that is not modelled.
MOTOR_CAN_D = 27.5
MOTOR_CAN_LEN = 32.4
MOTOR_Y_OUTER = 49.0                          # Outer can face at Y = +/-49.0
# Motor-can-to-tub clearance is 0.25 mm (can top 37.0+13.75 = 50.75 vs
# tub-floor bottom 51.0) - static steel can vs PETG floor, no moving parts.
# A 155 mm PETG floor can warp +/-0.2-0.3 mm, which can close the gap
# entirely. Hardware check on assembly: measure the real can top; if it
# touches the floor, EITHER shim the tub up 1.0 mm (10x 1.0 mm PETG/M3
# shim washers under the tub anchors - tub +1.0 mm, scan plane 183.5,
# top 189.5, rear bolt tip 15.5, M3 x 8 engagement 3.5 mm, all still in
# spec - see docs/ASSEMBLY.md) OR re-print the tub with
# MOTOR_CAN_RELIEF_MM = 0.0 (1.0 mm recesses in the floor bottom above
# the cans; needs support under the recess ceilings on that reprint -
# see docs/ASSEMBLY.md). Guarded by the Tub_motor_can_clearance margin
# in build_all.py (>= 0.25 mm, relief included in the formula).
MOTOR_CAN_RELIEF_MM = 0.0  # Floor relief above the motor cans (blind round 2,
                           # finding 10): 0.0 = off (default build). Set to
                           # 1.0 ONLY for a tub reprint if the 0.25 mm
                           # can-to-floor check fails - the relief variant
                           # must pass a build run before printing (it was
                           # verified 2026-12-01 by a scratch build run).
MOTOR_PCB_D = 20.2
ENCODER_JST_HALF_X = 3.75                      # PA2.0-6P plug half-width in X (plug 7.5 mm wide)
ENCODER_JST_HALF_Y = 4.75                      # PA2.0-6P plug half-width in Y (plug 9.5 mm deep)
                                               # Plug X max = 11.0+3.75 = 14.75; Buck #1 PCB X min
                                               # is 17.0 (centre 44.0) -> 2.25 mm gap, guarded by
                                               # the Tub_JST_to_Buck1 margin in build_all.py.
GEAR_54T_D = 32.0                              # OUTSIDE-DIAMETER ENVELOPE, NOT a pitch diameter.
GEAR_MESH_VERIFIED = False                     # Gear mesh UNVERIFIED (finding 6): pinion unmodelled.
GEAR_54T_Y = 61.0
MOTOR_PINION_TEETH = 12                       # Liam measured 12T 2026-11-30; 54/12 = 4.5
                                               # matches the 1:4.5 gearbox ratio in the docs.
                                               # Pinion module / pitch diameter STILL OPEN:
                                               # modelled centre distance motor shaft (11.0,
                                               # 37.0) to wheel axle (0.0, 32.5) is
                                               # hypot(11.0, 4.5) = 11.885 mm, giving module
                                               # m = 2*11.885/(12+54) = 0.360 mm — NOT a
                                               # standard module (0.35 -> a = 11.55 mm;
                                               # 0.4 -> a = 13.20 mm). And the modelled
                                               # gear dia 32.0 mm cannot be the pitch dia
                                               # (54T at m = 0.36 has pitch dia 19.4 mm;
                                               # 32.0 as pitch dia would need a = 19.6 mm).
                                               # So either GEAR_54T_D is an envelope, not
                                               # a pitch diameter, or the modelled motor /
                                               # axle positions are off. Pinion is NOT
                                               # modelled; measure the 54T gear pitch dia
                                               # (or tip dia) and the real shaft-to-axle
                                               # centre distance on hardware before trusting
                                               # the mesh. GEAR_54T_D is an outside-diameter
                                               # ENVELOPE, not a pitch diameter; GEAR_MESH_VERIFIED = False.
# NO. 8 rear axle: TWO independent Ø4.0 mm wheel shafts (BOM: 'Rear wheel
# shafts | 2 | Ø4 mm'), one per wheel — NOT a single through-axle. The kit is
# dual-motor independent drive ('active differential'), so a through-axle
# would lock the wheels together and does not exist in the kit. Each shaft
# runs from the motor-bracket bearing (Y = +/-49.0) out to the wheel outer
# face (Y = +/-91.0); the MF84ZZ bearings (NO. 9, x4) support them.
REAR_AXLE_D = 4.0
REAR_AXLE_Y_IN = 49.0
REAR_AXLE_Y_OUT = REAR_TRACK / 2.0 + WHEEL_W / 2.0  # 91.0 mm, wheel outer face
MOTOR_BRACKET_FLANGE_H = 3.0                  # NO. 6 motor bracket flange on NO. 1 (Z = 21..24)

# MG996R servo (NO. 11) horizontally on NO. 13 L-brackets; upward (+Z) horn NO. 12 at X = 128.0
SERVO_X_REAR = 84.5                           # Body X in [84.5, 125.5]
SERVO_LEN_X = 41.0
SERVO_WIDTH_Y = 40.0
SERVO_THICK_Z = 20.0
SERVO_Z_BOT = NO1_Z_TOP + 1.5                 # 22.5 mm
SERVO_FLANGE_X = 112.5                        # Flange X in [112.5, 115.0]
SERVO_SPLINE_X = SERVO_X_REAR + SERVO_LEN_X + 2.5  # 128.0 mm (ahead of X_NO2_FRONT = 124.5!)
SERVO_SPLINE_Y = 10.25
SERVO_SPLINE_Z = SERVO_Z_BOT + SERVO_THICK_Z / 2.0  # 32.5 mm
SERVO_HORN_BALL_R = 13.0                      # Ball joint at Z = 45.5 mm, horn tip Z = 48.5 mm

# NO. 14 fan sector arm plates supported by NO. 22 brass standoffs at NO1_SECTOR_STANDOFF_HOLES
SECTOR_THICKNESS = 3.0
SECTOR_Z_BOT = 44.5                           # Z = 44.5..47.5 mm

# 3S 18650 Battery Pack (55.0 x 68.0 x 20.0 mm, internal BMS UNVERIFIED - assumed, not confirmed, 10 cm leads exiting -Y)
BAT_CX = 54.6                                 # X in [27.1, 82.1] -> 2.35 mm ahead of motors & 2.40 mm behind servo
BAT_LEN_X = 55.0
BAT_LEN_Y = 68.0                              # Y in [-34.0, +34.0] -> 2.64 mm clear of mid-standoff hex CORNERS (39.35 - 2.71 = 36.64) / 3.00 mm to the flats (39.35 - 2.35 = 37.0). The old "+/-36.35" was wrong (finding 23): it implied a legacy dia-6.0 round standoff; the real NO.23 is a 4.7 mm A/F hex.
BAT_HEIGHT_Z = 20.0                           # Z in [21.0, 41.0]

# Included NO. 34 Mini Snap-in Rocker Switch (KCD11: exact 13.75 x 9.0 mm cutout per user 2D CAD)
NO34_CUTOUT_L = 13.75                         # Along X
NO34_CUTOUT_W = 9.0                           # Along Y
NO34_CUTOUT_R = 0.4
NO34_TUB_CENTER = (65.0, -66.5)               # Right (-Y) flared wing of exo_lower_tub
NO2_SWITCH_CENTER = (32.58, -37.0)            # Stock acrylic plate NO. 2 KCD11 cutout centre (x_rear 18.58 + 14.0, -37.0); used by the NO.2 cutout only
NO34_BODY_L = 13.3                            # KCD11 switch body below the bezel, along X (vendor body/cutout 13.5 x 8.5 mm)
NO34_BODY_W = 8.5                             # KCD11 switch body width, along Y (was 8.6, 0.1 mm wider than the vendor 8.5 mm body)
NO34_BODY_H = 10.5
NO34_BEZEL_L = 15.5  # KCD11 bezel (flange) above the tub floor, along X
NO34_BEZEL_W = 10.8  # Bezel width along Y (bezel north edge at Y -61.1
                     # for the tub switch at (65.0, -66.5))
# Stock-kit switch solid position: the solid sits 0.1 mm toward +Y inside its
# cutout, so it clears the (35, -44) NO.23 standoff. Body Y [-41.15, -32.65]
# vs cutout Y [-41.5, -32.5]. Install the (35, -44) standoff with a hex flat
# facing the switch. Clearance to the standoff is now ~0.50 mm: Liam measured
# the standoff at 4.7 mm A/F 2026-11-30 (flat 2.35 mm from the axis, standoff
# top edge Y = -41.65; switch body bottom edge Y = -41.15), and the KCD11 body
# at ~8.5 mm (confirms the modelled 8.5 mm). "Around 8.5" means the gap could
# be ~0.4 mm if the real body is 8.6 mm — still clear, but check on assembly.
# DC contact rating UNKNOWN (finding 9): read it off the switch body before
# the first full-power run. The 10 A fuse protects the battery lead/wiring,
# NOT the switch - if the switch is rated <10 A DC it is the weak link. If
# rated <10 A DC, fit a fuse at/below the switch DC rating (re-check stall
# current first) or fit a 10 A DC-rated switch. See docs/WIRING.md.
NO34_SWITCH_SOLID_CENTER = (32.58, -36.9)

# External DC5521 Female Charging Jack Zip-Tie Mount on -Y Wing ahead of NO. 34 Switch
DC5521_JACK_CX = 83.0                         # X in [77.75, 88.25 mm] (ahead of NO. 34 X_max = 71.9)
DC5521_JACK_D = 10.5                          # Z in [39.0, 49.5 mm]: 1.5 mm below the tub-floor
                                               # bottom (51.0); was flush at 51.0 (0.0 mm, touching)
                                               # - lowered 2026-11-30, finding 5.
DC5521_DROP_BELOW_FLOOR = 1.5                 # Jack top to tub-floor-bottom gap (was 0.0 mm).
DC5521_JACK_Y_OUTER = -74.0                   # Barrel mouth flush at -Y wing edge (-74.5 mm)
DC5521_JACK_LEN_Y = 30.0                      # Y in [-74.0, -44.0 mm] (9.0 mm clear of battery -35.0 mm)
DC5521_ZIP_SLOTS = [(77.5, -66.5), (88.5, -66.5)]  # 2.2 x 4.5 mm zip-tie slots on -Y wing

# Amass XT30 discharge connector (REFERENCE model, not caliper-verified).
# Source: Amass XT30U manual (Rotorama PDF): female 10.2 x 5.2 x 12.4 mm, male
# 10.2 x 5.2 x 13.7 mm, contact pitch 5.0 mm, 15 A cont. (18 AWG) / 20 A cont.
# (16 AWG) / 30 A momentary. Modelled as a mated-pair envelope 10.2 (X) x 20.0
# (Y) x 5.2 (Z) mm; mated length 20.0 mm is an envelope, not a measured value
# (engagement overlap unknown). Battery leads are not modelled.
XT30_SIZE_X = 10.2
XT30_SIZE_Y = 20.0
XT30_SIZE_Z = 5.2
XT30_CENTER = (73.5, -48.0)                      # X in [68.4, 78.6], Y in [-58.0, -38.0]: 4.0 mm clear of battery -Y face (-34.0), under exo_lower_tub (floor Z 51.0), clear of motor brackets (X <= 38) and servo (X >= 84.5)
XT30_Z_CENTER = 31.0                             # Z in [28.4, 33.6], inside battery Z [21.0, 41.0]
XT30_ZIP_SLOTS = [(66.0, -48.0), (81.0, -48.0)]  # 2.2 x 4.5 mm zip-tie slots in exo_lower_tub floor, 1.3 mm outside XT30 X edges (68.4 / 78.6)

# 10 A inline automotive blade fuse (ATO) holder on the -Y wing (A-C1, assembly
# audit 2026-11-30). The fuse used to live on the XT30 lead under the solid tub
# floor (unreachable without lifting the tub). It now sits under the -Y wing,
# zip-tied through FUSE_ZIP_SLOTS, beside the KCD11 switch and DC5521 jack, on
# the battery + lead between the XT30 and the KCD11 — reachable from the -Y side
# without lifting the tub. Cap faces down (-Z): open it from below.
# REFERENCE envelope, not caliper-measured: typical inline ATO holder body
# ~25 x 16 x 14 mm (the ATO fuse itself is 19.1 x 5.1 x 18.5 mm). Long axis along Y.
# Centre (46.0, -60.0): X in [38.0, 54.0], Y in [-72.5, -47.5] (outer face
# 2.0 mm inside the wing edge Y = -74.5 - was flush, 0.0 mm margin, finding 28),
# Z in [35.9, 49.9] (1.1 mm below the tub floor; was 36.9..50.9, 0.1 mm -
# lowered 1.0 mm 2026-11-30, finding 5).
# Clearances: 4.35 mm to the KCD11 body (X >= 58.35), 14.4 mm to the XT30
# (X >= 68.4), 23.75 mm to the DC5521 jack (X >= 77.75), 13.5 mm to the battery
# (Y >= -34.0), 5.5 mm to the rear wheel (X <= 32.5).
FUSE_HOLDER_CENTER = (46.0, -60.0)
FUSE_HOLDER_SIZE = (16.0, 25.0, 14.0)  # (X, Y, Z); long axis along Y
FUSE_HOLDER_Z_CENTER = 42.9
FUSE_ZIP_SLOTS = [(41.0, -63.0), (51.0, -63.0), (41.0, -69.0), (51.0, -69.0)]
# 4.5 x 2.2 mm zip-tie slots in the tub floor (two ties across the holder, at
# Y = -63.0 and -69.0). Finding 28: the old slots at X = 36.0/53.0 were
# off-centre - the X = 36.0 slot (33.75..38.25) lay 2.0 mm outside the holder
# face (X = 38.0), so the tie missed the holder. New slots at X = 41.0/51.0
# (38.75..43.25 / 48.75..53.25) sit inside the holder footprint, 2.25 mm
# from each face. Tightest gaps: 4.88 mm to the KCD11 cutout (X = 58.1),
# ~3.6 mm to the nearest LMD diagonal slot (corner (36.25, -54.75), bottom edge
# Y ~= -58.3; fuse slot top edge Y = -61.9).

# Stock Acrylic Plate NO. 2 (reference only in stock_kit_assembly; replaced by exo_lower_tub in v2)
NO2_THICKNESS = 3.0
NO2_STANDOFF_H = 30.0
NO2_Z_BOT = NO1_Z_TOP + NO2_STANDOFF_H        # 51.0 mm

# ---------------------------------------------------------------------------
# v2 Low-Profile Sculpted Exo-Cage Stack Heights (Ground = 0)
# Total height = 188.5 mm (RPLIDAR A1M8-R5 scan plane = 182.5 mm, -15.5 mm vs v1)
# ---------------------------------------------------------------------------
EXO_FLOOR_T = 3.0

# Level 1: exo_lower_tub (Floor Z = 51..54 mm, Pillars Z = 54..92 mm -> 41.0 mm print height)
EXO_LOWER_Z_BOT = 51.0
EXO_LOWER_Z_TOP = EXO_LOWER_Z_BOT + EXO_FLOOR_T     # 54.0 mm
EXO_LOWER_PILLAR_H = 38.0                           # Clear vertical space 54..92 mm (30.4 mm LMD heatsink top = 89.5 mm)
EXO_REAR_SPACER_H = EXO_LOWER_Z_BOT - (NO1_Z_TOP + MOTOR_BRACKET_FLANGE_H)  # 27.0 mm
EXO_REAR_SPACER_D = 6.0  # Spacer dia (finding 25): was dia 7.6 mm, which overhung the 54.0 mm NO.6 bracket foot (X -16..38 at centres -13/35) by 0.8 mm each side. Dia 6.0 sits flush on the foot (edge-to-edge 0.0 mm, compressive load only); wall around the dia-3.2 bore is (6.0-3.2)/2 = 1.4 mm. Do not go back to 7.6 without widening the foot.
EXO_REAR_SPACER_PAD_X = 6.0  # Base pad (blind round 4 minor): 6.0 x 9.0 x
EXO_REAR_SPACER_PAD_Y = 9.0  # 1.0 mm pad under the spacer, widened in Y
EXO_REAR_SPACER_PAD_H = 1.0  # (foot Y 38..50 gives room; foot X ends
                             # 3.0 mm from the spacer centres, so the pad
                             # is flush with the foot X faces at 0.0 mm).
                             # Bearing area 28.3 -> 54.0 mm^2, Y-wall 1.4 -> 2.9 mm.

# Level 2: exo_upper_deck (Floor Z = 92..95 mm, Pillars Z = 95..130.5 mm -> 38.5 mm print height)
EXO_UPPER_Z_BOT = EXO_LOWER_Z_TOP + EXO_LOWER_PILLAR_H  # 92.0 mm
EXO_UPPER_Z_TOP = EXO_UPPER_Z_BOT + EXO_FLOOR_T         # 95.0 mm
EXO_UPPER_PILLAR_H = 35.5                           # Clear vertical space 95..130.5 mm (Jetson top = 127.5 mm)

# Level 3: exo_lidar_crown (Solid 3.0 mm insulating bridge Z = 130.5..133.5 mm + STC cradle Z = 138.0 mm)
EXO_CROWN_Z_BOT = EXO_UPPER_Z_TOP + EXO_UPPER_PILLAR_H  # 130.5 mm
EXO_CROWN_T = 3.0
LIDAR_BOSS_H = 0.0                                  # RPLIDAR A1M8-R5 stands directly on its 4 integral legs
LIDAR_BASE_Z = EXO_CROWN_Z_BOT + EXO_CROWN_T + LIDAR_BOSS_H  # 133.5 mm (A1M8-R5 leg feet on flat crown top)
LIDAR_LEG_H = 25.0                                  # 4x hex M2.5 standoffs Z = 133.5..158.5 (plat 164.0, top 188.5)
LIDAR_SCAN_Z = LIDAR_BASE_Z + 49.0                  # 182.5 mm (-11.5 mm vs v1)
LIDAR_TOP_Z = LIDAR_BASE_Z + 55.0                   # 188.5 mm (-15.5 mm vs v1)

# ---------------------------------------------------------------------------
# Level 1: exo_lower_tub Footprint, Mounting Slots & Electronics (Z_top = 54.0 mm)
# ---------------------------------------------------------------------------
# Tub overhang (finding 27, documented, NOT fixed by moving geometry):
# NO.1 X_min is -18.0, so the tub rear overhangs NO.1 by 12.5 mm
# (-30.5..-18.0) as a cantilever; the Pico rear mount holes (-21.2) sit
# 3.2 mm beyond the NO.1 edge, supported only by the 3.0 mm PETG tub floor.
# The wings overhang NO.1 by 19.5 mm/side (74.5 vs 55.0). Mitigation
# (blind round 2, finding 14): two Pico flanking ribs (PICO_RIB_*,
# exo_chassis.py) stiffen the rear overhang; (blind round 4, Major 11)
# two wing root ribs (WING_RIB_*, 2.0 x 8.0 mm on the tub-floor top at
# the wing roots, outboard of the LM18200 PCBs) stiffen the wings - an
# under-wing rib is not printable support-free (the tub prints floor-down,
# so anything below the floor bottom needs support). Consequence: run the
# flex test in docs/ASSEMBLY.md on assembly (500 g load, <= 0.5 mm at the
# Pico corner, <= 1.0 mm at the wing tips); if a wing tip fails, raise
# WING_RIB_H 8.0 -> 12.0 mm and re-run the build.
# Shortening the tub would trap the Pico (X -26..-5) and the wings carry
# the drivers, so the overhang stays; guarded by the overhang regression
# print in build_all.py.
EXO_LOWER_X_MIN = -30.5
EXO_LOWER_X_MAX = X_NO2_FRONT                       # 124.5 mm (155.0 mm total length <= 180 mm)
EXO_LOWER_WING_HALF_Y = 74.5                        # 149.0 mm flared waist width (<= 180 mm)

EXO_LOWER_OUTLINE_PTS = [
    (EXO_LOWER_X_MIN, -55.0),
    (27.5, -55.0),
    (34.5, -EXO_LOWER_WING_HALF_Y),
    (93.5, -EXO_LOWER_WING_HALF_Y),
    (97.5, -54.0),
    (106.8, -52.5),
    (108.5, -36.3),
    (EXO_LOWER_X_MAX, -36.3),
    (EXO_LOWER_X_MAX, 36.3),
    (108.5, 36.3),
    (106.8, 52.5),
    (97.5, 54.0),
    (93.5, EXO_LOWER_WING_HALF_Y),
    (34.5, EXO_LOWER_WING_HALF_Y),
    (27.5, 55.0),
    (EXO_LOWER_X_MIN, 55.0),
]

# Stock NO. 1 anchor holes in exo_lower_tub
EXO_TUB_MID_SLOT_X = 60.8                           # Covers both 87 mm (59.44) & 100 mm (62.08) NO. 1 CAD variants
EXO_TUB_MID_SLOT_LEN = 6.5
EXO_TUB_MID_SLOT_W = 3.3

# Exo-pillars Deck 1 -> Deck 2 (bolts cleanly outside Jetson X in [18, 98])
# Blind round 5, minor m1: front pillars were (101.5, +/-47.5); the 9x9
# pillar's outer corner sat 0.62 mm from the tub outline segment
# (97.5, 54) -> (106.8, 52.5), below the 2.20 mm rule. Moved 1.8 mm
# inboard to +/-45.7: corner distance is now 2.40 mm (sharp corner,
# conservative - the 2.0 mm rounded corner gives more), guarded by the
# Tub_front_pillar_to_outline margin in build_all.py. The motor-wire
# envelopes (MOTOR_WIRE_TOP_A/B) move with it: their Y1 drops 42.5 ->
# 40.7 to keep 0.5 mm clear of the pillar face at Y = 41.2.
EXO_LOWER_TO_UPPER_BOLTS = [
    (-2.0, -48.0),
    (-2.0, 48.0),
    (101.5, -45.7),
    (101.5, 45.7),
]

# Floor pass-through slots on exo_lower_tub
EXO_TUB_ENCODER_SLOT = (11.0, 0.0, 16.0, 38.0, 3.0)  # Clears upward PA2.0-6P Dupont plugs (X = 11, Y = +/-10.6 +/-4.75)
EXO_TUB_FRONT_SLOT = (95.5, 0.0, 9.5, 24.0, 2.5)     # Routes servo + buck trunk cables AND the 4 motor
                                               # power wires (LMD OUT1/OUT2 -> RS365) ahead of MPU6050.
                                               # Motor-wire envelope in MOTOR_WIRE_* below (blind round 2,
                                               # finding 5): on the tub top from the LMD OUT terminals
                                               # (85.5, +/-40.5) east to X 99..103, inboard to the slot,
                                               # down through it, then west under the tub on the
                                               # centreline (Y +/-3, Z 44..47) to X = 11 and out to the
                                               # motor end-cap terminals. See docs/WIRING.md.

# Motor power-wire envelope (blind round 2, finding 5): 4 wires, 2 per
# side, modelled as one keepout compound (electronics.make_motor_wire_routing).
# Top runs sit 0.5 mm above the tub floor (Z 54.5..57.0) and 0.5 mm below the
# LMD PCB bottoms (57.5); the under-tub runs sit 1.5 mm above the servo top
# (42.5) and 3.0 mm above the battery top (41.0), 4.0 mm below the tub floor
# (51.0). Fan-out stops 1.1 mm short of the Hall PCB faces (Y +/-14.6) and
# 3.75 mm below the encoder JST plugs (Z 50.75). Tuples are (X0, X1, Y0, Y1)
# at the +Y side - mirror Y for the -Y side; the centreline run is shared.
MOTOR_WIRE_Z_TOP_BOT = 54.5
MOTOR_WIRE_Z_TOP_TOP = 57.0
MOTOR_WIRE_Z_BOT = 44.0
MOTOR_WIRE_Z_TOP = 47.0
MOTOR_WIRE_TOP_A = (88.0, 101.0, 38.5, 40.7)      # Along the LMD OUT terminals, under the PCB east edge (Y1 40.7 keeps 0.5 mm clear of the front pillars at Y = 41.2, blind round 5 m1; still covers the OUT terminals at Y = +/-40.5)
MOTOR_WIRE_TOP_B = (99.0, 103.0, 11.0, 40.7)       # Inboard to the front slot (0.5 clear of the (101.5, +/-45.7) pillars, blind round 5 m1)
MOTOR_WIRE_TOP_C = (93.0, 103.0, 10.0, 11.0)       # Along the front-slot edge to the drop (above the floor)
MOTOR_WIRE_DROP = (94.0, 97.0, 10.0, 11.0)         # Down through the front slot, Z 44..54.5 - inside the
                                               # slot's straight section (the slot's 2.5 mm corner radii
                                               # narrow it to X 92.2..98.8 at Y 11.75; a drop at X 99..100
                                               # clipped the corner by 3.09 mm^3 in the first build run)
MOTOR_WIRE_JOG = (94.0, 97.0, 2.0, 11.0)          # Under-tub jog to the centreline, Z 44..47
MOTOR_WIRE_CENTER = (11.0, 100.0, -3.0, 3.0)      # Shared centreline run west, Z 44..47
MOTOR_WIRE_FANOUT = (9.0, 13.0, 2.0, 13.5)        # Out to the motor end-cap terminals, Z 44..47

# 1) Raspberry Pi Pico (RP2040): 21 x 51 mm on 4 mm M2 standoffs (+Y Micro-USB)
PICO_CENTER = (-15.5, 0.0)                          # X in [-26.0, -5.0], Y in [-25.5, +25.5]
PICO_WID_X = 21.0
PICO_LEN_Y = 51.0
PICO_STANDOFF_H = 4.0
PICO_MOUNT_HOLES = [
    (-15.5 + dx, dy)
    for dx in (-5.7, 5.7)
    for dy in (-23.5, 23.5)
]
# Pico flanking ribs (blind round 2, finding 14; +Y rib moved blind round 4,
# Major 10): the tub rear overhangs NO.1 by 12.5 mm and the Pico rear mounts
# sit 3.2 mm past the NO.1 edge on 3.0 mm PETG only. Two support-free ribs on
# the tub-floor top flank the Pico and tie the overhang back past the NO.1
# edge (X1 = -16.0 is 2.0 mm past the NO.1 edge at -18.0). The -Y rib
# (Y -30.0..-27.5) clears the Pico PCB (Y +/-25.5) by 2.0 mm and the pin
# headers (Y +/-24.5) by 3.0 mm; rib X -29.0 leaves a 1.5 mm wall to the tub
# rear edge (-30.5). The +Y rib was at Y 27.5..30.0 - it BLOCKED any
# Micro-USB plug into the Pico (plug Y 26.8..34.5, Z 59..62 overlaps the rib
# X -19.3..-16, Y 27.5..30, Z 59..62), so it moved to Y 36.0..38.5: the plug
# now clears it by 1.5 mm and the east cable run (Y 30..34) by 2.0 mm, and
# the rib still crosses the NO.1 edge. If the ASSEMBLY.md flex test fails,
# raise PICO_RIB_H to 12.0 and PICO_RIB_T to 3.5 and re-run the build.
PICO_RIB_X0 = -29.0
PICO_RIB_X1 = -16.0
PICO_RIB_Y_IN_NEG = 27.5
PICO_RIB_Y_IN_POS = 36.0
PICO_RIB_T = 2.5
PICO_RIB_H = 8.0

# Wing root ribs (blind round 4, Major 11 - the wings finally get ribs).
# The wings overhang NO.1 by 19.5 mm/side (74.5 vs 55.0) on 3.0 mm PETG
# with no rib; the flex test was the only guard. Two support-free ribs on
# the tub-floor TOP at the wing roots (just outboard of the LM18200 PCBs)
# deepen the section from 3.0 mm to 11.0 mm where the cantilever moment is
# highest. +Y rib Y 59.0..61.0 (1.25 mm clear of the left LMD PCB edge
# 57.75, 2.0 mm clear of the +Y vent slot at Y 63..70); -Y rib Y
# -60.5..-58.5 (0.75 mm clear of the right LMD PCB edge -57.75, 0.6 mm
# clear of the KCD11 bezel north edge -61.1, 1.4 mm clear of the fuse zip
# slots at Y -61.9). Both 2.0 mm thick (the -Y gap between bezel and LMD
# is only 3.35 mm, so 2.0 mm is the thickest rib that fits with margins).
# X 40..90 (clear of the pillars at 97..106 and the front slot at 90.75).
# The flex test in docs/ASSEMBLY.md stays as the verification: if a wing
# tip still fails, raise WING_RIB_H 8.0 -> 12.0 mm and re-run the build.
WING_RIB_X0 = 40.0
WING_RIB_X1 = 90.0
WING_RIB_Y_IN_POS = 59.0
WING_RIB_Y_IN_NEG = -60.5
WING_RIB_T = 2.0
WING_RIB_H = 8.0

# 2) Dual LM18200 / LMD18200 Motor Drivers (user's photo: 59.0 x 34.5 x 1.6 mm, 52.5 x 28.5 mm M3 pitch)
LMD_LEN_X = 59.0
LMD_WID_Y = 34.5
LMD_PITCH_X = 52.5                                  # +/-26.25 mm from PCB center
LMD_PITCH_Y = 28.5                                  # +/-14.25 mm from PCB center
LMD_STANDOFF_H = 3.5                                # Z_pcb = 57.5; Z_pcb_top = 59.1 mm
LMD_HEATSINK_H = 30.4                               # Caliper-measured 7-fin heatsink -> Z_top = 89.5 (< 92.0!)
LMD_LEFT_CENTER = (62.5, 40.5)                      # X in [33.0, 92.0], Y in [+23.25, +57.75]
LMD_RIGHT_CENTER = (62.5, -40.5)                    # X in [33.0, 92.0], Y in [-57.75, -23.25]
LMD_DIAG_SLOT_LEN = 6.8                             # 45-deg radial M3 slots for multi-batch clone fit
LMD_DIAG_SLOT_W = 3.3
# Driver bulk decoupling (blind round 5, minor m8): 1000 uF / 25 V low-ESR
# electrolytic (dia 10.0 x 20.0 mm, lying on the OUT terminal block, axis
# along X) + 1 uF ceramic bypass (3.2 x 1.6 x 1.6 mm on the PCB just west
# of the terminal). Electrolytic centre Z 74.95 = OUT-terminal screw-top
# Z 69.95 (z_pcb_top 59.1 + terminal 10.5 + screw 0.35) + radius 5.0, so
# the cap rests on the screw heads, top Z 79.95, 12.05 mm clear of the
# upper deck (92.0). See electronics.make_lmd18200_driver.
LMD_BULK_CAP_D = 10.0
LMD_BULK_CAP_L = 20.0
LMD_BULK_CAP_CZ = 74.95
LMD_BULK_CAP_CERAMIC = (3.2, 1.6, 1.6)

# Electronics fastener scheme (blind round 2, finding 7): male-female brass
# threaded standoffs everywhere a PCB sits on a printed floor. The male stud
# goes DOWN through the floor hole/slot + a hex nut under the floor; the screw
# from above goes through the PCB into the female top. Stud length = 3.0 mm
# floor + nut thickness (M2 nut 1.6, M2.5 nut 2.0, M3 nut 2.4), rounded up to
# the next stocked stud length; top-screw length = PCB thickness + engagement
# (engagement >= 3.0 mm, i.e. >= 1x thread dia for M2/M2.5/M3). The standoffs
# are modelled as plain cylinders (envelopes); the studs/nuts/top screws are
# specified here and in docs/ASSEMBLY.md, not modelled as solids (a modelled
# screw shank inside the solid standoff cylinder would be a false overlap).
# Full table: docs/ASSEMBLY.md "Electronics fasteners (finding 7)".
# NOT specified here (measure on hardware): MG996R servo mounting screws,
# RS365 motor-to-bracket screws. LiDAR leg thread depth: verify >= 2.5 mm.
PICO_FASTENERS = "M2x4 male-female standoff, M2x5 stud, M2 nut under floor, M2x4 top screw (1.0 PCB + 3.0 engagement)"
LMD_FASTENERS = "M3x3.5 male-female standoff, M3x6 stud, M3 nut under floor, M3x5 top screw (1.6 PCB + 3.4 engagement)"
IMU_FASTENERS = "M3x4 male-female standoff, M3x6 stud, M3 nut under floor, M3x5 top screw (1.6 PCB + 3.4 engagement)"
JETSON_FASTENERS = "M2.5x4 male-female standoff, M2.5x5 stud, M2.5 nut under deck, M2.5x5 top screw (1.6 PCB + 3.4 engagement)"
JETSON_NUT_T = 2.0  # M2.5 hex nut under the deck (5.0 mm A/F): Z 90..92,
JETSON_NUT_AF = 5.0  # 0.5 mm above the LM18200 heatsink tops (89.5) at
                     # (80, +/-43) - static fastener vs static heatsink,
                     # guarded as Jetson_nut_to_LMD_heatsink_Z in build_all.py
LIDAR_LEG_TOP_SCREW_L = 8.0                    # M2.5x8: 5.5 platform + 2.5 engagement into the 25 mm leg (verify leg thread depth >= 2.5 mm)
LIDAR_LEG_STUD_L = 5.0                         # Factory leg male M2.5 stud: 3.0 crown floor + 2.0 M2.5 nut under crown, flush. ASSUMED male-female legs (blind round 5 m4): modelled on the leg in electronics.make_rplidar_a1m8; if the real legs are female-female, use M2.5x8 screws from below the crown instead - see docs/ASSEMBLY.md. (Liam 2026-12-01: the leg screws look female-threaded, top/bottom end unconfirmed - the fit-test lidar_legs piece decides which kind the legs are.)
CAM_BAY_BOLT_L = 10.0                          # M3x10 + M3 hex nut under deck: 3.0 mount base + 3.0 deck floor + 2.4 nut + 1.6 protrusion
PICAM_M2_SCREW_L = 10.0                        # M2x10 + M2 nut behind the mount wall: 1.2 PCB + 3.0 standoff + 3.0 wall + 1.6 nut + 1.2 protrusion

# 3) Dual 5V Buck Converters centered longitudinally between left & right LM18200s
# Buck #1 XL4015 5 A CC/CV (approved by Liam 2026-11-30; 54 x 23 x 18 mm,
# set 5.10-5.15 V, Jetson + USB) at (44.0, 10.5): X in [17.0, 71.0],
# Y in [-1.0, +22.0]. Gaps: 1.0 mm to the IMU (X = 72.0), 2.25 mm to the
# encoder JST plugs (X max 14.75), 1.25 mm to the left LM18200 PCB
# (Y = 23.25), 1.0 mm to Buck #2. Moved +2.0 mm in X 2026-11-30 (was 42.0)
# for the encoder-JST clearance (finding 4). The 46.5 mm strip between
# the two LM18200 PCBs cannot fit 23 + 20 mm of bucks with 2.20 mm margins
# everywhere (23 + 20 + 3 x 2.20 = 49.6 > 46.5), so the buck gaps are
# 1.0 mm by design — static screwed-down PCBs, no moving parts — and the
# hard 0.0 mm^3 interference check is the gate; see build_all.py
# MARGIN_MIN_OVERRIDES. X min 17.0 clears the encoder JST plugs (X max 14.75).
# Blind round 5, minor m2: the Y gaps were 1.0 / 1.0 / 1.5 (LMD-left /
# inter-buck / LMD-right); the outer gaps now take the slack the strip
# allows, 1.25 / 1.0 / 1.25, and the Buck #2 coil lane (PWR_BUCK2_OVER
# to the modelled 12x12 inductor) widens 0.35 -> 0.60 mm. The 1.0 mm
# inter-buck gap is kept: it is the fit-test bucks piece's ridge, and
# the pockets cannot grow in Y without closing it. ASSUMPTION: the
# 54x23 / 45x20 module sizes and the centred 12x12 inductor are listing
# values, NOT measured on Liam's modules. The fit-test bucks piece
# (cad/src/fit_test.py: make_fit_test_bucks) is the gate: if a real
# module does not drop into its pocket or the tie does not pass beside
# its real inductor, measure the module and resize here.
BUCK1_CENTER = (44.0, 10.5)
BUCK1_SIZE = (54.0, 23.0, 18.0)
# Buck #2 LM2596 3 A (approved by Liam 2026-11-30; 45 x 20 x 14 mm, 5 V,
# servo only) at (39.0, -12.0): X in [16.5, 61.5], Y in [-22.0, -2.0].
# Gaps: 10.5 mm to the IMU, 1.25 mm to the right LM18200 PCB (Y = -23.25),
# 1.0 mm to Buck #1. (Blind round 5, minor m2: see the Buck #1 note.)
BUCK2_CENTER = (39.0, -12.0)
BUCK2_SIZE = (45.0, 20.0, 14.0)
# Buck floor slots (finding 10): these are ZIP-TIE slots, NOT mounting-hole
# positions. Retention is a 2.0 mm VHB foam pad under each PCB (modelled in
# electronics.make_buck_converter, with the tie slots cut through it) plus
# 1 zip-tie per buck through both slots, over the module. The +/-13.0 mm
# positions are UNSOURCED - the real XL4015/LM2596 modules may have no holes
# there - so do NOT screw through these slots unless the hole positions are
# verified on the bought modules.
# Tie lane (blind round 2, finding 22): the modelled inductor is a 12 x 12 mm
# block at the module CENTRE (electronics.make_buck_converter), full height
# (14 mm on Buck #1, 10 mm on Buck #2) - the old tie at the centreline Y ran
# straight OVER it. The tie slots are therefore offset 8.0 mm toward the
# inter-buck gap, so the tie runs in the clear lane beside the inductor:
# the lane must be >= 6.0 + 1.25 = 7.25 mm off centre to clear the inductor
# (tie ~2.5 mm wide) and <= 10.0 - 1.25 = 8.75 mm to stay on the 20 mm-wide
# Buck #2 PCB; 8.0 mm gives 0.75 mm on both sides. Verify the REAL modules'
# inductor position on hardware - if the real inductor is wider than 12 mm
# or off-centre, re-route the tie into the clear lane beside it.
BUCK_TIE_Y_OFFSET = 8.0
BUCK_SLOT_HOLES = [
    (BUCK1_CENTER[0] + dx, BUCK1_CENTER[1] - BUCK_TIE_Y_OFFSET)
    for dx in (-13.0, 13.0)
] + [
    (BUCK2_CENTER[0] + dx, BUCK2_CENTER[1] + BUCK_TIE_Y_OFFSET)
    for dx in (-13.0, 13.0)
]
BUCK_SLOT_LEN = 6.0
BUCK_SLOT_W = 3.2

# 4) MPU6050 (GY-521) IMU: 16 x 21 mm on 4 mm M3 standoffs ahead of bucks
IMU_CENTER = (80.0, 0.0)                            # X in [72.0, 88.0], Y in [-10.5, +10.5] (moved +3.0 mm east 2026-11-30 so the 54 mm XL4015 clears it by 3.0 mm; front-slot margin 2.75 mm)
IMU_WID_X = 16.0
IMU_LEN_Y = 21.0
IMU_STANDOFF_H = 4.0
IMU_MOUNT_HOLES = [
    (80.0, -7.75),
    (80.0, 7.75),
]

# ---------------------------------------------------------------------------
# Level 2: exo_upper_deck (149.0 x 121.0 mm compact Jetson & camera deck, Z_top = 95.0 mm)
# ---------------------------------------------------------------------------
EXO_UPPER_X_MIN = -10.0                             # Aligned with exo_lidar_crown X_min; exposes Pico behind -10 mm
EXO_UPPER_X_MAX = 139.0                             # 149.0 mm length (<= 180 mm A1 mini bed)
EXO_UPPER_MID_HALF_Y = 60.5                         # 121.0 mm width (<= 180 mm A1 mini bed)
EXO_UPPER_NOSE_HALF_Y = 46.0

EXO_UPPER_OUTLINE_PTS = [
    (EXO_UPPER_X_MIN, -EXO_UPPER_MID_HALF_Y),
    (103.5, -EXO_UPPER_MID_HALF_Y),
    (115.0, -EXO_UPPER_NOSE_HALF_Y),
    (EXO_UPPER_X_MAX, -EXO_UPPER_NOSE_HALF_Y),
    (EXO_UPPER_X_MAX, EXO_UPPER_NOSE_HALF_Y),
    (115.0, EXO_UPPER_NOSE_HALF_Y),
    (103.5, EXO_UPPER_MID_HALF_Y),
    (EXO_UPPER_X_MIN, EXO_UPPER_MID_HALF_Y),
]

# Roof pillars exo_upper_deck -> exo_lidar_crown (strictly outboard of Jetson Y = +/-50.0)
EXO_UPPER_TO_CROWN_BOLTS = [
    (4.0, -55.5),
    (4.0, 55.5),
    (95.0, -55.5),
    (95.0, 55.5),
]

# NVIDIA Jetson Nano 2GB (P3542: 80 x 100 x 29 mm on 4 mm M2.5 standoffs -> Z = 99..127.5 mm)
JETSON_X_MIN = 18.0                                 # Carrier X in [18.0, 98.0], Y in [-50.0, +50.0]
JETSON_STANDOFF_H = 4.0
JETSON_SLOT_XS = [JETSON_X_MIN + 4.0, JETSON_X_MIN + 62.0]   # [22.0, 80.0]
JETSON_SLOT_Y_MID = 43.0
JETSON_SLOT_LEN = 9.8
JETSON_SLOT_W = 2.8
EXO_UPPER_COOLING_SLOTS = [
    (58.0, -20.0, 36.0, 26.0, 4.0),
    (58.0, 20.0, 36.0, 26.0, 4.0),
]
EXO_UPPER_REAR_SLOT = (7.5, -8.5, 11.0, 34.0, 3.0)  # Clean cable trunk up to Jetson/Pico.
# Finding 29: the T2U dongle body (Y -1.0..+17.0, Z 105..117) sits directly
# above this slot, so with the slot centred at Y = 0 the +Y half was covered
# and cables had only the 10 mm gap (Z 95..105) over effectively the -Y half.
# Shifted -8.5 mm: slot Y in [-25.5, +8.5]; the T2U covers Y -1.0..+8.5 in
# plan, leaving Y -25.5..-1.0 (24.5 mm) clear in plan under the same 10 mm
# vertical gap. Cables drop into the open tub interior (not through the tub
# floor), so the shift needs no tub change. Guarded by
# Deck_rear_slot_clear_of_T2U_Y in build_all.py.

# Direct Plug-In TP-Link Archer T2U Plus AC600 (57.8 x 18.0 x 173.4 mm official)
# Plugged into Jetson J10 upper USB 2.0 pointing rearward (-X) with 5 dBi antenna tilted 90 deg vertical (+Z)
T2U_PORT_Y = 8.0                                    # J10 dual USB 2.0 centerline (J9 USB 3.0 is occupied by the Pico; D435i on J9 needs Pico on J6 UART)
T2U_PORT_Z_OFFSET = 12.0                            # Upper J10 port center above Jetson PCB -> Z_world = 111.0 mm
T2U_PORT_GAP_X = 0.2                                # 0.2 mm B-Rep gap off J10 face (X = 18.0 mm)
T2U_BODY_LEN_X = 34.8                               # Exposed faceted body X in [-17.0, +17.8 mm]
T2U_BODY_WID_Y = 18.0                               # Y in [-1.0, +17.0 mm] (clear of J9 USB3 & J3 Ethernet)
T2U_BODY_THICK_Z = 12.0                             # Z in [105.0, 117.0 mm]
T2U_HINGE_CX = JETSON_X_MIN - T2U_PORT_GAP_X - T2U_BODY_LEN_X - 5.5   # -22.5 mm (7.5 mm behind crown -10.0)
T2U_ANT_TOTAL_H = 173.4                             # Official height from body bottom (105.0) to tip (278.4 mm)
T2U_ANT_BASE_D = 10.0
T2U_ANT_TIP_D = 7.6

# STC USB lead: right-angle USB-A adapter in Jetson J10 LOWER + cable
# envelope (blind round 2, finding 4). A straight USB-A plug in J10 lower
# (port centre Z 103.4, plug top Z ~105.6) collides ~0.6 mm with the T2U
# body (Z 105..117, X -17..17.8, Y -1..17) directly above it. Fix: a
# right-angle adapter whose cable exits REARWARD (-X) at Z ~100, under the
# T2U body (1.0 mm below it at the adapter, 3.0 mm at the cable run) and
# 3.0 mm above the deck top (95.0), west to the deck rear slot / crown
# cable slot, then up to the STC Micro-USB. The crown-top leg (blind round
# 3, Major 6 - was "dressed by hand and NOT modelled") is NOW modelled as
# STC_USB_CROWN_* below (electronics.make_stc_usb_adapter_cable): west
# from the riser top at Z 134..136.5 (1.4 mm under the LiDAR motor-disc
# PCB, 2.5 mm under the LiDAR bottom PCB), north at X 0..3.5 (0.5 mm west
# of the 7-pin harness rise), east jog south of the STC tray wall (0.8 mm
# clear), rise through the tray south-wall zip-tie gap (X 9..17) to
# Z 141..143.5 (0.4 mm over the LiDAR PCB top, 0.7 mm over the STC JST
# top), west over the STC PCB to the tray's open west end, drop west of
# the STC PCB (0.5 mm clear) through the open west-wall gap (Y 31.7..46.7)
# and plug east into the Micro-USB face at X -5.55. Tuples are
# (X0, X1, Y0, Y1, Z0, Z1).
STC_USB_ADAPTER = (12.0, 17.8, 2.0, 14.0, 98.0, 104.0)  # Adapter body at J10 lower (0.2 clear of the J10 face at X 18)
STC_USB_RUN = (8.5, 17.8, -7.0, 6.0, 98.0, 102.0)     # Cable west under the T2U body, jogging south to the riser
STC_USB_RISER = (8.5, 11.0, -7.0, -3.0, 102.0, 134.0)   # Up through deck rear slot (7.5, -8.5) + crown slot (6.0, 0.0).
                                               # Riser Y is -7..-3, SOUTH of the T2U body (Y -1..17): both
                                               # slots sit under the dongle in plan, so a riser at Y >= -1
                                               # passes straight through the dongle body (a riser at Y 0..4
                                               # overlapped it by 114.38 mm^3). Y -7..-3 also stays inside
                                               # the crown slot's straight section (its 3.0 mm corner radii
                                               # narrow it to X <= 11.83 at Y -7.0) and clear of the 7-pin
                                               # harness south run (X 4..8).

# STC USB final crown-top leg (blind round 3, Major 6): riser top Z 134 to
# the STC Micro-USB face (X -5.55, Y 39.2, Z 136.6..139.4). 4.0 mm wide x
# 2.5 mm thick keepout (2.5 mm at the high loop), modelled in
# electronics.make_stc_usb_adapter_cable; the build's zero-interference
# check covers it. Clearances: 1.4 mm under the LiDAR motor-disc PCB
# (137.9), 2.5 mm under the LiDAR bottom PCB (139.0), 0.5 mm west of the
# 7-pin harness rise, 0.8 mm south of the STC tray south wall, 0.4 mm over
# the LiDAR PCB top (140.6) at the high loop, 0.5 mm west of the STC PCB.
STC_USB_CROWN_WEST = (0.0, 11.0, -9.0, -5.0, 134.0, 136.5)      # West from the riser top, south of the motor bushing in plan
STC_USB_CROWN_NORTH = (0.0, 3.5, -9.0, 26.0, 134.0, 136.5)     # North at X 0..3.5, stops 3.2 mm short of the STC PCB south edge
STC_USB_CROWN_JOG = (0.0, 10.0, 22.0, 26.0, 134.0, 136.5)      # East jog south of the tray wall
STC_USB_CROWN_RISE = (6.0, 10.0, 22.0, 26.0, 134.0, 143.5)     # Rise through the tray south-wall zip-tie gap (X 9..17)
STC_USB_CROWN_HIGH_NORTH = (6.0, 10.0, 22.0, 41.2, 141.0, 143.5)  # High north run over the STC PCB
STC_USB_CROWN_HIGH_WEST = (-9.5, 10.0, 37.2, 41.2, 141.0, 143.5)  # High west run over the Micro-USB
STC_USB_CROWN_DROP = (-9.5, -6.5, 37.2, 41.2, 137.5, 143.5)    # Drop west of the STC PCB, through the open west-wall gap
STC_USB_CROWN_PLUG = (-7.0, -5.55, 37.7, 40.7, 137.5, 139.0)   # Plug stub east into the Micro-USB face (ends at X -5.55)

# Inter-level trunk cables (blind round 3, Major 10 - were unrouted).
# All four are modelled as keepout envelopes in
# electronics.make_trunk_cables; the build's zero-interference check
# covers them. Tuples are (X0, X1, Y0, Y1, Z0, Z1).
# J9 RESOLVED (Major 10): the Pico IS on J9 (USB 3.0) - see docs/WIRING.md.
# ARCHITECTURE.md wrongly said J9 was "free"; it is occupied by the Pico,
# and the RealSense D435i upgrade (4th USB device, 3 ports) moves the Pico
# to the J6 UART fallback below (or a Buck #1-powered hub). J6 UART
# (NVIDIA Jetson Nano 40-pin header app note DA_09565-001; /dev/ttyTHS1):
# J6 pin 8 = UART TX, pin 10 = UART RX, pin 6 = GND (3.3 V logic, no flow
# control); Pico UART0 TX GP0 (pin 1) -> J6 pin 10 (RX), Pico UART0 RX GP1
# (pin 2) -> J6 pin 8 (TX), GND -> J6 pin 6; 115200 baud 8N1. Pico UART0
# is the Pico SDK default stdio UART - the Jetson link replaces USB stdio.
JETSON_J6_UART_TX_PIN = 8
JETSON_J6_UART_RX_PIN = 10
JETSON_J6_UART_GND_PIN = 6
PICO_UART0_TX_GP = 0  # Pico pin 1
PICO_UART0_RX_GP = 1  # Pico pin 2
TRUNK_UART_DEVICE = "/dev/ttyTHS1"
TRUNK_UART_BAUD = 115200
# Buck #1 (XL4015) -> Jetson J2 USB-C power in: west from the buck's west
# face under the tub void, up through the deck rear slot (X 8.5..11.5, 2.5
# mm east of the Pico rise lane and 4.0 mm north of the STC riser), east
# (lane Y 1..5: 0.85 mm south of the left encoder JST plug face at Y 5.85
# - the Y 2..6 lane clipped the plug by 12.42 mm^3 in the first round-4
# build; the plug is X 7.25..14.75, Y 5.85..15.35, Z 50.75..59.75).
# on the deck top north of the slot, south east of the slot (0.5 mm clear
# of the slot edge, 1.5 mm west of the Jetson carrier) to Y -34, east to
# X 17.5 and up into J2's -X face. The south run stays NORTH of the -Y
# roof gusset (Y -57.3..-53.7, X 8..22, Z 95..109) - the Y -56 south-strip
# route clipped the gusset by 34.5 mm^3 in the second round-4 build.
# On-deck runs at Z 95.5..97.5: 0.5 mm below the STC cable run (98.0) and
# 1.5 mm below the Jetson PCB bottom (99.0). Buck output end assumed west
# - verify on the bought XL4015 (Major 8).
J2_CABLE_BELOW = (8.5, 17.0, 1.0, 5.0, 55.0, 59.0)
J2_CABLE_RISE = (8.5, 11.5, 1.0, 5.0, 55.0, 97.5)
J2_CABLE_NORTH_JOG = (8.5, 11.5, 5.0, 12.0, 95.5, 97.5)
J2_CABLE_JOG = (8.5, 16.5, 9.0, 12.0, 95.5, 97.5)
J2_CABLE_SOUTH = (13.5, 16.5, -34.0, 12.0, 95.5, 97.5)
J2_CABLE_EAST = (13.5, 17.5, -37.0, -34.0, 95.5, 97.5)
J2_CABLE_UP = (14.0, 17.5, -38.0, -34.0, 95.5, 103.5)
J2_CABLE_PLUG = (17.0, 18.0, -37.5, -34.5, 101.0, 103.5)
# Buck #2 (LM2596) -> MG996R servo: east on the tub top (0.5 mm south of
# the IMU), north jog WEST of the motor-wire top run (X 91..93, clear of
# MOTOR_WIRE_TOP_C at X >= 93 and of the IMU PCB at X <= 88), east to the
# front slot's east band, down at X 97..100 / Y -10..-7 (the motor wires
# occupy X 94..97 / Y -11..-2 at Z 44..47 and Y -11..-10 at Z 44..57 - the
# first round-4 route shared their Y -11..-8 band and clipped them by
# 115.5 mm^3), west under the tub at Z 47..50 (face contact with the
# motor-wire jog top at Z 47, 4.5 mm over the servo top, 1.0 mm under the
# tub floor) to the servo's west end; dress the last 50 mm by hand down
# the servo's west face to the lead entry. Buck output end assumed east -
# verify on the bought LM2596.
SERVO_CABLE_EAST = (61.5, 94.0, -14.0, -11.0, 55.0, 58.0)
SERVO_CABLE_JOG = (91.0, 93.0, -14.0, -7.0, 55.0, 58.0)
SERVO_CABLE_EAST2 = (93.0, 100.0, -10.0, -7.0, 55.0, 58.0)
SERVO_CABLE_DROP = (97.0, 100.0, -10.0, -7.0, 47.0, 58.0)
SERVO_CABLE_UNDER = (84.5, 100.0, -10.0, -7.0, 47.0, 50.0)
SERVO_CABLE_TO_SERVO = (84.5, 88.0, -10.0, -7.0, 42.5, 50.0)
# Pico Micro-USB -> Jetson J9 USB 3.0: straight plug north out of the Pico
# USB (the +Y Pico rib was moved to Y 36..38.5 for this - the old rib at
# Y 27.5..30 blocked ANY plug, see PICO_RIB_Y_IN_POS), east under the deck
# (2.0 mm south of the moved rib), south at X 3..6 (1.25 mm west of the
# left encoder JST plug face at X 7.25 - the X 12..15 lane clipped the
# plug top by 6.53 mm^3 in the first round-4 build), west jog (Y -2.5..0.5,
# 0.5 mm south of the J2 rise), up through the deck rear slot (X 2.5..6.0,
# 2.5 mm west of the STC riser), north on the deck
# top at X 2.5..6.0 (bridges the rear slot - tape it to the deck), east at
# Y 20..24 (clear of the J2 south run) and up into J9's -X face. Tape the
# cable to the deck where it crosses the encoder slot (below-deck south
# run) - same treatment as the FFC over the cooling slot.
PICO_USB_PLUG = (-19.3, -11.7, 26.8, 34.5, 59.0, 62.0)
PICO_USB_EAST = (-19.0, 15.0, 30.0, 34.0, 59.5, 63.5)
PICO_USB_SOUTH = (3.0, 6.0, 0.5, 34.0, 59.5, 63.5)
PICO_USB_JOG = (2.5, 15.0, -2.5, 0.5, 59.5, 63.5)
PICO_USB_RISE = (2.5, 6.0, -2.5, 1.5, 59.5, 100.0)
PICO_USB_DECK_NORTH = (2.5, 6.0, -2.0, 24.0, 96.0, 97.5)
PICO_USB_DECK_EAST = (2.5, 17.5, 20.0, 24.0, 96.0, 97.5)
PICO_USB_UP = (14.0, 17.5, 20.0, 28.0, 97.5, 106.0)
PICO_USB_J9_PLUG = (17.0, 18.0, 24.5, 27.5, 102.0, 106.0)
# MPU6050 I2C (SDA/SCL + VCC/GND, 4x Dupont) -> Pico GP16/GP17: west out
# of the IMU header, rise east of Buck #1 (0.2 mm clear of the header),
# west OVER Buck #1 (0.5 mm over its 72.0 mm top; 0.9 mm over the coil
# top 71.6) to the Pico, north, drop onto the +Y end of the Pico's EAST
# header row (GP16 pin 21 / GP17 pin 22 are the top two pins of that row
# with the Pico mounted component-side up, USB at +Y; if the Pico is
# flipped, mirror the drop to the west row). 4.0 mm wide bundle.
IMU_I2C_RISE = (71.0, 73.2, -2.0, 2.0, 67.6, 75.5)
IMU_I2C_WEST = (-5.0, 73.2, -2.0, 2.0, 72.5, 75.5)
IMU_I2C_NORTH = (-8.0, -5.0, 1.5, 23.0, 72.5, 75.5)
IMU_I2C_DROP = (-8.0, -5.0, 18.0, 23.0, 67.0, 75.5)


# 12 V power distribution (blind round 5, Major M5 — was unrouted).
# Battery -> XT30 -> fuse -> switch -> both QSK3786 VCC terminals + both
# buck inputs, modelled as keepout envelopes in
# electronics.make_power_distribution_12v. Tuples are (X0, X1, Y0, Y1, Z0, Z1).
# Route (the only real path: the bucks/IMU spine blocks a direct crossing
# and the servo body blocks any under-tub north run at Z < 42.5):
# under the tub on the -Y wing (Z 33..38, 1.0 mm below the DC5521 jack),
# east past the jack, north under the tub at X 89..92 / Z 44..47 (1.5 mm
# over the servo top, 3.0 mm over the battery top, 0.79 mm west of the
# (95.5, -29) NO.23 standoff, face-touch with the motor-wire centreline
# at Y -3 and the servo-cable under-run at Z 47), up through the front
# slot (X 91..94 / Y -6..-3) to the tub top, then east into the spine
# X 92..97 / Z 58.5..61.0 (0.5 mm over the servo-cable east run, 1.5 mm
# over the motor-wire top runs). From the spine: west over each LMD PCB
# east edge (Z 59.5..61.0, 0.4 mm over the PCB tops) to the OUT-terminal
# east faces (85.5, +/-40.5); west to Buck #1 east face (input end, output
# assumed west — see the m8 note below); over Buck #2 (Z 68.5..71.0,
# 0.9 mm over its coil top) and down its west face (input end, output
# assumed east) at X 15.25..16.5 (0.5 mm east of the right encoder JST
# plug). Each envelope carries the + lead and its GND return as a pair;
# the KCD11 switches + only, GND is continuous. Gauges (<= ~10 A total):
# common trunk battery -> switch -> spine 16 AWG; spine -> each driver
# 18 AWG (LMD18200 3 A cont / 6 A peak per bridge); spine -> Buck #1
# 18 AWG (~2.5 A in at 12 V for 5 A out); spine -> Buck #2 20 AWG
# (~1.5 A in at 12 V for 3 A out). Longest 16 AWG run (switch -> left
# VCC, ~0.25 m one-way) drops < 0.1 V at 10 A (16 AWG 13.2 mOhm/m).
PWR_BATT_XT30 = (68.0, 79.0, -38.0, -34.0, 29.0, 33.0)
PWR_XT30_FUSE_RISE = (64.0, 68.4, -56.0, -51.0, 28.4, 45.0)
PWR_XT30_FUSE_WEST = (54.0, 68.4, -56.0, -51.0, 40.0, 45.0)
PWR_FUSE_SWITCH = (54.0, 68.0, -68.0, -63.0, 38.0, 43.0)
PWR_SWITCH_RISER = (62.0, 67.0, -68.0, -63.0, 33.0, 43.5)
PWR_SWITCH_EAST = (67.0, 90.0, -68.0, -63.0, 33.0, 38.0)
PWR_SWITCH_RISE = (89.0, 92.0, -68.0, -63.0, 33.0, 47.0)
PWR_UNDER_NORTH = (89.0, 92.0, -63.0, -3.0, 44.0, 47.0)
PWR_UNDER_EAST_JOG = (89.0, 94.0, -6.0, -3.0, 44.0, 47.0)
PWR_FRONT_SLOT_RISE = (91.0, 94.0, -6.0, -3.0, 44.0, 61.0)
PWR_DECK_EAST_JOG = (94.0, 97.0, -6.0, -3.0, 58.5, 61.0)
PWR_SPINE = (92.0, 97.0, -40.0, 40.0, 58.5, 61.0)
PWR_LEFT_VCC = (89.75, 97.0, 38.5, 41.5, 59.5, 61.0)
PWR_RIGHT_VCC = (89.75, 97.0, -41.5, -38.5, 59.5, 61.0)
PWR_BUCK1_IN = (71.0, 97.0, 11.0, 14.0, 58.5, 61.0)
PWR_BUCK2_RISER = (92.0, 97.0, -5.4, -2.2, 58.5, 71.0)
PWR_BUCK2_OVER = (16.5, 97.0, -5.4, -2.2, 68.5, 71.0)
PWR_BUCK2_DROP = (15.25, 16.5, -5.4, -2.2, 58.5, 71.0)

# J6 UART fallback cable (blind round 5, minor m8 — was unrouted): Jetson
# J6 pins 8 TX / 10 RX / 6 GND (/dev/ttyTHS1, 115200 baud 8N1, 3.3 V, no
# flow control) to Pico UART0 GP0 (pin 1) / GP1 (pin 2). Modelled as
# keepout envelopes in electronics.make_j6_uart_cable. ASSUMPTION: J6
# pin 1 is at the WEST end of the header (X 31.5), so pins 6/8/10 sit at
# X 37.85/40.39/42.93 (columns at 32.77 + k*2.54) and the plug block is
# X 36.5..44.5. VERIFY the pin-1 end on the carrier silkscreen before
# crimping: if pin 1 is at the EAST end, mirror the plug to X 69.8..74.9
# and re-run the build. Route: plug on the J6 header top, south over the
# carrier edge (0.5 mm clear of the carrier PCB), west on the deck top
# (0.7 mm north of the -Y roof gusset, 0.5 mm below the STC cable run),
# down through the deck rear slot at X 8.5..11.5 / Y -24..-21, west under
# the deck (0.5 mm over both Pico headers, Z 67.5..70.0) to X -22,
# north at Z 67.5..70.0 (0.5 mm over the Pico west header) and down onto
# the header's north
# end (GP0 pin 1 / GP1 pin 2, Y 20.5..24.0). The 3.2 mm Buck2-over lane
# pinch (PWR_BUCK2_OVER) does not touch this cable.
UART_J6_PLUG = (36.5, 44.5, -49.25, -43.75, 113.2, 116.2)
UART_J6_SOUTH_JOG = (40.0, 44.0, -53.0, -43.75, 113.2, 116.2)
UART_J6_DROP = (40.0, 44.0, -53.0, -50.5, 95.5, 116.2)
UART_DECK_WEST = (11.5, 44.0, -53.0, -50.5, 95.5, 97.5)
UART_DECK_NORTH_JOG = (8.5, 11.5, -50.5, -21.0, 95.5, 97.5)
UART_SLOT_DROP = (8.5, 11.5, -24.0, -21.0, 59.5, 97.5)
UART_TUB_WEST = (-22.0, 11.5, -24.0, -21.0, 67.5, 70.0)
UART_PICO_NORTH = (-22.0, -19.0, -21.0, 24.0, 67.5, 70.0)
UART_PICO_TOP_JOG = (-25.5, -19.0, 20.5, 24.0, 67.5, 70.0)
UART_PICO_DROP = (-25.5, -23.0, 20.5, 24.0, 67.0, 70.0)

# Buck output-end assumptions (blind round 5, minor m8 — VERIFY on the
# bought modules before wiring, see docs/WIRING.md): Buck #1 (XL4015)
# output WEST (its J2 trunk cable leaves the west face) so its 12 V
# input is the EAST face (PWR_BUCK1_IN ends there); Buck #2 (LM2596)
# output EAST (its servo trunk cable leaves the east face) so its 12 V
# input is the WEST face (PWR_BUCK2_DROP ends there). If a bought module
# is reversed, swap the input/output ends in the PWR_* tuples and
# re-run the build — do NOT just swap the wires.
# Universal Forward Camera Nose on exo_upper_deck (Pi Cam V2 today -> RealSense D435i later)
CAM_FFC_SLOT = (104.5, 0.0, 4.5, 22.0, 1.5)    # Spare pass-through in the deck (was the PiCam FFC
                                               # route - the FFC now runs over the deck, see below).
# PiCam V2 FFC route to Jetson J5 (finding 11, demonstrated in CAD):
# camera CSI -> down through the camera-mount arch -> west over the mount base
# (Z 98.5..98.9, 0.5 mm above the base top 98.0) -> drop to Z 96.0..96.4 ->
# west UNDER the Jetson carrier (PCB bottom 99.0, 2.6 mm clear) -> north at
# X = 68.0 (2.0 mm clear of the (80, +/-43) standoffs) -> rise outboard of the
# carrier +Y edge (Y 50.5..54.0) -> into J5 from its +Y board-edge face
# (ribbon modelled to the connector face Y = 49.0; the last 5 mm inside the
# connector slot is not modelled - the connector is a solid keepout).
# Insertion side (+Y face) is assumed from the J5 position at the board edge;
# verify the latch orientation on hardware. FFC tape (blind round 2,
# finding 21): the north run (X 60.5..75.5, Z 96.0..96.4) crosses the +Y
# cooling slot (X 40..76, Y 7..33), leaving ~26 mm of 0.4 mm ribbon
# unsupported over a hole, 6.5 mm above the LMD heatsinks - tape the ribbon
# to the deck at the slot (see docs/ASSEMBLY.md step 8, docs/WIRING.md §3).
FFC_RIBBON_HALF_W = 7.5                         # 15 mm wide ribbon
FFC_RIBBON_T = 0.4
FFC_RUN_Z_BOT = 96.0                            # Under-carrier run Z (1.0 above deck top 95.0)
FFC_RUN_Z_TOP = 96.4                            # 2.6 mm below Jetson PCB bottom (99.0)
FFC_ARCH_Z_BOT = 98.5                           # Over-mount-base run Z (0.5 above base top 98.0)
FFC_ARCH_Z_TOP = 98.9
FFC_NORTH_X = 68.0                              # North-run centre X (ribbon X 60.5..75.5)
FFC_J5_Z_BOT = 102.8                            # Insertion run Z into J5 (connector Z 100.6..105.6)
FFC_J5_Z_TOP = 103.2
CAM_BAY_REAR_M3 = [(112.5, -22.5), (112.5, 22.5)]   # 45.0 mm pitch (shared Pi Cam V2 & D435i brace)
CAM_BAY_FRONT_M3 = [(131.0, -18.0), (131.0, 18.0)]  # 36.0 mm pitch (Pi Cam V2 front anchors)
CAM_BAY_TRIPOD_HOLE = (131.0, 0.0)                  # 1/4"-20 tripod screw centered for RealSense D435i

# Current Camera: Raspberry Pi Camera V2 (IMX219: 25 x 23.86 mm, 3 mm M2 standoffs)
PICAM_PCB_W = 25.0
PICAM_PCB_H = 23.86
PICAM_PCB_T = 1.2
PICAM_MOUNT_X_WALL = 132.5                          # upright wall X in [132.5, 135.5]
PICAM_PCB_BACK_X = 138.5                            # +3.0 mm M2 standoffs (clears rear J2 CSI connector)
PICAM_PCB_Z_BOT_LOCAL = 6.0                         # Z_world = 101.0..124.86 mm (< 130.5 mm crown)
# PiCam V2 M2 mounting holes (blind round 3 minor - the 3.68 mm offset is
# REAL, not a modelling error): holes at Y +/-10.5 (21.0 apart) and Z 9.362
# / 21.862 above the PCB bottom (12.5 apart). Per Raspberry Pi's factory
# model (Adom wiki CAMERA.md, quoting the factory STEP): the holes are
# 2.0 mm and 14.5 mm below the edge OPPOSITE the ribbon socket (the top
# edge), i.e. 21.86 / 9.36 above the ribbon-socket (bottom) edge on a
# 23.86 mm board - matching 21.862 / 9.362 here. The pattern centre
# (15.612) sits 3.68 mm above the PCB centre (11.93) because the holes are
# referenced to the top edge, not the board centre. Raspberry Pi docs note
# Camera Module 3 mounting-hole positions are identical to Module 2.
PICAM_M2_Y = 10.5
PICAM_M2_Z_LOW = 9.362
PICAM_M2_Z_HIGH = 21.862

# Future Camera Upgrade: Intel RealSense D435i (90 x 25 x 25 mm, +Y USB-C clear of (95, +55.5) pillar)
D435_WIDTH_Y = 90.0
D435_DEPTH_X = 25.0                                 # X in [118.5, 143.5]
D435_HEIGHT_Z = 25.0                                # Z_world = 95.0..120.0 mm (< 130.5 mm crown)
D435_X_BACK = 118.5                                 # Rear brace wall at X in [115.5, 118.5]
# D435i fasteners (finding 30, blind round 4): rear anti-rotation brace
# (3.0 mm wall) is held by 2x M3 x 5 mm screws through the brace into the
# D435i rear M3 tapped holes (2.0 mm thread engagement, NO nut - the thread
# is in the camera body). VERIFIED FROM THE DATASHEET, not by hand: Intel
# RealSense D400 Series datasheet, Figure 10-9 D435/D435i drawing (via Xem
# Studio's reading): the back face has two M3 threaded holes, 45.0 mm apart
# (x = +/-22.5, matching the brace holes at Y +/-22.5, Z_local 12.5 =
# mid-height), maximum screw insertion 3.0 mm. M3 x 5 through the 3.0 mm
# brace wall gives 2.0 mm engagement, 1.0 mm inside the 3.0 mm maximum -
# do NOT use a longer screw. Still test by hand before fitting (thread an
# M3 x 5 in with the brace off; it must turn freely for the full 2.0 mm
# without bottoming).
# Tripod screw (blind round 3, Major 5 - the old "6.0 mm stack" was WRONG):
# the D435i mount base spans only X 108.0..118.5, while the tripod hole is
# at X 131.0 - 12.5 mm east of the base edge - so the mount base does NOT
# contribute: the stack under the tripod hole is the 3.0 mm deck floor
# ONLY. Screw length formula: L <= 3.0 + D_socket, where D_socket is the
# measured tripod-socket thread depth (mm). The old formula (6.0 + D)
# would let a screw protrude 3.0 mm too far into the camera and damage it.
# D_socket is 9.0 mm provisional (taken from the D436 drawing in the same
# datasheet family - NOT dimensioned for the D435, verify on hardware),
# so L_max = 12.0 mm unless a deeper measurement is recorded. HARD GATE in
# docs/ASSEMBLY.md: do not fit the tripod screw until D_socket is measured
# (caliper depth rod, or a thin pin + ruler, down the socket to the thread
# bottom) and recorded.
D435_REAR_SCREW = "M3 x 5 mm, 2.0 mm engagement, no nut (thread in camera body - datasheet: M3, 45.0 apart, max insertion 3.0 mm)"
D435_TRIPOD_SOCKET_DEPTH = 9.0  # PROVISIONAL mm (D436 drawing, not dimensioned for D435 - measure on hardware)
D435_TRIPOD_STACK_MM = 3.0     # Deck floor only (mount base does not reach the tripod hole at X 131.0)
D435_TRIPOD_SCREW_L_MAX = D435_TRIPOD_STACK_MM + D435_TRIPOD_SOCKET_DEPTH  # 12.0 mm at the provisional depth
D435_TRIPOD_SCREW = "1/4\"-20, length <= 3.0 + measured socket depth (12.0 mm max at the provisional 9.0 mm depth) - measure first"

# ---------------------------------------------------------------------------
# Level 3: exo_lidar_crown (114.0 x 120.0 mm flat insulating deck for RPLIDAR A1M8-R5 + STC-A0317-R01)
# ---------------------------------------------------------------------------
EXO_CROWN_X_MIN = -10.0
EXO_CROWN_X_MAX = 104.0                             # 114.0 mm length (<= 180 mm)
EXO_CROWN_HALF_Y = 60.0                             # 120.0 mm width (<= 180 mm)

LIDAR_CX = 58.0                                     # Scan turret center (teardrop X in [-3.6, +93.14])
LIDAR_RISER_HOLES = [
    (LIDAR_CX + 28.0, -28.0),                       # (86.0, +/-28.0) front leg pair (56.0 mm span)
    (LIDAR_CX + 28.0, 28.0),
    (LIDAR_CX - 42.0, -20.0),                       # (16.0, +/-20.0) rear leg pair (40.0 mm span)
    (LIDAR_CX - 42.0, 20.0),
]
LIDAR_MOTOR_CX = LIDAR_CX - 45.5                    # +12.5 mm -> motor disc bottom at Z = 137.9 mm (bushing 137.1)
LIDAR_CABLE_SLOT = (6.0, 0.0, 12.0, 18.0, 3.0)      # Rear Micro-USB slot (X in [0..12], behind Jetson X = 18!)
LIDAR_7PIN_SLOT = (51.5, 26.5, 28.0, 12.0, 2.5)     # Clears downward 7-pin 5267-7A header (clears Jetson heatsink Y <= 20)
# 7-pin LiDAR harness route (finding 12, demonstrated in CAD as
# make_lidar_harness in electronics.py): plug mates to the downward header
# from BELOW with the LiDAR off the crown, then the cable runs UNDER the
# crown at Z 127.5..130.0 (0.5 below the crown floor 130.5, 4.5 mm clear of
# the Jetson heatsink in Y on the west run) west at Y = 26.5, south at X = 6.0,
# up through the rear slot (6.0, 0.0), east on the crown top at Z 134.0..136.5
# (2.5 below the RPLIDAR bottom PCB 139.0, 0.6 below the motor-disc bushing
# 137.1, 1.2 east of the STC tray wall) to X = 38.0, north to Y = 39.2, then
# west into the STC JST +X face. The cable does NOT return through the 7-pin
# slot (the header takes 20 of its 28 mm).
HARNESS_HALF_W = 2.0                            # 4.0 mm wide cable keepout
HARNESS_T = 2.5
HARNESS_Z_UNDER_BOT = 127.5
HARNESS_Z_UNDER_TOP = 130.0                     # 0.5 mm below crown floor (130.5)
HARNESS_Z_TOP_BOT = 134.0                       # On-crown-top run Z (0.5 above crown top 133.5)
HARNESS_Z_TOP_TOP = 136.5                       # 2.5 below RPLIDAR PCB (139.0)
HARNESS_WEST_Y = 26.5                           # Under-crown west-run centre Y
HARNESS_NORTH_X = 38.0                          # On-crown north-run centre X (X 36.0..40.0)
HARNESS_JST_Y = 39.2                            # Final-run centre Y (into STC JST face)
LIDAR_PLUG_SIZE = (20.0, 7.0, 7.0)             # 7-pin mating plug housing (X, Y, Z)
LIDAR_PLUG_Z_BOT = 125.5                        # Plug Z 125.5..132.5 (mates header from below)

# Slamtec STC-A0317-R01 (CP2102 RPLIDAR A1M8 USB-UART Adapter): 38.0 x 20.0 mm PCB (caliper-measured by Liam 2026-11-30 — length and width)
# TRAY POSITION FROZEN (blind round 2, finding 23): do not move
# STC_ADAPTER_CX/CY without re-running build_all.py. The STC PCB corner
# (32.0, 29.2) clears the RPLIDAR bottom-PCB hull by only 0.39 mm in plan
# (sharp corner; ~0.74 mm with the R1.5 PCB rounding) - the old "~2.9 mm"
# was a wrong recomputation (it subtracted a circle distance from a
# centre-segment distance). The design still passes because the STC PCB
# sits 2.4 mm BELOW the LiDAR PCB (135.0..136.6 vs 139.0..140.6), so the
# true 3D clearance is hypot(0.39, 2.4) = 2.43 mm; the closest part that
# overlaps the LiDAR PCB in Z, the JST (top 140.8), is 4.62 mm clear in
# plan. Guarded by the Crown_STC_PCB_to_LiDAR_PCB_3D and
# Crown_STC_JST_to_LiDAR_PCB margins in build_all.py (>= 2.20 mm).
STC_ADAPTER_CX = 13.0                               # X in [-6.0, +32.0 mm] (+X 7-pin JST -> RPLIDAR, -X Micro-USB -> Jetson J10)
STC_ADAPTER_CY = 39.2                               # Y in [+29.2, +49.2 mm] (outboard of smooth A1M8-R5 bottom PCB)
STC_ADAPTER_LEN_X = 38.0  # Caliper-measured by Liam 2026-11-30 (was 36.5, photo-derived from 20.0 mm width * 1.816 aspect = 36.32). Pocket 40.0 mm -> 1.0 mm clearance per end, acceptable for a PCB in a tray; pocket NOT widened further.
STC_ADAPTER_WID_Y = 20.0                            # Caliper-measured full PCB width
STC_ADAPTER_PCB_T = 1.6
STC_ADAPTER_STANDOFF_H = 1.5                        # 1.5 mm standoff rails -> Z_pcb = 135.0 mm
STC_TRAY_INNER_X = 40.0                             # 1.0 mm clearance per end for the 38.0 mm board (X in [-7.0, +33.0]); widened from 38.0 mm when the length was photo-derived. Outer wall to crown X-min is 1.20 mm - see build_all.py margin exception. That margin is set by the tray wall position, not by the PCB length, so it is unchanged by the 38.0 mm measurement.
STC_TRAY_INNER_Y = 21.2                             # 0.60 mm clearance per side (Y in [+28.6, +49.8])
STC_TRAY_WALL_T = 1.8                               # Outer walls X in [-8.8, +34.8], Y in [+26.8, +51.6]
STC_TRAY_WALL_H = 4.5                               # Vertical L-corner retention walls (Z_local = 3.0..7.5 -> wall top 138.0, 1.0 mm below the LiDAR bottom PCB at 139.0; blind round 5 m3 lowered 5.0 -> 4.5. Still 1.4 mm above the STC PCB top at 136.6, so the board stays retained. The other two floor exceptions stay: outer wall 1.20 mm from the crown X-min edge and the STC corner 0.39 mm in plan from the LiDAR hull (2.43 mm in 3D) - tray position is frozen, see the stacked-risk note in build_all.py MARGIN_MIN_OVERRIDES.)
STC_ZIP_SLOTS = [(13.0, 27.5), (13.0, 50.9)]        # 4.5 x 2.2 mm zip-tie slots centered in 8.0 mm mid-wall gap
EXO_CROWN_LOUVER_CX = 60.5                          # X in [40.0, 81.0]; louver slots at Y = +/-13.0 (Y in [8.75, 17.25] / [-17.25, -8.75]) directly above Jetson heatsink Y [-20.0, +20.0], X [38.0, 96.0]
EXO_CROWN_LOUVER_LEN_X = 41.0                       # 5.2 mm ahead of STC outer wall (+34.8)
EXO_CROWN_LOUVER_CY = 13.0                          # Louver slot centre Y (was 45.0 - 20.75 mm outboard of the heatsink edge)
EXO_CROWN_LOUVER_WID_Y = 8.5                        # Louver slot width in Y
