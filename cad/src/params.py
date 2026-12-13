"""Shared mechanical parameters for the AMR v2 Low-Profile Sculpted Exo-Cage (units: mm).

Coordinate convention (ROS REP-103):
  +X : Forward (rear axle = 0.0, front Ackermann kingpin axle = +137.0)
  +Y : Left
  +Z : Up (Z = 0.0 is ground in assemblies; Z = 0.0 is part bed bottom in flat exports)

Hardware baseline (calibrated from user's NO. 1-NO. 34 kit, 2D drawings, and PCB photos):
  - NO. 1: Stock 2.0 mm flat stamped metal lower base plate (holes only; zero steel drilling)
  - exo_lower_tub: Replaces stock acrylic NO. 2 (Z = 56..59 mm floor + 40 mm sculpted corner pillars)
  - exo_upper_deck: Compact rover compute/camera deck (Z = 99..102 mm floor + 35.5 mm roof pillars)
  - exo_lidar_crown: Flat insulating RPLIDAR A1M8-R5 + STC-A0317-R01 bridge (Z = 135.5..138.0 mm; scan Z = 187.0 mm, top = 193.0 mm)
  - 6x bought 35.0 mm M3 hex standoffs (2x male-female brass + 4x female-female plastic, 5.5 mm A/F) under the tub (Z = 21..56 mm, round 30) — the printed exo_no23_shim_8mm spacers are deleted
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
#   Lower stack: upper-deck floor 3.0 + lower pillar 40.0 + tub floor 3.0 = 46.0 mm.
#     Bolt M3 x 45: head on upper-deck top Z = 102.0, tip Z = 57.0, 7.0 mm thread
#     engagement in the insert (Z = 56..64), tip 1.0 mm into the tub floor
#     from below (floor bottom Z = 56.0). No protrusion below the floor: at
#     the bolt XY the nearest parts below the floor are the battery top
#     (Z = 43.0, Y in [-35, +35]) and the motor brackets (Z = 21..24) — the
#     bolts are at Y = +/-47.5..48.0, outside both footprints. (Blind round 6:
#     tub floor +3.0 mm for the measured motor-can clash; whole upper stack
#     rises with it, scan 185.5 / top 191.5. Round 30: tub floor -3.0 mm on
#     35 mm standoffs, whole upper stack drops with it, scan 192.5 -> 189.5,
#     top 198.5 -> 195.5.)
#   Upper stack (OPT-A, amr-nano-optimized/OPTIMIZATION_SPEC.md §2.4): crown floor
#     2.5 + roof pillar 33.5 + upper-deck floor 3.0 = 39.0 mm.
#     Bolt M3 x 35: head on crown top Z = 138.0, tip Z = 103.0, 4.0 mm engagement
#     in the insert (Z = 99..107); the tip stops 4.0 mm above the insert bottom
#     face (Z = 99.0), inside the insert, with no protrusion below the deck.
#     (Was M3 x 40 / 6.5 mm engagement at crown top 140.5; re-derived in
#     build_all.py — the upper-bolt engagement assert guards >= 4.0 mm.)
#   Head: dia 5.5 mm, height 3.0 mm. Head clearance on the deck top: the Jetson
#     PCB starts at X = 18.0 (rear bolts at X = -2.0 are clear) and ends at
#     X = 98.0 (front lower-bolt heads at (101.5, +/-45.7) reach X = 98.75,
#     0.75 mm clear in plan; head top Z = 105.0 is FLUSH with the Jetson
#     PCB-bottom plane (105.0) — the separation is plan-only, zero vertical
#     clearance. 8 bolts total.
#   Inserts: brass M3 heat-set, OD 4.2 mm, length 8.0 mm (Shopee M3 x 8.0 x
#     4.2, 30 pcs - Liam's bought inserts, blind round 8; recommended printed
#     hole dia 4.0 mm for a press fit). The modelled pocket is dia 4.0 mm and
#     8.0 mm deep, and the insert solid is OD 4.2 mm, so the insert
#     intentionally overlaps the pocket wall by 0.1 mm radial — a designed
#     press fit, allowlisted in build_all.py category (e) (~10.3 mm^3 per
#     insert). The 8.0 mm insert fills the 8.0 mm pocket exactly: its face is
#     flush with the pillar-base face (lower Z = 54.0, upper Z = 95.0).
#   Insert wall thickness: lower pillar 9.0 x 9.0 mm -> (9.0 - 4.0) / 2 = 2.5 mm;
#   roof pillar 8.0 x 8.0 mm -> (8.0 - 4.0) / 2 = 2.0 mm. Both fit; no
#   nut-pocket fallback is needed. Install the inserts from the underside of
#   the tub / deck (press into the pocket from below) before assembly.
STACK_INSERT_OD = 4.2
STACK_INSERT_LEN = 8.0
STACK_INSERT_BORE_D = 4.0  # counterbore dia in the printed parts (press-fit hole)
STACK_BOLT_LOWER_L = 45.0
STACK_BOLT_UPPER_L = 35.0  # OPT-A (spec §2.4)
STACK_BOLT_HEAD_D = 5.5
STACK_BOLT_HEAD_H = 3.0
STACK_BOLT_TYPE = "M3 ISO 4762 socket-head cap, A2 stainless, 2.5 mm Allen key"

# ---------------------------------------------------------------------------
# Tub-to-Base Anchor Fasteners (r26-r29 hardware-aligned 6-anchor layout)
# ---------------------------------------------------------------------------
# The tub is clamped to NO. 1 at all 6 real NO. 23 standoff positions
# ((-13, +/-44), (35, +/-44), (77.7, +/-39.35)) with 6x M3 x 10 BUTTON-HEAD
# screws (ISO 7380-1, A2, 2 mm Allen key) + M3 washers (OD 7.0 x 0.5 mm)
# into the threaded tops of the 6x bought 35.0 mm M3 hex standoffs
# (5.5 mm A/F; round 30, 2026-12-04 — the printed 8.0 mm PETG
# shims and the stock 30.0 mm NO. 23 pillars are deleted; 6.5 mm thread
# engagement; head top Z = 61.15 mm, 1.35 mm below LM18200 PCBs).
# BUTTON-head is REQUIRED: a socket head (3.0 mm tall) would put the head
# top at Z = 62.5 mm, exactly on the LM18200 PCB bottoms (0 clearance).
# The 2 FRONT standoffs (77.7, +/-39.35) are male-female brass: each seats
# directly on bare NO. 1 with its male M3 stud (4.5 mm long, tip Z = 16.5 mm)
# locked by an M3 hex nut under NO. 1. The other 4 standoffs ((-13, +/-44),
# (35, +/-44)) are female-female PLASTIC (nylon): each is clamped by an M3 x 8
# socket-head screw from below through NO. 1 (2.0 mm NO. 1 + 6.0 mm engagement
# into the bottom thread; socket-head bottom Z = 16.0 mm = lowest point).
# Tighten the plastic threads GENTLY - nylon strips easily. Zero
# exo_rear_spacer_35mm, zero front servo-mount standoffs, zero rear counterbores.
TUB_ANCHOR_HEAD_D = 5.7                         # ISO 7380-1 M3 button head dia
TUB_ANCHOR_HEAD_H = 1.65                        # Button-head height (<= 2.0 mm rule, cad/README.md)
TUB_ANCHOR_WASHER_D = 7.0
TUB_ANCHOR_WASHER_T = 0.5
TUB_ANCHOR_NO23_STUD_L = 4.5                    # NO.23 male M3 stud below NO.1 (2.0 NO.1 + 2.4 nut + 0.1 protrusion -> tip Z = 16.5 mm; 2x front MF brass standoffs only, round 30b)
TUB_ANCHOR_MIDFRONT_BOLT_L = 10.0               # Standard ISO 7380 length: 0.5 washer + 3.0 tub + 0 shim = 3.5 mm stack -> 6.5 mm engagement into the 35 mm standoff top (round 30; was M3 x 16 / 4.5 mm with the 8.0 mm shim)
TUB_ANCHOR_NUT_AF = 5.5                         # M3 hex nut across flats
TUB_ANCHOR_NUT_T = 2.4

# ---------------------------------------------------------------------------
# Stock NO. 1 Flat Stamped Metal Base Plate (2.0 mm, holes only)
# Front datum 124.5 mm (calibrated from user 2D CAD; was X_NO2_FRONT - the
# stock NO. 2 plate it was calibrated from was discarded 2026-12-02, round 16)
# ---------------------------------------------------------------------------
NO1_THICKNESS = 2.0
NO1_Z_BOT = GROUND_CLEARANCE                  # 19.0 mm
NO1_Z_TOP = NO1_Z_BOT + NO1_THICKNESS         # 21.0 mm
NO1_OUTLINE_PTS = [
    (-18.0, -50.0),
    (35.0, -50.0),
    (100.0, -39.0),
    (120.5, -39.0),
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
    (120.5, 39.0),
    (100.0, 39.0),
    (35.0, 50.0),
    (-18.0, 50.0),
]
NO1_CORNER_R = 2.5

# Stock hole patterns on NO. 1 (reused directly without drilling steel):
# 1) Rear motor/gearbox bulkhead (48.0 x 88.0 mm; mounts NO. 6 brackets & exo_rear_spacer_30mm)
REAR_BULKHEAD_HOLES = [
    (-13.0, -44.0),
    (-13.0, 44.0),
    (35.0, -44.0),
    (35.0, 44.0),
]
# 2) Mid-chassis outboard pattern (78.7 mm span, 90.7 mm ahead of rear -13.0 -> 42.7 mm ahead of +35.0; verified from user Onshape sketch + calipers)
MID_OUTBOARD_HOLES = [
    (77.7, -39.35),
    (77.7, 39.35),
]
# 3) Front bulkhead holes (58.0 mm span, 29.0 & 4.0 mm behind the 124.5 mm front datum)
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
MOTOR_X_CENTER = 15.12                         # Factory 16.6 mm gear mesh center with Z = 39.35:
                                              # hypot(15.12, 39.35 - 32.5) = 16.60 mm.
                                              # Concentric Ø2.3 mm shaft, so the pinion centre IS the can centre.
MOTOR_BRACKET_X = 11.0                        # NO. 6 bracket centreline centered on NO. 1 bulkhead holes
                                              # (-13.0 / +35.0, 48.0 mm span). Unmodified stock NO. 6 brackets
                                              # already hold the RS365 motors at the factory 16.6 mm mesh
                                              # (~15.12 mm motor axis in CAD); NO bracket filing is required.
MOTOR_Z_CENTER = 39.35                        # Caliper-measured by Liam 2026-12-01 (blind round 6):
                                              # can top is 32.1 mm above the NO.1 top surface
                                              # (depth-rod, motor horizontal), so can centre Z =
                                              # 21.0 + 32.1 - 27.5/2 = 39.35. The old 37.0 mm
                                              # (WHEEL_D/2 + 4.5, from the chassis rear-view
                                              # drawing) was 2.35 mm low - the 4.5 mm was NOT
                                              # a mesh distance and NOT the 1:4.5 gear ratio.
                                              # Can now spans Z 25.6..53.1; can top 53.1 vs
                                              # tub-floor bottom 56.0 = 2.90 mm clear.
MOTOR_CAN_D = 27.5
MOTOR_CAN_LEN = 32.4
MOTOR_Y_OUTER = 49.0                          # Outer can face at Y = +/-49.0
# Motor-can-to-tub clearance is 2.90 mm (can top 53.1 vs tub-floor bottom
# 56.0) - static steel can vs PETG floor, no moving parts. Blind round 6:
# the measured can top (53.1) was 2.1 mm ABOVE the old tub-floor bottom
# (51.0) - a real interference, not a clearance - so the tub floor was
# raised 3.0 mm (51.0 -> 54.0) and the whole upper stack with it (scan
# 182.5 -> 185.5, top 188.5 -> 191.5). The motor itself was NOT moved:
# its position is set by the stock NO.6 brackets. A 155 mm PETG floor can
# warp +/-0.2-0.3 mm. Hardware check on assembly: if the can touches the
# floor, shim the tub up 1.0 mm (6x 1.0 mm PETG/M3 shim washers between the
# standoff tops and the tub floor - tub +1.0 mm, scan plane 190.5, top 196.5,
# M3 x 10 anchor engagement 5.5 mm, all still in spec - see
# docs/ASSEMBLY.md). The MOTOR_CAN_RELIEF_MM reprint fallback is DISABLED
# (round 13, AGY audit #2 C11): a 1.0 mm recess over the cans
# (X [-4, 26], Y +/- [15, 50]) carves 6.5 x 6.5 mm off the bottom of both
# 9 x 9 mm rear lower pillars and exposes 100% of the bottom 1.0 mm of
# both rear heat-set inserts - the build now raises if it is set > 0.
# Guarded by the Tub_motor_can_clearance margin in build_all.py
# (>= 0.25 mm).
MOTOR_CAN_RELIEF_MM = 0.0  # Floor relief above the motor cans (blind round 2,
                           # finding 10): DISABLED (round 13, AGY C11 - see
                           # comment above). DO NOT set > 0: the build raises.
                           # The supported fix for a failed can-to-floor
                           # check is the 1.0 mm tub shim-up, not a reprint.
MOTOR_PCB_D = 27.5                            # Stationary rear Hall-sensor PCB diameter (matches Ø27.5 mm motor can; spans |Y| = 14.6..16.2)
MOTOR_PCB_THICK = 1.6                         # Stationary Hall PCB thickness
MOTOR_PCB_GAP_Y = 0.4                         # Axial gap between motor can rear (|Y| = 16.6) and Hall PCB (|Y| = 16.2)
MOTOR_ENC_DISC_D = 20.2                       # Spinning ferrite magnetic encoder disc OD (spans |Y| = 9.2..12.4, Z = 29.25..49.45)
MOTOR_ENC_DISC_THICK = 3.2                    # Spinning ferrite disc thickness
MOTOR_ENC_DISC_Y_CENTER = 10.8
MOTOR_ENC_HUB_D = 8.0                         # Spinning shaft/hub behind ferrite disc (spans |Y| = 6.6..13.8)
MOTOR_ENC_HUB_LEN = 7.2
MOTOR_ENC_HUB_Y_CENTER = 10.2
MOTOR_ENC_HUB_Y_IN = 6.6                      # Inboard face of spinning encoder hub
ENCODER_JST_X_MIN = 18.7                          # Forward-facing PA2.0-6P plug on Hall PCB (X in [18.7, 28.7], 2.79 mm east of MOTOR_WIRE_FANOUT)
ENCODER_JST_X_MAX = 28.7                          # Caliper-verified: 55.8 mm to SERVO_X_REAR (84.5) -> 0.50 mm clear of 55.0 mm battery (29.2)
ENCODER_JST_Y_IN = 7.0                            # Inboard face of forward-facing PA2.0-6P plug (4.0 mm clear of MOTOR_WIRE_CENTER)
ENCODER_JST_Y_OUT = 14.5                          # Outboard face against Hall PCB (|Y| = 14.6)
ENCODER_JST_Z_BOT = 49.6                          # 4.8 mm tall horizontal PA2.0-6P plug (0.15 mm above Ø20.2 enc disc 49.45)
ENCODER_JST_Z_TOP = 54.4                          # Caliper-measured 33.4 mm above NO. 1 (21.0 + 33.4 = 54.4; 1.60 mm below tub 56.0)
ENCODER_JST_HALF_X = 5.0                          # Half-length along X (10.0 mm deep)
ENCODER_JST_HALF_Y = 3.75                         # Half-width along Y (7.5 mm wide)
GEAR_54T_TEETH = 54
GEAR_54T_D = 27.7                              # MEASURED tip diameter (27.6-27.8 mm, Liam
                                               # caliper 2026-12-01; was 32.0 mm, a drawing
                                               # envelope, NOT the real gear). White 54T gear.
GEAR_MESH_VERIFIED = False                     # Round 18: was True ("verified by smooth
                                               # hand-turning", Liam 2026-12-01, at the
                                               # 14.0 mm centre) - DISPROVEN 2026-12-02:
                                               # fit-test piece #9 FAILED on hardware
                                               # and the re-measurement gives 16.6 mm.
                                               # Stays False until the re-cut #9 piece
                                               # is hand-turned at 16.6 mm on hardware.
GEAR_54T_Y = 61.0
MOTOR_PINION_TEETH = 12                       # Liam measured 12T 2026-11-30, CONFIRMED by
                                               # direct tooth count 2026-12-01; 54/12 = 4.5
                                               # matches the 1:4.5 gearbox ratio in the docs.
MOTOR_PINION_TIP_D = 6.7                      # MEASURED brass-pinion tip diameter (Liam
                                               # caliper 2026-12-01; was 6.5 mm provisional).
MOTOR_PINION_THICK = 5.5                      # Pinion face width, nominal (not measured);
                                               # same Y span as the 54T gear (58.25..63.75).
GEAR_CENTRE_DIST = 16.6                       # MEASURED motor-shaft-to-wheel-axle centre
                                               # distance (Liam 2026-12-02, round 18):
                                               # 33.8 mm caliper across the meshed gear
                                               # pair minus (27.7+6.7)/2 = 33.8-17.2 =
                                               # 16.6. The old 14.0 (2026-12-01,
                                               # "confirmed 3x") was a WRONG measurement
                                               # - fit-test #9 failed on it. 16.6 is
                                               # the m0.5 theoretical centre (16.5) +
                                               # 0.1 mm backlash - see below.
MOTOR_PINION_Z = 39.35                        # Pinion-centre Z = MOTOR_Z_CENTER (round 13,
                                              # AGY C12): motor_dimensions.png shows a
                                              # concentric Ø2.3 mm shaft (centred in the
                                              # Ø10 front boss, centred in the Ø27.5 can),
                                              # so there is NO 1.81 mm gearbox-output
                                              # offset - the old 41.16 invented one. With
                                              # the can centre at (15.12, 39.35) the
                                              # centre distance to the wheel axle (0, 32.5)
                                              # is hypot(15.12, 6.85) = 16.6, the measured
                                              # value (round 18). Hardware check on assembly: confirm
                                              # the pinion sits concentric on the can.
MOTOR_SHAFT_D = 2.3                           # Motor shaft dia, per docs/chassis/motor_dimensions.png
                                              # (round 13, AGY C12): the drawing dimensions the shaft
                                              # as 2.3 mm, centred in the Ø10 front boss (itself
                                              # centred in the Ø27.5 can) - concentric, no offset.
                                              # Shaft stub modelled bracket-face to pinion.
                                               # TOY GEARING, STANDARD m0.5 (round 18
                                               # correction of blind round 6): tip dias
                                               # imply module m ~ 0.5 (54T pitch dia
                                               # ~27.0, 12T pitch dia ~6.0, theoretical
                                               # centre 16.5 mm) and the MEASURED centre
                                               # is 16.6 mm (m ~ 0.503) - i.e. m0.5
                                               # gearing mounted 0.1 mm wide of the
                                               # theoretical centre, normal backlash for
                                               # toy gears. The old 14.0 mm centre
                                               # (m ~ 0.42, 3.2 mm tip-circle overlap)
                                               # was a wrong measurement: the teeth
                                               # crashed, which is why fit-test #9
                                               # failed. At 16.6 mm the tip circles
                                               # overlap only 0.6 mm (tooth engagement).
                                               # Pinion + shaft + gear are
                                               # modelled as one mesh compound per side in
                                               # stock_chassis.py (the solid-cylinder
                                               # overlap is tooth interleaving, not a clash).
                                               # Wheel/gear outboard position: wheel inner
                                               # face Y 63.85 - motor-mount (bracket outer
                                               # face) Y 49.0 = 14.85 mm, matching Liam's
                                               # measured 14.9 mm wheel-inner-face to
                                               # motor-mount edge (2026-12-01).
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

# MG996R servo (NO. 11) mounted FLAT on NO. 1 (caliper-measured top = 20.0 mm above NO. 1 -> Z = 21.0..41.0),
# positioned between front wheels (photo-aligned r29: X in [104.0, 140.5], 40.7 mm wide across Y) with front +X horn.
SERVO_X_REAR = 103.5                          # Body X in [103.5, 139.5] (0.5 mm ahead of 3S battery 103.0, 0.5 mm behind bumper carrier 140.0)
SERVO_LEN_X = 36.0                            # MG996R case depth along X (base to spline shoulder)
SERVO_WIDTH_Y = 40.7                          # MG996R body width across Y
SERVO_THICK_Z = 20.0                          # Caliper-measured 20.0 mm tall above NO. 1
SERVO_Z_BOT = NO1_Z_TOP                       # 21.0 mm (flat on NO. 1 -> top Z = 41.0 mm, 15.0 mm below tub)
SERVO_FLANGE_X = 121.0                        # Side L-bracket flanges along +/-Y sides of servo (X in [105.0, 137.0], clear of battery 103.0 & carrier 140.0)
SERVO_FLANGE_T = 2.5                          # Black servo-bracket flange thickness
SERVO_SPLINE_X = 142.0                        # Spline on front (+X) face of flat servo, offset +Y (+10.25 mm)
SERVO_SPLINE_Y = 10.25
SERVO_SPLINE_Z = SERVO_Z_BOT + 10.0           # 31.0 mm
SERVO_HORN_BALL_R = 13.0                      # Upward horn ball joint at Z = 44.0 mm (12.0 mm below tub)

# NO. 14 fan sector arm plates supported by NO. 22 brass standoffs at NO1_SECTOR_STANDOFF_HOLES
SECTOR_THICKNESS = 3.0
SECTOR_Z_BOT = 44.5                           # Z = 44.5..47.5 mm

# 3S 18650 Battery Pack (55.0 x 70.0 x 22.0 mm, internal BMS UNVERIFIED - assumed, not confirmed, 10 cm leads exiting -Y)
# Orientation SETTLED 2026-12-01 (blind round 6, supersedes the old "70 mm front-to-back" claim):
# the 70 mm side runs ACROSS the car (Y), 55 mm front-to-back (X), 22 mm tall, wires out the
# car's RIGHT side (-Y, same side as the fuse holder and KCD11 switch). The pack is rotated
# 90 deg from its modelled orientation and the bay resized for 55 x 70 x 22.
BAT_CX = 75.5                                 # Photo-aligned r29: X in [48.0, 103.0], centered between (77.7, +/-39.35) standoffs,
                                              # 19.3 mm ahead of PA2.0-6P encoder plugs (28.7) & 1.0 mm behind MG996R servo (104.0).
BAT_LEN_X = 55.0
BAT_LEN_Y = 70.0                              # Y in [-35.0, +35.0] -> 1.64 mm clear of mid-standoff hex corners (2.00 mm to flats)
BAT_HEIGHT_Z = 22.0                           # Z in [21.0, 43.0]

# Heavy-Duty 15 A Toggle Switch (E-TEN1021 / KN3C-101, SPST 2-pin screw-terminal, Ø12.0 mm M12x0.75 bushing)
# Replaces the under-rated KCD11 (NO. 34) + DIY IRF4905 MOSFET stripboard + exo_mosfet_cover.
# Mounted on the +Y (left) flared wing at (65.0, +66.0), symmetrically opposite DC5521/Fuse on -Y:
#   - 15.61 mm clear of steered front-left tire (+25.2 deg) & 18.00 mm clear of rear-left tire
#   - 2.40 mm PETG outer-edge ligament around Ø12.2 mm bore (>= 2.20 mm wall-margin rule)
#   - Top M12 hex nut (14.0 mm A/F, 2.5 mm thick, Z = 62.0..64.5) sits inside a 22.0 mm wrench bay
#     (X in [54.0, 76.0]) and 1.00 mm below the left LM18200 PCB bottom (Z = 65.5)
#   - Under-wing body (29.0 x 15.8 x 19.0 mm + 1.5 mm backing nut + 9.0 mm M3/M4 screw terminals,
#     Z = 29.5..59.0) sits 0.60 mm inside the +74.5 mm wing edge with 29.5 mm ground clearance.
SW_ETEN_CENTER = (65.0, 66.0)
SW_ETEN_HOLE_D = 12.2                         # Panel cutout dia for M12x0.75 bushing
SW_ETEN_BUSHING_D = 12.0
SW_ETEN_NUT_AF = 14.0                         # M12 hex nut across flats (circumradius 8.08 mm)
SW_ETEN_NUT_T = 2.5                           # Top hex nut thickness (Z = 59.0..61.5)
SW_ETEN_BACKNUT_T = 1.5                       # Under-floor lockwasher/nut thickness (Z = 54.5..56.0)
SW_ETEN_BODY_SIZE = (29.0, 15.8, 19.0)        # (X, Y, Z) phenolic switch body (X in [50.5, 79.5], Y in [58.1, 73.9])
SW_ETEN_LUG_SIZE = (6.0, 8.0, 9.0)            # 2x bottom screw-lug terminals (Z = 26.5..35.5)
SW_ETEN_LUG_DX = 9.0                          # Terminal centres at X = 56.0 (IN) and X = 74.0 (OUT)
SW_ETEN_LEVER_D = 5.6                         # Metal bat toggle lever envelope (Z = 61.5..76.5, 22.5 mm below upper deck)
SW_ETEN_LEVER_H = 17.5
SW_ETEN_WRENCH_BAY_X = (54.0, 76.0)           # Open wrench bay in +Y wing rib & +Y guard rail around M12 nut

# External DC5521 Female Charging Jack Zip-Tie Mount on -Y Wing between fuse holder & NO. 34
DC5521_JACK_CX = 64.5                         # Body X in [59.25, 69.75], boot X in [60.9, 68.1]
DC5521_JACK_D = 10.5                          # Z in [45.5, 56.0 mm]: top flush with tub-floor bottom (56.0)
DC5521_DROP_BELOW_FLOOR = 0.0
DC5521_JACK_Y_OUTER = -74.0                   # Barrel mouth flush near -Y wing edge (-74.5 mm)
DC5521_JACK_LEN_Y = 30.0                      # Y in [-74.0, -44.0 mm] (9.0 mm clear of battery -35.0 mm)
DC5521_ZIP_SLOTS = [(59.0, -66.5), (70.0, -66.5)]  # 2.2 x 4.5 mm zip-tie slots on -Y wing

# Amass XT30 discharge connector (REFERENCE model, 10.2 x 20.0 x 5.2 mm mated pair)
XT30_SIZE_X = 10.2
XT30_SIZE_Y = 20.0
XT30_SIZE_Z = 5.2
XT30_CENTER = (75.5, -54.0)                   # X in [70.4, 80.6], Y in [-64.0, -44.0], Z in [50.8, 56.0]
XT30_ZIP_SLOTS = [(69.0, -48.0), (81.5, -48.0)]  # 2.2 x 4.5 mm zip-tie slots in tub floor (clears DC5521, mid slot & LMD diag slot)

# 10 A inline MINI blade fuse holder on the -Y wing (west of DC5521 & rear right-LMD nut)
FUSE_HOLDER_CENTER = (50.2, -59.5)            # X in [42.2, 58.2], Y in [-72.0, -47.0], Z in [42.0, 56.0] (1.22 mm clear of rear right-LMD nut, 2.50 mm inside -Y wing edge)
FUSE_HOLDER_SIZE = (16.0, 25.0, 14.0)         # (X, Y, Z); long axis along Y, cap down (-Z)
FUSE_MINI_BODY = (10.8, 16.5)                 # (X, Y) MINI fuse body (Littelfuse MINI 0297010, 10 A)
FUSE_ZIP_SLOTS = [(44.5, -63.0), (53.4, -63.0), (44.5, -69.0), (53.4, -69.0)]

# Stock acrylic plate NO. 2: DISCARDED by Liam 2026-12-02. Replaced by 6x bought 35.0 mm
# M3 hex standoffs (2x male-female brass + 4x female-female plastic) under the tub (round 30, 2026-12-04; the printed
# 8.0 mm PETG shims and the stock 30.0 mm NO. 23 pillars are deleted).

# ---------------------------------------------------------------------------
# v3 Cleanup Exo-Cage Stack Heights (Ground = 0)
# Total height = 193.0 mm (RPLIDAR A1M8-R5 scan plane = 187.0 mm; OPT-A: crown -2.5 mm; round 30: tub -3 mm on 35 mm standoffs)
# ---------------------------------------------------------------------------
EXO_FLOOR_T = 3.0

# Level 1: exo_lower_tub (Floor Z = 56..59 mm, Pillars Z = 59..99 mm -> 43.0 mm print height)
NO23_STANDOFF_H = 35.0                            # Bought M3 hex standoff body length, round 30b (2026-12-04): MIXED on-hand stock — 2x male-female BRASS at the front anchors (77.7, +/-39.35; male stud down through NO.1 + M3 hex nut underneath) + 4x female-female PLASTIC (nylon) at (-13, +/-44) and (35, +/-44), clamped by M3 x 8 socket-head screws from below. Replaces the stock 30.0 mm NO.23 pillars + 8.0 mm printed PETG shims.
NO23_STANDOFF_AF = 5.5                            # Bought standoffs are 5.5 mm A/F (stock NO.23 was 4.7 mm, Liam-measured) — clearance at the 6 anchor positions is checked by the build. The 4 plastic FF standoffs are ASSUMED 5.5 mm A/F (standard M3 nylon size — verify with calipers; smaller only improves clearance)
NO23_FF_HOLES = REAR_BULKHEAD_HOLES                 # 4x female-female plastic (nylon) 35 mm anchors: (-13, +/-44), (35, +/-44)
NO23_MF_HOLES = MID_OUTBOARD_HOLES                  # 2x male-female brass 35 mm anchors: (77.7, +/-39.35) — front, under the LM18200 boards
NO23_FF_BOTTOM_SCREW_L = 8.0                        # M3 x 8 socket-head screw from below through NO.1 into the FF standoff bottom thread (2.0 NO.1 + 6.0 mm engagement; head ISO 4762 dia 5.5 x 3.0, bottom Z = 16.0 mm = lowest point). Button-head (dia 5.7 x 1.65, bottom 17.35) is the fallback if the socket-head clearance below NO.1 is tight.
NO23_FF_BOTTOM_SCREW_ENG = NO23_FF_BOTTOM_SCREW_L - NO1_THICKNESS  # 6.0 mm engagement into the FF bottom thread
EXO_TUB_STANDOFF_H = NO23_STANDOFF_H              # 35.0 mm under tub (Z 21..56)
EXO_LOWER_Z_BOT = NO1_Z_TOP + EXO_TUB_STANDOFF_H  # 56.0 mm
EXO_LOWER_Z_TOP = EXO_LOWER_Z_BOT + EXO_FLOOR_T     # 59.0 mm
XT30_Z_CENTER = EXO_LOWER_Z_BOT - XT30_SIZE_Z / 2.0  # 53.4 mm: top flush with tub-floor bottom
FUSE_HOLDER_Z_CENTER = EXO_LOWER_Z_BOT - FUSE_HOLDER_SIZE[2] / 2.0  # 49.0 mm: top flush with tub floor
EXO_LOWER_PILLAR_H = 40.0                           # Clear vertical space 59..99 mm (30.4 mm LMD heatsink top = 94.5 mm; 2.50 mm below Jetson nuts/studs)
EXO_REAR_SPACER_H = EXO_LOWER_Z_BOT - (NO1_Z_TOP + MOTOR_BRACKET_FLANGE_H)  # 35.0 mm
EXO_REAR_SPACER_D = 6.0                             # Column X width (flush on 54.0 mm NO. 6 bracket foot)
EXO_REAR_SPACER_COL_Y = 8.0                         # Stadium column Y span (thickens Y-wall 1.4 -> 2.4 mm inside 6.0 x 9.0 pad)
EXO_REAR_SPACER_COL_R = 2.8                         # Stadium column corner radius
EXO_REAR_SPACER_PAD_X = 6.0
EXO_REAR_SPACER_PAD_Y = 9.0
EXO_REAR_SPACER_PAD_H = 1.0

# Level 2: exo_upper_deck (Floor Z = 99..102 mm, Pillars Z = 102..135.5 mm -> 36.5 mm print height, OPT-A)
EXO_UPPER_Z_BOT = EXO_LOWER_Z_TOP + EXO_LOWER_PILLAR_H  # 99.0 mm
EXO_UPPER_Z_TOP = EXO_UPPER_Z_BOT + EXO_FLOOR_T         # 102.0 mm
EXO_UPPER_PILLAR_H = 33.5                           # OPT-A (spec §2.4): clear vertical space 102..135.5 mm (Jetson top = 133.5 mm)

# Level 3: exo_lidar_crown (Solid 2.5 mm insulating bridge Z = 135.5..138.0 mm + STC cradle Z = 142.5 mm, OPT-A)
EXO_CROWN_Z_BOT = EXO_UPPER_Z_TOP + EXO_UPPER_PILLAR_H  # 135.5 mm (OPT-A)
EXO_CROWN_T = 2.5  # OPT-A (spec §2.4): 2.5 mm PETG crown; stiffness provisional — flex-test after print (spec §5.3)
EXO_CROWN_Z_TOP = EXO_CROWN_Z_BOT + EXO_CROWN_T         # 138.0 mm
LIDAR_BOSS_H = 0.0                                  # RPLIDAR A1M8-R5 stands directly on its 4 integral legs
LIDAR_BASE_Z = EXO_CROWN_Z_BOT + EXO_CROWN_T + LIDAR_BOSS_H  # 138.0 mm (OPT-A; A1M8-R5 leg feet on flat crown top)
LIDAR_LEG_H = 25.0                                  # 4x hex M2.5 standoffs Z = 138.0..163.0 (plat 168.5, top 193.0) — UNCHANGED by OPT-A (spec §2.3: legs already at minimum)
LIDAR_SCAN_Z = LIDAR_BASE_Z + 49.0                  # 187.0 mm (OPT-A)
LIDAR_TOP_Z = LIDAR_BASE_Z + 55.0                   # 193.0 mm (OPT-A)

# ---------------------------------------------------------------------------
# Level 1: exo_lower_tub Footprint, Mounting Slots & Electronics (Z_top = 59.0 mm)
# ---------------------------------------------------------------------------
# Tub overhang (finding 27): NO.1 X_min is -18.0, so the tub rear overhangs
# NO.1 by 12.5 mm (-30.5..-18.0) and wings overhang by 19.5 mm/side.
EXO_LOWER_X_MIN = -30.5
EXO_LOWER_X_MAX = 126.5                             # +2.0 mm east nose for flush 2.0 mm Buck #2 east rail (157.0 mm length <= 180 mm A1 mini bed; 1.5 mm west of servo horn center 128.0 / 0.25 mm west of horn face 126.75, & 10.5 mm above horn)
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
EXO_TUB_MID_SLOT_X = 77.7                           # Verified 90.7 mm from -13.0 / 42.7 mm from +35.0 (8.0 x 3.3 mm slot covers X in [75.35, 80.05])
EXO_TUB_MID_SLOT_LEN = 8.0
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
EXO_TUB_ENCODER_SLOT = (11.5, 0.0, 21.0, 38.0, 3.0)  # Widened slot (X in [1.0, 22.0], 6.0 mm wall to Pico east edge -5.0); adds 5.0 mm west bend room for PA2.0-6P plugs & spinning Ø20.2 mm encoder discs (plug centres Y = +/-10.6 +/-4.75).
EXO_TUB_FRONT_SLOT = (95.5, 0.0, 9.5, 24.0, 2.5)     # Routes servo + buck trunk cables AND the 4 motor
                                               # power wires (LMD M1-/M1+ -> RS365) ahead of MPU9250.
                                               # Motor-wire envelope in MOTOR_WIRE_* below (blind round 2,
                                               # finding 5): on the tub top from the LMD OUT terminals
                                               # (85.5, +/-40.5) east to X 99..103, inboard to the slot,
                                               # down through it, then west under the tub on the
                                               # centreline (Y +/-3, Z 46..49) to X 11.91..15.91, rising above
                                               # the spinning Ø20.2 mm ferrite discs (top 49.45) to Z 50.3..52.5
                                               # before fanning out to motor end-cap terminals. See docs/WIRING.md.

# Motor power-wire envelope: 4 wires, 2 per side, modelled as one keepout compound (electronics.make_motor_wire_routing).
# Top runs sit 0.5 mm above the tub floor (Z 57.5..60.0) and 0.5 mm below the LMD PCB bottoms (60.5); under-tub
# centreline sits 3.5 mm above servo (42.5) and 3.0 mm above battery (43.0), then rises between the Ø8.0 mm hubs
# (|Y| >= 6.6) to Z 50.3..52.5 (0.85 mm above spinning Ø20.2 mm discs at Z 49.45, 0.60 mm below PA2.0-6P sockets
# at Z 53.1) and fans out stopping 1.1 mm short of the stationary Ø27.5 mm Hall PCB faces (|Y| = 14.6).
MOTOR_WIRE_Z_TOP_BOT = EXO_LOWER_Z_TOP + 0.5
MOTOR_WIRE_Z_TOP_TOP = MOTOR_WIRE_Z_TOP_BOT + 2.5
MOTOR_WIRE_Z_BOT = 50.0
MOTOR_WIRE_Z_TOP = 53.0
MOTOR_WIRE_TOP_A = (88.0, 101.0, 38.5, 40.7)      # Along the LMD OUT terminals, under the PCB east edge (Y1 40.7 keeps 0.5 mm clear of the front pillars at Y = 41.2, blind round 5 m1; still covers the OUT terminals at Y = +/-40.5)
MOTOR_WIRE_TOP_B = (99.0, 102.5, 11.0, 40.7)       # Inboard to the front slot (0.5 mm clear of 21.0 mm-wide Buck #2 at X = 103.0)
MOTOR_WIRE_TOP_C = (93.0, 103.0, 10.0, 11.0)       # Along the front-slot edge to the drop (above the floor)
MOTOR_WIRE_DROP = (94.0, 97.0, 10.0, 11.0)         # Down through the front slot, Z 50..62.5
MOTOR_WIRE_JOG = (94.0, 97.0, 2.0, 11.0)          # Under-tub jog to the centreline, Z 50..53
MOTOR_WIRE_CENTER = (11.91, 100.0, -3.0, 3.0)     # Shared centreline run west, Z 50..53
MOTOR_WIRE_RISE = (11.91, 15.91, -3.0, 3.0, 50.0, 52.5)  # Rises inboard of Ø8.0 mm hubs (|Y| >= 6.6) above Ø20.2 mm discs (49.45)
MOTOR_WIRE_FANOUT = (11.91, 15.91, 2.0, 13.5)     # Fans out over spinning discs (Z 50.3..52.5) to motor end-cap terminals
MOTOR_WIRE_FANOUT_Z_BOT = 50.3
MOTOR_WIRE_FANOUT_Z_TOP = 52.5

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
# Major 10; +Y rib shortened round 13, AGY C5): the tub rear overhangs NO.1
# by 12.5 mm and the Pico rear mounts sit 3.2 mm past the NO.1 edge on
# 3.0 mm PETG only. Two support-free ribs on the tub-floor top flank the Pico.
# The -Y rib (X -29.0..-16.0, Y -30.0..-27.5) ties the overhang 2.0 mm back
# past the NO.1 edge (X = -18.0), clears the Pico PCB (Y +/-25.5) by 2.0 mm
# and the pin headers (Y +/-24.5) by 3.0 mm. The +Y rib (Y 36.0..38.5) was
# at Y 27.5..30.0 - it BLOCKED any Micro-USB plug into the Pico (plug
# Y 26.8..34.5, Z 62..65 overlaps the rib X -19.3..-16, Y 27.5..30,
# Z 62..65), so it moved to Y 36.0..38.5 in round 4: the plug then cleared
# it by 1.5 mm - but only for the 7.7 mm modelled plug; a real 18-28 mm
# plug would still hit the rib's east end (X -16.0 overlaps the plug axis
# X -19.3..-11.7 with only 9.2 mm to the Pico face). Round 13 (AGY C5)
# shortens the +Y rib east end to X -21.0 (PICO_RIB_X1_POS): the rib is now
# 1.7 mm clear of the plug axis in X, so ANY plug length clears it. The
# +Y rib no longer reaches the NO.1 edge (ends 3.0 mm short) - the flex
# test in docs/ASSEMBLY.md stays the guard for the overhang. Rib X -29.0
# leaves a 1.5 mm wall to the tub rear edge (-30.5). If the ASSEMBLY.md
# flex test fails, raise PICO_RIB_H to 12.0 and PICO_RIB_T to 3.5 and
# re-run the build.
PICO_RIB_X0 = -29.0
PICO_RIB_X1 = -10.0        # -Y rib extends 8.0 mm east past NO. 1 edge (-18.0) to stiffen cantilever root
PICO_RIB_X1_POS = -6.5     # +Y rib ties across NO. 1 edge (-18.0) directly into (-2.0, +48.0) rear pillar
PICO_RIB_Y_IN_NEG = 27.5   # -Y rib Y in [-30.0, -27.5]
PICO_RIB_Y_IN_POS = 52.0   # +Y rib Y in [52.0, 54.5]: north of a real 26 mm Pico Micro-USB plug (Y <= 51.5) & 4.25 mm clear of (-13, +44) cbore
PICO_RIB_T = 2.5
PICO_RIB_H = 8.0

# Wing root ribs (blind round 4, Major 11 - the wings finally get ribs).
# The wings overhang NO.1 by 19.5 mm/side (74.5 vs 55.0) on 3.0 mm PETG
# with no rib; the flex test was the only guard. Two support-free ribs on
# the tub-floor TOP at the wing roots (just outboard of the LM18200 PCBs)
# deepen the section from 3.0 mm to 11.0 mm where the cantilever moment is
# highest. +Y rib Y 59.0..61.0 (0.80 mm clear of the left LMD PCB edge
# 58.2, 2.0 mm clear of the +Y vent slot at Y 63..70); -Y rib Y
# -60.5..-58.5 (0.30 mm clear of the right LMD PCB edge -58.2, 0.6 mm
# clear of the KCD11 bezel north edge -61.1, 1.4 mm clear of the fuse zip
# slots at Y -61.9). Blind round 6: the 55.6 x 35.4 mm QSK3786 footprint
# (was 59.0 x 34.5) shrinks both rib gaps (1.25 -> 0.80 / 0.75 -> 0.30);
# the -Y 0.30 mm is a documented exception — static rib vs static PCB,
# hard 0.0 mm^3 interference check is the gate; build_all.py
# MARGIN_MIN_OVERRIDES Tub_wing_rib_to_LMD_PCB must drop 0.5 -> 0.30.
# Both 2.0 mm thick (the -Y gap between bezel and LMD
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

# 2) Dual LM18200 / LMD18200 Motor Drivers (QSK3786 black board, caliper-measured
# by Liam 2026-12-01, blind round 6: 55.6 x 35.4 x 1.6 mm, mounting holes dia 3.4 mm,
# hole spacing 52.8 x 32.5 mm measured EDGE-to-edge -> CENTRE pitch 49.4 x 29.1 mm.
# Was 59.0 x 34.5 mm, 52.5 x 28.5 mm pitch (photo-derived). PCB extents with the
# centres below: left X [34.7, 90.3], Y [22.8, 58.2]; right X [34.7, 90.3],
# Y [-58.2, -22.8]. Blind round 6 margin fallout (recomputed, see build_all.py):
# Tub_Buck1_to_LMD_left 1.25 -> 0.80, Tub_Buck2_to_LMD_right 1.25 -> 0.80,
# Tub_wing_rib_to_LMD_PCB 0.75 -> 0.30 — all three are documented exceptions
# (static PCBs/rib, hard 0.0 mm^3 interference check is the gate);
# build_all.py MARGIN_MIN_OVERRIDES must drop to 0.80 / 0.80 / 0.30.
# Tub_NO34_to_LM18200_right 4.25 -> 3.80, Tub_fuse_slot_to_LMD_diag_slot
# 3.58 -> 3.28, Tub_XT30_slot_to_LMD_right 4.00 -> 3.11 (all still >= 2.20);
# Tub_LMD_slot_to_rear_35_44 5.82 -> 6.40, Tub_LMD_slot_to_front_95_29
# 2.29 -> 3.84 (improved). IC is LMD18200T (TO-220); +5V is a 5 V INPUT
# fed from Buck #1 (meter-confirmed 2026-12-01 — see docs/WIRING.md).
LMD_LEN_X = 55.6
LMD_WID_Y = 35.4
LMD_PITCH_X = 49.4                                  # +/-24.7 mm from PCB center
LMD_PITCH_Y = 29.1                                  # +/-14.55 mm from PCB center
LMD_HOLE_D = 3.4                                    # Mounting-hole dia, caliper-measured 2026-12-01
LMD_STANDOFF_H = 3.5                                # Z_pcb = 62.5; Z_pcb_top = 64.1 mm
LMD_HEATSINK_H = 30.4                               # Caliper-measured 7-fin heatsink -> Z_top = 94.5 (2.5 mm below the Jetson nuts at 97.0)
LMD_LEFT_CENTER = (62.5, 40.5)                      # X in [34.7, 90.3], Y in [+22.8, +58.2]
LMD_RIGHT_CENTER = (62.5, -40.5)                    # X in [34.7, 90.3], Y in [-58.2, -22.8]
LMD_DIAG_SLOT_LEN = 6.8                             # 45-deg radial M3 slots for multi-batch clone fit
LMD_DIAG_SLOT_W = 3.3
# Driver bulk decoupling (blind round 5, minor m8): 1000 uF / 25 V low-ESR
# electrolytic (dia 10.0 x 20.0 mm) + 1 uF ceramic bypass (3.2 x 1.6 x
# 1.6 mm on the PCB just west of the terminal). Round 13, AGY audit #2
# C8: the cap NO LONGER lies on the OUT terminal block (it rested on the
# live screw heads, blocked screwdriver access and risked a sleeve
# rub-through short). It now stands UPRIGHT on the PCB top between the IN
# header and the IC (offset DX -17.0 / DY -0.5 from the driver centre:
# footprint X [cx-22, cx-12], Y [cy-5.5, cy+4.5] - 2.0 mm clear of the IC,
# 2.7 mm clear of the IN header, 0.5 mm clear of the heatsink base,
# 1.0 mm clear of the resistors, clear of all four standoffs / top nuts
# in plan and in Z), axis along Z, base on the PCB top (64.1), centre Z
# 74.1, top Z 84.1, 14.9 mm clear of the upper deck (99.0). Heatshrink
# sleeve over the body; short 18 AWG flyleads to the VCC/GND terminal
# screws (leads NOT modelled). All 4 OUT screws stay screwdriver-
# accessible. See electronics.make_lmd18200_driver.
LMD_BULK_CAP_D = 10.0
LMD_BULK_CAP_L = 20.0
LMD_BULK_CAP_DX = -17.0
LMD_BULK_CAP_DY = -0.5
LMD_BULK_CAP_CZ = EXO_LOWER_Z_TOP + LMD_STANDOFF_H + 1.6 + LMD_BULK_CAP_L / 2.0
LMD_BULK_CAP_CERAMIC = (3.2, 1.6, 1.6)

# Electronics fastener scheme: male-female brass threaded standoffs everywhere a PCB
# sits on a printed floor. The male stud goes DOWN through the floor hole/slot + hex nut
# under the floor (M3x6 -> Z 53.0..59.0, 3.0 mm protrusion below tub floor bottom 56.0); top screw
# threads from above into the female standoff top.
PICO_FASTENERS = "M2x4 male-female standoff, M2x5 stud, M2 nut under floor, M2x4 top screw (1.0 PCB + 3.0 engagement)"
LMD_FASTENERS = "M3x3.5 male-female standoff, M3x6 stud, M3 nut under floor, M3x5 top screw (1.6 PCB + 3.4 engagement) — BOTH left & right drivers"
IMU_FASTENERS = "M3x6 male-female standoff, M3x6 stud, M3 nut under floor, M3x5 top screw (1.6 PCB + 3.4 engagement)"
JETSON_FASTENERS = "M2.5x4 male-female standoff, M2.5x5 stud, M2.5 nut under deck, M2.5x5 top screw (1.6 PCB + 3.4 engagement)"
JETSON_NUT_T = 2.0  # M2.5 hex nut under the deck (5.0 mm A/F): Z 97..99,
JETSON_NUT_AF = 5.0  # 2.5 mm above the LM18200 heatsink tops (94.5) at
                     # (80, +/-43) - static fastener vs static heatsink,
                     # guarded as Jetson_nut_to_LMD_heatsink_Z in build_all.py
JETSON_STUD_L = 5.0  # Blind round 13, AGY C10b: M2.5 male stud under each
                     # Jetson standoff, Z 97.0..102.0 (deck top 102.0 down
                     # through the 3.0 mm floor + nut). Use a 5.0 mm stud -
                     # the standard commercial 6.0 mm stud reaches Z 96.0,
                     # i.e. 1.50 mm above the LM18200 heatsink tops (94.5).
                     # 5.0 mm tip Z 97.0 clears the heatsinks by 2.50 mm,
                     # same as the nuts; guarded as
                     # Jetson_stud_to_LMD_heatsink_Z in build_all.py.
                     # Buy M2.5x5 male-female standoffs, or trim 6.0 mm
                     # studs to 5.0 mm before fitting (docs/ASSEMBLY.md).
# Under-floor stud / hex-nut envelopes (blind round 8, C2): modelled as
# solids in electronics._underfloor_stud_nut, included in the LMD / IMU /
# Pico compounds so build_all.verify_assemblies checks them against the
# fuse holder / DC5521 jack / NO.23 standoffs below the tub floor. The
# stud hangs from the standoff body on the floor TOP (Z 57.0 on the tub):
# M3x6 -> Z 51.0..57.0, M2x5 -> Z 52.0..57.0. Only the part below the
# floor bottom (Z 54.0) protrudes: 3.0 mm (M3) / 2.0 mm (M2). The
# through-floor length (Z 54.0..57.0) sits in the floor hole/slot void
# (dia-3.2 holes for IMU, 6.8 x 3.3 mm 45-deg slots for LMD, Pico holes)
# and IS modelled as part of the stud solid. CORRECTED blind round 8:
# AGY's audit hung the full stud length below the floor bottom (M3x6
# Z 48.0..54.0), which contradicts the fastener scheme above (stud length
# = 3.0 mm floor + nut thickness, i.e. the 6 mm INCLUDES the floor) and
# overstated the below-floor protrusion by 3.0 mm. Nut: standard hex,
# A/F 5.5 (M3) / 4.0 (M2), thickness 2.4 (M3) / 1.6 (M2), top face flush
# with the floor bottom: M3 -> Z 51.6..54.0, M2 -> Z 52.4..54.0.
M3_STUD_D = 3.0
M3_STUD_L = 6.0
M3_NUT_AF = 5.5
M3_NUT_T = 2.4
M2_STUD_D = 2.0
M2_STUD_L = 5.0
M2_NUT_AF = 4.0
M2_NUT_T = 1.6
LIDAR_LEG_TOP_SCREW_L = 8.0                    # M2.5x8: 5.5 platform + 2.5 engagement into the 25 mm leg (verify leg thread depth >= 2.5 mm)
LIDAR_LEG_STUD_L = 5.0                         # Factory leg male M2.5 stud: 2.5 crown floor + 2.5 below floor (0.5 past a 2.0 nut). OPT-A: stud bottoms Z = LIDAR_BASE_Z - 5.0 = 133.0, 0.5 mm BELOW the Jetson heatsink top plane (133.5) but plan-clear — guarded as plan+Z in build_all.py (OPT-A spec §3; the spec's '130.5' used the crown bottom as datum, the stud hangs from the crown top). ASSUMED male-female legs (blind round 5 m4): modelled on the leg in electronics.make_rplidar_a1m8; if the real legs are female-female, use M2.5x8 screws from below the crown instead - see docs/ASSEMBLY.md. (Liam 2026-12-01: the leg screws look female-threaded, top/bottom end unconfirmed - the fit-test lidar_legs piece decides which kind the legs are.)
CAM_BAY_BOLT_L = 10.0                          # M3x10 + M3 hex nut under deck: 3.0 mount base + 3.0 deck floor + 2.4 nut + 1.6 protrusion
PICAM_M2_SCREW_L = 10.0                        # M2x10 + M2 nut behind the mount wall: 1.2 PCB + 3.0 standoff + 3.0 wall + 1.6 nut + 1.2 protrusion

# 3) Dual 5V Buck Converters centered longitudinally between left & right LM18200s
# Buck #1 XH-M249 5-6 A, fixed 5 V out (blind round 6: REPLACES the XL4015
# 5 A CC/CV, 54 x 23 x 18 mm, set 5.10-5.15 V — the round-6 review picked the
# XH-M249 for the Jetson rail instead; the two big spare bucks with heatsinks
# are NOT modelled) at (52.5, 8.15): X in [20.0, 85.0], Y in [-5.7, +22.0].
# Gaps: 1.13 mm to the encoder JST plugs (X max 18.87), 0.80 mm to the left
# LM18200 PCB (Y = 22.8 — the QSK worker's round-6 documented exception,
# override 0.80), 1.10 mm to the IMU in Y (IMU moved south, see
# section 4 — the buck now extends east past the IMU in X, so the separation
# is in Y, guarded by the redefined Tub_Buck1_to_IMU margin in build_all.py).
# ROUND-6 INTEGRATION (open issue resolved — see the Buck #2 note): the
# 45.6 mm strip between the two LM18200 PCBs cannot fit 27.7 + 20 mm of
# bucks (27.7 + 20 + 2 x 0.80 = 49.3 > 45.6) — the two modules OVERLAPPED
# by 3.70 mm in Y. Widening the strip was rejected: the wing ribs leave
# only 0.80 mm (+Y) / 0.30 mm (-Y) outboard of the LMD PCBs, so moving the
# drivers outward would drive the ribs into the vent slot / KCD11 bezel.
# Buck #2 was relocated instead (rotated 90 deg, east nose, centre
# (113.5, 2.5)); the Buck #1 to Buck #2 gap is now 21.5 mm in X. Do NOT
# shrink the pocket to hide an overlap: the module is 27.7 mm wide
# measured. Centre Y 8.15 puts the north edge
# at 22.0 mm (0.80 from the LMD-left PCB, matching the QSK worker's
# override) — the south edge then sits at -5.7 mm, 1.10 mm from the IMU.
# Size is the conservative envelope of listing (65 x 27 x 13 mm) and one
# reviewer's measurement (63.7 x 27.7 x 12.6 mm): X/Z from the listing
# (measured smaller), Y from the measurement (measured larger). Input via
# the screw terminals, NOT the barrel jack. Verify the output is 5.0-5.2 V
# with a multimeter before connecting the Jetson (see docs/WIRING.md) —
# the XH-M249 output is FIXED, there is no trim pot to set to 5.10-5.15 V.
# Retention is a 2.0 mm VHB foam pad + the printed cradle (BUCK1_CRADLE_*),
# merged into exo_lower_tub in blind round 7 (Major M1) — the cradle walls
# are part of the tub, NOT a separate piece and NOT part of the Buck #1
# reference compound any more (electronics.make_buck_converter keeps only
# the PCB / inductor / caps / VHB pad, for the interference check). Per the
# community StepDown-XH-M249 mount STL Liam supplied — side walls 5.0 tall,
# tape, no screws: the module has NO mounting holes, so Buck #1 has NO
# zip-tie slots any more (BUCK_SLOT_HOLES is Buck #2 only now). The mount
# STL's own tray (65.6 x 33.4 mm outer) does NOT fit the 45.6 mm strip next
# to Buck #2, and its full-width central rib cannot be modelled here — the
# tub cradle uses wall segments only where room exists (north wall west of
# the LMD PCBs, south wall west of Buck #2, east end wall). The old "clip
# tab" was a side wall beside the module and clipped over nothing, so rounds
# 7-9 designed a lip over the module's south top edge instead (round 8, C3:
# 45-deg wedge, 0.9 mm over the PCB top). The lip is not in the current
# model, though: no BUCK1_CRADLE_CLIP_TAB param exists and no lip solid is
# in exo_chassis.py or fit_test.py — the cradle as built is 4 walls only,
# so the module drops straight down into the pocket (it can also slide in
# from the open west end, but nothing forces that).
# The fit-test bucks piece (cad/src/fit_test.py:
# make_fit_test_bucks) copies the cradle walls and is the gate: if
# Liam's real XH-M249 does not fit its 66.0 x 28.5 mm pocket, measure
# the module and resize here.
BUCK1_CENTER = (52.5, 8.15)
BUCK1_SIZE = (65.0, 27.7, 13.0)
# Buck #1 pocket (fit-test) and cradle, absolute tub coords (X0, X1, Y0, Y1,
# Z0, Z1) on the tub floor top Z 59.0: pocket 66.0 x 28.5 mm (module +
# 0.5 mm/side in X, + 0.4 mm/side in Y); cradle pad = module footprint
# 65.0 x 27.7 mm on 2.0 mm VHB (no tie slots). Every cradle wall stands
# 0.5 mm clear of the module (module X 20.0..85.0, Y -5.7..22.0, PCB top
# Z 62.6) — the round-6 walls face-touched it at 0.0 mm on the north,
# south and east sides. North wall X 17.5..26.5 (west of the LMD PCBs;
# round 18: the module moved +3.0 mm east but the wall stays - it still
# bears on the module's north edge over X 20..26.5),
# Y 22.5..24.5, Z 59..62.5; south wall X 33.5..67.0 (west of Buck #2; east end now under the IMU PCB NW corner in plan — IMU X min 63.0 — 2.5 mm Z clearance: wall top 62.5 vs IMU PCB bottom 65.0), Y -8.2..-6.2, Z 59..62.5;
# east end wall
# X 85.5..87.5, Y -5.7..9.0, Z 59.0..62.5
# (top 1.0 mm below PWR_BUCK1_IN, Z 63.5..66.0; wire Y 11..14 clears the
# wall's north end by 2.0 mm). No west end wall: the encoder JST plugs
# (X max 18.87) block it. No central clip: at the module middle both
# sides are full (left LMD PCB 0.8 mm north of the module edge, south
# wall 0.5 mm south). The cradle
# is built into exo_lower_tub (cad/src/exo_chassis.py), NOT into the Buck
# #1 reference compound. Round 18: only the east wall moves with the
# module (+3.0 mm); the north/south walls stay - they still bear
# on the module edges.
BUCK1_POCKET_SIZE = (66.0, 28.5)
# v3.1 cleanup: 3.5 mm tall 4-sided drop-in locator rails (west-north corner stop, north, south, east)
# + 1 crosswise (Y-axis) zip-tie at X = 30.0 mm (10.0 mm east of Buck #1 west edge — clears 7.5 mm output
# screw terminal, sits over solid back of USB-A metal shield / SOP-8 IC, 4.7 mm west of LMD_LEFT, and
# leaves a 5.75 mm PETG bridge to the encoder slot).
BUCK1_RAIL_H = 3.5
BUCK1_CRADLE_WEST_WALL = (17.5, 19.5, 20.5, 24.5, EXO_LOWER_Z_TOP, EXO_LOWER_Z_TOP + BUCK1_RAIL_H)
BUCK1_CRADLE_NORTH_WALL = (17.5, 26.5, 22.5, 24.5, EXO_LOWER_Z_TOP, EXO_LOWER_Z_TOP + BUCK1_RAIL_H)
BUCK1_CRADLE_SOUTH_WALL = (33.5, 67.0, -8.2, -6.2, EXO_LOWER_Z_TOP, EXO_LOWER_Z_TOP + BUCK1_RAIL_H)
BUCK1_CRADLE_EAST_WALL = (85.5, 87.5, -5.7, 9.0, EXO_LOWER_Z_TOP, EXO_LOWER_Z_TOP + BUCK1_RAIL_H)
BUCK1_ZIP_X = 30.0
BUCK1_ZIP_SLOTS = [(30.0, -7.95), (30.0, 24.25)]  # 4.5 x 2.2 mm outside slots (long in X), 1.15 mm outside Buck #1 Y edges
# Buck #2 LM2596 3 A (approved by Liam 2026-11-30; 45 x 20 x 14 mm, 5 V,
# servo only) RELOCATED blind round 6 (integration): rotated 90 deg, long
# axis along Y, to the east nose of the tub floor at (113.5, 2.5):
# X in [103.5, 123.5], Y in [-20.0, +25.0]. The 45.6 mm strip between the
# LMD PCBs could not fit both bucks (3.70 mm Y overlap, see the Buck #1
# note); widening the strip was impossible (wing ribs 0.80 / 0.30 mm), so
# Buck #2 moved out of the strip instead of shrinking any pocket.
# Gaps (recomputed): 18.5 mm in X to Buck #1 (east face 85.0), 15.0 mm in
# X to the IMU (east face 88.5), 13.2 mm in X to both LMD PCBs (east face
# 90.3), 3.25 mm in X to the front-slot east edge (100.25), 0.50 mm in X
# to the motor-wire top runs (X1 103.0, cable envelope — documented
# exception, same 0.5 mm class as Motor_wire_to_LMD_PCB), 1.0 mm in X to
# the east tub outline (124.5). Input is the NORTH face (Y +25.0, PWR
# feed over the module top, 0.5 mm over it), output the SOUTH face
# (Y -20.0, servo cable west along Y -23..-20 then north to the front
# slot drop). Tie slots (BUCK_SLOT_HOLES) are now at (105.5, -10.5) /
# (105.5, +15.5): +/-13.0 mm along the long (Y) axis, offset 8.0 mm in
# -X beside the centre inductor (see the tie-lane note below).
# (Blind round 5, minor m2: see the Buck #1 note.)
BUCK2_CENTER = (113.5, 2.5)
BUCK2_SIZE = (21.0, 43.5, 14.0)  # Matches VOKTTA LM2596S adjustable board (43.5 x 21.0 x 14.0 mm; X in [103.0, 124.0], Y in [-19.25, +24.25])
# v3.1 Buck #2 retention (true 4-sided 3.5 mm drop-in cradle + center CD127-inductor crosswise zip-tie):
#   - 4-sided 3.5 mm locator rails: west, south-east, north-west, north-east, AND flush east (X=124.5..126.5)
#   - 1 crosswise (X-axis) zip-tie at Y = -7.2 mm (Y in [-8.4, -6.0]) across the cool encapsulated CD127 470
#     inductor (Z_top = 72.8, near board COM — zero seesaw, 10.4 mm south of the hot LM2596S IC so a stick-on
#     heatsink fits freely, 0.70 mm south of 3296W trimpot, 0.95 mm north of cap_out, >28 mm south of IN+/IN-
#     solder pads): drops through existing EXO_TUB_FRONT_SLOT east edge at X = 99.0..100.2 (0.20 mm east of
#     SERVO_CABLE_DROP X <= 98.8 & 2.0 mm east of PWR_SPINE X <= 97.0) and wraps over flush X = 126.5 nose edge.
BUCK2_CRADLE_WEST_WALL = (100.75, 102.5, -1.5, 6.5, EXO_LOWER_Z_TOP, EXO_LOWER_Z_TOP + BUCK1_RAIL_H)
BUCK2_CRADLE_SOUTH_WALL = (114.0, 123.5, -21.75, -19.75, EXO_LOWER_Z_TOP, EXO_LOWER_Z_TOP + BUCK1_RAIL_H)
BUCK2_CRADLE_NW_WALL = (103.5, 107.5, 24.75, 26.75, EXO_LOWER_Z_TOP, EXO_LOWER_Z_TOP + BUCK1_RAIL_H)
BUCK2_CRADLE_NE_WALL = (112.0, 116.5, 24.75, 26.75, EXO_LOWER_Z_TOP, EXO_LOWER_Z_TOP + BUCK1_RAIL_H)
BUCK2_CRADLE_EAST_WALL = (124.5, 126.5, -19.0, 21.0, EXO_LOWER_Z_TOP, EXO_LOWER_Z_TOP + BUCK1_RAIL_H)
BUCK2_ZIP_Y = -7.2                  # Across cool encapsulated CD127 470 inductor (Y = -8.4..-6.0), drops via EXO_TUB_FRONT_SLOT
BUCK2_CAP_IN_Z_TOP_OFFSET = 13.8    # 2.0 pad + 1.6 PCB + 10.2 mm 100 uF cap = 13.8 mm above tub top (75.8 mm)
BUCK2_COIL_Z_TOP_OFFSET = 10.8      # 2.0 pad + 1.6 PCB + 7.2 mm CD127 470 inductor = 10.8 mm above tub top (72.8 mm)
BUCK_SLOT_LEN = 4.5
BUCK_SLOT_W = 2.2
BUCK_SLOT_ROTATION = 0.0

# 4) MPU9250 (GY-9250) IMU: 25.5 x 15.4 mm on 6 mm M3 standoffs, south of the
# bucks (blind round 6: ROTATED 90 deg and moved south so the 65 mm XH-M249
# Buck #1 fits past it in X — the IMU used to sit at (80.0, 0.0), 16 x 21 mm,
# directly east of Buck #1; the buck's east face is now at X 85.0. The
# separation to Buck #1 is in Y now (1.10 mm, Tub_Buck1_to_IMU). The header
# is on the IMU's NORTH edge after the rotation (electronics.make_mpu9250_gy9250
# places it from the rotated footprint). Mount holes 20.0 mm apart on
# the board's long axis, now along X, 2.3 mm from the south (non-header)
# edge. Front-slot margin 2.25 mm. Round 31: remodelled from GY-521
# (21 x 16 mm, holes 15.5 mm apart) to Liam's actual GY-9250 board
# (25.5 x 15.4 mm, holes 20.0 mm apart, photo-derived averages —
# NOT caliper-verified); centre moved 2.25 mm west to (75.75, -14.5)
# so the longer board keeps the 2.25 mm front-slot margin and the
# 14.50 mm Buck #2 gap; east mounting hole stays at X 85.75.
IMU_CENTER = (75.75, -14.5)                        # X in [63.0, 88.5], Y in [-22.2, -6.8] (rotated 90 deg, south; PCB south edge 0.60 mm clear of the right LM18200 PCB at Y -22.8; 1.10 mm to Buck #1 in Y; front-slot margin 2.25 mm)
IMU_WID_X = 25.5
IMU_LEN_Y = 15.4
IMU_STANDOFF_H = 6.0  # Blind round 8: 4.0 -> 6.0 mm (IMU-LMD plan gap 0.60 mm; PCB Z 65.0..66.6 now clears the right LMD PCB top 64.1 by 0.9 mm in Z; header top 74.6, 24.4 mm clear of the deck floor bottom 99.0).
IMU_MOUNT_HOLES = [
    (65.75, -19.9),
    (85.75, -19.9),
]

# ---------------------------------------------------------------------------
# Level 2: exo_upper_deck (149.0 x 121.0 mm compact Jetson & camera deck, Z_top = 102.0 mm)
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

# NVIDIA Jetson Nano 2GB (P3542: 80 x 100 x 29 mm on 3 mm M2.5 standoffs -> Z = 102..133.5 mm, OPT-A)
JETSON_X_MIN = 18.0                                 # Carrier X in [18.0, 98.0], Y in [-50.0, +50.0]
JETSON_STANDOFF_H = 3.0  # OPT-A (spec §2.4): Jetson PCB bot 105.0, heatsink top 133.5; J2 cable clearance PROVISIONAL (spec §5.1: bench-check cable <= 2.0 mm, dressed flat)
JETSON_SLOT_XS = [JETSON_X_MIN + 4.0, JETSON_X_MIN + 62.0]   # [22.0, 80.0]
JETSON_SLOT_Y_MID = 43.0
JETSON_SLOT_LEN = 9.8
JETSON_SLOT_W = 2.8
EXO_UPPER_COOLING_SLOTS = [
    (58.0, -20.0, 36.0, 26.0, 4.0),
    (58.0, 20.0, 36.0, 26.0, 4.0),
]
EXO_UPPER_REAR_SLOT = (7.5, -8.5, 11.0, 34.0, 3.0)  # Clean cable trunk up to Jetson/Pico.
# Finding 29: the T2U dongle body (Y -1.0..+17.0, Z 108..120) sits directly
# above this slot, so with the slot centred at Y = 0 the +Y half was covered
# and cables had only the 10 mm gap (Z 98..108) over effectively the -Y half.
# Shifted -8.5 mm: slot Y in [-25.5, +8.5]; the T2U covers Y -1.0..+8.5 in
# plan, leaving Y -25.5..-1.0 (24.5 mm) clear in plan under the same 10 mm
# vertical gap. Cables drop into the open tub interior (not through the tub
# floor), so the shift needs no tub change. Guarded by
# Deck_rear_slot_clear_of_T2U_Y in build_all.py.

# Direct Plug-In TP-Link Archer T2U Plus AC600 (57.8 x 18.0 x 173.4 mm official)
# Plugged into Jetson J10 upper USB 2.0 pointing rearward (-X) with 5 dBi antenna tilted 90 deg vertical (+Z)
T2U_PORT_Y = 8.0                                    # J10 dual USB 2.0 centerline (J9 USB 3.0 is occupied by the Pico; D435i on J9 needs Pico on J6 UART)
T2U_PORT_Z_OFFSET = 12.0                            # Upper J10 port center above Jetson PCB -> Z_world = 117.0 mm (OPT-A)
T2U_PORT_GAP_X = 0.2                                # 0.2 mm B-Rep gap off J10 face (X = 18.0 mm)
T2U_BODY_LEN_X = 34.8                               # Exposed faceted body X in [-17.0, +17.8 mm]
T2U_BODY_WID_Y = 18.0                               # Y in [-1.0, +17.0 mm] (clear of J9 USB3 & J3 Ethernet)
T2U_BODY_THICK_Z = 12.0                             # Z in [111.0, 123.0 mm] (OPT-A)
T2U_HINGE_CX = JETSON_X_MIN - T2U_PORT_GAP_X - T2U_BODY_LEN_X - 5.5   # -22.5 mm (7.5 mm behind crown -10.0)
T2U_ANT_TOTAL_H = 173.4                             # Official height from body bottom (111.0) to tip (284.4 mm) (OPT-A)
T2U_ANT_BASE_D = 10.0
T2U_ANT_TIP_D = 7.6

# STC USB lead: slim down-angle USB-A M/F adapter in Jetson J10 LOWER +
# cable envelope (blind round 2, finding 4; round 13, AGY C4). A straight
# USB-A plug in J10 lower (port centre Z ~110.0, plug top Z ~112.2)
# collides ~1.2 mm with the T2U body (Z 111..123, X -17..17.8, Y -1..17)
# directly above it - and a centred right-angle plug (overmold
# Z ~106..114) collides ~3.0 mm, so NO centred plug fits: the
# adapter housing MUST be down-offset, top Z <= 110.0 (1.0 mm below the
# T2U body at 111.0, the STC_adapter_to_T2U_body_Z margin floor) and bottom
# Z >= 104.0 (resting on the J2 cable top, Z 104.0 — see J2 note below).
# The housing drops WITH the Jetson (it plugs into J10 LOWER): modelled
# housing is 7.8 (X) x 12.0 (Y) x 6.0 (Z) at Z 104..110, female socket
# on the -X face; the STC cable's straight plug inserts eastward into
# it (modelled by STC_USB_RUN, Z 105..109, 2.0 mm below the T2U body,
# 3.0 mm above the deck top 102.0) and runs west to the deck rear slot /
# crown cable slot, then up to the STC Micro-USB. AS-FITTED HARDWARE CHECK
# (OPT-A blind round 1, Major M1 — record before print/assembly): the
# modelled STC adapter housing (Z 104..110) rests EXACTLY 0.0 mm on the
# modelled J2 cable top (Z 104.0) over plan X 10..16.5, Y 2..12 — face-touch,
# no overlap, no clearance (baseline had 0.5 mm). Measure the REAL slim
# adapter housing height and the REAL J2 cable stack height IN PLACE, with
# the J2 cable dressed flat on the deck as fitted, and record the as-fitted
# gap = adapter bottom - J2 cable top: adapter housing top ___ mm, adapter
# bottom ___ mm, J2 cable top (as fitted) ___ mm, as-fitted gap ___ mm.
# If the gap is < 0.0 mm the J10 stack does not fit — use the J9 fallback
# below. A standard centred adapter does NOT fit. Fallback if no slim
# down-angle adapter is on hand:
# move the Pico to Jetson J6 UART (already the documented D435i plan)
# and put the STC lead on J9. The crown-top leg (blind round
# 3, Major 6 - was "dressed by hand and NOT modelled") is NOW modelled as
# STC_USB_CROWN_* below (electronics.make_stc_usb_adapter_cable): west
# from the riser top at Z 138.5..141.0 (1.4 mm under the LiDAR motor-disc
# PCB, 2.5 mm under the LiDAR bottom PCB), north at X 0..3.5 (0.5 mm west
# of the 7-pin harness rise), east jog south of the STC tray wall (0.8 mm
# clear), rise through the tray south-wall zip-tie gap (X 9..17) to
# Z 145.5..148.0 (0.4 mm over the LiDAR PCB top, 2.7 mm over the STC JST
# top), west over the STC PCB to the tray's open west end, drop west of
# the STC PCB (0.5 mm clear) through the open west-wall gap (Y 31.7..46.7)
# and plug east into the Micro-USB face at X -5.55. Tuples are
# (X0, X1, Y0, Y1, Z0, Z1).
STC_USB_ADAPTER = (10.0, 17.8, 2.0, 14.0, EXO_UPPER_Z_TOP + JETSON_STANDOFF_H - 1.0, EXO_UPPER_Z_TOP + JETSON_STANDOFF_H + 5.0)  # OPT-A: drops with the Jetson (J10 LOWER) — Z 104..110; baseline values unchanged at standoff 4.0 (105..111). Slim down-angle adapter housing at J10 lower (0.2 clear of the J10 face at X 18)
STC_USB_RUN = (8.5, 17.8, -7.0, 6.0, EXO_UPPER_Z_TOP + 3.0, EXO_UPPER_Z_TOP + 7.0)     # Cable west under the T2U body, jogging south to the riser
STC_USB_RISER = (8.5, 11.0, -7.0, -3.0, EXO_UPPER_Z_TOP + 7.0, EXO_CROWN_Z_TOP + 0.5)   # OPT-A: riser top re-anchored to the crown TOP (was crown_bot+3.5; identical at crown T 3.0). Up through deck rear slot (7.5, -8.5) + crown slot (6.0, 0.0).
                                               # Riser Y is -7..-3, SOUTH of the T2U body (Y -1..17): both
                                               # slots sit under the dongle in plan, so a riser at Y >= -1
                                               # passes straight through the dongle body (a riser at Y 0..4
                                               # overlapped it by 114.38 mm^3). Y -7..-3 also stays inside
                                               # the crown slot's straight section (its 3.0 mm corner radii
                                               # narrow it to X <= 11.83 at Y -7.0) and clear of the 7-pin
                                               # harness south run (X 4..8).

# STC USB final crown-top leg (blind round 3, Major 6): riser top Z 138.5 to
# the STC Micro-USB face (X -5.55, Y 39.2, Z 141.1..143.9). 4.0 mm wide x
# 2.5 mm thick keepout (2.5 mm at the high loop), modelled in
# electronics.make_stc_usb_adapter_cable; the build's zero-interference
# check covers it. Clearances: 1.4 mm under the LiDAR motor-disc PCB
# (142.4), 2.5 mm under the LiDAR bottom PCB (143.5), 0.5 mm west of the
# 7-pin harness rise, 0.8 mm south of the STC tray south wall, 0.4 mm over
# the LiDAR PCB top (145.1) at the high loop, 0.5 mm west of the STC PCB.
STC_USB_CROWN_WEST = (0.0, 11.0, -9.0, -5.0, EXO_CROWN_Z_TOP + 0.5, EXO_CROWN_Z_TOP + 3.0)      # OPT-A: re-anchored to crown top (was crown_bot+3.5/+6.0; identical at T 3.0). West from the riser top, south of the motor bushing in plan
STC_USB_CROWN_NORTH = (0.0, 3.5, -9.0, 26.0, EXO_CROWN_Z_TOP + 0.5, EXO_CROWN_Z_TOP + 3.0)     # OPT-A: re-anchored to crown top. North at X 0..3.5, stops 3.2 mm short of the STC PCB south edge
STC_USB_CROWN_JOG = (0.0, 10.0, 22.0, 26.0, EXO_CROWN_Z_TOP + 0.5, EXO_CROWN_Z_TOP + 3.0)      # OPT-A: re-anchored to crown top. East jog south of the tray wall
STC_USB_CROWN_RISE = (6.0, 10.0, 22.0, 26.0, EXO_CROWN_Z_TOP + 0.5, LIDAR_BASE_Z + 10.0)     # OPT-A: re-anchored to crown top. Rise through the tray south-wall zip-tie gap (X 9..17)
STC_USB_CROWN_HIGH_NORTH = (6.0, 10.0, 22.0, 41.2, LIDAR_BASE_Z + 7.5, LIDAR_BASE_Z + 10.0)  # High north run over the STC PCB
STC_USB_CROWN_HIGH_WEST = (-20.0, 10.0, 37.2, 41.2, LIDAR_BASE_Z + 7.5, LIDAR_BASE_Z + 10.0)  # High west run over the Micro-USB (14.45 mm rearward bend room past X = -10.0 crown edge)
STC_USB_CROWN_DROP = (-20.0, -17.0, 37.2, 41.2, LIDAR_BASE_Z + 4.0, LIDAR_BASE_Z + 10.0)    # Drop rearward of crown edge (14.45 mm plug/boot envelope, 31 mm north of T2U whip)
STC_USB_CROWN_PLUG = (-20.0, -5.55, 37.7, 40.7, LIDAR_BASE_Z + 4.0, LIDAR_BASE_Z + 5.5)   # Micro-USB plug + strain-relief stub into -X face (ends at X -5.55)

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
# Buck #1 (XH-M249) -> Jetson J2 USB-C power in: west from the buck's west
# face under the tub void, up through the deck rear slot (X 8.5..11.5, 2.5
# mm east of the Pico rise lane and 4.0 mm north of the STC riser), east
# (lane Y 1..5: 0.85 mm south of the left encoder JST plug face at Y 5.85
# - the Y 2..6 lane clipped the plug by 12.42 mm^3 in the first round-4
# build; the plug is X 11.37..18.87, Y 5.85..15.35, Z 53.1..63.4).
# on the deck top north of the slot, south east of the slot (0.5 mm clear
# of the slot edge, 1.5 mm west of the Jetson carrier) to Y -34, east to
# X 17.5 and up into J2's -X face. The south run stays NORTH of the -Y
# roof gusset (Y -57.3..-53.7, X 8..22, Z 102..116) - the Y -56 south-strip
# route clipped the gusset by 34.5 mm^3 in the second round-4 build.
# On-deck runs at Z 102.5..104.0 (OPT-A: top lowered 0.5 — the J2 cable is
# <= 2.0 mm thick, dressed flat on the deck, per spec §2.4 provisional
# bench check, spec §5.1): 1.0 mm below the STC cable run (105.0) and
# 1.0 mm below the Jetson PCB bottom (105.0). The dropped STC adapter
# (bottom 104.0) rests exactly on the cable top — 0.0 mm, face-touch, no
# overlap. AS-FITTED HARDWARE CHECK (OPT-A blind round 1, Major M1 —
# record before print/assembly): measure the REAL J2 cable stack height in
# place (cable dressed flat on the deck as fitted) and the REAL slim adapter
# housing height, and record the as-fitted gap = adapter bottom - J2 cable
# top (modelled 0.0 mm over plan X 10..16.5, Y 2..12). If the cable measures
# thicker than 2.0 mm, or the as-fitted gap is < 0.0 mm, the J10 stack does
# not fit (use the J9 fallback in the STC note above).
# Buck output end assumed west - verify on the bought XH-M249 (Major 8).
J2_CABLE_BELOW = (8.5, 20.0, 1.0, 5.0, EXO_LOWER_Z_TOP + 1.0, EXO_LOWER_Z_TOP + 5.0)
J2_CABLE_RISE = (8.5, 11.5, 1.0, 5.0, EXO_LOWER_Z_TOP + 1.0, EXO_UPPER_Z_TOP + 2.0)
J2_CABLE_NORTH_JOG = (8.5, 11.5, 5.0, 12.0, EXO_UPPER_Z_TOP + 0.5, EXO_UPPER_Z_TOP + 2.0)
J2_CABLE_JOG = (8.5, 16.5, 9.0, 12.0, EXO_UPPER_Z_TOP + 0.5, EXO_UPPER_Z_TOP + 2.0)
J2_CABLE_SOUTH = (13.5, 16.5, -34.0, 12.0, EXO_UPPER_Z_TOP + 0.5, EXO_UPPER_Z_TOP + 2.0)
J2_CABLE_EAST = (13.5, 17.5, -37.0, -34.0, EXO_UPPER_Z_TOP + 0.5, EXO_UPPER_Z_TOP + 2.5)
J2_CABLE_UP = (14.0, 17.5, -38.0, -34.0, EXO_UPPER_Z_TOP + 0.5, EXO_UPPER_Z_TOP + 8.5)
J2_CABLE_PLUG = (17.0, 18.0, -37.5, -34.5, EXO_UPPER_Z_TOP + 6.0, EXO_UPPER_Z_TOP + 8.5)
# Buck #2 (LM2596) -> MG996R servo (blind round 6 integration: Buck #2
# relocated to the east nose, rotated 90 deg, long axis Y — output leaves
# its SOUTH face): west on the tub top (Y -23..-20, X 98.5..111, 1.5 mm
# clear of the PWR riser in X), north leg at
# X 97..100 / Y -20..-10 (over the front slot's east band, 4.6 mm south
# of the PWR riser in Y), down at X 97..100 / Y -10..-7 (the motor wires
# occupy X 94..97 / Y -11..-2 at Z 44..47 and Y -11..-10 at Z 44..57 - the
# first round-4 route shared their Y -11..-8 band and clipped them by
# 115.5 mm^3), west under the tub at Z 53..54 (face contact with the
# motor-wire jog top at Z 53, 10.5 mm over the servo top, 2.0 mm under the
# tub floor) to the servo's west end; dress the last 50 mm by hand down
# the servo's west face to the lead entry. Buck output end assumed SOUTH -
# verify on the bought LM2596.
# Blind round 6 FIX (servo vs motor-wire 48.0 mm^3): the top legs ran at
# Z 58..61 straight through the motor-wire top runs (Z 57.5..60.0) —
# EAST x TOP_B 24.0, JOG x TOP_B 18.0, JOG x TOP_C 6.0 mm^3. Raised to
# Z 62.5..65.5 (0.5 mm above the motor-wire top at 62.0; the DROP top
# rises to 65.5 to match). The lane stays clear in X/Y: LMD-right PCB
# ends at X 92.0 (6.5 mm west of the JOG), front pillar at Y -41.2
# (18 mm south of the EAST leg), Buck #2 south face still met at Y -20.
# The JOG/DROP now face-touch the PWR spine at X = 97 (spine X1 97) —
# side by side in X, not stacked in Z — so the old
# PWR_spine_to_servo_cable_Z margin (a Z proxy, 61.5 - JOG top) is
# redefined in build_all.py as PWR_spine_to_servo_cable_X, the true X gap
# (0.0, face-touch); the
# hard 0.0 mm^3 interference check is the gate. A Y-shift was rejected:
# the north leg cannot cross X 99..103 in the TOP_B Y band at Z 62..65,
# and going around Buck #2's west face (X 103.5) leaves no room for a
# 3 mm leg (TOP_B ends X 103, Buck #2 starts X 103.5).
SERVO_CABLE_SOUTH_OUT = (109.0, 112.0, -26.8, -20.0, MOTOR_WIRE_Z_TOP_TOP + 0.5, MOTOR_WIRE_Z_TOP_TOP + 3.5)
SERVO_CABLE_EAST = (97.0, 112.0, -26.8, -24.0, MOTOR_WIRE_Z_TOP_TOP + 0.5, MOTOR_WIRE_Z_TOP_TOP + 3.5)
SERVO_CABLE_JOG = (97.0, 98.8, -24.0, -10.0, MOTOR_WIRE_Z_TOP_TOP + 0.5, MOTOR_WIRE_Z_TOP_TOP + 3.5)
SERVO_CABLE_DROP = (97.0, 98.8, -10.0, -7.0, MOTOR_WIRE_Z_TOP, MOTOR_WIRE_Z_TOP_TOP + 3.5)
SERVO_CABLE_UNDER = (97.0, 107.5, -10.0, -7.0, MOTOR_WIRE_Z_TOP, EXO_LOWER_Z_BOT - 2.0)
SERVO_CABLE_TO_SERVO = (104.0, 107.5, -10.0, -7.0, 41.5, EXO_LOWER_Z_BOT - 2.0)
# Pico Micro-USB -> Jetson J9 USB 3.0: straight plug north out of the Pico
# USB (the +Y Pico rib was moved to Y 36..38.5 for this - the old rib at
# Y 27.5..30 blocked ANY plug, see PICO_RIB_Y_IN_POS), east under the deck
# (2.0 mm south of the moved rib), south at X 3..6 (5.37 mm west of the
# left encoder JST plug face at X 11.37 - the X 12..15 lane clipped the
# plug top by 6.53 mm^3 in the first round-4 build), west jog (Y -2.5..0.5,
# 0.5 mm south of the J2 rise), up through the deck rear slot (X 2.5..6.0,
# 2.5 mm west of the STC riser), north on the deck
# top at X 2.5..6.0 (bridges the rear slot - tape it to the deck), east at
# Y 20..24 (clear of the J2 south run) and up into J9's -X face. Tape the
# cable to the deck where it crosses the encoder slot (below-deck south
# run) - same treatment as the FFC over the cooling slot.
PICO_USB_PLUG = (-19.3, -11.7, 26.8, 34.5, EXO_LOWER_Z_TOP + 5.0, EXO_LOWER_Z_TOP + 8.0)
PICO_USB_EAST = (-19.0, 15.0, 30.0, 34.0, EXO_LOWER_Z_TOP + 5.5, EXO_LOWER_Z_TOP + 9.5)
PICO_USB_SOUTH = (3.0, 6.0, 0.5, 34.0, EXO_LOWER_Z_TOP + 5.5, EXO_LOWER_Z_TOP + 9.5)
PICO_USB_JOG = (2.5, 15.0, -2.5, 0.5, EXO_LOWER_Z_TOP + 5.5, EXO_LOWER_Z_TOP + 9.5)
PICO_USB_RISE = (2.5, 6.0, -2.5, 1.5, EXO_LOWER_Z_TOP + 5.5, EXO_UPPER_Z_TOP + 5.0)
PICO_USB_DECK_NORTH = (2.5, 6.0, -2.0, 24.0, EXO_UPPER_Z_TOP + 1.0, EXO_UPPER_Z_TOP + 2.5)
PICO_USB_DECK_EAST = (2.5, 17.5, 20.0, 24.0, EXO_UPPER_Z_TOP + 1.0, EXO_UPPER_Z_TOP + 2.5)
PICO_USB_UP = (14.0, 17.5, 20.0, 28.0, EXO_UPPER_Z_TOP + 2.5, EXO_UPPER_Z_TOP + 11.0)
PICO_USB_J9_PLUG = (17.0, 18.0, 24.5, 27.5, EXO_UPPER_Z_TOP + 7.0, EXO_UPPER_Z_TOP + 11.0)
# MPU9250 I2C (SDA/SCL + VCC/GND, 4x Dupont) -> Pico GP16/GP17: east out
# of the IMU header (blind round 6: the IMU rotated 90 deg south, so the
# header is on its north edge at Y -10.3..-7.7 and the cable leaves east),
# rise east of Buck #1 (0.5 mm clear of its east face at X 85.0), west
# OVER Buck #1 (5.5 mm over its 70.0 mm top; 5.9 mm over the coil top
# 69.6) to the Pico, north, drop onto the +Y end of the Pico's EAST
# header row (GP16 pin 21 / GP17 pin 22 are the top two pins of that row
# with the Pico mounted component-side up, USB at +Y; if the Pico is
# flipped, mirror the drop to the west row). 4.0 mm wide bundle.
IMU_I2C_RISE = (85.5, 87.75, -10.3, -7.7, EXO_LOWER_Z_TOP + 15.6, EXO_LOWER_Z_TOP + 21.5)  # Round 18: +3.0 east with Buck #1's east face (85.0). Round 31: Z0 74.6 = IMU header top (floor 59.0 + 15.6). Blind round 8: Z0 70.6 -> 72.6 (floor 57.0 era).
IMU_I2C_WEST = (-5.0, 87.75, -11.0, -7.0, EXO_LOWER_Z_TOP + 18.5, EXO_LOWER_Z_TOP + 21.5)  # Round 18: X1 follows the moved I2C rise.
IMU_I2C_NORTH = (-8.0, -5.0, -11.0, 23.0, EXO_LOWER_Z_TOP + 18.5, EXO_LOWER_Z_TOP + 21.5)
IMU_I2C_DROP = (-8.0, -5.0, 18.0, 23.0, EXO_LOWER_Z_TOP + 13.0, EXO_LOWER_Z_TOP + 21.5)


# 12 V power distribution keepouts (direct E-TEN1021 15 A toggle switch route — zero MOSFET detour):
# Battery -> XT30 (76.0, -48.0) -> 10 A fuse (50.2, -59.5) -> north over battery (Z 45.5..49.0, 1.0 mm under
# motor-wire centreline, 5.24 mm west of mid NO.23 standoffs) -> +Y wing E-TEN1021 15 A toggle switch (65.0, +66.0)
# -> south/east over battery (Z 45.5..49.0) -> front slot (+Y half) -> tub-top spine -> QSK3786 VCC + Buck #1 + Buck #2.
# Eliminates all 16 AWG wiring near the rear motors & spinning Ø20.2 mm encoder discs!
PWR_BATT_XT30 = (69.5, 74.0, -44.0, -35.0, 29.0, EXO_LOWER_Z_BOT)  # West of (77.7, -39.35) NO.23 standoff
PWR_XT30_DROP = (70.5, 75.5, -64.0, -60.3, 40.0, 50.8)             # Drops from XT30 -Y end bottom (Z 50.8, clear of strap at Y = -54)
PWR_XT30_FUSE_WEST = (58.2, 75.5, -63.8, -60.3, 40.0, 44.0)        # 0.50 mm north of DC5521 zip head & 1.5 mm below DC5521 (45.5), meets fuse X = 58.2
PWR_FUSE_NORTH = (46.7, 50.7, -47.0, 58.1, 45.5, 49.0)            # North across battery (2.5 mm over 43.0 battery, 1.0 mm under 50.0 motor wire) to +Y wing switch
PWR_SWITCH_IN = (50.7, 55.5, 55.0, 58.1, 29.0, 49.0)              # Drops to E-TEN1021 west screw lug approach
PWR_SWITCH_IN_LUG = (53.0, 59.0, 58.1, 62.0, 29.0, 33.0)          # Connects into E-TEN1021 west screw lug face (Y = 62.0)
PWR_SWITCH_OUT = (70.0, 74.0, 55.0, 58.1, 29.0, 49.0)             # Rises from E-TEN1021 east screw lug to Z 45.5..49.0
PWR_SWITCH_OUT_LUG = (70.0, 77.0, 58.1, 62.0, 29.0, 33.0)         # Connects out of E-TEN1021 east screw lug face (Y = 62.0)
PWR_SWITCH_SOUTH = (70.0, 74.0, 12.0, 58.1, 45.5, 49.0)           # South under LMD_LEFT (1.0 mm west of (77.7, +39.35) NO.23 standoff)
PWR_ABOVE_BATT = (70.0, 94.0, 3.5, 12.0, 45.5, 49.0)              # East over battery (43.0) & servo (41.0) into +Y front-slot riser
PWR_FRONT_SLOT_RISE = (91.0, 94.0, 3.5, 6.5, 45.5, EXO_LOWER_Z_TOP + 7.0)
PWR_DECK_EAST_JOG = (94.0, 97.0, 3.5, 6.5, EXO_LOWER_Z_TOP + 4.5, EXO_LOWER_Z_TOP + 7.0)
PWR_SPINE = (92.0, 97.0, -40.0, 40.0, EXO_LOWER_Z_TOP + 4.5, EXO_LOWER_Z_TOP + 7.0)
PWR_LEFT_VCC = (89.75, 97.0, 38.5, 49.62, EXO_LOWER_Z_TOP + 5.5, EXO_LOWER_Z_TOP + 7.0)
PWR_RIGHT_VCC = (89.75, 97.0, -41.5, -31.38, EXO_LOWER_Z_TOP + 5.5, EXO_LOWER_Z_TOP + 7.0)
PWR_BUCK1_IN = (85.0, 97.0, 11.0, 14.0, EXO_LOWER_Z_TOP + 4.5, EXO_LOWER_Z_TOP + 7.0)
PWR_BUCK2_RISER = (92.0, 97.0, -5.4, -2.2, EXO_LOWER_Z_TOP + 4.5, EXO_LOWER_Z_TOP + 19.0)
PWR_BUCK2_OVER = (97.0, 111.0, -5.4, -2.2, EXO_LOWER_Z_TOP + 16.5, EXO_LOWER_Z_TOP + 19.0)
PWR_BUCK2_JOG = (108.0, 111.0, -5.4, 25.75, EXO_LOWER_Z_TOP + 16.5, EXO_LOWER_Z_TOP + 19.0)
PWR_BUCK2_DROP = (108.0, 111.0, 24.25, 25.75, EXO_LOWER_Z_TOP + 4.5, EXO_LOWER_Z_TOP + 19.0)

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
# the deck (0.5 mm over both Pico headers, Z 72.5..75.0) to X -22,
# north at Z 72.5..75.0 (0.5 mm over the Pico west header) and down onto
# the header's north
# end (GP0 pin 1 / GP1 pin 2, Y 20.5..24.0). The 3.2 mm Buck2-over lane
# pinch (PWR_BUCK2_OVER) does not touch this cable.
UART_J6_PLUG = (36.5, 44.5, -49.25, -43.75, EXO_UPPER_Z_TOP + 18.2, EXO_UPPER_Z_TOP + 21.2)
UART_J6_SOUTH_JOG = (40.0, 44.0, -53.0, -43.75, EXO_UPPER_Z_TOP + 18.2, EXO_UPPER_Z_TOP + 21.2)
UART_J6_DROP = (40.0, 44.0, -53.0, -50.5, EXO_UPPER_Z_TOP + 0.5, EXO_UPPER_Z_TOP + 21.2)
UART_DECK_WEST = (11.5, 44.0, -53.0, -50.5, EXO_UPPER_Z_TOP + 0.5, EXO_UPPER_Z_TOP + 2.5)
UART_DECK_NORTH_JOG = (8.5, 11.5, -50.5, -21.0, EXO_UPPER_Z_TOP + 0.5, EXO_UPPER_Z_TOP + 2.5)
UART_SLOT_DROP = (8.5, 11.5, -24.0, -21.0, EXO_LOWER_Z_TOP + 13.5, EXO_UPPER_Z_TOP + 2.5)
UART_TUB_WEST = (-22.0, 11.5, -24.0, -21.0, EXO_LOWER_Z_TOP + 13.5, EXO_LOWER_Z_TOP + 16.0)
UART_PICO_NORTH = (-22.0, -19.0, -21.0, 24.0, EXO_LOWER_Z_TOP + 13.5, EXO_LOWER_Z_TOP + 16.0)
UART_PICO_TOP_JOG = (-25.5, -19.0, 20.5, 24.0, EXO_LOWER_Z_TOP + 13.5, EXO_LOWER_Z_TOP + 16.0)
UART_PICO_DROP = (-25.5, -23.0, 20.5, 24.0, EXO_LOWER_Z_TOP + 13.0, EXO_LOWER_Z_TOP + 16.0)

# Buck output-end assumptions (blind round 5, minor m8 — VERIFY on the
# bought modules before wiring, see docs/WIRING.md): Buck #1 (XH-M249)
# output WEST (its J2 trunk cable leaves the west face) so its 12 V
# input is the EAST face (PWR_BUCK1_IN ends there); Buck #2 (LM2596)
# output SOUTH (its servo trunk cable leaves the south face, blind round 6
# integration — module rotated 90 deg) so its 12 V input is the NORTH face
# (PWR_BUCK2_DROP ends there). If a bought module
# is reversed, swap the input/output ends in the PWR_* tuples and
# re-run the build — do NOT just swap the wires.
# Universal Forward Camera Nose on exo_upper_deck (Pi Cam V2 today -> RealSense D435i later)
CAM_FFC_SLOT = (104.5, 0.0, 4.5, 22.0, 1.5)    # Spare pass-through in the deck (was the PiCam FFC
                                               # route - the FFC now runs over the deck, see below).
# PiCam V2 FFC route to Jetson J5 (finding 11, demonstrated in CAD):
# camera CSI -> down through the camera-mount arch -> west over the mount base
# (Z 105.5..105.9, 0.5 mm above the base top 105.0) -> drop to Z 103.0..103.4 ->
# west UNDER the Jetson carrier (PCB bottom 105.0, 1.6 mm clear) -> north at
# X = 68.0 (2.0 mm clear of the (80, +/-43) standoffs) -> rise outboard of the
# carrier +Y edge (Y 50.5..54.0) -> into J5 from its +Y board-edge face
# (ribbon modelled to the connector face Y = 49.0; the last 5 mm inside the
# connector slot is not modelled - the connector is a solid keepout).
# Insertion side (+Y face) is assumed from the J5 position at the board edge;
# verify the latch orientation on hardware. FFC tape (blind round 2,
# finding 21): the north run (X 60.5..75.5, Z 103.0..103.4) crosses the +Y
# cooling slot (X 40..76, Y 7..33), leaving ~26 mm of 0.4 mm ribbon
# unsupported over a hole, 8.5 mm above the LMD heatsinks - tape the ribbon
# to the deck at the slot (see docs/ASSEMBLY.md step 8, docs/WIRING.md §3).
FFC_RIBBON_HALF_W = 7.5                         # 15 mm wide ribbon
FFC_RIBBON_T = 0.4
FFC_RUN_Z_BOT = EXO_UPPER_Z_TOP + 1.0                            # Under-carrier run Z (1.0 above deck top 102.0)
FFC_RUN_Z_TOP = EXO_UPPER_Z_TOP + 1.4                            # 1.6 mm below Jetson PCB bottom (105.0)
FFC_ARCH_Z_BOT = EXO_UPPER_Z_TOP + 3.5                           # Over-mount-base run Z (0.5 above base top 105.0)
FFC_ARCH_Z_TOP = EXO_UPPER_Z_TOP + 3.9
FFC_NORTH_X = 68.0                              # North-run centre X (ribbon X 60.5..75.5)
FFC_J5_Z_BOT = EXO_UPPER_Z_TOP + 7.8                            # Insertion run Z into J5 (connector Z 106.6..111.6)
FFC_J5_Z_TOP = EXO_UPPER_Z_TOP + 8.2
CAM_BAY_REAR_M3 = [(112.5, -22.5), (112.5, 22.5)]   # 45.0 mm pitch (shared Pi Cam V2 & D435i brace)
CAM_BAY_FRONT_M3 = [(131.0, -18.0), (131.0, 18.0)]  # 36.0 mm pitch (Pi Cam V2 front anchors)
CAM_BAY_TRIPOD_HOLE = (131.0, 0.0)                  # 1/4"-20 tripod screw centered for RealSense D435i

# Current Camera: Raspberry Pi Camera V2 (IMX219: 25 x 23.86 mm, 3 mm M2 standoffs)
PICAM_PCB_W = 25.0
PICAM_PCB_H = 23.86
PICAM_PCB_T = 1.2
PICAM_MOUNT_X_WALL = 132.5                          # upright wall X in [132.5, 135.5]
PICAM_PCB_BACK_X = 138.5                            # +3.0 mm M2 standoffs (clears rear J2 CSI connector)
PICAM_PCB_Z_BOT_LOCAL = 6.0                         # Z_world = 108.0..131.86 mm (< 135.5 mm crown)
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
PICAM_WALL_HALF_Y = 14.2                           # Clears Ø7.0 mm front M3 washers at Y = +/-18.0 (|Y| >= 14.5) by 0.30 mm
PICAM_GUSSET_Z_TOP = 11.2                          # 8.2 x 8.2 mm 45-deg gusset gives 7.0 mm OD M2 nut driver 0.66 mm Z clearance at z_m2_low = 15.362

# Future Camera Upgrade: Intel RealSense D435i (90 x 25 x 25 mm, +Y USB-C clear of (95, +55.5) pillar)
D435_WIDTH_Y = 90.0
D435_DEPTH_X = 25.0                                 # X in [118.5, 143.5]
D435_HEIGHT_Z = 25.0                                # Z_world = 102.0..127.0 mm (< 135.5 mm crown)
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
    (LIDAR_CX + 28.0, -28.0),                       # (86.0, +/-28.0) front leg pair (56.0 mm span; SLAMTEC A1M8 Datasheet v2.4 Fig. 5-2 p.17: front row 28.0 from turret centre, rear row 42.0 the other side -> 70.0 separation)
    (LIDAR_CX + 28.0, 28.0),
    (LIDAR_CX - 42.0, -20.0),                       # (16.0, +/-20.0) rear leg pair (40.0 mm span)
    (LIDAR_CX - 42.0, 20.0),
]
LIDAR_MOTOR_CX = LIDAR_CX - 45.5                    # +12.5 mm -> motor disc bottom at Z = 142.4 mm (bushing 141.6)
LIDAR_CABLE_SLOT = (6.0, 0.0, 12.0, 18.0, 3.0)      # Rear Micro-USB slot (X in [0..12], behind Jetson X = 18!)
LIDAR_HDR7_CENTER = (53.8, 25.1)                    # Fit-test calibrated 7-pin 5267-7A header center (+3.0 mm X, -3.0 mm Y from r27)
LIDAR_HDR7_SIZE = (22.6, 7.5, 6.5)                  # Physical 7-pin 5267-7A header housing (X, Y, Z)
LIDAR_7PIN_SLOT = (54.4, 25.0, 27.6, 15.0, 2.5)     # Fit-test calibrated pass-through (X [40.6, 68.2], Y [17.5, 32.5], ~3.5 mm margin around mated plug)
# 7-pin LiDAR harness route (finding 12, demonstrated in CAD as
# make_lidar_harness in electronics.py): plug mates to the downward header
# from BELOW with the LiDAR off the crown, then the cable runs UNDER the
# crown at Z 132.5..135.0 (0.5 below the crown floor 135.5, 4.5 mm clear of
# the Jetson heatsink in Y on the west run) west at Y = 26.5, south at X = 6.0,
# up through the rear slot (6.0, 0.0), east on the crown top at Z 138.5..141.0
# (2.5 below the RPLIDAR bottom PCB 143.5, 0.6 below the motor-disc bushing
# 141.6, 0.3 east of the STC tray wall) to X = 37.1, north to Y = 39.2, then
# west into the STC JST +X face. The cable does NOT return through the 7-pin
# slot (the header takes most of the slot). 4.0 mm wide x 2.5 mm thick keepout throughout.
HARNESS_HALF_W = 2.0                            # 4.0 mm wide cable keepout
HARNESS_T = 2.5
HARNESS_Z_UNDER_BOT = EXO_CROWN_Z_BOT - 3.0
HARNESS_Z_UNDER_TOP = EXO_CROWN_Z_BOT - 0.5                     # 0.5 mm below crown floor (135.5)
HARNESS_Z_TOP_BOT = EXO_CROWN_Z_TOP + 0.5                       # OPT-A: on-crown-top run re-anchored to the crown TOP (was crown_bot+3.5; identical at crown T 3.0). 0.5 above crown top 138.0.
HARNESS_Z_TOP_TOP = EXO_CROWN_Z_TOP + 3.0                       # OPT-A: re-anchored to crown top. 2.5 below RPLIDAR PCB (143.5)
HARNESS_WEST_Y = 26.5                           # Under-crown west-run centre Y
HARNESS_NORTH_X = 37.1                          # On-crown north-run centre X (X 35.1..39.1: 0.30 mm east of STC wall 34.8, 0.40 mm west of hdr7 39.5)
HARNESS_JST_Y = 39.2                            # Final-run centre Y (into STC JST face)
LIDAR_PLUG_CENTER_Y = 25.4                      # +0.3 mm outboard latch offset relative to LIDAR_HDR7_CENTER
LIDAR_PLUG_SIZE = (22.6, 8.8, 7.0)             # 7-pin mating plug housing with latch (X, Y, Z)
LIDAR_PLUG_Z_BOT = LIDAR_BASE_Z - 8.0                        # Plug Z 130.0..137.0 (OPT-A; mates header from below)

# Slamtec STC-A0317-R01 (CP2102 RPLIDAR A1M8 USB-UART Adapter): 38.0 x 20.0 mm PCB (caliper-measured by Liam 2026-11-30 — length and width)
# TRAY POSITION FROZEN (blind round 2, finding 23): do not move
# STC_ADAPTER_CX/CY without re-running build_all.py. The STC PCB corner
# (32.0, 29.2) clears the RPLIDAR bottom-PCB hull by only 0.39 mm in plan
# (sharp corner; ~0.74 mm with the R1.5 PCB rounding) - the old "~2.9 mm"
# was a wrong recomputation (it subtracted a circle distance from a
# centre-segment distance). The design still passes because the STC PCB
# sits 2.4 mm BELOW the LiDAR PCB (139.5..141.1 vs 143.5..145.1), so the
# true 3D clearance is hypot(0.39, 2.4) = 2.43 mm; the closest part that
# overlaps the LiDAR PCB in Z, the JST (top 145.3), is 4.62 mm clear in
# plan. Guarded by the Crown_STC_PCB_to_LiDAR_PCB_3D and
# Crown_STC_JST_to_LiDAR_PCB margins in build_all.py (>= 2.20 mm).
STC_ADAPTER_CX = 13.0                               # X in [-6.0, +32.0 mm] (+X 7-pin JST -> RPLIDAR, -X Micro-USB -> Jetson J10)
STC_ADAPTER_CY = 39.2                               # Y in [+29.2, +49.2 mm] (outboard of smooth A1M8-R5 bottom PCB)
STC_ADAPTER_LEN_X = 38.0  # Caliper-measured by Liam 2026-11-30 (was 36.5, photo-derived from 20.0 mm width * 1.816 aspect = 36.32). Pocket 40.0 mm -> 1.0 mm clearance per end for the PCB alone, acceptable for a PCB in a tray; pocket NOT widened further (see STC_ADAPTER_TOTAL_LEN_X).
STC_ADAPTER_WID_Y = 20.0                            # Caliper-measured full PCB width
STC_ADAPTER_PCB_T = 1.6
STC_ADAPTER_STANDOFF_H = 1.5                        # 1.5 mm standoff rails -> Z_pcb = 139.5 mm (OPT-A; was 142.0)
STC_TRAY_INNER_X = 40.0                             # 1.0 mm clearance per end for the 38.0 mm board (X in [-7.0, +33.0]); widened from 38.0 mm when the length was photo-derived. Outer wall to crown X-min is 1.20 mm - see build_all.py margin exception. That margin is set by the tray wall position, not by the PCB length, so it is unchanged by the 38.0 mm measurement.
STC_TRAY_INNER_Y = 21.2                             # 0.60 mm clearance per side (Y in [+28.6, +49.8])
STC_TRAY_WALL_T = 1.8                               # Outer walls X in [-8.8, +34.8], Y in [+26.8, +51.6]
STC_TRAY_WALL_H = 4.5                               # Vertical L-corner retention walls (Z_local = 2.5..7.0 -> wall top 142.5, 1.0 mm below the LiDAR bottom PCB at 143.5; blind round 5 m3 lowered 5.0 -> 4.5. Still 1.4 mm above the STC PCB top at 141.1, so the board stays retained. The other two floor exceptions stay: outer wall 1.20 mm from the crown X-min edge and the STC corner 0.39 mm in plan from the LiDAR hull (2.43 mm in 3D) - tray position is frozen, see the stacked-risk note in build_all.py MARGIN_MIN_OVERRIDES.)
STC_ADAPTER_TOTAL_LEN_X = 40.1  # Caliper-measured by Liam 2026-12-01, blind round 6: PCB 38.0 + 2.1 mm connector protrusion at the +X (JST) end. Pocket stays 40.0 mm -> 0.0 mm total-length clearance; the protrusion passes through the tray's already-open east end (exo_chassis.py 45 x 15 mm subtract: open band Y 31.7..46.7, connector Y 33.3..45.1) — that open end IS the connector cutout (STC_CONNECTOR_CUTOUT_* below). Do NOT widen the pocket: +X widening pushes the STC corner into the LiDAR hull and the west outer wall would sit 0.2 mm from the crown edge. The black 40.1 x 35.4 mm RoboPeak board is NOT used — model nothing for it.
STC_CONNECTOR_PROTRUSION_X = 2.1  # JST socket overhang past the PCB +X edge (X 32.0..34.1)
STC_CONNECTOR_CUTOUT = (32.0, 34.1, 33.3, 45.1)  # (x0, x1, y0, y1) required opening in the tray east wall; already provided by the open east end — see STC_ADAPTER_TOTAL_LEN_X
STC_ZIP_SLOTS = [(13.0, 27.5), (13.0, 50.9)]        # 4.5 x 2.2 mm zip-tie slots centered in 8.0 mm mid-wall gap
EXO_CROWN_LOUVER_CX = 60.5                          # X in [40.0, 81.0]; louver slots at Y = +/-10.75 (Y in [7.0, 14.5] / [-14.5, -7.0]) directly above Jetson heatsink Y [-20.0, +20.0], X [39.5, 97.5] (round 14, R13 m1: heatsink +0.5 mm east)
EXO_CROWN_LOUVER_LEN_X = 41.0                       # 5.2 mm ahead of STC outer wall (+34.8)
EXO_CROWN_LOUVER_CY = 10.75                         # Louver slot centre Y (Y in [7.0, 14.5] -> 3.00 mm solid bridge to LIDAR_7PIN_SLOT Y_min 17.5)
EXO_CROWN_LOUVER_WID_Y = 7.5                        # Louver slot width in Y

# ---------------------------------------------------------------------------
# OPT-A weight relief (amr-nano-optimized/OPTIMIZATION_SPEC.md §2.6)
# ---------------------------------------------------------------------------
# Extra through-pockets in the three printed floors, cut by _subtract_slot
# loops in exo_chassis.py. Tuples are (cx, cy, len_x, len_y, corner_r).
# Placement rules used: >= 6.0 mm from bolt holes, slots, ribs and plate
# edges unless noted; clear of all mounts, cooling slots and cable keepouts
# (per-pocket notes give the binding clearance). D7/D8 sit on 1.5 mm webs
# to the cooling/side slots (the deck already carries a 0.7 mm web at the
# side slot / gusset) and D4 on 3.0 mm webs — blind review to confirm.
# Crown (2.5 mm floor): the (44, -38) pocket widens 60 -> 68 in
# exo_chassis.py; the pair below adds 2 x 28 x 13.5 mm. MERGED VOIDS
# (OPT-A blind round 1, minor m3 — verified from the crown STEP): each
# extra pocket OVERLAPS a pre-existing pocket and merges into one void —
# +Y extra meets the (84, 42) pocket over X 72..88, Y 38.5..48 (148.1 mm2
# overlap); -Y extra meets the widened (44, -38) pocket over X 60..78,
# Y -48..-38.5 (165.6 mm2 overlap). Merged voids: +Y X 60..96, Y 36..52;
# -Y X 10..88, Y -52..-28. TRUE minimum web (OPT-A blind round 2,
# minor F1 — verified from the crown STEP): 2.00 mm between the
# (3, -35) pocket (east edge X = 8.0) and the widened (44, -38) pocket
# (west edge X = 10.0), straight-to-straight over Y -43..-32. The
# OPT-A widening 60 -> 68 cut this web from 6.0 mm to 2.0 mm; 2.0 mm is
# still above the 1.5 mm practical limit, so this is documentation, not
# a structural fail — do NOT change the pocket geometry. Other webs
# (hole radii included): 7-pin slot -> merged +Y void 6.0 mm (slot
# north edge Y 32.5 to extra south edge Y 38.5, straight-to-straight
# over X 63..65.7; the 3.5 mm Y-gap to the pre-existing pocket's south
# edge Y 36.0 is NOT a web — the X ranges do not overlap there, slot
# X <= 68.2 vs pocket X >= 72; corner-to-corner to that pocket is
# 7.44 mm); leg-hole web 6.65 mm ((16, +/-20) holes to the widened
# pocket edge, 8.0 - 1.35); bolt web 6.09 mm ((95, +55.5) hole to the
# merged +Y void); edge web 8.0 mm (void Y 52 to crown edge Y 60).
# Fold the merged floor into the crown flex test (spec §5 item 3):
# load the crown at the merged +Y/-Y bays AND at the 2.00 mm web bay
# (between the (3, -35) and widened (44, -38) pockets, around (9, -38)),
# not only at the centre — no rib remains between the extra and
# pre-existing pockets.
EXO_CROWN_RELIEF_EXTRA = [
    (74.0, 45.25, 28.0, 13.5, 3.0),   # +Y: merges with (84, 42) pocket; webs 6.0 to 7-pin slot, 6.09 to (95, 55.5) bolt, 8.0 to edge
    (74.0, -45.25, 28.0, 13.5, 3.0),  # -Y mirror; merges with widened (44, -38) pocket
]
# Deck (3.0 mm floor).
EXO_UPPER_RELIEF_EXTRA = [
    (27.5, 0.0, 13.0, 12.0, 3.0),    # rear-centre: 3.0 from J2 cable plan (X <= 18), 6.0 from cooling slots
    (-2.0, 34.0, 4.0, 20.0, 1.5),    # rear +Y: 6.0 from rear edge, 7.5 from rear pillar (r 1.5: RectangleRounded needs w/h > 2r)
    (-2.0, -34.0, 4.0, 20.0, 1.5),   # rear -Y mirror
    (81.0, 0.0, 4.0, 40.0, 1.5),     # front-mid: 3.0 webs to cooling slots (X <= 76) and front slot (X >= 86) (r 1.5: w/h > 2r)
    (93.0, 40.0, 14.0, 8.0, 3.0),    # east +Y: 4.6 from Jetson slot (X <= 81.4), 8.0 from front slot (Y <= 28)
    (93.0, -40.0, 14.0, 8.0, 3.0),   # east -Y mirror
    (32.0, 38.0, 7.0, 7.0, 2.0),     # west +Y: 1.5 webs to cooling slot (Y <= 33) and side slot (Y >= 43)
    (32.0, -38.0, 7.0, 7.0, 2.0),    # west -Y mirror
    (107.5, 37.5, 5.0, 13.0, 2.0),   # nose +Y: 7.2 from rear cam M3, 6.6 from nose slant edge
    (107.5, -37.5, 5.0, 13.0, 2.0),  # nose -Y mirror
    (129.5, 33.0, 7.0, 14.0, 2.0),   # nose +Y front: 6.4 from front cam M3 (131, 18), 6.0 from east edge
    (129.5, -33.0, 7.0, 14.0, 2.0),  # nose -Y front mirror
]
# Tub (3.0 mm floor).
EXO_TUB_RELIEF_EXTRA = [
    (26.5, 30.0, 9.0, 8.0, 2.0),     # encoder-south +Y: 3.2 from LMD diag slot, 2.3 plan from spinning encoder disc, above motor can; OPT-A fix: was (26.5, 28.5, 9x11) but its south edge Y=23.0 undercut the Buck #1 north cradle wall (X 17.5..26.5, Y 22.5..24.5), leaving a 5.9 mm2 ceiling at floor-top Z=3.0 (printability warning, opt-a run). Moved north: south edge Y=26.0, 1.5 mm web to the rail; rail footprint fully on solid floor, no ceiling. Volume (OPT-A blind round 1, minor m4 — reconciled): pocket shrinks 27.0 mm2 gross (95.57 -> 68.57 mm2) but only 21.0 mm2 net — 6.0 mm2 of the ORIGINAL pocket was already void, cut by the Buck #1 crosswise zip-tie slot at (30.0, 24.25) — so the tub gains 21.0 x 3.0 = 63.0 mm3, matching the build-02 -> build-03 tub delta exactly (65,065.7 -> 65,128.7). The naive -81 mm3 (27.0 x 3.0) ignored that 6.0 mm2 / 18.0 mm3 overlap; there is no missing volume.
    (26.5, -28.5, 9.0, 11.0, 2.0),   # encoder-south -Y mirror
    (26.5, 39.0, 9.0, 10.0, 2.0),    # mid-north +Y: 3.2 from LMD diag slot (X), 4.5 (Y)
    (26.5, -39.0, 9.0, 10.0, 2.0),   # mid-north -Y mirror
    (84.0, 66.5, 8.0, 7.0, 2.0),     # wing +Y: 2.0 from transverse rib (X 76..78), 2.3 from guard rail
    (84.0, -66.5, 8.0, 7.0, 2.0),    # wing -Y mirror
    (48.0, -16.5, 16.0, 5.0, 2.0),   # centre-south: 3.4 from LMD diag slot, 5.8 from Buck #1 south rail
    (45.0, 66.5, 10.0, 7.0, 2.0),    # wing-inner +Y: 2.0 from west transverse rib (X 52..54) and wing rib (Y 59..61)
]
