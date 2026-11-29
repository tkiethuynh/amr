"""Shared mechanical parameters for the AMR chassis and upper stack (units: mm).

Coordinate convention (matches ROS REP-103 / urdf/amr_base.urdf.xacro):
  +X : Forward (rear axle = 0.0, front Ackermann kingpin axle = +137.0)
  +Y : Left
  +Z : Up (Z = 0.0 is ground in assembly models; Z = 0.0 is plate bottom in flat exports)

Physical kit baseline:
  Complete NO. 1-NO. 34 Taobao Ackermann frame-and-motors kit:
    - NO. 1: Stock 2.0 mm flat stamped metal lower base plate (holes only; NO steps/ribs)
    - NO. 2: Stock acrylic upper chassis plate on brass standoffs (NO. 22 / NO. 23)
    - NO. 5: Dual RS365 DC motors with PA2.0-6P Dupont Hall encoders (24 CPR)
    - NO. 11-NO. 13: MG996R servo mounted horizontally on 2x L-brackets (NO. 13) with
      plastic horn (NO. 12) pointing upward (+Z)
    - NO. 33-NO. 34: Pull-up resistors and snap-in rocker power switch
"""

# ---------------------------------------------------------------------------
# Vehicle Envelope & Kinematics
# ---------------------------------------------------------------------------
WHEEL_D = 65.0
WHEEL_W = 27.15           # Calibrated inner-to-outer tire span: (182.0 - 127.7) / 2
WHEELBASE = 137.0         # Rear axle (X=0) to front kingpin axle (X=+137)
REAR_TRACK = 154.85       # Center-to-center rear tires: (182.0 + 127.7) / 2
FRONT_TRACK = 143.6       # Center-to-center front tires
KINGPIN_TRACK = 116.0     # Steering kingpin pivots at Y = +/-58.0
GROUND_CLEARANCE = 19.0   # Underside of stock 2.0 mm metal base (NO. 1)
BUMPER_TIP_X = 218.5      # Rear tire back (-32.5) to bumper tip (+218.5) = 251.0 mm

# ---------------------------------------------------------------------------
# Fasteners & Tolerances
# ---------------------------------------------------------------------------
M3_HOLE_D = 3.2
M25_HOLE_D = 2.7
STANDOFF_OD = 6.0         # Standard M3 hex/round brass or nylon standoff OD

# ---------------------------------------------------------------------------
# Stock NO. 1 Flat Stamped Metal Base Plate (2.0 mm, holes only)
# ---------------------------------------------------------------------------
NO1_THICKNESS = 2.0
NO1_Z_BOT = GROUND_CLEARANCE                  # 19.0 mm
NO1_Z_TOP = NO1_Z_BOT + NO1_THICKNESS         # 21.0 mm

NO1_OUTLINE_PTS = [
    (-18.0, -52.0),
    (80.0, -52.0),
    (102.0, -35.0),
    (140.0, -35.0),
    (140.0, 35.0),
    (102.0, 35.0),
    (80.0, 52.0),
    (-18.0, 52.0),
]
NO1_CORNER_R = 4.0

# Stock hole patterns on NO. 1 (reused directly without drilling steel):
# 1) Rear motor/gearbox bulkhead (48.0 x 88.0 mm)
REAR_BULKHEAD_HOLES = [
    (-13.0, -44.0),
    (-13.0, 44.0),
    (35.0, -44.0),
    (35.0, 44.0),
]
# 2) Mid-chassis outboard pattern (78.7 mm span; verify exact X with calipers)
MID_OUTBOARD_HOLES = [
    (73.9, -39.35),
    (73.9, 39.35),
]
# 3) Front Ackermann steering & bumper bulkhead (25.0 x 58.0 mm)
FRONT_BULKHEAD_HOLES = [
    (110.0, -29.0),
    (110.0, 29.0),
    (135.0, -29.0),
    (135.0, 29.0),
]
# 4) Stock L-bracket (NO. 13) servo mounting holes on NO. 1 (verify exact X with calipers)
NO1_SERVO_L_HOLES = [
    (119.0, -24.25),
    (119.0, 24.25),
]

NO1_ALL_HOLES = (
    REAR_BULKHEAD_HOLES
    + MID_OUTBOARD_HOLES
    + FRONT_BULKHEAD_HOLES
    + NO1_SERVO_L_HOLES
)

# ---------------------------------------------------------------------------
# Stock Reference Hardware Envelopes (Motors, Servo, Battery, Switch)
# ---------------------------------------------------------------------------
# Rear RS365 motors + 1:4.5 gearboxes + 54T gears (motor_dimensions.png)
MOTOR_X_CENTER = 11.0
MOTOR_Z_CENTER = WHEEL_D / 2.0 + 4.5          # 37.0 mm (1:4.5 gear mesh offset)
MOTOR_CAN_D = 27.5
MOTOR_CAN_LEN = 32.4
MOTOR_Y_OUTER = 49.0                          # Outer can face at Y = +/-49.0
MOTOR_PCB_D = 20.2
GEAR_54T_D = 32.0
GEAR_54T_Y = 61.0
MOTOR_BRACKET_FLANGE_H = 3.0                  # NO. 6 motor bracket mounting tab height above NO. 1

# MG996R servo (NO. 11) horizontally on NO. 13 L-brackets atop NO. 1; horn NO. 12 upward (+Z)
SERVO_X_REAR = 96.5                           # Body X in [96.5, 137.5]; flange at [123.5, 126.0]
SERVO_LEN_X = 41.0
SERVO_WIDTH_Y = 40.0
SERVO_THICK_Z = 20.0
SERVO_Z_BOT = NO1_Z_TOP + 2.0                 # 23.0 mm (2.0 mm L-bracket lower foot clearance)
SERVO_FLANGE_X = 123.5                        # 27.0 mm forward of servo rear face
SERVO_SPLINE_Y = 10.25
SERVO_SPLINE_Z = SERVO_Z_BOT + SERVO_THICK_Z / 2.0  # 33.0 mm
SERVO_HORN_BALL_R = 13.0                      # Upward (+Z) horn ball center Z = 46.0 mm, tip Z = 49.0 mm
SERVO_HORN_TIP_R = 16.0

# 3S 18650 + 40A BMS Battery pack sitting directly on flat NO. 1 plate between wheels/motors
BAT_CX = 58.0                                 # X in [29.0, 87.0] -> 4.25 mm ahead of motors (+24.75)
BAT_LEN_X = 58.0
BAT_LEN_Y = 70.0                              # Y in [-35.0, +35.0] -> 1.35 mm clear of MID_OUTBOARD_HOLES
BAT_HEIGHT_Z = 19.0                           # Z in [21.0, 40.0]

# Included NO. 34 snap-in rocker power switch (verify exact body cutout with calipers)
NO34_CUTOUT_L = 19.2                          # Along X (standard 20x13 KCD1-11 panel cutout)
NO34_CUTOUT_W = 13.0                          # Along Y
NO34_CUTOUT_R = 0.5
NO34_DECK1_CENTER = (54.5, -42.0)             # Between (+35,-44) and (+73.9,-39.35), 3.5 mm from -Y edge

# ---------------------------------------------------------------------------
# Stock Acrylic Upper Plate NO. 2 (reference only; verify standoff height & holes with calipers)
# ---------------------------------------------------------------------------
NO2_THICKNESS = 3.0
NO2_STANDOFF_H = 30.0                         # Stock brass standoff height ref (NO. 22/23)
NO2_Z_BOT = NO1_Z_TOP + NO2_STANDOFF_H        # 51.0 mm (top 54.0 mm, above 49.0 mm servo horn tip)
NO2_SWITCH_CENTER = (18.0, -36.5)             # Rear-right corner seen in kit assembly photo

# ---------------------------------------------------------------------------
# Custom Printable Upper Stack (Decks 1-3, PETG, Bambu Lab A1 mini <= 180 x 180 mm)
# ---------------------------------------------------------------------------
DECK_T = 3.0
DECK0_TO_DECK1_H = 45.0                       # Standoffs directly onto NO. 1 top (Z = 21 -> 66 mm)
DECK_TO_DECK_H = 40.0                         # Standoffs between Deck 1->2 and Deck 2->3

DECK1_Z_BOT = NO1_Z_TOP + DECK0_TO_DECK1_H    # 66.0 mm (clears 49 mm servo horn & 61.05 mm JST plugs)
DECK2_Z_BOT = DECK1_Z_BOT + DECK_T + DECK_TO_DECK_H   # 109.0 mm
DECK3_Z_BOT = DECK2_Z_BOT + DECK_T + DECK_TO_DECK_H   # 152.0 mm

# Shared upper deck base envelope (Decks 2 & 3 = 140 x 104 mm; Deck 1 adds front nose for +110 holes)
PLATE_X_MIN = -27.0
PLATE_X_MAX = 113.0                           # Length = 140.0 mm
PLATE_HALF_W = 52.0                           # Width = 104.0 mm
PLATE_CORNER_R = 4.0

DECK1_OUTLINE_PTS = [
    (PLATE_X_MIN, -PLATE_HALF_W),
    (108.0, -PLATE_HALF_W),
    (117.0, -36.0),
    (117.0, 36.0),
    (108.0, PLATE_HALF_W),
    (PLATE_X_MIN, PLATE_HALF_W),
]

# Deck 0 -> Deck 1 mounting holes (bolts straight onto stock NO. 1 holes — zero drilling!)
DECK1_STOCK_MOUNT_HOLES = (
    REAR_BULKHEAD_HOLES
    + MID_OUTBOARD_HOLES
    + [
        (110.0, -29.0),
        (110.0, 29.0),
    ]
)

# Coaxial 4x outer M3 standoff holes (Deck 1 -> Deck 2 -> Deck 3):
# Rear holes (-13, +/-44) pass coaxial straight down into stock NO. 1 rear bulkhead!
# Front holes (+103, +/-44) sit 6.4 mm inside Y=+/-52 edges and 8.4 mm inside X=+113 edge.
OUTER_STANDOFF_HOLES = [
    (-13.0, -44.0),
    (-13.0, 44.0),
    (103.0, -44.0),
    (103.0, 44.0),
]

# Deck 1 cable pass-through slots
DECK1_REAR_SLOT = (13.0, 0.0, 18.0, 36.0, 3.0)
DECK1_FRONT_SLOT = (76.0, 0.0, 12.0, 28.0, 3.0)

# Deck 2: Jetson Nano 2GB (P3542: 80 x 100 x 29 mm on 5 mm M2.5 standoffs -> Z = 117..146 mm)
JETSON_STANDOFF_H = 5.0
JETSON_SLOT_XS = [7.0, 65.0]
JETSON_SLOT_Y_MID = 43.0                      # Centers +/-39.5..+/-46.5 (7.0 mm travel, overall +/-38.1..+/-47.9)
JETSON_SLOT_LEN = 9.8
JETSON_SLOT_W = 2.8
DECK2_COOLING_SLOT = (43.0, 0.0, 38.0, 52.0, 6.0)
DECK2_REAR_SLOT = (-4.0, 0.0, 12.0, 32.0, 3.0)
CAM_MOUNT_HOLES = [(105.0, -12.5), (105.0, 12.5)]
CAM_FFC_SLOT = (94.0, 0.0, 5.0, 22.0, 1.5)

# Deck 3: RPLIDAR A1M8 on 15 mm M2.5 risers -> Z_motor_bot = 149 mm (> 146 mm Jetson), Z_scan = 194 mm
LIDAR_CX = 43.0
LIDAR_RISER_H = 15.0
LIDAR_RISER_HOLES = [
    (LIDAR_CX + 28.0, -28.0),
    (LIDAR_CX + 28.0, 28.0),
    (LIDAR_CX - 42.0, -20.0),
    (LIDAR_CX - 42.0, 20.0),
]
LIDAR_MOTOR_CX = LIDAR_CX - 45.5              # -2.5 mm
LIDAR_MOTOR_D = 33.6
LIDAR_CABLE_CX = LIDAR_CX - 23.7              # +19.3 mm
LIDAR_KEYHOLE_X_MAX = LIDAR_CABLE_CX + 7.7    # +27.0 mm
LIDAR_KEYHOLE_W = 22.0
