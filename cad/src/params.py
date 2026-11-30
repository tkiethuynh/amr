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
STANDOFF_OD = 6.0          # Stock brass M3 standoff OD (NO. 22 / NO. 23)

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
MOTOR_Z_CENTER = WHEEL_D / 2.0 + 4.5          # 37.0 mm (1:4.5 gear mesh)
MOTOR_CAN_D = 27.5
MOTOR_CAN_LEN = 32.4
MOTOR_Y_OUTER = 49.0                          # Outer can face at Y = +/-49.0
MOTOR_PCB_D = 20.2
GEAR_54T_D = 32.0
GEAR_54T_Y = 61.0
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

# 3S 18650 Battery Pack (55.0 x 68.0 x 20.0 mm, internal BMS, 10 cm leads exiting -Y)
BAT_CX = 54.6                                 # X in [27.1, 82.1] -> 2.35 mm ahead of motors & 2.40 mm behind servo
BAT_LEN_X = 55.0
BAT_LEN_Y = 68.0                              # Y in [-34.0, +34.0] -> 2.35 mm clear of mid standoffs +/-36.35
BAT_HEIGHT_Z = 20.0                           # Z in [21.0, 41.0]

# Included NO. 34 Mini Snap-in Rocker Switch (KCD11: exact 13.75 x 9.0 mm cutout per user 2D CAD)
NO34_CUTOUT_L = 13.75                         # Along X
NO34_CUTOUT_W = 9.0                           # Along Y
NO34_CUTOUT_R = 0.4
NO34_TUB_CENTER = (65.0, -66.5)               # Right (-Y) flared wing of exo_lower_tub
NO2_SWITCH_CENTER = (10.5, -36.5)             # Stock acrylic plate NO. 2 reference switch cutout

# External DC5521 Female Charging Jack Zip-Tie Mount on -Y Wing ahead of NO. 34 Switch
DC5521_JACK_CX = 83.0                         # X in [77.75, 88.25 mm] (ahead of NO. 34 X_max = 71.9)
DC5521_JACK_D = 10.5                          # Z in [40.5, 51.0 mm] tucked snug against exo_lower_tub underside
DC5521_JACK_Y_OUTER = -74.0                   # Barrel mouth flush at -Y wing edge (-74.5 mm)
DC5521_JACK_LEN_Y = 30.0                      # Y in [-74.0, -44.0 mm] (9.0 mm clear of battery -35.0 mm)
DC5521_ZIP_SLOTS = [(77.5, -66.5), (88.5, -66.5)]  # 2.2 x 4.5 mm zip-tie slots on -Y wing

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

# Level 2: exo_upper_deck (Floor Z = 92..95 mm, Pillars Z = 95..130.5 mm -> 38.5 mm print height)
EXO_UPPER_Z_BOT = EXO_LOWER_Z_TOP + EXO_LOWER_PILLAR_H  # 92.0 mm
EXO_UPPER_Z_TOP = EXO_UPPER_Z_BOT + EXO_FLOOR_T         # 95.0 mm
EXO_UPPER_PILLAR_H = 35.5                           # Clear vertical space 95..130.5 mm (Jetson top = 127.5 mm)

# Level 3: exo_lidar_crown (Solid 3.0 mm insulating bridge Z = 130.5..133.5 mm + STC cradle Z = 138.5 mm)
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
EXO_LOWER_TO_UPPER_BOLTS = [
    (-2.0, -48.0),
    (-2.0, 48.0),
    (101.5, -47.5),
    (101.5, 47.5),
]

# Floor pass-through slots on exo_lower_tub
EXO_TUB_ENCODER_SLOT = (11.0, 0.0, 16.0, 38.0, 3.0)  # Clears upward PA2.0-6P Dupont plugs (X = 11, Y = +/-10.6 +/-4.75)
EXO_TUB_FRONT_SLOT = (95.5, 0.0, 9.5, 24.0, 2.5)     # Routes servo + buck cables ahead of MPU6050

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

# 3) Dual 5V Buck Converters centered longitudinally between left & right LM18200s
BUCK1_CENTER = (46.0, 11.0)                         # X in [28.0, 64.0], Y in [+1.0, +21.0] (5.1V / 5A)
BUCK1_SIZE = (36.0, 20.0, 14.0)
BUCK2_CENTER = (46.0, -11.0)                        # X in [30.0, 62.0], Y in [-21.0, -1.0] (5V / 3A Servo)
BUCK2_SIZE = (32.0, 20.0, 13.0)
BUCK_SLOT_HOLES = [
    (46.0 + dx, cy)
    for cy in (11.0, -11.0)
    for dx in (-13.0, 13.0)
]
BUCK_SLOT_LEN = 6.0
BUCK_SLOT_W = 3.2

# 4) MPU6050 (GY-521) IMU: 16 x 21 mm on 4 mm M3 standoffs ahead of bucks
IMU_CENTER = (77.0, 0.0)                            # X in [69.0, 85.0], Y in [-10.5, +10.5]
IMU_WID_X = 16.0
IMU_LEN_Y = 21.0
IMU_STANDOFF_H = 4.0
IMU_MOUNT_HOLES = [
    (77.0, -7.75),
    (77.0, 7.75),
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
EXO_UPPER_REAR_SLOT = (7.5, 0.0, 11.0, 34.0, 3.0)   # Clean cable trunk up to Jetson/Pico

# Direct Plug-In TP-Link Archer T2U Plus AC600 (57.8 x 18.0 x 173.4 mm official)
# Plugged into Jetson J10 upper USB 2.0 pointing rearward (-X) with 5 dBi antenna tilted 90 deg vertical (+Z)
T2U_PORT_Y = 8.0                                    # J10 dual USB 2.0 centerline (leaves J9 USB 3.0 free for D435i)
T2U_PORT_Z_OFFSET = 12.0                            # Upper J10 port center above Jetson PCB -> Z_world = 111.0 mm
T2U_PORT_GAP_X = 0.2                                # 0.2 mm B-Rep gap off J10 face (X = 18.0 mm)
T2U_BODY_LEN_X = 34.8                               # Exposed faceted body X in [-17.0, +17.8 mm]
T2U_BODY_WID_Y = 18.0                               # Y in [-1.0, +17.0 mm] (clear of J9 USB3 & J3 Ethernet)
T2U_BODY_THICK_Z = 12.0                             # Z in [105.0, 117.0 mm]
T2U_HINGE_CX = JETSON_X_MIN - T2U_PORT_GAP_X - T2U_BODY_LEN_X - 5.5   # -22.5 mm (7.5 mm behind crown -10.0)
T2U_ANT_TOTAL_H = 173.4                             # Official height from body bottom (105.0) to tip (278.4 mm)
T2U_ANT_BASE_D = 10.0
T2U_ANT_TIP_D = 7.6

# Universal Forward Camera Nose on exo_upper_deck (Pi Cam V2 today -> RealSense D435i later)
CAM_FFC_SLOT = (104.5, 0.0, 4.5, 22.0, 1.5)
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

# Future Camera Upgrade: Intel RealSense D435i (90 x 25 x 25 mm, +Y USB-C clear of (95, +55.5) pillar)
D435_WIDTH_Y = 90.0
D435_DEPTH_X = 25.0                                 # X in [118.5, 143.5]
D435_HEIGHT_Z = 25.0                                # Z_world = 95.0..120.0 mm (< 130.5 mm crown)
D435_X_BACK = 118.5                                 # Rear brace wall at X in [115.5, 118.5]

# ---------------------------------------------------------------------------
# Level 3: exo_lidar_crown (114.0 x 120.0 mm flat insulating deck for RPLIDAR A1M8-R5 + STC-A0317-R01)
# ---------------------------------------------------------------------------
EXO_CROWN_X_MIN = -10.0
EXO_CROWN_X_MAX = 104.0                             # 114.0 mm length (<= 180 mm)
EXO_CROWN_HALF_Y = 60.0                             # 120.0 mm width (<= 180 mm)

LIDAR_CX = 58.0                                     # Scan turret center (teardrop X in [-3.6, +93.14])
LIDAR_RISER_H = 0.0                                 # Factory A1M8-R5 hex legs sit directly on flat crown Z = 133.5
LIDAR_RISER_HOLES = [
    (LIDAR_CX + 28.0, -28.0),                       # (86.0, +/-28.0) front leg pair (56.0 mm span)
    (LIDAR_CX + 28.0, 28.0),
    (LIDAR_CX - 42.0, -20.0),                       # (16.0, +/-20.0) rear leg pair (40.0 mm span)
    (LIDAR_CX - 42.0, 20.0),
]
LIDAR_MOTOR_CX = LIDAR_CX - 45.5                    # +12.5 mm -> motor disc bottom at Z = 137.9 mm (bushing 137.1)
LIDAR_CABLE_SLOT = (6.0, 0.0, 12.0, 18.0, 3.0)      # Rear Micro-USB slot (X in [0..12], behind Jetson X = 18!)
LIDAR_7PIN_SLOT = (51.5, 26.5, 28.0, 12.0, 2.5)     # Clears downward 7-pin 5267-7A header (clears Jetson heatsink Y <= 20)

# Slamtec STC-A0317-R01 (CP2102 RPLIDAR A1M8 USB-UART Adapter): 36.5 x 20.0 mm caliper-verified PCB
STC_ADAPTER_CX = 13.0                               # X in [-5.25, +31.25 mm] (+X 7-pin JST -> RPLIDAR, -X Micro-USB -> Jetson J10)
STC_ADAPTER_CY = 39.2                               # Y in [+29.2, +49.2 mm] (outboard of smooth A1M8-R5 bottom PCB)
STC_ADAPTER_LEN_X = 36.5                            # Derived from 20.0 mm width * 1.816 manual photo aspect
STC_ADAPTER_WID_Y = 20.0                            # Caliper-measured full PCB width
STC_ADAPTER_PCB_T = 1.6
STC_ADAPTER_STANDOFF_H = 1.5                        # 1.5 mm standoff rails -> Z_pcb = 135.0 mm
STC_TRAY_INNER_X = 38.0                             # 0.75 mm clearance per end (X in [-6.0, +32.0])
STC_TRAY_INNER_Y = 21.2                             # 0.60 mm clearance per side (Y in [+28.6, +49.8])
STC_TRAY_WALL_T = 1.8                               # Outer walls X in [-7.8, +33.8], Y in [+26.8, +51.6]
STC_TRAY_WALL_H = 5.0                               # Vertical L-corner retention walls (Z_local = 3.0..8.0 -> 138.5 < 139.0)
STC_ZIP_SLOTS = [(13.0, 27.5), (13.0, 50.9)]        # 4.5 x 2.2 mm zip-tie slots centered in 8.0 mm mid-wall gap
EXO_CROWN_LOUVER_CX = 60.5                          # X in [40.0, 81.0] directly above Jetson heatsink [38..96]
EXO_CROWN_LOUVER_LEN_X = 41.0                       # 6.2 mm ahead of STC outer wall (+33.8)
