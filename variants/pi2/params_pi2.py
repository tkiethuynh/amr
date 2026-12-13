"""Raspberry Pi 2 variant parameters for the AMR v2 exo-cage (units: mm).

Parallel variant — the Jetson Nano 2GB version in ``cad/src/params.py`` is
NOT modified. This module only ADDS Pi 2 parameters and reuses every shared
chassis parameter (deck outline, pillars, tub, crown, LiDAR, Pico, IMU,
drivers, battery, servo) from the base ``params`` module.

Verified ground truth (Liam's board, checked live 2026-12-05 01:54 ICT via
oracle SSH to LAN 192.168.9.135, hostname raspberryPi2):
  - ARMv7 32-bit armhf, 962 MB RAM, Raspbian 13 trixie, kernel 6.12.67
    DOVETAIL, Xenomai Cobalt v3.3.1 (/usr/xenomai, /dev/rtdm), no ROS.
  - Tailscale 100.94.61.39 offline (last seen 16d ago) — LAN only.
  - Board 85 x 56 mm, mounting holes 58 x 49 mm, M2.5, 5 V 2 A micro-USB,
    4x USB 2.0 sharing one hub with Ethernet, no onboard WiFi, 1x CSI.

PROVISIONAL (not measured on Liam's board — do not treat as settled):
  - All port-envelope positions/sizes below (USB/Ethernet/HDMI/micro-USB/
    GPIO/CSI/SoC/RAM). Board outline + hole pattern are the only verified
    dimensions; port envelopes are standard Pi 2 Model B layout, flagged
    PROVISIONAL until caliper-checked on the real board.
  - WiFi dongle model/size: no dongle is confirmed on hand. The envelope
    is a generic nano-dongle (19 x 12 x 7 mm). The Jetson T2U Plus is NOT
    suitable here (173 mm antenna, USB 2.0 port power, crown clash).
"""

from __future__ import annotations

# ---------------------------------------------------------------------------
# Raspberry Pi 2 Model B board (verified: 85 x 56 mm, holes 58 x 49 mm M2.5)
# ---------------------------------------------------------------------------
PI2_BOARD_L_X = 85.0
PI2_BOARD_W_Y = 56.0
PI2_PCB_T = 1.6
PI2_HOLE_PITCH_X = 58.0
PI2_HOLE_PITCH_Y = 49.0
PI2_HOLE_D = 2.7  # M2.5 clearance, same as base M25_HOLE_D

# Placement on the unchanged upper deck (deck X -10..139, Y +/-60.5, top Z 102.0).
# X-long, centre (52, 0): PCB X 9.5..94.5, Y -28..+28.
# Centre 52 (not 58) is forced by the deck's weight-relief slot at X 86..96:
#   centre 58 -> east holes X 87, inside the slot (86..96) -> NO hole land.
#   centre 52 -> east holes X 81, hole edge 82.35, 3.65 mm clear of slot X 86.
#   centre 52 -> west holes X 23, hole edge 21.65, 8.65 mm clear of the rear
#   cable-trunk slot (X 2..13).
# Cooling slots (X 40..76) also clear both hole Xs (23 / 81).
PI2_CENTER = (52.0, 0.0)
PI2_X_MIN = PI2_CENTER[0] - PI2_BOARD_L_X / 2.0   # 9.5
PI2_X_MAX = PI2_CENTER[0] + PI2_BOARD_L_X / 2.0   # 94.5
PI2_Y_MIN = PI2_CENTER[1] - PI2_BOARD_W_Y / 2.0   # -28.0
PI2_Y_MAX = PI2_CENTER[1] + PI2_BOARD_W_Y / 2.0   # +28.0
PI2_MOUNT_HOLES = [
    (PI2_CENTER[0] - PI2_HOLE_PITCH_X / 2.0, -PI2_HOLE_PITCH_Y / 2.0),  # (23, -24.5)
    (PI2_CENTER[0] - PI2_HOLE_PITCH_X / 2.0, +PI2_HOLE_PITCH_Y / 2.0),  # (23, +24.5)
    (PI2_CENTER[0] + PI2_HOLE_PITCH_X / 2.0, -PI2_HOLE_PITCH_Y / 2.0),  # (81, -24.5)
    (PI2_CENTER[0] + PI2_HOLE_PITCH_X / 2.0, +PI2_HOLE_PITCH_Y / 2.0),  # (81, +24.5)
]

# Fasteners — SAME buy spec as the Jetson (M2.5x4 MF brass, already on the
# to-buy list for the Jetson version): no new fastener type for the variant.
PI2_STANDOFF_H = 4.0   # deck top 102.0 -> PCB bottom 106.0 (same as Jetson)
PI2_NUT_AF = 5.0
PI2_NUT_T = 2.0        # under-deck nuts Z 97..99, same as Jetson
PI2_STUD_L = 5.0       # studs Z 97..102, same as Jetson
PI2_PCB_Z_BOT = 106.0
PI2_PCB_Z_TOP = PI2_PCB_Z_BOT + PI2_PCB_T  # 107.6

# Tallest component (PROVISIONAL): USB stack top Z = 106.0 + 1.6 + 15.5 = 123.1.
# Crown floor is at 137.5 -> 14.4 mm clear (Jetson heatsink: 3.0 mm).
PI2_USB_STACK_H = 15.5  # PROVISIONAL
PI2_TALLEST_Z = PI2_PCB_Z_BOT + PI2_PCB_T + PI2_USB_STACK_H  # 123.1

# Port/chip envelopes (ALL PROVISIONAL — standard Pi 2 Model B layout,
# unverified on Liam's board). Coordinates are absolute (deck frame),
# X = board length, Y = board width, Z = world (deck top 102.0). Each
# tuple is (x0, x1, y0, y1, z0, z1).
#
# Blind review R1: per-connector envelopes were replaced by merged
# keepout envelopes. The exact X split between GPIO / CSI / DSI on the
# north edge and between the two USB dual-stacks on the east edge is
# NOT verified — guessing it produced a physically impossible GPIO/CSI
# overlap. The merged envelopes are conservative (tallest component
# governs Z) and cannot overlap each other.
# East (+X) edge keepout: both USB dual-stacks + Ethernet jack.
# Y stops at +23.0 so this keepout meets (but does not overlap in volume)
# the north-edge keepout at Y = 23.0; the NE corner square belongs to
# the north-edge keepout. Overlapping keepouts would re-introduce the
# R1 M1 error class, so the boundary is explicit.
PI2_EAST_EDGE_ENV = (73.5, 94.5, -20.0, 23.0, 107.6, 123.1)  # PROVISIONAL
# West (-X) edge: micro-USB power south, HDMI north, 3.5 mm jack centre.
PI2_MICROUSB_ENV = (9.5, 16.0, -22.0, -14.0, 107.6, 110.6)  # PROVISIONAL
PI2_HDMI_ENV = (9.5, 24.0, 14.0, 24.0, 107.6, 110.0)        # PROVISIONAL
PI2_AUDIO_ENV = (9.5, 21.0, -8.0, 2.0, 107.6, 111.0)         # PROVISIONAL
# North (+Y) edge keepout: 40-pin GPIO header + 15-pin CSI + 15-pin DSI.
PI2_NORTH_EDGE_ENV = (26.5, 87.0, 23.0, 28.0, 107.6, 116.1)  # PROVISIONAL
# Chips (PROVISIONAL): BCM2836 SoC on TOP; 1 GB LPDDR2 on the BOTTOM
# (Pi 2 v1.1: RAM is soldered onto the bottom of the board, not PoP on
# the SoC — blind review R1). RAM lives in the 4 mm standoff gap
# (deck top 102.0 to PCB bottom 106.0): ~1.2 mm thick, ~2.8 mm clear.
PI2_SOC_ENV = (45.0, 59.0, -7.0, 7.0, 107.6, 108.6)    # PROVISIONAL
PI2_RAM_ENV = (45.0, 57.0, -7.0, 7.0, 104.8, 106.0)    # PROVISIONAL, UNDERSIDE
# Underside keepout (no envelope modelled for the microSD slot — its
# position is unmeasured): nothing on the deck may protrude above
# Z 102.0 under the PCB except the 4x M2.5 standoffs. SD swap requires
# removing the 4x M2.5 top screws and lifting the board (same as Jetson).

# WiFi nano-dongle (PROVISIONAL — model NOT confirmed on hand; generic
# 19 x 12 x 7 mm nano-dongle in the upper east USB port). X 94.5..113.5,
# Y +8..+20, Z 107..114. Clears the camera-mount base (top Z 105.0) by
# 2.0 mm in Z and its wall (X >= 132.5) by 19.0 mm in X.
PI2_WIFI_ENV = (94.5, 113.5, 8.0, 20.0, 107.0, 114.0)  # PROVISIONAL

# Micro-USB power plug envelope (PROVISIONAL): plug inserts from the west
# (-X) face of the Pi 2 micro-USB port; cable drops to Buck #1 via the deck
# rear cable-trunk slot (X 2..13, Y -25.5..+8.5).
PI2_POWER_PLUG_ENV = (2.0, 9.5, -21.0, -15.0, 106.5, 109.0)  # PROVISIONAL

# RealSense D435i limit on Pi 2 (USB 2.0 only — documented, not modelled
# at 720p): max 640x480 depth @ 15 fps + 640x480 RGB @ 15 fps; 1280x720
# profiles are rejected on USB 2.0. The Jetson variant's D435i mount is
# reused unchanged; only the stream profile is limited.
PI2_REALSENSE_MAX_DEPTH = "640x480@15"
PI2_REALSENSE_MAX_RGB = "640x480@15"
