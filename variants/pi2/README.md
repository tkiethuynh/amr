# AMR v2 — Pi 2 variant

Parallel variant of the Ackermann AMR v2 exo-cage with a Raspberry Pi 2
Model B as the on-robot computer instead of the Jetson Nano 2GB.
The Jetson version in `cad/`, `docs/`, `urdf/` is NOT modified by
anything in this folder.

Full design spec: `~/workspace/amr-audit/AMR_PI2_VARIANT_SPEC.md`
(local copy) — read that first. This README is the short version.

## Architecture in one line

Pi 2 (sensor relay + Xenomai RT control) + Pico (motor/encoder/IMU)
+ PC over WiFi (slam_toolbox + Nav2). SLAM does NOT run on the Pi 2.

## What changes vs Jetson (only this)

- Compute board: Pi 2 85x56 mm, centre (52, 0), PCB bottom Z 106.0.
- Upper deck: same 149x121 mm deck, but the 4x Jetson M2.5 slots are
  4x dia-2.7 holes at (23/81, +/-24.5). Everything else identical.
- Power: Buck #1 5 V -> Pi 2 micro-USB (2 A max), USB-A to micro-USB cable.
- WiFi: nano dongle in an east USB port (PROVISIONAL model — T2U Plus
  NOT suitable). STC/LiDAR plugs straight into a USB port (no
  down-angle adapter needed on the Pi 2).
- RealSense (later): max 640x480@15 on USB 2.0. No 720p.
- ROS: Ubuntu 22.04 armhf + prebuilt ROS 2 armhf tarball on a NEW
  32 GB SD. No ROS 2 source build on the Pi 2.

## Files

- `params_pi2.py` — Pi 2 parameters only (board, holes, envelopes).
  Port envelopes are PROVISIONAL merged keepouts — caliper-check on
  the real board before tight routing.
- `pi2_compute.py` — Pi 2 reference model + WiFi dongle + power plug.
- `pi2_deck.py` — Pi 2 upper deck (copy of the Jetson deck, holes only).
- `build_pi2.py` — build + verify (validity, bbox, interference,
  analytic margins, base-deck volume cross-check, STEP/STL export).
- `step/`, `stl/` — build outputs. `build_pi2.log` — last full log.

## How to build

On oracle, inside Docker (same image as `cad/src/build_all.py`):

```
docker run --rm -u 1001:1001 -e HOME=/tmp \
  -v /home/ubuntu/ws:/home/ubuntu/ws -w /home/ubuntu/ws/amr \
  --entrypoint python3 amr-build123d-mcp:latest \
  -u variants/pi2/build_pi2.py
```

Exit 0 = all checks pass. Last result: 78/78 checks passed
(2026-12-05), deck 48.32 cm3 (~61.4 g PETG), zero interference.

## Status / blockers

- CAD verified. DO NOT PRINT, DO NOT COMMIT/PUSH — Liam decides.
- Blockers (hardware): Pi 2 Tailscale offline (LAN only); no ROS yet
  (new 32 GB SD needed); WiFi dongle model + micro-USB cable to confirm;
  port envelopes PROVISIONAL; RealSense limit to verify on hardware.
- Blind reviews: R1 (3 Major / 6 Minor, all fixed), R2 (polish pass)
  in `~/workspace/amr-audit/AMR_BLIND_REVIEW_PI2_R*.md`.
