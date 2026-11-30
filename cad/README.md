# CAD — `build123d` + `build123d-mcp` Hardware Design (v2 Low-Profile Sculpted Exo-Cage)

Parametric CAD source for the AMR v2 chassis built in **`build123d` (`v0.13.0`, OpenCASCADE B-Rep kernel)** and verified with **`build123d-mcp`** inside a `linux/arm64` Docker container ([`docker/Dockerfile`](docker/Dockerfile)). Exported `.step` and `.stl` models are served live by the local `Online3DViewer` instance at <https://cad.001060.xyz/>.

> **Why `build123d-mcp` over `agentcad` on `oracle` (`linux/arm64`):**
> `agentcad` `0.8.2` hard-pins `cadquery-ocp <7.9,>=7.8`, which has no `linux-aarch64` wheels on PyPI, whereas `build123d-mcp` (`0.3.91`) runs natively on `cadquery-ocp-novtk 8.x` + `build123d 0.13` + `vtk 9.x` + `resvg-py` with native `manylinux_2_28_aarch64` wheels.

---

## Coordinate Convention & v2 Mechanical Architecture

- **Axes (ROS REP-103 / `urdf/amr_base.urdf.xacro`)**: `+X` forward (`rear axle = 0.0 mm`, `front Ackermann kingpin axle = +137.0 mm`), `+Y` left, `+Z` up (`Z = 0` ground in assemblies; `Z = 0` build-plate bottom in standalone STEP/STL exports).
- **Overall Stance (`-15.5 mm` Lower Profile vs. v1)**:
  - Drops overall turret top from `204.0 mm` down to **`188.5 mm`** (`RPLIDAR A1M8-R5` 360° scan plane at **`Z = 182.5 mm`**), replacing the 4-tier standoff stack and stock acrylic `NO. 2` plate with an interlocking **3-level sculpted PETG open exo-cage** bolted directly onto the stock `NO. 1` holes (**zero drilling of steel**).
- **Level 0 — Calibrated Stock `NO. 1` Metal Base (`Z = 19.0–21.0 mm`)**:
  - Accurate **`2.0 mm` flat stamped metal plate with holes only** (`178.0 × 110.0 × 2.0 mm`, front `NO. 2` datum `X_NO2_FRONT = 124.5 mm`), dual `RS365` motors (`NO. 5`) with upward `PA2.0-6P` plugs on `NO. 6` brackets (`3.0 mm` flange height), `MG996R` steering servo (`NO. 11`) on `NO. 13` L-brackets with upward `NO. 12` horn (`X = 128.0 mm`, ahead of `exo_lower_tub` nose), **`NO. 14` sector arms on `NO. 22` brass standoffs**, `NO. 15` tie rod & drag link, `NO. 16` knuckles, `NO. 4` foam bumper, and flat `3S 18650` battery (`55.0 × 68.0 × 20.0 mm`, `X ∈ [27.1, 82.1 mm]`, internal BMS, `10 cm` leads exiting `-Y`).
  - Anchoring to `exo_lower_tub`: `4×` printable **`exo_rear_spacer_27mm`** (`27.0 mm`, `7.6 × 7.6 × 27.0 mm`) atop `3.0 mm` `NO. 6` motor bracket feet (`Z = 24 → 51 mm`) + **`6×` stock `30.0 mm` brass standoffs (`NO. 23`)** on bare `NO. 1` holes (`(59.44, ±39.35)`, `(95.5, ±29.0)`, `(120.5, ±29.0)`).
- **Level 1 — `exo_lower_tub` (`155.0 × 149.0 × 41.0 mm`, `82.7 g` PETG, `Z = 51.0–92.0 mm`)**:
  - Replaces stock acrylic `NO. 2` (`stock_acrylic_plate_no2.step` kept for `stock_kit_assembly` reference).
  - Flared mid-body wings (`±74.5 mm`, strictly between rear `65 mm` tires and full-lock `±25.2°` Ackermann front tires) mount **`2×` green `LM18200` motor drivers** (`59.0 × 34.5 mm`, calibrated from user PCB photos via `LMD18200T` pin span, with `45°` diagonal M3 corner slots covering `50–55 × 26–31 mm` multi-batch pitch on `3.5 mm` standoffs; caliper-measured **`30.4 mm` heatsink top `Z = 89.5 mm < 92.0 mm`**).
  - Also integrates the **`KCD11` `NO. 34` mini rocker switch (`13.75 × 9.0 mm` cutout)** on the right `-Y` wing (`(65.0, -66.5)`), **`DC5521` external charge-jack zip-tie slots (`(77.5, -66.5)` & `(88.5, -66.5)`)**, `Raspberry Pi Pico` (`4× M2` at `(-15.5, 0.0)`), dual `5V` buck converters (`X = 46.0`, `±11.0`), `MPU6050` (`(77.0, 0.0)`), central encoder plug & servo wire pass-through slots, and **`4×` `38.0 mm` integral `45°`-buttressed exo-pillars** at `(-2.0, ±48.0)` and `(101.5, ±47.5)`.
- **Level 2 — `exo_upper_deck` (`149.0 × 121.0 × 38.5 mm`, `67.2 g` PETG, `Z = 92.0–130.5 mm`)**:
  - Compact rover deck aligned rear-flush with `exo_lidar_crown` (`X_min = -10.0 mm`, leaving the `Raspberry Pi Pico` behind `-10 mm` exposed from above for `BOOTSEL`/Micro-USB access), carrying **`NVIDIA Jetson Nano 2GB` (`P3542`, `X ∈ [18.0, 98.0 mm]`, heatsink top `Z = 127.5 mm`)** over dual underside cooling vents, plus **`4×` `35.5 mm` roof exo-pillars** (`(4.0, ±55.5)` & `(95.0, ±55.5)`) outboard of `Y = ±50.0` so long side windows remain open for `J5` MIPI-CSI2 and `J6` 40-pin GPIO access.
  - **Direct Plug-In Wi-Fi (`TP-Link Archer T2U Plus AC600`, `57.8 × 18.0 × 173.4 mm`)**: Plugs directly into Jetson `J10` upper USB 2.0 (`Y = +8.0 mm`, `Z = 111.0 mm`, keeping `J9` USB 3.0 free for future `RealSense D435i`) with zero USB pigtail, and tilts its `5 dBi` whip `90°` vertically (`+Z`) at `X = -22.5 mm` (`7.50 mm` behind `exo_lidar_crown`, `5.0 mm` inside `-32.5 mm` rear tires, tip `Z = 278.4 mm`, `~6.4°` rear LiDAR shadow).
  - **Universal Forward Camera Nose (`Pi Cam V2` today → `RealSense D435i` later)**: Shared `CAM_BAY_REAR_M3` (`(112.5, ±22.5)`), `CAM_BAY_FRONT_M3` (`(131.0, ±18.0)`), `1/4"-20` tripod hole (`(131.0, 0.0)`), and `CAM_FFC_SLOT` (`(104.5, 0.0)`) accept [`stl/camera_v2_mount.stl`](stl/camera_v2_mount.stl) (`57.64 mm` below scan plane) or [`stl/realsense_d435i_mount.stl`](stl/realsense_d435i_mount.stl) (`62.50 mm` below scan plane, use `M3 × 5 mm` rear screws) without reprinting `exo_upper_deck`.
- **Level 3 — `exo_lidar_crown` (`114.0 × 120.0 × 8.0 mm`, `49.2 g` PETG, `Z = 130.5–133.5 mm` flat floor)**:
  - Cyber-orange solid insulating top deck with outer Jetson heatsink exhaust louvers (`X ∈ [40.0, 81.0 mm]`, `±45.0 mm`), compact rear cable slot (`(6.0, 0.0)`, `12 × 18 mm` behind Jetson `X = 18.0 mm`), downward **`7-pin` pass-through slot (`(51.5, 26.5)`, `28.0 × 12.0 mm`)** clear of the Jetson heatsink (`Y ≤ +20.0 mm`), and **`4× M2.5` mounting holes** (`(86.0, ±28.0)` & `(16.0, ±20.0)`).
  - The open-frame **`RPLIDAR A1M8-R5`** (`96.74 × 70.28 × 55.0 mm` teardrop: `Ø70 mm` dual-window turret, exposed drive pulley & O-ring belt, smooth teardrop platform, brushed silver motor + black `RoboPeak` motor disc PCB, full-width black bottom PCB with downward `5267-7A` `7-pin` header) stands directly on its **`4×` factory `25.0 mm` black hex M2.5 standoffs** on the flat `Z = 133.5 mm` deck.
  - **Integrated `Slamtec STC-A0317-R01` USB Adapter Cradle (`(13.0, +39.2)`)**: Positioned 100% outboard of the smooth `A1M8-R5` bottom PCB and `3.70 mm` behind `LIDAR_7PIN_SLOT`, with `4× 1.5 mm` standoff rails (`Z_pcb = 135.0 mm`, `41.70 mm` below scan plane), `4×` support-free corner L-walls (`5.0 mm` tall), and twin zip-tie slots (`(13.0, 27.5)` / `(13.0, 50.9)`) cradling the caliper-measured **`36.5 × 20.0 × 1.6 mm`** `CP2102` board (`38.0 × 21.2 mm` inner pocket, `+X` `7-pin 1.25 mm` facing the RPLIDAR `5267-7A` cable, `-X` `Micro-USB` dropping through `(6.0, 0.0)` to Jetson `J10` lower USB 2.0).

---

## Automated B-Rep & Bambu Lab A1 mini Printability Audit

Verified inside `build123d-mcp` (`validate` + `analyze_printability`, `build_volume="180 180 180"`, `support_angle=45`, `0.4 mm` nozzle) and [`src/build_all.py`](src/build_all.py):
- **Zero 3D B-Rep Interference (`0.0 mm³`)**: All pairwise checks pass across BOTH camera modes (`pi_cam_v2`, `realsense_d435i`) and `steer_deg ∈ {0.0, +25.2°, -25.2°}`, with all 26 structural wall margins `>= 2.20 mm`.
- **`Validity gate: PASS`** (`watertight_manifold: true`, `brep_valid: true`) on all 6 printable PETG parts:
  - `exo_lower_tub.step` (`155.0 × 149.0 × 41.0 mm`): **`0 findings`** — support-free flat print
  - `exo_upper_deck.step` (`149.0 × 121.0 × 38.5 mm`): **`0 findings`** — support-free flat print
  - `exo_lidar_crown.step` (`114.0 × 120.0 × 8.0 mm`): **`0 findings`** — support-free flat print
  - `camera_v2_mount.step` (`27.5 × 56.0 × 31.5 mm`): `1 info` (`3.0 mm` bridge — no support needed)
  - `realsense_d435i_mount.step` (`10.5 × 57.0 × 19.5 mm`): `2 info` (`2.0 mm` bridge — no support needed)
  - `exo_rear_spacer_27mm.step` (`7.6 × 7.6 × 27.0 mm`): `1 warning` (enable slicer outer brim for small `37 mm²` bed contact)

---

## Pre-Print Caliper Verification Checklist
1. **`NO. 1` mid-chassis `78.7 mm` holes**: Modeled as `X = 59.44 mm`; `exo_lower_tub` includes `6.5 × 3.3 mm` X-slots centered at `60.8 mm` covering both `87 mm` and `100 mm` chassis plate batch variations.
2. **`LM18200` green driver PCB (`59.0 × 34.5 mm`)**: `45°` diagonal corner slots (`52.5 × 28.5 mm` center) accept `50–55 × 26–31 mm` hole pitches on `3.5 mm` M3 standoffs; `38.0 mm` pillars give **`2.50 mm`** air clearance above caliper-measured **`30.4 mm`** heatsinks (`89.5 < 92.0 mm`).
3. **Flush M3 fasteners under `LM18200` (`(35.0, ±44.0)`, `(59.44, ±39.35)`)**: Use low-profile button-head or pan-head M3 screws (`<= 2.0 mm` head height) so PCB bottoms clear screws by `>= 1.5 mm`.
4. **`NO. 34` `KCD11` switch (`13.75 × 9.0 mm`, no built-in fuse) & `3S` `55 × 68 × 20 mm` Battery**: Orient battery `10 cm` leads exiting `-Y` at front-right (`X ≈ 65–82 mm`); park female `DC5521` charging jack in the `-Y` wing zip-tie slots (`(77.5, -66.5)` / `(88.5, -66.5)`) for external charging, swap the male `DC5521` discharge plug to **`XT30`**, rely on the pack's **internal BMS** for over-current protection (confirm its amp limit vs. `LM18200` start peaks, or add an external `10 A` inline fuse), and check `KCD11` DC contact rating.
5. **Intel RealSense `D435i` (future upgrade)**: Rear `M3` inserts have shallow `~2.5–3.2 mm` depth — use **`M3 × 5 mm`** screws through the `3.0 mm` brace wall (`2.0 mm` thread engagement).
6. **Slamtec `STC-A0317-R01` USB adapter cradle**: Inner pocket is `38.0 × 21.2 mm` (`36.5 × 20.0 mm` caliper-verified PCB) at `(13.0, +39.2)`; secure with a small nylon zip-tie through the `(13.0, 27.5)` / `(13.0, 50.9)` slots, route the `5264-7` 7-pin cable up through `LIDAR_7PIN_SLOT` (`(51.5, 26.5)`) to the underside `RPLIDAR` header, and use a short Micro-USB cable down through `(6.0, 0.0)` to Jetson `J10` lower USB 2.0 (right below the `Archer T2U Plus`).

---

## Directory Layout
- [`docker/Dockerfile`](docker/Dockerfile) — `linux/arm64` image (`amr-build123d-mcp:latest`) with `build123d 0.13`, `build123d-mcp`, `vtk`, `resvg-py`, and `Xvfb`.
- [`src/params.py`](src/params.py) — Single source of truth for dimensions, calibrated kit holes, and exo-cage Z stack.
- [`src/stock_chassis.py`](src/stock_chassis.py) — Calibrated stock `2.0 mm` metal base (`NO. 1`), acrylic `NO. 2` reference, spoked `65 mm` wheels, `NO. 14`/`NO. 15`/`NO. 16` Ackermann steering, `MG996R`, and `RS365` motors.
- [`src/electronics.py`](src/electronics.py) — Calibrated `59 × 34.5 mm` 7-fin `LM18200`, `Pico`, `MPU6050`, `Bucks`, `Jetson Nano 2GB`, `RPLIDAR A1M8`, `RPi Camera V2`, `Intel RealSense D435i`, and `TP-Link Archer T2U Plus`.
- [`src/exo_chassis.py`](src/exo_chassis.py) — Sculpted PETG `exo_lower_tub`, `exo_upper_deck`, `exo_lidar_crown`, `exo_rear_spacer_27mm`, and full v2 assemblies.
- [`src/camera_mounts.py`](src/camera_mounts.py) — Support-free PETG camera brackets (`camera_v2_mount`, `realsense_d435i_mount`).
- [`src/build_all.py`](src/build_all.py) — Automated B-Rep validation, interference & margin checks, STEP/STL export, and VTK rendering.
- `step/` — Exact B-Rep `.step` models (`exo_lower_tub.step`, `exo_upper_deck.step`, `exo_lidar_crown.step`, `exo_rear_spacer_27mm.step`, `camera_v2_mount.step`, `realsense_d435i_mount.step`, `stock_metal_base_no1.step`, `stock_acrylic_plate_no2.step`, `stock_kit_assembly.step`, `full_amr_assembly.step`, `full_amr_realsense_assembly.step`).
- `stl/` — Binary `.stl` meshes ready for Bambu Studio (`exo_lower_tub.stl`, `exo_upper_deck.stl`, `exo_lidar_crown.stl`, `exo_rear_spacer_27mm.stl`, `camera_v2_mount.stl`, `realsense_d435i_mount.stl`, `stock_metal_base_no1.stl`).
- `renders/` — Headless VTK previews ([`full_amr_iso.png`](renders/full_amr_iso.png), [`full_amr_rear_iso.png`](renders/full_amr_rear_iso.png), [`full_amr_realsense_iso.png`](renders/full_amr_realsense_iso.png), [`full_amr_side.png`](renders/full_amr_side.png), [`full_amr_top.png`](renders/full_amr_top.png), [`exo_lower_tub_layout.png`](renders/exo_lower_tub_layout.png), [`stock_kit_iso.png`](renders/stock_kit_iso.png), [`printable_parts_sheet.png`](renders/printable_parts_sheet.png)).

---

## Build, Verify & Export (Container-First)

```bash
docker run --rm -u 1001:1001 -e HOME=/tmp \
  -v /home/ubuntu/ws:/home/ubuntu/ws \
  -w /home/ubuntu/ws/amr \
  --entrypoint python3 \
  amr-build123d-mcp:latest \
  -u cad/src/build_all.py
```
