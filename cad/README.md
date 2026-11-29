# CAD — `build123d` + `build123d-mcp` Hardware Design (`NO. 1`–`NO. 34` Stock Base & Upper Stack)

Parametric CAD source for the AMR chassis built in **`build123d` (`v0.13.0`, OpenCASCADE B-Rep kernel)** and packaged with **`build123d-mcp`** inside a `linux/arm64` Docker container (`cad/docker/Dockerfile`).

> **Why `build123d-mcp` over `agentcad` on `oracle` (`linux/arm64`):**
> `agentcad` `0.8.2` hard-pins `cadquery-ocp <7.9,>=7.8`, which has no `linux-aarch64` wheels on PyPI, whereas `build123d-mcp` (`0.3.91`) runs natively on `cadquery-ocp-novtk 8.x` + `build123d 0.13` + `vtk 9.x` + `resvg-py` with native `manylinux_2_28_aarch64` wheels.

---

## Coordinate Convention & Physical Baseline
- **Axes (ROS REP-103 / `urdf/amr_base.urdf.xacro`)**: `+X` forward (`rear axle = 0.0 mm`, `front Ackermann axle = +137.0 mm`), `+Y` left, `+Z` up (`Z = 0` ground in assemblies; `Z = 0` plate bottom in standalone STEP/STL exports).
- **Stock `NO. 1` Metal Base**: Modeled accurately as the stock **`2.0 mm` flat stamped metal plate with holes only** (`Z_ground = 19.0–21.0 mm`, **no** 3D-printed steps, perimeter ribs, or integrated servo cradle).
- **Steering & Drivetrain**: Dual inward-facing `RS365` motors (`NO. 5`) with `PA2.0-6P` Dupont plugs clocked upward (`+Z`), plus `MG996R` steering servo (`NO. 11`) mounted horizontally on `2×` L-brackets (`NO. 13`) bolted to `NO. 1` with plastic horn (`NO. 12`) pointing **upward (`+Z`)**.
- **Zero-Drilling Steel Attachment**: Custom printable `Deck 1` bolts directly onto stock `NO. 1` holes (`(-13, ±44)`, `(+35, ±44)`, `(+73.9, ±39.35)`, `(+110, ±29)`) via **`45.0 mm` M3 standoffs** (`Z_ground = 21 -> 66 mm`), clearing both the `49.0 mm` upward servo horn tip and `61.05 mm` upward `PA2.0-6P` encoder connectors.
- **Coaxial `4×` Upper Stack Standoffs**: `OUTER_STANDOFF_HOLES` at `X ∈ {-13.0, +103.0}`, `Y = ±44.0 mm` (`Deck 1 -> Deck 2 -> Deck 3`, `40.0 mm` M3 standoffs), placing the rear pair **coaxial** with stock `NO. 1` rear bulkhead holes (`6.4 mm` Y-wall on `140 × 104 mm` PETG plates).
- **Included `NO. 34` Rocker Power Switch & Deck 1 PCB Layout**:
  - `NO. 34` snap-in cutout (`19.2 × 13.0 mm`) sits on Deck 1's rear-right `-Y` perimeter (`center = (54.5, -42.0)`), `≥ 6.8 mm` clear of standoffs and `3.5 mm` from the outer edge.
  - Dedicated Deck 1 mounting interfaces: **Raspberry Pi Pico** (`(-12.0, 0.0)`, `4× M2` `47.0 × 11.4 mm` pitch), **MPU6050 `GY-521`** (`(11.0, -32.5)`, `2× M3` `15.5 mm` pitch), **dual `GYJ-0101` `LMD18200`** (`(46.0, +24.5)` & `(46.0, -18.5)`, `6.0 mm` X-adjustment `M2.5` slots), and **dual `5V` buck converters** (`X = 94.0`, `M3`/zip-tie slots).
- **Modular Forward Camera Bay on Deck 2 (Pi Cam V2 Today -> RealSense D435i Later)**:
  - Deck 2 (`162.0 × 104.0 × 3.0 mm`, `X ∈ [-27.0, +135.0]`) adds a universal forward camera bay ahead of `(+103, ±44)` (`CAM_BAY_REAR_M3` at `(103.0, ±22.5)`, `CAM_BAY_FRONT_M3` at `(122.5, ±18.0)`, centered `1/4"-20` tripod hole at `(122.5, 0.0)`, and `CAM_FFC_SLOT` at `(91.0, 0.0)`).
  - **Current (`Pi Camera V2`)**: Printable [`stl/camera_v2_mount.stl`](stl/camera_v2_mount.stl) L-bracket (`45°` support-free CSI ribbon arch + teardrop lens/M2 bores + `3.0 mm` M2 nylon standoffs clearing the rear CSI connector).
  - **Future (`Intel RealSense D435i`)**: Unbolt the V2 L-bracket, secure D435i (`90 × 25 × 25 mm`, `+Y` USB-C plug clear of `(+103, +44)` standoff) via bottom `1/4"-20` screw + printable [`stl/realsense_d435i_mount.stl`](stl/realsense_d435i_mount.stl) rear anti-rotation brace (**use `M3 × 5 mm` screws — max `3.0 mm` D435i rear thread insertion**), with **zero Deck 2 reprinting required**.
- **Deck 2 Side Wi-Fi Cradle (`TP-Link Archer T2U Plus AC600`)**:
  - Printable [`stl/wifi_t2u_mount.stl`](stl/wifi_t2u_mount.stl) (`46.7 × 33.4 × 15.5 mm`) bolts onto Deck 2's `-Y` flank (`[(91.0, -46.5), (117.0, -46.5)]`) with a clearance notch around `(+103, -44)` standoff, holding the USB dongle facing `-X` (short USB 2.0 pigtail to `J10`).
  - Folding the `155 mm` `5 dBi` paddle `180°` rearward (`-X`, `Z = 129–134 mm`) keeps it **`58.0 mm` below the `Z = 194 mm` LiDAR scan plane**, clear of both cameras and within the chassis footprint.
- **Bambu Lab A1 mini Fit (`180 × 180 mm`)**: Verified printable via `build123d` MCP `analyze_printability` (`support_angle=45`, `0.4 mm` nozzle) for `deck1_plate` (`144 × 104 × 3 mm`), `deck2_plate` (`162 × 104 × 3 mm`), `deck3_plate` (`140 × 104 × 3 mm`), `camera_v2_mount` (`32.5 × 56 × 34 mm`), `realsense_d435i_mount` (`12 × 57 × 19.5 mm`), and `wifi_t2u_mount` (`46.7 × 33.4 × 15.5 mm`).

---

## Pre-Print Caliper Verification Checklist
Before slicing/printing Decks 1–3 or mounts on real kit hardware, measure with calipers and adjust [`cad/src/params.py`](src/params.py) if needed:
1. **`NO. 1` mid-chassis outboard holes (`78.7 mm` span)**: Confirm exact `X` coordinate (modeled as `X = 73.9 mm`).
2. **`NO. 6` rear motor bracket flange thickness**: If mounting `(-13, ±44)` and `(+35, ±44)` standoffs atop `NO. 6` mounting ears rather than washers, reduce those 4 standoff lengths by the measured flange thickness (e.g., `~42 mm` vs `45 mm` so `Deck 1` stays flat at `Z = 66 mm`).
3. **`NO. 13` servo L-bracket base holes on `NO. 1` + upward horn swing**: Confirm L-bracket base slot positions (`NO1_SERVO_L_HOLES`) and verify horn (`NO. 12`) tip clearance across full servo travel below `Deck 1` (`Z = 66 mm`).
4. **`NO. 34` rocker switch body dimensions**: Modeled as `19.2 × 13.0 mm` panel cutout; verify caliper width/length and terminal height (also verify switch DC rating vs 3S load and wire inline with a separate `10 A` fuse).
5. **`GYJ-0101` (`LMD18200`) & `GY-521` (`MPU6050`) board hole pitches**: Verify actual supplier PCB hole spacing (`GYJ-0101` X slots accommodate `36 ± 1.65 mm`; `GY-521` modeled at `15.5 mm` M3 pitch).
6. **Jetson Nano 2GB (`P3542`) carrier board holes**: `4×` `2.8 mm` Y-slots (`X = 7.0, 65.0`) provide `±3.5 mm` Y travel; confirm exact board hole pitch.
7. **Intel RealSense D435i fasteners (future upgrade)**: Rear `M3` threaded inserts have `~2.5–3.2 mm` max depth — use **`M3 × 5 mm`** screws (with `3.0 mm` brace wall = `2.0 mm` thread engagement) so screws do not bottom out on the housing.
8. **TP-Link Archer T2U Plus AC600 cradle pocket**: Cradle channel width is modeled at `18.4 mm` for the `18.0 mm` dongle body (`0.4 mm` slip clearance) with `2×` zip-tie slots in the floor — verify dongle casing thickness (`12.0 mm`) and width (`18.0 mm`) with calipers.
9. **Stock brass standoffs (`NO. 22` / `NO. 23`)**: Reference `NO. 2` model uses `30.0 mm` (`Z_ground = 51–54 mm`) — measure kit standoffs if building with `NO. 2` first.

---

## Directory Layout
- [`docker/Dockerfile`](docker/Dockerfile) — `linux/arm64` image (`amr-build123d-mcp:latest`) with `build123d 0.13`, `build123d-mcp`, `vtk`, `resvg-py`, and `Xvfb`.
- [`src/params.py`](src/params.py) — Single source of truth for dimensions, hole patterns, and stack Z elevations.
- [`src/stock_chassis.py`](src/stock_chassis.py) — Stock `2.0 mm` flat metal base (`NO. 1`), reference acrylic `NO. 2`, and `NO. 3–NO. 34` mechanical envelopes.
- [`src/electronics.py`](src/electronics.py) — Detailed B-Rep reference models for `LMD18200`, `Pico`, `MPU6050`, `Bucks`, `Jetson Nano 2GB`, `RPLIDAR A1M8`, `RPi Camera V2`, `Intel RealSense D435i`, and `TP-Link Archer T2U Plus`.
- [`src/camera_mounts.py`](src/camera_mounts.py) — Support-free PETG camera brackets (`camera_v2_mount`, `realsense_d435i_mount`).
- [`src/wifi_mount.py`](src/wifi_mount.py) — Support-free PETG Deck 2 side cradle for `TP-Link Archer T2U Plus` (`wifi_t2u_mount`).
- [`src/upper_decks.py`](src/upper_decks.py) — Custom printable `Deck 1`, `Deck 2`, `Deck 3` B-Rep parts and dual-camera full AMR assemblies.
- [`src/build_all.py`](src/build_all.py) — Automated B-Rep validation (`is_valid`, bed fit, `±25.2°` steering & dual-camera `0.0 mm³` interference, wall margins), STEP/STL export, and PNG rendering.
- `step/` — Exact B-Rep `.step` parts (`stock_metal_base_no1.step`, `stock_acrylic_plate_no2.step`, `deck1_plate.step`, `deck2_plate.step`, `deck3_plate.step`, `camera_v2_mount.step`, `realsense_d435i_mount.step`, `wifi_t2u_mount.step`, `stock_kit_assembly.step`, `full_amr_assembly.step`, `full_amr_realsense_assembly.step`).
- `stl/` — Binary `.stl` meshes ready for Bambu Studio (`deck1_plate.stl`, `deck2_plate.stl`, `deck3_plate.stl`, `camera_v2_mount.stl`, `realsense_d435i_mount.stl`, `wifi_t2u_mount.stl`, `stock_metal_base_no1.stl`).
- `renders/` — Headless VTK previews ([`stock_kit_iso.png`](renders/stock_kit_iso.png), [`full_amr_iso.png`](renders/full_amr_iso.png), [`full_amr_realsense_iso.png`](renders/full_amr_realsense_iso.png), [`full_amr_side.png`](renders/full_amr_side.png), [`full_amr_top.png`](renders/full_amr_top.png), [`deck1_layout_top.png`](renders/deck1_layout_top.png), [`printable_decks_top.png`](renders/printable_decks_top.png)).

---

## Build, Verify & Export (Container-First)

Build the image once:
```bash
docker build -t amr-build123d-mcp:latest cad/docker
```

Run B-Rep verification, STEP/STL export, and PNG rendering (`build123d_mcp` auto-spawns headless `Xvfb` inside the container):
```bash
docker run --rm -u 1001:1001 -e HOME=/tmp \
  -v /home/ubuntu/ws:/home/ubuntu/ws \
  -w /home/ubuntu/ws/amr \
  --entrypoint python3 \
  amr-build123d-mcp:latest \
  -u cad/src/build_all.py
```

Antigravity global MCP configuration (`~/.gemini/config/mcp_config.json`):
```json
"build123d": {
  "command": "docker",
  "args": [
    "run", "-i", "--rm",
    "-u", "1001:1001", "-e", "HOME=/tmp",
    "-v", "/home/ubuntu/ws:/home/ubuntu/ws",
    "-w", "/home/ubuntu/ws/amr",
    "amr-build123d-mcp:latest"
  ],
  "disabled": false
}
```
