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
  - Accurate **`2.0 mm` flat stamped metal plate with holes only** (`178.0 × 110.0 × 2.0 mm`, front `NO. 2` datum `X_NO2_FRONT = 124.5 mm`; tub rear overhangs it by 12.5 mm as a cantilever and the wings by 19.5 mm/side with no under-wing rib — see finding 27 in `cad/src/build_all.py`, check for floor flex on assembly), dual `RS365` motors (`NO. 5`) with upward `PA2.0-6P` plugs on `NO. 6` brackets (`3.0 mm` flange height), `MG996R` steering servo (`NO. 11`) on `NO. 13` L-brackets with upward `NO. 12` horn (`X = 128.0 mm`, ahead of `exo_lower_tub` nose), **`NO. 14` sector arms on `NO. 22` brass standoffs**, `NO. 15` tie rod & drag link, `NO. 16` knuckles, `NO. 4` foam bumper, and flat `3S 18650` battery (`55.0 × 68.0 × 20.0 mm`, `X ∈ [27.1, 82.1 mm]`, internal BMS, `10 cm` leads exiting `-Y`).
  - Anchoring to `exo_lower_tub`: `4×` printable **`exo_rear_spacer_27mm`** (`27.0 mm`, dia `6.0 × 27.0 mm`, flush on the 54.0 mm NO. 6 bracket foot — was dia 7.6 mm, overhung the foot by 0.8 mm/side) atop `3.0 mm` `NO. 6` motor bracket feet (`Z = 24 → 51 mm`) + **`6×` stock `30.0 mm` brass standoffs (`NO. 23`)** on bare `NO. 1` holes (`(59.44, ±39.35)`, `(95.5, ±29.0)`, `(120.5, ±29.0)`), clamped by `10×` M3 button-head screws (ISO 7380) + washers — `4×` M3 × 40 through-bolts + M3 nuts under `NO. 1` at the rear bulkhead points (M3 × 40 is the standard stocked length; there is no M3 × 38; tip Z = 14.5 mm is the lowest point), `6×` M3 × 8 into the `NO. 23` tops, each standoff locked to `NO. 1` by its own male M3 stud + M3 nut under `NO. 1`; head top `Z = 56.15`, 1.35 mm below the `LM18200` PCB bottoms (drive all 10 before fitting the drivers).
- **Level 1 — `exo_lower_tub` (`155.0 × 149.0 × 41.0 mm`, `85.0 g` PETG, `Z = 51.0–92.0 mm`)**:
  - Replaces stock acrylic `NO. 2` (`stock_acrylic_plate_no2.step` kept for `stock_kit_assembly` reference).
  - Flared mid-body wings (`±74.5 mm`, strictly between rear `65 mm` tires and full-lock `±25.2°` Ackermann front tires) mount **`2×` black `QSK3786` `LMD18200T` motor drivers** (`59.0 × 34.5 mm`, calibrated from user PCB photos via `LMD18200T` pin span, with `45°` diagonal M3 corner slots covering `50–55 × 26–31 mm` multi-batch pitch on `3.5 mm` standoffs; caliper-measured **`30.4 mm` heatsink top `Z = 89.5 mm < 92.0 mm`**).
  - Also integrates the **`KCD11` `NO. 34` mini rocker switch (`13.75 × 9.0 mm` cutout)** on the right `-Y` wing (`(65.0, -66.5)`), **`DC5521` external charge-jack zip-tie slots (`(77.5, -66.5)` & `(88.5, -66.5)`)**, `Raspberry Pi Pico` (`4× M2` at `(-15.5, 0.0)`), dual `5V` buck converters (`XL4015` at `(44.0, 10.5)`, `LM2596` at `(39.0, -12.0)` — each held by a 2 mm VHB foam pad + 1 zip-tie through its two 6.0 × 3.2 mm floor slots, which are tie slots, NOT mounting-hole positions; the tie slots sit 8.0 mm off each buck centreline toward the inter-buck gap so the tie runs beside the centre inductor, not over it), `MPU6050` (`(80.0, 0.0)`), central encoder plug & servo wire pass-through slots, and **`4×` `38.0 mm` integral `45°`-buttressed exo-pillars** at `(-2.0, ±48.0)` and `(101.5, ±45.7)`.
- **Level 2 — `exo_upper_deck` (`149.0 × 121.0 × 38.5 mm`, `67.0 g` PETG, `Z = 92.0–130.5 mm`)**:
  - Compact rover deck aligned rear-flush with `exo_lidar_crown` (`X_min = -10.0 mm`, leaving the `Raspberry Pi Pico` behind `-10 mm` exposed from above for `BOOTSEL`/Micro-USB access), carrying **`NVIDIA Jetson Nano 2GB` (`P3542`, `X ∈ [18.0, 98.0 mm]`, heatsink top `Z = 127.5 mm`, `3.0 mm` clear of the crown at `130.5 mm`)** over dual underside cooling vents, plus **`4×` `35.5 mm` roof exo-pillars** (`(4.0, ±55.5)` & `(95.0, ±55.5)`) outboard of `Y = ±50.0` so long side windows remain open for `J5` MIPI-CSI2 and `J6` 40-pin GPIO access.
  - **Direct Plug-In Wi-Fi (`TP-Link Archer T2U Plus AC600`, `57.8 × 18.0 × 173.4 mm`)**: Plugs directly into Jetson `J10` upper USB 2.0 (`Y = +8.0 mm`, `Z = 111.0 mm`, `J9` USB 3.0 is occupied by the Pico — a future `RealSense D435i` on `J9` needs the Pico moved to `J6` UART) with zero USB pigtail, and tilts its `5 dBi` whip `90°` vertically (`+Z`) at `X = -22.5 mm` (hinge `12.5 mm` behind `exo_lidar_crown` `X_min = -10.0 mm`, `10.0 mm` inside `-32.5 mm` rear tires; dongle body rear at `-17.0 mm` is `7.0 mm` behind the crown; tip `Z = 278.4 mm`, `~6.4°` rear LiDAR shadow: `ant_dist = hypot(58.0 - (-22.5), 0 - 8.0) = 80.9 mm`, `2·asin(4.5/80.9) ≈ 6.4°`).
  - **Universal Forward Camera Nose (`Pi Cam V2` today → `RealSense D435i` later)**: Shared `CAM_BAY_REAR_M3` (`(112.5, ±22.5)`), `CAM_BAY_FRONT_M3` (`(131.0, ±18.0)`), `1/4"-20` tripod hole (`(131.0, 0.0)`), and `CAM_FFC_SLOT` (`(104.5, 0.0)`, spare pass-through — the Pi Cam FFC runs over the deck and under the Jetson carrier to `J5`, see `docs/WIRING.md` §3) accept [`stl/camera_v2_mount.stl`](stl/camera_v2_mount.stl) (`57.64 mm` below scan plane) or [`stl/realsense_d435i_mount.stl`](stl/realsense_d435i_mount.stl) (`62.50 mm` below scan plane, use `M3 × 5 mm` rear screws) without reprinting `exo_upper_deck`.
- **Level 3 — `exo_lidar_crown` (`114.0 × 120.0 mm` plate, `3.0 mm` thick, `49.3 g` PETG, `Z = 130.5–133.5 mm` flat floor; `7.5 mm` overall incl. STC wall top at `138.0 mm`)**:
  - Cyber-orange solid insulating top deck with outer Jetson heatsink exhaust louvers (`X ∈ [40.0, 81.0 mm]`, `Y = ±13.0 mm`, i.e. `Y ∈ [8.75, 17.25] / [-17.25, -8.75] mm`, directly above the Jetson heatsink `Y ∈ [-20.0, +20.0] mm`), compact rear cable slot (`(6.0, 0.0)`, `12 × 18 mm` behind Jetson `X = 18.0 mm`), downward **`7-pin` pass-through slot (`(51.5, 26.5)`, `28.0 × 12.0 mm`)** clear of the Jetson heatsink (`Y ≤ +20.0 mm`), and **`4× M2.5` mounting holes** (`(86.0, ±28.0)` & `(16.0, ±20.0)`).
  - The open-frame **`RPLIDAR A1M8-R5`** (`96.74 × 70.28 × 55.0 mm` teardrop: `Ø70 mm` dual-window turret, exposed drive pulley & O-ring belt, smooth teardrop platform, brushed silver motor + black `RoboPeak` motor disc PCB, full-width black bottom PCB with downward `5267-7A` `7-pin` header) stands directly on its **`4×` factory `25.0 mm` black hex M2.5 standoffs** on the flat `Z = 133.5 mm` deck. Its 7-pin plug mates from below **before** seating; the cable is dressed under the crown and up the rear slot `(6.0, 0.0)` to the STC JST (see `docs/WIRING.md` §4) — it does not return through the 7-pin slot.
  - **Integrated `Slamtec STC-A0317-R01` USB Adapter Cradle (`(13.0, +39.2)`)**: Positioned 100% outboard of the smooth `A1M8-R5` bottom PCB and `2.70 mm` behind `LIDAR_7PIN_SLOT` (slot X_min 37.5 - STC wall 34.8 = 2.7), with `4× 1.5 mm` standoff rails (`Z_pcb = 135.0 mm`, `47.50 mm` below scan plane; the highest STC part, the JST top at `140.8 mm`, is `41.70 mm` below scan plane), `4×` support-free corner L-walls (`4.5 mm` tall), and twin zip-tie slots (`(13.0, 27.5)` / `(13.0, 50.9)`) cradling the **`38.0 × 20.0 × 1.6 mm`** `CP2102` board (length caliper-measured by Liam 2026-11-30; `40.0 × 21.2 mm` inner pocket, 1.0 mm clearance per end, `+X` `7-pin 1.25 mm` facing the RPLIDAR `5267-7A` cable, `-X` `Micro-USB` dropping through `(6.0, 0.0)` to Jetson `J10` lower USB 2.0). **Tray position is frozen:** the STC PCB corner clears the LiDAR bottom-PCB hull by only `0.39 mm` in plan but `2.43 mm` in 3D (2.4 mm vertical gap; the JST is `4.62 mm` clear in plan) — do not move the tray without re-running `build_all.py`, which guards both clearances as margins.

---

## Automated B-Rep & Bambu Lab A1 mini Printability Audit

What [`src/build_all.py`](src/build_all.py) actually checks (run it to reproduce):
- **B-Rep interference**: pairwise checks (tolerance `1e-3 mm³`, not `0.0 mm³`) across BOTH camera modes (`pi_cam_v2`, `realsense_d435i`) and `steer_deg ∈ {0.0, +25.2°, -25.2°}`, including anchors vs all stock hardware, stock hardware vs electronics, electronics vs shells, electronics vs electronics, and top-level children of the full assemblies (with a documented allowlist in `build_all.py` — every listed pair is stock-kit reference hardware, e.g. axle through a solid gear with no bore modelled, plus the 8 designed press-fit pairs: brass M3 heat-set inserts, OD 4.2 mm, in dia-4.0 mm pockets, 0.1 mm radial interference by design, category (e); no electronics pair is allowlisted). `build123d-mcp` `validate` / `analyze_printability` are **NOT** run by `build_all.py` — no validation log is produced by this script.
- **Wall margins**: 63 analytic margins `>= 2.20 mm`, except the STC outer-wall-to-crown-edge margin (`1.20 mm`, wall-to-plate-edge, documented exception in `build_all.py`), the four buck gaps (`1.0 mm` each — `23 + 20 mm` of bucks cannot fit the `46.5 mm` strip between the `LM18200` PCBs with `2.20 mm` margins; static screwed-down PCBs, hard `0.0 mm³` interference check is the gate, documented exception in `build_all.py`), the motor-can-to-tub clearance (`0.25 mm`, static steel can vs PETG floor, hardware check), the FFC-to-mount-base gap (`0.5 mm`, flex ribbon), the two harness gaps (`0.5 mm` crown-bottom, `0.6 mm` motor-bushing, dressed-cable keepout) and the two under-wing envelope gaps (`1.1 mm` fuse holder, `1.5 mm` DC5521 jack, static REFERENCE envelopes).
- **Thin pillar margins (not in the 63)**: upper-deck roof pillars (`8.0 × 8.0 mm` at `(4.0/95.0, ±55.5)`) sit `1.0 mm` from the deck edge (bolt-hole wall `2.4 mm`); lower-tub front pillars are similarly close to the flared outline. As-designed; moving them needs a pillar-layout redesign.
- **`Validity gate`**: `part.is_valid` on all 8 parts + flat-Z / `180 mm` bed fit on the 6 printable parts. Watertight/manifold and STL-triangle checks are **not** run by this script.
- The per-part printability findings below (`0 findings` / `1 info` / `2 info` / `1 warning`) are from a previous `build123d-mcp` run (`validate` + `analyze_printability`, `build_volume="180 180 180"`, `support_angle=45`, `0.4 mm` nozzle) and are **not reproduced by `build_all.py`** — re-run `build123d-mcp` to re-verify them after any CAD change:
  - `exo_lower_tub.step` (`155.0 × 149.0 × 41.0 mm`): **`0 findings`** — support-free flat print
  - `exo_upper_deck.step` (`149.0 × 121.0 × 38.5 mm`): **`0 findings`** — support-free flat print
  - `exo_lidar_crown.step` (`114.0 × 120.0 × 8.0 mm`): **`0 findings`** — support-free flat print
  - `camera_v2_mount.step` (`27.5 × 56.0 × 31.5 mm`): `1 info` (`3.0 mm` bridge — no support needed)
  - `realsense_d435i_mount.step` (`10.5 × 57.0 × 19.5 mm`): `2 info` (`2.0 mm` bridge — no support needed)
  - `exo_rear_spacer_27mm.step` (`dia 6.0 × 27.0 mm`): `1 warning` (enable slicer outer brim for small `28.3 mm²` bed contact)

### Stack fasteners (A-C2, assembly audit 2026-11-30)

Both exo-cage stacks are clamped by M3 socket-head cap screws (ISO 4762, A2 stainless, 2.5 mm Allen key) into brass M3 heat-set inserts (OD 4.2 mm, length 5.0 mm) pressed into the pillar bases from below. Inserts are modelled (`cad/src/exo_chassis.py: make_stack_fastener_refs`) and covered by the interference checks; the dia-4.0 mm pockets are cut in the printed parts (0.1 mm radial press-fit interference by design, allowlist category (e) in `build_all.py`).

| Size | Length | Head | Qty | Location |
| --- | --- | --- | --- | --- |
| M3 socket-head cap (ISO 4762) | 45 mm | Dia 5.5 mm, height 3.0 mm, 2.5 mm Allen | 4 | Lower stack: tub floor 3.0 + lower pillar 38.0 + deck floor 3.0 = 44.0 mm; head on deck top Z = 95.0, tip Z = 50.0, 5.0 mm engagement in insert (Z = 54..59) |
| M3 socket-head cap (ISO 4762) | 40 mm | Dia 5.5 mm, height 3.0 mm, 2.5 mm Allen | 4 | Upper stack: crown floor 3.0 + roof pillar 35.5 + deck floor 3.0 = 41.5 mm; head on crown top Z = 133.5, tip Z = 93.5, 5.0 mm engagement in insert (Z = 95..100) |
| Brass M3 heat-set insert | 5.0 mm | OD 4.2 mm, bore 3.0 mm | 8 | Lower pillar bases (Z = 54..59) x4 at (-2.0, +/-48.0), (101.5, +/-45.7); roof pillar bases (Z = 95..100) x4 at (4.0, +/-55.5), (95.0, +/-55.5) |

### Tub anchor fasteners (finding 1)

The tub is clamped to `NO. 1` at all 10 stock anchor points with M3 button-head screws (ISO 7380-1, A2, 2 mm Allen key) + M3 washers (OD 7.0 × 0.5 mm), modelled in the CAD and covered by the interference checks.

| Size | Length | Head | Qty | Location |
| --- | --- | --- | --- | --- |
| M3 button-head (ISO 7380-1) + washer | 40 mm | Dia 5.7 mm, height 1.65 mm, 2 mm Allen | 4 | Rear bulkhead: through tub floor, spacer, NO. 6 foot, NO. 1, into M3 hex nut under NO. 1 (nut Z = 16.6..19.0, tip Z = 14.5, lowest point) |
| M3 button-head (ISO 7380-1) + washer | 8 mm | Dia 5.7 mm, height 1.65 mm, 2 mm Allen | 6 | Mid/front: into NO. 23 standoff tops (4.5 mm engagement) + each standoff's male M3 stud into an M3 hex nut under NO. 1 (stud tip Z = 16.5) |

Head top Z = 56.15 (1.35 mm below the LM18200 PCB bottoms at 57.5). Drive all 10 before fitting the LM18200s.

Full assembly/disassembly procedure: `docs/ASSEMBLY.md`.

---

## Pre-Print Caliper Verification Checklist
1. **`NO. 1` mid-chassis `78.7 mm` holes**: Modeled as `X = 59.44 mm`; `exo_lower_tub` includes `6.5 × 3.3 mm` X-slots centered at `60.8 mm` covering both `87 mm` and `100 mm` chassis plate batch variations.
2. **`QSK3786` black driver PCB (`59.0 × 34.5 mm`)** (the boards are black QSK3786, not the green module): `45°` diagonal corner slots (`52.5 × 28.5 mm` center) accept `50–55 × 26–31 mm` hole pitches on `3.5 mm` M3 standoffs; `38.0 mm` pillars give **`2.50 mm`** air clearance above caliper-measured **`30.4 mm`** heatsinks (`89.5 < 92.0 mm`).
3. **Flush M3 fasteners under `LM18200` (`(35.0, ±44.0)`, `(59.44, ±39.35)`)**: M3 button-head screws (ISO 7380) + M3 washers (head 1.65 mm + washer 0.5 mm = 2.15 mm above the floor, head top Z = 56.15); PCB bottoms (57.5) clear them by 1.35 mm. Drive all 10 tub anchor bolts **before** fitting the LM18200s — the PCBs cover the heads.
4. **`NO. 34` `KCD11` switch (`13.75 × 9.0 mm`, no built-in fuse) & `3S` `55 × 68 × 20 mm` Battery**: Orient battery `10 cm` leads exiting `-Y` at front-right (`X ≈ 65–82 mm`); park female `DC5521` charging jack in the `-Y` wing zip-tie slots (`(77.5, -66.5)` / `(88.5, -66.5)`) for external charging, swap the male `DC5521` discharge plug to **`XT30`** (reference model in CAD at `(73.5, -48.0)`, `Z = 28.4–33.6 mm`, zip-tied through the tub-floor slots at `(66.0, -48.0)` / `(81.0, -48.0)`; mated-pair envelope `10.2 × 20.0 × 5.2 mm`, not caliper-verified), rely on the pack's **internal BMS** for over-current protection (confirm its amp limit vs. `LM18200` start peaks); the external `10 A` inline fuse sits in its holder under the `-Y` wing at `(46.0, -60.0)` (outer face 2.0 mm inside the wing edge; zip-tied through the wing slots at `(41.0, -63.0)` / `(51.0, -63.0)` / `(41.0, -69.0)` / `(51.0, -69.0)`, inside the holder footprint, cap facing down — reachable without lifting the tub; holder envelope `16 × 25 × 14 mm`, Z = 35.9..49.9, 1.1 mm below the tub floor, REFERENCE, not caliper-verified). The 10 A fuse protects the lead/wiring, NOT the `KCD11` — read the switch DC contact rating off the switch body before the first full-power run; if it is <10 A DC, fit a fuse at/below the rating or a 10 A DC-rated switch. The DC5521 jack top is 49.5 mm (1.5 mm below the tub floor).
5. **Intel RealSense `D435i` (future upgrade)**: Rear brace held by **2× `M3 × 5 mm`** screws through the `3.0 mm` brace wall (`2.0 mm` thread engagement, NO nut — thread is in the camera body; verify the rear holes are M3 tapped and ≥ 2.0 mm deep before fitting). Tripod screw **`1/4"-20`, length UNSPECIFIED** — through the 3.0 mm deck floor only (3.0 mm stack; the mount base does not reach the tripod hole); measure the D435i tripod-socket thread depth on hardware first and do not exceed it (see `cad/src/params.py: D435_TRIPOD_SCREW`).
6. **Slamtec `STC-A0317-R01` USB adapter cradle**: Inner pocket is `40.0 × 21.2 mm` (`38.0 × 20.0 mm` PCB — length caliper-measured by Liam 2026-11-30; 1.0 mm clearance per end) at `(13.0, +39.2)`; secure with a small nylon zip-tie through the `(13.0, 27.5)` / `(13.0, 50.9)` slots, mate the `5264-7` 7-pin plug to the underside `RPLIDAR` header from below **before** seating the LiDAR, dress the cable under the crown (west at `Y = 26.5`, `Z = 127.5..130.0`) and up through `(6.0, 0.0)` to the STC JST (it does **not** return through `LIDAR_7PIN_SLOT`), and use a short Micro-USB cable down through `(6.0, 0.0)` to Z 102 — the riser starts above the deck top (Z 95.0) and does not pass through the deck rear slot — then west at Z 98..102 to the right-angle adapter in Jetson `J10` lower USB 2.0 (a straight plug hits the `Archer T2U Plus` body above it by ~0.6 mm; the adapter cable exits rearward under the dongle at Z 98..102).

---

## Directory Layout
- [`docker/Dockerfile`](docker/Dockerfile) — `linux/arm64` image (`amr-build123d-mcp:latest`) with pinned `build123d 0.13.0`, `build123d-mcp 0.3.91`, `cadquery-ocp-novtk 8.0.1.1.0`, `vtk 9.7.2`, `resvg-py 0.5.0`, and `Xvfb`.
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
