# CAD — Deck 0 Custom Base Chassis (`OpenSCAD`)

Parametric replacement base chassis plate (`Deck 0`) designed to bolt onto the stock Taobao Ackermann front steering linkage and rear `1:4.5` dual-motor gearbox while raising structural stiffness for the Jetson Nano 2GB + RPLIDAR A1 + 3S Li-ion stack.

## Key Dimensions & Features
- **Monolithic Footprint**: `158.0 × 104.0 × 24.0 mm` (`4.0 mm` base deck + `3.0 mm` perimeter ribs + `20.0 mm` horizontal servo brackets above deck), tapering to `70.0 mm` width at the front neck for full front-wheel clearance at `±0.44 rad` (`±25.2°`) steering lock.
- **Fits in One Piece on Bambu Lab A1 mini (`180 × 180 mm`)**: No split required on `180 × 180 mm` beds; an optional **support-free full-height vertical dovetail split** (`plate_front` / `plate_rear` at `X = +52.5 mm`) is also provided.
- **Origin & Axis Convention**: `+X` forward, `+Y` left, `+Z` up; `X = 0, Y = 0` sits directly on the rear axle centerline (matching ROS REP-103 / `urdf/amr_base.urdf.xacro`).
- **Preserved Stock Bolt Patterns (`M3` `Ø3.2 mm`)**:
  - Rear motor/gearbox bulkhead (`48.0 × 88.0 mm`): `X ∈ {-13.0, +35.0}`, `Y = ±44.0 mm`
  - Mid-chassis outboard pattern (`78.7 mm` span): `X = +73.9 mm`, `Y = ±39.35 mm` *(stock interior mid-chassis brace holes are omitted for the recessed 3S battery bay)*
  - Front Ackermann & bumper bulkhead (`25.0 × 58.0 mm`): `X ∈ {+110.0, +135.0}`, `Y = ±29.0 mm`
- **Subsystem Bays**:
  - **3S 18650 + BMS Battery Bay**: `60 × 72 mm` (`0.8 mm` recessed pocket centered at `X = +58 mm`) with `4×` exterior Velcro strap slots (`X ∈ {41, 64} mm, Y = ±38.5 mm`) and `1.2 mm` underside flush strap channels.
  - **Horizontal Lay-Down Steering Servo Cradle**: Mounts the `40 × 20 × 41 mm` servo horizontally atop the deck (`X ∈ [96, 137] mm`, `Z_ground = 23..43 mm`, clearing Deck 1 at `Z_ground = 63 mm` by `20 mm`) with output spline pointing `+X` (`X = +141.5 mm, Y = -10.25 mm`) into integrated vertical flange brackets (`48.5 × 10.0 mm` `M3` pattern, gusseted).
  - **Deck 1 Standoff Bosses (`6×`)**: `Ø7.6 mm` raised bosses (`7.0 mm` tall) with underside `M3` nut traps at `(-12.0, ±34.0)`, `(+64.0, ±46.5)`, and `(+98.0, ±30.5)` (all clear of front steering bulkhead, rear motors, and strap slots).
  - **Wire Routing Slots**: `6 × 10 mm` rear motor/encoder slots at `(20.0, ±37.0)` and `9 × 4.5 mm` JR servo plug slot at `(94.5, 23.5)`.

## Files
- [`base_chassis.scad`](base_chassis.scad) — Parametric OpenSCAD source (`part_mode`: `assembly`, `plate_single`, `plate_front`, `plate_rear`).
- [`stl/base_chassis_plate.stl`](stl/base_chassis_plate.stl) — Monolithic Deck 0 plate (`158 × 104 × 24 mm`, recommended for A1 mini).
- [`stl/base_chassis_front.stl`](stl/base_chassis_front.stl) & [`stl/base_chassis_rear.stl`](stl/base_chassis_rear.stl) — Optional support-free vertical dovetail split halves.
- [`renders/base_chassis_assembly.png`](renders/base_chassis_assembly.png) & [`renders/base_chassis_plate.png`](renders/base_chassis_plate.png) — Rendered previews.

## Recommended Print Settings & Hardware (Bambu Lab A1 mini)
- **Material**: PETG (or PETG-CF / ASA — avoid PLA near the `5 W` rear drive motors).
- **Orientation**: Flat on bed (`Z = 0` bottom face down), **no supports required**.
- **Walls / Infill**: `0.20 mm` layer height, `4` wall loops, `5` top/bottom shell layers, `35%` gyroid infill.
- **Fastener Notes**:
  - Use **`M3 × 10 mm` or `M3 × 12 mm`** screws (`+2 mm` longer than stock) for the front/rear bulkheads to account for the upgraded `4.0 mm` PETG plate thickness (vs `~2.0 mm` stock plate).
  - Use **`M3` fender washers (DIN 9021)** or stock servo brass eyelets under the `4× M3` flange bolts so heads seat securely against the servo's open U-slots.
  - Press `6×` M3 hex nuts into the underside nut traps before bolting the `37 mm` Deck 1 standoffs; clock rear motor Hall encoder JST connectors **upward (`+Z`)** so they clear the `4.0 mm` deck and `X ≥ 28 mm` battery bay.

## Exporting STLs via CLI
```bash
openscad -o cad/stl/base_chassis_plate.stl --export-format binstl -D 'part_mode="plate_single"' cad/base_chassis.scad
openscad -o cad/stl/base_chassis_front.stl --export-format binstl -D 'part_mode="plate_front"'  cad/base_chassis.scad
openscad -o cad/stl/base_chassis_rear.stl  --export-format binstl -D 'part_mode="plate_rear"'   cad/base_chassis.scad
```
