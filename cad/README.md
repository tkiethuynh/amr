# CAD — Deck 0 Custom Base Chassis (`OpenSCAD`)

Parametric replacement base chassis plate (`Deck 0`) designed to bolt directly onto the stock Taobao Ackermann front steering linkage and rear `1:4.5` dual-motor gearbox while raising payload capacity for the Jetson Nano 2GB + RPLIDAR A1 + 3S Li-ion stack.

## Key Dimensions & Features
- **Monolithic Footprint**: `158.0 × 104.0 × 7.0 mm` (`4.0 mm` base deck + `3.0 mm` perimeter stiffening ribs), tapering to `70.0 mm` width at the front neck for full front-wheel clearance at `±26.4°` steering lock.
- **Fits in One Piece on Bambu Lab A1 mini (`180 × 180 mm`)**: No split required on standard `180 × 180 mm` beds; an optional 2-piece stepped half-lap split (`plate_front` / `plate_rear` at `X = +62 mm`) is also provided.
- **Origin & Axis Convention**: `+X` forward, `+Y` left, `+Z` up; `X = 0, Y = 0` sits directly on the rear axle centerline (matching ROS REP-103 / `urdf/amr_base.urdf.xacro`).
- **Preserved Stock Bolt Patterns (`M3` `Ø3.2 mm`)**:
  - Rear motor/gearbox bulkhead (`48.0 × 88.0 mm`): `X ∈ {-13.0, +35.0}`, `Y = ±44.0 mm`
  - Mid-chassis accessory pattern (`27.8 × 78.7 mm`): `X ∈ {+48.0, +75.8}`, `Y = ±39.35 mm`
  - Front Ackermann & bumper bulkhead (`25.0 × 58.0 mm`): `X ∈ {+110.0, +135.0}`, `Y = ±29.0 mm`
- **Subsystem Bays**:
  - **3S 18650 Battery Bay**: `56 × 68 mm` (`1.0 mm` recessed cradle centered at `X = +54 mm`) with `4×` Velcro strap slots.
  - **Steering Servo Bay**: `20.6 × 40.6 mm` transverse cutout centered at `X = +96 mm` with `48.5 × 10.0 mm` `M3` flange mounts + underside hex nut traps.
  - **Deck 1 Standoff Bosses (`6×`)**: Raised `7.0 mm` bosses with underside `M3` nut traps at `(-12.0, ±34.0)`, `(+62.0, ±45.5)`, and `(+122.5, ±29.0)`.

## Files
- [`base_chassis.scad`](base_chassis.scad) — Parametric OpenSCAD source (`part_mode`: `assembly`, `plate_single`, `plate_front`, `plate_rear`).
- [`stl/base_chassis_plate.stl`](stl/base_chassis_plate.stl) — Monolithic Deck 0 plate (`158 × 104 × 7 mm`, recommended for A1 mini).
- [`stl/base_chassis_front.stl`](stl/base_chassis_front.stl) & [`stl/base_chassis_rear.stl`](stl/base_chassis_rear.stl) — Optional 2-piece half-lap split halves.
- [`renders/base_chassis_assembly.png`](renders/base_chassis_assembly.png) & [`renders/base_chassis_plate.png`](renders/base_chassis_plate.png) — Rendered previews.

## Recommended Print Settings (Bambu Lab A1 mini)
- **Material**: PETG (or PETG-CF / ASA — avoid PLA near the `5 W` rear drive motors).
- **Orientation**: Flat on bed (`Z = 0` bottom face down), **no supports required**.
- **Walls / Infill**: `0.20 mm` layer height, `4` wall loops, `5` top/bottom shell layers, `35%` gyroid infill.
- **Hardware**: `6×` M3 hex nuts pressed into underside traps for Deck 1 standoffs, `4×` M3 nuts + screws for steering servo, plus stock M3 hardware for front/rear bulkheads.

## Exporting STLs via CLI
```bash
openscad -o cad/stl/base_chassis_plate.stl --export-format binstl -D 'part_mode="plate_single"' cad/base_chassis.scad
openscad -o cad/stl/base_chassis_front.stl --export-format binstl -D 'part_mode="plate_front"'  cad/base_chassis.scad
openscad -o cad/stl/base_chassis_rear.stl  --export-format binstl -D 'part_mode="plate_rear"'   cad/base_chassis.scad
```
