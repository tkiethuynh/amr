# CAD — Deck 0 Custom Base Chassis (`OpenSCAD`)

Monolithic parametric replacement base chassis plate (`Deck 0`) designed to bolt directly onto the stock Taobao Ackermann front steering linkage and rear `1:4.5` dual-motor gearbox while raising structural stiffness for the Jetson Nano 2GB + RPLIDAR A1 + 3S Li-ion stack.

## Key Dimensions & Features
- **Monolithic Footprint**: `158.0 × 104.0 × 25.0 mm` (`4.0 mm` base deck + `3.0 mm` perimeter ribs + `21.0 mm` horizontal servo brackets above deck), tapering to `70.0 mm` width at the front neck for full front-wheel clearance at `±0.44 rad` (`±25.2°`) steering lock.
- **Prints Flat in One Piece on Bambu Lab A1 mini (`180 × 180 mm`)**: Designed as a single monolithic print without mid-span joints or seams.
- **Origin & Axis Convention**: `+X` forward, `+Y` left, `+Z` up; `X = 0, Y = 0` sits directly on the rear axle centerline (matching ROS REP-103 / `urdf/amr_base.urdf.xacro`).
- **Preserved Stock Bolt Patterns (`M3` `Ø3.2 mm`)**:
  - Rear motor/gearbox bulkhead (`48.0 × 88.0 mm`): `X ∈ {-13.0, +35.0}`, `Y = ±44.0 mm`
  - Mid-chassis outboard pattern (`78.7 mm` span): `X = +73.9 mm`, `Y = ±39.35 mm` *(stock interior mid-chassis brace holes are omitted for the recessed 3S battery bay)*
  - Front Ackermann & bumper bulkhead (`25.0 × 58.0 mm`): `X ∈ {+110.0, +135.0}`, `Y = ±29.0 mm`
- **Subsystem Bays**:
  - **3S 18650 + BMS Battery Bay**: `60 × 72 mm` (`0.8 mm` recessed pocket centered at `X = +58 mm`) with `4×` exterior Velcro strap slots (`X ∈ {41, 64} mm, Y = ±38.5 mm`) and `45°`-chamfered `1.2 mm` underside flush strap tunnels (`6.1 mm` PETG bridge span, `2.0 mm` floor preserved).
  - **Horizontal Lay-Down Steering Servo Cradle**: Mounts the `40 × 20 × 41 mm` servo horizontally atop the deck (`X ∈ [99.5, 140.5] mm`, `Z_ground = 23..43 mm`, clearing Deck 1 at `66 mm` by `23 mm`) with a front-edge rib/plate notch (`X ∈ [136, 141] mm`) clearing the servo nose and spline-seated horn (`+Y` stock spline at `Y = +10.25 mm`). Vertical flange brackets (`X ∈ [120.5, 126.5] mm`, `25.0 mm` total height) feature open `48.5 × 10.0 mm` `M3` bores, `2.4 mm` deep captive hex nut traps on the rear face (`3.6 mm` solid front wall, no wrench needed), and outboard gussets (`Y ∈ [±27.6, ±29.5] mm`).
    - *Horn Clocking Note*: Pointing a horn downward (`-Z`) requires trimming a stock `25T` horn arm tip to `≤ 10.0 mm` radius to clear the `Z_ground = 22.0 mm` bumper carrier plate; pointing `+Z` clears both Deck 1 and carrier (verify drag-link angle during assembly).
  - **Deck 1 Standoff Bosses (`6×`)**: `Ø7.6 mm` raised bosses (`7.0 mm` tall) with deepened `3.8 mm` underside `M3` nut traps (`3.2 mm` solid ceiling) at `(-12.0, ±34.0)`, `(+64.0, ±46.5)`, and `(+98.0, ±30.5)`.
  - **Wire Routing Slots**: `6 × 10 mm` rear motor/encoder slots at `(20.0, ±37.0)` and symmetric `9 × 4.5 mm` JR servo plug slots at `(94.5, ±23.5)` supporting either servo orientation.
- **Upper Decks (`Decks 1–3`, [`upper_decks.scad`](upper_decks.scad))**: Shared `140.0 × 104.0 × 3.0 mm` PETG plates with coaxial `4×` outer `M3` standoffs (`X ∈ {-17.0, +103.0}`, `Y = ±46.0`), Jetson Nano 2GB `M2.5` adjustment slots (`verify exact carrier board hole pattern before printing`), forward Camera V2 mount/FFC slots, and RPLIDAR A1M8 `4× M2.5` + `Ø35 mm` motor cutout (`X = -2.5 mm`).

## Files
- [`base_chassis.scad`](base_chassis.scad) — Parametric Deck 0 OpenSCAD source (`part_mode`: `assembly`, `plate_single`).
- [`upper_decks.scad`](upper_decks.scad) — Parametric Decks 1–3 OpenSCAD source (`part_mode`: `assembly`, `deck1`, `deck2`, `deck3`).
- [`stl/base_chassis_plate.stl`](stl/base_chassis_plate.stl) — Monolithic Deck 0 plate (`158 × 104 × 25 mm`, ready for Bambu Studio).
- [`stl/deck1_plate.stl`](stl/deck1_plate.stl), [`stl/deck2_plate.stl`](stl/deck2_plate.stl), [`stl/deck3_plate.stl`](stl/deck3_plate.stl) — Companion `140 × 104 × 3 mm` upper deck plates.
- [`renders/base_chassis_assembly.png`](renders/base_chassis_assembly.png), [`renders/base_chassis_plate.png`](renders/base_chassis_plate.png) & [`renders/upper_decks_assembly.png`](renders/upper_decks_assembly.png) — Rendered previews.

## Recommended Print Settings & Hardware (Bambu Lab A1 mini)
- **Material**: PETG (or PETG-CF / ASA — avoid PLA near the `5 W` rear drive motors).
- **Orientation**: Flat on bed (`Z = 0` bottom face down), **no supports required**.
- **Walls / Infill**: `0.20 mm` layer height, `4` wall loops, `5` top/bottom shell layers, `35%` gyroid infill.
- **Fastener Notes**:
  - Use **`M3 × 10 mm` or `M3 × 12 mm`** screws (`+2 mm` longer than stock) for the front/rear bulkheads to account for the upgraded `4.0 mm` PETG plate thickness (vs `~2.0 mm` stock plate).
  - For the steering servo brackets, press `4×` M3 Nyloc (or standard hex) nuts **hex-flats first (`nylon dome facing -X` rearward)** into the `2.4 mm` captive rear traps (`X = 120.5 mm`), and fasten from `+X` with **`4× M3 × 14 mm`** screws (`M3 × 12 mm` suffices for `2.4 mm` standard hex nuts; `M3 × 14 mm` ensures full nylon engagement on Nyloc nuts) plus **ISO 7089 M3 flat washers (`Ø7.0 mm` OD)** or stock servo brass eyelets (*do not* use `Ø9 mm` DIN 9021 fender washers, which touch the servo body).
  - Press `6×` M3 hex nuts into the deepened `3.8 mm` underside nut traps (`3.2 mm` solid ceiling) before bolting the `40 mm` Deck 1 standoffs: `6× M3 × 40 + 6 mm` male–female standoffs achieve `100%` (`2.4 mm`) captive nut engagement with `+0.4 mm` stud protrusion and `1.0 mm` underside recess; alternatively use `6×` female–female `M3 × 40 mm` standoffs with `M3 × 12 mm` ISO 4026 grub screws + captive hex nuts (`6.0 mm` thread into standoff, `1.0 mm` underside recess) or `M3 × 8 mm` socket-head screws without nuts (`4.8 mm` into standoff; snug `Ø5.5 mm` fit in `5.6 mm` AF trap). Clock rear motor Hall encoder JST connectors **upward (`+Z`)** so they clear the `4.0 mm` deck and `X ≥ 28 mm` battery bay.

## Exporting STLs via CLI
```bash
openscad -o cad/stl/base_chassis_plate.stl --export-format binstl -D 'part_mode="plate_single"' cad/base_chassis.scad
openscad -o cad/stl/deck1_plate.stl --export-format binstl -D 'part_mode="deck1"' cad/upper_decks.scad
openscad -o cad/stl/deck2_plate.stl --export-format binstl -D 'part_mode="deck2"' cad/upper_decks.scad
openscad -o cad/stl/deck3_plate.stl --export-format binstl -D 'part_mode="deck3"' cad/upper_decks.scad
```
