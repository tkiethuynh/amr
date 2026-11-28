# CAD — Optional 3D-Printed Deck 0 & Upper Decks (`OpenSCAD`)

> **Note:** If you are using the stock **`2.0 mm` flat stamped metal lower chassis (`NO. 1`, holes only, no steps/ribs)** and stock acrylic upper plate (`NO. 2`) from the `NO. 1–32` frame-and-motors kit, you do **not** need `base_chassis.scad`. It is provided only as an optional stiffer PETG Deck 0 replacement.

Monolithic parametric replacement base chassis plate (`Deck 0`) designed to bolt directly onto the stock Taobao Ackermann front steering linkage and rear `1:4.5` dual-motor gearbox while raising structural stiffness for the Jetson Nano 2GB + RPLIDAR A1 + 3S Li-ion stack.

## Key Dimensions & Features
- **Monolithic Footprint**: `158.0 × 104.0 × 31.0 mm` (`4.0 mm` base deck + `3.0 mm` perimeter ribs + `27.0 mm` raised horizontal servo cradle above deck), tapering to `70.0 mm` width at the front neck for full front-wheel clearance at `±0.44 rad` (`±25.2°`) steering lock.
- **Prints Flat in One Piece on Bambu Lab A1 mini (`180 × 180 mm`)**: Designed as a single monolithic print without mid-span joints or seams.
- **Origin & Axis Convention**: `+X` forward, `+Y` left, `+Z` up; `X = 0, Y = 0` sits directly on the rear axle centerline (matching ROS REP-103 / `urdf/amr_base.urdf.xacro`).
- **Preserved Stock Bolt Patterns (`M3` `Ø3.2 mm`) & `Ø8.0 mm` Spotfaces**:
  - Rear motor/gearbox bulkhead (`48.0 × 88.0 mm`): `X ∈ {-13.0, +35.0}`, `Y = ±44.0 mm`
  - Mid-chassis outboard pattern (`78.7 mm` span): `X = +73.9 mm`, `Y = ±39.35 mm` *(stock interior mid-chassis brace holes and `27.8 mm` accessory holes are omitted for the recessed 3S battery bay; verify physical stock plate hole-to-hole span `73` vs `75 mm` and `27.8 mm` usage with calipers before printing)*
  - Front Ackermann & bumper bulkhead (`25.0 × 58.0 mm`): `X ∈ {+110.0, +135.0}`, `Y = ±29.0 mm` (includes companion `2.0 mm` [`stl/front_bulkhead_spacer.stl`](stl/front_bulkhead_spacer.stl) shim keeping front and rear axles coplanar on the `4.0 mm` deck; all `8×` front/rear bulkhead holes receive `Ø8.0 mm` spotfaces down to `Z = 4.0 mm` so M3 screw heads/nuts seat clear of the `3.0 mm` perimeter rib)
- **Subsystem Bays**:
  - **3S 18650 + BMS Battery Bay**: `60 × 72 mm` (`0.8 mm` recessed pocket centered at `X = +58 mm`) with `4×` exterior Velcro strap slots (`X ∈ {41, 64} mm, Y = ±38.5 mm`) and `45°`-chamfered `1.2 mm` underside flush strap tunnels (`6.1 mm` PETG bridge span, `2.0 mm` floor preserved).
  - **Raised Horizontal Lay-Down Steering Servo Cradle**: Mounts the `40 × 20 × 41 mm` servo horizontally atop an integrated `5.0 mm` raised shelf (`X ∈ [99.5, 136.0] mm`, `Z_local = 9..29 mm`, `Z_ground = 28..48 mm`, `18 mm` below Deck 1 at `66 mm`) with a front-edge rib/plate notch (`X ∈ [136, 141] mm`) clearing the servo nose and spline-seated horn (`+Y` stock spline at `Y = +10.25 mm`, `Z_ground = 38.0 mm`). Vertical flange brackets (`X ∈ [120.5, 126.5] mm`, `31.0 mm` total height, `Z_ground = 50.0 mm`) feature self-supporting `45°`-teardrop `M3` bores, `2.4 mm` deep captive hex teardrop nut traps on the rear face (`3.6 mm` solid front wall, no wrench needed), and outboard gussets (`X ∈ [115.5, 120.5]`, `Y ∈ [±28.0, ±29.5] mm`, `Z = 4..23 mm`, `0.95 mm` flat clearance to nut traps).
    - *Horn Clocking Note*: Raising the spline to `Z_ground = 38.0 mm` (`16.0 mm` above the `Z_ground = 22.0 mm` bumper carrier) lets an untrimmed `r_hole = 13.0 mm` downward (`-Z`) `25T` horn clear the carrier (`Z_tip = 22.5 mm`) with `±36.1°` servo travel for full `±25.2°` wheel lock and a nearly level (`1.6°`) drag link.
  - **Deck 1 Standoff Bosses (`6×`)**: `Ø7.6 mm` raised bosses (`7.0 mm` tall) with deepened `3.8 mm` underside `M3` nut traps (`3.2 mm` solid ceiling) at `(-12.0, ±34.0)`, `(+64.0, ±46.5)`, and `(+98.0, ±30.5)`.
  - **Wire Routing Slots**: Symmetric `10.5 × 4.5 mm` JR/Futaba-J servo plug slots at `(95.0, ±23.5)` supporting either servo orientation (unused `(20.0, ±37.0)` Deck 0 motor slots removed for higher rear-notch bending stiffness; motor/encoder JST plugs route cleanly through Deck 1's widened `18 × 36 mm` rear slot).
- **Upper Decks (`Decks 1–3`, [`upper_decks.scad`](upper_decks.scad))**: Shared `140.0 × 104.0 × 3.0 mm` PETG plates with coaxial `4×` outer `M3` standoffs (`X ∈ {-17.0, +103.0}`, `Y = ±46.0`), widened Deck 1 rear JST slot (`18 × 36 mm` at `X = +13.0 mm`), Deck 2 Jetson Nano 2GB `M2.5` adjustment slots (`X ∈ {+7.0, +65.0}`, `5 mm` M2.5 standoffs, verify against carrier board before printing), forward Camera V2 mount/FFC slots, and Deck 3 RPLIDAR A1M8 `4× M2.5` (`15 mm` risers) + `Ø33.6 mm` merged motor/connector keyhole (`2.15 mm` M2.5 web, `7.70 mm` rear margin, `X_motor = -2.5 mm`).

## Files
- [`base_chassis.scad`](base_chassis.scad) — Parametric Deck 0 OpenSCAD source (`part_mode`: `assembly`, `plate_single`, `front_spacer`).
- [`upper_decks.scad`](upper_decks.scad) — Parametric Decks 1–3 OpenSCAD source (`part_mode`: `assembly`, `deck1`, `deck2`, `deck3`).
- [`stl/base_chassis_plate.stl`](stl/base_chassis_plate.stl) — Monolithic Deck 0 plate (`158 × 104 × 31 mm`, ready for Bambu Studio).
- [`stl/front_bulkhead_spacer.stl`](stl/front_bulkhead_spacer.stl) — `2.0 mm` front bulkhead axle-coplanarity spacer (`35 × 66 × 2 mm`).
- [`stl/deck1_plate.stl`](stl/deck1_plate.stl), [`stl/deck2_plate.stl`](stl/deck2_plate.stl), [`stl/deck3_plate.stl`](stl/deck3_plate.stl) — Companion `140 × 104 × 3 mm` upper deck plates.
- [`renders/base_chassis_assembly.png`](renders/base_chassis_assembly.png), [`renders/base_chassis_plate.png`](renders/base_chassis_plate.png) & [`renders/upper_decks_assembly.png`](renders/upper_decks_assembly.png) — Rendered previews.

## Recommended Print Settings & Hardware (Bambu Lab A1 mini)
- **Material**: PETG (or PETG-CF / ASA — avoid PLA near the `5 W` rear drive motors).
- **Orientation**: Flat on bed (`Z = 0` bottom face down), **no supports required**.
- **Walls / Infill**: `0.20 mm` layer height, `4` wall loops, `5` top/bottom shell layers, `35%` gyroid infill.
- **Fastener Notes**:
  - Use **`M3 × 10 mm`** screws for the rear bulkhead (`4.0 mm` plate) and **`M3 × 12 mm`** screws for the front bulkhead (`4.0 mm` plate + `2.0 mm` [`front_bulkhead_spacer.stl`](stl/front_bulkhead_spacer.stl) shim).
  - For the steering servo brackets, press `4×` M3 Nyloc (or standard hex) nuts **hex-flats first (`nylon dome facing -X` rearward)** into the `2.4 mm` captive teardrop traps (`X = 120.5 mm`), and fasten from `+X` with **`4× M3 × 14 mm`** screws (`M3 × 12 mm` suffices for `2.4 mm` standard hex nuts; `M3 × 14 mm` ensures full nylon engagement on Nyloc nuts) plus **ISO 7089 M3 flat washers (`Ø7.0 mm` OD)** or stock servo brass eyelets (*do not* use `Ø9 mm` DIN 9021 fender washers, which touch the servo body).
  - Press `6×` M3 hex nuts into the deepened `3.8 mm` underside nut traps (`3.2 mm` solid ceiling) before bolting the `40 mm` Deck 1 standoffs: `6× M3 × 40 + 6 mm` male–female standoffs achieve `100%` (`2.4 mm`) captive nut engagement with `+0.4 mm` stud protrusion and `1.0 mm` underside recess; alternatively use `6×` female–female `M3 × 40 mm` standoffs with `M3 × 12 mm` ISO 4026 grub screws + captive hex nuts (`6.0 mm` thread into standoff, `1.0 mm` underside recess) or `M3 × 8 mm` socket-head screws without nuts (`4.8 mm` into standoff; snug `Ø5.5 mm` fit in `5.6 mm` AF trap). Clock rear motor Hall encoder JST connectors **upward (`+Z`)** so they clear `X ≥ 28 mm` battery bay and exit cleanly into Deck 1's `18 × 36 mm` rear slot.

## Exporting STLs via CLI
```bash
openscad -o cad/stl/base_chassis_plate.stl --export-format binstl -D 'part_mode="plate_single"' cad/base_chassis.scad
openscad -o cad/stl/front_bulkhead_spacer.stl --export-format binstl -D 'part_mode="front_spacer"' cad/base_chassis.scad
openscad -o cad/stl/deck1_plate.stl --export-format binstl -D 'part_mode="deck1"' cad/upper_decks.scad
openscad -o cad/stl/deck2_plate.stl --export-format binstl -D 'part_mode="deck2"' cad/upper_decks.scad
openscad -o cad/stl/deck3_plate.stl --export-format binstl -D 'part_mode="deck3"' cad/upper_decks.scad
```
