# Ackermann Chassis, Motors, Encoders & Steering Servo

## Chassis Specifications
- **Base Plate (`NO. 1`)**: **`2.0 mm` flat stamped metal plate** with mounting holes only (flat plate, no raised steps/ribs). Calibrated against the owner's 2D CAD drawings (`X_NO2_FRONT = 124.5 mm`, `72.6 mm` front nose width, `58.0 × 25.0 mm` front hole grid, `78.7 mm` mid span, `87.0 mm` `NO. 14` sector standoff span, `48.0 × 88.0 mm` rear motor bulkhead)
- **Upper Plate (`NO. 2`)**: Stock acrylic upper deck (`100.0 → 72.6 mm` tapered profile with `12 × 45 mm` rear motor-plug cutout and `13.75 × 9.0 mm` `KCD11` switch cutout; replaced in AMR v2 by the custom 3D-printed `exo_lower_tub`, while retaining `NO. 1`, `NO. 14` sector arms on `NO. 22` brass standoffs, and `NO. 23` `30.0 mm` brass standoffs)
- **Dimensions**: `251 × 182 × 65 mm` (stock rolling chassis; `188.5 mm` overall v2 exo-cage height — was `158.5 mm`, which is the LiDAR platform bottom `133.5 + 25.0 mm`, not the overall height)
- **Weight**: `605 g`
- **Recommended Payload**: `300 g`
- **Turning Radius**: `350 mm`
- **Ground Clearance**: `19 mm`
- **Steering**: Ackermann steering + active differential (dual rear drive motors)

## Rear Drive Motors (`NO. 5`, ×2)
- **Model / Cable**: `RS365` DC motor with `PA2.0-6P` Dupont wiring harness
- **Operating Voltage**: `6 – 14.4 V`
- **Speed**: `3000 RPM @ 12 V` (No-load theoretical speed `2.27 m/s`: 3000/4.5 = 666.7 RPM × π × 0.065 m; reference/loaded speed `1.6 m/s @ 12 V`, 49.2 rad/s ≈ 2110 RPM effective)
- **Gearbox Ratio**: `1 : 4.5` (`12T` pinion → `54T` spur gear `NO. 7`; pinion tooth count measured by Liam 2026-11-30)
- **Rear Axle (`NO. 8`)**: Two independent `Ø4.0 mm` wheel shafts (one per wheel), from the motor-bracket bearing (`Y = ±49.0 mm`) to the wheel outer face (`Y = ±91.0 mm`) — NOT a single through-axle. The kit is dual-motor independent drive, so a through-axle would lock the wheels together. (The CAD model previously used one through-axle, radius `2.8 mm`, which passed through both `RS365` cans — `702 mm³` — and both Hall PCBs; corrected 2026-11-30.)
- **Motor Position**: `RS365` can centre `(X = 11.0, Z = 37.0 mm)` — axle `Z = 32.5 mm` plus a `4.5 mm` offset. The `4.5 mm` is an offset, NOT the `1:4.5` gear ratio (the numbers coincide); centre `Z ≈ 37.3 mm` is confirmed by the chassis rear-view drawing, and the can fits `Z 23.25–50.75 mm` between `NO. 1` top (`21.0 mm`) and `NO. 2` bottom (`51.0 mm`) — 0.25 mm to the tub floor (static steel can vs PETG floor; measure the real can top on assembly). The motor pinion is **12T** (measured by Liam 2026-11-30), so `54/12 = 4.5` matches the gearbox ratio — but the pinion is still not modelled in CAD and the mesh is still unverified: the modelled centre distance motor shaft `(11.0, 37.0)` to wheel axle `(0.0, 32.5)` is `hypot(11.0, 4.5) = 11.885 mm`, giving module `m = 2×11.885/(12+54) = 0.360 mm`, which is NOT a standard module (`0.35 → 11.55 mm`, `0.4 → 13.20 mm`), and the modelled gear dia `32.0 mm` cannot be the pitch diameter (`54T` at `m = 0.36` has pitch dia `19.4 mm`; `32.0` as pitch dia would need centre distance `19.6 mm`). So either the `32.0 mm` is an envelope, not a pitch diameter, or the modelled motor/axle positions are off. Measure the `54T` gear pitch diameter (or tip diameter) and the real shaft-to-axle centre distance on hardware before trusting the mesh.
- **Rated Current**: `0.5 A`
- **Power**: `5 W`

## Wheel Encoders (×2)
- **Operating Voltage**: `3.3 – 5 V`
- **Type**: Hall-effect, **single-channel without internal pull-up** (requires external `4.7kΩ–10kΩ` pull-up resistors — `2×` resistors `NO. 33` are **included** in the `NO. 1–34` kit; verify resistance with a multimeter before wiring to `3.3V`)
- **Resolution**: `24 CPR`

## Front Steering Servo (`NO. 11`–`NO. 15`)
- **Model**: `MG996R` (`180°`), mounted horizontally on `2×` L-brackets (`NO. 13`) bolted to the flat `2 mm` metal base (`NO. 1`) with plastic horn (`NO. 12`) pointing upward (`+Z`), **`2×` `NO. 14` sector plates atop `NO. 22` standoffs**, and ball-joint tie rods (`NO. 15`, long + short)
- **Operating Voltage**: `4.5 – 6 V`
- **Drive Current**: `500 – 800 mA`
- **Torque**: `10 kg/cm`

## Included Hardware BOM (`NO. 1` to `NO. 34` — Complete Chassis Kit)
- **Additional External Passives Required**: **`1000 µF / 25 V`** + `1 µF` decoupling capacitors at each `LM18200` driver (`VCC–GND`) must still be sourced separately (an optional inline **`10 A` fuse** can also be added on the 3S positive lead; pack has internal BMS and `KCD11` has no built-in fuse).

| Item | Component | Qty | Notes |
| :--- | :--- | :---: | :--- |
| `NO. 1` | Metal lower chassis plate | 1 | `2.0 mm` flat stamped metal with holes only (`NO. 1` retained unchanged in v2) |
| `NO. 2` | Acrylic upper chassis plate | 1 | Kit reference plate (`stock_acrylic_plate_no2.step`; replaced by `exo_lower_tub` in v2) |
| `NO. 3` | `65 mm` rubber wheels | 4 | Hex-hub type |
| `NO. 4` | Foam bumper | 1 | Front anti-collision bumper |
| `NO. 5` | `RS365` DC motors + encoders | 2 | Includes `PA2.0-6P` Dupont harnesses |
| `NO. 6` | Motor mounting brackets | 2 | Left + right (`3.0 mm` flange height -> use `4× exo_rear_spacer_27mm` on rear bulkhead) |
| `NO. 7` | `54T` spur gears | 2 | Rear drive gears |
| `NO. 8` | Rear wheel shafts | 2 | `Ø4 mm` |
| `NO. 9` | Flanged bearings (`MF84ZZ`) | 4 | `4 mm` ID × `8 mm` OD |
| `NO. 10` | Hex wheel couplers (`D = 4 mm`) | 2 | `13–4 mm` |
| `NO. 11` | `MG996R` steering servo | 1 | `180°` |
| `NO. 12` | Plastic servo horn | 1 | Mounted pointing upward (`+Z`) |
| `NO. 13` | L-shaped servo brackets | 2 | Bolt `MG996R` horizontally to flat `2 mm` base |
| `NO. 14` | Fan-shaped sector plates | 2 | Front upper kingpin support arms (`87.0 mm` standoff span) |
| `NO. 15` | Ball-joint tie rods | 2 | One long + one short set |
| `NO. 16`–`NO. 32` | Steering knuckles, kingpins, bearings, nuts, `NO. 22`/`NO. 23` (`30 mm`) brass standoffs, screws, locknuts, E-clips, cross wrench | — | Complete mechanical assembly & fastener hardware |
| `NO. 33` | Encoder pull-up resistors | 2 | External Hall encoder pull-ups (verify resistance with multimeter; wire to Pico `3V3(OUT)`) |
| `NO. 34` | `KCD11` mini rocker power switch | 1 | Snap-in **`13.75 × 9.0 mm`** unfused switch (mounts in right `-Y` wing cutout of `exo_lower_tub`; confirm DC contact rating and pair with `XT30` + internal-BMS pack or optional inline fuse) |

> **Stock-kit switch fit (tight):** in the stock kit the `KCD11` body (`13.3 × 8.5 mm`, width confirmed ~8.5 mm by Liam 2026-11-30) clears the `(35, −44)` `NO. 23` standoff by `~0.50 mm`, with that standoff a `4.7 mm` across-flats hex (measured by Liam 2026-11-30, NOT 5.5 mm) installed with a flat facing the switch, and the switch sitting `0.1 mm` toward `+Y` inside its cutout. "Around 8.5 mm" means the gap could be ~0.4 mm if the real body is 8.6 mm — still clear, but check on assembly.

## Diagrams
- [chassis_dimensions_and_specs.jpg](chassis_dimensions_and_specs.jpg)
- [motor_dimensions.png](motor_dimensions.png)
- [servo_dimensions.png](servo_dimensions.png)
