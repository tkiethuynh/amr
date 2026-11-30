# Ackermann Chassis, Motors, Encoders & Steering Servo

## Chassis Specifications
- **Base Plate (`NO. 1`)**: **`2.0 mm` flat stamped metal plate** with mounting holes only (flat plate, no raised steps/ribs). Calibrated against the owner's 2D CAD drawings (`X_NO2_FRONT = 124.5 mm`, `72.6 mm` front nose width, `58.0 × 25.0 mm` front hole grid, `78.7 mm` mid span, `87.0 mm` `NO. 14` sector standoff span, `48.0 × 88.0 mm` rear motor bulkhead)
- **Upper Plate (`NO. 2`)**: Stock acrylic upper deck (`100.0 → 72.6 mm` tapered profile with `12 × 45 mm` rear motor-plug cutout and `13.75 × 9.0 mm` `KCD11` switch cutout; replaced in AMR v2 by the custom 3D-printed `exo_lower_tub`, while retaining `NO. 1`, `NO. 14` sector arms on `NO. 22` brass standoffs, and `NO. 23` `30.0 mm` brass standoffs)
- **Dimensions**: `251 × 182 × 65 mm` (stock rolling chassis; `158.5 mm` overall v2 exo-cage height)
- **Weight**: `605 g`
- **Recommended Payload**: `300 g`
- **Turning Radius**: `350 mm`
- **Ground Clearance**: `19 mm`
- **Steering**: Ackermann steering + active differential (dual rear drive motors)

## Rear Drive Motors (`NO. 5`, ×2)
- **Model / Cable**: `RS365` DC motor with `PA2.0-6P` Dupont wiring harness
- **Operating Voltage**: `6 – 14.4 V`
- **Speed**: `3000 RPM @ 12 V` (Reference vehicle speed: `1.6 m/s @ 12 V`)
- **Gearbox Ratio**: `1 : 4.5` (`54T` spur gear `NO. 7`)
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

## Diagrams
- [chassis_dimensions_and_specs.jpg](chassis_dimensions_and_specs.jpg)
- [motor_dimensions.png](motor_dimensions.png)
- [servo_dimensions.png](servo_dimensions.png)
