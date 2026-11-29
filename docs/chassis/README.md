# Ackermann Chassis, Motors, Encoders & Steering Servo

## Chassis Specifications
- **Base Plate (`NO. 1`)**: **`2.0 mm` flat stamped metal plate** with mounting holes only (flat plate, no raised steps/ribs)
- **Upper Plate (`NO. 2`)**: Acrylic upper deck on brass standoffs (`NO. 22`, `NO. 23`)
- **Dimensions**: `251 × 182 × 65 mm`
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
- **Model**: `MG996R` (`180°`), mounted horizontally on `2×` L-brackets (`NO. 13`) bolted to the flat `2 mm` metal base (`NO. 1`) with plastic horn (`NO. 12`) pointing upward (`+Z`) and ball-joint tie rods (`NO. 15`, long + short)
- **Operating Voltage**: `4.5 – 6 V`
- **Drive Current**: `500 – 800 mA`
- **Torque**: `10 kg/cm`

## Included Hardware BOM (`NO. 1` to `NO. 34` — Complete Chassis Kit)
- **Additional External Passives Required**: An inline **`10 A` fuse** on the 3S positive lead and **`1000 µF / 25 V`** + `1 µF` decoupling capacitors at each `LMD18200` driver (`VS–GND`) must still be sourced separately.

| Item | Component | Qty | Notes |
| :--- | :--- | :---: | :--- |
| `NO. 1` | Metal lower chassis plate | 1 | `2.0 mm` flat stamped metal with holes only (no steps/ribs) |
| `NO. 2` | Acrylic upper chassis plate | 1 | Mounts above `NO. 1` on brass standoffs (`NO. 22`, `NO. 23`) |
| `NO. 3` | `65 mm` rubber wheels | 4 | Hex-hub type |
| `NO. 4` | Foam bumper | 1 | Front anti-collision bumper |
| `NO. 5` | `RS365` DC motors + encoders | 2 | Includes `PA2.0-6P` Dupont harnesses |
| `NO. 6` | Motor mounting brackets | 2 | Left + right |
| `NO. 7` | `54T` spur gears | 2 | Rear drive gears |
| `NO. 8` | Rear wheel shafts | 2 | `Ø4 mm` |
| `NO. 9` | Flanged bearings (`MF84ZZ`) | 4 | `4 mm` ID × `8 mm` OD |
| `NO. 10` | Hex wheel couplers (`D = 4 mm`) | 2 | `13–4 mm` |
| `NO. 11` | `MG996R` steering servo | 1 | `180°` |
| `NO. 12` | Plastic servo horn | 1 | Mounted pointing upward (`+Z`) |
| `NO. 13` | L-shaped servo brackets | 2 | Bolt `MG996R` horizontally to flat `2 mm` base |
| `NO. 14` | Fan-shaped plates | 2 | Front linkage / bracket hardware |
| `NO. 15` | Ball-joint tie rods | 2 | One long + one short set |
| `NO. 16`–`NO. 32` | Steering knuckles, kingpins, bearings, nuts, brass standoffs, screws, locknuts, E-clips, cross wrench | — | Complete mechanical assembly & fastener hardware |
| `NO. 33` | Encoder pull-up resistors | 2 | External Hall encoder pull-ups (verify resistance with multimeter; wire to Pico `3V3(OUT)`) |
| `NO. 34` | Main rocker power switch | 1 | Snap-in panel rocker switch (mounts in rear-right `-Y` cutout of acrylic deck `NO. 2` or custom Deck 1; verify DC current rating before passing full 3S motor load and still pair with an inline `10 A` fuse) |

## Diagrams
- [chassis_dimensions_and_specs.jpg](chassis_dimensions_and_specs.jpg)
- [motor_dimensions.png](motor_dimensions.png)
- [servo_dimensions.png](servo_dimensions.png)
