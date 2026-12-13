# Ackermann Chassis, Motors, Encoders & Steering Servo

## Chassis Specifications
- **Base Plate (`NO. 1`)**: **`2.0 mm` flat stamped metal plate** with mounting holes only (flat plate, no raised steps/ribs). Calibrated against the owner's 2D CAD drawings (`124.5 mm` front datum [was `X_NO2_FRONT` — renamed in round 16 when the stock `NO. 2` plate it was calibrated from was discarded 2026-12-02; the datum value is unchanged], `72.6 mm` front nose width, `58.0 × 25.0 mm` front hole grid, `78.7 mm` mid span, `87.0 mm` `NO. 14` sector standoff span, `48.0 × 88.0 mm` rear motor bulkhead)
- **Upper Plate (`NO. 2`) — DISCARDED 2026-12-02, history only**: Stock acrylic upper deck (`100.0 → 72.6 mm` tapered profile; replaced in AMR v3 by the custom 3D-printed `exo_lower_tub`, retaining `NO. 1` and `NO. 14` sector arms on `NO. 22` brass standoffs, held by `6×` bought `35.0 mm` M3 hex standoffs (`2×` male-female brass + `4×` female-female plastic) for `35.0 mm` effective height). The physical acrylic plate was discarded by Liam 2026-12-02 and removed from CAD; do not build or fit it.
- **Dimensions**: `251 × 182 × 65 mm` (stock rolling chassis; `195.5 mm` overall v3 cleanup exo-cage height)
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
- **Rear Axle (`NO. 8`)**: Two independent `Ø4.0 mm` wheel shafts (one per wheel), from the motor-bracket bearing (`Y = ±49.0 mm`) to the wheel outer face (`Y = ±91.0 mm`) — NOT a single through-axle. The kit is dual-motor independent drive, so a through-axle would lock the wheels together. Each rear motor also carries a stationary `Ø27.5 × 1.6 mm` Hall-encoder PCB (`|Y| = 14.6..16.2`), spinning `Ø20.2 × 3.2 mm` ferrite encoder disc (`|Y| = 9.2..12.4`, `Z = 29.25..49.45 mm`), and spinning `Ø8.0 × 7.2 mm` shaft hub (`|Y| = 6.6..13.8 mm`) — verify before assembly that the `PA2.0-6P` sockets point upward (`+Z`) toward the widened `21.0 × 38.0 mm` tub encoder slot.
- **Motor Position**: `RS365` can centre `(X = 15.12, Z = 39.35 mm)` — axle `Z = 32.5 mm` plus a `6.85 mm` offset (can top is 32.1 mm above `NO. 1` top, caliper-measured by Liam 2026-12-01: can centre `Z = 21.0 + 32.1 − 27.5/2 = 39.35`). The can fits `Z 25.6–53.1 mm` between `NO. 1` top (`21.0 mm`) and the v3 tub floor bottom (`59.0 mm`) — **`5.90 mm`** clearance to the tub floor. The motor pinion is **12T** (tip dia `6.7 mm`), meshing with the **54T** gear (`54/12 = 4.5`) at `16.6 mm` centre distance (measured by Liam 2026-12-02: `33.8 mm` caliper across the meshed pair; standard m0.5 gearing: `16.5 mm` theoretical + `0.1 mm` backlash). **Unmodified stock `NO. 6` brackets:** the stock `NO. 6` brackets hold this factory `16.6 mm` centre distance directly (`~15.12 mm` vs axle `X = 0.0` in CAD); do NOT file or slot the `NO. 6` brackets (the brief Round 18 "+2.91 mm filing" note was a CAD-delta misinterpretation and is removed; re-cut fit-test #9 `fit_test_gear` verifies the `16.6 mm` mesh directly on the stock hardware).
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
- **Additional External Passives & Switch Required**: **`1000 µF / 25 V`** + `1 µF` decoupling capacitors at each `LM18200` driver (`VCC–GND`) and a **`15 A` `E-TEN1021` / `KN3C-101` SPST 2-pin screw-terminal toggle switch** (`Ø12.2 mm` M12 bushing on `+Y` wing `(65.0, +66.0)`, replacing the under-rated stock `KCD11`) must be sourced separately. The **`10 A` inline MINI fuse is REQUIRED** on the 3S positive lead (`(50.2, -59.5)`) — not optional, it is the only over-current protection on the battery lead; the pack's internal BMS is **unverified (assumed, not confirmed)** — do not rely on it (see `docs/WIRING.md`).

| Item | Component | Qty | Notes |
| :--- | :--- | :---: | :--- |
| `NO. 1` | Metal lower chassis plate | 1 | `2.0 mm` flat stamped metal with holes only (`NO. 1` retained unchanged in v2) |
| `NO. 2` | Acrylic upper chassis plate | — (discarded) | DISCARDED 2026-12-02 — thrown away by Liam; replaced by `exo_lower_tub` atop `6×` bought `35.0 mm` M3 standoffs (`2×` male-female brass + `4×` female-female plastic). Do not fit. |
| `NO. 3` | `65 mm` rubber wheels | 4 | Hex-hub type |
| `NO. 4` | Foam bumper | 1 | Front anti-collision bumper |
| `NO. 5` | `RS365` DC motors + encoders | 2 | Includes `PA2.0-6P` Dupont harnesses |
| `NO. 6` | Motor mounting brackets | 2 | Left + right (bracket feet sit between the `(-13, ±44)` and `(35, ±44)` tub standoffs; zero `exo_rear_spacer_35mm` needed) |
| `NO. 7` | `54T` spur gears | 2 | Rear drive gears |
| `NO. 8` | Rear wheel shafts | 2 | `Ø4 mm` |
| `NO. 9` | Flanged bearings (`MF84ZZ`) | 4 | `4 mm` ID × `8 mm` OD |
| `NO. 10` | Hex wheel couplers (`D = 4 mm`) | 2 | `13–4 mm` |
| `NO. 11` | `MG996R` steering servo | 1 | `180°` |
| `NO. 12` | Plastic servo horn | 1 | Mounted pointing upward (`+Z`) |
| `NO. 13` | L-shaped servo brackets | 2 | Bolt `MG996R` horizontally to flat `2 mm` base |
| `NO. 14` | Fan-shaped sector plates | 2 | Front upper kingpin support arms (`87.0 mm` standoff span) |
| `NO. 15` | Ball-joint tie rods | 2 | One long + one short set |
| `NO. 16`–`NO. 32` | Steering knuckles, kingpins, bearings, nuts, `NO. 22`/`NO. 23` brass standoffs (stock `NO. 23` are 30 mm — v3 uses bought 35.0 mm M3 standoffs instead (`2×` male-female brass + `4×` female-female plastic = 35.0 mm effective); the stock 30.0 mm NO. 23 pillars and printed shims are deleted), screws, locknuts, E-clips, cross wrench | — | Complete mechanical assembly & fastener hardware |
| `NO. 33` | Encoder pull-up resistors | 2 | External Hall encoder pull-ups (verify resistance with multimeter; wire to Pico `3V3(OUT)`) |
| `NO. 34` | `KCD11` mini rocker power switch | — (not used) | Replaced in v3.1 by a heavy-duty **`15 A` `E-TEN1021` / `KN3C-101` SPST 2-pin screw-terminal toggle switch** (`Ø12.2 mm` bore at `(65.0, +66.0)` on `+Y` wing of `exo_lower_tub`, eliminating any DIY MOSFET stripboard); the **10 A inline MINI fuse is REQUIRED** at `(50.2, -59.5)` ahead of the switch |

> **Stock-kit switch fit (tight) — HISTORY ONLY, discarded plate:** in the stock kit the `KCD11` body (`13.3 × 8.5 mm`, width confirmed ~8.5 mm by Liam 2026-11-30) clears the `(35, −44)` `NO. 23` standoff by `~0.50 mm`, with that standoff a `4.7 mm` across-flats hex (measured by Liam 2026-11-30, NOT 5.5 mm) installed with a flat facing the switch, and the switch sitting `0.1 mm` toward `+Y` inside its cutout. "Around 8.5 mm" means the gap could be ~0.4 mm if the real body is 8.6 mm — still clear on the stock plate, but that plate was discarded 2026-12-02; do not apply this to the v2 tub-wing switch (27.7 mm from the nearest standoff).

## Diagrams
- [chassis_dimensions_and_specs.jpg](chassis_dimensions_and_specs.jpg)
- [motor_dimensions.png](motor_dimensions.png)
- [servo_dimensions.png](servo_dimensions.png)
