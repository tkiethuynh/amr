# AMR v3.1 — Assembly & Disassembly Procedure

Assembly order for the v3.1 low-profile sculpted exo-cage, derived from the CAD
(`cad/src/`, `cad/README.md`) and synchronized with `urdf/amr_base.urdf.xacro`
(`0.00 mm` frame drift across `laser_frame`, `camera_link`, and `imu_link`).
See also the November 2026 assembly audit
(A-C1/A-C2/A-C3 and the trap analysis this procedure is built on) — the audit
document itself lives outside this repo (author's scratch copy, not checked
in); this procedure carries its conclusions.

## Tools

| Tool | Used for |
| --- | --- |
| M2 driver | Pi Camera V2 screws (4x M2 x 10), Raspberry Pi Pico screws (4x M2 x 4) |
| M2.5 driver | RPLIDAR leg screws (4x M2.5 x 8), Jetson Nano 2GB screws (4x M2.5 x 5) |
| M3 driver (2.5 mm Allen key) | Stack bolts (M3 x 45 / M3 x 40 socket-head cap screws), LM18200 driver screws (8x M3 x 5, left & right), MPU6050 IMU screws (2x M3 x 5), camera-mount-to-deck bolts (4x M3 x 10), RealSense D435i rear screws (2x M3 x 5) |
| 2 mm Allen key | Tub anchor button-head bolts (10x M3, ISO 7380) |
| 5.5 mm spanner | M3 hex nuts under NO.1 (10x: 4 rear tub through-bolts + 6 NO.23 standoff studs) |
| 4.7 mm nut driver | NO.23 hex standoffs (hex outer, 4.7 mm across-flats, measured by Liam 2026-11-30) |
| 14 mm spanner / socket (or needle-nose pliers) | M12 hex nut on `E-TEN1021` `15 A` toggle switch (`+Y` wing `(65.0, +66.0)`) |
| 2.5–3 mm flat / Phillips driver | LM18200 screw terminals & `E-TEN1021` bottom screw lugs |
| Circlip pliers | Rear wheel circlips |
| Side cutters | Zip-ties (STC, XT30, DC5521, fuse holder, battery, bucks) |
| Fuse puller / fingers | 10 A MINI fuse in the -Y wing holder |

### Consumables

| Consumable | Used for |
| --- | --- |
| Silicone thermal pad, 2.0 mm thick (`~65 × 27.7 mm` for Buck #1 + `~43.5 × 21.0 mm` for Buck #2) | **Mandatory** under BOTH Buck #1 (`XH-M249`, raises PCB top `Z = 65.6 mm` above the `3.5 mm` locator rails so the crosswise zip-tie seats flush) and Buck #2 (VOKTTA `LM2596S`, conducts heat into the tub floor instead of insulating VHB foam), step 5 |
| Heatshrink tubing / silicone terminal boots | Insulate the two `16 AWG` screw-lug terminals on the underside of the `E-TEN1021` toggle switch (`Z = 29.5..38.5 mm`) and the upright `1000 µF` electrolytic capacitor bodies on both `QSK3786` drivers |
| Kapton / polyimide tape | FFC: one strip across the ribbon on each side of the +Y cooling slot (step 8; also re-stated in the FFC route note). In v3.1, the `(80, ±43)` Jetson M2.5 nuts/studs clear the `QSK3786` heatsinks (`Z = 97.5 mm`) by **`2.50 mm`** (`Z = 100.0 mm` stud tip), so Kapton heatsink tape is no longer required |
| Side cutters / flush snips | Trim nylon zip-tie tails flush (steps 5, 6, 10) |
| Feeler-gauge set (0.25 / 0.30 / 0.50 mm) | IMU–LMD 0.30 mm, wing-rib–LMD 0.30 mm gap checks (motor-can clearance is `5.90 mm` in v3) |
| 500 g test weight (e.g. a 500 ml water bottle) | Flex test — ≤0.5 mm Pico corner / ≤1.0 mm wing tips under load |

## Stack fasteners (A-C2) — specified 2026-11-30

Both exo-cage stacks are clamped by **M3 socket-head cap screws (ISO 4762,
A2 stainless, 2.5 mm Allen key)** threading into **brass M3 heat-set inserts
(OD 4.2 mm, length 8.0 mm)** pressed into the pillar bases from the underside
of the tub / deck **before** assembly. The inserts are modelled in the CAD
(`cad/src/exo_chassis.py: make_stack_fastener_refs`) and covered by the build's
interference checks; the dia-4.0 mm pockets are cut in the printed parts.

| Stack | Parts clamped | Bolt | Head position / tip | Thread engagement |
| --- | --- | --- | --- | --- |
| Lower | Tub floor 3.0 + lower pillar 40.0 + upper-deck floor 3.0 = **46.0 mm** | **M3 x 45**, qty 4 | Head on upper-deck top Z = 105.0; tip Z = 60.0 | 7.0 mm (insert Z = 59..67); tip stops 1.0 mm inside the insert above the tub bottom (`Z = 59.0`), zero protrusion below tub floor |
| Upper | Crown floor 3.0 + roof pillar 35.5 + upper-deck floor 3.0 = **41.5 mm** | **M3 x 40**, qty 4 | Head on crown top Z = 143.5; tip Z = 103.5 | 6.5 mm (insert Z = 102..110); tip stops 1.5 mm above the insert bottom face inside the insert, no protrusion below the deck |

Bolt positions: lower `(-2.0, +/-48.0)` and `(101.5, +/-45.7)`; upper
`(4.0, +/-55.5)` and `(95.0, +/-55.5)`. Head: dia 5.5 mm, height 3.0 mm.
Insert wall thickness: lower pillar 9.0 x 9.0 mm -> 2.5 mm; roof pillar
8.0 x 8.0 mm -> 2.0 mm. Both fit — no nut-pocket fallback is needed.
Press the inserts in from below with a soldering iron (or a heated
M3 bolt as a pusher) before the tub / deck goes on the robot.

Fit-test first (`fit_test` 11-piece kit in `docs/FIT_TEST.md`): `fit_test_stack` in
`docs/FIT_TEST.md` §8 tests both stack heights (`46.0 mm` / `41.5 mm` total from `Z = 0`)
with standard partially-threaded `ISO 4762` bolts driven upward from `Z = 0` into the
top-pressed inserts (tip recessed `1.0 mm` / `1.5 mm` below tower top).

## Tub anchor fasteners (finding 1) — specified 2026-11-30

The tub is clamped to NO.1 at all 10 stock anchor points with **M3
button-head screws (ISO 7380-1, A2 stainless, 2 mm Allen key)** + **M3
washers (OD 7.0 x 0.5 mm)**, modelled in the CAD
(`cad/src/exo_chassis.py: make_tub_anchor_fastener_refs`) and covered by the
build's interference checks. The shanks pass through modelled dia-3.2 bores
(tub floor, 35 mm spacer, NO.6 bracket foot, NO.1, `exo_no23_shim_8mm`, NO.23 standoff).

| Anchors | Bolt | Into | Head position |
| --- | --- | --- | --- |
| Rear 4 `(-13, +/-44)`, `(35, +/-44)` | **M3 x 45** through-bolt, qty 4 | **M3 hex nut under NO.1** (5.5 mm A/F, 2.4 mm thick, Z = 16.6..19.0); bolt tip Z = 16.0, full 2.4 mm engagement + 0.6 mm protrusion below the nut; tips are the lowest point at 16.0 mm (1.5 mm counterbore in the tub-floor top drops the washer + head so standard M3 x 45 reaches full nut engagement with the 35.0 mm rear spacer) | Washer + head in the 1.5 mm counterbore (dia 7.5 mm) on the tub top, head top Z = 62.65 |
| Mid/front 6 `(59.44, +/-39.35)`, `(95.5, +/-29)`, `(120.5, +/-29)` | **M3 x 16**, qty 6 | Threaded top of the **NO.23 standoff** (4.5 mm engagement; stack is 0.5 washer + 3.0 tub + 8.0 `exo_no23_shim_8mm` spacer = 11.5 mm — standoff seated directly on NO.1, so the stud starts at its base Z 21.0) **+ the standoff's own male M3 stud** down through NO.1 into a **second M3 hex nut under NO.1** (5.5 mm A/F, 2.4 mm thick, stud tip Z = 16.5) — this locks the standoff to NO.1 so it cannot spin when the top bolt is driven (step 6). If the stock NO.23 standoffs are female-female (no male stud), use an **M3 x 8 screw from below** through NO.1 instead (2.0 mm NO.1 + 6.0 mm engagement into the standoff bottom). | Washer + head on tub top, head top Z = 64.15 |

Head + washer stand 2.15 mm above the tub floor at the mid/front anchors
(head top Z = 64.15); at the rear anchors they sit in the 1.5 mm
counterbore, 0.65 mm above the floor (head top Z = 62.65). The LM18200 PCB
bottom is 65.5 mm, so the heads clear the drivers by **1.35 mm**
(mid/front) / **2.85 mm** (rear) — but the PCBs cover the heads, so drive
all 10 bolts **before** fitting the LM18200s (step 7).
Lowest point on the robot is now the rear-bolt tips at **Z = 16.0 mm**
(NO.23 stud tips 16.5 mm; vs 19.0 mm ground clearance elsewhere).

**NO.23 stud-length gate (blind round 13, minor m4 — measure BEFORE assembly):** the `4.5 mm` male-stud length (`TUB_ANCHOR_NO23_STUD_L`, tip Z 16.5) is assumed, never measured. Caliper the real stud on each of the 6 NO.23 standoffs before assembly and record it: stud length ___ mm. If it is `6 mm`, the tip reaches Z 15.0 and becomes the new lowest point, breaking the "lowest point 16.0" claim above — record the new lowest point and check ground clearance. If it is `3 mm`, only ~`1.0 mm` of nut engagement remains — do not rely on it; use the female-female + M3 x 8-from-below fallback already documented in the table above.

**M3 x 40 / M3 x 45 / M3 x 16 shopping totals (v3.1):**
- **`M3 x 45` total = `8` (`4` socket-head ISO 4762 lower-stack bolts + `4` button-head ISO 7380 rear tub through-bolts)** — standard stocked length (ISO 4762/7380 series 35 → 40 → 45; there is no M3 x 38, and M3 x 40 falls 5 mm short on the 35.0 mm rear spacers).
- **`M3 x 40` total = `4`** (`4` socket-head ISO 4762 upper-stack bolts).
- **`M3 x 16` total = `6`** (`6` button-head ISO 7380 mid/front tub bolts passing through `0.5` washer + `3.0` tub floor + `8.0` `exo_no23_shim_8mm` PETG shim into the `NO. 23` standoff tops with `4.5 mm` engagement — do NOT use `M3 x 10`, which cannot reach past the `8.0 mm` shim).
Both left and right LM18200s use identical 4x M3 x 3.5 mm male-female standoffs (`M3 x 6` studs + under-floor M3 hex nuts) + 4x M3 x 5 top screws. Hold the under-NO.1 nuts with the
5.5 mm spanner while tightening from above. All 10 nuts + 6 studs are
modelled in the CAD (`cad/src/exo_chassis.py: make_tub_anchor_fastener_refs`)
and covered by the build's interference checks.

Counterbore floor accepted limit: the 1.5 mm of floor left under each rear counterbore (7–8 layers at 0.20 mm) is accepted as-is — it is loaded in compression under the OD 7.0 washer, hand torque only, backed below by the 35 mm spacer, and the joint is static. Inspect the four counterbore floors for whitening or cracks whenever the tub is lifted; re-torque by hand only (2 mm Allen key, no power driver). The 1.0 mm counterbore alternative was rejected because it would cut rear-bolt nut engagement in the +1.0 mm shim-up fallback from 2.0 to 1.5 mm.

## Electronics fasteners (finding 7) — specified 2026-12-01

All PCB standoffs are **male-female brass threaded standoffs**: the male stud
goes down through the floor hole/slot with a hex nut under the floor, and the
screw from above goes through the PCB into the female top. Lengths are derived
from the modelled standoff heights, the 3.0 mm floors and the PCB thicknesses
(`cad/src/params.py`: `PICO/LMD/IMU/JETSON_FASTENERS`, `LIDAR_LEG_*`,
`CAM_BAY_BOLT_L`, `PICAM_M2_SCREW_L`). The standoffs are modelled as plain
cylinders, and the studs/nuts are modelled as solids too
(`cad/src/electronics.py: _underfloor_stud_nut`) and covered by the build's
interference checks; only the top screws are specified here, not modelled as
solids (a modelled screw shank inside the solid standoff cylinder would be a
false overlap) — the NO.23 studs/nuts are likewise modelled (tub anchors,
above). **Servo mounting screws and RS365 motor-to-bracket screws are NOT in
this table: their sizes are unrecorded — measure them on the hardware first**
(see "Still needed" below); do not guess them.

| Part | Qty | Standoff (male-female brass) | Stud + nut under floor | Top screw (PCB + engagement) |
| --- | --- | --- | --- | --- |
| Raspberry Pi Pico | 4x M2 | M2 x 4.0 mm | M2 x 5 stud through 3.0 mm tub floor + M2 hex nut under floor | **M2 x 4** (1.0 mm PCB + 3.0 mm engagement) |
| Jetson Nano 2GB | 4x M2.5 | M2.5 x 4.0 mm | M2.5 x 5 stud through 3.0 mm deck floor (2.8 mm slot) + M2.5 hex nut under deck | **M2.5 x 5** (1.6 mm PCB + 3.4 mm engagement) |
| MPU6050 IMU | 2x M3 | M3 x 6.0 mm | M3 x 6 stud through 3.0 mm tub floor + M3 hex nut under floor | **M3 x 5** (1.6 mm PCB + 3.4 mm engagement) |
| LM18200 driver (left & right) | 8x M3 (4/side) | M3 x 3.5 mm male-female | M3 x 6 stud through diag slot in tub floor + M3 hex nut under floor | **M3 x 5** (1.6 mm PCB + 3.4 mm engagement) |
| RPLIDAR A1M8-R5 legs | 4x M2.5 | Factory 25.0 mm hex M2.5 standoffs (**photo-confirmed female-female at bottom** — use `4x M2.5 x 8` screws from below crown floor; CAD also checks `M2.5 x 5` stud + nut envelope) | **4x M2.5 x 8 from below crown** (3.0 mm crown floor + 5.0 mm engagement into leg bottom; no nut needed) | **M2.5 x 8** (5.5 mm LiDAR platform + 2.5 mm engagement; total **8x M2.5 x 8** screws for top + bottom) |
| Camera mount -> deck (Pi Cam V2) | 4x M3 | — (mount base flange, 3.0 mm; wall `14.2` half-Y, `11.2` gusset gives `0.66 mm` M2 nut-driver clearance) | **M3 hex nut under deck** | **M3 x 10** (3.0 mm mount base + 3.0 mm deck floor + 2.4 mm nut + 1.6 mm protrusion) |
| Camera mount -> deck (D435i) | 2x M3 | — (rear brace base, 3.0 mm) | **M3 hex nut under deck** | **M3 x 10** (same stack as above) |
| Pi Camera V2 -> mount | 4x M2 | 3.0 mm M2 standoffs (horizontal) | **M2 hex nut behind the mount wall** | **M2 x 10** (1.2 mm PCB + 3.0 mm standoff + 3.0 mm wall + 1.6 mm nut + 1.2 mm protrusion) |
| RealSense D435i rear brace | 2x M3 | — (**NO washer** — keep full `2.0 mm` max engagement headroom) | No nut — thread is in the camera body (Intel D400 datasheet Fig. 10-9: M3, 45.0 mm apart, max insertion 3.0 mm; still hand-test before fitting) | **M3 x 5** (3.0 mm brace wall + 2.0 mm engagement, 1.0 mm inside the 3.0 mm max; no washer) |
| RealSense D435i tripod | 1x 1/4"-20 | — | No nut — thread is in the camera body | **Length <= 3.0 mm stack + measured socket depth (12.0 mm max at the provisional 9.0 mm depth)** — measure the socket depth first; the old 6.0 mm stack was wrong (mount base does not reach the tripod hole) |
| MG996R servo | — | — | — | **TBD — measure the servo mounting screw size on the hardware** |
| RS365 motor -> NO.6 bracket | — | — | — | **TBD — measure the motor-to-bracket screw size on the hardware** (bracket wall is 4.0 mm; not modelled) |

Notes: in v3.1, the 4x Jetson `(80, +/-43)` M2.5 hex nuts (`5.0 mm` A/F, `2.0 mm` thick, `Z = 100.0..102.0`) and `M2.5 x 5` studs (`JETSON_STUD_L`, tip `Z = 100.0`) are modelled in CAD (`cad/src/electronics.py: make_jetson_nano_2gb`, guarded as `Jetson_nut_to_LMD_heatsink_Z` and `Jetson_stud_to_LMD_heatsink_Z` in `cad/src/build_all.py`) and clear the `Z = 97.5 mm` `QSK3786` heatsinks by **`2.50 mm`** (standard `6.0 mm` studs also clear by `1.50 mm`, though `M2.5 x 5` remains preferred).
The IMU + BOTH LEFT & RIGHT LMD stud tips (`Z = 56.0 mm`) clear the servo top (`42.5 mm`) by **`13.5 mm`**
and the battery top (`43.0 mm`) by **`13.0 mm`**, and clear all `-Y` and `+Y` wing parts cleanly
(`1.22 mm` east of rear right-LMD nut, `2.92 mm` XT30 east of front right-LMD nut, `9.52 mm` / `4.52 mm` clear of `+Y` `E-TEN1021` body).

RPLIDAR legs (photo-confirmed on Liam's unit 2026-11-30): the bottom ends of the 4 black `25.0 mm` hex standoffs have **internal `M2.5` female threads** (no male studs), so fasten the legs to the crown using **4x `M2.5 x 8` screws driven upward from below the `3.0 mm` crown floor** (plus **4x `M2.5 x 8` screws from above** through the `5.5 mm` LiDAR platform — **8x `M2.5 x 8` total**, no under-crown M2.5 nuts required). CAD still keeps the `M2.5 x 5` stud + nut under-crown keepout (`cad/src/electronics.py: make_rplidar_a1m8`) so either hardware variant is clearance-verified; confirm smooth `Ø2.7 mm` pass-through on `fit_test_lidar_legs` (#5).

## Pre-power sign-off checklist (findings 8/9) — ★ complete BEFORE the first powered run

Do **not** connect the battery — not even for a "quick test" — until every row
below is ticked and the readings are written in. This checklist is the only
protection for the unverified items below: there is no interlock or
second chance once battery voltage is applied; the only over-current
protection is the 10 A fuse on the battery lead, which protects the
lead/wiring only — not a substitute for a BMS. Copy the readings into
`docs/WIRING.md` as well.

| # | Check | Exact procedure | Expected reading / pass | Result |
| --- | --- | --- | --- | --- |
| 1 | QSK3786 **+5V meter confirmation**, left driver | Power the driver from `VCC` only, motor disconnected, Pico not connected. Multimeter (DC volts) from the `+5V` header pin to `GND`. | **DONE 2026-12-01 by Liam — `~0 V` = input, meter-confirmed:** feed it Buck #1 5 V (NOT the Pico). (Had it read `~5 V` it would have been an output — STOP, do not wire.) | L: ~0 V → INPUT (done 2026-12-01) |
| 2 | QSK3786 **+5V meter confirmation**, right driver | Same as #1 on the right driver. | Same as #1 (`~0 V` = input). | R: ~0 V → INPUT (done 2026-12-01, same as #1) |
| 3 | QSK3786 **header-order continuity**, both drivers | Driver unpowered. Multimeter continuity (beep / `<1 Ω`) from each header pin to the `LMD18200` IC pin: `DIR` → 3, `BRAKE` → 4, `PWM` → 5, `GND` → 7. | All four beep on both drivers. A pin that does not beep to its IC pin means the confirmed order is wrong for that board — stop and trace the silkscreen. | L: pass / fail; R: pass / fail |
| 4 | **`E-TEN1021` `15 A` toggle switch + VOKTTA `LM2596S` `5.00 V` pre-adjustment (MANDATORY BEFORE SERVO)** | **(a) Buck #2 (`LM2596S`) unloaded first:** with `MG996R` servo **DISCONNECTED** from `OUT+/OUT-`, apply `12 V` to `IN+/IN-` and turn the blue multiturn trimpot screw `15–20` turns CCW until multimeter reads **`5.00 V` (`4.95–5.10 V`)** (ships near `12 V` passthrough, which destroys the `4.5–6 V` servo!); lock screw with a dab of nail polish. Also verify Buck #1 (`XH-M249`) fixed output reads **`5.0–5.2 V`** before connecting Jetson `J2`. **(b) Switch check:** with battery connected through the `10 A` MINI fuse, meter `12 V` spine to `GND` with `E-TEN1021` `OFF` (`0 V`) and `ON` (full pack voltage, cool tight screw lugs). | Buck #2 = `5.00 V` (`4.95–5.10 V`), Buck #1 = `5.0–5.2 V`, `E-TEN1021` cleanly isolates `12 V` spine at `0 V` when OFF and delivers full pack voltage when ON. | OPEN — measure & record: Buck #2 ___ V; Buck #1 ___ V; Switch OFF/ON: ___ / ___ V |
| 5 | **QSK3786 +5V search** | Web search 2026-12-01: no QSK3786 module datasheet or listing exists (only the TI `LMD18200` IC datasheet, `SNVS091F`). Photo evidence 2026-12-01: the controller board feeds `+5V` via ribbon cable. | No source to cite — the meter test (#1–#2, DONE 2026-12-01) + header continuity (#3) stand in place of a datasheet. | Noted |
| 6 | **Battery internal BMS — existence + discharge rating** | Check the pack label / vendor spec for an internal BMS (do not puncture cells); record its continuous / peak discharge rating. | BMS confirmed with rating: `___ A` continuous / `___ A` peak, at/above expected stall current. If **no BMS can be confirmed**, treat the pack as unprotected: the 10 A fuse protects the lead only, so do not rely on a BMS for over-current protection. | BMS: yes / unconfirmed; rating: ___ A |
| 7 | **QSK3786 `+5V` back-feed into Pico GPIOs (blind round 13, AGY C3) — MANDATORY, OPEN** | Pico DISCONNECTED (USB unplugged, Pico unpowered). Power Buck #1 and apply its 5 V to each `QSK3786` `+5V` pin (driver `VCC` unpowered, motor disconnected). Multimeter (DC volts) from each `DIR`, `BRAKE`, `PWM` header pin to `GND`, both drivers. | Every pin reads `≤ 3.3 V` (ideally `~0 V` — the header pins must not be pulled up to 5 V by the driver's onboard bias/pull-ups). If ANY pin reads `> 3.3 V`: STOP — do not connect the Pico. Fit 3.3 V↔5 V level shifters (or series Schottky-diode protection) on `DIR`/`BRAKE`/`PWM`, or verify whether the `+5V` logic supply can run on 3.3 V instead (Pico `3.3 V` > `LMD18200 VIH 2.0 V`, so 3.3 V logic is valid at the IC level if the board's bias network allows it) — then re-measure. A pin above 3.3 V will damage the RP2040 (abs max `IOVDD + 0.5 V`, `0.5 V` unpowered) or back-power it. | OPEN — Liam to measure. L: DIR ___ V / BRAKE ___ V / PWM ___ V; R: DIR ___ V / BRAKE ___ V / PWM ___ V |
| 8 | **LMD18200 UVLO bench test + pack BMS rating (blind round 13, AGY C7) — OPEN** | Bench supply (or the pack through a metered load): run one `QSK3786` under load and lower `VS` from `12.6 V` toward `10.0 V`; record the voltage where the driver cuts out (UVLO threshold, TI spec `9–11 V`). Check the pack label/vendor spec for its BMS continuous/peak discharge rating vs the `~9 A` worst-case peak. | UVLO threshold recorded: `___ V`; BMS rating `___ A` continuous / `___ A` peak, at/above the expected stall current. Do NOT change the pack to 4S in this round — that is Liam's decision. | OPEN — Liam to measure |
| 9 | **J2 budget brownout watch (blind round 13, minor m8)** | On first power, run the Jetson under load — T2U transmitting + Pi Cam streaming — and watch for brownout / reboot / under-voltage warnings. | No brownout: `J2` peaks at `2.65–2.85 A` vs the `3.0 A` limit, only `0.15 A` headroom. If brownout appears, fall back to the powered USB hub (see `docs/WIRING.md` §1) — do not go back through `J2`. | OPEN — first-power watch |
| 10 | **QSK3786 `10 nF` bootstrap capacitors & Pico `1N5819` Schottky (`J6` UART mode)** | Visually/meter-verify `10 nF` bootstrap caps exist between `LMD18200T` IC pins `1–2` and `10–11` on both drivers (required for `20 kHz` PWM per TI `SNVS091F` p. 11 / `AN-694` p. 7). If running Pico on `J6` UART, verify `1N5819` Schottky diode polarity from Buck #1 `5 V` → Pico `VSYS` (Pin 39, cathode band toward `VSYS`) and disable `nvgetty` (`sudo systemctl stop nvgetty && sudo systemctl disable nvgetty`). | Both drivers have `10 nF` bootstrap caps on pins 1–2 & 10–11; Pico `VSYS` reads `~4.7–4.9 V` powered from Buck #1 and `0 V` back-feed to Buck #1 when Pico USB is plugged in with battery OFF. | OPEN — verify before first powered run |

**What goes wrong if this is skipped:** tying Buck #1 5 V to a `+5V` pin that had not been meter-confirmed could have damaged the driver's regulator and the buck if the
photo evidence had been wrong for that board — the meter test is DONE 2026-12-01 (`~0 V` = input), so that risk is closed; a swapped `GND`/`PWM` wire can put
battery voltage on a Pico GPIO or short the driver logic supply; **connecting the `MG996R` servo before pre-adjusting the VOKTTA `LM2596S` trimpot down to `5.00 V` (row 4) sends `~12 V` directly into the `4.5–6 V` servo and burns out its control PCB immediately**. If any `DIR`/`BRAKE`/`PWM` pin is pulled above 3.3 V
by the driver's `+5V` supply (row 7, OPEN), connecting the Pico will damage
the RP2040 or back-power it. An assumed-but-absent BMS leaves
no over-current protection at all beyond the 10 A fuse. Any of these can destroy
the driver board, the servo, or the Pico.

Sign-off: all ten rows pass. Initials: ___ Date: ___

The old "QSK3786 +5V pre-power gate (finding 7)" is superseded by this
checklist — same two driver checks, plus the `E-TEN1021` + `LM2596S` `5.00 V` gate (row 4), the +5V
back-feed gate (row 7, OPEN), the UVLO bench gate (row 8, OPEN), and the J2 brownout watch (row 9, OPEN), and the
sign-off.

## 10 A fuse holder (A-C1) — moved to the -Y wing 2026-11-30

The 10 A inline blade fuse (MINI, red) used to sit on the XT30 lead under the
solid tub floor, unreachable without lifting the tub. It now sits in a holder
under the **-Y wing at (50.2, -59.5)** (`1.22 mm` east of the rear right-LMD nut), on the battery + lead between the XT30
`(76.0, -48.0)` and the `+Y` wing `E-TEN1021` `15 A` toggle switch `(65.0, +66.0)` (`KCD11` is
not used), zip-tied through the four floor slots at
`(44.5, -63.0)` / `(53.4, -63.0)` / `(44.5, -69.0)` / `(53.4, -69.0)` — centered on the `16 × 25 mm`
holder footprint.
Holder envelope 16 (X) x 25 (Y) x 14 (Z) mm, Z = 45.0..59.0 (top flush with the tub floor),
outer face Y = -72.0, **2.50 mm** inside the wing edge (Y = -74.5). **Cap faces down (-Z): open
it from below and pull the fuse without lifting the tub.** The fuse is a **10 A MINI, body 16.5 x 10.8 mm (Littelfuse 0297010)** — ATO was superseded blind round 6, 2026-12-01 (the 19.1 mm ATO fuse could not fit this envelope). The holder is a
REFERENCE envelope, not caliper-measured — confirm the bought holder fits the
16 x 25 mm footprint before printing the tub (see "Still needed" below).

## Assembly order (12 steps)

**★ = must-not-reorder.** Do the ★ steps in exactly this order or the part
gets trapped under a floor/deck that has to come off again.

1. **Build the stock chassis** (NO.1–NO.33 per `docs/chassis/README.md`; stock `NO. 34` `KCD11` is not used):
   base plate, motor brackets, motors, gears, wheels, steering, servo,
   battery tray. Leave the battery leads and the XT30 loose for step 3.
   **Pre-print RS365 motor clocking check:** confirm both `RS365` end-cap `PA2.0-6P` Hall encoder sockets point **upward (`+Z`)** toward the tub floor slot (`EXO_TUB_ENCODER_SLOT`), and verify clear space around the spinning `Ø20.2 × 3.2 mm` ferrite encoder discs (`|Y| = 9.2..12.4`, `Z = 29.25..49.45`) and `Ø8.0 mm` hubs before locking down the `NO. 6` motor brackets.
2. **Trim the servo before the tub goes on (recommended, not ★).** With the servo powered from
   the Pico, find the true centre pulse (`SERVO_CENTER_US`, nominal 1500 µs)
   by stepping 10 µs at a time until the steering is exactly straight, then
   fit the horn on the correct spline (25 teeth, 14.4° per tooth). Record the
   measured centre in the firmware and in `docs/WIRING.md`. Correction to the
   old text (finding 19): the horn (X 126.75–129.25, spline X = 128.0) sits
   0.25 mm AHEAD of the tub nose (X_max = 126.5) and 10.50 mm BELOW the floor
   (horn tip Z = 48.5 vs tub floor bottom Z = 59.0). A re-trim after the tub is on is reachable
   from the front, not a near-full teardown. Trimming first is still
   recommended (the servo body itself is under the tub).
3. **★ Position the battery, XT30 and fuse-holder lead before the tub goes on —
   position only, do NOT zip-tie anything yet.** Battery in its pocket (X ∈ [29.2, 84.2] — round 18 fix-up, +2.1 mm east; leads
   exiting -Y at front-right), XT30 mated pair placed at
   `(76.0, -48.0)`, fuse holder placed under the -Y wing (see above). Leave the
   leads loose. Only the **battery** cannot be fitted afterwards: it is 70 mm
   wide (Y ±35) and the (59.44, -39.35) NO.23 standoff blocks its slide-in
   path from the -Y side once the tub is on.

   **Tight-clearance warning:** the confirmed `55.0 mm` wide pack sits between the motor cans (west) and the servo (east) with `0.63 mm` total slack — west face `0.33 mm` clear of the can equator (can eastmost X 28.87 at Z 39.35), east face `0.30 mm` clear of the servo west face (84.5). Lower the pack **straight down** onto NO.1; do NOT slide it west during insertion (the west face must clear the full can profile all the way down) and do NOT push it east against the servo. Check both gaps on hardware before the tub goes on. The XT30 and the fuse holder
   **can** be zip-tied afterwards — the XT30 sits in the open -Y side gap
   (38 mm: NO.1 top 21.0 → tub bottom 59.0) and the fuse holder is reachable
   from below with its cap down — so tie them at step 6, after the tub is
   seated.

   **Under-wing part check (before tub goes on):** confirm the real bought inline MINI fuse holder fits the modelled `16 × 25 × 14 mm` envelope (`Z 45..59`) and the mated `XT30` pair fits its `10.2 × 20.0 × 5.2 mm` envelope (`Z 53.8..59.0`) against the tub's `-Y` wing slots on arrival (`docs/WIRING.md` §1); record the real fuse holder X/Y: ___ × ___ mm, and mated XT30 pair X/Y: ___ × ___ mm.
4. **Fit the anchors**: 4x printable `exo_rear_spacer_35mm` (`35.0 mm`) spacers on the rear motor brackets (`Z 24 → 59`)
   and 6x stock NO.23 30 mm hex standoffs seated directly on NO.1 with **`6x exo_no23_shim_8mm` (`OD 7.0 × ID 3.2 × 8.0 mm` PETG shim spacers)** ABOVE them, under the tub floor (`38.0 mm` effective — no 38 mm standoff purchase; never put shims under the standoffs or the male studs detach from NO.1) on the mid/outboard + front bulkhead holes.
   **★ Standoff orientation (finding 20, revised round 17): install each of the SIX
   mid/front NO.23 standoffs — `(59.44, ±39.35)`, `(95.5, ±29)`, `(120.5, ±29)`
   — with a hex FLAT facing ±Y (flat normal to Y).** The CAD models the
   standoffs flat-normal-to-Y, so the model matches this install orientation;
   keep the flat-facing install for all six. (History: the old text named a
   `(35, -44)` standoff next to the switch — that position was REMOVED in
   round 16 and now holds a printed 35 mm rear spacer; installing a standoff
   there would overlap the spacer. The 0.50 mm switch-to-
   standoff gap was the discarded stock NO.2 plate's geometry
   — plate discarded 2026-12-02, round 16; in v3.1 the `E-TEN1021` switch sits on
   the `+Y` wing at `(65.0, +66.0)`, >25 mm from the nearest standoff.) Push each standoff's **male M3 stud down through its NO.1 hole**, fit an
   **M3 hex nut underneath** (5.5 mm A/F, 2.4 mm thick) and tighten it with
   the 5.5 mm spanner while holding the hex with the 4.7 mm nut driver — the
   standoff is now locked to NO.1 and will not spin when the M3 x 16 top bolt
   is driven at step 6. (If the stock NO.23 standoffs are female-female, use
   an M3 x 8 screw from below through NO.1 instead — see tub anchors above.)
5. **Pre-wire the tub WITHOUT the LM18200s** before it goes on:
   - **Mount the `+Y` `E-TEN1021` / `KN3C-101` `15 A` toggle switch (`(65.0, +66.0)`) FIRST (before the left `LM18200` goes on):** thread the `M12 × 0.75` bushing up from below through the `Ø12.2 mm` bore at `(65.0, +66.0)` with the `29.0 mm` switch body aligned along `X`, and tighten the top `14.0 mm` A/F hex nut inside the boxed `22.0 mm` wrench bay (`X ∈ [54.0, 76.0]`, `0.80 mm` outboard of `LMD_LEFT` in plan — tighten BEFORE fitting `LMD_LEFT`, which overhangs a `14 mm` socket). Clamp the two `16 AWG` `12 V` trunk leads (`IN` from the `10 A` MINI fuse onto the west screw lug `X = 56.0`; `OUT` toward the spine onto the east screw lug `X = 74.0`) under the bottom screw terminals and seal both live lugs with **molded silicone terminal boots or liquid electrical tape**.
   - **Fit Buck #1 (`XH-M249`, `(52.5, 8.15)`):** place the **mandatory `2.0 mm` silicone pad** (`65 × 27.7 mm`) inside the `3.5 mm`-tall 4-sided locator rails, drop the `XH-M249` straight in from above (output **west** using the `-Y` **2-pin `5 V` screw terminal** exiting cleanly between the two `PA2.0-6P` encoder plugs — **never use a straight USB-A plug**; `12 V` screw-terminal input **east**; verify on your physical `XH-M249` before wiring — do NOT flip `180°` without updating CAD, as flipping puts the `12 V` terminal across `BUCK1_ZIP_X = 30.0`; if your batch has `OUT` on `+Y`, solder `5 V` leads off underside pads or use angled ferrules into `Y ∈ [-5.85, +5.85]`), and secure it with **1 crosswise nylon zip-tie along `Y` at `X = 30.0 mm`** through slots `[(30.0, -7.95), (30.0, +24.25)]` (locking head north under tub). Wire the Jetson `J2` USB-C pigtail and **`1N5819` Schottky → Pico `VSYS` (Pin 39)** feed from the 2-pin `5 V` output terminal.
   - **Pre-adjust & fit Buck #2 (VOKTTA `LM2596S`, `(113.5, 2.5)`):** **BEFORE connecting the servo**, power `IN+/IN-` with `12 V` on the bench and dial the blue multiturn trimpot CCW until a multimeter reads **`5.00 V`** (checklist row 4!). Solder `20 AWG` input leads (`IN+/IN-`, north end) and servo output leads (`OUT+/OUT-`, south end), drop the `43.5 × 21.0 mm` board onto its **mandatory `2.0 mm` silicone thermal pad** inside its **true 4-sided `3.5 mm`-tall locator rails** (`west`, `south`, `NW`, `NE`, and flush `2.0 mm` `east` on the `126.5 mm` nose), and secure with **1 crosswise zip-tie along `X` at `Y = -7.2 mm`** across the cool encapsulated `CD127` `470` inductor (optional Kapton strip on ferrite; dropping through `EXO_TUB_FRONT_SLOT` at `X = 99.0..100.2` and wrapping around the flush `X = 126.5 mm` east nose edge — near board COM for zero seesaw, `10.4 mm` off the hot `LM2596S` IC so a stick-on heatsink fits freely, `0.70 mm` south of the `3296W` trimpot, `0.95 mm` north of `cap_out`, and `>28 mm` clear of `IN+/IN-` solder pads).
   - Fit the Pico, IMU, and `-Y` `DC5521` charge jack (`(64.5, -74.0)`, slots `(59.0/-66.5, 70.0/-66.5)`) to the tub floor, and tighten both **left & right LM18200 + IMU M3 studs and under-floor hex nuts** on the bench now. Dress motor and encoder leads through the widened `21.0 × 38.0 mm` encoder slot (`(11.5, 0.0)`) and **front slot `(95.5, 0.0)`** (`docs/WIRING.md`).

   **Zip-tie locking-head orientation table (`make_ziptie_keepouts_dict()` — 6 zip-tied components / 7 ties total):** place every nylon locking head (`~4.4 × 4.4 × 4.5 mm`) strictly on the side/height below so it never touches a PCB, wing edge, or spinning encoder disc:

   | Tie | Floor / Crown Slots | Strap Top (`Z`) | Locking-Head Placement |
   | --- | --- | --- | --- |
   | `DC5521` jack | `(59.0, -66.5)` / `(70.0, -66.5)` | `62.05..63.25 mm` | Under wing, `-Z` (`Z 43.8..48.3`) |
   | `10 A` MINI fuse (×2: west & east) | `(44.5, -63.0)` / `(44.5, -69.0)` & `(53.4, -63.0)` / `(53.4, -69.0)` | `62.05..63.25 mm` | Under wing, `-Z` (`Z 40.3..44.8`) |
   | `XT30` discharge | `(69.5, -48.0)` / `(82.3, -48.0)` | `62.05..63.25 mm` | East under tub (`X 81.5..85.9`, `Z 54.0..58.5`) |
   | `Buck #1 (XH-M249)` | `(30.0, -7.95)` / `(30.0, +24.25)` | `72.65..73.85 mm` | North under tub (`Y 22.1..26.5`, `Z 54.0..58.5`), crosswise strap along `Y` at `X = 30.0` |
   | `Buck #2` (VOKTTA `LM2596S`) | `EXO_TUB_FRONT_SLOT` (`X 99.0..100.2`) + east nose edge `(126.5, -7.2)` | `72.85..74.05 mm` | Under tub nose (`X 112.0..116.4, Y -9.4..-5.0, Z 54.0..58.5`), crosswise strap along `X` at `Y = -7.2` across `CD127` inductor |
   | `Slamtec STC` (step 10) | `(13.0, 27.5)` / `(13.0, 50.9)` | `147.55..148.75 mm` | North under crown (`Y 48.7..53.1`, `Z 135.8..140.3`) |

   **Buck #1 (`XH-M249`) install (v3.1 4-sided rails + crosswise zip-tie):** drop the `XH-M249` straight down onto its **mandatory `2.0 mm` silicone pad** inside the `3.5 mm`-tall 4-sided locator rails (`Z = 62.0..65.5 mm`) and secure it with **1 crosswise nylon zip-tie along `Y` at `X = 30.0 mm`** through `[(30.0, -7.95), (30.0, +24.25)]` — clear of the `7.5 mm` output screw terminal and input barrel/screw block. Verify both Buck #1 and Buck #2 fits first on the `fit_test_bucks` coupon (`docs/FIT_TEST.md` §2).

   Dress the trunk cables now
   (blind round 4, Major 10 — full routes in `docs/WIRING.md`, envelopes in
   `cad/src/electronics.py: make_trunk_cables`): Buck #1 output west under
   the tub void toward the deck rear slot (to Jetson J2, finished at step 8);
   Buck #2 output south from its south face (`Y -26.8..-20.0`), west on the tub top (`Y -26.8..-24.0`) and north (`X 97.0..98.8`, dressing the 3-wire servo ribbon flat/on-edge beside `zt_buck2_slot_drop` at `X 99.0..100.2`) to the front slot, down the front slot and west under
   the tub to the servo (last 50 mm dressed by hand down the servo west
   face); Pico USB lead north out of the Pico Micro-USB — the +Y Pico rib
   sits clear of any 18–28 mm plug — east under the deck and up the
   rear slot `(to J9 if using USB, or terminate J6 UART GP0/GP1/GND -> Jetson J6 pins 8/10/6 — recommended)`; IMU I2C lead west over Buck #1
   (`X 85.5..87.75` rise, `Z 80.5..83.5` over Buck #1) to the Pico east header, GP16/GP17 (last 25 mm
   dressed by hand). Dress the 12 V distribution now (`docs/WIRING.md`, `cad/src/electronics.py: make_power_distribution_12v`): battery pigtails to the XT30 `(76.0, -48.0)`, XT30 `-Y` exit → drop & west under DC5521 (`Z 43..47`) → `10 A` MINI fuse holder `(50.2, -59.5)` → north across battery (`X 46.7..50.7, Y -47.0..+58.1, Z 45.5..49.0`, `2.5 mm` over battery, `1.0 mm` under motor-wire centreline) → `+Y` `E-TEN1021` west screw lug (`X = 56.0`) at `(65.0, +66.0)` → switched `+12 V` from east screw lug (`X = 74.0`) → south under left `QSK3786` & east over battery/servo (`Z 45.5..49.0`) → `+Y` front-slot riser (`X 91..94, Y +3.5..+6.5`) → tub-top spine (`X 92..97`, `Z 66.5..69.0`). Leave spine ends loose with service slack for driver/buck terminations at step 7. The LM18200s go on at step 7 — their PCBs cover the
   tub anchor heads (step 6) and the top M12 nut of `E-TEN1021`, so they must not be fitted yet.

6. **★ Bolt the tub down**: place the **`6x exo_no23_shim_8mm` (`OD 7.0 × ID 3.2 × 8.0 mm` PETG spacers)** atop the six NO. 23 standoffs. Then drive 10x **M3 button-head (ISO 7380) + M3 washers**
   through the tub-floor anchor holes — 4x **M3 x 45** through-bolts at the
   rear bulkhead points (hold the M3 hex nuts under NO.1 with the 5.5 mm
   spanner) and 6x **M3 x 16** through the shim spacers into the tops of the NO.23 standoffs (4.5 mm engagement). Head +
   washer stand 2.15 mm above the floor at the mid/front anchors (head top Z = 64.15, 1.35 mm below the LM18200 PCB bottoms); the rear heads sit in the 1.5 mm counterbore (head top Z = 62.65, 2.85 mm clear). The lower stack bolts at step 9 are a
   separate set. **Rear-spacer torque care:** the 4 rear spacers are `35.0 mm` tall, **`6.0 × 8.0 mm` rounded stadium** PETG columns (`R 2.8 mm`, thickened `2.4 mm` Y-walls around the `Ø3.2 mm` bore) sitting flush (`0.00 mm`) on `6.0 × 9.0 × 1.0 mm` pads on the `NO.6` bracket feet — snug the M3 x 45 rear bolts by hand and do not over-torque: a crushed spacer shortens the stack and tilts the tub. **Post-routing hand-spin test (with tub seated & before locking the deck):** terminate the motor wires along `Z = 50.0..52.5 mm` above the spinning `Ø20.2 mm` ferrite discs, then **spin both rear wheels by hand** while inspecting under the rear bay to confirm the motor leads clear the spinning ferrite discs and `Ø8.0 mm` hubs (`16 AWG` `12 V` trunk stays completely forward of the motors over the battery). **Then, with the tub seated, zip-tie the XT30** through the
   tub-floor slots at `(69.5, -48.0)` / `(82.3, -48.0)` **and the fuse holder**
   through its wing slots (`(44.5, -63.0)` / `(53.4, -63.0)` / `(44.5, -69.0)` / `(53.4, -69.0)`), working from the open -Y side (no need to lift
   the tub). The XT30, fuse holder, and DC5521 jack all seat
   FLAT against the tub floor (`Z = 59.0`) — pull the ties snug until they touch, no gap.
7. **★ Fit both LM18200s now**: **both left & right drivers** bolt identically from above using **4x M3 x 5** screws each into the pre-fitted M3 x 3.5 mm male-female standoff tops (under-floor M3 hex nuts tightened at step 5 clear all `-Y` wing hardware cleanly). Mounting screws from above are blocked by the upper deck once it is seated, and the PCBs cover the anchor heads just driven, so fit the drivers now — then wire the motor + encoder leads. (In v3, the `(80, ±43)` Jetson M2.5 nuts/studs clear the `Z = 97.5 mm` `QSK3786` heatsinks by `2.50 mm`, so Kapton heatsink tape is no longer required.) **Mounting orientation — the boards are NOT rotation-symmetric, do not install one flipped 180°.** The mounting slots are 180° symmetric, so a flipped board still bolts down but reverses the header order. Fit each driver exactly as modelled: **IN header on the west (−X, tub-centre) side, OUT screw terminal on the east (+X, nose) side; the 7-fin heatsink toward +Y on BOTH drivers** (left driver `(62.5, +40.5)`: heatsink toward +Y, outboard; right driver `(62.5, −40.5)`: heatsink toward +Y, inboard, facing the centreline) **and the front electrolytic capacitor toward −Y on both drivers** (outboard on the right driver). Check before tightening: on both drivers the `+5V` header pin is at the +Y end of the header — in both cases the header reads `+5V / GND / DIR / BRAKE / PWM` from +Y to −Y. If the `+5V` pin is at the −Y end or the header is on the east side, the board is flipped — turn it around. Terminate the 12 V distribution (blind round 5, Major M5 — gauges in `docs/WIRING.md`): spine → each `QSK3786` `VCC` terminal (`(85.5, +48.12 / -32.88)`, 18 AWG, `VCC`/`GND` only — never across `M1−`/`M1+`), spine → Buck #1 east face (18 AWG) and → Buck #2 north face (20 AWG, over the top of Buck #2 — dress the two leads flat side by side through the 3.2 mm over-lane (Y −5.4..−2.2, 0.5 mm clear of the Buck #2 module top, 0.9 mm clear of its coil, 2.3 mm clear of the `IMU` I2C rise — the rise moved south in round 6)). Fit the add-on decoupling at each driver (blind round 5, minor m8): solder the **1000 µF / 25 V** electrolytic across the `VCC`/`GND` screws and the **1 µF** ceramic beside the terminal (modelled positions in `cad/src/electronics.py: make_lmd18200_driver`). Round 13, AGY C8: the electrolytic stands **upright** on the PCB top between the IN header and the IC (offset −17.0 / −0.5 mm from the driver centre — 2.0 mm clear of the IC, 2.7 mm clear of the IN header, 0.5 mm clear of the heatsink base), **heatshrink sleeve over the body**, with short 18 AWG flyleads dressed flat along the PCB top (south of the IC, north of the onboard electrolytic/resistors) to the `VCC`/`GND` screws — it must NOT lie on the OUT terminal heads (the old mounting blocked all 4 screws and risked a short across the live screw heads). All four OUT screws must stay screwdriver-accessible after the cap is fitted — check with a screwdriver before closing up. Do not use acid-cure silicone anywhere near the cap (see `docs/ARCHITECTURE.md` §4). Before terminating, run the buck output-end check in `docs/WIRING.md` (verify which end of each bought buck is input vs output). The drivers cannot be
   re-seated without the deck off, so **centre each driver in its 45°
   diagonal mounting slots before tightening** — the slots allow ~3.8 mm
   of travel along the slot (≈2.7 mm in Y), so a driver pushed outboard
   closes the 0.30 mm gaps: 0.30 mm to the wing rib on the right driver
   (real Z overlap — see the wing-rib–LMD check below) and 0.30 mm to
   the IMU on the same side. Set each driver so its slot screws sit
   mid-travel with clearance on both sides, then tighten them now. **Do not connect the
   battery yet — the pre-power sign-off checklist above must be signed first**
   (QSK3786 +5V meter confirmation DONE 2026-12-01 + header continuity still to verify; `E-TEN1021` & `LM2596S` `5.00 V` pre-adjustment row 4 + back-feed gate row 7 + UVLO bench gate row 8 + J2 brownout watch row 9 all OPEN — sign the checklist first); only then
   connect the battery and run the first powered motor test.
8. **Pre-load the upper deck**: Jetson Nano 2GB, Archer T2U Plus (in **J10
   upper** — recommended primary layout uses **`J9` USB 3.0** for `STC`/LiDAR and **`J6` UART** for Pico; leave `J10` lower empty unless fitting a verified slim down-angle adapter),
   camera mount + Pi Camera V2 (or D435i mount) fitted to the deck; FFC
   routed over the deck and under the Jetson carrier to J5 (contacts face
   inward toward the Nano module, blue tape out — see `docs/WIRING.md` §3).
   **Tape the FFC to the deck where it crosses the +Y cooling slot** (north
   run X 60.5..75.5 over the slot X 40..76, Y 7..33): one strip of Kapton /
   polyimide tape across the ribbon on each side of the slot, so the ~26 mm
   span of 0.4 mm ribbon cannot sag onto the LMD heatsinks 6.5 mm below it.
   Finish the trunk cables on the deck top (step 5 started them below): J2
   lead east on the deck (0.5 mm below the STC cable run), south east of
   the rear slot to Y −34, east and up into J2; for the **recommended `J6` UART** link, plug Pico `GP0`/`GP1`/`GND` into `J6` pins 10/8/6 (`/dev/ttyTHS1`), or if keeping Pico on `J9` USB, route its lead north at X 2.5..6.0 (bridging the rear slot — tape it to the deck), east at Y 20..24 and up into `J9`.
   The Pico front screws sit 0.2 mm under the deck edge once seated — do not
   plan to reach them afterwards.
9. **Seat the deck and drive the lower stack bolts**: 4x **M3 x 45** through
   the deck floor and the lower pillars into the brass inserts in the pillar
   bases. Torque gently — PETG threads are brass inserts, not steel; snug,
   then 1/4 turn.
10. **Pre-load the crown**: RPLIDAR legs and STC-A0317-R01 adapter fitted to
    the crown. Do **not** seat the LiDAR yet — its 7-pin harness is mated at
    step 12, before seating.
11. **Bolt the crown**: 4x **M3 x 40** through the crown floor into the
    roof-pillar inserts.
12. **★ LiDAR last**: with the RPLIDAR held off the crown, mate the 7-pin
    plug to its downward header **from below**, dress the cable under the
    crown (west at Y = 26.5, Z 138.0..140.0), up through the rear crown slot
    (6.0, 0.0), across the crown top (Z 144.0..146.5, north at `X = 37.1`) to the STC JST (check your RPLIDAR 7-pin cable is the standard `150 mm` length rather than a `100 mm` short batch), connect
    it to the STC adapter, then lower the LiDAR guiding the header + plug
    through the `27.6 × 15.0 mm` 7-pin slot `(51.4, 28.0)` and seat it on its legs (4x M2.5). Finally the STC
    USB lead to Jetson **`J9` USB 3.0** (recommended with Pico on **`J6` UART**, avoiding any unverified `≤ 6.0 mm` down-angle adapter under the T2U in `J10`), or via a Buck #1-powered hub. Seating the LiDAR first traps the harness — the plug cannot be mated once the header is inside the slot. *(Alternate if using the CAD-default `J9` Pico + `J10` lower `STC` layout:)* only use **J10 lower** if a real down-angle USB-A M/F adapter has been sourced and caliper-verified against BOTH Z limits (`housing top ≤ 107.0 mm`, `bottom ≥ 101.0 mm`; a straight plug collides with T2U above it) — run the cable west under the T2U (`Z 101..105`), then up from Z 105 through crown slot `(6.0, 0.0)` and along `STC_USB_CROWN_*` into the STC Micro-USB face (`cad/src/params.py`, `cad/src/electronics.py: make_stc_usb_adapter_cable`). In either layout, `5 V` power for the STC/LiDAR
   comes direct from Buck #1 (`VBUS` splice at the Jetson end with the Jetson-side `VBUS` conductor severed and insulated + verified zero continuity to the USB-A `VBUS` pin, or via a Buck #1-powered hub — blind round 13,
   AGY C9, see `docs/WIRING.md` §1).
   See `docs/WIRING.md`.

## Disassembly — common repairs

Teardown depth: **none** = reachable from outside; **crown off** = remove
4x M3 x 40 crown bolts; **deck off** = crown off + 4x M3 x 45 deck bolts;
**tub off** = deck off + tub lifted off its anchors.

| Part | Remove | Teardown | Tools |
| --- | --- | --- | --- |
| Rear wheel | 1x circlip | none | Circlip pliers |
| RPLIDAR A1M8-R5 | 4x M2.5 x 8 leg screws (verify leg thread depth >= 2.5 mm) | none | M2.5 driver |
| Slamtec STC-A0317-R01 | 2x zip-ties | none | Side cutters |
| Pi Camera V2 | 4x M2 x 10 + FFC | none | M2 driver |
| RealSense D435i | 2x M3 x 5 rear + 1/4"-20 tripod screw (length <= 3.0 mm stack + measured socket depth, 12.0 mm max) + 2x M3 x 10 mount-to-deck bolts | none | M3 driver |
| 10 A MINI fuse | Open holder cap from below, pull fuse | none | Fingers / fuse puller |
| 10 A fuse holder | Cut 2x zip-ties, pull holder down | none | Side cutters |
| Jetson Nano 2GB | 4x M2.5 x 5 | crown off | M2.5 driver |
| Archer T2U Plus | Pull out of J10 | crown off | None |
| Raspberry Pi Pico | 4x M2 x 4 | deck off | M2 driver |
| LM18200 driver | 4x M3 x 5 + screw terminals (both sides identical) | deck off | M3 driver + 2.5–3 mm flat driver |
| Tub anchor bolts | 10x M3 button-head (10 nuts under NO.1: 4 rear + 6 NO.23 studs) | tub off | 2 mm Allen + 5.5 mm spanner |
| XH-M249 buck (Buck #1) | snip the single crosswise nylon zip-tie at `X = 30.0` (`(30.0, -7.95)` / `(30.0, +24.25)`), disconnect the east input and J2 leads, and lift straight out of the `3.5 mm` 4-sided locator rails | deck off | Side cutters |
| VOKTTA LM2596S buck (Buck #2) | snip 1x crosswise zip-tie at `Y = -7.2` + lift straight out of the true 4-sided `3.5 mm` locator rails | deck off | Side cutters |
| E-TEN1021 15 A toggle switch | Loosen 2x bottom screw lugs under `+Y` wing + unscrew top `14 mm` A/F M12 nut (`(65.0, +66.0)`) | deck off + left LM18200 lifted (or needle-nose from `+Y` wrench bay) | 14 mm spanner + Phillips/flat driver |
| MPU6050 IMU | 2x M3 x 5 | deck off | M3 driver |
| 3S battery | 2x zip-ties | tub off | Side cutters |
| MG996R servo | 2x screws + horn + link | tub off | Stock screws — size not recorded in the audit; confirm on hardware |
| RS365 motor | Motor-to-bracket screws (size TBD — measure on hardware) + gear | tub off | TBD |

Notes:

- **Servo replacement is a near-full teardown** (tub off, then horn, link and
  screws) — but a horn re-trim alone is NOT: the horn sits ahead of the tub
  nose and stays reachable from the front (finding 19).
- **LM18200 mounting screws are blocked by the upper deck** — the driver
  cannot be re-seated without the deck off, so tighten them at step 7. The
  driver PCBs also cover the tub anchor heads — fit the drivers only after
  the tub is bolted down (step 6).
- **Pico front screws are 0.2 mm under the deck edge** — remove the deck to
  reach them; do not try to angle a driver in.
- **Motor power wires follow the front-slot + centreline envelope** (tub top
  from the LMD OUT terminals to the front slot, down through it, west under
  the tub at Z 50..53, rising between `Ø8.0 mm` hubs at `X = 11.91..15.91` to `Z = 50.3..52.5` over the `Ø20.2 mm` spinning ferrite discs, and out to the motor end-cap terminals — see
  `docs/WIRING.md`); the STC USB lead runs to `J9` USB 3.0 (recommended with Pico on `J6` UART, or the `J10` lower slim-adapter route if verified, step 12). **No cut length is specified for any harness** — when a part is
  replaced, dress its lead with enough slack to reach with the deck/crown off,
  and re-zip-tie it before reassembly.

## Tub flex test (finding 14) + motor-can check (finding 10) — tub bolted to NO.1, deck off

**Flex test (finding 14).** The tub rear overhangs NO.1 by 12.5 mm (Pico
rear mounts 3.2 mm past the edge) and the wings by 19.5 mm/side, on 3.0 mm
PETG. The Pico ribs (`PICO_RIB_*` in `cad/src/params.py`) stiffen the rear
and the wing root ribs (`WING_RIB_*`) stiffen the wings. Test before the
deck goes on:

- Setup: tub bolted down (step 6 done), no deck, no crown. Measure the gap
  from the tub-floor underside to the NO.1 top at the test point (caliper
  or ruler) before loading.
- Load: a 500 g weight (e.g. a 500 ml water bottle) placed on (a) the Pico
  rear corner (`X = -26`, `Y = 0`) and (b) each wing tip (`X = 65`,
  `Y = +/-74`).
- Measure: deflection at the load point = gap change under load.
- Accept: **≤ 0.5 mm** at the Pico corner, **≤ 1.0 mm** at each wing tip.
- If the Pico corner fails (> 0.5 mm): re-print the tub with taller/thicker
  Pico ribs — `PICO_RIB_H` 8.0 → 12.0 mm, `PICO_RIB_T` 2.5 → 3.5 mm in
  `cad/src/params.py` — re-run the build, re-test. If it still fails, stop:
  the rear overhang needs a redesign, not a workaround.
- If a wing tip fails (> 1.0 mm): the wings now HAVE ribs — 2.0 mm-thick,
  8.0 mm-tall root ribs on the tub-floor top at the wing roots (`X = 40..90`,
  `Y = 59.0..61.0` / `-60.5..-58.5`, just outboard of the LM18200 PCBs;
  blind round 4, Major 11). Fallback: re-print the tub with taller ribs —
  `WING_RIB_H` 8.0 → 12.0 mm in `cad/src/params.py` — re-run the build,
  re-test. If it still fails, stop: the wing overhang needs a redesign,
  not a workaround.

**Motor-can check (finding 10).** Nominal can-top-to-floor clearance is
5.90 mm (can top 53.1 vs floor bottom 59.0 in v3) and a 155 mm PETG floor can warp ±0.2–0.3 mm,
closing most of the gap. With the tub off, measure the real can-top Z
with calipers; with the tub on, spin the wheels by hand and listen/feel
for contact, and slide a 0.25 mm feeler gauge between can top and floor
— it must pass. If the can touches (or the gauge does not pass):
(a) quick fix — 10x 1.0 mm PETG/M3 shim washers under the tub anchors
(between tub floor and spacer/standoff tops): the tub rises 1.0 mm, can
clearance becomes 6.90 mm, scan plane 193.5 mm, top 199.5 mm, rear bolt
tip Z 17.0 mm (nut engagement 2.0 mm, down from 2.4 mm — thinner; acceptable
for this temporary shim-washer fix, re-check the nuts are captured), M3 x 16
engagement 3.5 mm — all still in spec, no re-print.
(The old (b) permanent fix — a tub reprint with `MOTOR_CAN_RELIEF_MM = 1.0` —
is DISABLED since round 13, AGY C11: the relief footprint carves the rear
pillars and exposes the rear heat-set inserts; the build raises if it is set.
If the shim fix is not enough, stop and re-check the motor-can measurement —
do not re-enable the relief.)

**Stock `NO. 6` motor brackets (unmodified):** the unmodified stock `NO. 6` brackets already hold the measured `16.6 mm` gear mesh (`~15.12 mm` in CAD vs axle `X = 0.0`, `Z = 39.35`). Do **NOT** file or slot the `NO. 6` brackets (an earlier Round 18 "+2.91 mm bracket filing" note was a CAD-delta misinterpretation and is removed). Still run the re-cut `fit_test_gear` (#9) hand-turn check directly on the stock hardware to flip `GEAR_MESH_VERIFIED = True`, check motor-can clearance (`5.90 mm`) and JST-plug-to-Buck-#1 gap (`1.13 mm`).

**IMU–LMD check (blind round 7, Major M3).** The MPU6050 IMU sits 0.30 mm
from the right LM18200 PCB in Y (IMU south edge Y −22.5 vs driver PCB
north edge Y −22.8) — the tightest PCB-to-PCB gap on the tub, guarded in
CAD by the `Tub_IMU_to_LMD_PCB` margin (0.30 mm tripwire,
`cad/src/build_all.py`). With the tub off and both parts fitted, check
the gap by eye and with a 0.30 mm feeler gauge: it must pass between the
IMU south edge and the driver PCB without forcing. If the parts touch,
do NOT assemble — move the IMU north or the driver south in CAD, re-run
the build, and re-check. **OPEN — not yet verified on hardware (Liam to
run with the real IMU and driver fitted as soon as the tub is printed, before proceeding with assembly).**

**Pulled-flush under-tub check (verified in `verify_pulled_flush_underfloor`):**
Both left & right LM18200s mount with standard M3 studs + under-floor M3 nuts (`Z = 56.0..59.0`) and clear all `-Y` and `+Y` wing parts cleanly. The `DC5521` jack `(64.5, -74.0)`, `10 A` MINI fuse holder `(50.2, -59.5)`, and `XT30` `(76.0, -48.0)` all seat FLAT against the tub floor bottom (`Z = 59.0`, `0.00 mm³` overlap in `verify_pulled_flush_underfloor` in `cad/src/build_all.py`). On assembly, check each part sits flat against the floor with no rocking and no gap (a 0.05 mm feeler must not pass under the jack, fuse holder, or XT30).
**OPEN — not yet verified on hardware (Liam to run once parts are printed).**

**Wing-rib–LMD check (blind round 8, minor m15; blind round 9).** The
right LM18200 PCB sits 0.30 mm from the −Y wing rib (PCB south edge
Y −58.2 vs rib Y −60.5..−58.5), guarded in CAD by the
`Tub_wing_rib_to_LMD_PCB` margin (0.30 mm tripwire,
`cad/src/build_all.py`). Unlike the IMU side, this side has real Z
overlap — the rib and the PCB are at the same height — so a plan
"touch" here is a real touch, not a 0.9 mm-clear miss as on the IMU
side (round-8 standoff raise puts the IMU PCB 0.9 mm above the LMD PCB
top in Z). With the tub off and the right driver fitted, check the gap
by eye and with a **0.30 mm feeler gauge**: it must pass between the
wing rib and the driver PCB without forcing. If the parts touch, do NOT
assemble — re-centre the driver in its slots (see step 7) or move the
driver north in CAD, re-run the build, and re-check. **OPEN — not yet
verified on hardware (Liam to run with the real driver fitted as soon as
the tub is printed, before proceeding with assembly).**

## Notes & provisional items

- **QSK3786 motor-driver pinout — header order from Liam's photos 2026-11-30
  (black board, supersedes the green-board provisional order).** 5-pin
  2.54 mm IN header, +Y end first: **+5V, GND, DIR (方向), BRAKE (刹车), PWM**
  (CONFIRMED 2026-12-01, top view heatsink → capacitor); OUT terminal VCC / GND /
  **M1− / M1+** (motor to M1−/M1+ only — never across VCC/GND, that bypasses
  the H-bridge). Pico mapping: PWM -> GP2/GP6, DIR -> GP3/GP7,
  BRAKE -> GP4/GP8, GND -> Pico GND. **+5V is a 5 V INPUT from Buck #1
  (meter-confirmed 2026-12-01, ~0 V)** (no QSK3786 module source found online,
  web search 2026-12-01): **do not power the drivers until the pre-power
  sign-off checklist above is signed** (header continuity still to verify;
  +5V meter test DONE) — see that section for the exact
  procedures, expected readings and what goes wrong if it is skipped.
  Mounting orientation: header west, terminal east, heatsink toward +Y on both drivers (outboard on the left driver, inboard on the right) —
  see step 7; a 180° flip reverses the header order.
- **Servo trim** (step 2): nominal centre 1500 µs; the real centre varies per
  servo. Find it by 10 µs steps, record `SERVO_CENTER_US` in the firmware and
  in `docs/WIRING.md`. (Vietnamese explanation already delivered in chat
  2026-11-30.)
- **FFC route + orientation**: the flex cable runs from the Pi Camera CSI
  connector west over the camera-mount base (through its CSI arch), drops to
  deck level, runs west **under** the Jetson carrier (2.6 mm below its PCB
  bottom), turns north at X = 68.0, rises outboard of the carrier +Y edge and
  into J5 from its +Y face — it does **not** go down through CAM_FFC_SLOT
  (spare pass-through). Metal contacts face inward toward the centre of the
  Nano module, blue stiffener tape faces out toward the board edge. Check:
  blue tape out, gold contacts in, cable fully seated, latch closed. **Tape
  the ribbon to the deck where it crosses the +Y cooling slot** (north run
  X 60.5..75.5 over slot X 40..76, Y 7..33 — ~26 mm unsupported, 6.5 mm
  above the LMD heatsinks; Kapton strip on each side of the slot, step 8).
- **Encoder pull-up**: external 4.7 kΩ to 3V3 only, Pico internal pull-up
  disabled. (Hall output is open-collector; with no pull-up the line floats
  and counts garbage.)
- **Lidar yaw**: verify in `rviz2` against the synchronized v3 URDF (`laser_frame` `(0.0580, 0.0, 0.1925)`): LiDAR 0° must point forward (`+X`, out of the round nose). Wall at
  0 rad, re-check after a 90° turn, record the verified `lidar_yaw`.
  (Vietnamese explanation already delivered in chat 2026-11-30.)

## Still needed from Liam (exact measurements)

- **NO. 2 plate — DISCARDED & retired (2026-12-02):** Stock acrylic `NO. 2` and the intermediate `printed_second_floor` design are both removed from CAD. `6x exo_no23_shim_8mm` (`OD 7.0 × ID 3.2 × 8.0 mm` PETG spacers) sit atop the `6x` stock `30 mm` `NO. 23` standoffs, leaving the under-tub bay open for airflow, nut access, and `16 AWG` trunk routing.
- NO.23 standoff hex size A/F — DONE 2026-11-30: 4.7 mm, measured by Liam.
- `E-TEN1021` / `KN3C-101` `15 A` toggle switch: confirm M12 bushing fits `Ø12.2 mm` bore on `fit_test_kcd11` (#4) and body clears `29.0 × 15.8 mm` envelope under `+Y` wing `(65.0, +66.0)`. (Stock `KCD11` and DIY `IRF4905` MOSFET board removed in v3.1.)
- Fuse holder: confirm the bought inline MINI holder fits the modelled
  16 x 25 x 14 mm envelope at `(50.2, -59.5)`, or give its real dimensions.
  Fuse: 10 A MINI, body 16.5 x 10.8 mm (Littelfuse 0297010).
  (Liam has no fuse/holder to measure yet, 2026-11-30.)
- XT30 mated pair: confirm the bought mated XT30 pair fits the modelled 10.2 x 20.0 x 5.2 mm envelope at `(76.0, -48.0)` — record: ___ x ___ x ___ mm.
- STC-A0317-R01 PCB length — DONE 2026-11-30: 38.0 mm (20.0 mm width), caliper-measured by Liam.
- QSK3786 +5V pin + header order — DONE 2026-12-01 (meter-confirmed): header order +5V/GND/DIR/BRAKE/PWM, OUT VCC/GND/M1−/M1+; +5V is a 5 V INPUT from Buck #1 (meter-confirmed 2026-12-01, ~0 V with VCC-only, motor disconnected; photo evidence agreed: the controller board feeds it via ribbon cable). Pre-power checklist rows 1–2: both drivers DONE 2026-12-01; row 3 continuity DIR/BRAKE/PWM/GND -> LMD18200 IC pins 3/4/5/7 still to verify. No QSK3786 module source exists (web search 2026-12-01).
- Motor pinion / 54T gear mesh (measured geometry): white gear 54T (tip dia 27.7 mm), brass pinion 12T (tip dia 6.7 mm), centre distance **16.6 mm** (Liam 2026-12-02: 33.8 mm caliper across the meshed pair). Standard m0.5 toy gearing (theoretical centre 16.5 mm + 0.1 mm backlash). Unmodified stock `NO. 6` brackets hold this centre distance (`~15.12 mm` in CAD). Do NOT file `NO. 6` brackets. Still re-cut fit-test #9 (`fit_test_gear`) at 16.6 mm and hand-turn on hardware — `GEAR_MESH_VERIFIED = False` until then.
- NO.23 standoff male-stud length — UNMEASURED (assumed 4.5 mm, `TUB_ANCHOR_NO23_STUD_L`): caliper the real stud before assembly and record it: ___ mm — see the stud-length gate in the tub-anchor section above (6 mm → tip Z 15.0, new lowest point; 3 mm → ~1.0 mm nut engagement, use the female-female + M3 x 8-from-below fallback).
- RS365 motor-can top to tub floor is 5.90 mm (can top 53.1 vs floor bottom 59.0 in v3.1) — run the motor-can check above on assembly.
- Open hardware checks (2026-12-03 — all OPEN until Liam does them): (1) re-cut `fit_test_gear` (#9) at 16.6 mm and hand-turn on stock hardware — smooth turning flips `GEAR_MESH_VERIFIED = True`; (2) encoder JST plug to Buck #1 gap `1.13 mm` (calipers); (3) widened encoder slot (`21.0 × 38.0 mm`, `+5.0 mm` west bend relief for `PA2.0-6P` plugs) + hand-spin check confirming motor power leads (`Z = 50.0..52.5`) clear spinning `Ø20.2 mm` ferrite discs; (4) motor power leads reach end-cap terminals cleanly with slack (`1.10 mm` short of Hall PCBs); (5) pre-adjust VOKTTA `LM2596S` (Buck #2) to `5.00 V` unloaded BEFORE connecting `MG996R` servo; (6) confirm bought `55.0 mm` battery lowers cleanly onto `NO. 1` with `0.33 / 0.30 mm` clearance; (7) run pre-power checklist rows 3, 4, 6, 7, 8, 9, 10.
- RealSense D435i fasteners (finding 30): rear brace 2x **M3 x 5 mm** through the 3.0 mm brace wall, 2.0 mm thread engagement, NO nut (thread in the camera body) — Intel D400 Series datasheet Fig. 10-9: two M3 threaded holes, 45.0 mm apart, max screw insertion 3.0 mm, so 2.0 mm engagement is 1.0 mm inside the max; still hand-test before fitting (thread an M3 x 5 in with the brace off: it must turn freely for the full 2.0 mm without bottoming). Tripod screw **1/4"-20, length <= 3.0 mm stack + measured socket depth (12.0 mm max at the provisional 9.0 mm depth) — HARD GATE: do not fit the tripod screw until the D435i tripod-socket thread depth is measured** (caliper depth rod, or a thin pin + ruler, down the socket to the thread bottom; record the depth: ___ mm) and a screw no longer than 3.0 mm + the measured depth is chosen — a too-long screw can damage the camera internals. The old 6.0 mm stack was wrong: the mount base (X 108.0..118.5) does not reach the tripod hole (X 131.0), so the stack is the 3.0 mm deck floor only.
- Power switch rating — RESOLVED v3.1: replaced `KCD11` + DIY `IRF4905` MOSFET board with **`E-TEN1021` / `KN3C-101` (`15 A`, SPST 2-pin screw-terminal toggle switch)** on `+Y` wing `(65.0, +66.0)`; the `10 A` MINI fuse at `(50.2, -59.5)` protects the battery wiring.
- Buck picks approval — DONE 2026-11-30, REVISED v3.1: `XH-M249` `5–6 A` fixed `5 V` (`65 × 27.7 mm`) for Jetson+USB on mandatory `2.0 mm` silicone pad inside `3.5 mm` 4-sided locator rails + 1 crosswise zip-tie at `X = 30.0` (`(30.0, -7.95)` / `(30.0, +24.25)`), and VOKTTA `LM2596S` `3 A` adjustable (`43.5 × 21.0 mm`, pre-adjusted to `5.00 V`) for servo on mandatory `2.0 mm` silicone thermal pad inside true 4-sided `3.5 mm` locator rails + 1 crosswise zip-tie along `X` at `Y = -7.2` across the cool encapsulated `CD127` `470` inductor (`EXO_TUB_FRONT_SLOT` + flush `X = 126.5` east nose edge).
