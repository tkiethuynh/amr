# AMR v2 — Assembly & Disassembly Procedure

Assembly order for the v2 low-profile sculpted exo-cage, derived from the CAD
(`cad/src/`, `cad/README.md`) — **not** from the URDF (the URDF still describes
the v1 4-tier robot and is deferred until the CAD design is finished).
See also the assembly audit: `~/workspace/amr-audit/AMR_ASSEMBLY_AUDIT.md`
(A-C1/A-C2/A-C3 and the trap analysis this procedure is built on).

## Tools

| Tool | Used for |
| --- | --- |
| M2 driver | Pi Camera V2 screws (4x M2 x 10), Raspberry Pi Pico screws (4x M2 x 4) |
| M2.5 driver | RPLIDAR leg screws (4x M2.5 x 8), Jetson Nano 2GB screws (4x M2.5 x 5) |
| M3 driver (2.5 mm Allen key) | Stack bolts (M3 x 45 / M3 x 40 socket-head cap screws), LM18200 driver screws (4x M3 x 5 per driver), MPU6050 IMU screws (2x M3 x 5), camera-mount-to-deck bolts (4x M3 x 10), RealSense D435i rear screws (2x M3 x 5) |
| 2 mm Allen key | Tub anchor button-head bolts (10x M3, ISO 7380) |
| 5.5 mm spanner | M3 hex nuts under NO.1 (10x: 4 rear tub through-bolts + 6 NO.23 standoff studs) |
| 4.7 mm nut driver | NO.23 hex standoffs (hex outer, 4.7 mm across-flats, measured by Liam 2026-11-30) |
| 2.5–3 mm flat driver | LM18200 screw terminals |
| Circlip pliers | Rear wheel circlips |
| Side cutters | Zip-ties (STC, XT30, DC5521, fuse holder, battery, bucks) |
| Fuse puller / fingers | 10 A ATO fuse in the -Y wing holder |

## Stack fasteners (A-C2) — specified 2026-11-30

Both exo-cage stacks are clamped by **M3 socket-head cap screws (ISO 4762,
A2 stainless, 2.5 mm Allen key)** threading into **brass M3 heat-set inserts
(OD 4.2 mm, length 5.0 mm)** pressed into the pillar bases from the underside
of the tub / deck **before** assembly. The inserts are modelled in the CAD
(`cad/src/exo_chassis.py: make_stack_fastener_refs`) and covered by the build's
interference checks; the dia-4.0 mm pockets are cut in the printed parts.

| Stack | Parts clamped | Bolt | Head position / tip | Thread engagement |
| --- | --- | --- | --- | --- |
| Lower | Tub floor 3.0 + lower pillar 38.0 + upper-deck floor 3.0 = **44.0 mm** | **M3 x 45**, qty 4 | Head on upper-deck top Z = 95.0; tip Z = 50.0 | 5.0 mm (full insert, Z = 54..59); 1.0 mm tip protrusion below tub floor (Z = 51.0), verified clear of battery (Y in [-34, +34]) and motor brackets at the bolt XY |
| Upper | Crown floor 3.0 + roof pillar 35.5 + upper-deck floor 3.0 = **41.5 mm** | **M3 x 40**, qty 4 | Head on crown top Z = 133.5; tip Z = 93.5 | 5.0 mm (full insert, Z = 95..100); tip stops 1.5 mm below the insert bottom inside the deck-floor bore (Z = 92..95), no protrusion below the deck |

Bolt positions: lower `(-2.0, +/-48.0)` and `(101.5, +/-45.7)`; upper
`(4.0, +/-55.5)` and `(95.0, +/-55.5)`. Head: dia 5.5 mm, height 3.0 mm.
Insert wall thickness: lower pillar 9.0 x 9.0 mm -> 2.5 mm; roof pillar
8.0 x 8.0 mm -> 2.0 mm. Both fit — no nut-pocket fallback is needed.
Press the inserts in from below with a soldering iron (or a heated
M3 bolt as a pusher) before the tub / deck goes on the robot.

Fit-test first (blind round 5, minor m11): `fit_test_stack` in
docs/FIT_TEST.md §8 tests both stack heights with the real bolts before
the cage is printed — M3 x 45 in the 44.0 mm tower (tip 2.0 mm above the
base bottom), M3 x 40 in the 41.5 mm tower (tip 4.5 mm).

## Tub anchor fasteners (finding 1) — specified 2026-11-30

The tub is clamped to NO.1 at all 10 stock anchor points with **M3
button-head screws (ISO 7380-1, A2 stainless, 2 mm Allen key)** + **M3
washers (OD 7.0 x 0.5 mm)**, modelled in the CAD
(`cad/src/exo_chassis.py: make_tub_anchor_fastener_refs`) and covered by the
build's interference checks. The shanks pass through modelled dia-3.2 bores
(tub floor, 27 mm spacer, NO.6 bracket foot, NO.1, NO.23 standoff).

| Anchors | Bolt | Into | Head position |
| --- | --- | --- | --- |
| Rear 4 `(-13, +/-44)`, `(35, +/-44)` | **M3 x 40** through-bolt, qty 4 | **M3 hex nut under NO.1** (5.5 mm A/F, 2.4 mm thick, Z = 16.6..19.0); bolt tip Z = 14.5, 2.1 mm below the nut | Washer + head on tub top, head top Z = 56.15 |
| Mid/front 6 `(59.44, +/-39.35)`, `(95.5, +/-29)`, `(120.5, +/-29)` | **M3 x 8**, qty 6 | Threaded top of the **NO.23 standoff** (4.5 mm engagement) **+ the standoff's own male M3 stud** down through NO.1 into a **second M3 hex nut under NO.1** (5.5 mm A/F, 2.4 mm thick, stud tip Z = 16.5) — this locks the standoff to NO.1 so it cannot spin when the top bolt is driven (step 6). If the stock NO.23 standoffs are female-female (no male stud), use an **M3 x 8 screw from below** through NO.1 instead (2.0 mm NO.1 + 6.0 mm engagement into the standoff bottom). | Washer + head on tub top, head top Z = 56.15 |

Head + washer stand 2.15 mm above the tub floor; the LM18200 PCB bottom is
57.5 mm, so the heads clear the drivers by **1.35 mm** — but the PCBs cover
the heads, so drive all 10 bolts **before** fitting the LM18200s (step 7).
Lowest point on the robot is now the rear bolt tips at **Z = 14.5 mm**
(vs 19.0 mm ground clearance elsewhere). **M3 x 40 is the standard stocked
length (ISO 4762/7380 series 35 → 40 → 45); there is no M3 x 38** — the old
38 mm was non-standard, and M3 x 35 gives zero nut engagement (tip Z = 19.5
vs nut top Z = 19.0). Hold the under-NO.1 nuts with the
5.5 mm spanner while tightening from above. All 10 nuts + 6 studs are
modelled in the CAD (`cad/src/exo_chassis.py: make_tub_anchor_fastener_refs`)
and covered by the build's interference checks.

## Electronics fasteners (finding 7) — specified 2026-12-01

All PCB standoffs are **male-female brass threaded standoffs**: the male stud
goes down through the floor hole/slot with a hex nut under the floor, and the
screw from above goes through the PCB into the female top. Lengths are derived
from the modelled standoff heights, the 3.0 mm floors and the PCB thicknesses
(`cad/src/params.py`: `PICO/LMD/IMU/JETSON_FASTENERS`, `LIDAR_LEG_*`,
`CAM_BAY_BOLT_L`, `PICAM_M2_SCREW_L`). The standoffs are modelled as plain
cylinders; the studs/nuts/top screws are specified here, not modelled as
solids (a modelled screw shank inside the solid standoff cylinder would be a
false overlap) — except the NO.23 studs/nuts, which are modelled (tub anchors,
above). **Servo mounting screws and RS365 motor-to-bracket screws are NOT in
this table: their sizes are unrecorded — measure them on the hardware first**
(see "Still needed" below); do not guess them.

| Part | Qty | Standoff (male-female brass) | Stud + nut under floor | Top screw (PCB + engagement) |
| --- | --- | --- | --- | --- |
| Raspberry Pi Pico | 4x M2 | M2 x 4.0 mm | M2 x 5 stud through 3.0 mm tub floor + M2 hex nut under floor | **M2 x 4** (1.0 mm PCB + 3.0 mm engagement) |
| Jetson Nano 2GB | 4x M2.5 | M2.5 x 4.0 mm | M2.5 x 5 stud through 3.0 mm deck floor (2.8 mm slot) + M2.5 hex nut under deck | **M2.5 x 5** (1.6 mm PCB + 3.4 mm engagement) |
| MPU6050 IMU | 2x M3 | M3 x 4.0 mm | M3 x 6 stud through 3.0 mm tub floor + M3 hex nut under floor | **M3 x 5** (1.6 mm PCB + 3.4 mm engagement) |
| LM18200 driver (each) | 4x M3 | M3 x 3.5 mm | M3 x 6 stud through diag slot in tub floor + M3 hex nut under floor | **M3 x 5** (1.6 mm PCB + 3.4 mm engagement) |
| RPLIDAR A1M8-R5 legs | 4x M2.5 | Factory 25.0 mm hex M2.5 standoffs | M2.5 x 5 male stud through 3.0 mm crown floor + M2.5 hex nut under crown (flush, no protrusion) | **M2.5 x 8** (5.5 mm LiDAR platform + 2.5 mm engagement; verify the leg internal thread is >= 2.5 mm deep) |
| Camera mount -> deck (Pi Cam V2) | 4x M3 | — (mount base flange, 3.0 mm) | **M3 hex nut under deck** | **M3 x 10** (3.0 mm mount base + 3.0 mm deck floor + 2.4 mm nut + 1.6 mm protrusion) |
| Camera mount -> deck (D435i) | 2x M3 | — (rear brace base, 3.0 mm) | **M3 hex nut under deck** | **M3 x 10** (same stack as above) |
| Pi Camera V2 -> mount | 4x M2 | 3.0 mm M2 standoffs (horizontal) | **M2 hex nut behind the mount wall** | **M2 x 10** (1.2 mm PCB + 3.0 mm standoff + 3.0 mm wall + 1.6 mm nut + 1.2 mm protrusion) |
| RealSense D435i rear brace | 2x M3 | — | No nut — thread is in the camera body (Intel D400 datasheet Fig. 10-9: M3, 45.0 mm apart, max insertion 3.0 mm; still hand-test before fitting) | **M3 x 5** (3.0 mm brace wall + 2.0 mm engagement, 1.0 mm inside the 3.0 mm max) |
| RealSense D435i tripod | 1x 1/4"-20 | — | No nut — thread is in the camera body | **Length <= 3.0 mm stack + measured socket depth (12.0 mm max at the provisional 9.0 mm depth)** — measure the socket depth first; the old 6.0 mm stack was wrong (mount base does not reach the tripod hole) |
| MG996R servo | — | — | — | **TBD — measure the servo mounting screw size on the hardware** |
| RS365 motor -> NO.6 bracket | — | — | — | **TBD — measure the motor-to-bracket screw size on the hardware** (bracket wall is 4.0 mm; not modelled) |

Notes: the Jetson `(80, +/-43)` nuts/studs clear the LM18200 heatsink tops
(Z = 89.5 mm) by only **0.5 mm** — the 4x M2.5 hex nuts (5.0 mm A/F,
2.0 mm thick, Z 90..92) are now modelled in CAD (`cad/src/electronics.py:
make_jetson_nano_2gb`, guarded as `Jetson_nut_to_LMD_heatsink_Z` in
`cad/src/build_all.py`); check on assembly that nothing touches.
The IMU/LMD stud tips (Z = 48.0 mm) clear the servo top (42.5 mm) by 5.5 mm
and the battery top (41.0 mm) by 7.0 mm.

RPLIDAR legs (blind round 5, minor m4): the CAD models the legs as
male-female M2.5 — a 5.0 mm male stud under each leg through the 3.0 mm
crown floor + M2.5 hex nut under the crown (modelled in
`cad/src/electronics.py: make_rplidar_a1m8`). FALLBACK — if the factory
legs are female-female (no male stud; Liam 2026-12-01: the leg screws
look female-threaded, top/bottom end unconfirmed), use **M2.5 x 8 screws
from below the crown** through the dia-2.7 crown holes into the leg
bottoms instead, and skip the studs + under-crown nuts. Decide with the
fit-test `fit_test_lidar_legs` piece: the real leg's stud must pass its
dia-2.7 holes; no stud means the fallback applies.

## Pre-power sign-off checklist (findings 8/9) — ★ complete BEFORE the first powered run

Do **not** connect the battery — not even for a "quick test" — until every row
below is ticked and the readings are written in. This checklist is the only
protection for the three unverified items below: there is no fuse, interlock or
second chance once battery voltage is applied. Copy the readings into
`docs/WIRING.md` as well.

| # | Check | Exact procedure | Expected reading / pass | Result |
| --- | --- | --- | --- | --- |
| 1 | QSK3786 **+5V function**, left driver | Power the driver from `VCC` only, motor disconnected, Pico not connected. Multimeter (DC volts) from the `+5V` header pin to `GND`. | `~0 V` = input: feed it Buck #1 5 V (NOT the Pico). `~5 V` = output: leave it unconnected, never tie another 5 V source to it. Any other reading: stop, do not wire it. | L: ___ V → input / output |
| 2 | QSK3786 **+5V function**, right driver | Same as #1 on the right driver. | Same as #1. | R: ___ V → input / output |
| 3 | QSK3786 **header-order continuity**, both drivers | Driver unpowered. Multimeter continuity (beep / `<1 Ω`) from each header pin to the `LMD18200` IC pin: `DIR` → 3, `BRAKE` → 4, `PWM` → 5, `GND` → 7. | All four beep on both drivers. A pin that does not beep to its IC pin means the photo-derived order is wrong for that board — stop and trace the silkscreen. | L: pass / fail; R: pass / fail |
| 4 | **KCD11 DC rating** | Read the marking off the switch body and write it down verbatim (the DC rating line, not the AC rating). | Marking: `___`. If the DC rating is **<10 A**, fit a fuse at/below that rating (re-check stall current first) or fit a 10 A DC-rated switch. If **no DC rating is printed**, the switch is unrated for DC: do not run full power — fit a 10 A DC-rated switch or confirm the DC rating with the vendor first. | Rating: ___ A DC; fuse fitted: ___ A |
| 5 | **QSK3786 +5V search** | Web search 2026-12-01: no QSK3786 module datasheet or listing exists (only the TI `LMD18200` IC datasheet, `SNVS091F`). | No source to cite — checks #1–3 above stand in place of a datasheet. | Noted |
| 6 | **Battery internal BMS — existence + discharge rating** | Check the pack label / vendor spec for an internal BMS (do not puncture cells); record its continuous / peak discharge rating. | BMS confirmed with rating: `___ A` continuous / `___ A` peak, at/above expected stall current. If **no BMS can be confirmed**, treat the pack as unprotected: the 10 A fuse protects the lead only, so do not rely on a BMS for over-current protection. | BMS: yes / unconfirmed; rating: ___ A |

**What goes wrong if this is skipped:** tying Buck #1 5 V to a `+5V` pin that
is an onboard-regulated output can damage the driver's regulator and the
buck; a swapped `GND`/`PWM` wire can put battery voltage on a Pico GPIO or
short the driver logic supply; a `KCD11` rated below the running current can
weld or burn with the 10 A fuse still intact (the fuse protects the battery
lead, not the switch). An assumed-but-absent BMS leaves no over-current protection at all beyond the 10 A fuse. Any of these can destroy the driver board, the Pico,
or the switch.

Sign-off: all six rows pass. Initials: ___ Date: ___

The old "QSK3786 +5V pre-power gate (finding 7)" is superseded by this
checklist — same two driver checks, plus the KCD11 gate and the sign-off.

## 10 A fuse holder (A-C1) — moved to the -Y wing 2026-11-30

The 10 A inline blade fuse (ATO, red) used to sit on the XT30 lead under the
solid tub floor, unreachable without lifting the tub. It now sits in a holder
under the **-Y wing at (46.0, -60.0)**, on the battery + lead between the XT30
`(73.5, -48.0)` and the KCD11 switch `(65.0, -66.5)`, zip-tied through the
four floor slots at `(41.0, -63.0) / (51.0, -63.0) / (41.0, -69.0) /
`(51.0, -69.0)` — inside the holder footprint (the old slots at X = 36.0/53.0
were off-centre; the X = 36.0 slot lay 2 mm outside the holder face).
Holder envelope 16 (X) x 25 (Y) x 14 (Z) mm, Z = 35.9..49.9 (1.1 mm below the tub floor),
outer face Y = -72.5, 2.0 mm inside the wing edge (Y = -74.5) — it was flush, 0.0 mm margin. **Cap faces down (-Z): open
it from below and pull the fuse without lifting the tub.** The holder is a
REFERENCE envelope, not caliper-measured — confirm the bought holder fits the
16 x 25 mm footprint before printing the tub (see "Still needed" below).

## Assembly order (12 steps)

**★ = must-not-reorder.** Do the ★ steps in exactly this order or the part
gets trapped under a floor/deck that has to come off again.

1. **Build the stock chassis** (NO.1–NO.34 per `docs/chassis/README.md`):
   base plate, motor brackets, motors, gears, wheels, steering, servo, KCD11,
   battery tray. Leave the battery leads and the XT30 loose for step 3.
2. **Trim the servo before the tub goes on (recommended, not ★).** With the servo powered from
   the Pico, find the true centre pulse (`SERVO_CENTER_US`, nominal 1500 µs)
   by stepping 10 µs at a time until the steering is exactly straight, then
   fit the horn on the correct spline (25 teeth, 14.4° per tooth). Record the
   measured centre in the firmware and in `docs/WIRING.md`. Correction to the
   old text (finding 19): the horn (X 126.75–129.25, spline X = 128.0) sits
   2.25 mm AHEAD of the tub nose (X_max = 124.5), not under the floor — the
   2.5 mm is only the vertical tip-to-floor distance (horn tip Z = 48.5 vs
   tub floor bottom Z = 51.0). A re-trim after the tub is on is reachable
   from the front, not a near-full teardown. Trimming first is still
   recommended (the servo body itself is under the tub).
3. **★ Position the battery, XT30 and fuse-holder lead before the tub goes on —
   position only, do NOT zip-tie anything yet.** Battery in its pocket (leads
   exiting -Y at front-right, X ≈ 65–82 mm), XT30 mated pair placed at
   (73.5, -48.0), fuse holder placed under the -Y wing (see above). Leave the
   leads loose. Only the **battery** cannot be fitted afterwards: it is 68 mm
   wide (Y ±34) and the (59.44, -39.35) NO.23 standoff blocks its slide-in
   path from the -Y side once the tub is on. The XT30 and the fuse holder
   **can** be zip-tied afterwards — the XT30 sits in the open -Y side gap
   (30 mm: NO.1 top 21.0 → tub bottom 51.0) and the fuse holder is reachable
   from below with its cap down — so tie them at step 6, after the tub is
   seated (the old text said to zip-tie the XT30 "through the tub-floor
   slots" before the tub was in place, which is impossible).
4. **Fit the anchors**: 4x printable 27 mm spacers on the rear motor brackets
   and 6x NO.23 30 mm hex standoffs on the mid/outboard + front bulkhead holes.
   **★ Stock-kit KCD11 clearance (finding 20): install the `(35, -44)` NO.23
   standoff with a hex FLAT facing the switch (flat normal to Y, toward +Y —
   the switch sits on the +Y side of the standoff).** The 0.50 mm switch-to-
   standoff gap assumes the flat faces the switch (flat 2.35 mm from the
   axis); corner-toward-switch (2.71 mm) gives **−0.14 mm overlap** — the
   switch will not seat. The CAD models the standoffs flat-normal-to-Y, so
   the model matches this install orientation. Push each standoff's **male M3 stud down through its NO.1 hole**, fit an
   **M3 hex nut underneath** (5.5 mm A/F, 2.4 mm thick) and tighten it with
   the 5.5 mm spanner while holding the hex with the 4.7 mm nut driver — the
   standoff is now locked to NO.1 and will not spin when the M3 x 8 top bolt
   is driven at step 6. (If the stock NO.23 standoffs are female-female, use
   an M3 x 8 screw from below through NO.1 instead — see tub anchors above.)
5. **Pre-wire the tub WITHOUT the LM18200s** before it goes on: Pico, IMU,
   both bucks, KCD11 switch and DC5521 jack fitted to the tub floor; motor and
   encoder leads dressed through the floor slots — motor power wires from the
   LMD OUT terminals across the tub top to the **front slot (95.5, 0.0)**
   (see `docs/WIRING.md` for the full route). Dress the trunk cables now
   (blind round 4, Major 10 — full routes in `docs/WIRING.md`, envelopes in
   `cad/src/electronics.py: make_trunk_cables`): Buck #1 output west under
   the tub void toward the deck rear slot (to Jetson J2, finished at step 8);
   Buck #2 output east on the tub top, down the front slot and west under
   the tub to the servo (last 50 mm dressed by hand down the servo west
   face); Pico USB lead north out of the Pico Micro-USB — the +Y Pico rib
   moved to Y 36..38.5 so the plug fits — east under the deck and up the
   rear slot (to J9, finished at step 8); IMU I2C lead west over Buck #1
   (0.5 mm over its top) to the Pico east header, GP16/GP17 (last 25 mm
   dressed by hand). Dress the 12 V distribution now (blind round 5, Major M5 — full route + gauges in `docs/WIRING.md`, envelopes in `cad/src/electronics.py: make_power_distribution_12v`): battery pigtails to the XT30, XT30 → fuse holder → KCD11 switch under the tub, then east under the `DC5521` jack and north under the tub at X 89..92 (Z 44..47, over the servo and battery tops) and up through the front slot to the tub-top spine (X 92..97, Z 58.5..61.0); leave the spine ends loose with service slack for the driver/buck terminations at step 7 (do not trap the bundle under a driver PCB). The LM18200s go on at step 7 — their PCBs cover the
   tub anchor heads (step 6), so they must not be fitted yet.
6. **★ Bolt the tub down**: 10x **M3 button-head (ISO 7380) + M3 washers**
   through the tub-floor anchor holes — 4x **M3 x 40** through-bolts at the
   rear bulkhead points (hold the M3 hex nuts under NO.1 with the 5.5 mm
   spanner) and 6x **M3 x 8** into the tops of the NO.23 standoffs. Head +
   washer stand 2.15 mm above the floor (head top Z = 56.15); the LM18200 PCB
   bottoms clear them by 1.35 mm. The lower stack bolts at step 9 are a
   separate set. **Then, with the tub seated, zip-tie the XT30** through the
   tub-floor slots at (66.0, -48.0) / (81.0, -48.0) **and the fuse holder**
   through its wing slots, working from the open -Y side (no need to lift
   the tub).
7. **★ Fit both LM18200s now**: mounting screws from above (they are blocked
   by the upper deck once it is seated, and the PCBs cover the anchor heads
   just driven), then wire the motor + encoder leads. Terminate the 12 V distribution (blind round 5, Major M5 — gauges in `docs/WIRING.md`): spine → each `QSK3786` `VCC` terminal (`(85.5, +/-40.5)`, 18 AWG, `VCC`/`GND` only — never across `OUT1`/`OUT2`), spine → Buck #1 east face (18 AWG) and → Buck #2 west face (20 AWG, over the top of Buck #2 — dress the two leads flat side by side through the 3.2 mm lane between the Buck #2 coil and the `IMU` I2C rise). Fit the add-on decoupling at each driver (blind round 5, minor m8): solder the **1000 µF / 25 V** electrolytic across the `VCC`/`GND` screws and the **1 µF** ceramic beside the terminal (modelled positions in `cad/src/electronics.py: make_lmd18200_driver`). Before terminating, run the buck output-end check in `docs/WIRING.md` (verify which end of each bought buck is input vs output). The drivers cannot be
   re-seated without the deck off, so tighten them now. **Do not connect the
   battery yet — the pre-power sign-off checklist above must be signed first**
   (QSK3786 +5V function + header continuity, KCD11 DC rating); only then
   connect the battery and run the first powered motor test.
8. **Pre-load the upper deck**: Jetson Nano 2GB, Archer T2U Plus (in **J10
   upper** — the lower port is reserved for the STC lead, step 12),
   camera mount + Pi Camera V2 (or D435i mount) fitted to the deck; FFC
   routed over the deck and under the Jetson carrier to J5 (contacts face
   inward toward the Nano module, blue tape out — see `docs/WIRING.md` §3).
   **Tape the FFC to the deck where it crosses the +Y cooling slot** (north
   run X 60.5..75.5 over the slot X 40..76, Y 7..33): one strip of Kapton /
   polyimide tape across the ribbon on each side of the slot, so the ~26 mm
   span of 0.4 mm ribbon cannot sag onto the LMD heatsinks 6.5 mm below it.
   Finish the trunk cables on the deck top (step 5 started them below): J2
   lead east on the deck (0.5 mm below the STC cable run), south east of
   the rear slot to Y −34, east and up into J2; Pico lead
   north at X 2.5..6.0 (bridging the rear slot — tape it to the deck),
   east at Y 20..24 and up into J9.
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
    crown (west at Y = 26.5, Z 127.5..130.0), up through the rear crown slot
    (6.0, 0.0), across the crown top (Z 134.0..136.5) to the STC JST, connect
    it to the STC adapter, then lower the LiDAR guiding the header + plug
    through the 7-pin slot and seat it on its legs (4x M2.5). Finally the STC
    USB lead to Jetson J10. Seating the LiDAR first traps the harness — the
    plug cannot be mated once the header is inside the slot. Finally the STC
   USB lead to Jetson **J10 lower via the right-angle adapter**: push the
   adapter into J10 lower — a straight USB-A plug does NOT fit there (it
   hits the T2U body by ~0.6 mm) — run the cable west **under the T2U
   dongle** (Z 98..102, 3.0 mm below the dongle body, 3.0 mm above the
   deck), then up from Z 102 — above the deck top (Z 95.0) — through the crown slot (6.0, 0.0) only to the crown top (Z 134) (the riser does NOT pass through the deck rear slot), then along the modelled crown-top
   leg: west under the LiDAR motor-disc PCB (1.4 mm clear), north at
   X 0..3.5 (0.5 mm west of the 7-pin harness rise), east jog south of
   the STC tray wall, up through the tray south-wall zip-tie gap to
   Z 141..143.5, west over the STC PCB, down west of the PCB through the
   open west-wall gap and east into the STC Micro-USB face (`STC_USB_CROWN_*`
   in `cad/src/params.py`, `cad/src/electronics.py:
   make_stc_usb_adapter_cable`; blind round 4, Major 6). See `docs/WIRING.md`.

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
| 10 A ATO fuse | Open holder cap from below, pull fuse | none | Fingers / fuse puller |
| 10 A fuse holder | Cut 2x zip-ties, pull holder down | none | Side cutters |
| Jetson Nano 2GB | 4x M2.5 x 5 | crown off | M2.5 driver |
| Archer T2U Plus | Pull out of J10 | crown off | None |
| Raspberry Pi Pico | 4x M2 x 4 | deck off | M2 driver |
| LM18200 driver | 4x M3 x 5 + screw terminals | deck off | M3 driver + 2.5–3 mm flat driver |
| Tub anchor bolts | 10x M3 button-head (10 nuts under NO.1: 4 rear + 6 NO.23 studs) | tub off | 2 mm Allen + 5.5 mm spanner |
| XL4015 buck (Buck #1) | 2x zip-ties | deck off | Side cutters |
| LM2596 buck (Buck #2) | 2x zip-ties | deck off | Side cutters |
| MPU6050 IMU | 2x M3 x 5 | deck off | M3 driver |
| 3S battery | 2x zip-ties | tub off | Side cutters |
| MG996R servo | 2x screws + horn + link | tub off | Stock screws — size not recorded in the audit; confirm on hardware |
| RS365 motor | Motor-to-bracket screws (size TBD — measure on hardware) + gear | tub off | M3 driver |
| KCD11 switch (NO.34) | 2x clip + nut | none | Fingers / small flat driver |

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
  the tub at Z 44..47 to X = 11, out to the motor end-cap terminals — see
  `docs/WIRING.md`); the STC USB lead follows the right-angle-adapter route
  (step 12). **No cut length is specified for any harness** — when a part is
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
0.25 mm (can top 50.75 vs floor bottom 51.0) and a 155 mm PETG floor can
warp ±0.2–0.3 mm, closing the gap. With the tub off, measure the real
can-top Z with calipers; with the tub on, spin the wheels by hand and
listen/feel for contact, and slide a 0.25 mm feeler gauge between can top
and floor — it must pass. If the can touches (or the gauge does not pass):
(a) quick fix — 10x 1.0 mm PETG/M3 shim washers under the tub anchors
(between tub floor and spacer/standoff tops): the tub rises 1.0 mm, can
clearance becomes 1.25 mm, scan plane 183.5 mm, top 189.5 mm, rear bolt
tip Z 15.5 mm, M3 x 8 engagement 3.5 mm — all still in spec, no re-print;
or (b) permanent fix — set `MOTOR_CAN_RELIEF_MM = 1.0` in
`cad/src/params.py`, re-run the build (the relief variant must pass),
re-print the tub with support enabled (build-plate-only) for the recess
ceilings, and remove the shims.

## Notes & provisional items

- **QSK3786 motor-driver pinout — header order from Liam's photos 2026-11-30
  (black board, supersedes the green-board provisional order).** 5-pin
  2.54 mm IN header, +Y end first: **+5V, GND, DIR (方向), BRAKE (刹车), PWM**;
  OUT terminal VCC / GND / **OUT1 / OUT2** (motor to OUT1/OUT2 only — never
  across VCC/GND, that bypasses the H-bridge). Pico mapping: PWM -> GP2/GP6, DIR -> GP3/GP7,
  BRAKE -> GP4/GP8, GND -> Pico GND. **+5V function UNVERIFIED** (no QSK3786
  module source found online, web search 2026-12-01): **do not power the
  drivers until the pre-power sign-off checklist above is signed** (+5V test,
  header continuity, KCD11 rating) — see that section for the exact
  procedures, expected readings and what goes wrong if it is skipped.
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
- **Lidar yaw**: verify in rviz2 after the URDF is rewritten for v2 (URDF is
  deferred): LiDAR 0° must point forward (+X, out of the round nose). Wall at
  0 rad, re-check after a 90° turn, record the verified `lidar_yaw`.
  (Vietnamese explanation already delivered in chat 2026-11-30.)

## Still needed from Liam (exact measurements)

- NO.23 standoff hex size A/F — DONE 2026-11-30: 4.7 mm, measured by Liam.
- KCD11 switch body width — DONE 2026-11-30: ~8.5 mm, measured by Liam; Y gap
  to the NO.23 standoff is now ~0.50 mm (could be ~0.4 mm if the body is
  8.6 mm) — flat must face the switch.
- Fuse holder: confirm the bought inline ATO holder fits the modelled
  16 x 25 x 14 mm envelope at (46.0, -60.0), or give its real dimensions.
  (Liam has no fuse/holder to measure yet, 2026-11-30.)
- STC-A0317-R01 PCB length — DONE 2026-11-30: 38.0 mm, caliper-measured by Liam.
- QSK3786 +5V pin function + header order: measure on hardware — see the pre-power sign-off checklist above (rows 1–3): ~0 V = input (feed Buck #1 5 V), ~5 V = output (leave unconnected); continuity DIR/BRAKE/PWM/GND -> LMD18200 IC pins 3/4/5/7. Pin order from photos: +5V/GND/DIR/BRAKE/PWM. No QSK3786 module source exists (web search 2026-12-01).
- Motor pinion module / 54T gear pitch diameter (pinion 12T measured by Liam 2026-11-30; derived module 0.360 mm from the modelled centre distance is non-standard and inconsistent with the modelled 32.0 mm gear dia — the 32.0 mm is an outside-diameter ENVELOPE, not a pitch diameter; measure the real gear pitch dia / centre distance; pinion unmodelled, gear mesh unverified).
- RS365 motor-can top to tub floor is 0.25 mm (can top 50.75 vs floor bottom 51.0) — run the motor-can check above on assembly (feeler gauge must pass). If the can touches: 10x 1.0 mm shim washers under the tub anchors (tub +1.0 mm, clearance 1.25 mm, scan 183.5, top 189.5, rear bolt tip 15.5, M3 x 8 engagement 3.5 mm) or a tub reprint with `MOTOR_CAN_RELIEF_MM = 1.0` (support on for the recess ceilings; relief variant must pass a build run first).
- RealSense D435i fasteners (finding 30): rear brace 2x **M3 x 5 mm** through the 3.0 mm brace wall, 2.0 mm thread engagement, NO nut (thread in the camera body) — Intel D400 Series datasheet Fig. 10-9: two M3 threaded holes, 45.0 mm apart, max screw insertion 3.0 mm, so 2.0 mm engagement is 1.0 mm inside the max; still hand-test before fitting (thread an M3 x 5 in with the brace off: it must turn freely for the full 2.0 mm without bottoming). Tripod screw **1/4"-20, length <= 3.0 mm stack + measured socket depth (12.0 mm max at the provisional 9.0 mm depth) — HARD GATE: do not fit the tripod screw until the D435i tripod-socket thread depth is measured** (caliper depth rod, or a thin pin + ruler, down the socket to the thread bottom; record the depth: ___ mm) and a screw no longer than 3.0 mm + the measured depth is chosen — a too-long screw can damage the camera internals. The old 6.0 mm stack was wrong: the mount base (X 108.0..118.5) does not reach the tripod hole (X 131.0), so the stack is the 3.0 mm deck floor only.
- KCD11 DC contact rating: read it off the switch body and record the exact marking before the first full-power run — see the pre-power sign-off checklist above (row 4). The 10 A fuse protects the battery lead/wiring, NOT the switch — if the switch is rated <10 A DC it is the weak link. If <10 A DC, fit a fuse at/below the switch DC rating (re-check stall current first) or fit a 10 A DC-rated switch. If no DC rating is printed, do not run full power on it.
- Buck picks approval — DONE 2026-11-30: XL4015 5 A for Jetson+USB, LM2596 3 A
  for servo only; CAD slots resized to 54 x 23 / 45 x 20 mm.
