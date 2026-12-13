# AMR Nano — Optimized Version (OPT-A): Height & Volume Spec

Status: AS-BUILT (OPT-A build-04, 2026-12-05) — CAD variant built; blind review round 1 (0 Critical / 1 Major / 5 Minor, NOT CLEAN) all fixed in this spec + the variant sources, and the regression rebuild (`opt-a-build-04.log`) ends `ALL CHECKS & EXPORTS SUCCEEDED` with `DOCKER_EXIT=0`. Original Jetson v2 (r30/r31, CLEAN) untouched. Blind review round 4 (0 Critical / 0 Major / 5 Minor, NOT CLEAN) — findings fixed 2026-12-05. Blind review round 5 (0 Critical / 0 Major / 3 Minor, NOT CLEAN) — all findings fixed in this round. Blind review round 6 (0 Critical / 0 Major / 0 Minor, CLEAN) — final blind re-review; no fixable imperfection remains in CAD/docs, only hardware-dependent verification (§5) and the deferred URDF sync stay open.
Variant dir (oracle): `~/ws/amr-nano-opt` (copy of `~/ws/amr`, new folder, NOT the original).
Goal: shorter / smaller / denser Nano robot, same function. Liam: deliver ONLY when perfect.

## 1. Baseline (v2 r31, verified from `cad/src/params.py` + `cad/README.md`)

| Item | Z (mm) | Source |
|---|---|---|
| Ground clearance / NO.1 bot | 19.0 / 19.0 | params `GROUND_CLEARANCE`, `NO1_Z_BOT` |
| NO.1 top | 21.0 | `NO1_Z_TOP` |
| Tub floor bot / top | 56.0 / 59.0 | 35 mm standoff, `EXO_LOWER_Z_BOT/TOP` |
| LMD heatsink top | 94.5 | PCB 62.5 + heatsink 30.4 |
| Jetson nuts / stud tips | 97.0 | under-deck M2.5 nuts/studs |
| Deck bot / top | 99.0 / 102.0 | pillar 40.0, floor 3.0 |
| Jetson PCB bot / heatsink top | 106.0 / 134.5 | standoff 4.0, heatsink 21.5 |
| Crown bot / top | 137.5 / 140.5 | upper pillar 35.5, crown 3.0 |
| LiDAR base / scan / top | 140.5 / 189.5 / 195.5 | legs 25.0, body +49/+55 |
| Footprint tub / deck / crown | 157×149 / 149×121 / 114×120 mm | cad/README |
| Printed solid volume (PiCam build) | tub 66,885 + deck 48,078 + crown 31,545 + cam 6,288 = 152,796 mm³ | cad/README r31 |

## 2. Slack audit — what can and cannot be cut

### 2.1 Under-tub (21–56 mm): NO CUT. Already JST-limited.
- Tallest hard item: encoder JST plug top **54.4** (1.6 mm below tub 56.0). Motor can top 53.1 (2.9 slack). Servo top 41.0, battery top 43.0.
- Tub floor 56.0 stays. Any lower and the JST plugs hit the tub. (Re-routing JST to low-profile plugs is a hardware change, not CAD.)

### 2.2 Lower pillar (59–99 mm, 40.0): NO CUT in OPT-A. Locked by LMD heatsink + Jetson fasteners.
- LMD heatsink top 94.5; Jetson under-deck nuts/studs at 97.0 (2.5 mm clearance, guarded). Deck bot 99.0 is 4.5 above heatsink.
- LMD standoff 3.5 cannot drop: tub-anchor button-head tops are 61.15, LMD PCB bot 62.5 (1.35 clearance). Dropping the standoff to 2.5 leaves 0.35 mm — fails.
- Cutting the pillar requires flipping the Jetson fasteners (no under-deck studs/nuts) AND accepting a 2.0 mm heatsink-to-deck air gap. That is Phase 2, not OPT-A (see §4).

### 2.3 LiDAR legs (25.0 mm): NO CUT. Already at minimum — verified in `electronics.make_rplidar_a1m8`.
- The LiDAR body hangs BELOW its platform: bottom PCB at base+5.5, motor PCB bottom at platform−19.8, bushing at platform−21.0. The motor needs ~21 mm below the platform, and the crown floor is at base+0..3.0. Legs 25.0 leave the motor PCB bottom at base+5.2. Legs < ~23.8 mm would drive the motor into the crown floor / STC parts.
- Scan height is NOT set by the legs: scan = crown_top + 49.0 (body geometry). Shortening legs without re-parameterising the whole LiDAR body would be physically wrong. To lower scan, lower the CROWN.
- STC highest part (JST top 145.3 = base+7.3) is 41.7 mm below scan — not the limiter.

### 2.4 Upper stack (102–140.5 mm): CUT HERE. This is the whole OPT-A win.
- Jetson standoff 4.0 → **3.0** (save 1.0). Jetson PCB bot 106.0 → 105.0, heatsink top 134.5 → **133.5**.
  - Binding check: on-deck J2 cable runs at deck_top+0.5..2.0 (102.5..104.0). New PCB bot 105.0 → 1.0 mm clearance. (The +2.5 leg, J2_CABLE_EAST, is at Y −37..−34, not under the Jetson. The earlier "102.5..104.5 / 0.5 mm" overstated the run height.) STC adapter (X ≤17.8) is plan-clear of Jetson (X ≥18.0). T2U centre drops 1.0 mm, no conflict.
- Crown gap (heatsink top → crown bot) 3.0 → **2.0** (save 1.0). Crown bot 137.5 → **135.5**.
  - PROVISIONAL — thermal: Jetson heatsink exhausts upward through crown louvers; 2.0 mm gap is the minimum plausible channel. Requires Jetson temp check under SLAM load before print. If hot, revert to 3.0 and lose 1.0 mm.
- Crown thickness 3.0 → **2.5** (save 0.5). Crown top 140.5 → **138.0**.
  - Crown carries only the LiDAR (~150 g) + STC; 2.5 mm PETG with existing weight-relief pockets is acceptable, but stiffness must be re-checked in blind review (LiDAR is a cantilevered mass on 4 legs; crown flex shows up as scan wobble).
- Upper pillar 35.5 → **33.5** (follows from above: 135.5 − 102.0).
- Upper stack bolts M3×40 → **M3×35** (new stack: crown 2.5 + pillar 33.5 + deck 3.0 = 39.0; bolt must be re-derived in build — do NOT keep 40 mm blindly, check tip engagement in insert Z 99..107).

### 2.5 Footprint: NO CUT in OPT-A.
- Tub/deck/crown footprints are driven by stock NO.1 (178×110), servo horn (X 142), battery (55×70), Buck #2 east nose (X 126.5), and Ackermann tyre swing. No footprint slack without redesigning the stock chassis — out of scope.

### 2.6 Printed volume: cut via pillars + crown + extra weight relief.
- Upper pillars 35.5→33.5: 4 × 8×8×2.0 = 512 mm³ saved.
- Crown 3.0→2.5: ~114×120×0.5 ≈ 6,800 mm³ gross, ~5,000 net after pockets.
- Extra weight-relief pockets in deck/tub (only where ribs/mounts/cooling are untouched): target −8,000 mm³. Builder must prove no pocket breaks a mount, rib, cooling slot, or cable keepout, and blind review must verify.
- Target printed-volume saving ≈ −13,500 mm³ ≈ **−8.8%** (verify from build log volumes).
- AS-BUILT (OPT-A build-04): 140,932.4 mm³, −7.76% vs baseline — shortfall 1,632 mm³ vs the ~139,300 mm³ target. ACCEPTED per the round-1 blind review: do not chase — the weight-relief webs are already at the 1.5 mm practical limit. The "~−8.8%" target above is superseded by the as-built −7.76% (see §3.1).

## 3. OPT-A recomputed chain (the numbers to build)

| Item | Baseline | OPT-A | Δ |
|---|---|---|---|
| Tub bot / top | 56.0 / 59.0 | 56.0 / 59.0 | 0 |
| LMD heatsink top | 94.5 | 94.5 | 0 |
| Deck bot / top | 99.0 / 102.0 | 99.0 / 102.0 | 0 |
| Jetson standoff | 4.0 | 3.0 | −1.0 |
| Jetson PCB bot / heatsink top | 106.0 / 134.5 | 105.0 / 133.5 | −1.0 |
| Upper pillar | 35.5 | 33.5 | −2.0 |
| Crown bot / top | 137.5 / 140.5 | 135.5 / 138.0 | −2.0 / −2.5 |
| LiDAR scan | 189.5 | **187.0** | −2.5 |
| Turret top | 195.5 | **193.0** | **−2.5 mm (−1.3%)** |
| Printed solid volume | 152,796 mm³ | **140,932.4 mm³ (as-built, §3.1)** | **−7.76%** |
| BBox volume (157×149×H) | 4,573,000 mm³ | 4,515,000 mm³ | −1.3% |

### 3.1 As-built (OPT-A build-04, 2026-12-05 — build log `opt-a-build-04.log`; volumes identical to build-03)

| Item | As-built |
|---|---|
| Turret top / scan | 193.0 / 187.0 mm |
| Printed solid volume | tub 65,128.7 + deck 44,422.6 + crown 25,093.5 + cam 6,287.6 = **140,932.4 mm³** (−7.76% vs 152,796 baseline) |
| Volume vs ~139,300 target | shortfall 1,632 mm³ — **ACCEPTED, do not chase** (§2.6: webs already at 1.5 mm practical limit) |

Derived checks the builder must re-verify in the build (do not trust this table alone):
- PiCam PCB top stays 131.86 (it sits on the deck, does not move with the Jetson); crown bot 135.5 → 135.5 − 131.86 = 3.64 mm clear. OK. (The earlier "131.86 → 130.86 / 4.6 mm clear" was wrong — the PiCam does not drop with the Jetson standoff.)
- RealSense mount: on deck (unchanged), now 60.0 mm below scan (was 62.5). OK.
- LiDAR leg stud bottoms: crown_top−5.0 = 133.0, i.e. 0.5 mm BELOW Jetson heatsink top plane (133.5) — but plan-clear (legs at (86,±28)/(16,±20), heatsink X 39.5..97.5 Y ±20; min plan gap 6.75 mm at the (86,±28) legs, stud dia 2.5). The old build guard assumed studs sit 1.0 mm ABOVE the heatsink plane; that guard is redefined as plan+Z in build_all.py (like the STC corner 0.39 mm plan / 2.43 mm 3D rule), NOT deleted silently. (The earlier "crown_bot−5.0 = 130.5 / 3.0 mm below" used the crown bottom as the datum; the stud hangs from the leg foot at the crown TOP.)
- STC cable high loop at LIDAR_BASE+10 = 148.0 (was 150.5); LiDAR bottom PCB at base+5.5 = 143.5, motor disc etc. all shift with base — all are relative to `LIDAR_BASE_Z`, so they move together. Verify 0 interference in build.
- URDF: laser_frame 0.1895 → **0.1870**, turret top note updated. URDF work is deferred until CAD is finished — regenerate the URDF numbers in the spec, do NOT rewrite the URDF files in this round (note it as a follow-up).

## 4. Phase 2 (NOT built in OPT-A — hardware-dependent, documented for Liam)

- **P2-1 Jetson fastener flip** (FF standoffs + deck heat-set inserts, no under-deck studs/nuts) + LMD heatsink-to-deck gap 4.5→2.0 mm → lower pillar 40.0→37.5, deck 99→96.5 / 102→99.5. Saves a further **2.5 mm**. Needs fastener redesign + blind review; do not attempt inside OPT-A.
- **P2-2 Low-profile LMD heatsinks** 30.4→~15 mm (new heatsinks + thermal bench test under load) → lower pillar could drop ~13 mm. Hardware purchase required.
- **P2-3 Low-profile Jetson heatsink + fan** 21.5→~10 mm (new heatsink/fan + thermal test) → upper pillar could drop ~11 mm.
- P2-2+P2-3+OPT-A ≈ −26 mm total (turret ~169 mm) — but only with new heatsinks and thermal proof. Do not promise this as CAD-only.

## 5. Open blockers needing Liam's hardware measurement (only these may remain open at the end)

1. J2 cable real thickness / dress + STC adapter as-fitted gap (OPT-A blind round 1, Major M1) — the modelled STC adapter housing (Z 104..110) rests EXACTLY 0.0 mm on the modelled J2 cable top (Z 104.0) over plan X 10..16.5, Y 2..12 (baseline had 0.5 mm). Measure the REAL slim adapter housing height and the REAL J2 cable stack height IN PLACE, with the J2 cable dressed flat on the deck as fitted, and record the as-fitted gap = adapter bottom − J2 cable top before print/assembly: adapter housing top ___ mm, adapter bottom ___ mm, J2 cable top (as fitted) ___ mm, as-fitted gap ___ mm. If the gap is < 0.0 mm, the J10 stack does not fit — use the J9 fallback (Pico to J6 UART, STC lead on J9). No CAD change if the check passes. (Also written into the params.py STC-adapter and J2-cable comments.)
2. Jetson temp under SLAM load with 2.0 mm crown gap — run SLAM, read `tegrastats`, confirm no throttling.
3. Crown 2.5 mm stiffness — flex test after print (LiDAR wobble check). The OPT-A extra crown pockets MERGE with pre-existing pockets (+Y extra with the (84, 42) pocket over X 72..88, Y 38.5..48; −Y extra with the widened (44, −38) pocket over X 60..78, Y −48..−38.5), leaving no rib between them — merged voids +Y X 60..96, Y 36..52 and −Y X 10..88, Y −52..−28; true minimum web 2.00 mm between the (3, −35) pocket (east edge X = 8.0) and the widened (44, −38) pocket (west edge X = 10.0), straight-to-straight over Y −43..−32 (OPT-A widening 60→68 cut it from 6.0 mm to 2.0 mm; 2.0 mm is above the 1.5 mm practical limit, so documentation, not a structural fail — verified from the crown STEP: (5, −38) void, (9, −38) solid, (12, −38) void; 2.00 mm web at Y = −38 and Y = −35). Other webs: 6.0 mm (7-pin slot), 6.65 mm (leg hole), 6.09 mm (bolt), 8.0 mm (edge). Load the crown at the merged +Y/−Y bays AND at the 2.00 mm web bay (around (9, −38)) in the flex test, not only at the centre.
4. M3×35 upper bolts on hand? (was M3×40) — confirm stock or buy.
5. Real buck sizes (XH-M249 / LM2596) — still unverified from original audit; unchanged by OPT-A, still open.

## 6. Build / verify plan for the builder

1. On oracle: `cp -r ~/ws/amr ~/ws/amr-nano-opt` (fresh copy; original untouched). Work ONLY in `amr-nano-opt`.
2. Edit ONLY `cad/src/params.py` (JETSON_STANDOFF_H 4.0→3.0, EXO_UPPER_PILLAR_H 35.5→33.5, EXO_CROWN_T 3.0→2.5, upper stack bolt length, extra weight-relief pockets) + `cad/src/build_all.py` ONLY where a margin guard must be redefined (LiDAR stud-to-heatsink, with a comment citing this spec §3). No other files unless the build proves a need — then document why.
3. Run the Docker build (`cad/README.md` build command, renders OFF): must end `ALL CHECKS & EXPORTS SUCCEEDED`, 0 interference, all margins pass (except explicitly redefined ones, with justification), all 6 printable STEPs pass printability, bed fit ≤180 mm.
4. Record in the build log: turret top, scan height, each printed part volume + total, bbox. Compare to §3 table — any deviation >0.5 mm must be explained.
5. Hand the built variant to a blind reviewer (separate agent). Fix every Critical/Major, and every fixable Minor; re-run build after each fix. Loop until a blind review returns 0/0/0 AND no fixable imperfection remains (polish pass). Only hardware items in §5 may remain open.
6. Deliverables: this spec (updated with as-built numbers), CAD variant files in `amr-nano-opt`, STL/3MF if built, blind review report(s). NO commit/push, NO print, NO purchase.
