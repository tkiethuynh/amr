# `cad/tests/` — AABB overlap-checker equivalence evidence (blind round 8)

Round 8 rewrote `cad/src/build_all.py::_overlap_volume` from one whole-Compound
boolean per pair to per-solid AABB filtering. The docstring there states the
honest limit: the filter is conservative in the usual case, but a pair
overlapping by ≤ tol (1e-4 mm) on one axis over a large area could in principle
exceed the 1e-3 mm³ gate while being skipped — so equivalence vs the old check
is **tested, not proved**. These are the two tests; both passed with **zero
classification mismatches** in the round-8 scratch runs.

## `equiv_test_mem.py` — the re-runnable check (use this one)

OLD vs NEW on the **in-memory** assemblies built from the current code — the
exact model `verify_assemblies` checks. Run from the repo root, inside the
build Docker (same environment as `build_all.py`):

```
python3 cad/tests/equiv_test_mem.py
```

Latest round-22 result (2026-12-03): `TOTAL: candidates=574 nonzero=67 old_tested=163 class_mismatches=0 max_volume_delta=62.8319 mm^3` (`stock_kit_assembly`: 33 candidates / 17 nonzero; `full_amr_assembly`: 273 candidates / 25 nonzero; `full_amr_realsense_assembly`: 268 candidates / 25 nonzero — `EQUIVALENCE TEST (IN-MEMORY) PASSED`). The only volume deltas are the two rear-wheel × rear-axle pairs per assembly (OLD 411.55 vs NEW true union 348.72 — OLD's naive sum double-counts a 62.83 mm³ sub-region; see the script header).

## `equiv_test.py` — historical scratch run (audit only, not re-runnable)

OLD vs NEW on the **round-6 STEP exports**, compared against the round-6
build log's allowlist. Round-8 result: 484 candidates, 69 nonzero pairs,
172 OLD-tested, **0 classification mismatches**.

It is preserved here for audit, but it cannot run from the repo as-is: it
needs the round-6 STEP exports (`cad/step/stock_kit_assembly.step`,
`cad/step/full_amr_assembly.step`,
`cad/step/full_amr_realsense_assembly.step` as exported in round 6), which
are **not** in the repo — `cad/step/*.step` are the round-12 rebuild (round 13 in progress). The
round-6 STEPs live in the round-8 scratch tree on the build VM
(external scratch path, not in this repo); to re-run, point `REPO / "cad/step/..."` at a
tree holding them. `round6.log` (the round-6 build log it parses) **is**
kept beside the script.

## `rerun_printability.py` — MCP printability re-run

Drives `build123d-mcp` headlessly over the MCP stdio protocol inside
`amr-build123d-mcp:latest`, runs `validate` + `analyze_printability` on
all 7 printable STEPs (`exo_lower_tub`, `exo_upper_deck`,
`exo_lidar_crown`, `camera_v2_mount`, `realsense_d435i_mount`,
`exo_rear_spacer_35mm`, `exo_no23_shim_8mm`), and
saves `docs/evidence/mcp_printability_<round>.txt` (+ `.json`).

```
python3 cad/tests/rerun_printability.py --round r27 [--no-sandbox] [--force]
```

STALENESS GUARD: it REFUSES to write output when any STEP is older
than the newest `cad/src/*.py` source file — run it only after a
passing main build has regenerated the STEPs (`--force` overrides the
guard; use only for a source change known not to change geometry).
It writes nothing until the MCP run completes, so a failed run leaves
the previous evidence untouched. Never hand-write or copy an old
round's files to a new round name.

The latest verified evidence is
[`docs/evidence/mcp_printability_r27.txt`](../../docs/evidence/mcp_printability_r27.txt)
(+ [`.json`](../../docs/evidence/mcp_printability_r27.json)): all 7
printable STEPs PASS `validate` (`passes_gate: true`, 1 solid,
watertight/manifold). Obsolete probes (`probe_second_floor.py` and
`probe_mosfet_lanes.py` for the retired MOSFET routes and
discarded 2nd floor) have been removed because `build_all.py` directly
enforces `+Y` `E-TEN1021` toggle-switch and `12 V` trunk clearances across all
steering angles and both camera modes.
