# `cad/tests/` — Verification, Equivalence & Printability Tests

Round 8 rewrote `cad/src/brep_verify.py::overlap_volume` (originally `build_all.py::_overlap_volume`) from one whole-Compound
boolean per pair to per-solid AABB filtering. The docstring there states the
honest limit: the filter is conservative in the usual case, but a pair
overlapping by ≤ tol (1e-4 mm) on one axis over a large area could in principle
exceed the 1e-3 mm³ gate while being skipped — so equivalence vs the old check
is **tested, not proved**.

## Host Unit Tests (`test_*.py`)

Pure-Python `in-process` tests (zero Docker/OCCT dependencies) run on the host in <0.2s:

```
python3 -m unittest discover -s cad/tests -p "test_*.py" -v
```

- `test_amr_sync.py`: `sim2real datum` parity (`params.py` ↔ `.xacro` ↔ `.urdf`), STL/STEP/ADR checks, and canonical manifest roles.
- `test_analytic_margins.py`: 110 analytic clearance checks and Finding 27 overhangs.
- `test_rerun_printability.py`: SolidCraft-aware staleness guard and evidence formatting via a `FakeRunner` adapter.

## `equiv_test_mem.py` — the re-runnable check (use this one)

OLD vs NEW on the **in-memory** assemblies built from the current code — the
exact model `verify_assemblies` checks. Run from the repo root, inside the
build Docker (same environment as `build_all.py`):

```
python3 cad/tests/equiv_test_mem.py
```

Latest round-22 result (2026-12-03): `TOTAL: candidates=574 nonzero=67 old_tested=163 class_mismatches=0 max_volume_delta=62.8319 mm^3` (`stock_kit_assembly`: 33 candidates / 17 nonzero; `full_amr_assembly`: 273 candidates / 25 nonzero; `full_amr_realsense_assembly`: 268 candidates / 25 nonzero — `EQUIVALENCE TEST (IN-MEMORY) PASSED`). The only volume deltas are the two rear-wheel × rear-axle pairs per assembly (OLD 411.55 vs NEW true union 348.72 — OLD's naive sum double-counts a 62.83 mm³ sub-region; see the script header).

## `rerun_printability.py` — MCP printability re-run

Drives `build123d-mcp` headlessly over the MCP stdio protocol inside
`amr-build123d-mcp:latest`, runs `validate` + `analyze_printability` on
the active + optional printable STEPs from `scripts/amr_sync.py::PART_MANIFEST`
(`exo_lower_tub`, `exo_upper_deck`, `exo_lidar_crown`, `camera_v2_mount`,
`realsense_d435i_mount`; pass `--include-legacy` to also include
`exo_rear_spacer_35mm`), and saves `docs/evidence/mcp_printability_<round>.txt` (+ `.json`).

```
python3 cad/tests/rerun_printability.py --round r31 [--no-sandbox] [--force] [--include-legacy]
```

STALENESS GUARD: for SolidCraft-native parts, it REFUSES to write output when any
STEP is older than its `.sc` source or differs from the SolidCraft export in
`/home/ubuntu/ws/3dprint/amr_v31/step/` (`--force` overrides the guard).
It writes nothing until the MCP run completes, so a failed run leaves
the previous evidence untouched. Never hand-write or copy an old
round's files to a new round name.

The latest verified evidence is
[`docs/evidence/mcp_printability_r31.txt`](../../docs/evidence/mcp_printability_r31.txt)
(+ [`.json`](../../docs/evidence/mcp_printability_r31.json)): all 6
printable STEPs PASS `validate` (`passes_gate: true`, 1 solid,
watertight/manifold). Obsolete probes (`probe_second_floor.py` and
`probe_mosfet_lanes.py` for the retired MOSFET routes and
discarded 2nd floor) have been removed because `build_all.py` directly
enforces `+Y` `E-TEN1021` toggle-switch and `12 V` trunk clearances across all
steering angles and both camera modes.
