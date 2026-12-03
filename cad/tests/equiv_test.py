#!/usr/bin/env python3
"""Bounded equivalence test: old whole-Compound _overlap_volume vs the new
per-solid AABB-filtered version (AMR blind round 8, worker B).

HISTORICAL scratch run, preserved for audit - see cad/tests/README.md.
It runs against the ROUND-6 STEP exports in this repo tree (they match
round6.log, kept beside this script) and compares against that log's
allowlist. It is NOT re-runnable from the repo as-is: the round-6 STEP
exports are not in the repo (cad/step/*.step are the round-8 rebuild).
For the re-runnable check on the current code, run equiv_test_mem.py.

For each assembly:
  1. list children, count solids (shows the multi-box keepouts);
  2. find all AABB-overlapping candidate pairs (cheap bbox test);
  3. run the NEW check on all candidates;
  4. run the OLD check on all nonzero pairs + a seeded sample of 40
     zero-volume candidates, and compare volumes;
  5. compare the NEW nonzero volumes against the round-6 log allowlist.
"""
import random
import re
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]  # cad/tests/ -> repo root
sys.path.insert(0, str(REPO))

import build123d as b3d

from cad.src import build_all as ba


def overlap_old(a: b3d.Shape, b: b3d.Shape, tol: float = 1e-4) -> float:
    bba = a.bounding_box()
    bbb = b.bounding_box()
    if (
        bba.max.X <= bbb.min.X + tol
        or bbb.max.X <= bba.min.X + tol
        or bba.max.Y <= bbb.min.Y + tol
        or bbb.max.Y <= bba.min.Y + tol
        or bba.max.Z <= bbb.min.Z + tol
        or bbb.max.Z <= bba.min.Z + tol
    ):
        return 0.0
    inter = a & b
    if inter is None:
        # STEP-imported Solid & Solid returns None on empty (the build's
        # in-memory Compound & Compound never does); empty means 0.
        return 0.0
    return float(sum(s.volume for s in inter.solids()))


def aabb_overlap(a: b3d.Shape, b: b3d.Shape, tol: float = 1e-4) -> bool:
    bba = a.bounding_box()
    bbb = b.bounding_box()
    return not (
        bba.max.X <= bbb.min.X + tol
        or bbb.max.X <= bba.min.X + tol
        or bba.max.Y <= bbb.min.Y + tol
        or bbb.max.Y <= bba.min.Y + tol
        or bba.max.Z <= bbb.min.Z + tol
        or bbb.max.Z <= bba.min.Z + tol
    )


def parse_log(path: Path) -> dict[str, list[float]]:
    out: dict[str, list[float]] = {}
    pat = re.compile(r"\[ALLOWLIST\] (\S+): \[.*\] = ([\d.]+) mm\^3")
    for line in path.read_text().splitlines():
        m = pat.search(line)
        if m:
            out.setdefault(m.group(1), []).append(float(m.group(2)))
    return out


def main() -> int:
    log = parse_log(Path(__file__).resolve().parent / "round6.log")
    print("round-6 log allowlisted volumes per assembly:")
    for k, v in sorted(log.items()):
        print(f"  {k}: {len(v)} pairs, sorted={[round(x, 2) for x in sorted(v)]}")

    grand = {"candidates": 0, "nonzero": 0, "old_tested": 0, "mismatch": 0}
    max_delta = 0.0
    for asm_file, asm_name in (
        ("cad/step/stock_kit_assembly.step", "stock_kit_assembly"),
        ("cad/step/full_amr_assembly.step", "full_amr_assembly"),
        ("cad/step/full_amr_realsense_assembly.step", "full_amr_realsense_assembly"),
    ):
        print(f"\n=== {asm_name} ({asm_file}) ===")
        t0 = time.time()
        asm = b3d.import_step(str(REPO / asm_file))
        children = list(asm.children)
        n_solids = [len(c.solids()) for c in children]
        print(f"  imported {len(children)} children, {sum(n_solids)} solids total, "
              f"max {max(n_solids)} solids in one child, import {time.time() - t0:.1f}s")
        labels = [getattr(c, "label", "") or "?" for c in children[:8]]
        print(f"  first child labels: {labels}")
        pairs = []
        for i, a in enumerate(children):
            for j in range(i + 1, len(children)):
                if aabb_overlap(a, children[j]):
                    pairs.append((i, j, a, children[j]))
        print(f"  AABB-overlapping candidate pairs: {len(pairs)} "
              f"(of {len(children) * (len(children) - 1) // 2} total)")
        t0 = time.time()
        new_vols: dict[tuple[int, int], float] = {}
        for i, j, a, b in pairs:
            v = ba._overlap_volume(a, b)
            if v > 1e-3:
                new_vols[(i, j)] = v
        t_new = time.time() - t0
        print(f"  NEW: {len(new_vols)} nonzero pairs in {t_new:.1f}s "
              f"({t_new / max(len(pairs), 1) * 1000:.0f} ms/candidate)")
        print(f"  NEW nonzero volumes: {[round(v, 2) for v in sorted(new_vols.values())]}")
        # Compare against the round-6 log allowlist for this assembly.
        # The verdict is CLASSIFICATION (nonzero-pair count): that is what
        # verify_assemblies fails/passes on (the allowlist is membership-only;
        # volumes are printed, never compared). Volume deltas are reported,
        # not failed: the only expected delta is the two rear-wheel x
        # rear-axle pairs, where OLD's sum double-counts a 62.83 mm^3
        # sub-region (411.55) and NEW reports the true union (348.72).
        expected = sorted(log.get(asm_name, []))
        got = sorted(round(v, 2) for v in new_vols.values())
        print(f"  log volumes:           {[round(v, 2) for v in expected]}")
        if len(got) != len(expected):
            print(f"  LOG MISMATCH: got {len(got)} nonzero pairs, log has {len(expected)}")
            grand["mismatch"] += 1
        else:
            deltas = [abs(g - e) for g, e in zip(got, expected)]
            print(f"  log max volume delta: {max(deltas) if deltas else 0.0:.4f} mm^3 (info only)")
            if deltas and max(deltas) > 0.05:
                print("  (delta > 0.05 is the known rear-wheel double-count: "
                      "OLD sum 411.55 vs NEW true union 348.72)")
        # OLD on all nonzero pairs + a seeded sample of zero-volume candidates.
        rng = random.Random(8)
        zero = [(i, j, a, b) for (i, j, a, b) in pairs if (i, j) not in new_vols]
        sample = rng.sample(zero, min(40, len(zero)))
        test_pairs = [(i, j, a, b) for (i, j, a, b) in pairs if (i, j) in new_vols] + sample
        t0 = time.time()
        for i, j, a, b in test_pairs:
            v_old = overlap_old(a, b)
            v_new = new_vols.get((i, j), 0.0)
            d = abs(v_old - v_new)
            max_delta = max(max_delta, d)
            grand["old_tested"] += 1
            # Verdict is CLASSIFICATION (see above): OLD's naive sum over
            # result solids is decomposition-dependent (STEP re-import
            # inflates the wheel pairs 4x), NEW's fused union is not.
            if (v_old > 1e-3) != (v_new > 1e-3):
                grand["mismatch"] += 1
                print(f"  CLASS MISMATCH pair idx ({i},{j}): old={v_old:.4f} new={v_new:.4f}")
            elif d > 1e-3:
                print(f"  volume delta (classification agrees) pair idx ({i},{j}): "
                      f"old={v_old:.2f} new={v_new:.2f}")
        t_old = time.time() - t0
        print(f"  OLD on {len(test_pairs)} pairs ({len(new_vols)} nonzero + {len(sample)} zero-sample) "
              f"in {t_old:.1f}s ({t_old / max(len(test_pairs), 1):.2f} s/pair)")
        grand["candidates"] += len(pairs)
        grand["nonzero"] += len(new_vols)
    print(f"\nTOTAL: candidates={grand['candidates']} nonzero={grand['nonzero']} "
          f"old_tested={grand['old_tested']} mismatches={grand['mismatch']} max_delta={max_delta:.6f} mm^3")
    if grand["mismatch"]:
        print("EQUIVALENCE TEST FAILED")
        return 1
    print("EQUIVALENCE TEST PASSED")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
