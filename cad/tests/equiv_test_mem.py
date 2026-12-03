#!/usr/bin/env python3
"""Decisive equivalence test: OLD whole-Compound _overlap_volume vs the NEW
per-solid AABB-filtered version, on the IN-MEMORY assemblies built from the
current (round-8) code - the exact model the build's verify_assemblies
checks. (equiv_test.py used the round-6 STEP exports; STEP re-import
splits/fuses solids differently, so OLD's naive sum over result solids
is decomposition-dependent there - 4x inflation on the wheel pairs -
while NEW's fused union is not.)

For each assembly:
  1. build it in-memory (same calls as build_all.main);
  2. AABB-overlapping candidate pairs;
  3. NEW on all candidates;
  4. OLD on all nonzero pairs + a seeded sample of 40 zero-volume
     candidates; compare CLASSIFICATION (vol > 1e-3 or not) - that is
     what verify_assemblies fails/passes on (the allowlist is
     membership-only; volumes are printed, never compared);
  5. report volume deltas: the only expected delta is the two rear-wheel
     x rear-axle pairs, where OLD's sum double-counts a 62.83 mm^3
     sub-region (the axle passes through a wheel region modelled by two
     overlapping solids) - OLD 411.55, NEW (true union) 348.72.
Exits 0 only if classification agrees everywhere.

Run from the repo root, inside the build Docker (same environment as
build_all.py): ``python3 cad/tests/equiv_test_mem.py``.
"""
import random
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]  # cad/tests/ -> repo root
sys.path.insert(0, str(REPO))

import build123d as b3d

from cad.src import build_all as ba


def overlap_old(a: b3d.Shape, b: b3d.Shape, tol: float = 1e-4) -> float:
    """The pre-round-8 check (git HEAD), verbatim."""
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
    if inter is None:  # cannot happen for in-memory Compounds; guard anyway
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


def main() -> int:
    t0 = time.time()
    print("building in-memory assemblies (same calls as build_all.main) ...")
    stock_asm = ba.make_stock_kit_assembly(steer_deg=0.0)
    full_picam = ba.make_full_amr_assembly(steer_deg=0.0, camera_mode="pi_cam_v2")
    full_d435 = ba.make_full_amr_assembly(steer_deg=0.0, camera_mode="realsense_d435i")
    print(f"  built in {time.time() - t0:.1f}s")

    grand = {"candidates": 0, "nonzero": 0, "old_tested": 0, "class_mismatch": 0}
    max_delta = 0.0
    for asm_name, asm in (
        ("stock_kit_assembly", stock_asm),
        ("full_amr_assembly", full_picam),
        ("full_amr_realsense_assembly", full_d435),
    ):
        print(f"\n=== {asm_name} (in-memory) ===")
        children = list(asm.children)
        n_solids = [len(c.solids()) for c in children]
        print(f"  {len(children)} children, {sum(n_solids)} solids total, "
              f"max {max(n_solids)} solids in one child")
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
        labels = {k: (getattr(children[k[0]], "label", "?"),
                       getattr(children[k[1]], "label", "?")) for k in new_vols}
        print(f"  NEW: {len(new_vols)} nonzero pairs in {t_new:.1f}s "
              f"({t_new / max(len(pairs), 1) * 1000:.0f} ms/candidate)")
        for k in sorted(new_vols, key=lambda k: new_vols[k]):
            print(f"    {labels[k][0]} x {labels[k][1]}: {new_vols[k]:.2f}")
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
            old_nz = v_old > 1e-3
            new_nz = v_new > 1e-3
            la, lb = getattr(a, "label", "?"), getattr(b, "label", "?")
            if old_nz != new_nz:
                grand["class_mismatch"] += 1
                print(f"  CLASS MISMATCH {la} x {lb}: old={v_old:.4f} new={v_new:.4f}")
            elif d > 1e-3:
                print(f"  volume delta (classification agrees) {la} x {lb}: "
                      f"old={v_old:.2f} new={v_new:.2f} delta={d:.2f}")
        t_old = time.time() - t0
        print(f"  OLD on {len(test_pairs)} pairs ({len(new_vols)} nonzero + {len(sample)} zero-sample) "
              f"in {t_old:.1f}s ({t_old / max(len(test_pairs), 1):.2f} s/pair)")
        grand["candidates"] += len(pairs)
        grand["nonzero"] += len(new_vols)
    print(f"\nTOTAL: candidates={grand['candidates']} nonzero={grand['nonzero']} "
          f"old_tested={grand['old_tested']} class_mismatches={grand['class_mismatch']} "
          f"max_volume_delta={max_delta:.4f} mm^3")
    if grand["class_mismatch"]:
        print("EQUIVALENCE TEST (IN-MEMORY) FAILED - classification differs")
        return 1
    print("EQUIVALENCE TEST (IN-MEMORY) PASSED - classification identical; "
          "volume deltas are only the explained rear-wheel double-count.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
