"""Shared B-Rep interference engine for AMR CAD and variant verification."""
from __future__ import annotations

import build123d as b3d


def aabb_overlap(a: b3d.Shape, b: b3d.Shape, tol: float = 1e-4) -> bool:
    """Return True if two shapes' axis-aligned bounding boxes overlap beyond tol."""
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


def overlap_volume(a: b3d.Shape, b: b3d.Shape, tol: float = 1e-4) -> float:
    """Overlap volume (mm^3) between two shapes via per-solid AABB filtering."""
    if not aabb_overlap(a, b, tol=tol):
        return 0.0
    parts: list[b3d.Solid] = []
    for sa in a.solids():
        for sb in b.solids():
            if not aabb_overlap(sa, sb, tol=tol):
                continue
            inter = sa & sb
            if inter is not None:
                parts.extend(inter.solids())
    if not parts:
        return 0.0
    if len(parts) == 1:
        return float(parts[0].volume)
    fused = parts[0].fuse(*parts[1:])
    return float(sum(s.volume for s in fused.solids()))


def assert_no_overlap(
    name_a: str,
    shape_a: b3d.Shape,
    name_b: str,
    shape_b: b3d.Shape,
    tol: float = 1e-3,
) -> None:
    """Raise AssertionError if two shapes intersect by more than tol mm^3."""
    vol = overlap_volume(shape_a, shape_b)
    if vol > tol:
        raise AssertionError(
            f"B-Rep interference: {name_a} intersects {name_b} by {vol:.4f} mm^3 (tol={tol})"
        )
