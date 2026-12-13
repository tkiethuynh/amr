#!/usr/bin/env python3
"""Build + verify the AMR v2 Pi 2 variant (parallel to the Jetson version).

Run on oracle inside Docker (amr-build123d-mcp:latest), same as build_all.py:
  docker run --rm -u 1001:1001 -e HOME=/tmp \\
    -v /home/ubuntu/ws:/home/ubuntu/ws -w /home/ubuntu/ws/amr \\
    --entrypoint python3 amr-build123d-mcp:latest \\
    -u variants/pi2/build_pi2.py

Builds ONLY variant parts (Pi 2 upper deck + Pi 2 compute model + nano
WiFi dongle + power plug) plus read-only base references (camera mount,
LiDAR crown) for interference checks. It does NOT modify any file under
cad/, docs/ or urdf/. Outputs go to variants/pi2/step and variants/pi2/stl.
Exit 0 = all checks pass; exit 1 = any check fails.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

VARIANT_DIR = Path(__file__).resolve().parent
REPO_ROOT = VARIANT_DIR.parents[1]
for _p in (str(REPO_ROOT), str(VARIANT_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import build123d as b3d

from cad.src import params as p
from cad.src.camera_mounts import make_camera_v2_mount
from cad.src.exo_chassis import make_exo_lidar_crown, make_exo_upper_deck

import params_pi2 as pp
from pi2_compute import (
    make_pi2_power_plug,
    make_pi2_wifi_dongle_nano,
    make_raspberry_pi2,
)
from pi2_deck import make_exo_upper_deck_pi2

STEP_DIR = VARIANT_DIR / "step"
STL_DIR = VARIANT_DIR / "stl"
PETG_DENSITY_G_CM3 = 1.27

FAILURES: list[str] = []
CHECKS: list[str] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append(f"[{'PASS' if ok else 'FAIL'}] {name} {detail}")
    if not ok:
        FAILURES.append(name)


def assert_dist(name: str, value: float, minimum: float) -> None:
    check(name, value >= minimum, f"= {value:.2f} mm (min {minimum:.2f})")


def overlap_volume(a: b3d.Shape, b: b3d.Shape, tol: float = 1e-4) -> float:
    """Overlap volume, per-solid AABB filtering (same method as
    build_all._overlap_volume). Solid & Solid returns None — not an empty
    shape — when a pair whose AABBs overlap does not actually intersect
    (e.g. face-touching parts), so a whole-shape intersect would raise
    instead of returning zero."""
    bba, bbb = a.bounding_box(), b.bounding_box()
    if (
        bba.max.X <= bbb.min.X + tol
        or bbb.max.X <= bba.min.X + tol
        or bba.max.Y <= bbb.min.Y + tol
        or bbb.max.Y <= bba.min.Y + tol
        or bba.max.Z <= bbb.min.Z + tol
        or bbb.max.Z <= bba.min.Z + tol
    ):
        return 0.0
    parts: list[b3d.Solid] = []
    for sa in a.solids():
        bbsa = sa.bounding_box()
        for sb in b.solids():
            bbsb = sb.bounding_box()
            if (
                bbsa.max.X <= bbsb.min.X + tol
                or bbsb.max.X <= bbsa.min.X + tol
                or bbsa.max.Y <= bbsb.min.Y + tol
                or bbsb.max.Y <= bbsa.min.Y + tol
                or bbsa.max.Z <= bbsb.min.Z + tol
                or bbsb.max.Z <= bbsa.min.Z + tol
            ):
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


def rect_plan_dist(
    px: float, py: float, x0: float, x1: float, y0: float, y1: float
) -> float:
    """Plan (XY) distance from a point to an axis-aligned rectangle."""
    dx = max(x0 - px, 0.0, px - x1)
    dy = max(y0 - py, 0.0, py - y1)
    return math.hypot(dx, dy)


def main() -> int:
    STEP_DIR.mkdir(parents=True, exist_ok=True)
    STL_DIR.mkdir(parents=True, exist_ok=True)
    deck_top = p.EXO_UPPER_Z_BOT + p.EXO_FLOOR_T  # 99.0 + 3.0 = 102.0

    # --- Build variant parts -------------------------------------------------
    deck = make_exo_upper_deck_pi2(z_offset=p.EXO_UPPER_Z_BOT)
    pi2 = make_raspberry_pi2(z_deck_top=deck_top)
    wifi = make_pi2_wifi_dongle_nano()
    plug = make_pi2_power_plug()
    cam_mount = make_camera_v2_mount(z_offset=deck_top)
    crown = make_exo_lidar_crown(z_offset=p.EXO_CROWN_Z_BOT)

    # --- Validity + bounding boxes -------------------------------------------
    check("deck.is_valid", bool(deck.is_valid))
    check("pi2.is_valid", all(bool(c.is_valid) for c in pi2.children))
    check("wifi.is_valid", all(bool(c.is_valid) for c in wifi.children))
    check("plug.is_valid", all(bool(c.is_valid) for c in plug.children))
    check("cam_mount.is_valid", bool(cam_mount.is_valid))
    check("crown.is_valid", bool(crown.is_valid))

    dbb = deck.bounding_box()
    check(
        "deck bbox 149x121x38.5",
        abs((dbb.max.X - dbb.min.X) - 149.0) < 0.05
        and abs((dbb.max.Y - dbb.min.Y) - 121.0) < 0.05
        and abs((dbb.max.Z - dbb.min.Z) - 38.5) < 0.05,
        f"= {dbb.max.X - dbb.min.X:.2f} x {dbb.max.Y - dbb.min.Y:.2f} "
        f"x {dbb.max.Z - dbb.min.Z:.2f} mm",
    )
    check(
        "deck printability on A1 mini (<=180x180)",
        (dbb.max.X - dbb.min.X) <= 180.0 and (dbb.max.Y - dbb.min.Y) <= 180.0,
    )
    deck_vol = float(deck.volume)
    check("deck volume > 0", deck_vol > 0, f"= {deck_vol / 1000:.2f} cm3")
    print(f"deck mass PETG: {deck_vol / 1000 * PETG_DENSITY_G_CM3:.1f} g")

    # Base-deck cross-check (blind review R1 m3): the Pi 2 deck must differ
    # from the Jetson deck ONLY by slots -> holes. Removed area: Jetson
    # 4x SlotOverall(9.8, 2.8) = 4x25.76 mm2; Pi 2 4x dia-2.7 holes =
    # 4x5.73 mm2; difference 80.1 mm2 x 3.0 mm floor = 0.24 cm3.
    base_deck = make_exo_upper_deck(z_offset=0.0)
    vol_diff_cm3 = (deck_vol - float(base_deck.volume)) / 1000.0
    check(
        "pi2 deck volume = jetson deck + 0.24 cm3 (holes only)",
        0.20 <= vol_diff_cm3 <= 0.28,
        f"= {vol_diff_cm3:+.3f} cm3",
    )

    pbb = pi2.bounding_box()
    check(
        "pi2 bbox X 9.5..94.5 Y -28..+28 Z 97..123.1",
        abs(pbb.min.X - 9.5) < 0.05
        and abs(pbb.max.X - 94.5) < 0.05
        and abs(pbb.min.Y + 28.0) < 0.05
        and abs(pbb.max.Y - 28.0) < 0.05
        and abs(pbb.min.Z - 97.0) < 0.05
        and abs(pbb.max.Z - pp.PI2_TALLEST_Z) < 0.05,
        f"= X {pbb.min.X:.1f}..{pbb.max.X:.1f} Y {pbb.min.Y:.1f}..{pbb.max.Y:.1f} "
        f"Z {pbb.min.Z:.1f}..{pbb.max.Z:.1f}",
    )

    # --- B-Rep interference (must be 0.0 mm^3) -------------------------------
    for name, a, b in (
        ("deck vs pi2", deck, pi2),
        ("deck vs wifi dongle", deck, wifi),
        ("deck vs power plug", deck, plug),
        ("deck vs camera mount", deck, cam_mount),
        ("pi2 vs camera mount", pi2, cam_mount),
        ("pi2 vs crown", pi2, crown),
        ("wifi dongle vs camera mount", wifi, cam_mount),
        ("wifi dongle vs crown", wifi, crown),
        ("power plug vs camera mount", plug, cam_mount),
    ):
        v = overlap_volume(a, b)
        check(f"interference {name}", v <= 1e-3, f"= {v:.4f} mm3")

    # --- Analytic margins ----------------------------------------------------
    # Pi2 holes vs deck slots (hole edge to slot edge, plan).
    for hx, hy in pp.PI2_MOUNT_HOLES:
        r = pp.PI2_HOLE_D / 2.0
        # Relief slot (91, 0, 10, 56): X 86..96, Y -28..+28.
        assert_dist(
            f"hole ({hx:g},{hy:g}) vs relief slot X86",
            86.0 - (hx + r) if hx < 86.0 else (hx - r) - 96.0,
            1.0,
        )
        # Rear trunk slot (7.5, -8.5, 11, 34): X 2..13.
        assert_dist(
            f"hole ({hx:g},{hy:g}) vs rear slot X13",
            (hx - r) - 13.0 if hx > 13.0 else 2.0 - (hx + r),
            1.0,
        )
        # Cooling slots (58, +/-20, 36, 26): X 40..76.
        assert_dist(
            f"hole ({hx:g},{hy:g}) vs cooling slot X40..76",
            min(abs((hx - r) - 76.0), abs(40.0 - (hx + r))),
            1.0,
        )
    # Pi2 holes vs lower-to-upper bolts and crown bolts (centre distance
    # minus both hole radii).
    for bx, by in list(p.EXO_LOWER_TO_UPPER_BOLTS) + list(
        p.EXO_UPPER_TO_CROWN_BOLTS
    ):
        for hx, hy in pp.PI2_MOUNT_HOLES:
            d = math.hypot(hx - bx, hy - by) - pp.PI2_HOLE_D / 2.0 - p.M3_HOLE_D / 2.0
            assert_dist(f"hole ({hx:g},{hy:g}) vs bolt ({bx:g},{by:g})", d, 1.0)
    # Pi2 nuts (Z 97..99) vs LMD heatsinks (top Z 94.5): Z gap is the
    # binding clearance (same 2.5 mm as the Jetson nuts); plan distance
    # from the nut hex corner to the heatsink rectangle is also checked.
    assert_dist("pi2 nut Z gap over LMD heatsink top", 97.0 - 94.5, 2.0)
    # Heatsink rectangles derived from base params (blind review R1 m1):
    # 35 mm wide centred on each driver centre X; Y = centre +5..+14
    # (left) / centre -14..-5 (right). One source for these numbers.
    hs_rects = []
    for cx, cy in (p.LMD_LEFT_CENTER, p.LMD_RIGHT_CENTER):
        if cy > 0:
            hs_rects.append((cx - 17.5, cx + 17.5, cy + 5.0, cy + 14.0))
        else:
            hs_rects.append((cx - 17.5, cx + 17.5, cy - 14.0, cy - 5.0))
    for hx, hy in pp.PI2_MOUNT_HOLES:
        for x0, x1, y0, y1 in hs_rects:
            d = rect_plan_dist(hx, hy, x0, x1, y0, y1) - pp.PI2_NUT_AF / math.sqrt(3.0)
            assert_dist(
                f"pi2 nut ({hx:g},{hy:g}) plan vs LMD heatsink", d, 1.0
            )
    # Pi2 tallest component vs crown floor.
    assert_dist(
        "pi2 tallest (USB stack) vs crown floor",
        p.EXO_CROWN_Z_BOT - pp.PI2_TALLEST_Z,
        2.5,
    )
    # WiFi dongle vs camera-mount base (Z) and wall (X).
    assert_dist("wifi dongle vs cam-mount base top", 107.0 - 105.0, 1.0)
    assert_dist("wifi dongle vs cam-mount wall X132.5", 132.5 - 113.5, 1.0)
    # Pi2 PCB vs roof pillars (Y separation governs; pillars at Y +/-51.5..59.5).
    assert_dist("pi2 PCB vs roof pillar Y", 51.5 - 28.0, 1.0)
    # Pi2 PCB vs camera bay: PCB east edge 94.5 vs FFC slot west edge 102.25.
    assert_dist("pi2 PCB east edge vs CAM_FFC_SLOT", 102.25 - 94.5, 1.0)

    # --- Exports --------------------------------------------------------------
    b3d.export_step(deck, str(STEP_DIR / "exo_upper_deck_pi2.step"))
    b3d.export_stl(deck, str(STL_DIR / "exo_upper_deck_pi2.stl"))
    b3d.export_step(pi2, str(STEP_DIR / "raspberry_pi2_compute.step"))
    assembly = b3d.Compound(
        label="amr_pi2_variant_deck_assembly",
        children=[deck, pi2, wifi, plug, cam_mount, crown],
    )
    b3d.export_step(assembly, str(STEP_DIR / "amr_pi2_variant_assembly.step"))

    print("\n".join(CHECKS))
    print(f"\n{len(CHECKS) - len(FAILURES)}/{len(CHECKS)} checks passed")
    if FAILURES:
        print("FAILURES:", FAILURES)
        return 1
    print("ALL CHECKS, EXPORTS SUCCEEDED")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
