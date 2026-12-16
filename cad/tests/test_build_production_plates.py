#!/usr/bin/env python3
"""Unit tests for pure-Python cad/src/build_production_plates.py."""
from __future__ import annotations

import struct
import sys
import tempfile
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))

from cad.src import build_production_plates as bpp  # noqa: E402


def _write_box_stl(path: Path, sx: float, sy: float, sz: float, drop_last_tri: bool = False) -> None:
    hx, hy = sx / 2.0, sy / 2.0
    v = [
        (-hx, -hy, 0.0), (hx, -hy, 0.0), (hx, hy, 0.0), (-hx, hy, 0.0),
        (-hx, -hy, sz), (hx, -hy, sz), (hx, hy, sz), (-hx, hy, sz),
    ]
    tris = [
        (0, 2, 1), (0, 3, 2),  # bottom
        (4, 5, 6), (4, 6, 7),  # top
        (0, 1, 5), (0, 5, 4),  # -Y
        (2, 3, 7), (2, 7, 6),  # +Y
        (1, 2, 6), (1, 6, 5),  # +X
        (3, 0, 4), (3, 4, 7),  # -X
    ]
    if drop_last_tri:
        tris.pop()
    buf = bytearray(80) + struct.pack("<I", len(tris))
    for a, b, c in tris:
        buf.extend(struct.pack("<12fH", 0.0, 0.0, 0.0, *v[a], *v[b], *v[c], 0))
    path.write_bytes(bytes(buf))


class TestBuildProductionPlates(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.root = Path(self._tmp.name)
        self.stl_dir = self.root / "stl"
        self.stl_dir.mkdir()
        self.out_3mf = self.root / "out.3mf"

    def tearDown(self):
        self._tmp.cleanup()

    def test_packs_valid_watertight_boxes(self):
        _write_box_stl(self.stl_dir / "a.stl", 20.0, 20.0, 10.0)
        _write_box_stl(self.stl_dir / "b.stl", 20.0, 20.0, 10.0)
        report = bpp.pack_production_plates(
            out_path=self.out_3mf,
            plates=[("Plate 1", [("01_A", "a.stl", 40.0, 40.0, 0.0), ("02_B", "b.stl", 80.0, 40.0, 90.0)])],
            stl_dir=self.stl_dir,
        )
        self.assertTrue(self.out_3mf.is_file())
        self.assertEqual(report.n_plates, 1)
        self.assertEqual(report.n_objects, 2)
        self.assertAlmostEqual(report.total_volume_cm3, 8.0, places=3)

    def test_rejects_non_watertight_stl(self):
        _write_box_stl(self.stl_dir / "bad.stl", 20.0, 20.0, 10.0, drop_last_tri=True)
        with self.assertRaises(AssertionError) as ctx:
            bpp.pack_production_plates(
                out_path=self.out_3mf,
                plates=[("Plate 1", [("01_Bad", "bad.stl", 90.0, 90.0, 0.0)])],
                stl_dir=self.stl_dir,
            )
        self.assertIn("not watertight", str(ctx.exception))

    def test_rejects_bed_margin_overflow_and_xy_collision(self):
        _write_box_stl(self.stl_dir / "a.stl", 20.0, 20.0, 10.0)
        with self.assertRaises(AssertionError) as ctx:
            bpp.pack_production_plates(
                out_path=self.out_3mf,
                plates=[("Plate 1", [("01_A", "a.stl", 10.0, 90.0, 0.0)])],
                stl_dir=self.stl_dir,
            )
        self.assertIn("safe bed", str(ctx.exception))

        _write_box_stl(self.stl_dir / "b.stl", 20.0, 20.0, 10.0)
        with self.assertRaises(AssertionError) as ctx:
            bpp.pack_production_plates(
                out_path=self.out_3mf,
                plates=[("Plate 1", [("01_A", "a.stl", 50.0, 50.0, 0.0), ("02_B", "b.stl", 70.5, 50.0, 0.0)])],
                stl_dir=self.stl_dir,
            )
        self.assertIn("XY gap", str(ctx.exception))

    def _assert_volume_reduction_pct(self, label: str, baseline_cm3: float, current_cm3: float) -> None:
        reduction_pct = (baseline_cm3 - current_cm3) / baseline_cm3 * 100.0
        self.assertGreaterEqual(
            reduction_pct,
            15.0,
            f"{label} reduction {reduction_pct:.3f}% is below 15.0% target",
        )
        self.assertLessEqual(
            reduction_pct,
            25.0,
            f"{label} reduction {reduction_pct:.3f}% exceeds 25.0% limit",
        )

    def test_lower_tub_stl_is_watertight_lightened_and_preserves_envelope(self):
        mesh = bpp._load_binary_stl(bpp.STL_DIR / "exo_lower_tub.stl")
        self.assertTrue(mesh.is_watertight, "exo_lower_tub.stl is not watertight")
        vol_cm3 = mesh.volume / 1000.0
        self._assert_volume_reduction_pct("exo_lower_tub", 66.885, vol_cm3)

        bmin, bmax = mesh.bounds
        for got, exp, label in [
            (bmin[0], -30.5, "X_min"),
            (bmax[0], 126.5, "X_max"),
            (bmin[1], -74.5, "Y_min"),
            (bmax[1], 74.5, "Y_max"),
            (bmin[2], 0.0, "Z_min"),
            (bmax[2], 43.0, "Z_max"),
        ]:
            self.assertAlmostEqual(got, exp, delta=0.05, msg=f"{label} drifted: {got} != {exp}")

    def test_production_plates_achieve_15_to_25_pct_volume_reduction_over_r31_baseline(self):
        report = bpp.pack_production_plates(out_path=self.out_3mf)
        self.assertEqual(report.n_plates, 3)
        self.assertEqual(report.n_objects, 4)

        cam_vol_cm3 = bpp._load_binary_stl(bpp.STL_DIR / "camera_v2_mount.stl").volume / 1000.0
        self._assert_volume_reduction_pct("large 3-part", 146.4, report.total_volume_cm3 - cam_vol_cm3)
        self._assert_volume_reduction_pct("total 4-part", 152.6, report.total_volume_cm3)


if __name__ == "__main__":
    unittest.main()
