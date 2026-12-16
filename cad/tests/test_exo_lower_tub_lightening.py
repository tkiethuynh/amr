#!/usr/bin/env python3
"""Contract tests for Issue #8: exo_lower_tub floor lightening & datum preservation."""
from __future__ import annotations

import sys
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))

from cad.src import build_production_plates as bpp  # noqa: E402

R31_LOWER_TUB_VOL_CM3 = 66.885
TARGET_MAX_VOL_CM3 = R31_LOWER_TUB_VOL_CM3 * 0.85  # >= 15% reduction


class TestExoLowerTubLightening(unittest.TestCase):
    def test_lower_tub_stl_is_watertight_lightened_and_preserves_envelope(self):
        stl_path = REPO / "cad" / "stl" / "exo_lower_tub.stl"
        self.assertTrue(stl_path.is_file(), f"Missing {stl_path}")

        mesh = bpp._load_binary_stl(stl_path)
        self.assertTrue(mesh.is_watertight, "exo_lower_tub.stl is not watertight")
        vol_cm3 = mesh.volume / 1000.0
        self.assertLessEqual(
            vol_cm3,
            TARGET_MAX_VOL_CM3,
            f"exo_lower_tub volume {vol_cm3:.2f} cm^3 exceeds 15% reduction target ({TARGET_MAX_VOL_CM3:.2f} cm^3)",
        )
        self.assertGreaterEqual(vol_cm3, 40.0, f"Suspiciously low volume {vol_cm3:.2f} cm^3")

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


if __name__ == "__main__":
    unittest.main()
