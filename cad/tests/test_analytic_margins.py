#!/usr/bin/env python3
"""Host-side unit tests for cad/src/analytic_margins.py (zero OCCT/Docker deps)."""
from __future__ import annotations

import sys
import types
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))

from cad.src import analytic_margins as am  # noqa: E402
from cad.src import params as real_params  # noqa: E402


class TestAnalyticMargins(unittest.TestCase):
    def test_all_current_margins_pass(self):
        report = am.evaluate_margins(real_params)
        self.assertTrue(report.ok, report.violations)
        self.assertGreater(len(report.results), 70)
        self.assertLessEqual(set(am.MARGIN_MIN_OVERRIDES), set(am.compute_margins(real_params)))

    def test_detects_battery_squeeze_violation(self):
        fake = types.SimpleNamespace(**vars(real_params))
        fake.BAT_CX = real_params.BAT_CX + 1.0  # push battery east into servo
        report = am.evaluate_margins(fake)
        self.assertFalse(report.ok)
        self.assertTrue(any("Battery_east_to_servo" in v for v in report.violations), report.violations)

    def test_stc_underside_and_lidar_7pin_slot_clearances(self):
        # GrabCAD A1_UART-Bridge_2.stp: JST overhangs open east end and drops 1.87 mm below PCB bottom; PCB len 35.55 mm
        self.assertGreater(real_params.STC_ADAPTER_STANDOFF_H, 1.87)
        self.assertGreaterEqual(real_params.STC_TRAY_INNER_X, real_params.STC_ADAPTER_LEN_X + 2.0)
        # GrabCAD rplidar_holder_12.step: 20x5 mm 7-pin header centered at (58.0, 27.1)
        sx, sy, slen, swid, _ = real_params.LIDAR_7PIN_SLOT
        hx, hy = real_params.LIDAR_HDR7_CENTER
        self.assertGreaterEqual((sx + slen / 2.0) - (hx + 10.0), 4.0)
        self.assertGreaterEqual((hx - 10.0) - (sx - slen / 2.0), 4.0)
        self.assertGreaterEqual((sy + swid / 2.0) - (hy + 2.5), 4.0)
        self.assertGreaterEqual((hy - 2.5) - (sy - swid / 2.0), 4.0)


if __name__ == "__main__":
    unittest.main()
