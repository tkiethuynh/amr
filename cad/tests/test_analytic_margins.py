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


if __name__ == "__main__":
    unittest.main()
