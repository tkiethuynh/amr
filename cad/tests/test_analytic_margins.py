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
        checked = am.check_all_margins(real_params)
        self.assertGreater(len(checked), 70)
        am.check_finding27_overhangs(real_params)

    def test_detects_battery_squeeze_violation(self):
        fake = types.SimpleNamespace(**vars(real_params))
        fake.BAT_CX = real_params.BAT_CX + 1.0  # push battery east into servo
        with self.assertRaises(AssertionError) as ctx:
            am.check_all_margins(fake)
        self.assertIn("Battery_east_to_servo", str(ctx.exception))


if __name__ == "__main__":
    unittest.main()
