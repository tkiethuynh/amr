#!/usr/bin/env python3
"""In-process unit tests for scripts/amr_sync.py."""
from __future__ import annotations

import shutil
import sys
import tempfile
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
if str(REPO / "scripts") not in sys.path:
    sys.path.insert(0, str(REPO / "scripts"))

import amr_sync  # noqa: E402


class TestAmrSyncLiveRepo(unittest.TestCase):
    def test_live_repo_passes_all_checks(self):
        report = amr_sync.run_all_checks(REPO, sc_step_dir=None)
        self.assertTrue(report.ok, f"Unexpected sync errors: {report.errors}")

    def test_printable_parts_manifest_roles(self):
        active_opt = amr_sync.printable_parts(include_legacy=False)
        all_parts = amr_sync.printable_parts(include_legacy=True)
        self.assertNotIn("exo_rear_spacer_35mm", active_opt)
        self.assertIn("exo_rear_spacer_35mm", all_parts)
        self.assertEqual(len(active_opt), 5)
        self.assertEqual(len(all_parts), 6)


class TestAmrSyncFixtures(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.root = Path(self._tmp.name)
        (self.root / "cad" / "src").mkdir(parents=True)
        (self.root / "urdf").mkdir(parents=True)
        shutil.copy2(REPO / "cad" / "src" / "params.py", self.root / "cad" / "src" / "params.py")
        shutil.copy2(REPO / "urdf" / "amr_base.urdf.xacro", self.root / "urdf" / "amr_base.urdf.xacro")
        shutil.copy2(REPO / "urdf" / "amr_base.urdf", self.root / "urdf" / "amr_base.urdf")

    def tearDown(self):
        self._tmp.cleanup()

    def test_detects_sim2real_drift_in_xacro(self):
        xacro = self.root / "urdf" / "amr_base.urdf.xacro"
        text = xacro.read_text(encoding="utf-8").replace(
            'name="wheelbase"           value="0.1370"',
            'name="wheelbase"           value="0.1450"',
        )
        xacro.write_text(text, encoding="utf-8")
        errs = amr_sync.verify_sim2real_datums(self.root)
        self.assertTrue(any("wheelbase" in e for e in errs), errs)

    def test_detects_urdf_xacro_joint_mismatch(self):
        urdf = self.root / "urdf" / "amr_base.urdf"
        text = urdf.read_text(encoding="utf-8").replace(
            'xyz="0.0580 0.0 0.0490"',
            'xyz="0.0620 0.0 0.0490"',
        )
        urdf.write_text(text, encoding="utf-8")
        errs = amr_sync.verify_sim2real_datums(self.root)
        self.assertTrue(any("laser_joint" in e for e in errs), errs)


if __name__ == "__main__":
    unittest.main()
