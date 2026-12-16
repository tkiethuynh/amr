#!/usr/bin/env python3
"""In-process unit tests for cad/tests/rerun_printability.py using FakeRunner."""
from __future__ import annotations

import json
import os
import sys
import tempfile
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
if str(REPO / "cad" / "tests") not in sys.path:
    sys.path.insert(0, str(REPO / "cad" / "tests"))

import rerun_printability as rp  # noqa: E402


class FakeRunner:
    def __init__(self):
        self.called_parts: list[str] = []

    def run(self, parts: list[str], step_dir: Path) -> dict[str, object]:
        self.called_parts = list(parts)
        return {
            name: {"validate": f"{name}: valid", "analyze_printability": f"{name}: PASS"}
            for name in parts
        }


class TestRerunPrintability(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.root = Path(self._tmp.name)
        self.step_dir = self.root / "step"
        self.ev_dir = self.root / "evidence"
        self.sc_root = self.root / "sc"
        self.step_dir.mkdir()
        (self.sc_root / "step").mkdir(parents=True)

        self.parts = ["exo_lower_tub", "realsense_d435i_mount"]
        for name in self.parts:
            (self.step_dir / f"{name}.step").write_text(f"step:{name}", encoding="utf-8")
        (self.sc_root / "exo_lower_tub.sc").write_text("sc:tub", encoding="utf-8")
        (self.sc_root / "step" / "exo_lower_tub.step").write_text("step:exo_lower_tub", encoding="utf-8")
        # Make .step newer than .sc
        now = 2_000_000_000.0
        os.utime(self.sc_root / "exo_lower_tub.sc", (now - 10, now - 10))
        os.utime(self.step_dir / "exo_lower_tub.step", (now, now))

    def tearDown(self):
        self._tmp.cleanup()

    def test_happy_path_writes_evidence_via_fake_runner(self):
        runner = FakeRunner()
        rc = rp.run_printability(
            "r99",
            runner,
            parts=self.parts,
            step_dir=self.step_dir,
            evidence_dir=self.ev_dir,
            sc_root=self.sc_root,
        )
        self.assertEqual(rc, 0)
        self.assertEqual(runner.called_parts, self.parts)
        txt = (self.ev_dir / "mcp_printability_r99.txt").read_text(encoding="utf-8")
        data = json.loads((self.ev_dir / "mcp_printability_r99.json").read_text(encoding="utf-8"))
        self.assertIn("exo_lower_tub: PASS", txt)
        self.assertEqual(data["run"]["guard"], "steps-synced")

    def test_refuses_when_sc_newer_than_step_without_force(self):
        now = 2_000_000_000.0
        os.utime(self.sc_root / "exo_lower_tub.sc", (now + 50, now + 50))
        runner = FakeRunner()
        rc = rp.run_printability(
            "r99",
            runner,
            parts=self.parts,
            step_dir=self.step_dir,
            evidence_dir=self.ev_dir,
            sc_root=self.sc_root,
            force=False,
        )
        self.assertEqual(rc, 2)
        self.assertEqual(runner.called_parts, [])
        self.assertFalse((self.ev_dir / "mcp_printability_r99.txt").exists())

    def test_detects_solidcraft_step_hash_mismatch_and_force_overrides(self):
        (self.sc_root / "step" / "exo_lower_tub.step").write_text("different-export", encoding="utf-8")
        runner = FakeRunner()
        rc = rp.run_printability(
            "r99",
            runner,
            parts=self.parts,
            step_dir=self.step_dir,
            evidence_dir=self.ev_dir,
            sc_root=self.sc_root,
            force=True,
        )
        self.assertEqual(rc, 0)
        data = json.loads((self.ev_dir / "mcp_printability_r99.json").read_text(encoding="utf-8"))
        self.assertEqual(data["run"]["guard"], "forced-stale")


if __name__ == "__main__":
    unittest.main()
