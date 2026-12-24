#!/usr/bin/env python3
"""Confirm phase mutations exercise the real reader and both writer paths."""
from pathlib import Path
import runpy
import sys
import unittest
from unittest.mock import patch


class PhaseFixture(unittest.TestCase):
    def test_negative_copy_only(self):
        driver = Path(__file__).with_name("test-metal-completion.py")
        with patch.object(sys, "argv", [str(driver)]):
            harness = runpy.run_path(str(driver))
        self.addCleanup(harness["temporary"].cleanup)
        src = harness["OUT"] / "atomic"
        dst = harness["OUT"] / "nonatomic"
        harness["prepare"](src)
        original = {f.name: f.read_bytes() for f in src.iterdir()}
        counts = harness["prepare_phase_control"](src, dst)
        self.assertEqual(set(counts), {"fixture.m", "completion-extract.inc", "submit-extract.inc"})
        for filename, count in counts.items():
            with self.subTest(filename=filename):
                self.assertGreater(count, 0)
                before = original[filename].decode()
                after = (dst / filename).read_text()
                self.assertEqual(count, before.count("__atomic_store_n(&_phase,"))
                self.assertNotIn("__atomic_store_n(&_phase,", after)
                self.assertEqual(count, after.count("_phase = ") - before.count("_phase = "))
        self.assertIn("fixturePhase { return _phase; }", (dst / "fixture.m").read_text())
        self.assertEqual(original, {f.name: f.read_bytes() for f in src.iterdir()})
        clean = (src / "fixture.m").read_text()
        (src / "fixture.m").write_text(clean.replace("fixturePhase", "noReader"))
        with self.assertRaisesRegex(RuntimeError, "phase reader"):
            harness["prepare_phase_control"](src, harness["OUT"] / "missing")


if __name__ == "__main__":
    unittest.main()
