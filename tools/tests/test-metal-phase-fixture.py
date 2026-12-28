#!/usr/bin/env python3
"""Confirm phase mutations exercise the real reader and both writer paths."""
from pathlib import Path
import runpy
import sys
import unittest
from unittest.mock import patch


class PhaseFixture(unittest.TestCase):
    def test_isolated_observer(self):
        harness = Path(__file__).with_name("metal-completion-main.inc").read_text()
        observer = harness.split("static void *observe_commit(void *raw)", 1)[1].split("\n}", 1)[0]
        self.assertIn("first = phase(buffer)", observer)
        self.assertIn("current = phase(buffer)", observer)
        self.assertIn("phase_sampled, 1, __ATOMIC_RELAXED", observer)
        self.assertNotIn("[buffer status]", observer)
        scenario = harness.split("static void phase_reads(void) {", 1)[1].split("\n}", 1)[0]
        self.assertLess(scenario.index("observe_commit, buffer"), scenario.index("[buffer commit]"))
        self.assertLess(scenario.index("pthread_join(isolated"), scenario.index("[buffer release]"))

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
                # fixture.m owns the observer, not the production writes:
                # submit and completion are included from separate files.
                if filename == "fixture.m":
                    self.assertEqual(count, 0)
                else:
                    self.assertGreater(count, 0)
                before = original[filename].decode()
                after = (dst / filename).read_text()
                self.assertEqual(count, before.count("__atomic_store_n(&_phase,"))
                self.assertNotIn("__atomic_store_n(&_phase,", after)
                self.assertEqual(count, after.count("_phase = ") - before.count("_phase = "))
        reader = "fixturePhase { return __atomic_load_n(&_phase, __ATOMIC_ACQUIRE); }"
        self.assertEqual(original["fixture.m"].decode().count(reader), 1)
        controlled = (dst / "fixture.m").read_text()
        self.assertNotIn(reader, controlled)
        self.assertEqual(controlled.count("fixturePhase { return _phase; }"), 1)
        self.assertEqual(original, {f.name: f.read_bytes() for f in src.iterdir()})
        # Neither writer is optional. Remove the phase stores in a separate
        # generated fixture and require the negative-control builder to fail.
        for name in ("completion-extract.inc", "submit-extract.inc"):
            with self.subTest(missing_writer=name):
                incomplete = harness["OUT"] / ("no-" + name)
                incomplete.mkdir()
                for filename, content in original.items():
                    if filename == name:
                        content = content.replace(b"__atomic_store_n(&_phase,", b"ignored_store(&_phase,")
                    (incomplete / filename).write_bytes(content)
                with self.assertRaisesRegex(RuntimeError, "missing phase mutation"):
                    harness["prepare_phase_control"](incomplete, harness["OUT"] / ("bad-" + name))
        clean = (src / "fixture.m").read_text()
        (src / "fixture.m").write_text(clean.replace("fixturePhase", "noReader"))
        with self.assertRaisesRegex(RuntimeError, "phase reader"):
            harness["prepare_phase_control"](src, harness["OUT"] / "missing")


if __name__ == "__main__":
    unittest.main()
