#!/usr/bin/env python3
"""Pure geometry regressions: no disk, partition image or GPT metadata needed."""

import importlib.util
from pathlib import Path
import unittest

SCRIPT = Path(__file__).resolve().parents[1] / "darwin-expand-plan.py"
spec = importlib.util.spec_from_file_location("darwin_expand_plan", SCRIPT)
layout = importlib.util.module_from_spec(spec)
spec.loader.exec_module(layout)

GIB = 1 << 30
NVRAM = 32 << 20


def plan(**changes):
    options = dict(disk_bytes=256 * GIB, sector_bytes=4096,
                   userdata_first_lba=4096, userdata_last_lba=8388607,
                   var_bytes=4 * GIB, root_bytes=16 * GIB)
    options.update(changes)
    return layout.plan_dynamic_layout(**options)


class DynamicLayoutTest(unittest.TestCase):
    def test_contiguous_nonempty_partitions_and_totals(self):
        for sector in (512, 4096):
            for disk, var in ((256, 4), (512, 128), (1024, 512)):
                with self.subTest(sector=sector, disk=disk, var=var):
                    result = plan(disk_bytes=disk * GIB, var_bytes=var * GIB, sector_bytes=sector)
                    self.assertEqual(result["status"], "planned_dynamic")
                    self.assertEqual(result["route"], "A")
                    parts = result["partitions"]
                    self.assertEqual([p["name"] for p in parts],
                                     ["userdata", "darwin_var", "darwin", "darwin_nvram"])
                    self.assertEqual(result["ios_total_bytes"], (var + 16) * GIB + NVRAM)
                    self.assertEqual(parts[0]["last_lba"], 8388607)
                    for prev, part, size in zip(parts, parts[1:], (var * GIB, 16 * GIB, NVRAM)):
                        first, last = part["first_lba"], part["last_lba"]
                        self.assertEqual(first, prev["last_lba"] + 1)
                        self.assertLessEqual(first, last)
                        self.assertLessEqual(last, result["last_usable_lba"])
                        self.assertEqual((first * sector) % 4096, 0)
                        self.assertEqual((last - first + 1) * sector, size)
                        self.assertEqual(part["bytes"], size)

    def test_invalid_sizes_and_reversed_ranges(self):
        for field, values in (
            ("root_bytes", (-4096, 0, 1, 4097, 256 * GIB)),
            ("nvram_bytes", (-4096, 0, 4096, NVRAM + 4096)),
            ("var_bytes", (4 * GIB - 4096, 4 * GIB + 1, 512 * GIB + 4096)),
            ("disk_bytes", (0, 256 * GIB - 1, 1 << 64)),
            ("sector_bytes", (0, 2048)),
            ("userdata_first_lba", (-1, 5, 8388608, 4096.0)),
            ("userdata_last_lba", (4095, (256 * GIB // 4096) - 1)),
        ):
            for value in values:
                with self.subTest(field=field, value=value), self.assertRaises(ValueError):
                    plan(**{field: value})

    def test_unaligned_start_on_512_byte_sectors(self):
        with self.assertRaisesRegex(ValueError, "4 KiB"):
            plan(sector_bytes=512, userdata_last_lba=8388608)

    def test_exact_fit_or_one_sector_short(self):
        total = 256 * GIB // 4096
        last = total - 6
        userdata_end = last - (20 * GIB + NVRAM) // 4096
        result = plan(userdata_last_lba=userdata_end)
        self.assertEqual(result["partitions"][-1]["last_lba"], last)
        with self.assertRaises(ValueError):
            plan(userdata_last_lba=userdata_end + 1)

    def test_no_single_container_plan(self):
        for route in ("B", "unknown"):
            with self.subTest(route=route), self.assertRaisesRegex(ValueError, "darwin_var"):
                plan(route=route)


if __name__ == "__main__":
    unittest.main()
