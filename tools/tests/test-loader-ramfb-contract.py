#!/usr/bin/env python3
"""Keep the QEMU ramfb mode within its supported height and accept the request."""
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
source = (ROOT / "xnuloader" / "loader_ramfb.inc").read_text(encoding="utf-8")

assert "#define RAMFB_HEIGHT    2048" in source
assert "bytes = (uint64_t)PHONE_WIDTH * 4 * RAMFB_HEIGHT" in source
assert "cfg.height = be32(RAMFB_HEIGHT)" in source
assert "SCREEN.height = RAMFB_HEIGHT" in source

control = source.split("if (dma.control != 0) {", 1)[1].split("\n\t}", 1)[0]
assert "return;" not in control

print("loader ramfb contract: passed")
