#!/usr/bin/env python3
"""Run the C writeback part of test-annibale-perf2 without Apple frameworks."""
import os
from pathlib import Path
import runpy
import shlex
import subprocess
import sys
import tempfile


def main():
    if os.name != "posix":
        print("SKIP: POSIX threads required")
        return 77
    fixture = runpy.run_path(str(Path(__file__).with_name("test-annibale-perf2.py")))
    cc = shlex.split(os.environ.get("CC", "clang"))
    with tempfile.TemporaryDirectory(prefix="writeback-posix-") as tmp:
        c = Path(tmp) / "test.c"
        c.write_text(fixture["AIR_WB_HARNESS"], encoding="utf-8")
        exe = Path(tmp) / "test"
        subprocess.run([*cc, "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-pthread",
                        "-O1", "-g", "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                        str(c), "-o", str(exe)], check=True, timeout=30)
        subprocess.run([str(exe)], check=True, timeout=15)
    print("Writeback only: no Foundation or Metal tests included")
    return 0


if __name__ == "__main__":
    sys.exit(main())
