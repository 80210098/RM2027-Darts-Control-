#!/usr/bin/env python3
"""Run imported two-gate core tests and production board-adapter tests."""
import os
from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parents[2]
OUTPUT = ROOT / "build/validation/photo_gate_dual"
OUTPUT.mkdir(parents=True, exist_ok=True)
common = [os.environ.get("CC", "cc"), "-std=c17", "-Wall", "-Wextra", "-Werror",
          "-Wshadow", "-pedantic", "-g", "-fsanitize=address,undefined",
          "-fno-omit-frame-pointer", "-Imodules/photo_gate"]
for name, sources in [
    ("core", ["modules/photo_gate/dart_speed.c", "tests/photo_gate/test_photo_gate.c"]),
    ("board", ["modules/photo_gate/dart_speed.c", "modules/photo_gate/dart_speed_board.c",
               "tests/photo_gate/test_board.c"]),
]:
    executable = OUTPUT / f"test_{name}"
    command = common + ["-Itests/photo_gate/stubs"] + sources + ["-lm", "-o", str(executable)]
    subprocess.run(command, cwd=ROOT, check=True)
    subprocess.run([str(executable)], cwd=ROOT, check=True)
