#!/usr/bin/env python3
"""Exercise the production automatic sequence without motor or RTOS hardware."""
import os
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
with tempfile.TemporaryDirectory(prefix="dart-auto-") as directory:
    temp = Path(directory)
    (temp / "ins_task.h").write_text("#pragma once\ntypedef struct { float unused; } attitude_t;\n")
    (temp / "bsp_can.h").write_text("#pragma once\n")
    (temp / "motor_def.h").write_text("#pragma once\nenum { MOTOR_DIRECTION_NORMAL, MOTOR_DIRECTION_REVERSE };\n")
    executable = temp / "dart-auto-test"
    command = [os.environ.get("CC", "cc"), "-std=c17", "-Wall", "-Wextra", "-Werror",
               "-fsanitize=address,undefined", "-fno-omit-frame-pointer", "-g",
               "-DDART_CONTROL_MODE=1",
               f"-I{temp}", f"-I{ROOT / 'application'}", f"-I{ROOT / 'application/dart'}",
               str(ROOT / "tests/dart_auto/test.c"),
               str(ROOT / "application/dart/dart_auto.c"), "-lm", "-o", str(executable)]
    subprocess.run(command, check=True)
    subprocess.run([str(executable)], check=True)
