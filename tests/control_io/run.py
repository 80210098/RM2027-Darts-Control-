#!/usr/bin/env python3
"""Exercise real USART/DBUS/daemon/pubsub sources with fake HAL and IRQs."""
import os
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
INCLUDES = [ROOT / "tests/control_io/stubs", ROOT / "modules/remote",
            ROOT / "bsp/usart", ROOT / "modules/daemon", ROOT / "modules/message_center"]
SOURCES = [ROOT / "tests/control_io/test.c", ROOT / "modules/remote/remote_control.c",
           ROOT / "bsp/usart/bsp_usart.c", ROOT / "modules/daemon/daemon.c",
           ROOT / "modules/message_center/message_center.c"]

with tempfile.TemporaryDirectory(prefix="dart-control-io-") as output:
    for depth in (1, 3):
        executable = Path(output) / f"control-io-{depth}"
        command = [os.environ.get("CC", "cc"), "-std=gnu17", "-Wall", "-Wextra", "-Werror",
                   "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
                   "-Dmemcpy=TestMemcpy", f"-DQUEUE_SIZE={depth}"]
        command += [f"-I{path}" for path in INCLUDES]
        command += [str(path) for path in SOURCES] + ["-o", str(executable)]
        subprocess.run(command, check=True)
        subprocess.run([str(executable)], check=True,
                       env={**os.environ, "ASAN_OPTIONS": "detect_leaks=0"})
