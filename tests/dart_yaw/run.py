#!/usr/bin/env python3
"""Exercise real yaw source with fake motor/platform I/O, both directions and limit types."""
import os
import shutil
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
STUBS = {
    "main.h": '#pragma once\n#include <stdint.h>\n#define __get_PRIMASK() 0u\n#define __disable_irq() ((void)0)\n#define __set_PRIMASK(x) ((void)(x))\n',
    "arm_math.h": '#pragma once\n',
    "user_lib.h": '#pragma once\n#define _USER_LIB_H\n#include <stdlib.h>\n',
    "bsp_dwt.h": '#pragma once\n#include <stdint.h>\nfloat DWT_GetDeltaT(uint32_t *);\n',
    "ins_task.h": '#pragma once\ntypedef struct { float unused; } attitude_t;\n',
    "can.h": '''#pragma once
#include <stdint.h>
typedef struct { int unused; } CAN_HandleTypeDef;
typedef struct { uint32_t StdId, IDE, RTR, DLC; } CAN_TxHeaderTypeDef;
extern CAN_HandleTypeDef hcan1, hcan2;
''',
}

with tempfile.TemporaryDirectory(prefix="dart-yaw-") as folder:
    tmp = Path(folder)
    for name, source in STUBS.items():
        (tmp / name).write_text(source)
    shutil.copytree(ROOT / "application/config", tmp / "config")
    shutil.copyfile(ROOT / "application/robot_def.h", tmp / "robot_def.h")
    parameter_file = tmp / "config/dart_yaw_config.h"
    config = parameter_file.read_text()
    includes = [tmp, ROOT / "application/dart", ROOT / "modules/motor/DJImotor",
                ROOT / "modules/motor", ROOT / "modules/algorithm",
                ROOT / "modules/daemon", ROOT / "bsp/can"]
    cmd = [os.environ.get("CC", "cc"), "-std=gnu17", "-Wall", "-Wextra", "-Werror",
           "-include", str(tmp / "user_lib.h")]
    cmd += [f"-I{x}" for x in includes]
    for reverse in (False, True):
        for travel_limit in (False, True):
            source = config
            # Copy current configuration into temp, change only the values under test.
            changes = {"DART_MOTOR_4_REVERSE": "MOTOR_DIRECTION_REVERSE" if reverse else "MOTOR_DIRECTION_NORMAL"}
            if travel_limit:
                changes.update(DART_YAW_MIN_TRAVEL_MM="-10.0f", DART_YAW_MAX_TRAVEL_MM="10.0f")
            for key, value in changes.items():
                source, count = re.subn(rf"^#define\s+{key}\s+[^\n]*", f"#define {key} {value}", source, flags=re.M)
                if count != 1:
                    raise RuntimeError(f"Expected one {key} configuration definition")
            parameter_file.write_text(source)
            exe = tmp / f"yaw-{reverse}-{travel_limit}"
            build = cmd + [str(ROOT / "application/dart/dart_yaw.c"), str(ROOT / "tests/dart_yaw/test.c"), "-lm", "-o", str(exe)]
            subprocess.run(build, check=True)
            subprocess.run([str(exe)], check=True)
