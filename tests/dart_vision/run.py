#!/usr/bin/env python3
"""Production parser/controller regression with sanitizers; no board hardware required."""
import os
from pathlib import Path
import subprocess
import tempfile
ROOT=Path(__file__).resolve().parents[2]
with tempfile.TemporaryDirectory(prefix='dart-vision-') as folder:
    tmp=Path(folder)
    for name,source in {
        'main.h':'#pragma once\n#include <stdint.h>\n#define __get_PRIMASK() 0u\n#define __disable_irq() ((void)0)\n#define __set_PRIMASK(x) ((void)(x))\n',
        'ins_task.h':'#pragma once\ntypedef struct {float unused;} attitude_t;\n',
        'bsp_can.h':'#pragma once\n','motor_def.h':'#pragma once\n',
    }.items(): (tmp/name).write_text(source)
    exe=tmp/'vision-test'
    command=[os.environ.get('CC','cc'),'-std=c17','-Wall','-Wextra','-Werror',
        '-fsanitize=address,undefined','-fno-omit-frame-pointer',f'-I{tmp}',
        f'-I{ROOT/"application"}',f'-I{ROOT/"modules/dart_vision"}',f'-I{ROOT/"modules/imu"}',
        str(ROOT/'modules/dart_vision/dart_vision.c'),str(ROOT/'modules/imu/ins_quaternion.c'),str(ROOT/'tests/dart_vision/test.c'),'-lm','-o',str(exe)]
    subprocess.run(command,check=True)
    subprocess.run([str(exe)],check=True)
