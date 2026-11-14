#!/usr/bin/env python3
"""Cross-project PTY integration; needs C/C++ compilers but no OpenCV, SDK, or hardware."""
import argparse
import os
from pathlib import Path
import subprocess
import sys
import tempfile
p=argparse.ArgumentParser()
p.add_argument('--vision-root',required=True,type=Path)
a=p.parse_args()
ROOT=Path(__file__).resolve().parents[2]
vision=a.vision_root.resolve()
assert (vision/'dart_vision_protocol.h').read_bytes()==(ROOT/'modules/dart_vision/dart_vision_protocol.h').read_bytes(), 'Wire headers differ'
with tempfile.TemporaryDirectory(prefix='dart-vision-link-') as folder:
    tmp=Path(folder)
    for name,source in {
        'main.h':'#pragma once\n#include <stdint.h>\n#define __get_PRIMASK() 0u\n#define __disable_irq() ((void)0)\n#define __set_PRIMASK(x) ((void)(x))\n',
        'ins_task.h':'#pragma once\ntypedef struct {float unused;} attitude_t;\n',
        'bsp_can.h':'#pragma once\n','motor_def.h':'#pragma once\n',
    }.items(): (tmp/name).write_text(source)
    common=['-Wall','-Wextra','-Werror','-fsanitize=address,undefined','-fno-omit-frame-pointer',
        f'-I{tmp}',f'-I{ROOT/"application"}',f'-I{ROOT/"modules/dart_vision"}',f'-I{vision}']
    obj=tmp/'controller.o';exe=tmp/'link-test'
    subprocess.run([os.environ.get('CC','cc'),'-std=c17',*common,'-c',str(ROOT/'modules/dart_vision/dart_vision.c'),'-o',str(obj)],check=True)
    libs=['-lutil'] if sys.platform.startswith('linux') else []
    subprocess.run([os.environ.get('CXX','c++'),'-std=c++17',*common,
        str(ROOT/'tests/dart_vision/link_test.cpp'),str(vision/'vision_link.cpp'),str(obj),'-pthread',*libs,'-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
