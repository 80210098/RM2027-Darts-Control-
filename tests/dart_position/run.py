#!/usr/bin/env python3
"""Integrated command/launch/auto/yaw/DJI/PID regression, both firmware modes."""
import os
import shutil
import re
import sys
from pathlib import Path
import subprocess
import tempfile
ROOT = Path(__file__).resolve().parents[2]
STUBS = {
    'tim.h': """#pragma once
#include <stdint.h>
typedef struct {uint32_t pulse;} TIM_HandleTypeDef;
extern TIM_HandleTypeDef htim1;
#define HAL_OK 0
#define TIM_CHANNEL_1 0u
#define __HAL_TIM_SET_COMPARE(h, c, v) ((h)->pulse = (v))
int HAL_TIM_PWM_Start(TIM_HandleTypeDef *, uint32_t);
int HAL_TIM_PWM_Stop(TIM_HandleTypeDef *, uint32_t);
""",
    'main.h': '''#pragma once
#include <stdint.h>
uint32_t HAL_GetTick(void);
static inline uint32_t __get_PRIMASK(void) { return 0; }
static inline void __disable_irq(void) {}
void TestRestoreIRQ(uint32_t x);
static inline void __set_PRIMASK(uint32_t x) { TestRestoreIRQ(x); }
''',
    'arm_math.h': '#pragma once\n',
    'user_lib.h': '#pragma once\n#define _USER_LIB_H\n#include <stdlib.h>\n#define zmalloc(n) calloc(1, (n))\n',
    'bsp_dwt.h': '#pragma once\n#include <stdint.h>\nfloat DWT_GetDeltaT(uint32_t *);\n',
    'bsp_log.h': '#pragma once\n#include <stdio.h>\n#define LOGERROR(...) ((void)fprintf(stderr, __VA_ARGS__))\n#define LOGWARNING(...) ((void)fprintf(stderr, __VA_ARGS__))\n',
    'general_def.h': '#pragma once\n#define RPM_2_ANGLE_PER_SEC 6.0f\n',
    'ins_task.h': '#pragma once\ntypedef struct { float unused; } attitude_t;\n',
    'can.h': '''#pragma once
#include <stdint.h>
#include "main.h"
typedef struct { int unused; } CAN_HandleTypeDef;
typedef struct { uint32_t StdId, IDE, RTR, DLC; } CAN_TxHeaderTypeDef;
extern CAN_HandleTypeDef hcan1, hcan2;
#define CAN_ID_STD 0
#define CAN_RTR_DATA 0
''',
    'remote_control.h': '''#pragma once
#include <stdint.h>
#include "main.h"
typedef struct {
 struct { int16_t rocker_l1, rocker_r1, rocker_l_, rocker_r_, dial; uint8_t switch_right, switch_left; } rc;
 uint32_t received_ms, session_id;
} RC_ctrl_t;
#define TEMP 0
#define switch_is_up(x) ((x) == 1)
#define switch_is_mid(x) ((x) == 3)
#define switch_is_down(x) ((x) == 2)
extern int huart3;
RC_ctrl_t *RemoteControlInit(void *);
uint8_t RemoteControlIsOnline(void);
uint8_t RemoteControlGetSnapshot(RC_ctrl_t *);
''',
}
with tempfile.TemporaryDirectory(prefix='dart-integration-') as tmp:
    tmp = Path(tmp)
    for name, source in STUBS.items():
        (tmp / name).write_text(source)
    includes = [tmp, ROOT/'application', ROOT/'application/dart', ROOT/'modules/algorithm',
                ROOT/'modules/motor', ROOT/'modules/motor/DJImotor', ROOT/'modules/daemon',
                ROOT/'modules/message_center', ROOT/'bsp/can', ROOT/'modules/dart_vision']
    sources = [ROOT/'tests/dart_position/test.c'] + [ROOT/'application/dart'/f'{x}.c'
        for x in ['dart_cmd', 'dart_launch', 'dart_auto', 'dart_yaw', 'dart_servo', 'dart_diagnostics']]
    sources += [ROOT/'modules/motor/DJImotor/dji_motor.c', ROOT/'modules/algorithm/controller.c']
    sources += [ROOT/'modules/motor/DJImotor/dji_pid_capture.c', ROOT/'modules/dart_vision/dart_vision.c']
    cmd = [os.environ.get('CC', 'cc'), '-std=gnu17', '-Wall', '-Wextra', '-Werror',
           '-Wno-unused-variable', '-fsanitize=address,undefined', '-fno-omit-frame-pointer',
           '-DDART_PID_CAPTURE_ENABLE=0', '-include', str(tmp/'user_lib.h')]
    if sys.platform == 'darwin':
        cmd += ['-Wl,-no_fixup_chains']
    cmd += [f'-I{p}' for p in includes]
    shutil.copytree(ROOT / "application/config", tmp / "config")
    shutil.copyfile(ROOT / "application/robot_def.h", tmp / "robot_def.h")
    parameter_file = tmp / "config/dart_motor_config.h"
    config = parameter_file.read_text()
    for mode, step in ((1, None), (0, None), (0, '0.25f'), (0, '2.0f')):
        variant = config
        if step is not None:
            variant, count = re.subn(r'^#define DART_MOTOR_3_STEP_MM [^\n]*',
                                    f'#define DART_MOTOR_3_STEP_MM {step}', variant, flags=re.M)
            assert count == 1
        parameter_file.write_text(variant)
        exe = tmp/f'test-mode-{mode}-step-{step or "default"}'
        subprocess.run(cmd + [f'-DDART_CONTROL_MODE={mode}']
                       + [str(p) for p in sources]
                       + ['-lm', '-o', str(exe)], check=True)
        subprocess.run([str(exe)], check=True,
                       env={**os.environ, 'ASAN_OPTIONS': 'detect_leaks=0'})
        if mode == 1:
            subprocess.run([str(exe), 'return'], check=True,
                           env={**os.environ, 'ASAN_OPTIONS': 'detect_leaks=0'})
