#!/usr/bin/env python3
"""Run the production three-servo PWM driver with independent calibration values."""
import os
import shutil
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
with tempfile.TemporaryDirectory(prefix="dart-feed-") as directory:
    temp = Path(directory)
    for header in ("bsp_can.h", "motor_def.h"):
        (temp / header).write_text("#pragma once\n")
    (temp / "ins_task.h").write_text("#pragma once\ntypedef struct { float unused; } attitude_t;\n")
    (temp / "tim.h").write_text('''#pragma once
#include <stdint.h>
typedef struct { uint32_t compare[4]; uint8_t active[4]; } TIM_HandleTypeDef;
extern TIM_HandleTypeDef htim1, htim8;
#define TIM_CHANNEL_1 0u
#define TIM_CHANNEL_2 1u
#define TIM_CHANNEL_3 2u
#define TIM_CHANNEL_4 3u
#define HAL_OK 0
#define __HAL_TIM_SET_COMPARE(h, c, v) ((h)->compare[c] = (v))
int HAL_TIM_PWM_Start(TIM_HandleTypeDef *, uint32_t);
int HAL_TIM_PWM_Stop(TIM_HandleTypeDef *, uint32_t);
''')
    shutil.copytree(ROOT / "application/config", temp / "config")
    shutil.copyfile(ROOT / "application/robot_def.h", temp / "robot_def.h")
    parameter_file = temp / "config/dart_servo_config.h"
    source = parameter_file.read_text()
    for variant in (False, True):
        config = source
        if variant:
            # Exercise different travel/pulse scales and endpoints on each servo.
            for name, value in {
                "DART_FEED_SERVO_1_MAX_ANGLE_DEG": "270u",
                "DART_FEED_SERVO_1_PULSE_MIN_US": "500u",
                "DART_FEED_SERVO_1_PULSE_MAX_US": "2500u",
                "DART_FEED_SERVO_1_UP_ANGLE_DEG": "190u",
                "DART_FEED_SERVO_1_DOWN_ANGLE_DEG": "37u",
                "DART_FEED_SERVO_2_PULSE_MIN_US": "900u",
                "DART_FEED_SERVO_2_PULSE_MAX_US": "2100u",
                "DART_FEED_SERVO_2_UP_ANGLE_DEG": "22u",
                "DART_FEED_SERVO_2_DOWN_ANGLE_DEG": "155u",
                "DART_FEED_SERVO_3_MAX_ANGLE_DEG": "270u",
                "DART_FEED_SERVO_3_PULSE_MIN_US": "600u",
                "DART_FEED_SERVO_3_PULSE_MAX_US": "2400u",
                "DART_FEED_SERVO_3_LOCK_ANGLE_DEG": "201u",
                "DART_FEED_SERVO_3_RELEASE_ANGLE_DEG": "19u",
            }.items():
                config, count = re.subn(rf"^#define {name} [^\n]*", f"#define {name} {value}", config, flags=re.M)
                assert count == 1
        parameter_file.write_text(config)
        executable = temp / "dart-feed-test"
        subprocess.run([os.environ.get("CC", "cc"), "-std=c17", "-Wall", "-Wextra", "-Werror",
                        "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
                        f"-I{temp}", f"-I{ROOT / 'application/dart'}",
                        str(ROOT / "tests/dart_feed/test.c"),
                        str(ROOT / "application/dart/dart_feed.c"), "-o", str(executable)], check=True)
        subprocess.run([str(executable)], check=True)
