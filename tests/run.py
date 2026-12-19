#!/usr/bin/env python3
"""在仓库根目录依次运行主机回归。蓝牙网页测试仅使用本机模拟串口。"""
from pathlib import Path
import subprocess
import sys


def main():
    tests = Path(__file__).resolve().parent
    suites = sorted(tests.glob('*/run.py'))
    failures = []
    for script in suites:
        name = script.parent.name
        print(f'\n=== {name} ===', flush=True)
        result = subprocess.run([sys.executable, '-B', str(script)], cwd=tests.parent)
        if result.returncode:
            failures.append(name)
    print(f'\n通过 {len(suites) - len(failures)}/{len(suites)} 组主机测试')
    if failures:
        print('失败组', ', '.join(failures))
    return 1 if failures or not suites else 0


if __name__ == '__main__':
    sys.exit(main())
