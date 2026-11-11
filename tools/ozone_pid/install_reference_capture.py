"""Install reviewed v3 reference capture scripts, preserving current data/config."""
from pathlib import Path
from datetime import datetime
import shutil

here=Path(__file__).resolve().parent
target=Path('/Users/chen/Documents/Codex/2026-10-19/pid-matlab/outputs/m3508_pid')
names=['ozone_capture_to_csv.m','import_ozone_m3508.m','m3508_auto_tune.m',
       'm3508_reference_iv.m','run_ozone_m3508_pid.m',
       'README_Ozone采集调参.md','README_一步步操作.md','本次验证结果.md']
backup=target/'capture_backups'/('before_reference_v3_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
backup.mkdir(parents=True)
for name in names+['ozone_motor.bin','ozone_reference.bin','motor_data.csv','motor_data.csv.capture.mat','m3508_pid_config.m']:
    if (target/name).is_file():
        shutil.copy2(target/name,backup/name)
        assert (target/name).read_bytes()==(backup/name).read_bytes()
for name in names:
    shutil.copy2(here/'staged_matlab'/name,target/name)
    assert (target/name).read_bytes()==(here/'staged_matlab'/name).read_bytes()
print(f'BACKUP_AND_INSTALL_OK: {backup}')
print('Existing bin/CSV/capture metadata and user m3508_pid_config.m preserved.')
