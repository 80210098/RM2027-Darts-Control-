"""Back up current real data and scripts, then install tested extended importer."""
from pathlib import Path
from datetime import datetime
import hashlib
import shutil

here=Path(__file__).resolve().parent
target=Path('/Users/chen/Documents/Codex/2026-10-19/pid-matlab/outputs/m3508_pid')
names=['ozone_capture_to_csv.m','import_ozone_m3508.m','run_ozone_m3508_pid.m','README_Ozone采集调参.md']
backup=target/'capture_backups'/('before_8second_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
backup.mkdir(parents=True)
for name in ['ozone_motor.bin','motor_data.csv','motor_data.csv.capture.mat']+names:
    src=target/name
    if src.is_file():
        dst=backup/name
        shutil.copy2(src,dst)
        if hashlib.sha256(src.read_bytes()).digest()!=hashlib.sha256(dst.read_bytes()).digest():
            raise RuntimeError(f'Backup mismatch: {src}')
for name in names:
    shutil.copy2(here/'staged_matlab'/name,target/name)
    assert (target/name).read_bytes()==(here/'staged_matlab'/name).read_bytes()
print(f'BACKUP_VERIFIED: {backup}')
print('INSTALLED: '+', '.join(names))
