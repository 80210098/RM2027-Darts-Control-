"""Install reviewed Ozone integration into the user's existing MATLAB workflow."""
from pathlib import Path
from datetime import datetime
import hashlib
import json
import shutil

here = Path(__file__).resolve().parent
target = Path('/Users/chen/Documents/Codex/2026-10-19/pid-matlab/outputs/m3508_pid')
manifest = json.loads((here / 'original_manifest.json').read_text())
stage = here / 'staged_matlab'
if not target.is_dir():
    raise SystemExit(f'MATLAB workflow does not exist: {target}')
# Refuse to clobber edits made since the files were reviewed.
for name, expected in manifest.items():
    path = target / name
    actual = hashlib.sha256(path.read_bytes()).hexdigest() if path.is_file() else None
    if actual != expected:
        raise SystemExit(f'File changed since review; inspect before installing: {path}')
backup = target / ('backup_before_ozone_' + datetime.now().strftime('%Y%m%d_%H%M%S'))
backup.mkdir()
for name in manifest:
    destination = target / name
    if destination.is_file():
        shutil.copy2(destination, backup / name)
    shutil.copy2(stage / name, destination)
print(f'Installed {len(manifest)} files into {target}')
print(f'Original files backed up in {backup}')
