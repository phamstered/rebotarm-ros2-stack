#!/usr/bin/env python3
"""Apply the scoped external MoveIt Calibration compatibility patch, fail closed."""
import argparse
from datetime import datetime, timezone
from pathlib import Path
import shutil
import subprocess

TARGET = Path('moveit_calibration_gui/handeye_calibration_rviz_plugin/src/handeye_control_widget.cpp')
PATCH = Path(__file__).resolve().parent / 'patches/moveit-calibration-humble-sampling.patch'
HEADER = Path('moveit_calibration_gui/handeye_calibration_rviz_plugin/include/moveit/handeye_calibration_rviz_plugin/handeye_control_widget.h')
SLOT_PATCH = PATCH.with_name('moveit-calibration-humble-unused-slot.patch')
DISPLAY = HEADER.with_name('handeye_calibration_display.h')
PATCHES = [(PATCH, TARGET), (SLOT_PATCH, HEADER),
           (PATCH.with_name('moveit-calibration-humble-tf-lifetime.patch'), HEADER),
           (PATCH.with_name('moveit-calibration-humble-display-init.patch'), DISPLAY)]


def apply_patch(repo, patch=None, dry_run=False):
    repo = Path(repo).resolve()
    target = repo / TARGET
    if not target.is_file() or target.is_symlink():
        raise RuntimeError(f'Expected regular source file: {target}')

    def git(args, patches):
        return subprocess.run(['git', '-C', str(repo), 'apply', *args, *map(str, patches)],
                              capture_output=True, text=True)

    candidates = [(patch, TARGET)] if patch is not None else PATCHES
    pending = []
    for item, source in candidates:
        path = repo / source
        if not path.is_file() or path.is_symlink():
            raise RuntimeError(f'Expected regular source file: {path}')
        if git(['--reverse', '--check'], [item]).returncode != 0:
            pending.append((item, source))
    if not pending:
        return 'already applied'
    patches = [item for item, _ in pending]
    check = git(['--check'], patches)
    if check.returncode:
        raise RuntimeError('Patch does not match this source version; no files changed.\n' + check.stderr)
    if dry_run:
        return 'patch applies; no files changed'
    stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
    backup = repo / '.handeye-patch-backups' / stamp
    for _, source in pending:
        destination = backup / source
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(repo / source, destination)
    result = git([], patches)
    if result.returncode:
        raise RuntimeError(result.stderr)
    return f'applied; original source saved at {backup}'


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('repository', type=Path)
    parser.add_argument('--dry-run', action='store_true')
    args = parser.parse_args()
    print(apply_patch(args.repository, dry_run=args.dry_run))
