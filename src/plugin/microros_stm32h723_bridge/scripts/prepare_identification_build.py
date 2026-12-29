#!/usr/bin/env python3
"""Archive the isolated Humble artifacts of the retired Action before rebuilding."""

import argparse
from pathlib import Path
import tempfile


PACKAGE = 'microros_stm32h723_bridge'
OLD_ACTION = Path('share') / PACKAGE / 'action' / 'GravityIdentification.action'
OLD_PY = Path('rosidl_generator_py') / PACKAGE / 'action' / '_gravity_identification.py'


def present(path):
    # With --symlink-install the link can be dangling after upgrading the sources.
    return path.exists() or path.is_symlink()


def prepare(root, archive=False):
    if not (root / 'src/plugin' / PACKAGE / 'action/Identification.action').is_file():
        raise ValueError('Run at the root of the updated rebotarm-ros2-stack workspace')
    build, install = root / 'build', root / 'install'
    if present(install / OLD_ACTION):
        raise ValueError('Shared install detected. Rebuild in a clean workspace, leaving this overlay intact')
    if not (present(build / PACKAGE / OLD_PY) or present(install / PACKAGE / OLD_ACTION)):
        return None
    paths = [build, install, root / 'log', build / PACKAGE, install / PACKAGE]
    if any(p.is_symlink() or (p.exists() and not p.is_dir()) for p in paths):
        raise ValueError('Non-standard or linked workspace. Use a clean build and install base')
    if not archive:
        raise ValueError('Legacy action detected. With controllers stopped, rerun with --archive, then rebuild')
    log = root / 'log'
    log.mkdir(exist_ok=True)
    slot = Path(tempfile.mkdtemp(prefix='before-identification-v2-', dir=log))
    (slot / 'COLCON_IGNORE').touch()
    moved = []
    try:
        for base in (build, install):
            source = base / PACKAGE
            if not source.exists():
                continue
            dest = slot / base.name / PACKAGE
            dest.parent.mkdir()
            source.rename(dest)
            moved.append((source, dest))
    except OSError:
        for source, dest in reversed(moved):
            dest.rename(source)
        raise
    return slot


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--archive', action='store_true', help='move old build and install trees into log/')
    try:
        saved = prepare(Path.cwd(), parser.parse_args().archive)
    except (ValueError, OSError) as error:
        parser.error(str(error))
    print('Archived in ' + str(saved) if saved else 'No legacy identification build found')
