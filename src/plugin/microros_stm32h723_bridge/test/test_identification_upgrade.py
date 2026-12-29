from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import prepare_identification_build as migration  # noqa: E402


@pytest.fixture
def root(tmp_path):
    file = tmp_path / 'src/plugin' / migration.PACKAGE / 'action/Identification.action'
    file.parent.mkdir(parents=True)
    file.touch()
    return tmp_path


@pytest.mark.parametrize('marker', ['python', 'dangling'])
def test_upgrade_only_moves_the_plugin_and_is_idempotent(root, marker):
    build = root / 'build' / migration.PACKAGE
    install = root / 'install' / migration.PACKAGE
    for tree in (build, install):
        tree.mkdir(parents=True)
        (tree / 'same').touch()
        (tree.parent / 'another-package').touch()
    if marker == 'python':
        path = build / migration.OLD_PY
        path.parent.mkdir(parents=True)
        path.touch()
    else:
        path = install / migration.OLD_ACTION
        path.parent.mkdir(parents=True)
        path.symlink_to(root / 'missing')
    with pytest.raises(ValueError, match='--archive'):
        migration.prepare(root)
    assert migration.present(path)
    saved = migration.prepare(root, True)
    assert (saved / 'COLCON_IGNORE').exists()
    for tree in (build, install):
        assert (saved / tree.relative_to(root) / 'same').is_file()
        assert not tree.exists()
        assert (tree.parent / 'another-package').is_file()
    assert migration.prepare(root, True) is None


def test_does_not_move_shared_or_symlinked_trees(root):
    assert migration.prepare(root, True) is None
    shared = root / 'install' / migration.OLD_ACTION
    shared.parent.mkdir(parents=True)
    shared.touch()
    with pytest.raises(ValueError, match='Shared install'):
        migration.prepare(root, True)
    assert shared.is_file()
    shared.unlink()
    other = root / 'elsewhere'
    path = other / migration.OLD_PY
    path.parent.mkdir(parents=True)
    path.touch()
    (root / 'build').mkdir()
    (root / 'build' / migration.PACKAGE).symlink_to(other)
    with pytest.raises(ValueError, match='linked workspace'):
        migration.prepare(root, True)
    assert path.is_file()
