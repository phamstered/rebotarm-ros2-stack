"""Regression tests for the checked external patch and RViz-only launcher."""
import importlib.util
from pathlib import Path
import subprocess
import sys
import tempfile
import types
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[3]


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class HandeyeSetupTest(unittest.TestCase):
    def test_two_independent_patches_to_one_header_share_original_backup(self):
        module = load('patch_handeye_header', ROOT / 'scripts/apply_handeye_humble_patch.py')
        with tempfile.TemporaryDirectory() as temp:
            repo = Path(temp)
            subprocess.run(['git', 'init', '-q', str(repo)], check=True)
            source = repo / module.TARGET
            source.parent.mkdir(parents=True)
            original = 'first\ncontext1\ncontext2\ncontext3\ncontext4\nsecond\n'
            source.write_text(original)
            patches = []
            for i, (old, new) in enumerate([('first', 'fixed first'), ('second', 'fixed second')], 1):
                p = repo / f'{i}.patch'
                hunk = (f'@@ -1,2 +1,2 @@\n-{old}\n+{new}\n context1\n' if i == 1 else
                        f'@@ -5,2 +5,2 @@\n context4\n-{old}\n+{new}\n')
                p.write_text(f'--- a/{module.TARGET}\n+++ b/{module.TARGET}\n' + hunk)
                patches.append((p, module.TARGET))
            with patch.object(module, 'PATCHES', patches):
                module.apply_patch(repo)
                self.assertEqual(source.read_text(), original.replace('first', 'fixed first').replace('second', 'fixed second'))
                self.assertEqual(module.apply_patch(repo), 'already applied')
                backups = list((repo / '.handeye-patch-backups').glob('*/' + str(module.TARGET)))
                self.assertEqual(len(backups), 1)
                self.assertEqual(backups[0].read_text(), original)

    def test_partial_old_install_is_upgraded_only_after_all_patches_check(self):
        module = load('patch_handeye_upgrade', ROOT / 'scripts/apply_handeye_humble_patch.py')
        with tempfile.TemporaryDirectory() as temp:
            repo = Path(temp)
            subprocess.run(['git', 'init', '-q', str(repo)], check=True)
            source = repo / module.TARGET
            header = repo / module.HEADER
            source.parent.mkdir(parents=True)
            header.parent.mkdir(parents=True)
            source.write_text('new source\n')
            header.write_text('old header\n')
            p1, p2 = repo / 'source.patch', repo / 'header.patch'
            p1.write_text(f'--- a/{module.TARGET}\n+++ b/{module.TARGET}\n@@ -1 +1 @@\n-old source\n+new source\n')
            p2.write_text(f'--- a/{module.HEADER}\n+++ b/{module.HEADER}\n@@ -1 +1 @@\n-old header\n+new header\n')
            with patch.object(module, 'PATCHES', [(p1, module.TARGET), (p2, module.HEADER)]):
                self.assertIn('applied;', module.apply_patch(repo))
                self.assertEqual(source.read_text(), 'new source\n')
                self.assertEqual(header.read_text(), 'new header\n')
                self.assertEqual(module.apply_patch(repo), 'already applied')
                source.write_text('old source\n')
                header.write_text('incompatible header\n')
                with self.assertRaisesRegex(RuntimeError, 'no files changed'):
                    module.apply_patch(repo)
                self.assertEqual(source.read_text(), 'old source\n')

    def test_patch_is_checked_idempotent_and_preserves_existing_content(self):
        module = load('patch_handeye', ROOT / 'scripts/apply_handeye_humble_patch.py')
        with tempfile.TemporaryDirectory() as temp:
            repo = Path(temp)
            subprocess.run(['git', 'init', '-q', str(repo)], check=True)
            target = repo / module.TARGET
            target.parent.mkdir(parents=True)
            target.write_text('user customization\nold\n')
            patch_file = repo / 'test.patch'
            patch_file.write_text(f'--- a/{module.TARGET}\n+++ b/{module.TARGET}\n@@ -2 +2 @@\n-old\n+new\n')
            self.assertIn('no files changed', module.apply_patch(repo, patch_file, True))
            self.assertEqual(target.read_text(), 'user customization\nold\n')
            self.assertIn('applied;', module.apply_patch(repo, patch_file))
            self.assertEqual(target.read_text(), 'user customization\nnew\n')
            self.assertEqual(module.apply_patch(repo, patch_file), 'already applied')
            backups = list((repo / '.handeye-patch-backups').glob('*/' + str(module.TARGET)))
            self.assertEqual(len(backups), 1)
            self.assertEqual(backups[0].read_text(), 'user customization\nold\n')
            target.write_text('incompatible source\n')
            with self.assertRaisesRegex(RuntimeError, 'no files changed'):
                module.apply_patch(repo, patch_file)
            self.assertEqual(target.read_text(), 'incompatible source\n')

    def test_launcher_supplies_model_and_remaps_only_feedback(self):
        cfg = types.SimpleNamespace(package_path=Path('/pkg'),
                                    **{k: {k: k} for k in ['robot_description', 'robot_description_semantic',
                                       'robot_description_kinematics', 'planning_pipelines', 'joint_limits']})
        class Builder:
            def __init__(self, *a, **kw): pass
            def to_moveit_configs(self): return cfg
        modules = {
            'launch': types.SimpleNamespace(LaunchDescription=lambda x: x),
            'launch.actions': types.SimpleNamespace(DeclareLaunchArgument=lambda n, **kw: (n, kw)),
            'launch.substitutions': types.SimpleNamespace(LaunchConfiguration=lambda x: ('arg', x)),
            'launch_ros.actions': types.SimpleNamespace(Node=lambda **kw: kw),
            'moveit_configs_utils': types.SimpleNamespace(MoveItConfigsBuilder=Builder),
        }
        with patch.dict(sys.modules, modules):
            actions = load('handeye_launch', ROOT / 'src/rebotarm_moveit_config/launch/handeye_rviz.launch.py').generate_launch_description()
        self.assertEqual(len(actions), 3)
        node = actions[-1]
        self.assertEqual((node['package'], node['executable']), ('rviz2', 'rviz2'))
        self.assertIn(cfg.robot_description, node['parameters'])
        self.assertIn(cfg.robot_description_semantic, node['parameters'])
        self.assertIn({'use_sim_time': False}, node['parameters'])
        self.assertEqual(node['remappings'], [('joint_states', ('arg', 'joint_states_topic'))])
        self.assertEqual(actions[1][1]['default_value'], '/robot_feedback/joint_states')


if __name__ == '__main__':
    unittest.main()
