"""Pure admission checks used by the read-only startup guard."""
from copy import deepcopy
import importlib.util
from pathlib import Path
import subprocess
from types import SimpleNamespace

import pytest

SCRIPT = Path(__file__).parents[1] / 'scripts' / 'trajectory_drive_guard.py'
spec = importlib.util.spec_from_file_location('trajectory_drive_guard', SCRIPT)
guard = importlib.util.module_from_spec(spec)
spec.loader.exec_module(guard)


def test_guard_can_be_executed_directly_for_symlink_install():
    result = subprocess.run([str(SCRIPT), '--help'], capture_output=True,
                            text=True, timeout=5)
    assert result.returncode == 0, result.stderr
    assert '--drive' in result.stdout
    assert 'stationary' in result.stdout


def status():
    return SimpleNamespace(protocol_version=4, boot_id=20, control_epoch=3,
                           mode=1, enabled_joint_mask=65, selected_joint_mask=65,
                           verified_joint_mask=127, pos_vel_supported_mask=127,
                           control_modes=[2, 1, 1, 1, 1, 1, 2], velocity_limit_max=[1.] * 7,
                           owner_source_id=99, lease_id=5, switching=False,
                           operation_state=2, fault_code=0, error_code=0,
                           disabled_verified=False, last_command_sequence=12)


def command():
    return SimpleNamespace(boot_id=20, control_epoch=3, source_id=99, lease_id=5,
                           control_mode=2, active_joint_mask=65, mode=1, sequence=11,
                           velocity_limit=[.2, 0, 0, 0, 0, 0, .2], position=[0.] * 7)


def test_ready_checks_actual_mode_identity_mask_capability_and_live_lease():
    s = status()
    assert guard.status_error(s, 'POS_VEL', 65, .2, 'ready') is None
    changes = {'protocol_version': 3, 'boot_id': 0, 'control_epoch': 0,
               'enabled_joint_mask': 127, 'selected_joint_mask': 1,
               'verified_joint_mask': 1, 'pos_vel_supported_mask': 1,
               'control_modes': [1] * 7, 'velocity_limit_max': [.1] * 7,
               'owner_source_id': 0, 'lease_id': 0, 'switching': True,
               'operation_state': 1, 'fault_code': 11, 'error_code': 10, 'mode': 3}
    for key, value in changes.items():
        changed = deepcopy(s)
        setattr(changed, key, value)
        assert guard.status_error(changed, 'POS_VEL', 65, .2, 'ready'), key


def test_disabled_proof_and_preflight_never_require_enabling_outputs():
    s = status()
    s.mode = 3
    s.enabled_joint_mask = s.lease_id = 0
    s.disabled_verified = True
    assert guard.status_error(s, 'POS_VEL', 65, .2, 'preflight') is None
    assert guard.status_error(s, 'MIT', 65, .2, 'preflight') is None
    s.control_modes[2] = 2
    assert guard.status_error(s, 'MIT', 65, .2, 'preflight')
    assert guard.status_error(s, 'MIT', 65, .2, 'disabled') is None
    s.disabled_verified = False
    assert guard.status_error(s, 'MIT', 65, .2, 'disabled')


def test_mit_ready_requires_no_v2_owner_and_all_axes_verified_mit():
    s = status()
    s.control_modes = [1] * 7
    s.owner_source_id = s.lease_id = 0
    assert guard.status_error(s, 'MIT', 65, .2, 'ready') is None
    s.control_modes[2] = 2
    assert guard.status_error(s, 'MIT', 65, .2, 'ready')


def test_guard_reports_first_fault_before_a_watchdog_latch():
    s = status()
    s.switching = True
    s.fault_code = 8
    first = guard.status_error(s, 'MIT', 65, .2, 'ready')
    assert first == 'fault_code=8 reason=CAN_TX firmware_seq=12 epoch=3 boot=20'
    s.fault_code = 11
    latest = guard.status_error(s, 'MIT', 65, .2, 'ready')
    assert latest.startswith('fault_code=11 reason=COMMAND_LOSS_LATCHED')
    assert guard.guard_failure({'first_fault': first, 'error': latest}) == f'first {first}, latest {latest}'
    assert guard.guard_failure({'first_fault': first, 'error': first}) == first
    assert guard.guard_failure({'error': None}) == 'insufficient progressing feedback'
    s.fault_code = 67
    assert guard.status_error(s, 'POS_VEL', 65, .2, 'preflight').startswith('fault_code=67 reason=firmware fault')


def test_command_must_match_firmware_identity_speed_mask_and_acknowledgement():
    s, c = status(), command()
    assert guard.command_matches(c, s, 'POS_VEL', 65, .2)
    for key, value in {'boot_id': 21, 'control_epoch': 2, 'source_id': 4, 'lease_id': 4,
                       'control_mode': 1, 'active_joint_mask': 127, 'mode': 3,
                       'velocity_limit': [.2] * 7, 'position': [1.] * 7, 'sequence': 13}.items():
        changed = deepcopy(c)
        setattr(changed, key, value)
        assert not guard.command_matches(changed, s, 'POS_VEL', 65, .2), key
    c.sequence = 0xffffffff
    s.last_command_sequence = 1
    assert guard.command_matches(c, s, 'POS_VEL', 65, .2)


@pytest.mark.parametrize('speed', [0, -1, float('nan'), float('inf')])
def test_nonfinite_or_nonpositive_speed_is_rejected(speed):
    assert guard.status_error(status(), 'POS_VEL', 65, speed, 'ready')


def test_stationary_requires_continuous_fresh_samples_and_small_motion():
    samples = [(0., [.2, -.1], [0., 0.]), (.1, [.201, -.1], [0., 0.]),
               (.2, [.202, -.1], [0., 0.]), (.3, [.203, -.1], [0., 0.])]
    assert guard.stationary_samples(samples, .31)
    assert not guard.stationary_samples(samples[:2], .11)
    assert not guard.stationary_samples(samples, .6)
    assert not guard.stationary_samples([samples[0], samples[-1], (.4, [.203, -.1], [0., 0.])], .41)
    changed = deepcopy(samples)
    changed[-1][2][0] = .03
    assert not guard.stationary_samples(changed, .31)
    changed = deepcopy(samples)
    changed[-1][1][0] = .22
    assert not guard.stationary_samples(changed, .31)


def test_plugin_identity_prevents_treating_another_publishers_lease_as_ready():
    s = status()
    runtime = dict(schema_version=1, managed=True, active=True, ready=True, motion_inhibited=False,
                   hold_for_switch=False, drive_mode='POS_VEL', joint_mask=65,
                   boot_id='20', control_epoch=3, source_id='99', lease_id=5, motor_speed_limit=.2)
    assert guard.runtime_matches(runtime, s, 'POS_VEL', 65, .2, 'ready')
    assert not guard.runtime_matches(runtime, s, 'POS_VEL', 65, .2, 'stationary')
    runtime['hold_for_switch'] = True
    assert guard.runtime_matches(runtime, s, 'POS_VEL', 65, .2, 'stationary')
    for key, value in {'ready': False, 'managed': False, 'active': False, 'motion_inhibited': True,
                       'source_id': '100', 'lease_id': 6, 'boot_id': '21', 'control_epoch': 2,
                       'joint_mask': 127, 'motor_speed_limit': .5, 'drive_mode': 'MIT'}.items():
        changed = dict(runtime, **{key: value})
        assert not guard.runtime_matches(changed, s, 'POS_VEL', 65, .2, 'ready'), key


def test_high_rate_status_repeats_do_not_count_as_command_progress():
    assert guard.acknowledgement_progress(None, 42) == 1
    assert guard.acknowledgement_progress(42, 42) == 0
    assert guard.acknowledgement_progress(42, 43) == 1
    assert guard.acknowledgement_progress(43, 42) == -1
    assert guard.acknowledgement_progress(0xffffffff, 0) == 1
    assert guard.acknowledgement_progress(0, 0xffffffff) == -1


def test_delayed_completed_query_never_renews_old_runtime_identity():
    reply = SimpleNamespace(success=True, message='{"boot_id":"20","control_epoch":3}')
    assert guard.runtime_reply(reply, 10., 10.49)['boot_id'] == '20'
    assert guard.runtime_reply(reply, 10., 10.5) is None
    assert guard.runtime_reply(reply, 10., 11.) is None
    assert guard.runtime_reply(reply, 10., 9.9) is None
    for success, message in [(False, '{}'), (True, 'bad json'), (True, '[]')]:
        assert guard.runtime_reply(SimpleNamespace(success=success, message=message), 10., 10.1) is None
