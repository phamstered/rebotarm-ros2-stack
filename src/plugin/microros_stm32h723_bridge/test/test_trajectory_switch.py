"""Resident lifecycle contracts with no DDS or device."""
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / 'scripts'))
try:
    import trajectory_switch as switch
finally:
    sys.path.pop(0)


def arguments(target='MIT', gripper='true'):
    return ['--drive', target, '--speed', '0.2', '--gripper', gripper,
            '--manager-pid', '54', '--boot-id', '84', '--control-epoch', '12',
            '--disable-sequence', '458', '--support-confirmed']


@pytest.mark.parametrize('field,bad', [
    ('--speed', 'nan'), ('--speed', 'inf'), ('--speed', '0'), ('--manager-pid', '1'),
    ('--gripper', '1'), ('--boot-id', str(2**64)), ('--control-epoch', str(2**32-1)),
    ('--disable-sequence', '0'), ('--drive', 'MIT2'),
])
def test_invalid_request(field, bad):
    argv = arguments()
    argv[argv.index(field)+1] = bad
    with pytest.raises(SystemExit):
        switch.options(argv)


def test_confirmation_cannot_be_omitted():
    with pytest.raises(SystemExit):
        switch.options(arguments()[:-1])


@pytest.mark.parametrize('target,gripper,mask', [('MIT', 'true', 127), ('POS_VEL', 'false', 63)])
def test_exclusive_origin(target, gripper, mask):
    args = switch.options(arguments(target, gripper))
    assert args.mask == mask
    states = dict.fromkeys(switch.CONTROLLERS, 'inactive')
    states[switch.ARM] = states['joint_state_broadcaster'] = 'active'
    if mask == 127:
        states[switch.GRIPPER] = 'active'
    else:
        del states[switch.GRIPPER]
    ack = 'first_pos_vel_ack'
    if target == 'POS_VEL':
        states[switch.GRAVITY] = 'active'
        ack = 'first_mit_ack'
    current = dict(active=True, drive_mode=args.previous, ready=False, resident_switch=True,
                   prepared=False, hold_for_switch=True, joint_mask=mask, **{ack: True})
    switch.check_origin(args, current, states)
    for key in current:
        with pytest.raises(RuntimeError, match='confirmed prior hold'):
            switch.check_origin(args, {**current, key: None}, states)
    for name in states:
        with pytest.raises(RuntimeError, match='exclusive'):
            switch.check_origin(args, current, {**states, name: 'unconfigured'})
    with pytest.raises(RuntimeError, match='exclusive'):
        switch.check_origin(args, current, {**states, 'extra': 'active'})


@pytest.mark.parametrize('active', [False, True])
def test_firmware_identity_bound_to_exact_next_epoch(active):
    args = switch.options(arguments())
    status = dict(active=active, launch_drive_mode='POS_VEL', drive_mode='MIT', managed=True,
                  resident_switch=True, manager_pid=54, joint_mask=127, prepared=not active,
                  control_epoch=13 if active else 12, boot_id='84', motor_speed_limit=.2)
    switch.check_runtime(args, 'POS_VEL', status)
    for key in status:
        with pytest.raises(RuntimeError):
            switch.check_runtime(args, 'POS_VEL', {**status, key: None})
    for delta in (-1, 1):
        with pytest.raises(RuntimeError):
            switch.check_runtime(args, 'POS_VEL', {**status, 'control_epoch': status['control_epoch'] + delta})
    with pytest.raises(RuntimeError):
        switch.check_runtime(args, 'MIT', status)


@pytest.mark.parametrize('drive,expected', [('MIT', .1), ('POS_VEL', .05)])
def test_arm_goal_profile(drive, expected):
    goals = switch.tolerances(Path(__file__).parents[1] / 'config', drive)
    assert goals == {f'constraints.joint{i}.goal': expected for i in range(1, 7)}


@pytest.mark.parametrize('timeout', [False, True])
def test_rejected_or_unknown_prepare_never_replays(timeout):
    calls = []

    def send(client, request):
        calls.append(request)
        if timeout:
            raise RuntimeError('result unknown')
        return SimpleNamespace(success=False, message='rejected')

    peer = switch.Resident.__new__(switch.Resident)
    peer.args = switch.options(arguments())
    peer.prepare = SimpleNamespace(srv_type=SimpleNamespace(Request=SimpleNamespace))
    peer.mutate = send
    with pytest.raises(RuntimeError, match='result unknown' if timeout else 'rejected'):
        peer.arm_next()
    assert calls == [SimpleNamespace(manager_pid=54, boot_id=84, control_epoch=12, disable_sequence=458,
                                     joint_mask=127, current_drive='POS_VEL', target_drive='MIT',
                                     velocity_limit=.2)]


def test_manager_discovery_profile_is_scoped_to_managed_launch(tmp_path):
    import os
    import subprocess
    import xml.etree.ElementTree as ET

    root = Path(__file__).parents[4]
    profile = tmp_path / ('install/microros_stm32h723_bridge/share/'
                          'microros_stm32h723_bridge/config/fastdds_trajectory.xml')
    profile.parent.mkdir(parents=True)
    profile.write_bytes((Path(__file__).parents[1] / 'config/fastdds_trajectory.xml').read_bytes())
    xml = ET.parse(profile)
    ns = {'p': 'http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles'}
    assert xml.find('.//p:leaseAnnouncement/p:nanosec', ns).text == '350000000'
    assert xml.find('.//p:leaseAnnouncement/p:sec', ns).text == '0'
    assert xml.find('.//p:useBuiltinTransports', ns).text == 'false'
    assert [e.text for e in xml.findall('.//p:transport_descriptor/p:type', ns)] == ['UDPv4']
    source = (root / 'scripts/start_arm_teleop.sh').read_text()
    body = source.split('# Process-scoped transport begin.', 1)[1].split('# Process-scoped transport end.', 1)[0]
    body = '# Process-scoped transport begin.' + body + '\necho "${FASTRTPS_DEFAULT_PROFILES_FILE:-${FASTDDS_DEFAULT_PROFILES_FILE:-}}"'
    default = tmp_path / 'src/joint_state_relay/config/fastdds_udp.xml'
    default.parent.mkdir(parents=True)
    default.touch()

    def selected(mode, **extra):
        env = dict(PATH=os.environ['PATH'], WORKSPACE_DIR=str(tmp_path), TRAJECTORY_PROFILE=mode, **extra)
        return subprocess.check_output(['bash', '-c', body], env=env, text=True).splitlines()[-1]

    assert selected('') == str(default)
    assert selected('trajectory_mit', RMW_IMPLEMENTATION='rmw_cyclonedds_cpp') == str(default)
    for mode in ('trajectory_mit', 'trajectory_pos_vel'):
        assert selected(mode) == str(profile)
        for key in ('FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE'):
            assert selected(mode, **{key: '/custom.xml'}) == '/custom.xml'
    profile.unlink()
    assert selected('trajectory_mit') == str(default)
