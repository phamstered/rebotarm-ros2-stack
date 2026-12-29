"""ROS-independent trajectory-home admission, motion bounds and terminal evidence."""
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace as Obj
import xml.etree.ElementTree as ET

import pytest

PKG = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG / 'scripts'))
import trajectory_home as home
sys.path.pop(0)


def status(seq=12, **changes):
    values = dict(protocol_version=4, boot_id=20, control_epoch=3, mode=1,
                  enabled_joint_mask=127, selected_joint_mask=127, verified_joint_mask=127,
                  pos_vel_supported_mask=127, control_modes=[2] * 7, velocity_limit_max=[1.] * 7,
                  position_min=[-3.] * 7, position_max=[3.] * 7, owner_source_id=99,
                  lease_id=5, switching=False, operation_state=2, fault_code=0, error_code=0,
                  disabled_verified=False, last_command_sequence=seq)
    return Obj(**dict(values, **changes))


def runtime(**changes):
    values = dict(schema_version=1, managed=True, active=True, ready=True, drive_mode='POS_VEL',
                  joint_mask=127, manager_pid=321, motor_speed_limit=.2, first_pos_vel_ack=True,
                  motion_inhibited=False, hold_for_switch=False, boot_id='20', control_epoch=3,
                  source_id='99', lease_id=5)
    return dict(values, **changes)


def command(sequence, q):
    return Obj(boot_id=20, control_epoch=3, source_id=99, lease_id=5, control_mode=2,
               active_joint_mask=127, mode=1, sequence=sequence, velocity_limit=[.2] * 7, position=q)


def test_cli_requires_confirmation_and_positive_pid_before_ros():
    script = str(PKG / 'scripts' / 'trajectory_home.py')
    for args in ([], ['--support'], ['--support-confirmed', '--manager-pid', '0']):
        result = subprocess.run([script, *args], capture_output=True, text=True, timeout=5)
        assert result.returncode == 2 and 'usage:' in result.stderr


def limits():
    body = ET.parse(PKG.parents[1] / 'rebotarm_gazebo/urdf/rebotarm.urdf').getroot()
    control = ET.parse(PKG / 'urdf/rebotarm.arm.micro_ros.xacro').find('ros2_control')
    body.append(control)
    return home.arm_limits(ET.tostring(body))


def test_running_model_and_six_axis_home_only():
    bounds = limits()
    q = [-.4, .004, -.2, .05, .1, 0., -1.]
    measured = list(q)
    start, ms = home.home_plan(q, [-.4, 0., -.2, .05, .1, 0., -1.], bounds, status(), .2)
    assert start == [-.4, 0., -.2, .05, .1, 0.]
    assert q == measured
    assert 3000 <= ms <= 3001
    assert home.home_plan([.05] + [0.] * 5 + [-1.], [0.] * 7, bounds, status(), .2) is None
    assert home.home_plan([.050001] + [0.] * 5, [.05] + [0.] * 5, bounds, status(), .2)
    with pytest.raises(RuntimeError):
        home.arm_limits('<robot/>')


@pytest.mark.parametrize('q,ref,cap,opts', [
    ([0., .02, 0., 0., 0., 0.], [0.] * 6, .2, {}),
    ([.1] * 6, [0.] * 6, .2, {}),
    ([-.3] * 6, [-.3] * 6, .2, {'position_min': [-.29] * 7}),
    ([-.3] * 6, [-.3] * 6, .2, {'position_max': [-.1] * 7}),
    ([-.3] * 6, [-.3] * 6, .2, {'position_min': [float('nan')] * 7}),
    ([-.3] * 6, [-.3] * 6, .001, {}),
    ([-.3] * 6, [-.3] * 6, 0., {}),
    ([-.3] * 6, [-.3] * 6, float('nan'), {}),
    ([-.3] * 6, [-.1] * 6, .2, {}),
    ([float('nan')] * 6, [-.1] * 6, .2, {}),
])
def test_refuses_invalid_or_unachievable_home(q, ref, cap, opts):
    with pytest.raises(RuntimeError):
        home.home_plan(q, ref, limits(), status(**opts), cap)


@pytest.mark.parametrize('changes', [
    dict(managed=False), dict(active=False), dict(drive_mode='MIT'), dict(hold_for_switch=True),
    dict(motion_inhibited=True), dict(first_pos_vel_ack=False), dict(motor_speed_limit=2.),
    dict(manager_pid=322), dict(joint_mask=65), dict(source_id='100'), dict(lease_id=7),
])
def test_ownership_profile_and_initial_ack_are_mandatory(changes):
    with pytest.raises(RuntimeError):
        home.Evidence(runtime(**changes), status(), manager_pid=321)


@pytest.mark.parametrize('changes', [
    dict(boot_id=21), dict(owner_source_id=100), dict(control_epoch=4), dict(lease_id=10),
    dict(enabled_joint_mask=63), dict(control_modes=[1] * 7), dict(fault_code=11),
    dict(verified_joint_mask=63), dict(mode=3), dict(switching=True),
])
def test_session_cannot_rebind_mid_home(changes):
    evidence = home.Evidence(runtime(), status())
    with pytest.raises(RuntimeError):
        evidence.observe_status(status(13, **changes), 1.)


def test_requires_unique_active_arm_jtc_and_no_conflicting_controller():
    jsb = Obj(name='joint_state_broadcaster', state='active')
    jtc = Obj(name='arm_trajectory_controller', state='active',
              type='joint_trajectory_controller/JointTrajectoryController',
              claimed_interfaces=[n + '/' + it for n in home.ARM for it in ('position', 'velocity')])
    home.check_controllers([jsb, jtc], 63)
    with pytest.raises(RuntimeError):
        home.check_controllers([jsb, jtc, Obj(name='teleop', state='active')], 63)
    with pytest.raises(RuntimeError):
        home.check_controllers([jsb, jtc], 127)
    jtc.claimed_interfaces.pop()
    with pytest.raises(RuntimeError):
        home.check_controllers([jsb, jtc], 63)


def test_joint_order_gripper_aliases_and_source_age():
    msg = Obj(name=['gripper_finger_left_joint'] + home.ARM, velocity=[0.] * 7, position=list(range(7)),
              header=Obj(stamp=Obj(sec=1, nanosec=0)))
    assert home.joint_values(msg, 127)[0] == [1, 2, 3, 4, 5, 6, 0]
    msg.name[0] = 'joint7'
    assert home.joint_values(msg, 63)[0] == [1, 2, 3, 4, 5, 6]
    msg.velocity[0] = float('nan')
    with pytest.raises(RuntimeError):
        home.joint_values(msg, 127)
    msg.name[0] = 'joint1'
    with pytest.raises(RuntimeError):
        home.joint_values(msg, 63)
    assert home.stamp(msg, 1100000000) == 1000000000
    for now in (949999999, 1500000000):
        with pytest.raises(RuntimeError):
            home.stamp(msg, now)


def sample(evidence, seq, at, q=0., speed=0.):
    positions = [q] + [0.] * 5 + [-1.]
    evidence.samples.append((at, positions, [0.] * 6 + [speed]))
    evidence.commands.append((at, command(seq, positions)))
    evidence.observe_status(status(seq), at)


def test_stationary_requires_repeated_advancing_acks_and_new_post_hold_samples():
    evidence = home.Evidence(runtime(), status())
    for i in range(3):
        sample(evidence, 13, i * .13)
    assert not evidence.stationary(.26, True)
    sample(evidence, 14, .38)
    sample(evidence, 15, .48)
    assert evidence.stationary(.48, True)
    assert not evidence.stationary(.70, True)
    evidence.phase = 'stationary'
    evidence.reset()
    assert not evidence.stationary(.48, True)
    with pytest.raises(RuntimeError):
        evidence.check_runtime(runtime())
    evidence.check_runtime(runtime(hold_for_switch=True))
    for i in range(3):
        sample(evidence, 16+i, 1. + i * .15, q=.06)
    assert evidence.stationary(1.3)
    assert not evidence.stationary(1.3, True)
    sample(evidence, 19, 1.4, q=.06, speed=.03)
    assert not evidence.stationary(1.4)
    with pytest.raises(RuntimeError, match='regressed'):
        evidence.observe_status(status(18), 1.5)


def test_only_correlated_new_disable_with_same_boot_and_epoch_finishes():
    evidence = home.Evidence(runtime(), status())
    stop = Obj(mode=3, sequence=13, **{f: [0.] * 7 for f in ('position', 'velocity', 'kp', 'kd', 'effort')})
    with pytest.raises(RuntimeError):
        evidence.observe_stop(stop)
    evidence.phase = 'disabled'
    closed = status(13, mode=3, enabled_joint_mask=0, lease_id=0, disabled_verified=True)
    evidence.observe_status(closed, 1.)
    assert not evidence.confirmations
    evidence.observe_stop(stop)
    for i in range(3):
        evidence.observe_status(closed, 1.1 + .05*i)
    assert evidence.confirmations == 3
    closed.disabled_verified = False
    evidence.observe_status(closed, 1.3)
    assert not evidence.confirmations
    closed.boot_id = 42
    with pytest.raises(RuntimeError):
        evidence.observe_status(closed, 1.4)


def test_idle_bridge_publisher_does_not_mask_duplicate_hardware_nodes():
    bridge = Obj(node_name='easy_debug_bridge', node_namespace='/')
    hardware = Obj(node_name='microros_stm32h723_hardware', node_namespace='/')
    assert home.unique_hardware_publisher([bridge, hardware])
    assert not home.unique_hardware_publisher([bridge])
    assert not home.unique_hardware_publisher([bridge, hardware, hardware])


@pytest.mark.parametrize('initial,failure,expected', [
    (-.2, None, ['move', 'hold_for_switch', 'disable']),
    (.02, None, ['hold_for_switch', 'disable']),
    (-.2, 'move', ['move']),
    (-.2, 'missed-zero', ['move']),
    (-.2, 'hold_for_switch', ['move', 'hold_for_switch']),
    (-.2, 'moved-after-hold', ['move', 'hold_for_switch']),
    (-.2, 'hold-not-latched', ['move', 'hold_for_switch']),
    (-.2, 'disable', ['move', 'hold_for_switch', 'disable']),
    (-.2, 'lost-disable-receipt', ['move', 'hold_for_switch', 'disable']),
])
def test_transaction_never_replays_or_releases_on_partial_evidence(initial, failure, expected):
    evidence = home.Evidence(runtime(), status())
    operations = []

    def mutate(name):
        operations.append(name)
        if name == failure:
            raise RuntimeError('operation result unknown')

    def move(start, ms):
        assert len(start) == 6 and start[0] == initial and ms > 0
        mutate('move')

    def check_idle(at_zero):
        latch = evidence.phase == 'stationary' and failure != 'hold-not-latched'
        evidence.check_runtime(runtime(hold_for_switch=latch))
        assert evidence.stationary(home.time.monotonic(), at_zero)

    def wait_for(predicate, _seconds, _stage):
        now = home.time.monotonic()
        assert not evidence.samples
        if evidence.phase == 'disabled':
            receipt = failure != 'lost-disable-receipt'
            stop = Obj(mode=3, sequence=100, **{f: [0.] * 7
                       for f in ('position', 'velocity', 'kp', 'kd', 'effort')})
            evidence.observe_stop(stop)
            closed = status(100, mode=3, enabled_joint_mask=0, lease_id=0, disabled_verified=receipt)
            for _ in range(3):
                evidence.observe_status(closed, now)
        else:
            position = initial if not operations or failure == 'missed-zero' else 0.
            speed = .03 if failure == 'moved-after-hold' and evidence.phase == 'stationary' else 0.
            for offset in (.3, .15, 0.):
                sample(evidence, evidence.last_sequence + 1, now - offset, position, speed)
        if not predicate():
            raise RuntimeError('waiting for fresh evidence')

    args = (evidence, limits(), home.time.monotonic() + 60, wait_for, check_idle, move, mutate)
    if failure:
        with pytest.raises(RuntimeError):
            home.complete_home(*args)
    else:
        home.complete_home(*args)
    assert operations == expected


def test_gravity_pos_vel_home_binds_controller_and_runtime():
    live = runtime(identification='gravity_pos_vel', launch_drive_mode='POS_VEL', prepared=False,
                   gravity_profiles_version=1, first_mit_ack=False)
    proof = home.Evidence(live, status())
    assert proof.action_name == '/gravity_id_arm_controller/follow_joint_trajectory'
    for invalid in (dict(identification='none'), dict(identification='gravity'), dict(lease_id=8),
                    dict(source_id='100'), dict(launch_drive_mode='MIT'), dict(prepared=True),
                    dict(first_mit_ack=True), dict(gravity_profiles_version=0)):
        with pytest.raises(RuntimeError):
            proof.check_runtime(dict(live, **invalid))
    with pytest.raises(RuntimeError):
        home.Evidence(runtime(identification='gravity'), status())
    with pytest.raises(RuntimeError):
        home.check_controllers([], 63, True)
