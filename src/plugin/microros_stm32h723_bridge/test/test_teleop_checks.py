"""Run the startup script's command-subscriber gate with delayed ROS discovery."""
from pathlib import Path
import os
import signal
import shlex
import subprocess
import sys
import time

import pytest


SCRIPT = Path(__file__).parents[4] / 'scripts' / 'start_arm_teleop.sh'


def run_gate(tmp_path, subscribers):
    script = SCRIPT.read_text()
    gate = script.split('subscriber_deadline=$((SECONDS + RELAY_START_TIMEOUT))', 1)[1]
    gate = 'subscriber_deadline=$((SECONDS + RELAY_START_TIMEOUT))' + gate.split(
        'ack_deadline=$((SECONDS + STM32_STATE_TIMEOUT))', 1)[0]
    (tmp_path / 'count').write_text('0')
    mock = '''
        # Drop Bash's wall clock before simulating elapsed time. Otherwise
        # crossing a second boundary advances both clocks in a single poll.
        unset SECONDS
        SECONDS=0
        RELAY_START_TIMEOUT=4
        timeout() { shift; "$@"; }
        sleep() { SECONDS=$((SECONDS + 1)); }
        pass() { echo "$*"; }
        ros2() {
            echo "$*" >> "$ROOT/calls"
            n=$(cat "$ROOT/count")
            echo $((n + 1)) > "$ROOT/count"
            if (( n == 0 )); then echo 'Subscription count: 0';
            else echo "Subscription count: $SUBSCRIBERS"; fi
        }
    '''
    result = subprocess.run(['bash', '-c', mock + gate], text=True, capture_output=True,
                            env=dict(os.environ, ROOT=str(tmp_path), SUBSCRIBERS=str(subscribers)),
                            timeout=5)
    return result, (tmp_path / 'calls').read_text()


def test_retries_direct_discovery_instead_of_accepting_stale_daemon_cache(tmp_path):
    result, calls = run_gate(tmp_path, 1)
    assert result.returncode == 0, result.stderr
    assert calls.count('--no-daemon --spin-time 1') == 2
    assert 'has 1 subscriber' in result.stdout


def test_missing_subscriber_still_blocks_startup_after_bounded_wait(tmp_path):
    result, calls = run_gate(tmp_path, 0)
    assert result.returncode != 0
    assert calls.count('--no-daemon --spin-time 1') == 4
    assert 'discovery timeout' in result.stderr


@pytest.mark.parametrize('safe_stop_mode', ['accepted', 'rejected', 'no_controller'])
def test_signal_cleanup_reaps_owned_groups_only_after_safe_stop(tmp_path, safe_stop_mode):
    source = SCRIPT.read_text()
    functions = 'safe_stop_ros2_control() {' + source.split(
        'safe_stop_ros2_control() {', 1)[1].split(
            'stage "ROS environment', 1)[0]
    # Model ROS launchers that terminate with SIGINT status while the shell is
    # waiting for the same relay process. No ROS topics or production PIDs.
    child = shlex.quote(sys.executable) + ' -c ' + shlex.quote(
        'import signal,sys,time; '
        'signal.signal(signal.SIGINT, lambda *_: sys.exit(130)); time.sleep(60)')
    safe_stop_mock = '' if safe_stop_mode == 'no_controller' else (
        f'safe_stop_ros2_control() {{ return {0 if safe_stop_mode == "accepted" else 1}; }}\n')
    script = tmp_path / 'supervisor.sh'
    script.write_text('set -euxo pipefail\n' + functions + '''
pgrep() { return 1; }
stop_matching_processes() { echo GLOBAL_SCAN_FORBIDDEN; return 99; }
''' + safe_stop_mock + '\n'.join(f'setsid {child} & {name}=$!' for name in (
        'RELAY_PID', 'LEADER_PID', 'CONTROLLER_PID')) + '''
printf '%s %s %s' "$RELAY_PID" "$LEADER_PID" "$CONTROLLER_PID" > "$1/children"
wait "$RELAY_PID"
''')
    children = []
    with (tmp_path / 'trace').open('w') as trace:
        process = subprocess.Popen(['bash', str(script), str(tmp_path)],
                                   stdout=trace, stderr=subprocess.STDOUT,
                                   start_new_session=True)
        try:
            deadline = time.monotonic() + 3
            while not (tmp_path / 'children').exists() and time.monotonic() < deadline:
                time.sleep(0.01)
            children = [int(pid) for pid in (tmp_path / 'children').read_text().split()]
            time.sleep(0.2)
            process.send_signal(signal.SIGTERM)
            process.wait(timeout=15)
            assert 'GLOBAL_SCAN_FORBIDDEN' not in (tmp_path / 'trace').read_text()
            survivors = []
            for pid in children:
                try:
                    os.kill(pid, 0)
                    survivors.append(pid)
                except ProcessLookupError:
                    pass
            if safe_stop_mode != 'rejected':
                assert not survivors, (tmp_path / 'trace').read_text()
            else:
                assert len(survivors) == 3, (tmp_path / 'trace').read_text()
                assert 'Refusing cleanup' in (tmp_path / 'trace').read_text()
        finally:
            for pid in children:
                try:
                    os.killpg(pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()


@pytest.mark.parametrize('domain,group,fault,expected,called', [
    ('229', '100', '0', 0, False),
    ('0', '999', '0', 0, False),
    ('0', '100', '0', 0, True),
    ('0', '100', '11', 1, True),
    ('unreadable', '100', '0', 1, False),
])
def test_safe_stop_ignores_foreign_managers_and_requires_fault_free_disable(
        tmp_path, domain, group, fault, expected, called):
    source = SCRIPT.read_text()
    function = 'safe_stop_ros2_control() {' + source.split('safe_stop_ros2_control() {', 1)[1].split('stop_matching_processes() {', 1)[0]
    mocks = r'''
        unset SECONDS
        SECONDS=0
        ROS_DOMAIN_ID=0; CONTROLLER_PID=100
        pgrep() { echo 123; }
        arm_controller_domain() { [[ "$DOMAIN" != unreadable ]] || return 1; echo "$DOMAIN"; }
        ps() { echo "$GROUP"; }
        timeout() { shift; "$@"; }
        sleep() { SECONDS=$((SECONDS+1)); }
        pass() { :; }
        ros2() {
            if [[ "$1" == service ]]; then echo service >> "$ROOT/calls"; echo 'success=True';
            else printf 'mode: 3\nfault_code: %s\n' "$FAULT"; fi
        }
    '''
    result = subprocess.run(['bash', '-c', mocks + function + '\nsafe_stop_ros2_control'],
                            env=dict(os.environ, ROOT=str(tmp_path), DOMAIN=domain, GROUP=group, FAULT=fault),
                            text=True, capture_output=True, timeout=5)
    assert result.returncode == expected, result.stderr
    assert (tmp_path / 'calls').exists() == called


@pytest.mark.parametrize('domain,expected,pids', [
    ('229', 0, ''), ('0', 0, '123'), ('', 0, '123'),
    ('unreadable', 1, ''),
])
def test_startup_reuses_only_current_domain_manager(domain, expected, pids):
    source = SCRIPT.read_text()
    function = 'arm_domain_controllers() {' + source.split(
        'arm_domain_controllers() {', 1)[1].split('safe_stop_ros2_control() {', 1)[0]
    mocks = r'''
        ROS_DOMAIN_ID=0
        pgrep() { echo 123; }
        arm_controller_domain() { [[ "$DOMAIN" != unreadable ]] || return 1; echo "$DOMAIN"; }
    '''
    result = subprocess.run(['bash', '-c', mocks + function + '\narm_domain_controllers'],
                            env=dict(os.environ, DOMAIN=domain),
                            text=True, capture_output=True, timeout=5)
    assert result.returncode == expected, result.stderr
    assert result.stdout.strip() == pids
    startup = source.split('stage "Controller Manager and controller states"', 1)[1]
    assert 'existing_controllers=$(arm_domain_controllers) || {' in startup
    assert "if pgrep -f '/controller_manager/ros2_control_node'" not in startup


@pytest.mark.parametrize('args,reason', [
    (['--control-rate-hz=500'], '--control-rate-hz must be'),
    (['--control-rate-hz=250'], 'higher control rates require managed trajectory'),
    (['--profile=trajectory_mit', '--control-rate-hz=200'], 'managed trajectory requires'),
    (['--trajectory-drive=invalid'], 'invalid --trajectory-drive'),
    (['--trajectory-drive=POS_VEL'], 'managed trajectory requires'),
    (['--trajectory-drive=POS_VEL', '--position-controller=trajectory', '--support-confirmed=true', '--clean=false', '--gravity=true'], 'cannot use gravity'),
    (['--trajectory-drive=MIT', '--position-controller=trajectory', '--support-confirmed=true', '--clean=false', '--pos-vel-speed=nan'], 'finite and positive'),
])
def test_managed_startup_rejects_invalid_options_before_ros_or_process_mutation(args, reason):
    result = subprocess.run(['bash', str(SCRIPT), *args], text=True, capture_output=True, timeout=5)
    assert result.returncode == 2
    assert reason in result.stderr


def test_managed_cleanup_never_uses_legacy_return_or_disables_on_failure(tmp_path):
    source = SCRIPT.read_text()
    function = 'safe_stop_ros2_control() {' + source.split('safe_stop_ros2_control() {', 1)[1].split('stop_matching_processes() {', 1)[0]
    mocks = r'''
        ROS_DOMAIN_ID=0; CONTROLLER_PID=100
        TRAJECTORY_DRIVE=POS_VEL; REQUIRED_ACTIVE_JOINT_MASK=65; POS_VEL_SPEED=.2
        pgrep() { echo 123; }
        arm_controller_domain() { echo 0; }
        ps() { echo 100; }
        timeout() { shift; "$@"; }
        ros2() {
            echo "$*" >> "$ROOT/calls"
            if [[ "$1" == run ]]; then return 1; fi
            echo 'success=True'
        }
    '''
    result = subprocess.run(['bash', '-c', mocks + function + '\nsafe_stop_ros2_control'],
                            env=dict(os.environ, ROOT=str(tmp_path)), text=True, capture_output=True, timeout=5)
    calls = (tmp_path / 'calls').read_text()
    assert result.returncode == 1
    assert 'trajectory_drive_guard.py disabled' in calls
    assert '/microros_stm32h723_hardware/hold' in calls
    assert '/safe_stop' not in calls and '/disable' not in calls
    assert 'no automatic DISABLE' in result.stderr


@pytest.mark.parametrize('profile, conflict', [
    ('trajectory_mit', '--gravity=false'), ('trajectory_pos_vel', '--gravity=true'),
    ('trajectory_mit', '--trajectory-drive=POS_VEL'),
    ('trajectory_pos_vel', '--position-controller=teleop'),
    ('trajectory_mit', '--joint4-calibration=true'), ('unknown', ''),
])
def test_profile_conflicts_fail_before_ros_or_hardware(profile, conflict):
    result = subprocess.run(['bash', str(SCRIPT), '--profile=' + profile] + ([conflict] if conflict else []),
                            capture_output=True, text=True)
    assert result.returncode == 2
    assert 'Starting STM32' not in result.stdout


@pytest.mark.parametrize('status', [1, 124])
def test_manager_query_reports_service_and_preserves_failure(status):
    startup = SCRIPT.read_text()
    function = 'read_manager() {' + startup.split('read_manager() {', 1)[1].split('read_hardware() {', 1)[0]
    mocks = '''
        TRAJECTORY_DRIVE=MIT
        CONTROLLER_MANAGER=/controller_manager
        timeout() { echo "read response timeout" >&2; return "$STATUS"; }
    '''
    result = subprocess.run(
        ['bash', '-c', mocks + function + '\nread_manager components list_hardware_components'],
        env=dict(os.environ, STATUS=str(status)), text=True, capture_output=True, timeout=5)
    assert result.returncode == status
    assert not result.stdout
    assert 'read response timeout' in result.stderr
    assert '/controller_manager/list_hardware_components' in result.stderr
    assert f'exit={status}' in result.stderr


@pytest.mark.parametrize('flags', [
    ['--profile=trajectory_mit', '--identification=gravity'],
    ['--profile=trajectory_pos_vel', '--identification=gravity', '--gripper=true'],
    ['--profile=trajectory_pos_vel', '--identification=gravity_pos_vel'],
    ['--profile=trajectory_mit', '--identification=gravity_pos_vel', '--gripper=true'],
    ['--profile=trajectory_pos_vel', '--identification=friction'],
    ['--identification=gravity', '--gripper=true'],
    ['--profile=trajectory_mit', '--identification=custom'],
])
def test_unsupported_identification_stops_before_ros_setup(flags):
    run = subprocess.run(['bash', str(SCRIPT), *flags], capture_output=True, text=True, timeout=3)
    assert run.returncode == 2 and 'identification' in run.stderr
