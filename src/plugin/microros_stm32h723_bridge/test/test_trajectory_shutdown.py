"""Managed trajectory shutdown with a fake ROS graph, clock and service transport."""
from concurrent.futures import Future
import importlib.util
import json
import sys
from pathlib import Path
from types import SimpleNamespace as Obj

import pytest


path = Path(__file__).parents[1] / 'scripts' / 'trajectory_shutdown.py'
spec = importlib.util.spec_from_file_location('shutdown', path)
shutdown = importlib.util.module_from_spec(spec)
spec.loader.exec_module(shutdown)


def test_desktop_can_load_ownership_checks_by_absolute_path():
    import subprocess
    import sys
    # SSH preflight loads the file with no sibling modules on sys.path.
    subprocess.run([sys.executable, '-I', '-c',
                    'import runpy,sys; assert "manager_identity" in runpy.run_path(sys.argv[1])',
                    str(path)], check=True, timeout=5)


def test_local_profile_and_process_generation(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '128')
    for pid, parent in [(123, 456), (456, 1)]:
        process = tmp_path / str(pid)
        process.mkdir()
        (process / 'environ').write_bytes(b'FOO=bar\0ROS_DOMAIN_ID=128\0')
        (process / 'stat').write_text(f'{pid} (ros2 node) S {parent} ' + '0 ' * 17 + '77 0')
    manager, launch = tmp_path / '123', tmp_path / '456'
    (manager / 'exe').symlink_to('/opt/ros/humble/lib/controller_manager/ros2_control_node')
    command = '/usr/bin/python3\0/opt/ros/humble/bin/ros2\0launch\0microros_stm32h723_bridge\0'
    (launch / 'cmdline').write_text(command + 'trajectory_mit.launch.py\0enable_gripper:=true\0')
    first = shutdown.manager_identity(123, tmp_path)
    assert first == ('MIT', 77, 456, 77)
    (manager / 'stat').write_text((manager / 'stat').read_text().replace('77', '80'))
    assert shutdown.manager_identity(123, tmp_path) != first

    (launch / 'cmdline').write_text(command + 'stm32h723_arm.launch.py\0')
    with pytest.raises(RuntimeError, match='profile'):
        shutdown.manager_identity(123, tmp_path)
    (launch / 'cmdline').write_text(command + 'trajectory_pos_vel.launch.py\0')
    assert shutdown.manager_identity(123, tmp_path)[0] == 'POS_VEL'
    (launch / 'environ').write_bytes(b'ROS_DOMAIN_ID=127\0')
    with pytest.raises(RuntimeError, match='domain'):
        shutdown.manager_identity(123, tmp_path)
    (manager / 'exe').unlink()
    (manager / 'exe').symlink_to('/tmp/ros2_control_node')
    with pytest.raises(RuntimeError, match='Humble'):
        shutdown.manager_identity(123, tmp_path)


class Graph:
    def __init__(self, monkeypatch, drive='MIT'):
        self.nodes = [('controller_manager', '/'), ('microros_stm32h723_hardware', '/')]
        self.process = (drive, 123, 456, 78)
        monkeypatch.setattr(shutdown, 'manager_identity', lambda pid: self.process)
        self.now = 123.
        monkeypatch.setattr(shutdown, 'time', Obj(monotonic=lambda: self.now,
                                                  time_ns=lambda: int(self.now * 1e9)))
        monkeypatch.syspath_prepend(str(path.parent))
        import trajectory_services
        monkeypatch.setattr(trajectory_services, 'time', shutdown.time)
        self.status = dict(mode=3, fault_code=0, last_command_sequence=1421, disabled_verified=True,
                           protocol_version=4, boot_id=84, control_epoch=12, enabled_joint_mask=0,
                           lease_id=0, switching=False, operation_state=2)
        self.runtime = dict(schema_version=1, manager_pid=99, drive_mode=drive, managed=True,
                            joint_mask=127, active=True, boot_id='84', control_epoch=12)
        self.component = Obj(name='Stm32H723ArmSystem', type='system', state=Obj(id=3),
                             class_type='microros_stm32h723_bridge/MicroRosSystem')
        self.controllers = {
            name: Obj(name=name, type=kind, state='active' if (
                kind == shutdown.JTC or name == 'joint_state_broadcaster' or
                (drive == 'MIT' and name == 'gravity_compensation_controller')) else 'inactive')
            for name, kind in shutdown.CONTROLLERS.items()}
        self.writes = []
        self.after_write = lambda: None
        self.stamp_offset_ns = 0
        self.peer = peer = shutdown.RosPeer.__new__(shutdown.RosPeer)
        peer.proof = shutdown.DisabledProof()
        peer.node = Obj(get_node_names_and_namespaces=lambda: self.nodes)
        peer.ros = Obj(ok=lambda: True, spin_once=self.tick, spin_until_future_complete=lambda *a, **kw: None)
        peer.pid = 99
        peer.process = self.process
        peer.recover_reset = False
        services = {
            'status': (shutdown.PLUGIN + '/trajectory_drive_status', 'Trigger'),
            'components': (shutdown.MANAGER + '/list_hardware_components', 'ListHardwareComponents'),
            'controllers': (shutdown.MANAGER + '/list_controllers', 'ListControllers'),
            'switch': (shutdown.MANAGER + '/switch_controller', 'SwitchController'),
            'remove': (shutdown.MANAGER + '/unload_controller', 'UnloadController'),
            'transition': (shutdown.MANAGER + '/set_hardware_component_state', 'SetHardwareComponentState'),
        }
        for name, (endpoint, cls) in services.items():
            setattr(peer, name, Obj(srv_name=endpoint, srv_type=Obj(__name__=cls, Request=self.request),
                                    service_is_ready=lambda: True, remove_pending_request=lambda _: None,
                                    call_async=lambda req, method=name: self.call(method, req)))

    @staticmethod
    def request(**kwargs):
        return Obj(STRICT=2, timeout=Obj(), target_state=Obj(), activate_controllers=[], **kwargs)

    def tick(self, node, timeout_sec):
        self.now += .05
        sec, ns = divmod(int(self.now * 1e9) + self.stamp_offset_ns, 10**9)
        status = Obj(header=Obj(stamp=Obj(sec=sec, nanosec=ns)), **self.status)
        self.peer.proof.receive('motor', status)
        self.peer.proof.receive('hardware', status)

    def call(self, method, request):
        future = Future()
        if method == 'status':
            reply = Obj(success=True, message=json.dumps(self.runtime))
        elif method == 'components':
            reply = Obj(component=[self.component])
        elif method == 'controllers':
            reply = Obj(controller=list(self.controllers.values()))
        else:
            self.writes.append((method, request))
            if method == 'transition':
                assert request.name == self.component.name and self.component.state.id == 1
                assert (request.target_state.id, request.target_state.label) == (2, 'inactive')
                self.component.state = request.target_state
            elif method == 'switch':
                assert request.strictness == 2 and not request.activate_controllers
                assert request.timeout.sec == 2
                for name in request.deactivate_controllers:
                    assert self.controllers[name].state == 'active'
                    self.controllers[name].state = 'inactive'
            else:
                assert method == 'remove' and self.controllers[request.name].state != 'active'
                del self.controllers[request.name]
            result = self.after_write()
            if result == 'timeout':
                return future  # Mutation may have succeeded despite the lost response.
            reply = Obj(ok=result != 'rejected')
            if method == 'transition':
                reply.state = Obj(id=3, label='active') if result == 'wrong' else request.target_state
        future.set_result(reply)
        return future


@pytest.mark.parametrize('drive', ['MIT', 'POS_VEL'])
def test_strict_switch_then_confirm_each_unload(monkeypatch, drive):
    graph = Graph(monkeypatch, drive)
    expected = {name for name, c in graph.controllers.items() if c.state == 'active'}
    assert shutdown.drain(graph.peer) == list(shutdown.CONTROLLERS)
    assert [call for call, req in graph.writes] == ['switch'] + ['remove'] * 7
    assert set(graph.writes[0][1].deactivate_controllers) == expected
    assert graph.writes[-1][1].name == 'joint_state_broadcaster'
    assert not graph.controllers
    assert graph.peer.proof.counts == {'hardware': 11, 'motor': 11}
    assert shutdown.drain(graph.peer) == []
    assert len(graph.writes) == 8


def test_failed_activation_with_partial_preload(monkeypatch):
    graph = Graph(monkeypatch)
    graph.runtime.update(active=False, boot_id='0', control_epoch=0)
    graph.component.state.id = 2
    graph.controllers = {n: c for n, c in graph.controllers.items() if n == 'arm_trajectory_controller'}
    with pytest.raises(RuntimeError, match='unexpected controller'):
        shutdown.drain(graph.peer)
    graph.controllers['arm_trajectory_controller'].state = 'unconfigured'
    assert shutdown.drain(graph.peer) == ['arm_trajectory_controller']
    assert [method for method, _ in graph.writes] == ['remove']


@pytest.mark.parametrize('bad', [
    {'fault_code': 11}, {'mode': 2}, {'disabled_verified': False}, {'enabled_joint_mask': 1},
    {'lease_id': 1}, {'switching': True}, {'operation_state': 1}, {'protocol_version': 3},
    {'boot_id': 0}, {'control_epoch': 0}, {'last_command_sequence': 0},
])
def test_invalid_initial_disable_never_mutates(monkeypatch, bad):
    graph = Graph(monkeypatch)
    graph.status.update(bad)
    with pytest.raises(RuntimeError, match='DISABLE'):
        shutdown.drain(graph.peer)
    assert not graph.writes


@pytest.mark.parametrize('change', [
    lambda g: g.nodes.append(('controller_manager', '/')),
    lambda g: g.nodes.append(('controller_manager', '/other')),
    lambda g: g.nodes.pop(),
    lambda g: g.runtime.update(manager_pid=100),
    lambda g: g.runtime.update(managed=False),
    lambda g: g.runtime.update(boot_id='87'),
    lambda g: g.runtime.update(control_epoch=11),
    lambda g: g.runtime.update(drive_mode='MIT'),
    lambda g: g.runtime.update(joint_mask=63),
    lambda g: setattr(g.component, 'name', 'bench'),
    lambda g: setattr(g.component, 'class_type', 'bench/System'),
    lambda g: setattr(g.controllers['arm_trajectory_controller'], 'type', 'other/Controller'),
    lambda g: setattr(g.controllers['arm_teleop_controller'], 'state', 'active'),
    lambda g: setattr(g.controllers['gravity_compensation_controller'], 'state', 'active'),
    lambda g: g.controllers.update(bench=Obj(name='test_jtc', type=shutdown.JTC, state='active')),
])
def test_wrong_target_never_mutates(monkeypatch, change):
    graph = Graph(monkeypatch, 'POS_VEL')
    change(graph)
    with pytest.raises(RuntimeError):
        shutdown.drain(graph.peer)
    assert not graph.writes


@pytest.mark.parametrize('change', [
    lambda g: g.status.update(last_command_sequence=1422),
    lambda g: g.status.update(boot_id=85),
    lambda g: g.status.update(fault_code=11),
    lambda g: g.status.update(disabled_verified=False),
    lambda g: setattr(g, 'stamp_offset_ns', -50_000_000),
    lambda g: setattr(g, 'stamp_offset_ns', 60_000_000),
    lambda g: setattr(g, 'now', g.now + .51),
    lambda g: g.runtime.update(active=False),
    lambda g: setattr(g, 'process', ('MIT', 321, 456, 78)),
    lambda g: setattr(g.controllers['arm_trajectory_controller'], 'state', 'active'),
    lambda g: 'timeout',
    lambda g: 'rejected',
])
def test_change_or_unknown_result_stops_after_switch(monkeypatch, change):
    graph = Graph(monkeypatch)
    graph.after_write = lambda: change(graph)
    with pytest.raises(RuntimeError):
        shutdown.drain(graph.peer)
    assert [method for method, _ in graph.writes] == ['switch']


@pytest.mark.parametrize('result', ['timeout', 'rejected', 'reappeared', 'stale'])
def test_unload_failure_never_replayed(monkeypatch, result):
    graph = Graph(monkeypatch)
    item = graph.controllers['arm_trajectory_controller']

    def disrupt():
        if len(graph.writes) == 2:
            if result == 'reappeared':
                graph.controllers[item.name] = item
            if result == 'stale':
                graph.stamp_offset_ns = -500_000_000
            return result

    graph.after_write = disrupt
    with pytest.raises(RuntimeError):
        shutdown.drain(graph.peer)
    assert [method for method, _ in graph.writes] == ['switch', 'remove']


@pytest.mark.parametrize('missing', ['hardware', 'motor'])
def test_missing_second_stream_cannot_prove_shutdown(monkeypatch, missing):
    graph = Graph(monkeypatch)
    proof = graph.peer.proof
    receive = proof.receive
    proof.receive = lambda topic, msg: None if topic == missing else receive(topic, msg)
    with pytest.raises(RuntimeError, match='paired DISABLE'):
        shutdown.drain(graph.peer)
    assert not graph.writes


def test_final_unload_must_be_verified_with_fresh_feedback(monkeypatch):
    graph = Graph(monkeypatch)
    graph.controllers = {'arm_teleop_controller': graph.controllers['arm_teleop_controller']}
    graph.after_write = lambda: graph.status.update(disabled_verified=False)
    with pytest.raises(RuntimeError, match='DISABLE'):
        shutdown.drain(graph.peer)
    assert not graph.controllers
    assert [method for method, _ in graph.writes] == ['remove']


def test_first_discovery_only_waits_for_missing_nodes():
    manager = ('controller_manager', '/')
    plugin = ('microros_stm32h723_hardware', '/')
    assert not shutdown.check_graph([plugin], discovering=True)
    assert shutdown.check_graph([manager, plugin], discovering=True)
    with pytest.raises(RuntimeError):
        shutdown.check_graph([plugin])
    with pytest.raises(RuntimeError):
        shutdown.check_graph([manager, manager], discovering=True)


@pytest.mark.parametrize('drive', ['MIT', 'POS_VEL'])
def test_reset_requires_explicit_recovery_even_when_inhibited(monkeypatch, drive):
    graph = Graph(monkeypatch, drive)
    graph.runtime.update(boot_id='83', motion_inhibited=True, ready=False)
    with pytest.raises(RuntimeError, match='differs from DISABLE'):
        shutdown.drain(graph.peer)
    assert not graph.writes
    graph.peer.recover_reset = True
    assert shutdown.drain(graph.peer) == list(shutdown.CONTROLLERS)
    assert not graph.controllers


def reset_after_read_timeout(monkeypatch, drive='POS_VEL'):
    graph = Graph(monkeypatch, drive)
    graph.runtime.update(resident_switch=True, launch_drive_mode=drive, prepared=False,
                         hold_for_switch=False, boot_id='83', motion_inhibited=True, ready=False)
    graph.component.state = Obj(id=1, label='unconfigured')
    graph.peer.recover_reset = True
    return graph


@pytest.mark.parametrize('drive', ['POS_VEL', 'MIT'])
def test_force_exit_drains_inhibited_unconfigured_hardware_after_reboot(monkeypatch, drive):
    graph = reset_after_read_timeout(monkeypatch, drive)
    graph.peer.recover_reset = False
    with pytest.raises(RuntimeError, match='unconfigured.*强制退出'):
        shutdown.drain(graph.peer)
    assert not graph.writes
    graph.peer.recover_reset = True
    active = {name for name, c in graph.controllers.items() if c.state == 'active'}
    assert shutdown.drain(graph.peer) == list(shutdown.CONTROLLERS)
    assert [method for method, _ in graph.writes] == ['transition', 'switch'] + ['remove'] * 7
    assert set(graph.writes[1][1].deactivate_controllers) == active
    assert graph.component.state.label == 'inactive'
    assert not graph.controllers


def reset_after_hold(monkeypatch, drive='MIT'):
    graph = reset_after_read_timeout(monkeypatch, drive)
    graph.runtime.update(hold_for_switch=True, last_publish_seq=94938,
                         first_mit_ack=drive == 'MIT', first_pos_vel_ack=drive == 'POS_VEL')
    return graph


@pytest.mark.parametrize('drive', ['MIT', 'POS_VEL'])
@pytest.mark.parametrize('state', [(1, 'unconfigured'), (2, 'inactive')])
def test_rebooted_inhibited_hold_can_only_release_under_explicit_recovery(monkeypatch, drive, state):
    graph = reset_after_hold(monkeypatch, drive)
    graph.component.state = Obj(id=state[0], label=state[1])
    graph.peer.recover_reset = False
    with pytest.raises(RuntimeError, match='强制退出'):
        shutdown.drain(graph.peer)
    assert not graph.writes
    graph.peer.recover_reset = True
    assert shutdown.drain(graph.peer) == list(shutdown.CONTROLLERS)
    expected = ['transition'] if state[0] == 1 else []
    assert [method for method, _ in graph.writes] == expected + ['switch'] + ['remove'] * 7
    assert graph.component.state.label == 'inactive'
    assert graph.runtime['hold_for_switch'] and not graph.runtime['ready']


@pytest.mark.parametrize('change', [
    {'first_mit_ack': False}, {'first_pos_vel_ack': True}, {'last_publish_seq': None},
    {'last_publish_seq': 0}, {'last_publish_seq': True}, {'last_publish_seq': 2**32},
    {'motion_inhibited': False}, {'ready': True}, {'prepared': True}, {'boot_id': '84'},
])
def test_missing_retired_hold_proof_rejects_even_with_disabled_ack(monkeypatch, change):
    graph = reset_after_hold(monkeypatch)
    graph.runtime.update(change)
    with pytest.raises(RuntimeError):
        shutdown.drain(graph.peer)
    assert not graph.writes


@pytest.mark.parametrize('change', [
    {'last_command_sequence': 0}, {'disabled_verified': False}, {'enabled_joint_mask': 1},
    {'lease_id': 1}, {'fault_code': 11}, {'switching': True},
])
def test_retired_hold_never_substitutes_for_current_disable_proof(monkeypatch, change):
    graph = reset_after_hold(monkeypatch)
    graph.status.update(change)
    with pytest.raises(RuntimeError):
        shutdown.drain(graph.peer)
    assert not graph.writes


@pytest.mark.parametrize('change', [{'hold_for_switch': False}, {'last_publish_seq': 94939}])
@pytest.mark.parametrize('writes', [0, 1, 2, 3])
def test_retired_hold_must_stay_frozen_before_and_during_release(monkeypatch, change, writes):
    graph = reset_after_hold(monkeypatch)

    def change_if_due(*args):
        if len(graph.writes) == writes:
            graph.runtime.update(change)

    graph.after_write = change_if_due
    with pytest.raises(RuntimeError, match='changed hardware session'):
        shutdown.drain(graph.peer, before=change_if_due)
    assert len(graph.writes) == writes


def test_reset_with_no_active_controllers_never_configures_hardware(monkeypatch):
    graph = reset_after_read_timeout(monkeypatch)
    for c in graph.controllers.values():
        c.state = 'inactive'
    assert shutdown.drain(graph.peer) == list(shutdown.CONTROLLERS)
    assert [method for method, _ in graph.writes] == ['remove'] * 7
    assert graph.component.state.id == 1


def test_operator_can_resume_after_confirmed_inactive_without_reconfiguring(monkeypatch):
    graph = reset_after_read_timeout(monkeypatch)
    graph.component.state = Obj(id=2, label='inactive')
    graph.peer.recover_reset = False
    with pytest.raises(RuntimeError, match='inactive.*强制退出'):
        shutdown.drain(graph.peer)
    assert not graph.writes
    graph.peer.recover_reset = True
    assert shutdown.drain(graph.peer) == list(shutdown.CONTROLLERS)
    assert [method for method, _ in graph.writes] == ['switch'] + ['remove'] * 7


def test_reset_without_current_boot_receipt_explains_missing_proof(monkeypatch):
    graph = reset_after_read_timeout(monkeypatch)
    graph.status.update(disabled_verified=False, last_command_sequence=0)
    with pytest.raises(RuntimeError, match='DISABLE sequence=0.*关闭回执'):
        shutdown.drain(graph.peer)
    assert not graph.writes


@pytest.mark.parametrize('change', [
    lambda g: g.runtime.update(boot_id='84', control_epoch=11),
    lambda g: g.runtime.update(boot_id='0', control_epoch=0),
    lambda g: g.runtime.update(active=False),
    lambda g: g.runtime.update(motion_inhibited=False),
    lambda g: g.runtime.update(ready=True),
    lambda g: g.runtime.update(prepared=True),
    lambda g: g.runtime.update(hold_for_switch=True),
    lambda g: setattr(g.component, 'name', 'bench'),
    lambda g: setattr(g.component, 'class_type', 'bench/System'),
    lambda g: setattr(g.component, 'state', Obj(id=4, label='finalized')),
    lambda g: setattr(g.component, 'state', Obj(id=1, label='active')),
    lambda g: setattr(g.controllers['arm_teleop_controller'], 'state', 'active'),
    lambda g: g.status.update(disabled_verified=False),
    lambda g: g.status.update(last_command_sequence=0),
])
def test_unconfigured_is_not_a_general_recovery_state(monkeypatch, change):
    graph = reset_after_read_timeout(monkeypatch)
    change(graph)
    with pytest.raises(RuntimeError):
        shutdown.drain(graph.peer)
    assert not graph.writes


@pytest.mark.parametrize('change', [
    lambda g: setattr(g.component, 'state', Obj(id=3, label='active')),
    lambda g: setattr(g.component, 'state', Obj(id=1, label='unconfigured')),
    lambda g: setattr(g.controllers['arm_trajectory_controller'], 'state', 'inactive'),
    lambda g: g.runtime.update(motion_inhibited=False),
    lambda g: g.runtime.update(boot_id='82'),
    lambda g: g.status.update(boot_id=85),
    lambda g: g.status.update(disabled_verified=False),
    lambda g: 'wrong',
    lambda g: 'rejected',
    lambda g: 'timeout',
])
def test_reset_drain_stops_if_lifecycle_or_proof_changes(monkeypatch, change):
    graph = reset_after_read_timeout(monkeypatch)
    graph.after_write = lambda: change(graph)
    with pytest.raises(RuntimeError):
        shutdown.drain(graph.peer)
    assert [method for method, _ in graph.writes] == ['transition']


def test_reset_rechecks_lifecycle_after_strict_stop(monkeypatch):
    graph = reset_after_read_timeout(monkeypatch)

    def revert():
        if len(graph.writes) == 2:
            graph.component.state = Obj(id=1, label='unconfigured')

    graph.after_write = revert
    with pytest.raises(RuntimeError, match='changed hardware session'):
        shutdown.drain(graph.peer)
    assert [method for method, _ in graph.writes] == ['transition', 'switch']


@pytest.mark.parametrize('bad', [
    {'boot_id': '84', 'control_epoch': 11}, {'boot_id': '0'}, {'boot_id': '084'},
    {'boot_id': None}, {'boot_id': str(2**64)}, {'control_epoch': 0},
    {'motion_inhibited': False}, {'motion_inhibited': None}, {'ready': True},
    {'ready': None}, {'manager_pid': 100},
])
def test_recover_reset_not_a_general_identity_override(monkeypatch, bad):
    graph = Graph(monkeypatch)
    graph.peer.recover_reset = True
    graph.runtime.update(boot_id='83', motion_inhibited=True, ready=False)
    graph.runtime.update(bad)
    with pytest.raises(RuntimeError):
        shutdown.drain(graph.peer)
    assert not graph.writes


@pytest.mark.parametrize('change', [
    lambda g: g.runtime.update(ready=True),
    lambda g: g.runtime.update(motion_inhibited=False),
    lambda g: g.runtime.update(boot_id='82'),
    lambda g: g.status.update(boot_id=85),
    lambda g: g.status.update(disabled_verified=False),
    lambda g: g.status.update(last_command_sequence=0),
    lambda g: setattr(g, 'process', ('MIT', 321, 456, 78)),
])
def test_reset_rechecks_both_identities_and_disable_before_next_unload(monkeypatch, change):
    graph = Graph(monkeypatch)
    graph.peer.recover_reset = True
    graph.runtime.update(boot_id='83', motion_inhibited=True, ready=False)
    graph.after_write = lambda: change(graph) if len(graph.writes) == 2 else None
    with pytest.raises(RuntimeError):
        shutdown.drain(graph.peer)
    assert [method for method, _ in graph.writes] == ['switch', 'remove']


def test_recheck_disappearing_manager_before_repeat_read(monkeypatch):
    graph = Graph(monkeypatch)
    peer = graph.peer
    peer.node.get_logger = lambda: Obj(warning=lambda _: None)
    calls = []

    def stall(_):
        calls.append(1)
        graph.nodes.clear()
        return Future()

    peer.components.call_async = stall
    standby = Obj(**vars(peer.components))
    destroyed = []
    peer.node.create_client = lambda kind, name: standby
    peer.node.destroy_client = destroyed.append
    with pytest.raises(RuntimeError, match='missing'):
        shutdown.drain(peer)
    assert calls == [1]
    assert destroyed == [standby]
    assert not graph.writes


def test_shutdown_binds_effective_profile_and_original_launch(monkeypatch):
    graph = Graph(monkeypatch, 'MIT')
    graph.process = graph.peer.process = ('POS_VEL', 123, 456, 78)
    graph.runtime.update(resident_switch=True, launch_drive_mode='POS_VEL', prepared=False)
    assert shutdown.drain(graph.peer) == list(shutdown.CONTROLLERS)
    assert not graph.controllers


@pytest.mark.parametrize('change', [{'launch_drive_mode': 'MIT'}, {'resident_switch': False},
                                    {'prepared': None}, {'drive_mode': 'POS_VEL'}])
def test_ambiguous_resident_identity_blocks_shutdown(monkeypatch, change):
    graph = Graph(monkeypatch, 'MIT')
    graph.process = graph.peer.process = ('POS_VEL', 123, 456, 78)
    graph.runtime.update(resident_switch=True, launch_drive_mode='POS_VEL', prepared=False)
    graph.runtime.update(change)
    with pytest.raises(RuntimeError):
        shutdown.drain(graph.peer)
    assert not graph.writes


def test_drain_checks_origin_before_first_mutation(monkeypatch):
    graph = Graph(monkeypatch)

    def reject(runtime, states):
        assert runtime == graph.runtime and states['arm_trajectory_controller'] == 'active'
        raise RuntimeError('session not eligible')

    with pytest.raises(RuntimeError, match='not eligible'):
        shutdown.drain(graph.peer, before=reject)
    assert not graph.writes


def test_initial_discovery_requires_both_feedback_endpoints(monkeypatch):
    graph = Graph(monkeypatch)
    peer = graph.peer
    # The Manager is visible long before the second publisher has matched.
    def delayed(node, timeout_sec):
        graph.now += timeout_sec
        peer.proof.counts['hardware'] += 1
        if graph.now > 125.4:
            peer.proof.counts['motor'] += 1

    peer.ros.spin_once = delayed
    peer.discover_feedback(graph.now + 4.)
    assert 125.4 < graph.now < 125.5 and peer.proof.counts['motor'] == 1
    assert not graph.writes


@pytest.mark.parametrize('problem', ['missing', 'graph_lost', 'invalid'])
def test_discovery_never_uses_a_new_deadline_or_a_replacement_manager(monkeypatch, problem):
    graph = Graph(monkeypatch)
    peer = graph.peer
    deadline = graph.now + .25

    def spin(node, timeout_sec):
        graph.now += timeout_sec
        peer.proof.counts['hardware'] += 1
        if problem == 'graph_lost':
            graph.nodes.clear()
        if problem == 'invalid':
            peer.proof.error = 'invalid DISABLE'

    peer.ros.spin_once = spin
    with pytest.raises(RuntimeError, match={'missing': 'samples=', 'graph_lost': 'missing',
                                            'invalid': 'invalid DISABLE'}[problem]):
        peer.discover_feedback(deadline)
    assert graph.now <= deadline and not graph.writes


TRAJECTORY_GROUP = ['arm_trajectory_controller', 'gripper_trajectory_controller',
                    'gravity_compensation_controller', 'joint_state_broadcaster']


def ordinary_group(pos_vel=False):
    claims = {
        'arm_trajectory_controller': [f'joint{j}/{k}' for j in range(1, 7) for k in ('position', 'velocity')],
        'gripper_trajectory_controller': ['gripper_finger_left_joint/position', 'gripper_finger_left_joint/velocity'],
        'gravity_compensation_controller': [f'joint{j}/effort' for j in range(1, 7)]
    }
    return {n: Obj(name=n, type=shutdown.CONTROLLERS[n], state='active', claimed_interfaces=claims.get(n, []))
            for n in TRAJECTORY_GROUP if not pos_vel or n != 'gravity_compensation_controller'}


def test_identification_shutdown_accepts_only_the_ordinary_group(monkeypatch):
    graph = Graph(monkeypatch)
    graph.runtime['identification'] = 'gravity'
    with pytest.raises(RuntimeError, match='unsupported identification'):
        shutdown.drain(graph.peer)
    assert not graph.writes
    graph = Graph(monkeypatch)
    graph.runtime.update(identification_used=True, identification_action_version=2)
    graph.controllers = ordinary_group()
    assert shutdown.drain(graph.peer) == TRAJECTORY_GROUP
    assert not graph.controllers
    assert graph.writes[-1][1].name == 'joint_state_broadcaster'


def retired_gravity(monkeypatch, *, hold=False):
    graph = reset_after_hold(monkeypatch)
    graph.runtime.update(identification_used=True, identification_action_version=2,
                         hold_for_switch=hold, lease_id=0)
    graph.controllers = ordinary_group()
    graph.permits = []
    graph.reply = Obj(success=True, message='')

    def create_client(kind, name):
        assert name == shutdown.PLUGIN + '/prepare_gravity_release'

        def send(req):
            assert type(req) is Obj and graph.component.state.id == shutdown.INACTIVE
            graph.permits.append(req)
            future = Future()
            future.set_result(graph.reply)
            return future
        return Obj(srv_name=name, service_is_ready=lambda: True, call_async=send,
                   remove_pending_request=lambda _: None)

    graph.peer.node.create_client = create_client
    graph.peer.node.destroy_client = lambda client: None
    monkeypatch.setitem(sys.modules, 'microros_stm32h723_bridge.srv',
                        Obj(PrepareGravityRelease=Obj(Request=Obj)))
    return graph


@pytest.mark.parametrize('hold', [False, True])
@pytest.mark.parametrize('state', [(1, 'unconfigured'), (2, 'inactive')])
def test_retired_gravity_full_release_only(monkeypatch, hold, state):
    graph = retired_gravity(monkeypatch, hold=hold)
    graph.component.state = Obj(id=state[0], label=state[1])
    graph.peer.recover_reset = False
    with pytest.raises(RuntimeError, match='强制退出'):
        shutdown.drain(graph.peer)
    assert not graph.writes and not graph.permits
    graph.peer.recover_reset = True
    assert shutdown.drain(graph.peer) == list(TRAJECTORY_GROUP)
    assert graph.permits == [Obj(manager_pid=99, previous_boot_id=83, previous_control_epoch=12,
                                 last_publish_seq=94938, boot_id=84, control_epoch=12,
                                 disable_sequence=1421)]
    prefix = ['transition'] if state[0] == 1 else []
    assert [name for name, _ in graph.writes] == prefix + ['switch'] + ['remove'] * 4
    assert set(graph.writes[len(prefix)][1].deactivate_controllers) == set(TRAJECTORY_GROUP)
    assert not graph.controllers


@pytest.mark.parametrize('invalidate', [
    lambda g: g.runtime.update(last_publish_seq=0),
    lambda g: g.runtime.update(first_mit_ack=False),
    lambda g: g.runtime.update(first_pos_vel_ack=True),
    lambda g: g.runtime.update(lease_id=2),
    lambda g: g.runtime.update(prepared=True),
    lambda g: g.controllers.pop('gripper_trajectory_controller'),
    lambda g: setattr(g.controllers['gravity_compensation_controller'], 'state', 'inactive'),
    lambda g: setattr(g.component, 'state', Obj(id=3, label='active')),
])
def test_unverifiable_gravity_group_cannot_prepare(monkeypatch, invalidate):
    graph = retired_gravity(monkeypatch)
    invalidate(graph)
    with pytest.raises(RuntimeError):
        shutdown.drain(graph.peer)
    assert not graph.writes and not graph.permits


@pytest.mark.parametrize('change', ['denied', 'sequence', 'hold', 'boot', 'receipt', 'prepared'])
def test_gravity_permit_cannot_override_new_snapshot(monkeypatch, change):
    graph = retired_gravity(monkeypatch)
    issue = graph.peer.prepare_gravity_release

    def prepare(session):
        graph.reply.success = change != 'denied'
        issue(session)
        if change == 'sequence':
            graph.runtime['last_publish_seq'] += 1
        elif change == 'hold':
            graph.runtime['hold_for_switch'] = True
        elif change == 'boot':
            graph.status['boot_id'] += 1
        elif change == 'receipt':
            graph.status['last_command_sequence'] += 1
        elif change == 'prepared':
            graph.runtime['prepared'] = True

    graph.peer.prepare_gravity_release = prepare
    with pytest.raises(RuntimeError):
        shutdown.drain(graph.peer)
    assert len(graph.permits) == 1
    assert [n for n, _ in graph.writes] == ['transition']


@pytest.mark.parametrize('bad', [None, 'type', 'effort', 'version', 'preset', 'gripper'])
def test_pos_vel_gravity_shutdown_validates_readonly_group(monkeypatch, bad):
    graph = Graph(monkeypatch, 'POS_VEL')
    graph.runtime.update(identification_used=True, identification_action_version=2,
                         launch_drive_mode='POS_VEL', prepared=False, resident_switch=True)
    graph.controllers = ordinary_group(True)
    reader = graph.controllers['arm_trajectory_controller']
    if bad == 'type':
        reader.type = shutdown.CONTROLLERS['gravity_compensation_controller']
    elif bad == 'effort':
        reader.claimed_interfaces.append('joint2/effort')
    elif bad == 'version':
        del graph.runtime['identification_action_version']
    elif bad == 'preset':
        graph.runtime['identification'] = 'gravity'
    elif bad == 'gripper':
        graph.controllers['gripper_trajectory_controller'].claimed_interfaces.pop()
    if bad:
        with pytest.raises(RuntimeError):
            shutdown.drain(graph.peer)
        assert not graph.writes
    else:
        assert shutdown.drain(graph.peer) == list(ordinary_group(True))
        assert not graph.controllers
