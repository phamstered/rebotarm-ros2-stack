"""No DDS or hardware. Model the launcher's lifecycle clients and elapsed time."""
import importlib.util
import json
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

spec = importlib.util.spec_from_file_location(
    'activation', Path(__file__).parents[1] / 'scripts' / 'activate_pos_vel.py')
activation = importlib.util.module_from_spec(spec)
sys.path.insert(0, str(Path(__file__).parents[1] / 'scripts'))
try:
    spec.loader.exec_module(activation)
finally:
    sys.path.pop(0)


class Manager:
    def __init__(self):
        self.now = 0.
        self.requests = []
        self.pid = 42
        self.inactive = True
        self.rt_running = True
        self.accept = True
        self.inhibit = False
        self.ack = True
        self.duplicate = False
        self.drive = 'POS_VEL'
        self.mask = 63
        self.controllers = {}
        self.switches = []
        self.refused = ''
        self.hold_for_switch = False
        self.stalled_after_load = False
        self.polluted = False
        self.unexpected_lease = False
        self.partial_switch = False

    def create_client(self, service, _name):
        return service

    def get_logger(self):
        return SimpleNamespace(info=lambda text: None)

    def get_node_names_and_namespaces(self):
        return [('controller_manager', '/')] * (2 if self.duplicate else 1) + [
            ('microros_stm32h723_hardware', '/')]

    def sleep(self, duration):
        self.now += duration

    def call(self, node, client, request, deadline):
        if self.now >= deadline:
            raise RuntimeError('deadline')
        if client is activation.ListControllers:
            return SimpleNamespace(controller=[
                SimpleNamespace(name=name, state=state, type=getattr(self, 'types', {}).get(name),
                                claimed_interfaces=['joint1/position'] if self.polluted else
                                getattr(self, 'claims', {}).get(name, []) if state == 'active' else [])
                for name, state in self.controllers.items()])
        if client is activation.LoadController:
            assert not self.requests
            assert request.name not in self.controllers
            self.controllers[request.name] = 'unconfigured'
            return SimpleNamespace(ok=self.refused != 'load')
        if client is activation.ConfigureController:
            assert not self.requests
            assert self.controllers[request.name] == 'unconfigured'
            self.controllers[request.name] = 'inactive'
            return SimpleNamespace(ok=self.refused != 'configure')
        if client is activation.SwitchController:
            assert len(self.requests) == 1 and self.ack and not self.inhibit
            assert request.strictness == client.Request.STRICT
            assert not request.activate_asap and not request.deactivate_controllers
            assert request.timeout.sec == 3
            self.switches.append(set(request.activate_controllers))
            if self.refused == 'switch_timeout':
                raise RuntimeError('result unknown')
            if self.refused == 'switch':
                return SimpleNamespace(ok=False)
            for name in request.activate_controllers:
                if not (self.partial_switch and name == 'arm_trajectory_controller'):
                    self.controllers[name] = 'active'
            return SimpleNamespace(ok=True)
        if client is activation.ListHardwareComponents:
            state = SimpleNamespace(id=2 if self.inactive else 3)
            return SimpleNamespace(component=[SimpleNamespace(name=activation.HARDWARE, state=state)])
        if client is activation.SetHardwareComponentState:
            assert self.controllers and set(self.controllers.values()) == {'inactive'}
            self.requests.append(self.now)
            assert request.target_state.id == 3
            return SimpleNamespace(ok=self.accept, state=request.target_state)
        assert client is activation.Trigger
        active = bool(self.requests)
        # Deliberately simulate a 700 ms stall before write() starts, longer
        # than the old firmware's entire 500 ms acquisition window.
        writes = int(max(0., self.now - .7) * 100) if self.rt_running else 0
        if self.stalled_after_load and self.controllers:
            writes = 17
        lease = int(active and ((self.drive == 'POS_VEL') != self.unexpected_lease))
        return SimpleNamespace(success=True, message=json.dumps(dict(
            identification=getattr(self, 'preset', 'none'), manager_pid=self.pid, managed=True, drive_mode=self.drive, motion_inhibited=self.inhibit,
            launch_drive_mode=self.drive, prepared=False, gravity_profiles_version=getattr(self, 'version', 1),
            active=active, ready=active, inactive_write_cycles=writes, lease_id=lease, joint_mask=self.mask,
            hold_for_switch=self.hold_for_switch,
            first_pos_vel_ack=active and self.ack and self.drive == 'POS_VEL',
            first_mit_ack=active and self.ack and self.drive == 'MIT')))


@pytest.fixture
def manager(monkeypatch):
    m = Manager()
    monkeypatch.setattr(activation, 'time', SimpleNamespace(monotonic=lambda: m.now, sleep=m.sleep))
    monkeypatch.setattr(activation, 'wait_service', lambda *args: None)
    monkeypatch.setattr(activation, 'call', m.call)
    return m


def test_stalled_startup_does_not_consume_lease(manager):
    activation.activate(manager, manager.pid)
    assert len(manager.requests) == 1 and manager.requests[0] > .7


@pytest.mark.parametrize('field, value, requests', [
    ('pid', 17, 0), ('inactive', False, 0), ('rt_running', False, 0),
    ('inhibit', True, 0), ('duplicate', True, 0), ('accept', False, 1), ('ack', False, 1),
    ('mask', 127, 0), ('stalled_after_load', True, 0), ('polluted', True, 0),
    ('refused', 'load', 0), ('refused', 'configure', 0),
    ('hold_for_switch', True, 1), ('unexpected_lease', True, 1),
])
def test_unconfirmed_transition_never_retries(manager, field, value, requests):
    setattr(manager, field, value)
    with pytest.raises(RuntimeError):
        activation.activate(manager, 42)
    assert len(manager.requests) == requests
    assert not manager.switches
    if field in ('duplicate', 'pid', 'mask', 'inhibit'):
        assert not manager.controllers


@pytest.mark.parametrize('drive,gravity', [('MIT', True), ('MIT', False), ('POS_VEL', False)])
@pytest.mark.parametrize('gripper', [True, False])
def test_only_one_group_switch_after_ack(manager, drive, gravity, gripper):
    manager.drive = drive
    manager.mask = 127 if gripper else 63
    activation.activate(manager, manager.pid, drive, gravity, gripper)
    active = {'joint_state_broadcaster', 'arm_trajectory_controller'}
    if gripper:
        active.add('gripper_trajectory_controller')
    if gravity:
        active.add('gravity_compensation_controller')
    assert manager.switches == [active]
    inactive = {'arm_teleop_controller', 'joint4_calibration_controller', 'vla_position_controller'}
    if not gravity:
        inactive.add('gravity_compensation_controller')
    assert {name for name, state in manager.controllers.items() if state == 'inactive'} == inactive


def test_pos_vel_never_preloads_invalid_profile(manager):
    with pytest.raises(ValueError):
        activation.activate(manager, manager.pid, 'POS_VEL', gravity=True)
    assert not manager.controllers and not manager.requests


@pytest.mark.parametrize('field', ['ack', 'unexpected_lease'])
def test_mit_requires_first_ack_and_released_lease(manager, field):
    manager.drive = 'MIT'
    setattr(manager, field, field != 'ack')
    reason = 'first MIT hold not acknowledged' if field == 'ack' else 'drive no longer ready'
    with pytest.raises(RuntimeError, match=reason):
        activation.activate(manager, manager.pid, 'MIT', gravity=True)
    assert len(manager.requests) == 1 and not manager.switches


@pytest.mark.parametrize('field,value', [
    ('refused', 'switch'), ('refused', 'switch_timeout'), ('partial_switch', True),
])
def test_failed_switch_never_retries_or_reports_success(manager, field, value):
    setattr(manager, field, value)
    with pytest.raises(RuntimeError):
        activation.activate(manager, manager.pid)
    assert len(manager.requests) == len(manager.switches) == 1


def test_lagging_graph_may_only_be_waited_for_before_mutation(manager):
    real = manager.get_node_names_and_namespaces
    manager.get_node_names_and_namespaces = lambda: real() if manager.now >= .06 else []
    activation.require_unique_session(manager, .15)
    assert manager.now >= .06 and not manager.requests
    manager.get_node_names_and_namespaces = lambda: []
    with pytest.raises(RuntimeError):
        activation.require_unique_session(manager)
    with pytest.raises(RuntimeError):
        activation.require_unique_session(manager, .15)
    assert not manager.requests


def test_service_discovery_precedes_preload(manager, monkeypatch):
    def missing(ros, client, deadline):
        if client is activation.SwitchController:
            raise RuntimeError('switch discovery timeout')
    monkeypatch.setattr(activation, 'wait_service', missing)
    with pytest.raises(RuntimeError, match='discovery timeout'):
        activation.activate(manager, 42)
    assert not manager.controllers and not manager.requests


def test_ambiguous_graph_rejected_before_new_calls(manager):
    manager.get_node_names_and_namespaces = lambda: [
        ('controller_manager', '/'), ('microros_stm32h723_hardware', '/'),
        ('controller_manager', '/unrelated')]
    with pytest.raises(RuntimeError, match='ambiguous'):
        activation.activate(manager, 42)
    assert not manager.controllers and not manager.requests


@pytest.mark.parametrize('endpoint', ['load_controller', 'configure_controller',
                                      'set_hardware_component_state', 'switch_controller'])
def test_mutation_timeout_detaches_future_without_replay(endpoint, monkeypatch):
    from concurrent.futures import Future
    from unittest.mock import Mock

    node = Manager()
    future = Future()
    name = activation.MANAGER + '/' + endpoint
    client = Mock(srv_name=name, srv_type=activation.MUTATIONS[name])
    client.call_async.return_value = future
    request = object()
    monkeypatch.setattr(activation, 'rclpy', Mock(ok=lambda: True))
    with pytest.raises(RuntimeError, match='unknown, not retrying'):
        activation.call(node, client, request, activation.time.monotonic() + 1)
    client.call_async.assert_called_once_with(request)
    client.remove_pending_request.assert_called_once_with(future)


@pytest.mark.parametrize('reason', ['lost', 'remapped', 'wrong_type'])
def test_never_wait_for_replacement_manager_before_write(reason):
    from unittest.mock import Mock

    name = activation.MANAGER + '/load_controller'
    client = Mock(srv_name=name, srv_type=activation.LoadController)
    if reason == 'remapped':
        client.srv_name = activation.PLUGIN + '/disable'
    elif reason == 'wrong_type':
        client.srv_type = activation.Trigger
    else:
        client.service_is_ready.return_value = False
    with pytest.raises((ValueError, RuntimeError), match='not a startup service|service lost'):
        activation.call(Manager(), client, object(), activation.time.monotonic() + 1)
    client.call_async.assert_not_called()
    client.wait_for_service.assert_not_called()


@pytest.mark.parametrize('preset', ['gravity', 'friction'])
def test_identification_activates_one_verified_group(manager, preset):
    manager.drive, manager.mask, manager.preset = 'MIT', 127, preset
    activation.activate(manager, manager.pid, 'MIT', True, True, identification=preset)
    expected = {'joint_state_broadcaster', 'gravity_id_arm_controller',
                'gravity_id_gripper_controller', 'gravity_identification_controller'}
    if preset == 'gravity':
        assert manager.switches == [expected]
        assert 'arm_trajectory_controller' not in manager.controllers
        assert 'gravity_compensation_controller' not in manager.controllers
    else:
        assert manager.switches == [{'joint_state_broadcaster', 'arm_trajectory_controller',
                                    'gripper_trajectory_controller', 'gravity_compensation_controller'}]
    assert len(manager.requests) == 1


def test_identification_refuses_stale_hardware_and_wrong_group(manager):
    manager.drive, manager.mask = 'MIT', 127
    with pytest.raises(RuntimeError, match='unexpected session'):
        activation.activate(manager, manager.pid, 'MIT', True, True, identification='gravity')
    for options in [('MIT', True, False), ('POS_VEL', False, True), ('MIT', False, True)]:
        with pytest.raises(ValueError):
            activation.activate(manager, manager.pid, *options, identification='gravity')
    assert not manager.requests and not manager.controllers


@pytest.mark.parametrize('bad', [None, 'version', 'type', 'effort', 'incomplete', 'lease'])
def test_pos_vel_gravity_verifies_reader_and_all_claims(manager, bad):
    from trajectory_shutdown import POS_VEL_GRAVITY_CONTROLLERS
    manager.drive, manager.mask, manager.preset = 'POS_VEL', 127, 'gravity_pos_vel'
    manager.types = dict(POS_VEL_GRAVITY_CONTROLLERS)
    manager.claims = {
        'gravity_id_arm_controller': [f'joint{j}/{k}' for j in range(1, 7) for k in ('position', 'velocity')],
        'gravity_id_gripper_controller': ['gripper_finger_left_joint/position', 'gripper_finger_left_joint/velocity'],
    }
    if bad == 'version':
        manager.version = 0
    elif bad == 'type':
        manager.types['gravity_identification_controller'] = 'microros_stm32h723_bridge/GravityIdentificationController'
    elif bad == 'effort':
        manager.claims['gravity_identification_controller'] = ['joint1/effort']
    elif bad == 'incomplete':
        manager.claims['gravity_id_arm_controller'].pop()
    elif bad == 'lease':
        manager.unexpected_lease = True

    def activate():
        activation.activate(manager, manager.pid, 'POS_VEL', False, True, identification='gravity_pos_vel')

    if bad:
        with pytest.raises(RuntimeError):
            activate()
        if bad in ('version', 'type'):
            assert not manager.requests
    else:
        activate()
        assert manager.switches == [set(manager.types)] and len(manager.requests) == 1


@pytest.mark.parametrize('options', [('MIT', True, True), ('POS_VEL', False, False), ('POS_VEL', True, True)])
def test_pos_vel_gravity_refuses_incompatible_presets(manager, options):
    with pytest.raises(ValueError):
        activation.activate(manager, manager.pid, *options, identification='gravity_pos_vel')
    assert not manager.requests
