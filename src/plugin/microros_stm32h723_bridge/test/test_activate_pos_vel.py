"""No DDS or hardware. Model the launcher's lifecycle clients and elapsed time."""
import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace

import pytest

spec = importlib.util.spec_from_file_location(
    'activation', Path(__file__).parents[1] / 'scripts' / 'activate_pos_vel.py')
activation = importlib.util.module_from_spec(spec)
spec.loader.exec_module(activation)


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
        if client is activation.ListHardwareComponents:
            state = SimpleNamespace(id=2 if self.inactive else 3)
            return SimpleNamespace(component=[SimpleNamespace(name=activation.HARDWARE, state=state)])
        if client is activation.SetHardwareComponentState:
            self.requests.append(self.now)
            assert request.target_state.id == 3
            return SimpleNamespace(ok=self.accept, state=request.target_state)
        assert client is activation.Trigger
        active = bool(self.requests)
        # Deliberately simulate a 700 ms stall before write() starts, longer
        # than the old firmware's entire 500 ms acquisition window.
        writes = int(max(0., self.now - .7) * 100) if self.rt_running else 0
        return SimpleNamespace(success=True, message=json.dumps(dict(
            manager_pid=self.pid, managed=True, drive_mode='POS_VEL', motion_inhibited=self.inhibit,
            active=active, ready=active, inactive_write_cycles=writes, lease_id=int(active),
            hold_for_switch=False, first_pos_vel_ack=active and self.ack)))


@pytest.fixture
def manager(monkeypatch):
    m = Manager()
    monkeypatch.setattr(activation, 'time', SimpleNamespace(monotonic=lambda: m.now, sleep=m.sleep))
    monkeypatch.setattr(activation, 'call', m.call)
    return m


def test_stalled_startup_does_not_consume_lease(manager):
    activation.activate(manager, manager.pid)
    assert len(manager.requests) == 1 and manager.requests[0] > .7


@pytest.mark.parametrize('field, value, requests', [
    ('pid', 17, 0), ('inactive', False, 0), ('rt_running', False, 0),
    ('inhibit', True, 0), ('duplicate', True, 0), ('accept', False, 1), ('ack', False, 1),
])
def test_unconfirmed_transition_never_retries(manager, field, value, requests):
    setattr(manager, field, value)
    with pytest.raises(RuntimeError):
        activation.activate(manager, 42)
    assert len(manager.requests) == requests
