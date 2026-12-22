"""Observer boundaries, without the robot or a live ROS graph."""
import importlib.util
import os
from pathlib import Path
import socket
from types import SimpleNamespace as Obj
from unittest.mock import Mock

import pytest

path = Path(__file__).parents[1] / 'scripts' / 'trajectory_session.py'
spec = importlib.util.spec_from_file_location('session', path)
session = importlib.util.module_from_spec(spec)
spec.loader.exec_module(session)


@pytest.mark.parametrize('value', ['disable', 'hold', 'hold_for_switch', 'prepare', 'switch_controllers',
                                   '/my_topic', ['ready', 'MIT', True, .2], ['disabled', 'POS_VEL', 128, .2],
                                   ['disabled', 'MIT', 63, float('nan')], ['ready', 'MIT', 0, .1],
                                   ['ready', 'MIT', 63, True], ['preflight', 'other', 7, .1]])
def test_rejects_mutation_and_invalid_requests(value):
    with pytest.raises(ValueError):
        session.request(value)


def test_key_is_per_transport_and_domain(monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '219')
    path = session.endpoint()
    assert path.parent.stat().st_uid == os.getuid()
    assert not path.parent.stat().st_mode & 0o077
    monkeypatch.setenv('ROS_DOMAIN_ID', '218')
    assert path != session.endpoint()
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    one = session.endpoint()
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '0')
    assert one != session.endpoint()


def test_socket_has_size_and_framing_limits(monkeypatch):
    if not hasattr(socket, 'SO_PEERCRED'):
        monkeypatch.setattr(session, 'peer_uid', lambda stream: os.getuid())
    a, b = socket.socketpair()
    with a, b:
        session.send(a, 'hardware')
        assert session.receive(b) == 'hardware'
        with pytest.raises(ValueError):
            session.send(a, 'X' * session.MAX_BYTES)
        a.sendall(b'{}')
        a.shutdown(socket.SHUT_WR)
        with pytest.raises(ValueError):
            session.receive(b)


def test_each_request_discards_idle_sample_replays_and_old_stamps():
    watcher = session.Observer.__new__(session.Observer)
    watcher.node = Mock()
    watcher.node.get_clock.return_value.now.return_value.nanoseconds = 2_000_000_000
    seen = []
    watcher.callbacks = dict(motor=seen.append)
    watcher.stamps = {}
    def feed(sec, ns):
        watcher.accept('motor', Obj(header=Obj(stamp=Obj(sec=sec, nanosec=ns))))
    for sec, ns in [(1, 500_000_000), (2, 1), (2, 1), (2, 0), (2, 60_000_000), (2, -1)]:
        feed(sec, ns)
    assert not seen
    feed(2, 2)
    assert len(seen) == 1
    watcher.stamps.clear()
    feed(2, 3)
    assert len(seen) == 1


def test_failed_query_clears_request_state_and_subscriptions():
    watcher = session.Observer.__new__(session.Observer)
    watcher.node = Mock()
    watcher.temporary = ['temporary']
    watcher.stamps = dict(motor=1)
    watcher.callbacks = dict(motor=Mock())
    watcher.runtime_client = Mock()
    watcher.query = Mock(side_effect=RuntimeError('lost service'))
    with pytest.raises(RuntimeError, match='expired'):
        watcher.check('runtime', session.time.monotonic() - 1)
    watcher.query.assert_not_called()
    with pytest.raises(RuntimeError, match='lost service'):
        watcher.check('runtime', session.time.monotonic() + 3)
    assert not watcher.stamps and not watcher.callbacks and not watcher.temporary
    watcher.node.destroy_subscription.assert_called_once_with('temporary')


def test_rejects_foreign_peer_before_reading(monkeypatch):
    monkeypatch.setattr(session, 'peer_uid', lambda stream: os.getuid() + 1)
    with pytest.raises(PermissionError):
        session.receive(None)
