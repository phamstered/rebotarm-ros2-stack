"""Deadline, graph and write boundaries without ROS or an active manager."""
from concurrent.futures import Future
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / 'scripts'))
try:
    import trajectory_services as svc
finally:
    sys.path.pop(0)


@pytest.fixture
def setup(monkeypatch):
    clock = SimpleNamespace(t=0.)
    def advance(seconds):
        clock.t += seconds
    monkeypatch.setattr(svc, 'time', SimpleNamespace(monotonic=lambda: clock.t, sleep=advance))
    ros = Mock(ok=lambda: True)
    client = Mock(srv_name='/controller_manager/list_hardware_components',
                  srv_type=SimpleNamespace(__name__='ListHardwareComponents', Request=object))
    client.service_is_ready.side_effect = lambda: clock.t >= .03
    client.call_async.side_effect = lambda req: Future()
    return clock, ros, Mock(), client


def test_late_first_response_cannot_win_second_query(setup):
    clock, ros, node, client = setup
    pending = []
    def spin(node, future, timeout_sec):
        if not pending:
            clock.t += timeout_sec
        else:
            client.remove_pending_request.assert_called_once_with(pending[0])
            pending[0].set_result('old')
            future.set_result('new')
        pending.append(future)
    ros.spin_until_future_complete.side_effect = spin
    guard = Mock()
    assert svc.read_service(ros, node, client, 1., guard=guard) == 'new'
    assert clock.t == pytest.approx(.43)
    assert len(pending) == client.remove_pending_request.call_count == guard.call_count == 2
    assert client.call_async.call_args_list[0] != client.call_async.call_args_list[1]


@pytest.mark.parametrize('deadline,budget,limit,reads', [
    (.02, None, .02, 0), (.38, 2., .38, 1), (.9, 2., .9, 2), (5., .5, .53, 2)])
def test_timeout_shared_between_reads(setup, deadline, budget, limit, reads):
    clock, ros, node, client = setup
    def spin(node, future, timeout_sec):
        clock.t += timeout_sec
    ros.spin_until_future_complete.side_effect = spin
    with pytest.raises(RuntimeError, match='response timeout' if reads else 'discovery timeout'):
        svc.read_service(ros, node, client, deadline, response_budget=budget)
    assert client.call_async.call_count == client.remove_pending_request.call_count == reads
    assert clock.t == pytest.approx(limit)


def test_changed_identity_cancels_second_read(setup):
    clock, ros, node, client = setup
    guard = Mock(side_effect=[None, RuntimeError('session changed')])
    with pytest.raises(RuntimeError, match='session changed'):
        svc.read_service(ros, node, client, 3., guard=guard)
    assert client.call_async.call_count == client.remove_pending_request.call_count == 1


@pytest.mark.parametrize('result', ['expired', 'cancelled', 'exception'])
def test_only_missing_reply_may_repeat(setup, result):
    clock, ros, node, client = setup
    def spin(node, future, timeout_sec):
        if result == 'expired':
            clock.t = 1.
            future.set_result(True)
        elif result == 'cancelled':
            future.cancel()
        else:
            future.set_exception(RuntimeError(result))
    ros.spin_until_future_complete.side_effect = spin
    with pytest.raises(RuntimeError, match=result):
        svc.read_service(ros, node, client, 1.)
    assert client.call_async.call_count == client.remove_pending_request.call_count == 1


@pytest.mark.parametrize('name', [
    '/microros_stm32h723_hardware/disable', '/microros_stm32h723_hardware/hold_for_switch',
    '/controller_manager/load_controller', '/controller_manager/switch_controller',
    '/controller_manager/list_controllers',  # wrong service type
])
def test_writes_cannot_use_query_recovery(setup, name):
    _, ros, node, client = setup
    client.srv_name = name
    client.srv_type.__name__ = 'Trigger'
    with pytest.raises(ValueError, match='not an approved'):
        svc.read_service(ros, node, client, 5.)
    client.call_async.assert_not_called()


@pytest.mark.parametrize('available', [True, False])
def test_rematch_only_failed_reader_and_dispose_it(setup, available):
    clock, ros, node, client = setup
    retry = node.create_client.return_value
    retry.srv_name, retry.srv_type = client.srv_name, client.srv_type
    retry.service_is_ready.return_value = available
    first = Future()
    second = Future()
    client.call_async.side_effect = None
    client.call_async.return_value = first
    retry.call_async.return_value = second

    def spin(node, future, timeout_sec):
        if future is first:
            clock.t += timeout_sec
        else:
            first.set_result('late')
            second.set_result('matched')

    ros.spin_until_future_complete.side_effect = spin
    if available:
        assert svc.read_service(ros, node, client, 1., rematch=True) == 'matched'
        retry.remove_pending_request.assert_called_once_with(second)
    else:
        with pytest.raises(RuntimeError, match='discovery timeout'):
            svc.read_service(ros, node, client, 1., rematch=True)
        assert clock.t == pytest.approx(1.)
        retry.call_async.assert_not_called()
    client.call_async.assert_called_once()
    client.remove_pending_request.assert_called_once_with(first)
    node.create_client.assert_called_once_with(client.srv_type, client.srv_name)
    node.destroy_client.assert_called_once_with(retry)


def test_slow_reader_matches_in_parallel_with_first_reply(setup):
    clock, ros, node, client = setup
    retry = Mock(srv_type=client.srv_type, srv_name=client.srv_name)
    first = Future()
    second = Future()
    client.call_async.side_effect = lambda req: first
    retry.call_async.return_value = second
    retry.service_is_ready.return_value = True  # request writer can precede the reader
    calls = []

    def prepare(*args):
        assert not first.done()
        client.remove_pending_request.assert_not_called()
        calls.append(('match', clock.t))
        return retry

    def spin(node, future, timeout_sec):
        if future is first:
            retry.call_async.assert_not_called()
            clock.t += timeout_sec
        else:
            client.remove_pending_request.assert_called_once_with(first)
            calls.append(('retry', clock.t))
            # The server cannot send a reply until 300 ms after creation.
            if clock.t - calls[0][1] >= .3:
                future.set_result('matched')

    node.create_client.side_effect = prepare
    ros.spin_until_future_complete.side_effect = spin
    guard = Mock()
    assert svc.read_service(ros, node, client, 1., rematch=True, guard=guard) == 'matched'
    assert calls == [('match', pytest.approx(.08)), ('retry', pytest.approx(.43))]
    assert guard.call_count == 2
    retry.call_async.assert_called_once()
    retry.remove_pending_request.assert_called_once_with(second)
    node.destroy_client.assert_called_once_with(retry)
    assert 'response_ms=' in node.get_logger().info.call_args.args[0]


@pytest.mark.parametrize('delay', [.002, .15])
def test_first_reply_uses_no_second_request(setup, delay):
    clock, ros, node, client = setup
    retry = node.create_client.return_value
    retry.srv_type, retry.srv_name = client.srv_type, client.srv_name

    def spin(node, future, timeout_sec):
        clock.t = min(.03 + delay, clock.t + timeout_sec)
        if clock.t >= .03 + delay:
            future.set_result('original')

    ros.spin_until_future_complete.side_effect = spin
    assert svc.read_service(ros, node, client, 1., rematch=True) == 'original'
    assert clock.t == pytest.approx(.03 + delay)
    client.call_async.assert_called_once()
    client.remove_pending_request.assert_called_once()
    retry.call_async.assert_not_called()
    if delay < .05:
        node.create_client.assert_not_called()
        node.destroy_client.assert_not_called()
    else:
        node.create_client.assert_called_once()
        node.destroy_client.assert_called_once_with(retry)


@pytest.mark.parametrize('problem', ['guard', 'wrong_service', 'wrong_type', 'expired', 'cancelled'])
def test_warmed_reader_never_outlives_guard_or_deadline(setup, problem):
    clock, ros, node, client = setup
    retry = Mock(srv_type=client.srv_type, srv_name=client.srv_name)
    retry.service_is_ready.return_value = True
    guard = Mock()
    if problem == 'guard':
        guard.side_effect = [None, RuntimeError('changed identity')]
    elif problem == 'wrong_service':
        retry.srv_name = '/controller_manager/switch_controller'
    elif problem == 'wrong_type':
        retry.srv_type = SimpleNamespace(__name__='SwitchController')

    def prepare(*args):
        if problem == 'expired':
            clock.t = 1.
        return retry

    def spin(node, future, timeout_sec):
        clock.t += timeout_sec
        if problem == 'cancelled' and clock.t > .1:
            future.cancel()

    node.create_client.side_effect = prepare
    ros.spin_until_future_complete.side_effect = spin
    with pytest.raises(RuntimeError):
        svc.read_service(ros, node, client, 1., rematch=True, guard=guard)
    retry.call_async.assert_not_called()
    node.destroy_client.assert_called_once_with(retry)
    client.remove_pending_request.assert_called_once()


@pytest.mark.parametrize('deadline,budget,limit,warm', [
    (.3, 2., .3, False), (3., .4, .43, False), (1., 2., 1., True), (3., 2., 2.03, True)])
def test_standby_reader_shares_one_budget(setup, deadline, budget, limit, warm):
    clock, ros, node, client = setup
    retry = node.create_client.return_value
    retry.srv_type, retry.srv_name = client.srv_type, client.srv_name
    retry.service_is_ready.return_value = True
    retry.call_async.return_value = Future()

    def spin(node, future, timeout_sec):
        clock.t += timeout_sec

    ros.spin_until_future_complete.side_effect = spin
    with pytest.raises(RuntimeError, match='response timeout'):
        svc.read_service(ros, node, client, deadline, rematch=True, response_budget=budget)
    assert clock.t == pytest.approx(limit)
    assert node.create_client.call_count == node.destroy_client.call_count == int(warm)
    assert retry.call_async.call_count == retry.remove_pending_request.call_count == int(warm)
    client.remove_pending_request.assert_called_once()
