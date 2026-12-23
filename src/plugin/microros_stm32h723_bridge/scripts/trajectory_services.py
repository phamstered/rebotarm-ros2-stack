"""Bounded read-only ROS queries for managed trajectory sessions."""

import time


# Trigger is also used for HOLD and DISABLE. A request type alone is not an
# indication that another call is harmless. Never replay generic service calls.
READS = {
    '/controller_manager/list_hardware_components': 'ListHardwareComponents',
    '/controller_manager/list_controllers': 'ListControllers',
    '/controller_manager/list_hardware_interfaces': 'ListHardwareInterfaces',
    '/microros_stm32h723_hardware/trajectory_drive_status': 'Trigger',
}


def wait_service(ros, client, deadline):
    # Humble wait_for_service sleeps in 250 ms increments, even on localhost.
    while ros.ok():
        left = deadline - time.monotonic()
        if left <= 0:
            break
        if client.service_is_ready():
            return
        time.sleep(min(.01, left))
    raise RuntimeError(f'{client.srv_name} discovery timeout or ROS context closed; no request sent')


def _query(ros, node, client, until, deadline, guard, prepare_retry=None):
    if guard:
        guard()
    if not ros.ok() or time.monotonic() >= until:
        raise RuntimeError(f'{client.srv_name} deadline before read')
    future = client.call_async(client.srv_type.Request())

    def waiting():
        return not future.done() and not future.cancelled() and ros.ok() and time.monotonic() < until

    try:
        if prepare_retry:
            # Let quick reads finish with no extra endpoints. A slow first
            # request and DDS discovery of the standby reader can overlap.
            ros.spin_until_future_complete(
                node, future, timeout_sec=max(0., min(.05, until - time.monotonic())))
            if waiting():
                prepare_retry()
        if waiting():
            ros.spin_until_future_complete(node, future, timeout_sec=max(0., until - time.monotonic()))
        if future.cancelled() or not ros.ok():
            raise RuntimeError(f'{client.srv_name} read cancelled or ROS context closed')
        if not future.done():
            return None
        result = future.result()
        if result is None or time.monotonic() >= deadline:
            raise RuntimeError(f'{client.srv_name} response expired or invalid')
        return result
    finally:
        client.remove_pending_request(future)


def read_service(ros, node, client, deadline, *, response_budget=None, guard=None, rematch=False):
    """Allow one more read on missing reply, sharing the caller's absolute deadline."""
    name = client.srv_name
    if name not in READS or client.srv_type.__name__ != READS[name]:
        raise ValueError(f'{name} is not an approved status query')
    started = time.monotonic()
    wait_service(ros, client, deadline)
    matched = time.monotonic()
    if response_budget is not None:
        deadline = min(deadline, matched + response_budget)
    retry = client

    def prepare_retry():
        nonlocal retry
        retry = node.create_client(client.srv_type, name)
        if retry.srv_name != name or retry.srv_type is not client.srv_type:
            raise RuntimeError(f'{name} standby reader does not match the original service')

    try:
        first_end = min(deadline, matched + .4)
        prepare = prepare_retry if rematch and first_end < deadline else None
        reply = _query(ros, node, client, first_end, deadline, guard, prepare)
        if reply is not None:
            if retry is not client:
                node.get_logger().info(
                    f'{name} first read completed with standby reader '
                    f'response_ms={(time.monotonic() - matched) * 1000:.0f}')
            return reply
        if time.monotonic() >= deadline:
            raise RuntimeError(f'{name} response timeout; read budget exhausted')
        node.get_logger().warning(
            f'{name} read response timeout; retrying read once '
            f'discovery_ms={(matched - started) * 1000:.0f} '
            f'first_ms={(time.monotonic() - matched) * 1000:.0f} rematch={retry is not client}')
        wait_service(ros, retry, deadline)
        second = time.monotonic()
        reply = _query(ros, node, retry, deadline, deadline, guard)
        timing = (f'response_ms={(time.monotonic() - second) * 1000:.0f} '
                  f'total_ms={(time.monotonic() - started) * 1000:.0f}')
        if reply is None:
            raise RuntimeError(f'{name} response timeout after two reads {timing}')
        node.get_logger().info(f'{name} read recovered {timing}')
        return reply
    finally:
        if retry is not client:
            node.destroy_client(retry)
