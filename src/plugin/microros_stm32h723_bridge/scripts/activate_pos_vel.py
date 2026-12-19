#!/usr/bin/env python3
"""Activate only the POS_VEL manager started by this launch, once, after RT writes."""

import json
import sys
import time

import rclpy
from controller_manager_msgs.srv import ListHardwareComponents, SetHardwareComponentState
from lifecycle_msgs.msg import State
from std_srvs.srv import Trigger


MANAGER = '/controller_manager'
HARDWARE = 'Stm32H723ArmSystem'
PLUGIN = '/microros_stm32h723_hardware'


def call(node, client, request, deadline):
    if not client.wait_for_service(timeout_sec=max(0., deadline - time.monotonic())):
        raise RuntimeError(f'{client.srv_name} unavailable')
    if not rclpy.ok() or time.monotonic() >= deadline:
        raise RuntimeError(f'{client.srv_name} deadline before request')
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=max(0., deadline - time.monotonic()))
    if not future.done() or future.cancelled():
        raise RuntimeError(f'{client.srv_name} result unknown, not retrying')
    return future.result()


def activate(node, manager_pid):
    status = node.create_client(Trigger, PLUGIN + '/trajectory_drive_status')
    components = node.create_client(ListHardwareComponents, MANAGER + '/list_hardware_components')
    transition = node.create_client(SetHardwareComponentState, MANAGER + '/set_hardware_component_state')

    def observe(deadline):
        reply = call(node, status, Trigger.Request(), deadline)
        snapshot = json.loads(reply.message) if reply.success else {}
        if (snapshot.get('manager_pid') != manager_pid or snapshot.get('managed') is not True
                or snapshot.get('drive_mode') != 'POS_VEL'):
            raise RuntimeError(f"unexpected session: expected PID {manager_pid}, "
                               f"observed PID {snapshot.get('manager_pid')} drive={snapshot.get('drive_mode')}")
        if snapshot.get('motion_inhibited') is not False:
            raise RuntimeError('motion inhibited; see first Motion inhibited event for lease and sequence')
        return snapshot

    deadline = time.monotonic() + 12.
    available = call(node, components, ListHardwareComponents.Request(), deadline).component
    if [c.state.id for c in available if c.name == HARDWARE] != [State.PRIMARY_STATE_INACTIVE]:
        raise RuntimeError(f'{HARDWARE} must start inactive')
    previous = None
    while True:
        if time.monotonic() >= deadline:
            raise RuntimeError('inactive write loop did not advance; no lease requested')
        sample = observe(deadline)
        if sample['active']:
            raise RuntimeError('hardware was already activated')
        cycles = sample['inactive_write_cycles']
        if previous is not None and cycles > previous:
            break
        previous = cycles
        time.sleep(.03)
    names = node.get_node_names_and_namespaces()
    if any(names.count((name[1:], '/')) != 1 for name in (MANAGER, PLUGIN)):
        raise RuntimeError('ambiguous or missing manager/hardware node')
    node.get_logger().info(f'POS_VEL RT loop ready: manager_pid={manager_pid} inactive_writes={cycles}')
    request = SetHardwareComponentState.Request()
    request.name = HARDWARE
    request.target_state.id = State.PRIMARY_STATE_ACTIVE
    request.target_state.label = 'active'
    result = call(node, transition, request, time.monotonic() + 15.)
    if not result.ok or result.state.id != State.PRIMARY_STATE_ACTIVE:
        raise RuntimeError(f'{HARDWARE} activation refused, state={result.state.label}')
    # Waiting inside on_activate would block the manager's hardware write.
    deadline = time.monotonic() + 3.
    while time.monotonic() < deadline:
        sample = observe(deadline)
        if (sample['active'] is not True or sample['ready'] is not True
                or not sample['lease_id'] or sample['hold_for_switch']):
            raise RuntimeError('drive no longer ready for first hold')
        if sample['first_pos_vel_ack'] is True:
            node.get_logger().info('POS_VEL hold confirmed; starting trajectory controllers')
            return
        time.sleep(.03)
    raise RuntimeError('first POS_VEL hold not acknowledged within 3000 ms')


def main():
    rclpy.init()
    node = rclpy.create_node('activate_pos_vel')
    try:
        activate(node, int(sys.argv[1]))
    except Exception as exc:
        node.get_logger().error(f'POS_VEL startup stopped: {exc}; trajectory controllers not started')
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
