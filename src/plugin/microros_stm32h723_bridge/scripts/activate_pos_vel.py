#!/usr/bin/env python3
"""Preload managed controllers, activate this launch's hardware, then switch strictly."""

import argparse
import json
import sys
import time

import rclpy
from controller_manager_msgs.srv import (
    ConfigureController, ListControllers, ListHardwareComponents, LoadController,
    SetHardwareComponentState, SwitchController,
)
from lifecycle_msgs.msg import State
from rclpy.utilities import remove_ros_args
from std_srvs.srv import Trigger


MANAGER = '/controller_manager'
HARDWARE = 'Stm32H723ArmSystem'
PLUGIN = '/microros_stm32h723_hardware'
GRAVITY = 'gravity_compensation_controller'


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


def require_unique_session(node, discover_until=None):
    while True:
        names = node.get_node_names_and_namespaces()
        counts = [names.count((name[1:], '/')) for name in (MANAGER, PLUGIN)]
        if counts == [1, 1]:
            return
        if max(counts) > 1 or discover_until is None or time.monotonic() >= discover_until:
            raise RuntimeError('ambiguous or missing manager/hardware node')
        time.sleep(.03)


def activate(node, manager_pid, drive='POS_VEL', gravity=False, gripper=False):
    if drive not in ('MIT', 'POS_VEL') or (gravity and drive != 'MIT'):
        raise ValueError('incompatible trajectory drive and gravity settings')
    selected = ['joint_state_broadcaster', 'arm_trajectory_controller']
    if gripper:
        selected.append('gripper_trajectory_controller')
    if gravity:
        selected.append(GRAVITY)
    preload = selected + ['arm_teleop_controller', 'joint4_calibration_controller',
                          'vla_position_controller']
    if not gravity:
        preload.append(GRAVITY)

    status = node.create_client(Trigger, PLUGIN + '/trajectory_drive_status')
    components = node.create_client(ListHardwareComponents, MANAGER + '/list_hardware_components')
    transition = node.create_client(SetHardwareComponentState, MANAGER + '/set_hardware_component_state')
    controllers = node.create_client(ListControllers, MANAGER + '/list_controllers')
    load = node.create_client(LoadController, MANAGER + '/load_controller')
    configure = node.create_client(ConfigureController, MANAGER + '/configure_controller')
    switch = node.create_client(SwitchController, MANAGER + '/switch_controller')

    def observe(deadline):
        reply = call(node, status, Trigger.Request(), deadline)
        snapshot = json.loads(reply.message) if reply.success else {}
        if (snapshot.get('manager_pid') != manager_pid or snapshot.get('managed') is not True
                or snapshot.get('drive_mode') != drive
                or snapshot.get('joint_mask') != (127 if gripper else 63)):
            raise RuntimeError(f"unexpected session: expected PID {manager_pid}, "
                               f"observed PID {snapshot.get('manager_pid')} drive={snapshot.get('drive_mode')} "
                               f"mask={snapshot.get('joint_mask')}")
        if snapshot.get('motion_inhibited') is not False:
            raise RuntimeError('motion inhibited; see first Motion inhibited event for lease and sequence')
        return snapshot

    def require_inactive(deadline, discovering=False):
        available = call(node, components, ListHardwareComponents.Request(), deadline).component
        if [c.state.id for c in available if c.name == HARDWARE] != [State.PRIMARY_STATE_INACTIVE]:
            raise RuntimeError(f'{HARDWARE} must start inactive')
        sample = observe(deadline)
        require_unique_session(node, deadline if discovering else None)
        if sample['active'] is not False:
            raise RuntimeError('hardware was already activated')
        return sample['inactive_write_cycles']

    def check_controllers(deadline, loaded, active=()):
        states = call(node, controllers, ListControllers.Request(), deadline).controller
        expected = {name: 'active' if name in active else 'inactive' for name in loaded}
        actual = {c.name: c.state for c in states}
        unexpected_claims = {c.name: list(c.claimed_interfaces) for c in states
                             if c.name not in active and c.claimed_interfaces}
        if len(states) != len(expected) or actual != expected or unexpected_claims:
            raise RuntimeError(f'controller state mismatch: expected={expected} actual={actual} '
                               f'unexpected_claims={unexpected_claims}')

    # No spawner processes, plugin loads or DDS client creation after admission.
    started = time.monotonic()
    deadline = started + 12.
    require_inactive(deadline, discovering=True)
    check_controllers(deadline, [])
    for name in preload:
        if not call(node, load, LoadController.Request(name=name), deadline).ok:
            raise RuntimeError(f'load refused: {name}')
        if not call(node, configure, ConfigureController.Request(name=name), deadline).ok:
            raise RuntimeError(f'configuration refused: {name}')
    check_controllers(deadline, preload)
    node.get_logger().info(f'{drive} controllers preloaded: {len(preload)} inactive '
                           f'elapsed_ms={(time.monotonic() - started) * 1000:.0f}')

    # Verify write progression *after* the expensive plugin initialization.
    previous = require_inactive(deadline)
    while True:
        if time.monotonic() >= deadline:
            raise RuntimeError('inactive write loop did not advance; no lease requested')
        time.sleep(.03)
        cycles = require_inactive(deadline)
        if cycles > previous:
            break
    node.get_logger().info(f'{drive} RT loop ready: manager_pid={manager_pid} inactive_writes={cycles}')
    request = SetHardwareComponentState.Request()
    request.name = HARDWARE
    request.target_state.id = State.PRIMARY_STATE_ACTIVE
    request.target_state.label = 'active'
    result = call(node, transition, request, time.monotonic() + 15.)
    if not result.ok or result.state.id != State.PRIMARY_STATE_ACTIVE:
        raise RuntimeError(f'{HARDWARE} activation refused, state={result.state.label}')

    def confirmed(deadline):
        sample = observe(deadline)
        if (sample['active'] is not True or sample['ready'] is not True
                or (sample['lease_id'] > 0) != (drive == 'POS_VEL')
                or sample['hold_for_switch'] is not False):
            raise RuntimeError('drive no longer ready for first hold')
        return sample['first_pos_vel_ack' if drive == 'POS_VEL' else 'first_mit_ack'] is True

    # Waiting inside on_activate would block the manager's hardware write.
    deadline = time.monotonic() + 3.
    while time.monotonic() < deadline:
        if confirmed(deadline):
            break
        time.sleep(.03)
    else:
        raise RuntimeError(f'first {drive} hold not acknowledged within 3000 ms')
    require_unique_session(node)
    node.get_logger().info(f'{drive} hold confirmed; starting trajectory controllers')
    request = SwitchController.Request()
    request.activate_controllers = selected
    request.strictness = SwitchController.Request.STRICT
    request.activate_asap = False
    request.timeout.sec = 3
    deadline = time.monotonic() + 5.
    if not call(node, switch, request, deadline).ok:
        raise RuntimeError(f'strict switch refused: {selected}')
    check_controllers(deadline, preload, selected)
    if not confirmed(deadline):
        raise RuntimeError('drive acknowledgement lost during controller switch')
    node.get_logger().info(f'{drive} controllers active: {selected} '
                           f'elapsed_ms={(time.monotonic() - started) * 1000:.0f}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('manager_pid', type=int)
    parser.add_argument('drive', choices=('MIT', 'POS_VEL'))
    parser.add_argument('gravity', choices=('true', 'false'))
    parser.add_argument('gripper', choices=('true', 'false'))
    args = parser.parse_args(remove_ros_args(args=sys.argv)[1:])
    rclpy.init()
    node = rclpy.create_node('activate_trajectory')
    try:
        activate(node, args.manager_pid, args.drive, args.gravity == 'true', args.gripper == 'true')
    except Exception as exc:
        node.get_logger().error(f'{args.drive} startup stopped: {exc}; verify controller and hardware states')
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
