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

from trajectory_services import READS, read_service, wait_service
from trajectory_shutdown import check_pos_vel_gravity


MANAGER = '/controller_manager'
HARDWARE = 'Stm32H723ArmSystem'
PLUGIN = '/microros_stm32h723_hardware'
GRAVITY = 'gravity_compensation_controller'
MUTATIONS = {
    MANAGER + '/load_controller': LoadController,
    MANAGER + '/configure_controller': ConfigureController,
    MANAGER + '/set_hardware_component_state': SetHardwareComponentState,
    MANAGER + '/switch_controller': SwitchController,
}


def call(node, client, request, deadline):
    if client.srv_name in READS:
        return read_service(rclpy, node, client, deadline, response_budget=2.,
                            guard=lambda: require_unique_session(node),
                            rematch=client.srv_type is ListHardwareComponents)

    # All services matched before preloading. Do not wait for a replacement
    # manager on a write path or replay a mutation with an unknown outcome.
    if client.srv_name not in MUTATIONS or client.srv_type is not MUTATIONS[client.srv_name]:
        raise ValueError(f'{client.srv_name} is not a startup service')
    require_unique_session(node)
    if not client.service_is_ready():
        raise RuntimeError(f'{client.srv_name} service lost before mutation; no request sent')
    if not rclpy.ok() or time.monotonic() >= deadline:
        raise RuntimeError(f'{client.srv_name} deadline before request')
    future = client.call_async(request)
    try:
        rclpy.spin_until_future_complete(node, future, timeout_sec=max(0., deadline - time.monotonic()))
        if (not future.done() or future.cancelled() or not rclpy.ok()
                or time.monotonic() >= deadline):
            raise RuntimeError(f'{client.srv_name} result unknown, not retrying')
        return future.result()
    finally:
        client.remove_pending_request(future)


def require_unique_session(node, discover_until=None):
    while True:
        names = node.get_node_names_and_namespaces()
        matches = [[ns for name, ns in names if name == target[1:]] for target in (MANAGER, PLUGIN)]
        if matches == [['/'], ['/']]:
            return
        if any(item and item != ['/'] for item in matches) or discover_until is None:
            raise RuntimeError(f'ambiguous or missing manager/hardware node: {matches}')
        left = discover_until - time.monotonic()
        if left <= 0:
            raise RuntimeError(f'manager/hardware discovery timeout: {matches}')
        time.sleep(min(.01, left))


def activate(node, manager_pid, drive='POS_VEL', gravity=False, gripper=False, *, resident=None, identification='none'):
    if drive not in ('MIT', 'POS_VEL') or (gravity and drive != 'MIT'):
        raise ValueError('incompatible trajectory drive and gravity settings')
    pos_vel_gravity = identification == 'gravity_pos_vel'
    if identification != 'none' and (resident or not (
            (identification == 'friction' and drive == 'MIT' and gravity) or
            (identification == 'gravity' and drive == 'MIT' and gravity and gripper) or
            (pos_vel_gravity and drive == 'POS_VEL' and not gravity and gripper))):
        raise ValueError('identification requires a matching fresh group and gravity ID requires a gripper')
    selected = ['joint_state_broadcaster', 'arm_trajectory_controller']
    if gripper:
        selected.append('gripper_trajectory_controller')
    if gravity:
        selected.append(GRAVITY)
    preload = selected + ['arm_teleop_controller', 'joint4_calibration_controller',
                          'vla_position_controller']
    if not gravity:
        preload.append(GRAVITY)

    if identification == 'gravity' or pos_vel_gravity:
        # Separate JTC endpoints keep ordinary MoveIt/teleop/gripper commands out.
        selected = ['joint_state_broadcaster', 'gravity_id_arm_controller',
                    'gravity_id_gripper_controller', 'gravity_identification_controller']
        preload = list(selected)

    status = resident.status if resident else node.create_client(Trigger, PLUGIN + '/trajectory_drive_status')
    components = resident.components if resident else node.create_client(
        ListHardwareComponents, MANAGER + '/list_hardware_components')
    transition = resident.transition if resident else node.create_client(
        SetHardwareComponentState, MANAGER + '/set_hardware_component_state')
    controllers = resident.controllers if resident else node.create_client(ListControllers, MANAGER + '/list_controllers')
    load = node.create_client(LoadController, MANAGER + '/load_controller')
    configure = node.create_client(ConfigureController, MANAGER + '/configure_controller')
    switch = resident.switch if resident else node.create_client(SwitchController, MANAGER + '/switch_controller')

    def observe(deadline):
        reply = call(node, status, Trigger.Request(), deadline)
        snapshot = json.loads(reply.message) if reply.success else {}
        if (snapshot.get('manager_pid') != manager_pid or snapshot.get('managed') is not True
                or snapshot.get('identification', 'none') != identification
                or snapshot.get('drive_mode') != drive
                or (pos_vel_gravity and (snapshot.get('gravity_profiles_version') != 1
                    or snapshot.get('launch_drive_mode') != drive or snapshot.get('prepared') is not False))
                or snapshot.get('joint_mask') != (127 if gripper else 63)):
            raise RuntimeError(f"unexpected session: expected PID {manager_pid}, "
                               f"observed PID {snapshot.get('manager_pid')} drive={snapshot.get('drive_mode')} "
                               f"mask={snapshot.get('joint_mask')}")
        if resident:
            resident.verify_runtime(snapshot)
        if snapshot.get('motion_inhibited') is not False:
            raise RuntimeError('motion inhibited; see first Motion inhibited event for lease and sequence')
        return snapshot

    def require_inactive(deadline):
        available = call(node, components, ListHardwareComponents.Request(), deadline).component
        if [c.state.id for c in available if c.name == HARDWARE] != [State.PRIMARY_STATE_INACTIVE]:
            raise RuntimeError(f'{HARDWARE} must start inactive')
        sample = observe(deadline)
        require_unique_session(node)
        if sample['active'] is not False:
            raise RuntimeError('hardware was already activated')
        return sample['inactive_write_cycles']

    def check_controllers(deadline, loaded, active=()):
        states = call(node, controllers, ListControllers.Request(), deadline).controller
        expected = {name: 'active' if name in active else 'inactive' for name in loaded}
        actual = {c.name: c.state for c in states}
        if pos_vel_gravity and loaded:
            check_pos_vel_gravity(states, active=bool(active))
        unexpected_claims = {c.name: list(c.claimed_interfaces) for c in states
                             if c.name not in active and c.claimed_interfaces}
        if len(states) != len(expected) or actual != expected or unexpected_claims:
            raise RuntimeError(f'controller state mismatch: expected={expected} actual={actual} '
                               f'unexpected_claims={unexpected_claims}')

    # No spawner processes, plugin loads or DDS client creation after admission.
    started = time.monotonic()
    deadline = started + 12.
    # Every client exists before the graph check. Let matching overlap discovery
    # and verify the new plugin PID on both sides of the initial controller list.
    require_unique_session(node, deadline)
    discovered = time.monotonic()
    for client in (status, components, controllers, load, configure, transition, switch):
        wait_service(rclpy, client, deadline)
    matched = time.monotonic()
    require_inactive(deadline)
    check_controllers(deadline, [])
    observe(deadline)
    node.get_logger().info(
        f'{drive} manager_pid={manager_pid} graph_ms={(discovered - started) * 1000:.0f} '
        f'match_ms={(matched - discovered) * 1000:.0f} '
        f'snapshot_ms={(time.monotonic() - matched) * 1000:.0f}')
    for name in preload:
        if resident:
            resident.guard()
        if not call(node, load, LoadController.Request(name=name), deadline).ok:
            raise RuntimeError(f'load refused: {name}')
        if resident:
            if name == 'arm_trajectory_controller':
                resident.set_tolerances(deadline)
            resident.guard()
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
    if resident:
        resident.confirm_prepared(preload)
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
    if resident:
        resident.confirm_identity()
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
    parser.add_argument('--identification', choices=('none', 'gravity', 'gravity_pos_vel', 'friction'), default='none')
    args = parser.parse_args(remove_ros_args(args=sys.argv)[1:])
    rclpy.init()
    node = rclpy.create_node('activate_trajectory')
    try:
        activate(node, args.manager_pid, args.drive, args.gravity == 'true', args.gripper == 'true',
                 identification=args.identification)
    except Exception as exc:
        node.get_logger().error(f'{args.drive} startup stopped: {exc}; verify controller and hardware states')
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
