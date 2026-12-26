#!/usr/bin/env python3
"""Preview a Desk identification report, or apply selected axes to a configured controller."""

import argparse
import json
import math
from pathlib import Path
import sys
import time


JOINTS = [f'joint{i}' for i in range(1, 7)]
CONTROLLER = 'gravity_compensation_controller'
CONTROLLER_TYPE = 'microros_stm32h723_bridge/GravityCompensationController'
FIELDS = {
    'gravity': ('gravity_scales', 'torque_biases'),
    'friction': ('friction_coulomb_nm', 'friction_viscous_nm_s_rad', 'friction_enabled'),
}


def number(value, name):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError(f'{name} must be finite')
    return float(value)


def parameters(report, selected, apply):
    """Extract a sparse update. Never take prior/default values from unselected rows."""
    if not isinstance(report, dict) or report.get('schema') != 'rebotarm.identification.v1':
        raise ValueError('expected rebotarm.identification.v1')
    kind, source, rows = report.get('kind'), report.get('source'), report.get('joints')
    if kind not in ('gravity', 'friction') or source not in ('live', 'import', 'example'):
        raise ValueError('unknown report kind or source')
    if apply and source != 'live':
        raise ValueError('only live reports may be applied')
    if (not isinstance(rows, list) or len(rows) != len(JOINTS)
            or any(not isinstance(row, dict) or row.get('name') != name
                   for name, row in zip(JOINTS, rows))):
        raise ValueError('expected joint1 through joint6 in order')
    changes = {}
    for name in selected:
        row = rows[JOINTS.index(name)]
        if row.get('error') is not None or number(row.get('rmse_nm'), 'rmse_nm') < 0:
            raise ValueError(f'{name}: invalid fit')
        if kind == 'gravity':
            scale = number(row.get('scale'), 'scale')
            if scale <= 0:
                raise ValueError(f'{name}: gravity scale must be positive')
            changes[name] = (scale, number(row.get('bias_nm'), 'bias_nm'))
        else:
            coulomb = number(row.get('coulomb_nm'), 'coulomb_nm')
            viscous = number(row.get('viscous_nm_s_rad'), 'viscous_nm_s_rad')
            if min(coulomb, viscous) < 0 or max(coulomb, viscous) == 0:
                raise ValueError(f'{name}: invalid friction coefficients')
            if (type(row.get('count')) is not int or row['count'] < 6
                    or number(row.get('span'), 'span') < .05 - 1e-6):
                raise ValueError(f'{name}: insufficient paired samples or speed range')
            changes[name] = (coulomb, viscous, True)
    return kind, changes


def update(kind, changes, read, write):
    fields = FIELDS[kind]
    guard = f'expected_{kind}_params'
    names = ['joints', *fields, guard]
    current = read(names)
    if current.get('joints') != JOINTS:
        raise ValueError('controller joint order mismatch')
    if not isinstance(current.get(guard), list):
        raise ValueError(f'controller lacks {guard}')
    for key in fields:
        values = current.get(key)
        if not isinstance(values, list) or len(values) != len(JOINTS):
            raise ValueError(f'invalid length for {key}')
        for v in values:
            if key == 'friction_enabled':
                if type(v) is not bool:
                    raise ValueError('invalid friction_enabled')
            elif number(v, key) < 0 and key != 'torque_biases':
                raise ValueError(f'invalid {key}')
    # The controller compares this snapshot before committing any arrays, so a
    # concurrent update on another joint cannot be reverted by our read/modify/write.
    desired = {key: current[key].copy() for key in fields}
    desired[guard] = [float(v) for key in fields for v in current[key]]
    for name, values in changes.items():
        for key, value in zip(fields, values):
            if value is not None:
                desired[key][JOINTS.index(name)] = value
    print(json.dumps({'before': {k: current[k] for k in fields}, 'request': desired}), flush=True)
    write(desired)
    observed = read(names)
    if observed != {'joints': JOINTS, **desired}:
        raise RuntimeError('controller readback mismatch; check actual state before proceeding')
    print(json.dumps({'verified': {key: observed[key] for key in fields}}))


def apply_ros(kind, changes):
    import rclpy
    from controller_manager_msgs.srv import ListControllers
    from rcl_interfaces.msg import ParameterType
    from rcl_interfaces.srv import GetParameters, SetParametersAtomically
    from rclpy.parameter import Parameter, parameter_value_to_python

    rclpy.init(args=[])
    node = rclpy.create_node('apply_identification')

    def require_unique(discover=False):
        # Parameter endpoints may match before both participant names reach
        # the graph. Wait only before the first read, never during a mutation.
        deadline = time.monotonic() + (4. if discover else 0.)
        while True:
            graph = node.get_node_names_and_namespaces()
            found = [[ns for name, ns in graph if name == target]
                     for target in (CONTROLLER, 'controller_manager')]
            if found == [['/'], ['/']]:
                return
            if (not rclpy.ok() or time.monotonic() >= deadline
                    or any(item and item != ['/'] for item in found)):
                raise RuntimeError(f'non-unique or missing controller/manager: {found}')
            time.sleep(.02)

    def call(client, request):
        require_unique()
        if not client.service_is_ready():
            raise RuntimeError(f'{client.srv_name} unavailable')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=3.)
        if not rclpy.ok() or not future.done() or future.cancelled():
            raise RuntimeError(f'{client.srv_name} outcome unknown; not retrying')
        return future.result()

    def read(names):
        controllers = call(manager, ListControllers.Request()).controller
        matches = [c for c in controllers if c.name == CONTROLLER]
        if (len(matches) != 1 or matches[0].type != CONTROLLER_TYPE
                or matches[0].state not in ('inactive', 'active')):
            raise RuntimeError('expected one configured GravityCompensationController')
        response = call(get, GetParameters.Request(names=names))
        if len(response.values) != len(names):
            raise ValueError('incomplete parameter snapshot')
        result = {}
        for name, value in zip(names, response.values):
            required = {'joints': ParameterType.PARAMETER_STRING_ARRAY,
                        'friction_enabled': ParameterType.PARAMETER_BOOL_ARRAY}
            if value.type != required.get(name, ParameterType.PARAMETER_DOUBLE_ARRAY):
                raise ValueError(f'{name} missing or wrong parameter type')
            result[name] = list(parameter_value_to_python(value))
        return result

    def write(desired):
        request = SetParametersAtomically.Request(parameters=[
            Parameter(key, value=value).to_parameter_msg() for key, value in desired.items()])
        reply = call(set_atomic, request).result
        if not reply.successful:
            raise RuntimeError('controller rejected update: ' + reply.reason)

    try:
        manager = node.create_client(ListControllers, '/controller_manager/list_controllers')
        get = node.create_client(GetParameters, f'/{CONTROLLER}/get_parameters')
        set_atomic = node.create_client(
            SetParametersAtomically, f'/{CONTROLLER}/set_parameters_atomically')
        for client in (manager, get, set_atomic):
            if not client.wait_for_service(timeout_sec=4.):
                raise RuntimeError(f'{client.srv_name} discovery timeout')
        require_unique(discover=True)
        update(kind, changes, read, write)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument('--report', type=Path)
    action.add_argument('--disable-friction', action='store_true')
    action.add_argument('--reset-gravity', action='store_true', help='restore scale 1 and bias 0')
    parser.add_argument('--joints', nargs='+', required=True, choices=JOINTS)
    parser.add_argument('--apply', action='store_true', help='default is offline preview')
    parser.add_argument('--confirm', choices=['ARMED'], help='confirm physical safety for --apply')
    args = parser.parse_args(argv)
    if len(args.joints) != len(set(args.joints)):
        parser.error('duplicate joint names')
    if args.apply and args.confirm != 'ARMED':
        parser.error('--apply requires --confirm ARMED')
    if args.report:
        report = json.loads(args.report.read_text(encoding='utf-8'))
        kind, changes = parameters(report, args.joints, args.apply)
    elif args.disable_friction:
        kind, changes = 'friction', {name: (None, None, False) for name in args.joints}
    else:
        kind, changes = 'gravity', {name: (1., 0.) for name in args.joints}
    print(json.dumps({'preview': not args.apply, 'kind': kind, 'changes': {
        joint: {k: v for k, v in zip(FIELDS[kind], values) if v is not None}
        for joint, values in changes.items()}}))
    if args.apply:
        apply_ros(kind, changes)


if __name__ == '__main__':
    try:
        main()
    except (ValueError, OSError, RuntimeError, OverflowError) as error:
        sys.exit(str(error))
