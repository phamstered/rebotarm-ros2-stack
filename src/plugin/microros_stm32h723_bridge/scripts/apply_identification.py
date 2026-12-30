#!/usr/bin/env python3
"""Preview a Desk identification report, or apply selected axes to a configured controller."""

import argparse
import json
import math
from pathlib import Path
import re
import sys
import time


JOINTS = [f'joint{i}' for i in range(1, 7)]
CONTROLLER = 'gravity_compensation_controller'
CONTROLLER_TYPE = 'microros_stm32h723_bridge/GravityCompensationController'
FIELDS = {
    'gravity': ('gravity_beta', 'gravity_enabled'),
    'friction': ('friction_coulomb_nm', 'friction_viscous_nm_s_rad', 'friction_enabled'),
}


def number(value, name):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError(f'{name} must be finite')
    return float(value)


BASIS = 'b601-z-xy-j2-j6-v1/'


def positive_id(value):
    return isinstance(value, str) and re.fullmatch('[1-9][0-9]{0,19}', value) and int(value) < 2**64


def vector(data, length, name):
    if not isinstance(data, list) or len(data) != length:
        raise ValueError(f'invalid {name}')
    return [number(x, name) for x in data]


def verified_run(report, count):
    """Check the stored run before any controller access. A JSON file is not a signature."""
    plan = report.get('preview')
    if (report.get('schema') != 'rebotarm.identification.v2' or report.get('outcome') != 'succeeded'
            or report.get('trace_complete') is not True or report.get('stop_verified') is not True
            or report.get('applicable') is not True or report.get('diagnostic', False) is not False
            or not isinstance(report.get('trace_id'), str)
            or not re.fullmatch('[0-9a-f]{32}', report['trace_id'])
            or not isinstance(report.get('command_id'), str)
            or not re.fullmatch('[a-zA-Z0-9-]{1,80}', report['command_id'])
            or type(report.get('raw_frames')) is not int or report['raw_frames'] < count * 5
            or type(report.get('selected_frames')) is not int or type(report.get('rejected_frames')) is not int
            or not 0 <= report['selected_frames'] <= report['raw_frames']
            or report['selected_frames'] + report['rejected_frames'] != report['raw_frames']
            or number(report.get('min_live_mm'), 'min_live_mm') < 60
            or not isinstance(plan, dict) or plan.get('kind') != report['kind']
            or plan.get('pose_count') != count or not isinstance(plan.get('settings'), dict)
            or not isinstance(plan.get('preview_id'), str)
            or not re.fullmatch('[0-9a-f]{32}', plan['preview_id'])
            or plan.get('model_id') != report.get('model_id') or not isinstance(plan.get('model_id'), str)
            or not re.fullmatch(BASIS + '[0-9a-f]{64}', plan['model_id'])
            or number(plan.get('clearance_mm'), 'clearance_mm') < 80):
        raise ValueError('expected a complete and successful v2 task with stop confirmation')
    settings, session = plan['settings'], plan.get('session')
    if (plan.get('drive') not in ('MIT', 'POS_VEL') or settings.get('drive') != plan['drive']
            or not isinstance(session, dict) or not positive_id(session.get('boot_id'))
            or not positive_id(session.get('source_id'))
            or any(type(session.get(k)) is not int or not 0 < session[k] < 2**32
                   for k in ('manager_pid', 'control_epoch'))
            or type(session.get('lease_id')) is not int or not 0 <= session['lease_id'] < 2**32
            or bool(session['lease_id']) != (plan['drive'] == 'POS_VEL')):
        raise ValueError('missing controller session or mismatched drive')
    source = plan.get('gravity_source')
    if report['kind'] == 'friction' and source == 'regressor':
        beta = vector(plan.get('gravity_beta'), 10, 'gravity_beta')
        if not any(beta):
            raise ValueError('missing active gravity parameters')
    elif (source != ('none' if plan['drive'] == 'POS_VEL' else 'urdf')
            or 'gravity_beta' in plan):
        raise ValueError('unexpected gravity source for task and drive')
    segments = plan.get('segments')
    if not isinstance(segments, list) or len(segments) != count:
        raise ValueError('invalid preview length')
    targets = set()
    for i, leg in enumerate(segments, 1):
        if (not isinstance(leg, dict) or leg.get('index') != i
                or number(leg.get('clearance_mm'), 'clearance_mm') < 80):
            raise ValueError('invalid segment')
        targets.add(tuple(vector(leg.get('target'), 6, 'target')))
    if len(targets) != count:
        raise ValueError('repeated target')
    return settings, segments


def check_stability(evidence):
    """Check internal consistency only. No torque-noise cutoffs or refitting."""
    if not isinstance(evidence, dict):
        raise ValueError('missing gravity window stability')
    names = ('position_span_rad', 'velocity_peak_rad_s', 'velocity_rms_rad_s',
             'effort_std_nm', 'effort_span_nm', 'effort_slope_nm_s', 'effort_half_delta_nm')
    for span, peak, rms, std, amplitude, _, delta in zip(*(vector(evidence.get(k), 6, k) for k in names)):
        if (min(span, peak, rms, std, amplitude) < 0 or peak > .020 or rms > peak + 1e-9
                or std > amplitude / 2 + 1e-9 or abs(delta) > amplitude + 1e-9):
            raise ValueError('inconsistent gravity window stability')


def gravity_proof(report):
    count = report['pose_count']
    settings, segments = verified_run(report, count)
    mask, windows = report.get('joint_mask'), report.get('windows')
    relax = settings.get('relax_j13', False)
    measured = settings.get('sampling_policy') == 'measured_j123'
    plateau = settings.get('sampling_policy') == 'pos_vel_plateau'
    if 'sampling_policy' in settings and not (measured or plateau):
        raise ValueError('unknown gravity sampling policy')
    plan = report['preview']
    pos_vel = settings['drive'] == 'POS_VEL'
    if plateau and (not pos_vel or relax or settings.get('settle_s') != .30
                    or settings.get('window_s') != .20 or 'motor_speed_limit' not in plan):
        raise ValueError('invalid POS_VEL plateau settings')
    # Older POS_VEL reports did not record the session cap; they were limited to .15.
    cap = min(1., number(plan.get('motor_speed_limit', .15), 'speed cap')) if pos_vel else 2.
    if (not pos_vel and 'motor_speed_limit' in plan) or ('speed' in settings and
            not .001 <= number(settings['speed'], 'speed') <= cap):
        raise ValueError('invalid gravity transition speed')
    limits = [.055, .040, .065, .030, .030, .030] if measured else [.055, .03, .055, .03, .03, .03]
    allowed_mask = 7 if measured else (5 if relax else 0)
    if measured:
        if (relax
                or report['preview'].get('tolerance_by_joint_rad') != limits):
            raise ValueError('invalid measured sampling policy or limits')
    elif 'tolerance_by_joint_rad' in report['preview']:
        raise ValueError('unexpected sampling tolerance')
    if (report.get('basis') != BASIS[:-1] or settings.get('pose_count') != count
            or settings.get('profile') not in ('standard', 'wide') or type(relax) is not bool
            or ((relax or measured) and (settings['drive'] != 'MIT' or settings['profile'] != 'standard'))
            or type(mask) is not int or mask <= 0 or mask & ~62 or mask != settings.get('joint_mask')
            or not isinstance(windows, list) or len(windows) != count or report.get('rank') != 10
            or not 1 <= number(report.get('condition'), 'condition') <= 100
            or not 1 <= number(report.get('worst_fold_condition'), 'worst_fold_condition') <= 100
            or not 0 <= number(report.get('peak_held_out'), 'peak_held_out') <= 1):
        raise ValueError('diagnostic gravity report, design or validation failed')
    end = total = 0
    review = []
    for i, (window, leg) in enumerate(zip(windows, segments), 1):
        if (not isinstance(window, dict) or window.get('pose') != i
                or type(window.get('count')) is not int or window['count'] < 5
                or not positive_id(window.get('first_ns')) or not positive_id(window.get('last_ns'))
                or not end < int(window['first_ns']) < int(window['last_ns'])
                or type(window.get('review_mask')) is not int
                or window['review_mask'] & ~allowed_mask
                or (plateau and (window['count'] < 10
                                 or int(window['last_ns']) - int(window['first_ns']) < 200000000))
                or ((measured or plateau) and
                    number(window.get('min_sample_clearance_mm'), 'sample clearance') < 80)
                or (not (measured or plateau) and 'min_sample_clearance_mm' in window)):
            raise ValueError('incomplete or out-of-order gravity window')
        if 'start_check' in plan or 'stability' in window:
            check_stability(window.get('stability'))
        end = int(window['last_ns'])
        total += window['count']
        if window['review_mask']:
            review.append(i)
        position = vector(window.get('position'), 6, 'position')
        for j, (actual, target) in enumerate(zip(position, leg['target'])):
            allowed = limits[j] if window['review_mask'] & (1 << j) else .030
            if abs(actual - target) > (.005 if plateau else allowed) + 1e-9:
                raise ValueError('position outside sampling tolerance')
        vector(window.get('measured_effort_nm'), 6, 'measured_effort_nm')
        vector(window.get('nominal_effort_nm'), 6, 'nominal_effort_nm')
    if total != report['selected_frames'] or report.get('review_poses') != review:
        raise ValueError('inconsistent sample or review counts')
    for field, aggregate in [('baseline', 'baseline_error'), ('held_out', 'validation_error'),
                             ('rmse_per_joint', 'training_error')]:
        values = vector(report.get(field), 6, field)
        selected = [v for j, v in enumerate(values) if mask & (1 << j)]
        rmse = math.sqrt(sum(v*v for v in selected) / len(selected))
        if min(values) < 0 or not math.isclose(number(report.get(aggregate), aggregate), rmse,
                                               rel_tol=1e-6, abs_tol=1e-9):
            raise ValueError('inconsistent validation metrics')
    if (report['validation_error'] + 1e-7 >= report['baseline_error']
            or max(report['held_out']) > report['peak_held_out'] + 1e-9
            or any(a > b + 1e-7 for a, b in zip(report['held_out'], report['baseline']))):
        raise ValueError('per-axis or overall validation failed')


def friction_proof(report, selected):
    settings, segments = verified_run(report, 1)
    if 'sampling_policy' in settings or 'tolerance_by_joint_rad' in report['preview']:
        raise ValueError('gravity sampling policy on friction task')
    axis, profile = report.get('axis'), report.get('profile')
    targets = [.08, .16]
    if profile == 'triple':
        lo, hi = vector(segments[0].get('limits'), 2, 'limits')
        if math.isclose(hi-lo, .24, abs_tol=1e-6):
            targets = [.08, .14, .20]
        elif math.isclose(hi-lo, .16, abs_tol=1e-6):
            targets = [.06, .09, .16]
        elif math.isclose(hi-lo, .12, abs_tol=1e-6):
            targets = [.06, .11, .16]
        else:
            raise ValueError('invalid three-speed travel')
    bands = report.get('bands')
    if (settings['drive'] != 'MIT' or type(axis) is not int or not 1 <= axis <= 6
            or selected != [JOINTS[axis-1]] or settings.get('axis') != axis
            or profile not in ('standard', 'wide', 'triple') or settings.get('profile') != profile
            or segments[0].get('speeds') != targets or not isinstance(bands, list)
            or len(bands) != len(targets)):
        raise ValueError('friction axis or profile mismatch')
    speeds = []
    count = 0
    for target, band in zip(targets, bands):
        if (not isinstance(band, dict) or band.get('target') != target
                or any(type(band.get(k)) is not int or band[k] < 0
                       for k in ('count', 'matched', 'forward', 'reverse', 'edge', 'unstable', 'candidates'))
                or band['candidates'] != band['edge'] + band['unstable'] + band['forward'] + band['reverse']
                or not band['count'] <= band['matched'] <= min(band['forward'], band['reverse'])):
            raise ValueError('invalid friction pairs')
        number(band.get('torque'), 'torque')
        if band['count'] >= 3:
            speeds.append(number(band.get('speed'), 'speed'))
            count += band['count']
    row = report['joints'][axis-1]
    if (len(speeds) < 2 or min(speeds) <= 0 or count != row.get('count')
            or 2 * count != report['selected_frames']
            or not math.isclose(max(speeds)-min(speeds), number(row.get('span'), 'span'), abs_tol=1e-9)):
        raise ValueError('insufficient matching speeds or inconsistent pair count')


def gravity_parameters(report, selected, apply):
    if selected != JOINTS:
        raise ValueError('gravity is one coupled model. Select joint1 through joint6 in order')
    if report.get('schema') != 'rebotarm.identification.v2':
        raise ValueError('expected a v2 gravity regressor report. Legacy reports are read-only')
    if report.get('source') not in ('live', 'import', 'example') or (
            apply and report['source'] != 'live'):
        raise ValueError('only live reports may be applied')
    model = report.get('model_id')
    if (not isinstance(model, str) or not model.startswith(BASIS) or
            len(model) != len(BASIS) + 64 or
            any(c not in '0123456789abcdef' for c in model[len(BASIS):])):
        raise ValueError('invalid gravity basis or URDF fingerprint')
    beta = report.get('beta')
    if not isinstance(beta, list) or len(beta) != 10:
        raise ValueError('expected 10 gravity parameters')
    beta = [number(x, 'beta') for x in beta]
    if not any(beta) or type(report.get('pose_count')) is not int or report['pose_count'] not in (12, 24):
        raise ValueError('invalid gravity data')
    if apply:
        gravity_proof(report)
    return 'gravity', {'gravity_model_id': model, 'gravity_beta': beta, 'gravity_enabled': True}


def parameters(report, selected, apply):
    """Extract a sparse update. Never take prior/default values from unselected rows."""
    if isinstance(report, dict) and report.get('kind') == 'gravity':
        return gravity_parameters(report, selected, apply)
    if not isinstance(report, dict) or report.get('schema') not in (
            'rebotarm.identification.v1', 'rebotarm.identification.v2'):
        raise ValueError('expected a supported identification report')
    kind, source, rows = report.get('kind'), report.get('source'), report.get('joints')
    if kind != 'friction' or source not in ('live', 'import', 'example'):
        raise ValueError('unknown report kind or source')
    if apply and source != 'live':
        raise ValueError('only live reports may be applied')
    if (not isinstance(rows, list) or len(rows) != len(JOINTS)
            or any(not isinstance(row, dict) or row.get('name') != name
                   for name, row in zip(JOINTS, rows))):
        raise ValueError('expected joint1 through joint6 in order')
    if apply:
        friction_proof(report, selected)
    changes = {}
    for name in selected:
        row = rows[JOINTS.index(name)]
        if row.get('error') is not None or number(row.get('rmse_nm'), 'rmse_nm') < 0:
            raise ValueError(f'{name}: invalid fit')
        coulomb = number(row.get('coulomb_nm'), 'coulomb_nm')
        viscous = number(row.get('viscous_nm_s_rad'), 'viscous_nm_s_rad')
        if apply and row['rmse_nm'] > max(1e-8, viscous * number(row.get('span'), 'span')):
            raise ValueError(f'{name}: weak viscous signal')
        if min(coulomb, viscous) < 0 or max(coulomb, viscous) == 0:
            raise ValueError(f'{name}: invalid friction coefficients')
        if (type(row.get('count')) is not int or row['count'] < 6
                or number(row.get('span'), 'span') < .05 - 1e-6):
            raise ValueError(f'{name}: insufficient paired samples or speed range')
        changes[name] = (coulomb, viscous, True)
    return kind, changes


def update(kind, changes, read, write, expected_model=None):
    fields = FIELDS[kind]
    guard = f'expected_{kind}_params'
    names = ['joints', *fields, guard]
    if kind == 'gravity' or expected_model:
        names.append('gravity_model_id')
    current = read(names)
    if expected_model and current.get('gravity_model_id') != expected_model:
        raise ValueError('friction report URDF fingerprint mismatch')
    if current.get('joints') != JOINTS:
        raise ValueError('controller joint order mismatch')
    if not isinstance(current.get(guard), list):
        raise ValueError(f'controller lacks {guard}')
    if kind == 'gravity':
        model = current.get('gravity_model_id')
        beta, enabled = current.get('gravity_beta'), current.get('gravity_enabled')
        if (not isinstance(model, str) or not model.startswith(BASIS) or
                not isinstance(beta, list) or len(beta) != 10 or type(enabled) is not bool or
                (changes['gravity_enabled'] and changes.get('gravity_model_id') != model)):
            raise ValueError('gravity model, joint order or URDF fingerprint mismatch')
        desired = {key: changes[key] for key in fields}
        desired[guard] = [float(enabled), *(number(v, 'old beta') for v in beta)]
        print(json.dumps({'before': {k: current[k] for k in fields}, 'request': desired}), flush=True)
        write(desired)
        if read(names) != {'joints': JOINTS, 'gravity_model_id': model, **desired}:
            raise RuntimeError('controller readback mismatch; verify state before retrying')
        print(json.dumps({'verified': {key: desired[key] for key in fields}}))
        return
    for key in fields:
        values = current.get(key)
        if not isinstance(values, list) or len(values) != len(JOINTS):
            raise ValueError(f'invalid length for {key}')
        for v in values:
            if key == 'friction_enabled':
                if type(v) is not bool:
                    raise ValueError('invalid friction_enabled')
            elif number(v, key) < 0:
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
    extra = {'gravity_model_id': expected_model} if expected_model else {}
    if observed != {'joints': JOINTS, **extra, **desired}:
        raise RuntimeError('controller readback mismatch; check actual state before proceeding')
    print(json.dumps({'verified': {key: observed[key] for key in fields}}))


def apply_ros(kind, changes, expected_model=None):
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
                        'gravity_model_id': ParameterType.PARAMETER_STRING,
                        'gravity_enabled': ParameterType.PARAMETER_BOOL,
                        'friction_enabled': ParameterType.PARAMETER_BOOL_ARRAY}
            if value.type != required.get(name, ParameterType.PARAMETER_DOUBLE_ARRAY):
                raise ValueError(f'{name} missing or wrong parameter type')
            result[name] = parameter_value_to_python(value)
            if name not in ('gravity_model_id', 'gravity_enabled'):
                result[name] = list(result[name])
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
        update(kind, changes, read, write, expected_model)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument('--report', type=Path)
    action.add_argument('--disable-friction', action='store_true')
    action.add_argument('--reset-gravity', action='store_true', help='restore the unmodified URDF gravity model')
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
        if args.joints != JOINTS:
            parser.error('gravity reset requires joint1 through joint6 in order')
        kind, changes = 'gravity', {'gravity_enabled': False, 'gravity_beta': [0.] * 10}
    print(json.dumps({'preview': not args.apply, 'kind': kind, 'changes': changes if kind == 'gravity' else {
        joint: {k: v for k, v in zip(FIELDS[kind], values) if v is not None}
        for joint, values in changes.items()}}))
    if args.apply:
        if args.report and kind == 'friction':
            apply_ros(kind, changes, report['model_id'])
        else:
            apply_ros(kind, changes)


if __name__ == '__main__':
    try:
        main()
    except (ValueError, OSError, RuntimeError, OverflowError) as error:
        sys.exit(str(error))
