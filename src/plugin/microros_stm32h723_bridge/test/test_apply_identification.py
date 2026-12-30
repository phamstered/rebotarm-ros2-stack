"""Offline report and atomic update tests. No ROS imports or robot required."""
import importlib.util
import json
from pathlib import Path

import pytest

spec = importlib.util.spec_from_file_location(
    'apply_identification', Path(__file__).parents[1] / 'scripts' / 'apply_identification.py')
app = importlib.util.module_from_spec(spec)
spec.loader.exec_module(app)


def report(kind='gravity'):
    count = 24 if kind == 'gravity' else 1
    settings = dict(drive='MIT', profile='standard')
    segments = [dict(index=i, clearance_mm=90, target=[.01*i] * 6) for i in range(1, count+1)]
    model = app.BASIS + '1' * 64
    plan = dict(settings=settings, segments=segments, pose_count=count, kind=kind, drive='MIT',
                model_id=model, preview_id='f' * 32, clearance_mm=90, gravity_source='urdf',
                session=dict(manager_pid=1, boot_id='42', source_id='234', control_epoch=1, lease_id=0))
    result = dict(schema='rebotarm.identification.v2', kind=kind, source='live',
                  model_id=model, applicable=True, trace_id='e' * 32, trace_complete=True,
                  stop_verified=True, command_id='run-12', preview=plan, min_live_mm=78,
                  raw_frames=5000, outcome='succeeded')
    selected = 240 if kind == 'gravity' else 12
    result.update(selected_frames=selected, rejected_frames=5000-selected)
    if kind == 'gravity':
        settings.update(pose_count=count, joint_mask=30, relax_j13=False)
        windows = [dict(pose=i, review_mask=0, count=10, first_ns=str(30*i), last_ns=str(30*i+12),
                        nominal_effort_nm=[0.]*6, measured_effort_nm=[.2]*6, position=[.01*i]*6)
                   for i in range(1, count+1)]
        return dict(**result, beta=[-.02]*10, basis=app.BASIS[:-1], rank=10,
                    condition=20., pose_count=count, validation_error=.1, worst_fold_condition=30.,
                    peak_held_out=.15, training_error=.08, rmse_per_joint=[.08]*6,
                    joint_mask=30, windows=windows, review_poses=[], baseline_error=.2,
                    held_out=[.1]*6, baseline=[.2]*6)
    settings['axis'] = 2
    segments[0]['speeds'] = [.08, .16]
    rows = [{'name': name, 'error': 'insufficient samples'} for name in app.JOINTS]
    rows[1] = dict(name='joint2', rmse_nm=.001, count=6, span=.05,
                   coulomb_nm=.1, viscous_nm_s_rad=.2)
    bands = [dict(target=v, speed=s, count=3, matched=4, candidates=16, edge=3, unstable=1, forward=6, reverse=6, torque=.1+.2*s)
             for v, s in ((.08, .09), (.16, .14))]
    return dict(**result, joints=rows, axis=2, profile='standard', bands=bands)


def test_stability_is_optional_for_legacy_and_descriptive_only():
    data = report()
    app.gravity_proof(data)
    data['preview']['start_check'] = {'ready': False}  # Preview may precede final confirmation.
    with pytest.raises(ValueError, match='missing gravity window stability'):
        app.gravity_proof(data)
    for row in data['windows']:
        row['stability'] = dict(position_span_rad=[.002]*6, velocity_peak_rad_s=[.02]*6,
                                velocity_rms_rad_s=[.009]*6, effort_std_nm=[.5]*6,
                                effort_span_nm=[1.]*6, effort_slope_nm_s=[-2.]*6,
                                effort_half_delta_nm=[-.7]*6)
    app.gravity_proof(data)
    for key, bad in (('effort_std_nm', [.51]*6), ('effort_slope_nm_s', [float('nan')]*6),
                     ('effort_half_delta_nm', [1.1]*6), ('effort_span_nm', [1.]*5),
                     ('velocity_peak_rad_s', [.020001]*6), ('velocity_rms_rad_s', [.021]*6)):
        evidence = data['windows'][1]['stability']
        saved = evidence[key]
        evidence[key] = bad
        with pytest.raises(ValueError):
            app.gravity_proof(data)
        evidence[key] = saved


def test_require_valid_feedforward_source_for_each_drive_and_task():
    data = report('friction')
    plan = data['preview']
    plan['gravity_source'] = 'regressor'
    with pytest.raises(ValueError):
        app.parameters(data, ['joint2'], True)
    plan['gravity_beta'] = [0.] * 10
    with pytest.raises(ValueError):
        app.parameters(data, ['joint2'], True)
    plan['gravity_beta'][4] = .5
    assert app.parameters(data, ['joint2'], True)[0] == 'friction'
    plan['gravity_source'] = 'urdf'
    with pytest.raises(ValueError):
        app.parameters(data, ['joint2'], True)
    gravity = report('gravity')
    gravity['preview']['gravity_source'] = 'regressor'
    with pytest.raises(ValueError):
        app.parameters(gravity, app.JOINTS, True)


def test_cli_defaults_to_offline_preview_and_requires_confirmation(tmp_path, monkeypatch, capsys):
    calls = []
    monkeypatch.setattr(app, 'apply_ros', lambda *args: calls.append(args))
    path = tmp_path / 'id.json'
    path.write_text(json.dumps(report('friction')))
    args = ['--report', str(path), '--joints', 'joint2']
    app.main(args)
    assert json.loads(capsys.readouterr().out)['preview'] is True
    for invalid in [args + ['--apply'], args + ['joint2'], args[:-2], args + ['--appl']]:
        with pytest.raises(SystemExit):
            app.main(invalid)
    assert not calls
    armed = ['--apply', '--confirm', 'ARMED']
    app.main(args + armed)
    app.main(['--disable-friction', '--joints', 'joint1'] + armed)
    app.main(['--reset-gravity', '--joints', *app.JOINTS] + armed)
    assert calls == [('friction', {'joint2': (.1, .2, True)}, report('friction')['model_id']),
                     ('friction', {'joint1': (None, None, False)}),
                     ('gravity', {'gravity_enabled': False, 'gravity_beta': [0.] * 10})]


def test_rejects_mismatched_source_and_invalid_rows():
    data = report('friction')
    with pytest.raises(ValueError, match='joint1'):
        app.parameters(data, ['joint1'], False)
    for source in ('import', 'example'):
        data['source'] = source
        app.parameters(data, ['joint2'], False)
        with pytest.raises(ValueError, match='live'):
            app.parameters(data, ['joint2'], True)
    data['joints'].reverse()
    with pytest.raises(ValueError, match='in order'):
        app.parameters(data, ['joint2'], False)
    with pytest.raises(ValueError, match='expected'):
        app.parameters({}, ['joint2'], False)


@pytest.mark.parametrize('kind,key,value', [
    ('friction', 'rmse_nm', float('nan')),
    ('friction', 'coulomb_nm', -.1), ('friction', 'viscous_nm_s_rad', float('inf')),
    ('friction', 'span', .04), ('friction', 'count', 5),
])
def test_rejects_invalid_coefficients(kind, key, value):
    data = report(kind)
    data['joints'][1][key] = value
    with pytest.raises(ValueError):
        app.parameters(data, ['joint2'], True)


@pytest.mark.parametrize('key,bad', [
    ('schema', 'rebotarm.identification.v1'), ('source', 'example'), ('beta', [True] * 10),
    ('beta', [0.] * 10), ('beta', [float('nan')] * 10), ('rank', 9), ('condition', 101),
    ('pose_count', 18), ('model_id', 'unknown'), ('applicable', False),
    ('validation_error', .3), ('held_out', [.3] * 6), ('baseline_error', float('inf')),
])
def test_gravity_requires_validated_coupled_model(key, bad):
    with pytest.raises(ValueError):
        app.parameters({**report(), key: bad}, app.JOINTS, True)
    with pytest.raises(ValueError):
        app.parameters(report(), ['joint2'], True)


def test_preserves_unselected_and_verifies_both_groups():
    state = {
        'joints': app.JOINTS.copy(),
        'gravity_beta': [.2] * 10, 'gravity_enabled': False,
        'gravity_model_id': report()['model_id'],
        'friction_coulomb_nm': [.05] * 6, 'friction_viscous_nm_s_rad': [.7] * 6,
        'friction_enabled': [True] + [False] * 5,
        'expected_gravity_params': [], 'expected_friction_params': [],
    }
    calls = []

    def read(names):
        return {k: state[k] for k in names}

    def write(values):
        calls.append(values)
        state.update(values)

    for kind in app.FIELDS:
        app.update(*app.parameters(report(kind), app.JOINTS if kind == 'gravity' else ['joint2'], True), read, write)
    assert len(calls) == 2
    assert calls[0]['expected_gravity_params'] == [0.] + [.2] * 10
    assert calls[1]['expected_friction_params'] == [.05] * 6 + [.7] * 6 + [1.] + [0.] * 5
    assert state['gravity_beta'] == [-.02] * 10
    assert state['gravity_enabled']
    assert state['friction_enabled'] == [True, True] + [False] * 4
    app.update('friction', {'joint2': (None, None, False)}, read, write)
    assert state['friction_enabled'] == [True] + [False] * 5
    assert state['friction_coulomb_nm'] == [.05, .1] + [.05] * 4
    assert state['friction_viscous_nm_s_rad'] == [.7, .2] + [.7] * 4


def test_wrong_controller_or_unknown_outcome_never_replays():
    state = {'joints': app.JOINTS, 'expected_gravity_params': [],
             'gravity_beta': [.2] * 10, 'gravity_enabled': False,
             'gravity_model_id': report()['model_id']}
    changes = app.parameters(report(), app.JOINTS, True)[1]
    writes = []
    for key, value in [('joints', app.JOINTS[::-1]), ('expected_gravity_params', None),
                       ('gravity_beta', [0.]), ('gravity_beta', [float('nan')] * 10),
                       ('gravity_model_id', app.BASIS + '2' * 64)]:
        with pytest.raises(ValueError):
            app.update('gravity', changes, lambda _: {**state, key: value}, writes.append)
    assert not writes
    with pytest.raises(RuntimeError, match='readback mismatch'):
        app.update('gravity', changes, lambda _: state, writes.append)
    assert len(writes) == 1

    def timeout(request):
        writes.append(request)
        raise RuntimeError('unknown')

    with pytest.raises(RuntimeError, match='unknown'):
        app.update('gravity', changes, lambda _: state, timeout)
    assert len(writes) == 2


@pytest.mark.parametrize('kind', ('gravity', 'friction'))
@pytest.mark.parametrize('key,value', [
    ('trace_complete', False), ('trace_id', ''), ('stop_verified', False), ('raw_frames', 4),
    ('outcome', 'canceled'), ('diagnostic', True), ('preview', {}), ('min_live_mm', 59.9999),
    ('command_id', 'bad uuid'), ('applicable', False), ('model_id', app.BASIS + '2' * 64),
])
def test_rejects_incomplete_conflicting_or_diagnostic_task(kind, key, value):
    with pytest.raises(ValueError):
        app.parameters({**report(kind), key: value}, app.JOINTS if kind == 'gravity' else ['joint2'], True)


def test_gravity_checks_all_folds_and_pose_records():
    for mutate in (
        lambda r: r.update(worst_fold_condition=101),
        lambda r: r.update(peak_held_out=1.001),
        lambda r: r.update(review_poses=[5]),
        lambda r: r['windows'][2].update(first_ns='1'),
        lambda r: r['windows'][3].update(count=4),
        lambda r: r['windows'][5].update(position=[.001]*6),
        lambda r: r['windows'][5].update(review_mask=2),
        lambda r: r['preview']['settings'].update(joint_mask=62),
        lambda r: r['preview']['segments'][2].update(target=[.02]*6),
        lambda r: r['preview']['session'].update(lease_id=3),
    ):
        data = report()
        mutate(data)
        with pytest.raises(ValueError):
            app.parameters(data, app.JOINTS, True)
    data = report()
    data['preview']['settings']['relax_j13'] = True
    data.update(review_poses=[1])
    data['windows'][0].update(review_mask=5, position=[.051, .01, .06, .01, .01, .01])
    assert app.parameters(data, app.JOINTS, True)[1]['gravity_enabled']


def test_measured_j123_requires_exact_limits_review_bits_and_checked_clearance():
    def measured():
        data = report()
        data['preview']['settings'].update(sampling_policy='measured_j123')
        data['preview']['tolerance_by_joint_rad'] = [.055, .04, .065, .03, .03, .03]
        for window in data['windows']:
            window.update(min_sample_clearance_mm=80)
        data.update(review_poses=[1])
        data['windows'][0].update(review_mask=7, position=[.051, -.022074, .06555, .01, .01, .01])
        return data

    assert app.parameters(measured(), app.JOINTS, True)[1]['gravity_enabled']
    for mutate in (
        lambda r: r['windows'][0].update(review_mask=5),
        lambda r: r['windows'][0].update(review_mask=15),
        lambda r: r['windows'][0].update(position=[.01, .050001, .01, .01, .01, .01]),
        lambda r: r['windows'][0].update(position=[.01, .01, .075001, .01, .01, .01]),
        lambda r: r['windows'][0].update(min_sample_clearance_mm=79.99),
        lambda r: r['windows'][0].pop('min_sample_clearance_mm'),
        lambda r: r['preview'].pop('tolerance_by_joint_rad'),
        lambda r: r['preview'].update(tolerance_by_joint_rad=[.1]*6),
        lambda r: r['preview']['settings'].update(profile='wide'),
        lambda r: r['preview']['settings'].update(sampling_policy=None),
        lambda r: r['preview']['settings'].update(relax_j13=True),
        lambda r: r['preview']['settings'].pop('sampling_policy'),
    ):
        data = measured()
        mutate(data)
        with pytest.raises(ValueError):
            app.parameters(data, app.JOINTS, True)
    data = report('friction')
    data['preview']['settings'].update(sampling_policy='measured_j123')
    with pytest.raises(ValueError):
        app.parameters(data, ['joint2'], True)


def test_friction_v1_is_preview_only_and_v2_checks_the_measurement_and_robot():
    data = report('friction')
    legacy = {**data, 'schema': 'rebotarm.identification.v1'}
    assert app.parameters(legacy, ['joint2'], False)[0] == 'friction'
    with pytest.raises(ValueError):
        app.parameters(legacy, ['joint2'], True)
    kind, changes = app.parameters(data, ['joint2'], True)
    writes = []
    with pytest.raises(ValueError, match='fingerprint'):
        app.update(kind, changes, lambda _: {'gravity_model_id': 'old'}, writes.append, data['model_id'])
    assert not writes
    for mutate in (
        lambda r: r['joints'][1].update(rmse_nm=.1),
        lambda r: r['bands'][1].update(edge=0),
        lambda r: r.update(rejected_frames=2),
        lambda r: r.update(axis=4),
        lambda r: r.update(profile='wide'),
        lambda r: r['bands'][0].update(count=2),
        lambda r: r['bands'][1].update(matched=2),
        lambda r: r['preview']['settings'].update(axis=4),
        lambda r: r['preview']['segments'][0].update(speeds=[.01, .02]),
    ):
        data = report('friction')
        mutate(data)
        with pytest.raises(ValueError):
            app.parameters(data, ['joint2'], True)


@pytest.mark.parametrize('width,speeds', [
    (.24, [.08, .14, .20]), (.12, [.06, .11, .16]), (.16, [.06, .09, .16]),
])
def test_three_speeds_depend_on_the_confirmed_travel(width, speeds):
    data = report('friction')
    data['profile'] = data['preview']['settings']['profile'] = 'triple'
    data['preview']['segments'][0].update(limits=[-.8, -.8+width], speeds=speeds)
    data['bands'] = [dict(target=v, speed=v, count=3, matched=3, candidates=14, edge=2, unstable=1, forward=5, reverse=6, torque=.1+.2*v)
                     for v in speeds]
    data['joints'][1].update(span=speeds[-1]-speeds[0], count=9)
    data.update(selected_frames=18, rejected_frames=4982)
    assert app.parameters(data, ['joint2'], True)[0] == 'friction'
    data['preview']['segments'][0].update(speeds=[.08, .11, .16])
    with pytest.raises(ValueError):
        app.parameters(data, ['joint2'], True)


def test_pos_vel_plateau_requires_session_cap_short_quiet_window_and_clearance():
    def plateau():
        data = report()
        plan = data['preview']
        plan.update(drive='POS_VEL', gravity_source='none', motor_speed_limit=.5)
        plan['session'].update(lease_id=1)
        plan['settings'].update(drive='POS_VEL', sampling_policy='pos_vel_plateau',
                                speed=.5, settle_s=.30, window_s=.20)
        for i, w in enumerate(data['windows'], 1):
            start = 1000000000 * i
            w.update(first_ns=str(start), last_ns=str(start+200000000), min_sample_clearance_mm=80)
        return data

    assert app.parameters(plateau(), app.JOINTS, True)[1]['gravity_enabled']
    for mutate in (
        lambda r: r['windows'][0].update(review_mask=1),
        lambda r: r['windows'][0].update(position=[.015001]*6),
        lambda r: r['windows'][0].update(last_ns='1199999999'),
        lambda r: r['windows'][0].update(count=9),
        lambda r: r['windows'][0].update(min_sample_clearance_mm=79.99),
        lambda r: r['windows'][0].pop('min_sample_clearance_mm'),
        lambda r: r['preview'].pop('motor_speed_limit'),
        lambda r: r['preview'].update(motor_speed_limit=.49),
        lambda r: r['preview']['settings'].update(sampling_policy='other'),
        lambda r: r['preview']['settings'].update(relax_j13=True),
        lambda r: r['preview']['settings'].update(settle_s=.29),
        lambda r: r['preview']['settings'].update(window_s=.19),
    ):
        data = plateau()
        mutate(data)
        with pytest.raises(ValueError):
            app.parameters(data, app.JOINTS, True)
