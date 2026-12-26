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
    rows = [{'name': name, 'error': 'insufficient samples'} for name in app.JOINTS]
    rows[1] = {'name': 'joint2', 'rmse_nm': .1}
    if kind == 'gravity':
        rows[1].update(scale=1.25, bias_nm=-.1)
    else:
        rows[1].update(count=6, span=.05, coulomb_nm=.1, viscous_nm_s_rad=.2)
    return {'schema': 'rebotarm.identification.v1', 'kind': kind, 'source': 'live', 'joints': rows}


def test_cli_defaults_to_offline_preview_and_requires_confirmation(tmp_path, monkeypatch, capsys):
    calls = []
    monkeypatch.setattr(app, 'apply_ros', lambda *args: calls.append(args))
    path = tmp_path / 'id.json'
    path.write_text(json.dumps(report()))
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
    app.main(['--reset-gravity', '--joints', 'joint3'] + armed)
    assert calls == [('gravity', {'joint2': (1.25, -.1)}),
                     ('friction', {'joint1': (None, None, False)}),
                     ('gravity', {'joint3': (1., 0.)})]


def test_rejects_mismatched_source_and_invalid_rows():
    data = report()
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
    ('gravity', 'scale', 0), ('gravity', 'scale', True), ('gravity', 'bias_nm', None),
    ('gravity', 'rmse_nm', -1), ('friction', 'rmse_nm', float('nan')),
    ('friction', 'coulomb_nm', -.1), ('friction', 'viscous_nm_s_rad', float('inf')),
    ('friction', 'span', .04), ('friction', 'count', 5),
])
def test_rejects_invalid_coefficients(kind, key, value):
    data = report(kind)
    data['joints'][1][key] = value
    with pytest.raises(ValueError):
        app.parameters(data, ['joint2'], True)


def test_preserves_unselected_and_verifies_both_groups():
    state = {
        'joints': app.JOINTS.copy(),
        'gravity_scales': [1.1] * 6, 'torque_biases': [.2] * 6,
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
        app.update(*app.parameters(report(kind), ['joint2'], True), read, write)
    assert len(calls) == 2
    assert calls[0]['expected_gravity_params'] == [1.1] * 6 + [.2] * 6
    assert calls[1]['expected_friction_params'] == [.05] * 6 + [.7] * 6 + [1.] + [0.] * 5
    assert state['gravity_scales'] == [1.1, 1.25] + [1.1] * 4
    assert state['torque_biases'] == [.2, -.1] + [.2] * 4
    assert state['friction_enabled'] == [True, True] + [False] * 4
    app.update('friction', {'joint2': (None, None, False)}, read, write)
    assert state['friction_enabled'] == [True] + [False] * 5
    assert state['friction_coulomb_nm'] == [.05, .1] + [.05] * 4
    assert state['friction_viscous_nm_s_rad'] == [.7, .2] + [.7] * 4


def test_wrong_controller_or_unknown_outcome_never_replays():
    state = {'joints': app.JOINTS, 'expected_gravity_params': [],
             'gravity_scales': [1.] * 6, 'torque_biases': [0.] * 6}
    writes = []
    for key, value in [('joints', app.JOINTS[::-1]), ('expected_gravity_params', None),
                       ('torque_biases', [0.]), ('gravity_scales', [float('nan')] * 6)]:
        with pytest.raises(ValueError):
            app.update('gravity', {'joint1': (1., 0.)}, lambda _: {**state, key: value}, writes.append)
    assert not writes
    with pytest.raises(RuntimeError, match='readback mismatch'):
        app.update('gravity', {'joint1': (1.1, 0.)}, lambda _: state, writes.append)
    assert len(writes) == 1

    def timeout(request):
        writes.append(request)
        raise RuntimeError('unknown')

    with pytest.raises(RuntimeError, match='unknown'):
        app.update('gravity', {'joint1': (1.1, 0.)}, lambda _: state, timeout)
    assert len(writes) == 2
