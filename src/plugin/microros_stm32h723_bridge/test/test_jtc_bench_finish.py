"""Successful bench teardown must not implicitly inject a communication failure."""

import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

PATH = Path(__file__).parents[1] / "scripts" / "verify_jtc_joint1_joint7.py"
spec = importlib.util.spec_from_file_location("jtc_bench", PATH)
bench = importlib.util.module_from_spec(spec)
spec.loader.exec_module(bench)


def test_default_finish_keeps_controller():
    args = bench.parse_args(["--output", "/tmp/example"])
    assert not args.execute and not args.inject_command_loss
    runner = Mock()
    bench.finish_run(runner)
    runner.healthy_hold.assert_called_once_with("POS_VEL")
    runner.loss.assert_not_called()
    runner.terminate.assert_not_called()
    assert runner.event.call_args.kwargs["finish"] == "controlled_hold"


def test_explicit_injection_is_separate():
    args = bench.parse_args(
        [
            "--output",
            "/tmp/example",
            "--execute",
            "--confirmed-safe",
            "--inject-command-loss",
        ]
    )
    runner = Mock()
    bench.finish_run(runner, args.inject_command_loss)
    runner.loss.assert_called_once_with()
    runner.healthy_hold.assert_not_called()
    assert runner.event.call_args.kwargs["finish"] == "command_loss_injected"


@pytest.mark.parametrize(
    "flags",
    [["--execute"], ["--inject-command-loss"], ["--execute", "--inject-command-loss"]],
)
def test_execution_and_injection_require_confirmation(flags):
    with pytest.raises(SystemExit):
        bench.parse_args(["--output", "/tmp/example"] + flags)


def test_hold_failure_is_not_reported_as_passed():
    runner = Mock()
    runner.healthy_hold.side_effect = RuntimeError("lost admission")
    with pytest.raises(RuntimeError, match="lost admission"):
        bench.finish_run(runner)
    runner.event.assert_not_called()
    runner.loss.assert_not_called()


def make_runner(tmp_path, monkeypatch, fault=None):
    r = object.__new__(bench.Bench)
    r.out = tmp_path
    r.boot = 123
    r.process = Mock(pid=321)
    r.process.poll.return_value = None
    r.disables = []
    r.frames = []
    r.status = SimpleNamespace(
        enabled_joint_mask=65, lease_id=9, last_command_sequence=1, fault_code=0
    )
    runtime = dict(
        ready=True,
        hold_for_switch=True,
        motion_inhibited=False,
        drive_mode="POS_VEL",
        joint_mask=65,
    )
    r.raw = Mock(return_value=[0.0, -0.5])
    r.call = Mock(return_value=json.dumps(runtime))
    r.guard = Mock()
    r.event = Mock()
    clock = [0.0]
    monkeypatch.setattr(bench.time, "monotonic", lambda: clock[0])

    def tick(seconds):
        clock[0] += seconds
        r.frames.append((clock[0], "POS_VEL", None))
        r.status.last_command_sequence += 1

    monkeypatch.setattr(bench.time, "sleep", tick)

    def health():
        if clock[0] > 0.02 and fault:
            if fault == "lease":
                r.status.lease_id = 0
            elif fault == "mask":
                r.status.enabled_joint_mask = 127
            elif fault == "disable":
                r.disables.append(3)
            elif fault == "drift":
                r.raw.return_value = [0.02, -0.5]
            elif fault == "process":
                r.process.poll.return_value = 1
            elif fault == "fault":
                raise RuntimeError("firmware fault 11")

    r.health = health
    return r


def test_healthy_finish_tracks_owner_and_keeps_stream(tmp_path, monkeypatch):
    r = make_runner(tmp_path, monkeypatch)
    r.healthy_hold("POS_VEL")
    r.call.assert_any_call("hold_for_switch")
    assert all(c.args[0] not in ("hold", "disable") for c in r.call.call_args_list)
    r.guard.assert_called_once_with("stationary", "POS_VEL")
    r.process.terminate.assert_not_called()
    result = json.loads((tmp_path / "holding-controller.json").read_text())
    assert result["pid"] == 321 and result["fault"] == 0
    assert result["automatic_disable_frames"] == 0
    assert 99 < result["frames_per_second"] < 101


@pytest.mark.parametrize(
    "fault", ["lease", "mask", "disable", "drift", "process", "fault"]
)
def test_unhealthy_finish_never_claims_healthy_hold(tmp_path, monkeypatch, fault):
    r = make_runner(tmp_path, monkeypatch, fault)
    with pytest.raises(RuntimeError):
        r.healthy_hold("POS_VEL")
    assert not (tmp_path / "holding-controller.json").exists()
    r.event.assert_not_called()


def test_one_rad_plan_respects_negative_gripper_scale():
    limits = [(-2.8, 2.8), (0, 0.0715)]
    lo, hi = [-2.8] * 6 + [-7.804318], [2.8] * 6 + [0.497253]
    assert bench.plan_targets([2.5, -7.0], limits, lo, hi)[0] == [1.5, -6.0]
    with pytest.raises(ValueError):
        bench.plan_targets([0.0, -0.3], [(-0.2, 0.2), (0, 0.0715)], lo, hi)
    assert bench.motion_duration([0.0, 0.0], [1.0, -1.0]) == 20


@pytest.mark.parametrize("joint", bench.NAMES)
@pytest.mark.parametrize(
    "velocity",
    [
        0.0,
        0.3,
        -0.3,
        0.3003654479980469,
        -0.3003654479980469,
        0.3299,
        -0.3299,
        0.33,
        -0.33,
        0.330001,
        -0.330001,
        0.35,
        -0.35,
        float("nan"),
        float("inf"),
    ],
)
def test_speed_tolerance_does_not_change_command_cap(joint, velocity):
    import math
    import time

    stamp = SimpleNamespace(sec=1, nanosec=0)
    clock = Mock()
    clock.now.return_value.nanoseconds = 1_000_000_000
    node = Mock()
    node.get_clock.return_value = clock
    joints = SimpleNamespace(
        header=SimpleNamespace(stamp=stamp),
        name=bench.NAMES,
        position=[0.0, -1.0],
        velocity=[0.0, 0.0],
    )
    joints.velocity[bench.NAMES.index(joint)] = velocity
    r = SimpleNamespace(
        violations=[],
        status=SimpleNamespace(
            header=SimpleNamespace(stamp=stamp), boot_id=1, fault_code=0
        ),
        joints=joints,
        at=time.monotonic(),
        jat=time.monotonic(),
        node=node,
        boot=1,
        baseline=None,
        speed_trip=None,
    )
    if not math.isfinite(velocity) or abs(velocity) > 0.33:
        with pytest.raises(RuntimeError):
            bench.Bench.health(r)
    else:
        bench.Bench.health(r)


@pytest.mark.parametrize("kind", ["stalled_ack", "stalled_frames", "runtime"])
def test_hold_requires_both_stream_and_runtime(tmp_path, monkeypatch, kind):
    r = make_runner(tmp_path, monkeypatch)
    original = r.call

    def call(name):
        if name == "trajectory_drive_status":
            if kind == "stalled_ack":
                r.status.last_command_sequence = 1
            elif kind == "stalled_frames":
                r.frames = []
            else:
                return json.dumps(dict(ready=False))
        return original(name)

    r.call = call
    with pytest.raises(RuntimeError):
        r.healthy_hold("POS_VEL")
    assert not (tmp_path / "holding-controller.json").exists()
