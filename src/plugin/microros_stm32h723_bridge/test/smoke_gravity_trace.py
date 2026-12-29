#!/usr/bin/env python3
"""Reproduce the two-axis arrival timeout with synthetic feedback and a real JTC."""

import hashlib
import json
import math
import os
from pathlib import Path
import tempfile
import time

from action_msgs.msg import GoalInfo, GoalStatus
from rclpy.action import ActionClient
import smoke_gravity_controller as gravity
from smoke_gravity_controller import fixture  # Requires isolated local ROS graph.


def check_timeout_trace(peer, full):
    assert not full
    action = ActionClient(peer.node, gravity.Identification, gravity.ACTION)
    lease = peer.node.create_publisher(GoalInfo, gravity.LEASE, 1)
    assert action.wait_for_server(timeout_sec=6)
    phases = []
    first_frame = len(peer.frames)
    handle = fixture.result(action.send_goal_async(
        gravity.goal(peer), feedback_callback=lambda m: phases.append(m.feedback.phase)))
    assert handle.accepted
    future = handle.get_result_async()
    deadline = time.monotonic() + 22
    try:
        while not future.done():
            assert time.monotonic() < deadline, phases[-5:]
            lease.publish(GoalInfo(goal_id=handle.goal_id, stamp=peer.node.get_clock().now().to_msg()))
            if 3 in phases and peer.model.position[0] >= .396:
                peer.feedback_positions = {0: .408751, 2: -.301175}
            time.sleep(.02)
    finally:
        peer.feedback_positions = {}
    result = future.result()
    assert result.status == GoalStatus.STATUS_ABORTED and 4 in phases and 5 not in phases
    diagnostic = result.result.message
    assert '等待到位超时' in diagnostic
    assert 'J1 目标 0.450000，实测 0.408751，偏差 0.041249 rad' in diagnostic
    assert 'J3 目标 -0.350000，实测 -0.301175，偏差 0.048825 rad' in diagnostic

    assert not peer.stops and not peer.errors and not peer.model.fault_code
    frames = peer.frames[first_frame:]
    intervals = sorted((b[0] - a[0]) * 1000 for a, b in zip(frames, frames[1:]))
    gaps = sum((b[2].sequence - a[2].sequence) - 1 for a, b in zip(frames, frames[1:]))
    print('MCU receipt count', len(frames), 'sequence gaps', gaps, 'Hz',
          round((len(frames) - 1) / (frames[-1][0] - frames[0][0]), 3),
          'p50/p95/p99/max ms', [round(intervals[math.ceil(len(intervals) * p) - 1], 3)
                                 for p in (.5, .95, .99, 1)])
    if os.environ.get('REBOTARM_CONTROL_TIMING') == '1':
        print('Control timing', peer.trigger('control_timing'))
    uuid = bytes(handle.goal_id.uuid).hex()
    root = os.environ.get('REBOTARM_DYNAMICS_TRACE_DIR') or str(Path.home() / '.ros/rebotarm/identification')
    path = Path(root) / (uuid + '.jsonl')
    fixture.wait_until(path.is_file, label='trace closed')
    rows = [json.loads(line) for line in path.read_text().splitlines()]
    assert rows[0]['schema'] == 'rebotarm.gravity.trace.v1' and rows[0]['goal_uuid'] == uuid
    report = json.loads(result.result.report_json)
    assert rows[0]['command_id'] == report['command_id']
    assert rows[0]['preview_id'] == peer.preview['preview_id']
    assert rows[0]['profile'] == 'standard' and rows[0]['task_kind'] == 'gravity'
    assert report['selected_frames'] == 0 and report['raw_frames'] == report['rejected_frames']
    urdf = Path(fixture.get_package_share_directory('rebotarm_gazebo')) / 'urdf/rebotarm.urdf'
    assert rows[0]['urdf_sha256'] == hashlib.sha256(urdf.read_bytes()).hexdigest()
    assert rows[-1]['kind'] == 'end' and rows[-1]['outcome'] == 'failed'
    assert rows[-1]['message'] == diagnostic and rows[-1]['dropped'] == 0
    events = [r for r in rows if r['kind'] == 'event']
    assert [r['event'] for r in events] == ['move', 'arrival', 'abort']
    assert int(events[-1]['steady_ns']) - int(events[1]['steady_ns']) >= 4_990_000_000
    samples = [r for r in rows if r['kind'] == 'state']
    stamps = [int(r['source_ns']) for r in samples]
    assert stamps == sorted(set(stamps))
    assert samples[-1]['phase'] == 'VERIFY_STOP'
    assert all('sweep_band' not in row for row in samples)
    waiting = [r for r in samples if r['phase'] == 'HOLD_SETTLE']
    assert waiting and not any(r['phase'] == 'CAPTURING' for r in samples)
    last = waiting[-1]
    assert last['pose'] == 1 and last['q'][0] == .408751 and last['q'][2] == -.301175
    assert abs(last['target'][0] - .45) < 1e-6 and abs(last['target'][2] + .35) < 1e-6
    assert all(len(last[k]) == 6 for k in ('gravity', 'dq', 'effort'))

    # Compare against the mock MCU's actual received frame, not controller intent.
    received = {m.sequence: m for _, _, m in peer.frames}
    commands = [r for r in rows if r['kind'] == 'command']
    command = commands[len(commands) // 2]
    assert command['boot_id'] == str(peer.model.boot_id) and command['fault_code'] == 0
    assert command['accepted_sequence'] < command['sequence']
    assert int(command['status_source_ns']) > 0 and command['control_epoch'] > 0
    actual = received[command['sequence']]
    assert command["gripper_motor_rad"] == actual.position[6]
    for key, attr in [('q_ref', 'position'), ('dq_ref', 'velocity'), ('ff', 'effort'),
                      ('kp', 'kp'), ('kd', 'kd')]:
        assert command[key] == list(getattr(actual, attr)[:6])
    print('Trace states', len(samples), 'commands', len(commands), 'end', rows[-1])
    action.destroy()
    print('PASS J1/J3 timeout and command mirror', path, diagnostic)


if __name__ == '__main__':
    with tempfile.TemporaryDirectory() as tmp:
        os.environ.setdefault('REBOTARM_DYNAMICS_TRACE_DIR', tmp)
        gravity.main(gravity_test=check_timeout_trace)
