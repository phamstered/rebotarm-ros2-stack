#!/usr/bin/env python3
"""Two managed presets, one actual window each, with mock MCU feedback only."""

import json
import os
from pathlib import Path
import tempfile
import time

from action_msgs.msg import GoalInfo, GoalStatus
from rclpy.action import ActionClient

import smoke_gravity_controller as gravity
from smoke_gravity_controller import fixture  # Rejects non-isolated ROS environments.

CAP = .12


def check_window(peer, full):
    assert not full
    pos_vel = peer.pos_vel_gravity
    measured = os.environ.get('TEST_MEASURED_J123') == '1'
    assert not (measured and pos_vel)
    peer.measured_j123 = measured
    peer.measured = not (pos_vel or measured)
    offsets = {0: .408751, 1: -.332074, 2: -.294450} if measured else {0: .414474, 2: -.299649}
    limits = [.055, .04, .065, .03, .03, .03]
    sensor = [1.4, -.79, -9.77, -2.24, .08, .04]
    peer.feedback_effort = lambda: sensor + [0.]
    action = ActionClient(peer.node, gravity.Identification, gravity.ACTION)
    lease = peer.node.create_publisher(GoalInfo, gravity.LEASE, 1)
    assert action.wait_for_server(timeout_sec=6)
    if pos_vel:
        assert gravity.control(peer, 'preview', settings=dict(gravity.settings(peer), speed=.15), reject=True)
    goal = gravity.goal(peer)
    if measured:
        assert peer.preview['tolerance_by_joint_rad'] == limits
        assert peer.preview['settings']['sampling_policy'] == 'measured_j123'
    feedback = []
    handle = fixture.result(action.send_goal_async(
        goal, feedback_callback=lambda frame: feedback.append(frame.feedback)))
    assert handle.accepted
    result = handle.get_result_async()
    deadline = time.monotonic() + 25
    canceled = False
    try:
        while not result.done():
            assert time.monotonic() < deadline
            lease.publish(GoalInfo(goal_id=handle.goal_id, stamp=peer.node.get_clock().now().to_msg()))
            if any(f.pose_index == 1 and f.phase == 3 for f in feedback):
                peer.feedback_positions = {}
                if not canceled:
                    assert fixture.result(handle.cancel_goal_async()).goals_canceling
                    canceled = True
            elif not pos_vel and peer.model.position[0] > .41:
                peer.feedback_positions = offsets
            time.sleep(.02)
    finally:
        peer.feedback_positions = {}
    assert canceled and result.result().status == GoalStatus.STATUS_CANCELED
    window = [f for f in feedback if f.phase == 5]
    assert window and all(f.pose_index == 0 for f in window)
    assert all(abs(a - b) < 1e-5 for a, b in zip(window[-1].measured_effort_nm, sensor))
    axes = 'J1、J2、J3' if measured else 'J1、J3'
    note = f'第 1 姿 {axes} 超过 0.030 rad，待复核'
    assert (note in window[-1].message) == (not pos_vel)
    assert (note in result.result().result.message) == (not pos_vel)
    uuid = bytes(handle.goal_id.uuid).hex()
    path = Path(os.environ['REBOTARM_DYNAMICS_TRACE_DIR']) / (uuid + '.jsonl')
    fixture.wait_until(path.is_file, label='trace closed')
    rows = [json.loads(line) for line in path.read_text().splitlines()]
    assert rows[0]['mode'] == (7 if pos_vel else (9 if measured else 6))
    assert rows[-1]['outcome'] == 'canceled' and rows[-1]['dropped'] == 0
    captured = [r for r in rows if r.get('event') == 'captured']
    assert len(captured) == 1 and captured[0]['pose'] == 1
    assert captured[0]['message'] == ('' if pos_vel else note)
    samples = [r for r in rows if r.get('phase') == 'CAPTURING']
    assert len({r['source_ns'] for r in samples}) >= 5
    assert all(r['effort'] == sensor for r in samples)
    commands = [r for r in rows if r['kind'] == 'command']
    assert commands and all(c['fault_code'] == 0 for c in commands)
    if pos_vel:
        assert rows[0]['schema'] == 'rebotarm.gravity.trace.v2'
        assert all(not {'kp', 'kd', 'ff', 'dq_ref'}.intersection(c) for c in commands)
        received = {m.sequence: m for _, _, m in peer.frames}
        c = commands[len(commands) // 2]
        actual = received[c['sequence']]
        assert c['q_ref'] == list(actual.position[:6])
        assert c['velocity_limit'] == list(actual.velocity_limit[:6])
        assert all(abs(v - CAP) < 1e-6 for v in actual.velocity_limit)
        assert int(c['source_id']) == actual.source_id and c['lease_id'] == actual.lease_id
    else:
        if measured:
            assert rows[0]['sampling_policy'] == 'measured_j123'
            assert rows[0]['tolerance_by_joint_rad'] == limits
        else:
            assert rows[0]['tolerance_by_joint_rad'] == [.055, .03, .055, .03, .03, .03]
        assert all(r['q'][j] == x for r in samples for j, x in offsets.items())
        assert all('ff' in c for c in commands)
    assert not peer.errors and not peer.stops and not peer.model.fault_code
    action.destroy()
    print('PASS', rows[0]['drive'], 'actual window, feedback, command mirror, next move and cancel')


if __name__ == '__main__':
    with tempfile.TemporaryDirectory() as tmp:
        os.environ['REBOTARM_DYNAMICS_TRACE_DIR'] = tmp
        gravity.main(gravity_test=check_window, speed_limit=CAP)
