#!/usr/bin/env python3
"""Only the isolated mock MCU supplies the low readings in this regression."""
import json
import os
from pathlib import Path
import tempfile
import time

from action_msgs.msg import GoalInfo, GoalStatus
from rclpy.action import ActionClient
from std_srvs.srv import Trigger

import smoke_gravity_controller as gravity
from smoke_gravity_controller import fixture


OLD_THIRD = [.45, -1.1, -.35, .30, -.25, .35]
# Both ends are above 80 mm. The segment to the first goal dips below 40 mm.
LOW_APPROACH = [0., -1.6, -.6, 1.4, -1.5, -2.2]


def check_table(peer, full):
    assert not full
    peer.measured = not peer.pos_vel_gravity
    action = ActionClient(peer.node, gravity.Identification, gravity.ACTION)
    lease = peer.node.create_publisher(GoalInfo, gravity.LEASE, 1)
    assert action.wait_for_server(timeout_sec=6)
    # Each hardware trip is terminal. Run movement and capture in separate
    # mock sessions. A rejected approach alone must not trip the hardware.
    for phase in (0, int(os.environ['TEST_GRAVITY_PHASE'])):
        feedback = []
        if not phase:
            peer.feedback_positions = dict(enumerate(LOW_APPROACH))
            time.sleep(.2)
        if not phase:
            reason = gravity.control(peer, 'preview', settings=gravity.settings(peer), reject=True)
            assert '桌面' in reason, reason
            assert not json.loads(peer.trigger('trajectory_drive_status'))['gravity_table_hold']
            assert not feedback
            peer.feedback_positions = {}
            time.sleep(.2)
            continue
        goal = gravity.goal(peer, window_s=1.)
        handle = fixture.result(action.send_goal_async(
            goal, feedback_callback=lambda m: feedback.append(m.feedback.phase)))
        assert handle.accepted
        future = handle.get_result_async()
        deadline = time.monotonic() + 22
        try:
            while not future.done():
                assert time.monotonic() < deadline, feedback[-5:]
                lease.publish(GoalInfo(goal_id=handle.goal_id, stamp=peer.node.get_clock().now().to_msg()))
                if phase and phase in feedback:
                    peer.feedback_positions = dict(enumerate(OLD_THIRD))
                time.sleep(.02)
        finally:
            peer.feedback_positions = {}
        reply = future.result()
        assert reply.status == GoalStatus.STATUS_ABORTED and not reply.result.success, reply
        assert '桌面净空不足' in reply.result.message and 'gripper_finger' in reply.result.message, reply
        assert phase in feedback and reply.result.fault_code == 2
        path = Path(os.environ['REBOTARM_DYNAMICS_TRACE_DIR']) / (bytes(handle.goal_id.uuid).hex() + '.jsonl')
        fixture.wait_until(path.is_file, label='trace closed')
        rows = [json.loads(line) for line in path.read_text().splitlines()]
        assert rows[0]['gravity_table_version'] == 2
        assert rows[0]['plan_min_mm'] == 80 and rows[0]['live_min_mm'] == 60
        assert rows[-1]['outcome'] == 'failed' and not rows[-1]['dropped']
        assert not any(r.get('event') == 'captured' or r.get('phase') == 'FITTING' for r in rows)
        print('PASS table guard', phase, reply.result.message, flush=True)
        time.sleep(.35)
        runtime = json.loads(peer.trigger('trajectory_drive_status'))
        assert runtime['gravity_table_hold'] == runtime['hold_for_switch'] == bool(phase)
        if phase:
            assert not fixture.result(action.send_goal_async(goal)).accepted
            assert gravity.control(peer, 'preview', settings=gravity.settings(peer), reject=True)
            client = peer.node.create_client(Trigger, '/microros_stm32h723_hardware/safe_stop')
            try:
                assert client.wait_for_service(timeout_sec=5)
                rejected = fixture.result(client.call_async(Trigger.Request()))
                assert not rejected.success and 'RETURN' in rejected.message, rejected
                if not peer.pos_vel_gravity:
                    assert 'table hold latched' in rejected.message, rejected
            finally:
                peer.node.destroy_client(client)
            frames = [frame for _, _, frame in peer.frames[-10:]]
            assert len(frames) == 10
            for frame in frames:
                assert all(abs(a - b) < 1e-5 for a, b in zip(frame.position[:6], OLD_THIRD))
                if not peer.pos_vel_gravity:
                    assert frame.mode == 0
    assert not peer.errors and not peer.stops and not peer.model.fault_code
    action.destroy()


if __name__ == '__main__':
    with tempfile.TemporaryDirectory() as directory:
        os.environ['REBOTARM_DYNAMICS_TRACE_DIR'] = directory
        gravity.main(gravity_test=check_table)
