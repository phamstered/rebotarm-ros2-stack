#!/usr/bin/env python3
"""Dedicated 100 Hz POS_VEL owner. Local Unix socket commands; never auto-DISABLE.

Start only with supported, already disabled motors and no other command publisher.
The process stays alive holding after the calibration client disconnects.
"""
import argparse
import json
import math
import os
from pathlib import Path
import secrets
import signal
import socket
import time

import numpy as np
from geometry import validate_path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--socket', required=True)
    parser.add_argument('--log', required=True)
    parser.add_argument('--limits', required=True)
    parser.add_argument('--support-confirmed', action='store_true', required=True)
    args = parser.parse_args()
    os.environ.setdefault('RMW_FASTRTPS_PUBLICATION_MODE', 'ASYNCHRONOUS')
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import JointState
    from microros_stm32h723_bridge.msg import JointCommand, JointCommandV2, MotorControlStatus
    from microros_stm32h723_bridge.srv import MotorControl
    rclpy.init(); node = rclpy.create_node('handeye_posvel_owner')
    executor=SingleThreadedExecutor();executor.add_node(node)
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    state = dict(status=None, at=0., joint=None, joint_at=0.)
    log = open(args.log, 'a', buffering=1)
    def event(kind, **kw):
        log.write(json.dumps(dict(event=kind, time=time.time(), **kw), allow_nan=False)+'\n')
        print(kind, kw, flush=True)
    def status(m):
        stamp = m.header.stamp.sec*10**9+m.header.stamp.nanosec
        if state['status'] is not None:
            old = state['status']; old_stamp = old.header.stamp.sec*10**9+old.header.stamp.nanosec
            if m.boot_id == old.boot_id and stamp <= old_stamp: return
        state.update(status=m, at=time.monotonic())
    def joints(m):
        try:
            q = [m.position[m.name.index('joint'+str(i))] for i in range(1, 7)]
            if all(math.isfinite(x) for x in q): state.update(joint=q, joint_at=time.monotonic())
        except (ValueError, IndexError): pass
    subscriptions = [node.create_subscription(MotorControlStatus, '/stm32/motor_control_status', status, qos),
                     node.create_subscription(JointState, '/stm32/joint_states', joints, qos)]
    def until(fn, seconds=10):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=.005)
            if fn(): return
        raise RuntimeError('Timed out waiting for fresh firmware proof')
    until(lambda: state['status'] is not None and state['joint'] is not None)
    # Do not compete with active or merely dormant ROS command owners.
    for topic in ('/stm32/joint_commands', '/stm32/joint_commands_masked', '/stm32/joint_commands_v2'):
        if node.count_publishers(topic): raise RuntimeError('Existing motor publisher: '+topic)
    s = state['status']
    if s.protocol_version < 4 or s.mode != 3 or s.enabled_joint_mask or s.lease_id or s.fault_code:
        raise RuntimeError('Start requires already disabled, fault-free MCU; no implicit stop/reset')
    low, high = json.loads(Path(args.limits).read_text())
    low = np.maximum(low, list(s.position_min)[:6])+.01
    high = np.minimum(high, list(s.position_max)[:6])-.01
    q = np.array(state['joint'])
    initial = np.clip(q, low, high)
    if np.max(np.abs(initial-q)) > .0201 or np.any(low >= high):
        raise RuntimeError('Measured joints too far outside permitted startup target range')
    if any(s.velocity_limit_max[i] < .2 or not s.pos_vel_supported_mask & (1 << i) for i in range(6)):
        raise RuntimeError('Unqualified six-axis POS_VEL / speed')
    server=socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    if Path(args.socket).exists(): raise RuntimeError('Socket exists; refusing to replace an owner')
    server.bind(args.socket); os.chmod(args.socket, 0o600); server.listen(1); server.setblocking(False)
    pub1 = node.create_publisher(JointCommand, '/stm32/joint_commands', qos)
    pub2 = node.create_publisher(JointCommandV2, '/stm32/joint_commands_v2', qos)
    client = node.create_client(MotorControl, '/stm32/motor_control')
    until(lambda: client.service_is_ready() and pub1.get_subscription_count() and pub2.get_subscription_count())
    # One explicit zero-field stop establishes current DISABLE proof while already off.
    seq = (s.last_command_sequence+1) % 2**32 or 1
    stop = JointCommand(); stop.mode=3; stop.sequence=seq; pub1.publish(stop)
    until(lambda: state['status'].disabled_verified and state['status'].last_command_sequence == seq)
    source = secrets.randbits(63) or 1; op = secrets.randbelow(2**31-10)+1
    def service(action):
        nonlocal op
        s = state['status']; op += 1
        req = MotorControl.Request(); req.action=action; req.operation_id=op
        req.boot_id=s.boot_id; req.expected_control_epoch=s.control_epoch; req.source_id=source
        req.active_joint_mask=63; req.control_mode=2; req.lease_id=0
        req.disable_sequence=s.last_command_sequence
        future=client.call_async(req); until(future.done, 8)
        reply=future.result()
        if not reply.accepted: raise RuntimeError(f'MotorControl action={action} rejected error={reply.error_code}')
        return reply
    service(1)
    until(lambda: state['status'].operation_id == op and state['status'].operation_state in (2, 3, 4), 20)
    if state['status'].operation_state != 2 or any(x != 2 for x in state['status'].control_modes[:6]):
        raise RuntimeError('POS_VEL register readback failed')
    boot = state['status'].boot_id
    reply=service(2); epoch, lease=reply.control_epoch, reply.lease_id
    if not lease: raise RuntimeError('No lease granted')
    seq=state['status'].last_command_sequence
    # Stream immediately after grant; waiting for a status before sending can expire the lease.
    frame = JointCommandV2(); frame.boot_id=boot; frame.control_epoch=epoch
    frame.source_id=source; frame.lease_id=lease; frame.control_mode=2; frame.active_joint_mask=63
    frame.velocity_limit=[.2]*6+[0.]; target=initial.copy(); frame.mode=1
    path=None; path_id=None; path_at=0.; phase='initial_hold'; error=None
    client_socket=None; last_touch=time.monotonic(); buffer=b''; ready_at=time.monotonic()
    maximum_gap=0.; sent=0; last_publish=0.; acknowledged=False
    def hold(reason):
        nonlocal path, phase
        path=None; frame.mode=0; phase='hold'; event('hold', reason=reason)
    signal.signal(signal.SIGINT, lambda *_: hold('SIGINT'))
    signal.signal(signal.SIGTERM, lambda *_: hold('SIGTERM'))
    event('acquired', boot=str(boot), epoch=epoch, lease=lease, mask=63, initial=initial.tolist(), pid=os.getpid())
    next_publish=time.monotonic(); next_io=next_publish; next_status=next_publish; next_log=next_publish
    while rclpy.ok():
        executor.spin_once(timeout_sec=.001); now=time.monotonic(); s=state['status']
        if error is None:
            if (s.boot_id != boot or s.fault_code or s.switching or
                now-state['at'] > .5 or now-state['joint_at'] > .5):
                error=f'Firmware identity/fault/freshness invalid: fault={s.fault_code}, lease={s.lease_id}'
            elif now-ready_at > .5 and (s.control_epoch != epoch or s.lease_id != lease or
                    s.owner_source_id != source or s.selected_joint_mask != 63 or
                    s.enabled_joint_mask != 63 or any(x != 2 for x in s.control_modes[:6])):
                error='Motor lease/mask/readback lost'
            if error: path=None; phase='fault'; event('fault', reason=error)
        if error is None and now >= next_publish:
            gap=now-last_publish if last_publish else 0.; maximum_gap=max(maximum_gap,gap)
            if gap > .075: hold(f'Publisher delay {gap:.4f}s')
            if path is not None:
                positions, times=path; elapsed=now-path_at
                target=np.array([np.interp(elapsed, times, positions[:, i]) for i in range(6)])
                if elapsed >= times[-1]: path=None; phase='target_hold'
            seq=(seq+1) % 2**32 or 1; frame.sequence=seq; frame.header.stamp=node.get_clock().now().to_msg()
            frame.position=([0.]*7 if frame.mode == 0 else target.tolist()+[0.]); pub2.publish(frame)
            last_publish=now; sent+=1; next_publish=max(next_publish+.01, now+.001)
            acknowledged = acknowledged or (s.enabled_joint_mask == 63 and s.lease_id == lease)
        if now >= next_io:
            next_io=now+.02
            if client_socket is None:
                try:
                    client_socket,_=server.accept(); client_socket.setblocking(False)
                    buffer=b''; last_touch=now
                except BlockingIOError: pass
            else:
                try:
                    data=client_socket.recv(65536)
                    if not data:
                        client_socket.close(); client_socket=None; hold('Calibration client disconnected')
                    else:
                        buffer+=data
                        if len(buffer)>2*1024*1024: raise ValueError('Command too large')
                        while b'\n' in buffer:
                            line,buffer=buffer.split(b'\n',1); cmd=json.loads(line); last_touch=now
                            if cmd['op']=='touch': continue
                            if cmd['op']=='hold': hold('Requested'); continue
                            if cmd['op']!='trajectory' or error or not acknowledged: raise ValueError('Owner not ready')
                            if path is not None: raise ValueError('Trajectory already running')
                            path=validate_path(cmd['points'], state['joint'], low, high)
                            path_id=cmd['id']; path_at=now; frame.mode=1; phase='moving'
                            event('trajectory', id=path_id, duration=float(path[1][-1]))
                except BlockingIOError: pass
                except Exception as exc:
                    hold(str(exc)); event('rejected', reason=str(exc))
            if path is not None and now-last_touch>2: hold('Client heartbeat expired')
        if now>=next_status:
            next_status=now+.1
            snapshot=dict(ready=acknowledged and error is None, error=error, phase=phase, id=path_id,
                          position=state['joint'], target=target.tolist(), fault=s.fault_code,
                          enabled=s.enabled_joint_mask, mode=s.mode, lease=s.lease_id,
                          sequence=s.last_command_sequence, sent=sent, max_gap=maximum_gap,
                          lower=low.tolist(), upper=high.tolist(), boot=str(boot), time=time.time())
            if client_socket:
                try: client_socket.sendall((json.dumps(snapshot)+'\n').encode())
                except (OSError, BlockingIOError):
                    client_socket.close(); client_socket=None; hold('Client status channel failed')
            # Low-rate durable trace, enough to diagnose communication/lease failures.
            if now>=next_log:
                next_log=now+1.;log.write(json.dumps(dict(event='status', **snapshot))+'\n')


if __name__=='__main__':
    main()
